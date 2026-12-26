"""The bridge's rules, independent of ROS.

:class:`BridgeCore` decides what crosses the mesh and what is published
locally. The ROS node (``bridge_node.py``) only adapts it to rclpy: it hands
serialized messages from local subscriptions to :meth:`BridgeCore.on_local`
and gives the core three callbacks to publish, validate and build a default
message. Tests drive two cores over a real SDK link with fake callbacks.
"""

from __future__ import annotations

import logging
import os
import secrets
import threading
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from .config import BridgeConfig, PeerConfig, TopicConfig
from .envelope import Envelope, EnvelopeError, decode, is_envelope
from .mesh import MeshLink
from .policy import EchoFilter, InboundOrder, InboundRate, OutboundTopic

log = logging.getLogger("offline_protocol_ros2.core")

PublishFn = Callable[[str, TopicConfig, bytes], None]
ValidateFn = Callable[[TopicConfig, bytes], bool]
ZeroFn = Callable[[str, TopicConfig], None]


def _inc(stats: Dict[str, int], key: str, n: int = 1) -> None:
    stats[key] = stats.get(key, 0) + n


#: File in ``bridge.state_dir`` that counts the bridge's starts.
BOOT_COUNTER_FILE = "bridge_boot_counter"


def next_boot_id(state_dir: str) -> str:
    """A boot id for this run: ``<n>.<random hex>``, where ``n`` is one more
    than the last run's and is kept in ``state_dir``. Receivers use ``n`` to
    tell a late message from an earlier run apart from the current run.

    Falls back to random hex alone (the 0.1.0 form, which receivers handle
    without ordering) when the counter cannot be read or written.
    """
    rand = secrets.token_hex(6)
    path = Path(state_dir) / BOOT_COUNTER_FILE
    try:
        try:
            last = int(path.read_text().strip() or "0")
        except FileNotFoundError:
            last = 0
        n = last + 1
        tmp = path.with_suffix(".tmp")
        tmp.write_text(f"{n}\n")
        os.replace(tmp, path)
        return f"{n}.{rand}"
    except (OSError, ValueError) as exc:
        log.warning("cannot keep the run counter in %s (%s); using a random boot id", path, exc)
        return secrets.token_hex(8)


class BridgeCore:
    def __init__(
        self,
        cfg: BridgeConfig,
        *,
        publish: PublishFn,
        validate: Optional[ValidateFn] = None,
        publish_zero: Optional[ZeroFn] = None,
        clock: Callable[[], float] = time.monotonic,
        mesh_factory: Callable[..., MeshLink] = MeshLink,
    ) -> None:
        self.cfg = cfg
        self._publish = publish
        self._validate = validate
        self._publish_zero = publish_zero
        self._clock = clock
        # Replaced by a counted id in start(), once the state directory exists.
        self.boot = secrets.token_hex(8)
        self.echo = EchoFilter()
        self._lock = threading.Lock()
        self._seq: Dict[str, int] = {}
        self.outbound: Dict[str, OutboundTopic] = {}
        self._out_cfg: Dict[str, TopicConfig] = {}
        self._in_cfg: Dict[str, TopicConfig] = {}
        self._order: Dict[Tuple[str, str], InboundOrder] = {}
        self._in_rate: Dict[Tuple[str, str], InboundRate] = {}
        self.topic_stats: Dict[str, Dict[str, int]] = {}
        self.stats: Dict[str, int] = {}
        now = clock()
        for t in cfg.topics:
            self.topic_stats[t.topic] = {}
            if t.sends:
                self._out_cfg[t.topic] = t
                self.outbound[t.topic] = OutboundTopic(
                    delivery=t.delivery,
                    max_rate_hz=t.max_rate_hz,
                    max_message_bytes=t.max_message_bytes,
                    queue_depth=t.queue_depth,
                    now=now,
                )
                self._seq[t.topic] = 0
            if t.receives:
                self._in_cfg[t.topic] = t
        self._wake_pending = False
        self._timer_at: Optional[float] = None
        # Inbound staleness watchdog: (peer address, topic) -> time of the
        # last publication, for topics with stale_after_ms. An entry is
        # removed when its zero is published and added again by the next
        # message, so each silence gives one zero.
        self._last_rx: Dict[Tuple[str, str], float] = {}
        stale = [t.stale_after_ms for t in cfg.topics if t.receives and t.stale_after_ms > 0]
        self._stale_period: Optional[float] = (
            min(0.25, max(0.02, min(stale) / 1000.0 / 5.0)) if stale else None
        )
        self.mesh = mesh_factory(
            cfg, on_message=self._on_mesh_message, on_link=self._on_link, on_drop=self._on_mesh_drop
        )
        self.address: Optional[str] = None

    # -- lifecycle ----------------------------------------------------------

    def start(self) -> str:
        self.address = self.mesh.start()
        self.boot = next_boot_id(self.cfg.state_dir)
        if self._stale_period is not None:
            self.mesh.call_later(self._stale_period, self._stale_tick)
        return self.address

    def stop(self) -> None:
        self.mesh.stop()

    # -- outbound: local ROS message -> mesh ---------------------------------

    def on_local(self, topic: str, data: bytes) -> None:
        """A serialized message heard on a local outbound topic."""
        out = self.outbound.get(topic)
        if out is None:
            return
        now = self._clock()
        if self.echo.is_echo(topic, data, now):
            _inc(self.topic_stats[topic], "echo_suppressed")
            return
        if out.offer(data, now):
            self._wake()

    def _wake(self) -> None:
        with self._lock:
            if self._wake_pending:
                return
            self._wake_pending = True
        if not self.mesh.call_soon(self._flush):
            # The mesh loop is not running (starting, stopping or dead):
            # clear the flag so a later wake is not lost.
            with self._lock:
                self._wake_pending = False

    def _flush(self) -> None:
        """Runs on the mesh thread: sends whatever the limits allow now and
        schedules itself for the earliest time something more can go."""
        with self._lock:
            self._wake_pending = False
            self._timer_at = None
        now = self._clock()
        next_wait = -1.0
        for topic, out in self.outbound.items():
            items, wait = out.poll(now)
            if items:
                tcfg = self._out_cfg[topic]
                peers = self.cfg.topic_peers(tcfg)
                for data in items:
                    self._seq[topic] += 1
                    env = Envelope(
                        origin=self.cfg.name,
                        boot=self.boot,
                        seq=self._seq[topic],
                        topic=topic,
                        type=tcfg.type,
                        stamp_ns=time.time_ns(),
                        data=data,
                    )
                    text = env.encode()
                    sent_any = False
                    for peer in peers:
                        ok = self.mesh.send(
                            peer.address,
                            text,
                            delivery=tcfg.delivery,
                            priority=tcfg.priority,
                            ttl_ms=tcfg.ttl_ms,
                        )
                        if ok:
                            sent_any = True
                            _inc(self.topic_stats[topic], "sent")
                        else:
                            _inc(self.topic_stats[topic], "not_sent_no_link_or_error")
                    if sent_any:
                        out.mark_sent(1)
            if wait >= 0 and (next_wait < 0 or wait < next_wait):
                next_wait = wait
        if next_wait >= 0:
            due = now + next_wait
            with self._lock:
                if self._timer_at is not None and self._timer_at <= due:
                    return
                self._timer_at = due
            self.mesh.call_later(max(next_wait, 0.001), self._flush)

    # -- inbound: mesh -> local ROS -----------------------------------------

    def _drop(self, topic: Optional[str], reason: str) -> None:
        _inc(self.stats, "in_" + reason)
        if topic is not None and topic in self.topic_stats:
            _inc(self.topic_stats[topic], "in_" + reason)

    def _on_mesh_drop(self, reason: str) -> None:
        self._drop(None, reason)

    def _on_mesh_message(self, sender: str, text: str) -> None:
        peer = self.cfg.peer_by_address(sender)
        if peer is None:
            self._drop(None, "unknown_peer")
            return
        if not is_envelope(text):
            self._drop(None, "not_an_envelope")
            return
        try:
            env = decode(text)
        except EnvelopeError:
            self._drop(None, "malformed")
            return
        self.handle_envelope(peer, env)

    def handle_envelope(self, peer: PeerConfig, env: Envelope) -> bool:
        """Applies every inbound rule; returns True if it was published."""
        tcfg = self._in_cfg.get(env.topic)
        if tcfg is None:
            # Not on this bridge's allowlist (or listed as out only).
            self._drop(None, "unlisted_topic")
            return False
        if env.origin == self.cfg.name:
            self._drop(env.topic, "own_origin")
            return False
        if tcfg.peers and peer.name not in tcfg.peers:
            self._drop(env.topic, "peer_not_allowed")
            return False
        if env.type != tcfg.type:
            self._drop(env.topic, "type_mismatch")
            log.warning(
                "dropped %s from %s: type %s, expected %s", env.topic, peer.name, env.type, tcfg.type
            )
            return False
        if len(env.data) > tcfg.max_message_bytes:
            self._drop(env.topic, "oversize")
            return False
        key = (peer.address, env.topic)
        now = self._clock()
        order = self._order.get(key)
        if order is None:
            order = self._order[key] = InboundOrder(tcfg.delivery)
        accepted, why = order.accept(env.boot, env.seq, now)
        if not accepted:
            self._drop(env.topic, why)
            return False
        rate = self._in_rate.get(key)
        if rate is None:
            rate = self._in_rate[key] = InboundRate(tcfg.max_rate_hz, now)
        if not rate.allow(now):
            self._drop(env.topic, "rate")
            return False
        if tcfg.validate and self._validate is not None and not self._validate(tcfg, env.data):
            self._drop(env.topic, "invalid_payload")
            return False
        local = self.cfg.local_inbound_name(tcfg, peer)
        # Our own outbound subscription on this name (if any) will hear this
        # publication: remember it so it is not sent back.
        if local in self.outbound:
            self.echo.note_published(local, env.data, now)
        try:
            self._publish(local, tcfg, env.data)
        except Exception:
            self._drop(env.topic, "publish_error")
            log.exception("publishing %s failed", local)
            return False
        _inc(self.topic_stats[env.topic], "published")
        if tcfg.stale_after_ms > 0:
            with self._lock:
                self._last_rx[(peer.address, env.topic)] = now
        return True

    # -- inbound staleness ---------------------------------------------------

    def _stale_tick(self) -> None:
        """Runs on the mesh thread every few tens of milliseconds while any
        topic has ``stale_after_ms``."""
        try:
            self.check_stale(self._clock())
        except Exception:
            log.exception("staleness check failed")
        if self._stale_period is not None:
            self.mesh.call_later(self._stale_period, self._stale_tick)

    def check_stale(self, now: float) -> List[str]:
        """Publishes a zero on every inbound name whose peer has been silent
        for longer than its topic's ``stale_after_ms``; returns those names."""
        due: List[Tuple[str, str]] = []
        with self._lock:
            for key, last in self._last_rx.items():
                tcfg = self._in_cfg.get(key[1])
                if tcfg is not None and (now - last) * 1000.0 >= tcfg.stale_after_ms:
                    due.append(key)
            for key in due:
                del self._last_rx[key]
        published: List[str] = []
        for address, topic in due:
            peer = self.cfg.peer_by_address(address)
            tcfg = self._in_cfg[topic]
            if peer is None or self._publish_zero is None:
                continue
            local = self.cfg.local_inbound_name(tcfg, peer)
            try:
                self._publish_zero(local, tcfg)
                _inc(self.topic_stats[topic], "stale_zero_published")
                published.append(local)
            except Exception:
                log.exception("staleness publish on %s failed", local)
        return published

    # -- link loss ----------------------------------------------------------

    def _on_link(self, address: str, up: bool) -> None:
        peer = self.cfg.peer_by_address(address)
        if peer is None:
            return
        _inc(self.stats, "link_up_events" if up else "link_down_events")
        if up:
            # A fresh link: the latest values are worth sending again soon.
            self._wake()
            return
        if self._publish_zero is None:
            return
        for tcfg in self._in_cfg.values():
            if tcfg.on_link_loss != "publish_zero":
                continue
            if tcfg.peers and peer.name not in tcfg.peers:
                continue
            local = self.cfg.local_inbound_name(tcfg, peer)
            with self._lock:
                # This silence already has its zero.
                self._last_rx.pop((peer.address, tcfg.topic), None)
            try:
                self._publish_zero(local, tcfg)
                _inc(self.topic_stats[tcfg.topic], "link_loss_zero_published")
            except Exception:
                log.exception("link-loss publish on %s failed", local)

    # -- status -------------------------------------------------------------

    def status(self) -> Dict[str, object]:
        topics: Dict[str, Dict[str, int]] = {}
        for name, st in self.topic_stats.items():
            merged = dict(st)
            out = self.outbound.get(name)
            if out is not None:
                for k, v in out.stats.items():
                    merged["out_" + k] = v
                merged["out_pending"] = out.pending()
            topics[name] = merged
        peers: List[Dict[str, object]] = []
        for p in self.cfg.peers:
            link = self.mesh.links.get(p.address)
            peers.append(
                {
                    "name": p.name,
                    "address": p.address,
                    "link_up": bool(link and link.up),
                    "connected": bool(link and link.connected),
                    "session": bool(link and link.session),
                }
            )
        return {
            "bridge": self.cfg.name,
            "address": self.address,
            "boot": self.boot,
            "peers": peers,
            "mesh": dict(self.mesh.stats),
            "inbound": dict(self.stats),
            "topics": topics,
        }
