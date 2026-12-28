# SPDX-License-Identifier: AGPL-3.0-only
"""The bridge's rules, independent of ROS.

:class:`BridgeCore` decides what crosses the mesh and what is published
locally. The ROS node (``bridge_node.py``) only adapts it to rclpy: it hands
serialized messages from local subscriptions to :meth:`BridgeCore.on_local`
and gives the core three callbacks to publish, validate and build a default
message. Tests drive two cores over a real SDK link with fake callbacks.
"""

from __future__ import annotations

import logging
import math
import os
import secrets
import threading
import time
from collections import deque
from pathlib import Path
from typing import Callable, Deque, Dict, List, Optional, Tuple

from .config import RESERVED_PREFIX, BridgeConfig, PeerConfig, TopicConfig, effective_qos
from .delivered import DeliveredRecord
from .envelope import Envelope, EnvelopeError, decode, is_envelope
from .mesh import MeshLink
from .policy import ClockOffset, EchoFilter, InboundOrder, InboundRate, OutboundTopic

log = logging.getLogger("offline_protocol_ros2.core")

PublishFn = Callable[[str, TopicConfig, bytes], None]
ValidateFn = Callable[[TopicConfig, bytes], bool]
ZeroFn = Callable[[str, TopicConfig], None]


#: The clock beacon: an envelope on this reserved topic, sent ephemerally to
#: each linked peer when the link comes up and every BEACON_PERIOD_S. It
#: carries only the sender's wall clock (``ts``). Bridges before 0.1.2 drop
#: it as an unlisted topic.
CLOCK_TOPIC = RESERVED_PREFIX + "/clock"
CLOCK_TYPE = "offline_protocol_ros2/clock"
BEACON_PERIOD_S = 10.0
#: How often a reliable message the SDK refused is tried again.
RESEND_PERIOD_S = 1.0
#: The fewest refused reliable messages kept per topic (else queue_depth).
RESEND_MIN_KEEP = 64
#: Most bytes of over-rate reliable messages held for one (peer, topic).
HOLD_BYTES_MAX = 16 * 1024 * 1024
#: A peer clock this far from ours is reported in the log.
CLOCK_WARN_MS = 2000.0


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
        has_subscribers: Optional[Callable[[str], bool]] = None,
        clock: Callable[[], float] = time.monotonic,
        wall: Callable[[], float] = time.time,
        mesh_factory: Callable[..., MeshLink] = MeshLink,
    ) -> None:
        self.cfg = cfg
        self._publish = publish
        self._validate = validate
        self._publish_zero = publish_zero
        self._has_subscribers = has_subscribers
        self._started_at: Optional[float] = None
        self._clock = clock
        self._wall = wall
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
        self._held: Dict[Tuple[str, str], Deque[Tuple[PeerConfig, Envelope]]] = {}
        self._held_bytes: Dict[Tuple[str, str], int] = {}
        self.topic_stats: Dict[str, Dict[str, int]] = {}
        #: Reliable envelopes the SDK refused (for example, its store is on
        #: a full disk), per (topic, peer address), oldest first:
        #: (peer, text, give up at, [counted in out_sent]).
        self._resend: Dict[Tuple[str, str], Deque[Tuple[PeerConfig, str, Optional[float], List[bool]]]] = {}
        self._resend_at = 0.0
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
        self._zero_warned: Dict[Tuple[str, str], float] = {}
        stale = [t.stale_after_ms for t in cfg.topics if t.receives and t.stale_after_ms > 0]
        self._stale_period: Optional[float] = (
            min(0.25, max(0.02, min(stale) / 1000.0 / 5.0)) if stale else None
        )
        # Transient-local outbound topics keep the envelopes they last sent
        # (the QoS depth) and send them again to a peer whose link comes
        # up, so a latched value reaches a peer that restarted or was not
        # linked when it was published.
        self._retained: Dict[str, Deque[str]] = {}
        for t in cfg.topics:
            if t.sends:
                q = effective_qos(t, "sub")
                if q.durability == "transient_local":
                    self._retained[t.topic] = deque(maxlen=max(1, q.depth))
        self._clocks: Dict[str, ClockOffset] = {}
        self._clock_warned: Dict[str, Tuple[float, float]] = {}
        self._expiry_warned: Dict[str, float] = {}
        self._mismatch_log: Dict[Tuple[str, str], Tuple[Optional[float], int]] = {}
        self.mesh = mesh_factory(
            cfg, on_message=self._on_mesh_message, on_link=self._on_link, on_drop=self._on_mesh_drop
        )
        self.mesh.on_failed = self._on_mesh_failed
        self.address: Optional[str] = None
        #: Reliable messages published, kept across restarts (see delivered.py).
        self.delivered = DeliveredRecord(cfg.state_dir, clock=clock)

    # -- lifecycle ----------------------------------------------------------

    def start(self) -> str:
        # Before the mesh starts: the SDK may hand over messages at once.
        self._load_delivered()
        self.address = self.mesh.start()
        self.boot = next_boot_id(self.cfg.state_dir)
        self._started_at = self._clock()
        if self._stale_period is not None:
            self.mesh.call_later(self._stale_period, self._stale_tick)
        self.mesh.call_later(BEACON_PERIOD_S, self._beacon_tick)
        return self.address

    def stop(self) -> None:
        self.mesh.stop()
        self.delivered.close()

    @staticmethod
    def _recorded(tcfg: TopicConfig) -> bool:
        """Whether published messages of an inbound topic are recorded across
        restarts: ``reliable`` ones, except transient-local topics. Their
        sender replays the last envelopes when the link comes up, and after
        this bridge restarts its new publisher has not published them, so a
        late subscriber here needs them again."""
        return tcfg.delivery == "reliable" and effective_qos(tcfg, "pub").durability != "transient_local"

    def _load_delivered(self) -> None:
        """Marks what the previous run published on reliable topics as seen,
        so the SDK handing it over again after a restart is a duplicate."""
        peers = {p.address for p in self.cfg.peers}
        n = 0
        for address, topic, boot, seq in self.delivered.load():
            tcfg = self._in_cfg.get(topic)
            if address not in peers or tcfg is None or not self._recorded(tcfg):
                continue
            key = (address, topic)
            order = self._order.get(key)
            if order is None:
                order = self._order[key] = InboundOrder(tcfg.delivery)
            order.remember(boot, seq)
            n += 1
        if n:
            log.info("%d reliable messages published by the previous run are known", n)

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
        now = self._clock()
        resend_wait = self._resend_kept(now)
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
                    retained = self._retained.get(topic)
                    if retained is not None:
                        retained.append(text)
                    sent_any = False
                    counted = [False]
                    for peer in peers:
                        kept = self._resend.get((topic, peer.address))
                        if kept:
                            # Behind messages the SDK refused, in order.
                            self._keep(tcfg, peer, text, now, counted)
                            continue
                        ok = self._send(peer, tcfg, text)
                        if ok:
                            sent_any = True
                            _inc(self.topic_stats[topic], "sent")
                        elif tcfg.delivery == "reliable":
                            self._keep(tcfg, peer, text, now, counted)
                        else:
                            _inc(self.topic_stats[topic], "not_sent_no_link_or_error")
                    if sent_any:
                        counted[0] = True
                        out.mark_sent(1)
            if wait >= 0 and (next_wait < 0 or wait < next_wait):
                next_wait = wait
        if self._resend_at > now and any(self._resend.values()):
            resend_wait = self._resend_at - now
        if resend_wait >= 0 and (next_wait < 0 or resend_wait < next_wait):
            next_wait = resend_wait
        if next_wait >= 0:
            # An immediate wake does not consume an outstanding timer. Only
            # the mesh thread schedules and fires these callbacks.
            due = now + max(next_wait, 0.001)
            if self._timer_at is not None and self._timer_at <= due:
                return

            def timed_flush() -> None:
                if self._timer_at == due:
                    self._timer_at = None
                    self._flush()

            if self.mesh.call_later(max(due - self._clock(), 0.001), timed_flush):
                self._timer_at = due

    def _keep(self, tcfg: TopicConfig, peer: PeerConfig, text: str, now: float, counted: List[bool]) -> None:
        """Keeps a reliable envelope the SDK refused, to try again."""
        if not any(self._resend.values()):
            self._resend_at = now + RESEND_PERIOD_S
        kept = self._resend.setdefault((tcfg.topic, peer.address), deque())
        give_up = now + tcfg.ttl_ms / 1000.0 if tcfg.ttl_ms > 0 else None
        kept.append((peer, text, give_up, counted))
        stats = self.topic_stats[tcfg.topic]
        _inc(stats, "send_failed_kept")
        while len(kept) > max(tcfg.queue_depth, RESEND_MIN_KEEP if tcfg.queue_depth == 0 else 0):
            kept.popleft()
            _inc(stats, "send_failed_dropped")

    def _resend_kept(self, now: float) -> float:
        """Tries the kept envelopes again, oldest first, stopping at the
        first one the SDK still refuses. Returns -1 when none are left,
        else the seconds until the next try."""
        if not any(self._resend.values()):
            return -1.0
        if now < self._resend_at:
            # Once a second however often the pump runs.
            return self._resend_at - now
        self._resend_at = now + RESEND_PERIOD_S
        left = False
        for (topic, _), kept in self._resend.items():
            if not kept:
                continue
            tcfg = self._out_cfg[topic]
            stats = self.topic_stats[topic]
            while kept:
                peer, text, give_up, counted = kept[0]
                # A previous SDK write in this loop may have blocked.
                remaining = None if give_up is None else int((give_up - self._clock()) * 1000)
                if remaining is not None and remaining <= 0:
                    kept.popleft()
                    _inc(stats, "send_failed_dropped")
                    continue
                if not self._send(peer, tcfg, text, remaining):
                    break
                kept.popleft()
                _inc(stats, "resent")
                _inc(stats, "sent")
                if not counted[0]:
                    counted[0] = True
                    self.outbound[topic].mark_sent(1)
            left = left or bool(kept)
        return RESEND_PERIOD_S if left else -1.0

    def _send(
        self, peer: PeerConfig, tcfg: TopicConfig, text: str, remaining_ms: Optional[int] = None
    ) -> bool:
        ttl = tcfg.ttl_ms if remaining_ms is None else remaining_ms
        if tcfg.delivery == "reliable" and ttl > 0:
            # The receiving SDK drops a message whose expiry has passed by
            # its own clock. When the peer's clock is ahead of ours, move the
            # expiry by that much, so the message lives ttl_ms by the
            # receiver's clock as well as ours.
            ahead = self.peer_clock_ahead_ms(peer.address)
            if ahead > 0:
                ttl += int(ahead)
                _inc(self.topic_stats[tcfg.topic], "ttl_moved_for_peer_clock")
        return self.mesh.send(
            peer.address,
            text,
            delivery=tcfg.delivery,
            priority=tcfg.priority,
            ttl_ms=ttl,
            topic=tcfg.topic,
        )

    # -- peer clocks ----------------------------------------------------------

    def _local_wall_minus_mono_ms(self) -> float:
        """Our wall clock minus our steady clock. It changes only when our
        own wall clock is stepped, which the peer clock estimates must
        follow at once rather than at the peer's next envelope."""
        return self._wall() * 1000.0 - self._clock() * 1000.0

    def peer_clock_ahead_ms(self, address: str) -> float:
        value = self.peer_clock_offset_ms(address)
        return max(0.0, value) if value is not None else 0.0

    def peer_clock_offset_ms(self, address: str) -> Optional[float]:
        est = self._clocks.get(address)
        return est.peer_minus_local_ms(self._local_wall_minus_mono_ms()) if est is not None else None

    def _note_clock(self, peer: PeerConfig, env: Envelope) -> None:
        if env.stamp_ns <= 0:
            return
        sample = self._wall() * 1000.0 - env.stamp_ns / 1e6
        if abs(sample) > 10 * 365 * 86400 * 1000.0:
            return
        now = self._clock()
        est = self._clocks.get(peer.address)
        if est is None:
            est = self._clocks[peer.address] = ClockOffset()
        local = self._local_wall_minus_mono_ms()
        est.add(now, sample, local)
        offset = est.peer_minus_local_ms(local)
        if offset is None or abs(offset) < CLOCK_WARN_MS:
            return
        last = self._clock_warned.get(peer.address)
        if last is not None and (now - last[0] < 60.0 or abs(offset - last[1]) < CLOCK_WARN_MS):
            return
        self._clock_warned[peer.address] = (now, offset)
        log.warning(
            "the clock of peer %s is %.1f s %s ours. reliable topics with ttl_ms are "
            "adjusted for it; sync the clocks (for example chrony between the machines) "
            "to keep expiry exact",
            peer.name,
            abs(offset) / 1000.0,
            "ahead of" if offset > 0 else "behind",
        )

    def _beacon(self, peer: PeerConfig) -> None:
        env = Envelope(
            origin=self.cfg.name,
            boot=self.boot,
            seq=0,
            topic=CLOCK_TOPIC,
            type=CLOCK_TYPE,
            stamp_ns=int(self._wall() * 1e9),
            data=b"",
        )
        if self.mesh.send(peer.address, env.encode(), delivery="latest", priority="low", ttl_ms=0):
            _inc(self.stats, "clock_beacons_sent")

    def _beacon_tick(self) -> None:
        try:
            for peer in self.cfg.peers:
                link = self.mesh.links.get(peer.address)
                if link is not None and link.up:
                    self._beacon(peer)
        except Exception:
            log.exception("clock beacon failed")
        self.mesh.call_later(BEACON_PERIOD_S, self._beacon_tick)

    def _on_mesh_failed(self, topic: Optional[str], address: str, expired: bool) -> None:
        if topic in self.topic_stats:
            _inc(self.topic_stats[topic], "expired_undelivered" if expired else "failed_undelivered")
        link = self.mesh.links.get(address)
        if not expired or link is None or not link.up:
            return
        now = self._clock()
        if now - self._expiry_warned.get(address, -1e9) < 60.0:
            return
        self._expiry_warned[address] = now
        peer = self.cfg.peer_by_address(address)
        log.warning(
            "reliable messages on %s to %s expired although the link is up: the link is slower "
            "than ttl_ms allows, or the peer's clock is far ahead of ours (see clock_offset_ms "
            "in the status topic)",
            topic,
            peer.name if peer else address,
        )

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
        self._note_clock(peer, env)
        if env.topic == CLOCK_TOPIC:
            _inc(self.stats, "clock_beacons_received")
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
            self._warn_type_mismatch(peer, tcfg, env)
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
        held = self._held.get(key)
        waiting = tcfg.delivery == "reliable" and self._waiting_for_subscribers(
            self.cfg.local_inbound_name(tcfg, peer), now
        )
        if held or waiting or not rate.allow(now):
            if tcfg.delivery != "reliable":
                self._drop(env.topic, "rate")
                return False
            return self._hold(key, peer, tcfg, env, now, waiting)
        return self._deliver(peer, tcfg, env, now)

    #: Seconds between checks for a subscriber while reliable messages wait.
    SUBSCRIBER_POLL_S = 0.05

    def _waiting_for_subscribers(self, local: str, now: float) -> bool:
        """True while, just after start, the publisher for ``local`` has no
        subscriber yet. A restarted bridge gets the SDK's backlog of reliable
        messages within a second, before DDS discovery has matched its new
        publishers with the local subscribers; published then, the backlog
        would be lost. So for at most ``startup_hold_s`` it waits."""
        hold = self.cfg.startup_hold_s
        if self._has_subscribers is None or hold <= 0:
            return False
        # The mesh can deliver messages before start() returns. The full
        # discovery interval still applies once the bridge is ready.
        if self._started_at is not None and not (0.0 <= now - self._started_at < hold):
            return False
        try:
            return not self._has_subscribers(local)
        except Exception:
            return False

    #: Seconds between two log lines about the same (peer, topic) type mismatch.
    MISMATCH_LOG_PERIOD_S = 60.0

    def _warn_type_mismatch(self, peer: PeerConfig, tcfg: TopicConfig, env: Envelope) -> None:
        """One log line per (peer, topic) a minute, however many arrive: a
        misconfigured peer would otherwise write one line per message."""
        key = (peer.address, tcfg.topic)
        now = self._clock()
        last, count = self._mismatch_log.get(key, (None, 0))
        count += 1
        if last is not None and 0.0 <= now - last < self.MISMATCH_LOG_PERIOD_S:
            self._mismatch_log[key] = (last, count)
            return
        self._mismatch_log[key] = (now, 0)
        log.warning(
            "dropped %s from %s: type %s, expected %s (%d dropped since the last report)",
            env.topic, peer.name, env.type[:120], tcfg.type, count,
        )

    def hold_limit(self, tcfg: TopicConfig) -> int:
        """How many over-rate ``reliable`` messages one (peer, topic) may
        have waiting: a returning peer's whole SDK backlog
        (``max_pending_per_peer``), or five seconds at the topic's rate if
        that is more."""
        return max(3, self.cfg.max_pending_per_peer, math.ceil(tcfg.max_rate_hz * 5))

    def _hold(
        self, key, peer: PeerConfig, tcfg: TopicConfig, env: Envelope, now: float, waiting: bool = False
    ) -> bool:
        """A ``reliable`` message over the receiving rate waits (in order)
        and is published when the rate allows, instead of being lost. A peer
        that reconnects after an outage delivers its backlog in one burst.
        Just after start it also waits for a local subscriber (``waiting``)."""
        held = self._held.setdefault(key, deque())
        size = self._held_bytes.get(key, 0)
        if len(held) >= self.hold_limit(tcfg) or size + len(env.data) > HOLD_BYTES_MAX:
            self._drop(env.topic, "rate")
            return False
        held.append((peer, env))
        self._held_bytes[key] = size + len(env.data)
        _inc(self.topic_stats[env.topic], "in_held_for_subscribers" if waiting else "in_held_for_rate")
        if len(held) == 1:
            wait = self._in_rate[key].next_available(now)
            if waiting:
                wait = max(wait, self.SUBSCRIBER_POLL_S)
            self.mesh.call_later(max(wait, 0.001), lambda key=key: self._release(key))
        return False

    def _release(self, key) -> None:
        """Runs on the mesh thread: publishes held messages as the rate allows."""
        held = self._held.get(key)
        if not held:
            return
        now = self._clock()
        rate = self._in_rate[key]
        waiting = False
        while held:
            peer, env = held[0]
            tcfg = self._in_cfg.get(env.topic)
            if tcfg is not None and self._waiting_for_subscribers(
                self.cfg.local_inbound_name(tcfg, peer), now
            ):
                waiting = True
                break
            if not rate.allow(now):
                break
            held.popleft()
            self._held_bytes[key] = max(0, self._held_bytes.get(key, 0) - len(env.data))
            if tcfg is not None:
                try:
                    self._deliver(peer, tcfg, env, now)
                except Exception:
                    log.exception("publishing a held message failed")
        if held:
            wait = self.SUBSCRIBER_POLL_S if waiting else rate.next_available(now)
            self.mesh.call_later(max(wait, 0.001), lambda key=key: self._release(key))
        else:
            self._held.pop(key, None)
            self._held_bytes.pop(key, None)

    def held_count(self) -> int:
        return sum(len(q) for q in list(self._held.values()))

    def _deliver(self, peer: PeerConfig, tcfg: TopicConfig, env: Envelope, now: float) -> bool:
        if tcfg.validate and self._validate is not None and not self._validate(tcfg, env.data):
            self._drop(env.topic, "invalid_payload")
            return False
        local = self.cfg.local_inbound_name(tcfg, peer)
        # Our own outbound subscription on this name (if any) will hear this
        # publication: remember it so it is not sent back.
        echo_id = self.echo.note_published(local, env.data, now) if local in self.outbound else None
        try:
            self._publish(local, tcfg, env.data)
        except Exception:
            if echo_id is not None:
                self.echo.cancel_publication(echo_id)
            self._drop(env.topic, "publish_error")
            log.exception("publishing %s failed", local)
            return False
        _inc(self.topic_stats[env.topic], "published")
        if self._recorded(tcfg):
            self.delivered.record(peer.address, env.topic, env.boot, env.seq)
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
        published: List[str] = []
        for address, topic in due:
            peer = self.cfg.peer_by_address(address)
            tcfg = self._in_cfg[topic]
            if peer is not None and self._try_zero(peer, tcfg, "stale_zero_published"):
                published.append(self.cfg.local_inbound_name(tcfg, peer))
        return published

    def _try_zero(self, peer: PeerConfig, tcfg: TopicConfig, counter: str) -> bool:
        if self._publish_zero is None:
            return False
        key = (peer.address, tcfg.topic)
        local = self.cfg.local_inbound_name(tcfg, peer)
        try:
            self._publish_zero(local, tcfg)
        except Exception:
            _inc(self.topic_stats[tcfg.topic], "zero_publish_errors")
            # The watchdog may retry every 20 ms during a sustained failure.
            now = self._clock()
            last = self._zero_warned.get(key)
            if last is None or not 0 <= now - last < 60.0:
                self._zero_warned[key] = now
                log.exception("publishing a zero on %s failed", local)
            return False
        with self._lock:
            self._last_rx.pop(key, None)
        self._zero_warned.pop(key, None)
        _inc(self.topic_stats[tcfg.topic], counter)
        return True

    # -- link loss ----------------------------------------------------------

    def _on_link(self, address: str, up: bool) -> None:
        peer = self.cfg.peer_by_address(address)
        if peer is None:
            return
        _inc(self.stats, "link_up_events" if up else "link_down_events")
        if up:
            self._beacon(peer)
            self._replay(peer)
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
            self._try_zero(peer, tcfg, "link_loss_zero_published")

    def _replay(self, peer: PeerConfig) -> None:
        """Sends a transient-local topic's retained envelopes to a peer whose
        link just came up. They keep their run and sequence numbers, so a
        receiver that already has them drops them as repeats."""
        for topic, retained in self._retained.items():
            tcfg = self._out_cfg[topic]
            if tcfg.peers and peer.name not in tcfg.peers:
                continue
            for text in list(retained):
                if self._send(peer, tcfg, text):
                    _inc(self.topic_stats[topic], "replayed_on_link_up")

    # -- status -------------------------------------------------------------

    def status(self) -> Dict[str, object]:
        topics: Dict[str, Dict[str, int]] = {}
        for name, st in self.topic_stats.items():
            merged = dict(st)
            # A snapshot: the mesh thread changes _held while this runs.
            held = sum(len(q) for (_, t), q in list(self._held.items()) if t == name)
            if held:
                merged["in_held_now"] = held
            out = self.outbound.get(name)
            if out is not None:
                for k, v in out.stats.items():
                    merged["out_" + k] = v
                merged["out_pending"] = out.pending()
                if out.delivery == "reliable":
                    merged["send_failed_waiting"] = sum(
                        len(kept) for (t, _), kept in list(self._resend.items()) if t == name)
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
                    "clock_offset_ms": (
                        None if self.peer_clock_offset_ms(p.address) is None
                        else round(self.peer_clock_offset_ms(p.address))
                    ),
                }
            )
        return {
            "bridge": self.cfg.name,
            "address": self.address,
            "boot": self.boot,
            "peers": peers,
            "mesh": dict(self.mesh.stats, last_send_error=getattr(self.mesh, "last_send_error", None)),
            "inbound": dict(self.stats, **(
                {"delivered_record_errors": self.delivered.errors} if self.delivered.errors else {})),
            "topics": topics,
        }
