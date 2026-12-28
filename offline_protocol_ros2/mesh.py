# SPDX-License-Identifier: AGPL-3.0-only
"""The Offline Protocol side of the bridge.

:class:`MeshLink` runs one SDK ``ProtocolManager`` on its own asyncio event
loop in a background thread, so the ROS executor and the SDK's processing
loop never block each other. It has no ROS imports: the bridge node gives it
callbacks, and the tests drive two of them directly.

Only public SDK API is used: ``ProtocolManager`` with the built-in sealed
file stores, ``PeerStreamManager`` (TCP peer streams on the LAN, the SDK's
``wifi_direct`` slot), ``send_message`` for queued delivery and
``send_message_rich(..., SendMessageOptions(ephemeral=True))`` for
latest-value delivery, which goes once over a live link and queues nothing.
"""

from __future__ import annotations

import asyncio
import logging
import os
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from .config import BridgeConfig

log = logging.getLogger("offline_protocol_ros2.mesh")

#: Send failures are logged at most this often (the first one at once).
SEND_ERROR_LOG_PERIOD_S = 60.0

_PRIORITY_NAMES = {"low": "LOW", "medium": "MEDIUM", "high": "HIGH", "critical": "CRITICAL"}


@dataclass
class LinkState:
    address: str
    connected: bool = False
    session: bool = False
    since: float = field(default_factory=time.monotonic)

    @property
    def up(self) -> bool:
        return self.connected and self.session


def _sdk():
    # Imported lazily so the pure modules (and their tests) work without it.
    import offline_protocol_sdk  # noqa: F401
    from offline_protocol_sdk import ProtocolManager
    from offline_protocol_sdk.offline_protocol import (
        EstablishmentState,
        MessagePriority,
        OverflowPolicy,
        ProtocolConfig,
        SendMessageOptions,
    )

    return ProtocolManager, ProtocolConfig, OverflowPolicy, SendMessageOptions, MessagePriority, EstablishmentState


def protocol_config(cfg: BridgeConfig, pending_ttl_ms: int = 60_000):
    _, ProtocolConfig, OverflowPolicy, *_ = _sdk()
    return ProtocolConfig(
        app_label=cfg.app_label,
        profile=cfg.name,
        ble_enabled=cfg.transport.ble,
        wifi_direct_enabled=cfg.transport.lan.enabled,
        internet_enabled=cfg.transport.relay_url is not None,
        reticulum_enabled=False,
        nostr_enabled=False,
        prefer_online=False,
        initial_ttl=5,
        encryption_enabled=True,
        auto_key_exchange=True,
        store_pending=True,
        require_encryption=True,
        max_pending_per_peer=cfg.max_pending_per_peer,
        max_pending_global=cfg.max_pending_global,
        pending_ttl_ms=pending_ttl_ms,
        overflow_policy=OverflowPolicy.DROP_OLDEST,
    )


def engine_pending_ttl_ms(cfg: BridgeConfig) -> int:
    """How long the SDK keeps an undelivered message: long enough for the
    longest ``ttl_ms`` of any reliable topic, and at least 60 s. Each message
    also carries its own topic's expiry."""
    ttls = [t.ttl_ms for t in cfg.topics if t.sends and t.delivery == "reliable"]
    return max([60_000] + ttls)


def read_store_key(cfg: BridgeConfig) -> None:
    """Fails early with a clear message when the store key is missing."""
    value = os.environ.get(cfg.store_key_env)
    if not value or not value.strip():
        raise RuntimeError(
            f"environment variable {cfg.store_key_env} is not set. It holds the 32-byte key "
            "that seals this bridge's identity on disk (generate one with: "
            "openssl rand -hex 32) and must stay the same across restarts."
        )


class MeshLink:
    """One SDK engine on a background event loop.

    ``on_message(sender_address, text)``, ``on_link(address, up)`` and
    ``on_drop(reason)`` are called on the mesh thread. ``on_drop`` reports a
    message the mesh layer refused before the bridge's rules saw it:
    ``"unknown_peer"`` (the sender is not in ``peers``) or ``"unencrypted"``.

    If the event loop ends after a successful start without :meth:`stop`
    being called, :attr:`failed` becomes true; the bridge node checks it and
    exits so that launch respawn or systemd can restart it.
    """

    def __init__(
        self,
        cfg: BridgeConfig,
        *,
        on_message: Callable[[str, str], None],
        on_link: Optional[Callable[[str, bool], None]] = None,
        on_drop: Optional[Callable[[str], None]] = None,
        pending_ttl_ms: Optional[int] = None,
    ) -> None:
        self.cfg = cfg
        self._on_message = on_message
        self._on_link = on_link
        self._on_drop = on_drop
        if pending_ttl_ms is None:
            pending_ttl_ms = engine_pending_ttl_ms(cfg)
        self._pending_ttl_ms = pending_ttl_ms
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread: Optional[threading.Thread] = None
        self._pm: Any = None
        self._ready = threading.Event()
        self._start_error: Optional[BaseException] = None
        self._stop_requested: Optional[asyncio.Event] = None
        self._main_task: Optional[asyncio.Task] = None
        self._starting = False  # Only read and written on the mesh loop.
        self._stopping = False
        #: The exception that ended the event loop after start-up, if any.
        self.failure: Optional[BaseException] = None
        self.address: Optional[str] = None
        self.links: Dict[str, LinkState] = {p.address: LinkState(p.address) for p in cfg.peers}
        self.stats: Dict[str, int] = {
            "sent": 0,
            "send_errors": 0,
            "no_link_drops": 0,
            "received": 0,
            "events_failed": 0,
            "unknown_sender": 0,
            "unencrypted_dropped": 0,
            "expired": 0,
        }
        #: The SDK's message for the last failed send, for the status topic.
        self.last_send_error: Optional[str] = None
        self._send_error_logged_at: Optional[float] = None
        self._send_errors_since_log = 0
        #: Called on the mesh thread as ``on_failed(topic, address, expired)``
        #: when the SDK gives up on a reliable message (set by the core).
        self.on_failed: Optional[Callable[[Optional[str], str, bool], None]] = None
        # message id -> (topic, peer address) of reliable sends, for
        # message_failed events; the oldest are forgotten first.
        self._sent_ids: "OrderedDict[str, tuple]" = OrderedDict()

    # -- lifecycle ----------------------------------------------------------

    def start(self, timeout: float = 60.0) -> str:
        read_store_key(self.cfg)
        self._thread = threading.Thread(target=self._run, name="offline-protocol-mesh", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            self.stop(timeout=0)
            raise RuntimeError("the Offline Protocol engine did not start in time")
        if self._start_error is not None:
            raise self._start_error
        assert self.address is not None
        return self.address

    @property
    def failed(self) -> bool:
        """True when the engine started and then stopped without stop()."""
        thread = self._thread
        return (
            self._ready.is_set()
            and self._start_error is None
            and not self._stopping
            and thread is not None
            and not thread.is_alive()
        )

    def stop(self, timeout: float = 20.0) -> None:
        self._stopping = True
        loop = self._loop
        if loop is not None and loop.is_running():
            try:
                loop.call_soon_threadsafe(self._request_stop)
            except RuntimeError:
                pass  # The loop closed between is_running and scheduling.
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout)

    def _request_stop(self) -> None:
        if self._stop_requested is None or self._stop_requested.is_set():
            return
        self._stop_requested.set()
        # During startup the engine may be awaiting a transport indefinitely.
        # Cancel that wait, but never interrupt the manager's close().
        if self._starting and self._main_task is not None:
            self._main_task.cancel()

    def _run(self) -> None:
        loop = asyncio.new_event_loop()
        self._loop = loop
        asyncio.set_event_loop(loop)
        try:
            self._main_task = loop.create_task(self._main())
            loop.run_until_complete(self._main_task)
            if self._ready.is_set() and not self._stopping:
                raise RuntimeError("the Offline Protocol engine stopped unexpectedly")
        except BaseException as exc:  # reported to start() if it was waiting
            if not self._ready.is_set():
                self._start_error = exc
                self._ready.set()
            elif not self._stopping:
                self.failure = exc
                log.error("the Offline Protocol engine stopped: %r", exc)
        finally:
            try:
                loop.run_until_complete(loop.shutdown_asyncgens())
            finally:
                loop.close()

    async def _main(self) -> None:
        ProtocolManager, *_ = _sdk()
        self._stop_requested = asyncio.Event()
        if self._stopping:
            raise RuntimeError("engine startup was stopped")
        state = Path(self.cfg.state_dir)
        (state / "mls").mkdir(parents=True, exist_ok=True)
        (state / "state").mkdir(parents=True, exist_ok=True)
        try:
            os.chmod(state, 0o700)
        except OSError:
            pass
        pm = ProtocolManager(
            protocol_config(self.cfg, self._pending_ttl_ms),
            event_handler=self._handle_event,
            store_key_env=self.cfg.store_key_env,
            mls_root=state / "mls",
            state_root=state / "state",
        )
        self._pm = pm
        try:
            if self._stopping:
                raise RuntimeError("engine startup was stopped")
            self._starting = True
            await pm.start()
            lan = self.cfg.transport.lan
            if pm.peer_stream is not None:
                peers: List[str] = []
                for p in self.cfg.peers:
                    if p.endpoint:
                        # Pinning the address means a stream is only accepted
                        # from the identity we expect at that endpoint.
                        peers.append(f"{p.address}@{p.endpoint}")
                pm.peer_stream.configure(
                    listen_host=lan.listen_host,
                    listen_port=lan.listen_port,
                    peers=peers,
                    advertise=lan.advertise,
                    discover=lan.discover,
                )
                await pm.peer_stream.start()
            if pm.internet is not None and self.cfg.transport.relay_url:
                pm.internet.configure(server_url=self.cfg.transport.relay_url)
                await pm.internet.start()
            if pm.ble is not None:
                await pm.ble.start()
            if pm.ble_peripheral is not None:
                await pm.ble_peripheral.start()
            self._starting = False
            self.address = pm.local_address
            self._ready.set()
            watcher = asyncio.ensure_future(self._watch_links())
            try:
                await self._stop_requested.wait()
            finally:
                watcher.cancel()
        finally:
            self._starting = False
            try:
                await pm.close()
            except Exception:
                log.exception("closing the engine failed")

    @property
    def listen_port(self) -> Optional[int]:
        if self._pm is None or self._pm.peer_stream is None:
            return None
        return self._pm.peer_stream.listen_port

    # -- link state ---------------------------------------------------------

    async def _watch_links(self) -> None:
        *_, EstablishmentState = _sdk()
        period = self.cfg.link_check_period_s
        while True:
            try:
                connected = set()
                if self._pm.peer_stream is not None:
                    connected.update(self._pm.peer_stream.connected_peers())
                for address, link in self.links.items():
                    was_up = link.up
                    link.connected = address in connected or self._ble_linked(address)
                    try:
                        st = self._pm.protocol.get_establishment_state(address)
                        link.session = st == EstablishmentState.SESSION_CONFIRMED
                    except Exception:
                        link.session = False
                    if link.up != was_up:
                        link.since = time.monotonic()
                        log.info("link to %s is %s", address, "up" if link.up else "down")
                        if self._on_link is not None:
                            try:
                                self._on_link(address, link.up)
                            except Exception:
                                log.exception("link callback failed")
            except Exception:
                log.exception("link check failed")
            self._sample_sdk_queues()
            await asyncio.sleep(period)

    def _sample_sdk_queues(self) -> None:
        """The SDK's own queue sizes, for the status topic."""
        protocol = getattr(self._pm, "protocol", None)
        for key, getter in (("sdk_pending_acks", "get_pending_ack_count"),
                            ("sdk_retry_queue", "get_retry_queue_size")):
            try:
                self.stats[key] = int(getattr(protocol, getter)())
            except Exception:
                pass

    def _ble_linked(self, address: str) -> bool:
        try:
            return address in self._pm.get_known_ble_peers()
        except Exception:
            return False

    def link_up(self, address: str) -> bool:
        link = self.links.get(address)
        return bool(link and link.up)

    # -- events -------------------------------------------------------------

    def _handle_event(self, event: Dict[str, Any]) -> None:
        etype = event.get("type")
        if etype == "message_received":
            sender = event.get("sender") or event.get("sender_id")
            content = event.get("content")
            if not isinstance(sender, str) or not isinstance(content, str):
                return
            if self.cfg.peer_by_address(sender) is None:
                # Not a configured peer: never handed to ROS.
                self.stats["unknown_sender"] += 1
                self._dropped("unknown_peer")
                return
            if event.get("encrypted") is False:
                self.stats["unencrypted_dropped"] += 1
                self._dropped("unencrypted")
                return
            self.stats["received"] += 1
            try:
                self._on_message(sender, content)
            except Exception:
                log.exception("inbound handler failed")
        elif etype == "message_failed":
            self.stats["events_failed"] += 1
            expired = "expired" in str(event.get("reason", "")).lower()
            if expired:
                self.stats["expired"] += 1
            topic, address = self._sent_ids.pop(str(event.get("message_id")), (None, ""))
            if self.on_failed is not None and address:
                try:
                    self.on_failed(topic, address, expired)
                except Exception:
                    log.exception("failure callback failed")

    def _dropped(self, reason: str) -> None:
        if self._on_drop is not None:
            try:
                self._on_drop(reason)
            except Exception:
                log.exception("drop callback failed")

    # -- sending ------------------------------------------------------------

    def call_soon(self, fn: Callable[[], None]) -> bool:
        """Runs ``fn`` on the mesh thread. False if the loop is not running."""
        loop = self._loop
        if loop is None or not loop.is_running():
            return False
        try:
            loop.call_soon_threadsafe(fn)
        except RuntimeError:  # closed between the check and the call
            return False
        return True

    def call_later(self, delay: float, fn: Callable[[], None]) -> bool:
        loop = self._loop
        if loop is None or not loop.is_running():
            return False
        try:
            loop.call_soon_threadsafe(loop.call_later, delay, fn)
        except RuntimeError:
            return False
        return True

    def send(
        self,
        address: str,
        text: str,
        *,
        delivery: str,
        priority: str = "medium",
        ttl_ms: int = 0,
        topic: Optional[str] = None,
    ) -> bool:
        """Sends one envelope to one peer. Must run on the mesh thread.

        ``latest``: an ephemeral send, only when the link is up; otherwise
        dropped and counted, so nothing piles up while the link is down.
        ``reliable``: a normal SDK send, queued by the SDK (bounded by
        ``max_pending_per_peer`` with drop-oldest) until the peer is
        reachable or ``ttl_ms`` passes.
        """
        _, _, _, SendMessageOptions, MessagePriority, _ = _sdk()
        prio = getattr(MessagePriority, _PRIORITY_NAMES[priority])
        try:
            if delivery == "latest":
                if not self.link_up(address):
                    self.stats["no_link_drops"] += 1
                    return False
                self._pm.protocol.send_message_rich(
                    address, text, SendMessageOptions(priority=prio, ephemeral=True)
                )
            else:
                expires = int(time.time() * 1000) + ttl_ms if ttl_ms > 0 else None
                mid = self._pm.protocol.send_message_rich(
                    address,
                    text,
                    SendMessageOptions(priority=prio, expires_at_ms=expires),
                )
                if isinstance(mid, str):
                    self._sent_ids[mid] = (topic, address)
                    while len(self._sent_ids) > 8192:
                        self._sent_ids.popitem(last=False)
            self.stats["sent"] += 1
            return True
        except Exception as exc:
            self.stats["send_errors"] += 1
            self._send_failed(address, exc)
            return False

    def _store_problem(self) -> Optional[str]:
        path = self.cfg.state_dir
        try:
            st = os.statvfs(path)
            if st.f_bavail * st.f_frsize < 64 * 1024:
                return f"the file system of the state directory {path} is full"
            if not os.access(path, os.W_OK):
                return f"the state directory {path} is not writable"
        except (OSError, AttributeError):
            pass
        return None

    def _send_failed(self, address: str, exc: BaseException) -> None:
        # A failing store (a full or read-only disk) makes every send fail
        # while the process stays up: say so, but not once per message.
        text = f"{type(exc).__name__}: {exc}".strip()[:300]
        self._send_errors_since_log += 1
        now = time.monotonic()
        if self._send_error_logged_at is None or now - self._send_error_logged_at >= SEND_ERROR_LOG_PERIOD_S:
            problem = self._store_problem()
            if problem:
                # The SDK reports a store it cannot write as an encryption
                # failure; name the likely cause.
                text = f"{text} ({problem})"
            self.last_send_error = text
            log.warning("sending to %s failed: %s (%d failed since the last report)",
                        address, text, self._send_errors_since_log)
            self._send_error_logged_at = now
            self._send_errors_since_log = 0
