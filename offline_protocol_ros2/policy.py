# SPDX-License-Identifier: AGPL-3.0-only
"""Rate limiting, bounded queues, ordering and echo suppression.

Pure logic with an injected clock, so every rule here is unit tested without
ROS, the SDK or real time. The bridge node holds one :class:`OutboundTopic`
per outbound topic entry and one :class:`InboundOrder` per (peer, topic).
"""

from __future__ import annotations

import hashlib
import threading
from collections import OrderedDict, deque
from typing import Deque, Dict, List, Optional, Tuple

from .envelope import boot_epoch


class TokenBucket:
    """A token bucket: ``rate`` tokens per second, holding at most ``burst``.

    Starts full, so the first message after a quiet period goes at once.
    """

    def __init__(self, rate: float, burst: float = 1.0, now: float = 0.0) -> None:
        if rate <= 0:
            raise ValueError("rate must be positive")
        self.rate = float(rate)
        self.burst = max(1.0, float(burst))
        self._tokens = self.burst
        self._last = now

    def _refill(self, now: float) -> None:
        if now > self._last:
            self._tokens = min(self.burst, self._tokens + (now - self._last) * self.rate)
        # A clock that went backwards starts a new time line from here, so
        # the bucket refills normally instead of staying empty until the
        # clock catches up with the old reading.
        self._last = now

    def try_take(self, now: float) -> bool:
        self._refill(now)
        if self._tokens >= 1.0:
            self._tokens -= 1.0
            return True
        return False

    def next_available(self, now: float) -> float:
        """Seconds until one token is available (0 when one is now)."""
        self._refill(now)
        if self._tokens >= 1.0:
            return 0.0
        return (1.0 - self._tokens) / self.rate


class OutboundTopic:
    """What to send for one outbound topic, under its rate and size limits.

    ``latest`` keeps one slot: a newer message replaces an unsent older one,
    so a slow link always carries the most recent value and never a backlog.
    ``reliable`` keeps a FIFO of at most ``queue_depth`` messages; when it is
    full the oldest is dropped and counted. Nothing grows without bound.

    Thread-safe: ``offer`` is called from ROS callbacks, ``poll`` from the
    mesh thread.
    """

    #: With ``queue_depth: 0`` messages the rate allows wait only for the next
    #: poll. If the mesh thread is stalled (a slow send), at most this many
    #: wait; older ones are dropped and counted as ``dropped_queue_full``.
    NO_QUEUE_CAP = 16

    def __init__(
        self,
        *,
        delivery: str,
        max_rate_hz: float,
        max_message_bytes: int,
        queue_depth: int,
        now: float = 0.0,
    ) -> None:
        if delivery not in ("latest", "reliable"):
            raise ValueError(delivery)
        self.delivery = delivery
        self.max_message_bytes = max_message_bytes
        self.queue_depth = queue_depth
        self._bucket = TokenBucket(max_rate_hz, burst=1.0, now=now)
        self._latest: Optional[bytes] = None
        self._fifo: Deque[bytes] = deque()
        self._lock = threading.Lock()
        self.stats: Dict[str, int] = {
            "offered": 0,
            "sent": 0,
            "dropped_oversize": 0,
            "dropped_rate": 0,
            "replaced_latest": 0,
            "dropped_queue_full": 0,
        }

    def offer(self, data: bytes, now: float) -> bool:
        """Accepts one serialized message. Returns False if it was refused."""
        with self._lock:
            self.stats["offered"] += 1
            if len(data) > self.max_message_bytes:
                self.stats["dropped_oversize"] += 1
                return False
            if self.delivery == "latest":
                if self._latest is not None:
                    self.stats["replaced_latest"] += 1
                self._latest = data
                return True
            if self.queue_depth == 0:
                # No queue: send now if the rate allows, otherwise drop.
                if self._bucket.try_take(now):
                    if len(self._fifo) >= self.NO_QUEUE_CAP:
                        self._fifo.popleft()
                        self.stats["dropped_queue_full"] += 1
                    self._fifo.append(data)
                    return True
                self.stats["dropped_rate"] += 1
                return False
            if len(self._fifo) >= self.queue_depth:
                self._fifo.popleft()
                self.stats["dropped_queue_full"] += 1
            self._fifo.append(data)
            return True

    def poll(self, now: float) -> Tuple[List[bytes], float]:
        """Messages to send now, and seconds until the next poll is useful
        (``-1`` when nothing is waiting)."""
        out: List[bytes] = []
        with self._lock:
            if self.delivery == "latest":
                if self._latest is not None:
                    if self._bucket.try_take(now):
                        out.append(self._latest)
                        self._latest = None
                    else:
                        return out, self._bucket.next_available(now)
                return out, -1.0
            if self.queue_depth == 0:
                # Already rate-checked in offer().
                out.extend(self._fifo)
                self._fifo.clear()
                return out, -1.0
            while self._fifo and self._bucket.try_take(now):
                out.append(self._fifo.popleft())
            if self._fifo:
                return out, self._bucket.next_available(now)
            return out, -1.0

    def mark_sent(self, count: int) -> None:
        with self._lock:
            self.stats["sent"] += count

    def pending(self) -> int:
        with self._lock:
            if self.delivery == "latest":
                return 0 if self._latest is None else 1
            return len(self._fifo)

    def clear(self) -> int:
        """Drops everything waiting (used when no peer is linked)."""
        with self._lock:
            n = len(self._fifo) + (0 if self._latest is None else 1)
            self._fifo.clear()
            self._latest = None
            return n


class _RunTable:
    """Sequence numbers seen from one run (boot id) of a sender."""

    __slots__ = ("highest", "seen")

    def __init__(self) -> None:
        self.highest = -1
        self.seen: "OrderedDict[int, None]" = OrderedDict()


class InboundOrder:
    """Drops repeated and out-of-date messages for one (peer, topic).

    For ``latest`` topics a message older than one already published is
    stale and dropped. For ``reliable`` topics only exact repeats are
    dropped, and reordering is allowed.

    The sender's ``boot`` id changes each time it starts, and its sequence
    numbers start again. A small table is kept per boot id (``runs`` of them,
    the oldest forgotten first), so messages from an earlier run that the
    SDK delivers late are still checked against what was seen from that run.
    When the boot ids carry a run counter (see
    :func:`~offline_protocol_ros2.envelope.boot_epoch`) the newer run is
    known: for ``latest`` topics anything from an older run than the current
    one is stale. Without counters (0.1.0 senders) whichever run spoke last
    is treated as current.

    A run counter can also go back for good: a sender whose state directory
    was restored from a backup keeps its identity and counts again from the
    backup's value. So when ``accept`` is given the time, an older run is
    only refused while the current run has spoken within ``quiet_s``; after
    that the older run becomes the current one. Late ``latest`` values from
    an earlier run come from in-flight data (they are never stored and
    forwarded), so a few seconds covers them.
    """

    def __init__(
        self, delivery: str, window: int = 256, runs: int = 8, quiet_s: float = 5.0
    ) -> None:
        self.delivery = delivery
        self._window = window
        self._runs = max(1, runs)
        self._quiet_s = quiet_s
        self._tables: "OrderedDict[str, _RunTable]" = OrderedDict()
        self._current: Optional[str] = None
        self._current_epoch: Optional[int] = None
        self._current_heard: Optional[float] = None
        # Runs that an older run replaced after going quiet: never current
        # again, so a late message from one cannot flip back to it.
        self._retired: "OrderedDict[str, None]" = OrderedDict()

    def _table(self, boot: str) -> _RunTable:
        table = self._tables.get(boot)
        if table is None:
            table = self._tables[boot] = _RunTable()
            while len(self._tables) > self._runs:
                # Forget the oldest run, never the current one or this one.
                victim = next((k for k in self._tables if k not in (self._current, boot)), None)
                if victim is None:
                    break
                del self._tables[victim]
        return table

    def _older_than_current(self, epoch: Optional[int]) -> bool:
        return epoch is not None and self._current_epoch is not None and epoch < self._current_epoch

    def _current_is_quiet(self, now: Optional[float]) -> bool:
        if now is None or self._current_heard is None:
            return False
        # A clock that went backwards counts as quiet too.
        return not (0.0 <= now - self._current_heard <= self._quiet_s)

    def accept(self, boot: str, seq: int, now: Optional[float] = None) -> Tuple[bool, str]:
        if boot != self._current:
            epoch = boot_epoch(boot)
            if boot in self._retired or (
                self._older_than_current(epoch) and not self._current_is_quiet(now)
            ):
                # A late message from an earlier run of the sender.
                if self.delivery == "latest":
                    return False, "stale"
            else:
                if self._older_than_current(epoch) and self._current is not None:
                    self._retired[self._current] = None
                    while len(self._retired) > self._runs:
                        self._retired.popitem(last=False)
                self._current = boot
                self._current_epoch = epoch
        if boot == self._current and now is not None:
            self._current_heard = now
        table = self._table(boot)
        if seq in table.seen:
            return False, "duplicate"
        if self.delivery == "latest" and seq <= table.highest:
            return False, "stale"
        table.seen[seq] = None
        while len(table.seen) > self._window:
            table.seen.popitem(last=False)
        if seq > table.highest:
            table.highest = seq
        return True, "ok"

    def remember(self, boot: str, seq: int) -> None:
        """Marks ``seq`` from run ``boot`` as seen without accepting it, for
        what a previous run of this bridge published (read back at start).
        The current run is not changed."""
        table = self._table(boot)
        if seq in table.seen:
            return
        table.seen[seq] = None
        while len(table.seen) > self._window:
            table.seen.popitem(last=False)
        if seq > table.highest:
            table.highest = seq

    def seen(self) -> List[Tuple[str, int]]:
        """Every (boot, seq) still held, oldest run and oldest seq first."""
        return [(boot, seq) for boot, table in self._tables.items() for seq in table.seen]


class EchoFilter:
    """Recognises the bridge's own inbound publications when its outbound
    subscription on the same local topic hears them, so a topic bridged in
    both directions does not loop back to where it came from.

    Keyed by a digest of the serialized bytes; entries expire after
    ``ttl_s`` and the table is capped at ``capacity`` entries.
    """

    def __init__(self, ttl_s: float = 5.0, capacity: int = 4096) -> None:
        self.ttl_s = ttl_s
        self.capacity = capacity
        # Index each publication in time order, including identical ones.
        # Grouping by digest alone lets a fresh copy hide expired copies.
        self._entries: "OrderedDict[int, Tuple[float, Tuple[str, bytes]]]" = OrderedDict()
        self._by_key: Dict[Tuple[str, bytes], Deque[int]] = {}
        self._seq = 0
        self._lock = threading.Lock()

    @staticmethod
    def _digest(data: bytes) -> bytes:
        return hashlib.blake2b(data, digest_size=16).digest()

    def _consume(self, key: Tuple[str, bytes]) -> None:
        ids = self._by_key[key]
        del self._entries[ids.popleft()]
        if not ids:
            del self._by_key[key]

    def _expire(self, now: float) -> None:
        while self._entries:
            stamp, key = next(iter(self._entries.values()))
            if len(self._entries) <= self.capacity and now - stamp <= self.ttl_s:
                break
            self._consume(key)

    def note_published(self, topic: str, data: bytes, now: float) -> int:
        key = (topic, self._digest(data))
        with self._lock:
            self._seq += 1
            self._entries[self._seq] = (now, key)
            self._by_key.setdefault(key, deque()).append(self._seq)
            self._expire(now)
            return self._seq

    def cancel_publication(self, seq: int) -> None:
        """Undo the reservation if ROS rejected this publication."""
        with self._lock:
            entry = self._entries.pop(seq, None)
            if entry is not None:
                _, key = entry
                self._by_key[key].remove(seq)
                if not self._by_key[key]:
                    del self._by_key[key]

    def is_echo(self, topic: str, data: bytes, now: float) -> bool:
        key = (topic, self._digest(data))
        with self._lock:
            self._expire(now)
            if key not in self._by_key:
                return False
            self._consume(key)
            return True


class InboundRate:
    """Per (peer, topic) token bucket on the receiving side, so a peer that
    sends faster than this bridge's configuration allows is held to it."""

    def __init__(self, rate: float, now: float = 0.0) -> None:
        # A little slack over the configured rate so a sender at exactly the
        # same rate is not clipped by jitter on the link.
        self._bucket = TokenBucket(rate * 1.2, burst=3.0, now=now)

    def allow(self, now: float) -> bool:
        return self._bucket.try_take(now)

    def next_available(self, now: float) -> float:
        return self._bucket.next_available(now)


class ClockOffset:
    """How far a peer's wall clock is from ours, from the send times its
    envelopes carry.

    Each envelope gives ``our receive time - its send time``, which is the
    clock difference plus the one-way delay. The smallest of the recent
    samples (the last ``window_s`` seconds, at most ``max_samples``) is the
    estimate: delay only ever adds to a sample. It follows a peer clock
    that jumps ahead at once, and one that jumps back within ``window_s``.

    Our own wall clock can be stepped too (an NTP or GPS fix, an operator
    setting the date). Pass ``local_ms``, our wall clock minus our steady
    clock in milliseconds, to :meth:`add` and :meth:`peer_minus_local_ms`:
    each sample is then kept relative to our steady clock, and a step of our
    own clock shows in the estimate at once instead of after the next
    envelope from the peer.
    """

    def __init__(self, window_s: float = 60.0, max_samples: int = 64) -> None:
        self.window_s = window_s
        self.max_samples = max_samples
        # (steady time, our wall - peer stamp, our wall - steady) per sample.
        self._samples: Deque[Tuple[float, float, float]] = deque()

    def add(self, now: float, local_minus_peer_ms: float, local_ms: float = 0.0) -> None:
        self._samples.append((now, local_minus_peer_ms, local_ms))
        while self._samples and (
            len(self._samples) > self.max_samples or not (0.0 <= now - self._samples[0][0] <= self.window_s)
        ):
            self._samples.popleft()

    def peer_minus_local_ms(self, local_ms: Optional[float] = None) -> Optional[float]:
        """Positive when the peer's clock is ahead of ours; None before the
        first sample."""
        samples = self._samples.copy()  # Status is read from the ROS thread.
        if not samples:
            return None
        if local_ms is None:
            return -min(s for _, s, _ in samples)
        # Each sample's peer clock, relative to our steady clock, is
        # (our wall - steady at the time) - sample; the least delayed one
        # is the largest.
        return max(w - s for _, s, w in samples) - local_ms

