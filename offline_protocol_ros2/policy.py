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


class InboundOrder:
    """Drops repeated and out-of-date messages for one (peer, topic).

    For ``latest`` topics a message older than one already published is
    stale and dropped. For ``reliable`` topics only exact repeats are
    dropped. A new ``boot`` id from the sender (it restarted) resets the
    sequence.
    """

    def __init__(self, delivery: str, window: int = 256) -> None:
        self.delivery = delivery
        self._boot: Optional[str] = None
        self._highest = -1
        self._seen: "OrderedDict[int, None]" = OrderedDict()
        self._window = window

    def accept(self, boot: str, seq: int) -> Tuple[bool, str]:
        if boot != self._boot:
            self._boot = boot
            self._highest = -1
            self._seen.clear()
        if seq in self._seen:
            return False, "duplicate"
        if self.delivery == "latest" and seq <= self._highest:
            return False, "stale"
        self._seen[seq] = None
        while len(self._seen) > self._window:
            self._seen.popitem(last=False)
        if seq > self._highest:
            self._highest = seq
        return True, "ok"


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
        self._entries: "OrderedDict[Tuple[str, bytes], List[float]]" = OrderedDict()
        self._lock = threading.Lock()

    @staticmethod
    def _digest(data: bytes) -> bytes:
        return hashlib.blake2b(data, digest_size=16).digest()

    def _expire(self, now: float) -> None:
        while self._entries:
            key, stamps = next(iter(self._entries.items()))
            while stamps and now - stamps[0] > self.ttl_s:
                stamps.pop(0)
            if stamps:
                break
            self._entries.popitem(last=False)
        while len(self._entries) > self.capacity:
            self._entries.popitem(last=False)

    def note_published(self, topic: str, data: bytes, now: float) -> None:
        key = (topic, self._digest(data))
        with self._lock:
            stamps = self._entries.pop(key, [])
            stamps.append(now)
            self._entries[key] = stamps
            self._expire(now)

    def is_echo(self, topic: str, data: bytes, now: float) -> bool:
        key = (topic, self._digest(data))
        with self._lock:
            self._expire(now)
            stamps = self._entries.get(key)
            if not stamps:
                return False
            stamps.pop(0)
            if not stamps:
                del self._entries[key]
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
