# SPDX-License-Identifier: AGPL-3.0-only
from offline_protocol_ros2.policy import (
    EchoFilter,
    InboundOrder,
    InboundRate,
    OutboundTopic,
    TokenBucket,
)


def test_token_bucket_rate():
    b = TokenBucket(10, now=0.0)
    assert b.try_take(0.0)
    assert not b.try_take(0.01)
    assert abs(b.next_available(0.01) - 0.09) < 1e-9
    assert b.try_take(0.1)
    # Over one simulated second at 1 kHz offers, only about 10 pass.
    passed = sum(b.try_take(0.1 + i / 1000) for i in range(1, 1001))
    assert 9 <= passed <= 11


def test_latest_keeps_only_newest():
    t = OutboundTopic(delivery="latest", max_rate_hz=2, max_message_bytes=100, queue_depth=0)
    assert t.offer(b"a", 0.0)
    items, wait = t.poll(0.0)
    assert items == [b"a"] and wait == -1.0
    for i in range(10):
        t.offer(bytes([i]), 0.01 * i)
    items, wait = t.poll(0.1)
    assert items == [] and 0 < wait <= 0.5
    items, _ = t.poll(0.5)
    assert items == [bytes([9])]
    assert t.stats["replaced_latest"] == 9
    assert t.pending() == 0


def test_size_limit():
    t = OutboundTopic(delivery="latest", max_rate_hz=10, max_message_bytes=4, queue_depth=0)
    assert not t.offer(b"12345", 0.0)
    assert t.offer(b"1234", 0.0)
    assert t.stats["dropped_oversize"] == 1


def test_reliable_queue_is_bounded_drop_oldest():
    t = OutboundTopic(delivery="reliable", max_rate_hz=1, max_message_bytes=100, queue_depth=3)
    for i in range(5):
        t.offer(bytes([i]), 0.0)
    assert t.stats["dropped_queue_full"] == 2
    items, wait = t.poll(0.0)
    assert items == [bytes([2])] and wait > 0
    items, _ = t.poll(1.0)
    assert items == [bytes([3])]
    items, wait = t.poll(2.0)
    assert items == [bytes([4])] and wait == -1.0


def test_reliable_without_queue_drops_over_rate():
    t = OutboundTopic(delivery="reliable", max_rate_hz=1, max_message_bytes=100, queue_depth=0)
    assert t.offer(b"a", 0.0)
    assert not t.offer(b"b", 0.1)
    assert t.stats["dropped_rate"] == 1
    assert t.poll(0.1)[0] == [b"a"]


def test_clear():
    t = OutboundTopic(delivery="reliable", max_rate_hz=1, max_message_bytes=100, queue_depth=5)
    t.offer(b"a", 0)
    t.offer(b"b", 0)
    assert t.clear() == 2 and t.pending() == 0


def test_inbound_order_latest_drops_stale_and_dupes():
    o = InboundOrder("latest")
    assert o.accept("boot1", 5) == (True, "ok")
    assert o.accept("boot1", 5) == (False, "duplicate")
    assert o.accept("boot1", 3) == (False, "stale")
    assert o.accept("boot1", 6)[0]
    # The sender restarted: its numbering starts again.
    assert o.accept("boot2", 1)[0]


def test_inbound_order_reliable_allows_reordering_but_not_dupes():
    o = InboundOrder("reliable")
    assert o.accept("b", 2)[0]
    assert o.accept("b", 1)[0]
    assert o.accept("b", 1) == (False, "duplicate")


def test_inbound_order_window_is_bounded():
    o = InboundOrder("reliable", window=10)
    for i in range(100):
        o.accept("b", i)
    assert all(len(t.seen) == 10 for t in o._tables.values())


def test_inbound_order_latest_never_goes_back_to_an_older_run():
    o = InboundOrder("latest")
    assert o.accept("1.aa", 5)[0]
    assert o.accept("2.bb", 1)[0]
    # A late value from run 1 after run 2 has spoken.
    assert o.accept("1.aa", 6) == (False, "stale")
    assert o.accept("2.bb", 2)[0]


def test_inbound_order_reliable_keeps_a_table_per_run():
    o = InboundOrder("reliable")
    assert o.accept("1.aa", 1)[0]
    assert o.accept("2.bb", 1)[0]
    assert o.accept("1.aa", 1) == (False, "duplicate")
    assert o.accept("1.aa", 2)[0]  # a run-1 message not seen yet
    assert o.accept("2.bb", 1) == (False, "duplicate")


def test_inbound_order_unordered_runs_follow_the_last_speaker():
    # 0.1.0 senders: random boot ids, no counter.
    o = InboundOrder("latest")
    assert o.accept("aaaa", 9)[0]
    assert o.accept("bbbb", 1)[0]
    assert o.accept("bbbb", 1) == (False, "duplicate")
    assert o.accept("aaaa", 9) == (False, "duplicate")


def test_inbound_order_forgets_old_runs_but_not_the_current_one():
    o = InboundOrder("reliable", runs=3)
    for n in range(1, 10):
        assert o.accept(f"{n}.x", 1)[0]
    assert len(o._tables) == 3
    assert "9.x" in o._tables


def test_echo_filter_matches_once_and_expires():
    e = EchoFilter(ttl_s=1.0)
    e.note_published("/t", b"x", 0.0)
    assert e.is_echo("/t", b"x", 0.1)
    assert not e.is_echo("/t", b"x", 0.2)
    assert not e.is_echo("/other", b"x", 0.2)
    e.note_published("/t", b"y", 0.0)
    assert not e.is_echo("/t", b"y", 2.0)


def test_echo_filter_counts_repeats():
    e = EchoFilter()
    e.note_published("/t", b"same", 0.0)
    e.note_published("/t", b"same", 0.0)
    assert e.is_echo("/t", b"same", 0.1)
    assert e.is_echo("/t", b"same", 0.1)
    assert not e.is_echo("/t", b"same", 0.1)


def test_echo_filter_capacity():
    e = EchoFilter(ttl_s=100, capacity=5)
    for i in range(50):
        e.note_published("/t", bytes([i]), 0.0)
    assert len(e._entries) <= 5


def test_inbound_rate():
    r = InboundRate(10, now=0.0)
    passed = sum(r.allow(i / 1000) for i in range(2000))
    # 2 s at 12 per second plus a burst of 3.
    assert passed <= 2 * 12 + 3 + 1
    assert passed >= 20


def test_inbound_order_latest_follows_a_sender_whose_run_counter_went_back():
    """A sender restored from a backup of its state directory (or with its
    counter file removed) keeps its identity but starts again from a lower
    run counter. Its messages must not be refused as stale for ever: once
    the run we last heard has been quiet for a few seconds, the lower run is
    taken as the current one."""
    o = InboundOrder("latest")
    assert o.accept("7.aa", 1, now=100.0)[0]
    assert o.accept("7.aa", 2, now=100.1)[0]
    # Just after run 7 spoke, a late run-3 value is still stale.
    assert o.accept("3.bb", 1, now=100.2) == (False, "stale")
    # Run 7 has been silent for a while: run 3 is the sender now.
    assert o.accept("3.bb", 2, now=120.0) == (True, "ok")
    assert o.accept("3.bb", 3, now=120.1) == (True, "ok")
    assert o.accept("3.bb", 3, now=120.2) == (False, "duplicate")
    # And a late run-7 message after that is refused while run 3 talks.
    assert o.accept("7.aa", 9, now=120.3) == (False, "stale")


def test_inbound_order_without_a_clock_keeps_the_strict_rule():
    o = InboundOrder("latest")
    assert o.accept("7.aa", 1)[0]
    assert o.accept("3.bb", 1) == (False, "stale")


def test_echo_capacity_also_bounds_repeated_identical_payloads():
    e = EchoFilter(capacity=3)
    for _ in range(100):
        e.note_published("/t", b"x", 0.0)
    assert sum(e.is_echo("/t", b"x", 0.1) for _ in range(100)) == 3


def test_refreshing_a_payload_does_not_hide_an_expired_echo():
    e = EchoFilter(ttl_s=1.0)
    e.note_published("/t", b"x", 0.0)
    e.note_published("/t", b"y", 0.5)
    e.note_published("/t", b"x", 0.8)
    assert e.is_echo("/t", b"x", 1.2)
    assert not e.is_echo("/t", b"x", 1.2)
    assert e.is_echo("/t", b"y", 1.2)
