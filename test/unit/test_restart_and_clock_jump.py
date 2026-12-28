# SPDX-License-Identifier: AGPL-3.0-only
"""Two bugs the network-impairment tests found, reproduced with a fake mesh
and fake clocks.

1. A restarted bridge got the SDK's backlog of reliable messages within a
   second of starting and published it before the local subscribers had
   discovered its new publishers, so DDS dropped most of it (39 of 50 events
   in test_kill_and_restart_each_side_mid_traffic). Reliable messages now
   wait, for at most ``bridge.startup_hold_s``, until the publisher has a
   subscriber.

2. After this machine's own wall clock jumped, the peer clock estimate kept
   the old offset until the next envelope from that peer arrived, so a
   reliable message sent in between got the wrong expiry and the receiver
   dropped it as expired (19 of 20 acks in
   test_clock_skew_and_a_clock_that_goes_backwards).
"""

import copy

import pytest

from offline_protocol_ros2.config import ConfigError, parse_config
from offline_protocol_ros2.core import BridgeCore
from offline_protocol_ros2.envelope import Envelope
from offline_protocol_ros2.policy import ClockOffset

A = "off1q9c86j2ltxduygvwp89kg26wpxv5rrhc45n53kcl"


class Link:
    up = connected = session = True


class Mesh:
    def __init__(self, cfg, on_message, on_link, on_drop=None):
        self.on_message = on_message
        self.on_link = on_link
        self.links = {p.address: Link() for p in cfg.peers}
        self.stats = {}
        self.later = []
        self.sent = []

    def start(self):
        return "off1qself0000000000000000000000000000000000"

    def stop(self):
        pass

    def call_soon(self, fn):
        fn()
        return True

    def call_later(self, delay, fn):
        self.later.append((delay, fn))
        return True

    def send(self, address, text, *, delivery, priority, ttl_ms, topic=None):
        self.sent.append({"to": address, "ttl_ms": ttl_ms, "topic": topic})
        return True

    def run_due(self):
        due = [(d, fn) for d, fn in self.later if getattr(fn, "__name__", "") == "<lambda>"]
        self.later = [x for x in self.later if x not in due]
        for _, fn in due:
            fn()


CFG = {
    "bridge": {"name": "op", "state_dir": "/tmp/unused"},
    "peers": [{"name": "robot", "address": A, "namespace": "/robot"}],
    "topics": [
        {"topic": "/events", "type": "std_msgs/msg/String", "direction": "in",
         "delivery": "reliable", "max_rate_hz": 100},
        {"topic": "/pose", "type": "std_msgs/msg/String", "direction": "in", "max_rate_hz": 100},
        {"topic": "/ack", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "reliable", "ttl_ms": 5000, "max_rate_hz": 1000},
    ],
}


class World:
    def __init__(self, tmp_path, bridge=None):
        c = copy.deepcopy(CFG)
        c["bridge"]["state_dir"] = str(tmp_path)
        c["bridge"].update(bridge or {})
        self.mono = 100.0
        self.wall = 1_800_000_000.0
        self.subscribed = set()
        self.published = []
        self.core = BridgeCore(
            parse_config(c),
            publish=lambda local, t, d: self.published.append((local, d)),
            has_subscribers=lambda local: local in self.subscribed,
            mesh_factory=Mesh,
            clock=lambda: self.mono,
            wall=lambda: self.wall,
        )
        self.core.start()

    def deliver(self, topic, seq, peer_wall=None):
        stamp = int((self.wall if peer_wall is None else peer_wall) * 1e9)
        env = Envelope("robot", "2.ab", seq, topic, "std_msgs/msg/String", stamp, f"{seq}".encode())
        self.core.mesh.on_message(A, env.encode())

    def advance(self, seconds, step=0.05):
        end = self.mono + seconds
        while self.mono < end:
            self.mono += step
            self.wall += step
            self.core.mesh.run_due()

    def data(self, local):
        return [d for name, d in self.published if name == local]


def test_a_backlog_that_arrives_before_local_subscribers_match_waits_for_them(tmp_path):
    w = World(tmp_path)
    for i in range(1, 51):
        w.deliver("/events", i)
    # No subscriber has matched the new publisher yet: publishing now would
    # lose the messages, so they wait.
    assert w.data("/robot/events") == []
    assert w.core.held_count() == 50
    assert w.core.topic_stats["/events"]["in_held_for_subscribers"] == 50
    w.advance(0.5)
    assert w.data("/robot/events") == []
    # The subscriber matches; everything is published, in order, once.
    w.subscribed.add("/robot/events")
    w.advance(2.0)
    assert w.data("/robot/events") == [str(i).encode() for i in range(1, 51)]
    assert w.core.held_count() == 0


def test_messages_after_the_match_go_at_once(tmp_path):
    w = World(tmp_path)
    w.subscribed.add("/robot/events")
    w.deliver("/events", 1)
    assert w.data("/robot/events") == [b"1"]
    assert "in_held_for_subscribers" not in w.core.topic_stats["/events"]


def test_latest_topics_are_not_held(tmp_path):
    w = World(tmp_path)
    w.deliver("/pose", 1)
    assert w.data("/robot/pose") == [b"1"]


def test_the_wait_ends_after_startup_hold_s_even_with_no_subscriber(tmp_path):
    w = World(tmp_path, {"startup_hold_s": 2.0})
    w.deliver("/events", 1)
    w.advance(1.5)
    assert w.data("/robot/events") == []
    w.advance(1.0)
    assert w.data("/robot/events") == [b"1"]
    # Later messages to a topic nobody subscribes to are published at once,
    # as ROS itself would.
    w.deliver("/events", 2)
    assert w.data("/robot/events") == [b"1", b"2"]


def test_startup_hold_zero_turns_the_wait_off(tmp_path):
    w = World(tmp_path, {"startup_hold_s": 0})
    w.deliver("/events", 1)
    assert w.data("/robot/events") == [b"1"]


def test_the_wait_is_bounded(tmp_path):
    w = World(tmp_path, {"max_pending_per_peer": 10})
    limit = w.core.hold_limit(w.core._in_cfg["/events"])
    for i in range(1, 1001):
        w.deliver("/events", i)
    assert w.core.held_count() == limit
    assert w.core.topic_stats["/events"]["in_rate"] == 1000 - limit


@pytest.mark.parametrize("value", [-1, 61, "5", True])
def test_startup_hold_s_is_validated(tmp_path, value):
    c = copy.deepcopy(CFG)
    c["bridge"]["startup_hold_s"] = value
    with pytest.raises(ConfigError, match=r"bridge\.startup_hold_s"):
        parse_config(c)


def test_our_own_clock_jumping_back_is_reflected_before_the_next_peer_sample(tmp_path):
    w = World(tmp_path)
    # The robot's clock runs 60 s behind ours.
    w.deliver("/pose", 1, peer_wall=w.wall - 60.0)
    assert w.core.peer_clock_offset_ms(A) == pytest.approx(-60_000, abs=1)
    # Our wall clock jumps back by an hour; the monotonic clock does not.
    w.wall -= 3600.0
    w.mono += 0.1
    # No envelope from the robot since the jump, yet the robot's clock is
    # now 3540 s ahead of ours, so an ack's expiry must move by that much.
    assert w.core.peer_clock_offset_ms(A) == pytest.approx(3_540_000, abs=200)
    w.core.on_local("/ack", b"a")
    ttl = [s["ttl_ms"] for s in w.core.mesh.sent if s["topic"] == "/ack"]
    assert ttl and ttl[0] == pytest.approx(5000 + 3_540_000, abs=200)


def test_clock_offset_without_local_clock_readings_behaves_as_before():
    c = ClockOffset(window_s=10.0)
    c.add(0.0, 60_050.0)
    c.add(1.0, 60_010.0)
    assert c.peer_minus_local_ms() == -60_010.0


def test_a_peer_sending_the_wrong_type_does_not_flood_the_log(tmp_path, monkeypatch):
    """Found by the fuzz test over the SDK: every message of the wrong type
    logged a warning, so one misconfigured peer at 50 Hz wrote 50 lines a
    second for as long as it ran. Now one line per peer and topic a minute,
    with how many were dropped since the last one; every drop is still
    counted."""
    from offline_protocol_ros2 import core as core_module

    lines = []

    class Log:
        def warning(self, fmt, *args):
            lines.append(fmt % args)

        def __getattr__(self, name):
            return lambda *a, **k: None

    # A stand-in logger: the ROS images' pytest plugins reconfigure logging,
    # so caplog does not see the adapter's records there.
    monkeypatch.setattr(core_module, "log", Log())
    w = World(tmp_path)
    w.subscribed.add("/robot/events")

    def wrong(seq):
        env = Envelope("robot", "2.ab", seq, "/events", "std_msgs/msg/Int32", 0, b"\x01\x00\x00\x00")
        w.core.mesh.on_message(A, env.encode())

    def mismatch_lines():
        return [m for m in lines if "type std_msgs/msg/Int32" in m]

    for i in range(1, 1001):
        wrong(i)
        w.mono += 0.02
    assert len(mismatch_lines()) == 1, mismatch_lines()[:3]
    assert w.core.topic_stats["/events"]["in_type_mismatch"] == 1000
    w.mono += 60.0
    wrong(2000)
    assert len(mismatch_lines()) == 2
    assert "1000 dropped" in mismatch_lines()[1], mismatch_lines()[1]


def test_backlog_arriving_inside_mesh_start_waits_for_discovery(tmp_path, monkeypatch):
    def early_start(mesh):
        event = Envelope("robot", "1.ab", 1, "/events", "std_msgs/msg/String", 0, b"early")
        mesh.on_message(A, event.encode())
        return "self"

    monkeypatch.setattr(Mesh, "start", early_start)
    w = World(tmp_path)
    assert w.published == []
    w.subscribed.add("/robot/events")
    w.advance(0.1)
    assert w.data("/robot/events") == [b"early"]
