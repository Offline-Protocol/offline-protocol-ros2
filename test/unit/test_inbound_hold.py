# SPDX-License-Identifier: AGPL-3.0-only
"""Over-rate reliable messages wait and are published at the receiving
rate; latest messages over the rate are dropped."""

import copy

from offline_protocol_ros2.config import parse_config
from offline_protocol_ros2.core import BridgeCore
from offline_protocol_ros2.envelope import Envelope

A = "off1q9c86j2ltxduygvwp89kg26wpxv5rrhc45n53kcl"


class Link:
    up = connected = session = True


class Mesh:
    def __init__(self, cfg, on_message, on_link, on_drop=None):
        self.on_message = on_message
        self.links = {p.address: Link() for p in cfg.peers}
        self.stats = {}
        self.later = []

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

    def send(self, *a, **kw):
        return True

    def run_due(self):
        """Runs the release timers that are pending (not the periodic ticks)."""
        due = [(d, fn) for d, fn in self.later if getattr(fn, "__name__", "") == "<lambda>"]
        self.later = [x for x in self.later if x not in due]
        for _, fn in due:
            fn()


CFG = {
    "bridge": {"name": "op", "state_dir": "/tmp/unused", "max_pending_per_peer": 10},
    "peers": [{"name": "robot", "address": A}],
    "topics": [
        {"topic": "/events", "type": "std_msgs/msg/String", "direction": "in",
         "delivery": "reliable", "max_rate_hz": 1},
        {"topic": "/pose", "type": "std_msgs/msg/String", "direction": "in", "max_rate_hz": 1},
    ],
}


def make(tmp_path):
    c = copy.deepcopy(CFG)
    c["bridge"]["state_dir"] = str(tmp_path)
    t = [0.0]
    published = []
    core = BridgeCore(parse_config(c), publish=lambda local, tc, d: published.append(d),
                      mesh_factory=Mesh, clock=lambda: t[0])
    core.start()
    return core, t, published


def env(topic, seq):
    return Envelope("robot", "1.a", seq, topic, "std_msgs/msg/String", 0, f"{seq}".encode()).encode()


def test_a_reliable_backlog_burst_is_held_and_released_in_order(tmp_path):
    core, t, published = make(tmp_path)
    # A returning peer delivers 8 queued events at once into a 1 Hz topic.
    for i in range(1, 9):
        core.mesh.on_message(A, env("/events", i))
    # The burst allowance (3) goes at once, the rest wait.
    assert published == [b"1", b"2", b"3"]
    assert core.topic_stats["/events"]["in_held_for_rate"] == 5
    assert core.status()["topics"]["/events"]["in_held_now"] == 5
    assert "in_rate" not in core.topic_stats["/events"]
    # Released at the receiving rate (1 Hz with 20 % slack), in order.
    for _ in range(20):
        t[0] += 0.5
        core.mesh.run_due()
    assert published == [str(i).encode() for i in range(1, 9)]
    assert core.held_count() == 0
    assert "in_held_now" not in core.status()["topics"]["/events"]


def test_new_messages_queue_behind_held_ones(tmp_path):
    core, t, published = make(tmp_path)
    for i in range(1, 6):
        core.mesh.on_message(A, env("/events", i))
    t[0] += 5.0  # tokens are available again, but 2 messages still wait
    core.mesh.on_message(A, env("/events", 6))
    assert published == [b"1", b"2", b"3"]
    for _ in range(20):
        t[0] += 0.5
        core.mesh.run_due()
    assert published == [str(i).encode() for i in range(1, 7)]


def test_the_hold_is_bounded(tmp_path):
    core, t, published = make(tmp_path)
    limit = core.hold_limit(core._in_cfg["/events"])
    assert limit == 10  # max_pending_per_peer here
    for i in range(1, 101):
        core.mesh.on_message(A, env("/events", i))
    assert len(published) == 3
    assert core.held_count() == limit
    assert core.topic_stats["/events"]["in_rate"] == 100 - 3 - limit


def test_latest_messages_over_the_rate_are_dropped_not_held(tmp_path):
    core, t, published = make(tmp_path)
    for i in range(1, 9):
        core.mesh.on_message(A, env("/pose", i))
    assert published == [b"1", b"2", b"3"]
    assert core.topic_stats["/pose"]["in_rate"] == 5
    assert core.held_count() == 0
