# SPDX-License-Identifier: AGPL-3.0-only
"""A receiving bridge that is killed forgets which reliable messages it has
published, and the SDK can hand the last ones over again after the restart:
test_kill_and_restart_each_side_mid_traffic saw ``K2:5`` published twice on
the operator's graph after the operator's bridge was killed and started
again. Reliable messages that were published are now recorded in
``state_dir`` and the record is read at start, so a repeat from the SDK
after a restart is dropped as a duplicate. Messages that were only held
(waiting for a subscriber or for the receiving rate) are not recorded, so
they are published when the SDK hands them over again.
"""

import copy
import os

from offline_protocol_ros2.config import parse_config
from offline_protocol_ros2.core import BridgeCore
from offline_protocol_ros2.delivered import RECORD_FILE, DeliveredRecord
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

    def send(self, address, text, *, delivery, priority, ttl_ms, topic=None):
        return True

    def run_due(self):
        due = [(d, fn) for d, fn in self.later if getattr(fn, "__name__", "") == "<lambda>"]
        self.later = [x for x in self.later if x not in due]
        for _, fn in due:
            fn()


CFG = {
    "bridge": {"name": "op", "state_dir": "/tmp/unused", "startup_hold_s": 0},
    "peers": [{"name": "robot", "address": A, "namespace": "/robot"}],
    "topics": [
        {"topic": "/events", "type": "std_msgs/msg/String", "direction": "in",
         "delivery": "reliable", "max_rate_hz": 1000},
        {"topic": "/pose", "type": "std_msgs/msg/String", "direction": "in", "max_rate_hz": 1000},
        {"topic": "/map", "type": "std_msgs/msg/String", "direction": "in", "delivery": "reliable",
         "ttl_ms": 0, "max_rate_hz": 1000,
         "qos": {"reliability": "reliable", "durability": "transient_local", "depth": 1}},
    ],
}


class Bridge:
    """One run of the operator's bridge on a state directory."""

    def __init__(self, state_dir, bridge=None, has_subscribers=None):
        c = copy.deepcopy(CFG)
        os.makedirs(state_dir, exist_ok=True)
        c["bridge"]["state_dir"] = str(state_dir)
        c["bridge"].update(bridge or {})
        self.mono = 100.0
        self.published = []
        self.core = BridgeCore(
            parse_config(c),
            publish=lambda local, t, d: self.published.append((local, d.decode())),
            has_subscribers=has_subscribers,
            mesh_factory=Mesh,
            clock=lambda: self.mono,
        )
        self.core.start()

    def deliver(self, topic, seq, boot="7.ab"):
        env = Envelope("robot", boot, seq, topic, "std_msgs/msg/String", 1, f"{boot}:{seq}".encode())
        self.core.mesh.on_message(A, env.encode())
        self.advance(0.01, step=0.01)

    def data(self, local):
        return [d for name, d in self.published if name == local]

    def advance(self, seconds, step=0.05):
        end = self.mono + seconds
        while self.mono < end:
            self.mono += step
            self.core.mesh.run_due()


def test_reliable_messages_published_before_a_restart_are_not_published_again(tmp_path):
    first = Bridge(tmp_path)
    for i in range(1, 11):
        first.deliver("/events", i)
    assert len(first.data("/robot/events")) == 10
    # SIGKILL: nothing is flushed or closed. The SDK hands 6 to 12 over again.
    second = Bridge(tmp_path)
    for i in range(6, 13):
        second.deliver("/events", i)
    assert second.data("/robot/events") == ["7.ab:11", "7.ab:12"]
    assert second.core.topic_stats["/events"].get("in_duplicate") == 5


def test_a_repeat_from_an_earlier_run_of_the_sender_is_also_dropped(tmp_path):
    first = Bridge(tmp_path)
    first.deliver("/events", 1, boot="7.ab")
    first.deliver("/events", 1, boot="8.cd")
    second = Bridge(tmp_path)
    second.deliver("/events", 1, boot="7.ab")
    second.deliver("/events", 1, boot="8.cd")
    second.deliver("/events", 2, boot="8.cd")
    assert second.data("/robot/events") == ["8.cd:2"]


def test_held_messages_that_were_never_published_are_published_after_a_restart(tmp_path):
    # No local subscriber yet: the messages wait and the bridge is killed
    # before they are published. The SDK hands them over again.
    first = Bridge(tmp_path, bridge={"startup_hold_s": 5}, has_subscribers=lambda local: False)
    for i in range(1, 4):
        first.deliver("/events", i)
    assert first.data("/robot/events") == []
    second = Bridge(tmp_path)
    for i in range(1, 4):
        second.deliver("/events", i)
    assert second.data("/robot/events") == ["7.ab:1", "7.ab:2", "7.ab:3"]


def test_a_latched_topic_is_published_again_after_a_restart(tmp_path):
    # The sender replays its transient-local envelopes when the link comes
    # up, unchanged, for a receiver that restarted: the new publisher has
    # not published them, so a late subscriber on this graph needs them.
    # Found by test_transient_local_data_survives_either_bridge_restarting.
    first = Bridge(tmp_path)
    first.deliver("/map", 1)
    assert first.data("/robot/map") == ["7.ab:1"]
    second = Bridge(tmp_path)
    second.deliver("/map", 1)
    assert second.data("/robot/map") == ["7.ab:1"]
    # A repeat within one run is still dropped.
    second.deliver("/map", 1)
    assert second.data("/robot/map") == ["7.ab:1"]


def test_latest_topics_are_not_recorded(tmp_path):
    first = Bridge(tmp_path)
    first.deliver("/pose", 1)
    first.deliver("/events", 1)
    text = (tmp_path / RECORD_FILE).read_text()
    assert "/events" in text and "/pose" not in text


def test_a_damaged_record_is_ignored_line_by_line(tmp_path):
    first = Bridge(tmp_path)
    first.deliver("/events", 1)
    first.deliver("/events", 2)
    with open(tmp_path / RECORD_FILE, "a", encoding="utf-8") as fh:
        # A line cut short by the kill, garbage, and a line with a bad number.
        fh.write("garbage\n\x00\x01\n" + A + "\t/events\t7.ab\tx\n" + A + "\t/ev")
    second = Bridge(tmp_path)
    for i in (1, 2, 3):
        second.deliver("/events", i)
    assert second.data("/robot/events") == ["7.ab:3"]
    third = Bridge(tmp_path)
    third.deliver("/events", 3)
    assert third.data("/robot/events") == []


def test_messages_are_published_when_the_record_cannot_be_written(tmp_path):
    state = tmp_path / "state"
    b = Bridge(state)
    path = state / RECORD_FILE
    if path.exists():
        path.unlink()
    os.mkdir(path)  # writing the record now fails
    b.core.delivered.reopen_now()
    for i in range(1, 4):
        b.deliver("/events", i)
    assert len(b.data("/robot/events")) == 3
    assert b.core.status()["inbound"].get("delivered_record_errors", 0) >= 1


def test_the_record_stays_bounded_and_still_knows_the_recent_messages(tmp_path):
    rec = DeliveredRecord(str(tmp_path), compact_lines=200, window=50)
    rec.load()
    for i in range(1, 2001):
        rec.record(A, "/events", "7.ab", i)
    rec.close()
    lines = (tmp_path / RECORD_FILE).read_text().splitlines()
    assert len(lines) <= 200 + 50
    seqs = {seq for (_, _, _, seq) in DeliveredRecord(str(tmp_path)).load()}
    assert set(range(1951, 2001)) <= seqs


def test_the_record_keeps_the_newest_runs_of_each_sender(tmp_path):
    rec = DeliveredRecord(str(tmp_path), compact_lines=5, window=4, runs=2)
    for boot in ("1.a", "2.b", "3.c"):
        for i in range(1, 4):
            rec.record(A, "/events", boot, i)
    rec.close()
    kept = DeliveredRecord(str(tmp_path), window=4, runs=2).load()
    assert {b for (_, _, b, _) in kept} == {"2.b", "3.c"}
    assert ("3.c", 3) in {(b, s) for (_, _, b, s) in kept}
