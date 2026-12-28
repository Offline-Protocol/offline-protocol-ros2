# SPDX-License-Identifier: AGPL-3.0-only
"""Peer clock estimates, expiry adjustment, clock beacons, failure
accounting and transient-local replay, with a fake mesh."""

import copy

import pytest

from offline_protocol_ros2.config import ConfigError, parse_config
from offline_protocol_ros2.core import CLOCK_TOPIC, BridgeCore
from offline_protocol_ros2.envelope import Envelope, decode
from offline_protocol_ros2.mesh import MeshLink
from offline_protocol_ros2.policy import ClockOffset

A = "off1q9c86j2ltxduygvwp89kg26wpxv5rrhc45n53kcl"
B = "off1qyxx6fhr06l55jer5arrq6yhyz7xl3d72gpmq7wv"


class Link:
    def __init__(self, up):
        self.up = self.connected = self.session = up


class Mesh:
    def __init__(self, cfg, on_message, on_link, on_drop=None):
        self.cfg = cfg
        self.on_message = on_message
        self.on_link = on_link
        self.sent = []
        self.stats = {}
        self.links = {p.address: Link(True) for p in cfg.peers}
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
        if delivery == "latest" and not self.links[address].up:
            return False
        self.sent.append({"to": address, "text": text, "delivery": delivery, "ttl_ms": ttl_ms,
                          "topic": topic})
        return True


CFG = {
    "bridge": {"name": "robot", "state_dir": "/tmp/unused"},
    "peers": [{"name": "op", "address": A}, {"name": "other", "address": B}],
    "topics": [
        {"topic": "/events", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "reliable", "ttl_ms": 5000, "max_rate_hz": 1000},
        {"topic": "/log", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "reliable", "ttl_ms": 0, "max_rate_hz": 1000},
        {"topic": "/map", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "reliable", "ttl_ms": 0, "max_rate_hz": 1000, "peers": ["op"],
         "qos": {"durability": "transient_local", "depth": 2}},
        {"topic": "/info", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "latest", "max_rate_hz": 1000,
         "qos": {"durability": "transient_local", "depth": 1}},
        {"topic": "/in", "type": "std_msgs/msg/String", "direction": "in", "max_rate_hz": 1000},
    ],
}


class Clocks:
    def __init__(self):
        self.mono = 100.0
        self.wall = 1_800_000_000.0

    def tick(self, seconds):
        """Time passes: both clocks move (a wall clock that stands still
        while the steady clock runs reads as our own clock being stepped)."""
        self.mono += seconds
        self.wall += seconds


def make(tmp_path, cfg=None):
    c = copy.deepcopy(cfg or CFG)
    c["bridge"]["state_dir"] = str(tmp_path)
    clocks = Clocks()
    published = []
    core = BridgeCore(parse_config(c), publish=lambda local, t, d: published.append((local, d)),
                      mesh_factory=Mesh, clock=lambda: clocks.mono, wall=lambda: clocks.wall)
    core.start()
    return core, clocks, published


def from_peer(core, clocks, address, *, peer_wall, topic="/in", seq=1, origin="op"):
    env = Envelope(origin, "1.aa", seq, topic, "std_msgs/msg/String", int(peer_wall * 1e9), b"x")
    core.mesh.on_message(address, env.encode())


def sends(core, topic):
    return [s for s in core.mesh.sent if s["topic"] == topic]


def test_clock_offset_estimate_takes_the_smallest_sample_in_the_window():
    c = ClockOffset(window_s=10.0)
    assert c.peer_minus_local_ms() is None
    c.add(0.0, 60_050.0)   # 60 s behind, 50 ms delay
    c.add(1.0, 60_010.0)   # 10 ms delay
    c.add(2.0, 60_400.0)   # a late one
    assert c.peer_minus_local_ms() == -60_010.0
    # The peer's clock jumps ahead: followed at once.
    c.add(3.0, -5_000.0)
    assert c.peer_minus_local_ms() == 5_000.0
    # Old samples leave the window.
    c.add(20.0, 100.0)
    assert c.peer_minus_local_ms() == -100.0


def test_expiry_moves_by_how_far_the_peer_clock_is_ahead(tmp_path):
    core, clocks, _ = make(tmp_path)
    # Before any sample: the configured ttl.
    core.on_local("/events", b"e1")
    assert {s["ttl_ms"] for s in sends(core, "/events")} == {5000}
    # The operator's clock is 60 s ahead of ours.
    from_peer(core, clocks, A, peer_wall=clocks.wall + 60.0)
    assert core.peer_clock_offset_ms(A) == pytest.approx(60_000, abs=1)
    core.mesh.sent.clear()
    clocks.tick(1)
    core.on_local("/events", b"e2")
    by_peer = {s["to"]: s["ttl_ms"] for s in sends(core, "/events")}
    assert by_peer[A] == pytest.approx(65_000, abs=2)
    assert by_peer[B] == 5000  # nothing known about the other peer's clock
    assert core.topic_stats["/events"]["ttl_moved_for_peer_clock"] == 1
    # No expiry at all stays no expiry.
    core.on_local("/log", b"l1")
    assert {s["ttl_ms"] for s in sends(core, "/log")} == {0}


def test_a_peer_behind_us_does_not_shorten_the_expiry(tmp_path):
    core, clocks, _ = make(tmp_path)
    from_peer(core, clocks, A, peer_wall=clocks.wall - 3600.0)
    assert core.peer_clock_offset_ms(A) == pytest.approx(-3_600_000, abs=1)
    core.on_local("/events", b"e")
    assert {s["ttl_ms"] for s in sends(core, "/events")} == {5000}
    assert core.status()["peers"][0]["clock_offset_ms"] == -3_600_000


def test_clock_beacons_are_sent_on_link_up_and_periodically_and_never_published(tmp_path):
    core, clocks, published = make(tmp_path)
    core.mesh.on_link(A, True)
    beacons = [s for s in core.mesh.sent if decode(s["text"]).topic == CLOCK_TOPIC]
    assert [b["to"] for b in beacons] == [A]
    assert beacons[0]["delivery"] == "latest"
    env = decode(beacons[0]["text"])
    assert env.stamp_ns == int(clocks.wall * 1e9) and env.data == b""
    # The periodic tick sends one to every linked peer.
    tick = [fn for d, fn in core.mesh.later if fn.__name__ == "_beacon_tick"]
    assert tick
    core.mesh.sent.clear()
    tick[0]()
    assert sorted(s["to"] for s in core.mesh.sent) == sorted([A, B])
    # A received beacon updates the estimate and is not published or counted as a drop.
    beacon = Envelope("op", "1.aa", 0, CLOCK_TOPIC, "offline_protocol_ros2/clock",
                      int((clocks.wall + 7) * 1e9), b"").encode()
    core.mesh.on_message(A, beacon)
    assert published == []
    assert core.peer_clock_offset_ms(A) == pytest.approx(7000, abs=1)
    assert not any(k.startswith("in_") for k in core.stats)
    assert core.stats["clock_beacons_received"] == 1


def test_transient_local_topics_are_replayed_to_a_peer_whose_link_comes_up(tmp_path):
    core, clocks, _ = make(tmp_path)
    # Published while no link is up: the latest topic cannot go, the
    # reliable one is queued by the SDK.
    for addr in (A, B):
        core.mesh.links[addr].up = False
    for i in range(3):
        core.on_local("/map", f"map{i}".encode())
        clocks.tick(0.01)
    core.on_local("/info", b"info0")
    first = [decode(s["text"]) for s in sends(core, "/map")]
    assert [e.data for e in first] == [b"map0", b"map1", b"map2"]
    assert sends(core, "/info") == []
    core.mesh.sent.clear()
    core.mesh.links[A].up = True
    core.mesh.on_link(A, True)
    # The last `depth` envelopes of each transient-local topic, unchanged
    # (same run and sequence numbers, so a receiver that has them drops them).
    replay_map = [decode(s["text"]) for s in sends(core, "/map")]
    assert [e.data for e in replay_map] == [b"map1", b"map2"]
    assert [e.seq for e in replay_map] == [first[1].seq, first[2].seq]
    assert [decode(s["text"]).data for s in sends(core, "/info")] == [b"info0"]
    assert core.topic_stats["/map"]["replayed_on_link_up"] == 2
    # /map is only for "op": nothing is replayed to the other peer.
    core.mesh.sent.clear()
    core.mesh.links[B].up = True
    core.mesh.on_link(B, True)
    assert sends(core, "/map") == []
    assert [decode(s["text"]).data for s in sends(core, "/info")] == [b"info0"]
    # Volatile topics are never replayed.
    core.on_local("/events", b"e")
    core.mesh.sent.clear()
    core.mesh.on_link(A, True)
    assert sends(core, "/events") == []


def test_message_failed_events_are_counted_per_topic(tmp_path):
    c = copy.deepcopy(CFG)
    c["bridge"]["state_dir"] = str(tmp_path)
    cfg = parse_config(c)
    link = MeshLink(cfg, on_message=lambda *a: None)
    calls = []
    link.on_failed = lambda topic, address, expired: calls.append((topic, address, expired))
    link._sent_ids["m1"] = ("/events", A)
    link._sent_ids["m2"] = ("/events", A)
    link._handle_event({"type": "message_failed", "message_id": "m1", "reason": "Message expired"})
    link._handle_event({"type": "message_failed", "message_id": "m2", "reason": "Peer unreachable"})
    link._handle_event({"type": "message_failed", "message_id": "unknown", "reason": "Message expired"})
    assert calls == [("/events", A, True), ("/events", A, False)]
    assert link.stats["events_failed"] == 3 and link.stats["expired"] == 2
    assert "m1" not in link._sent_ids


def test_core_counts_undelivered_messages(tmp_path):
    core, clocks, _ = make(tmp_path)
    core._on_mesh_failed("/events", A, True)
    core._on_mesh_failed("/events", A, False)
    core._on_mesh_failed(None, A, True)
    core._on_mesh_failed("/events", "off1qnotapeer0000000000000000000000000000000", True)
    st = core.topic_stats["/events"]
    assert st["expired_undelivered"] == 2 and st["failed_undelivered"] == 1


@pytest.mark.parametrize("name", ["/_opros2", "/_opros2/clock", "/_opros2/x/y"])
def test_reserved_topic_names_are_refused(name):
    c = copy.deepcopy(CFG)
    c["topics"] = [{"topic": name, "type": "std_msgs/msg/String", "direction": "out"}]
    with pytest.raises(ConfigError, match="reserved"):
        parse_config(c)
    c["topics"] = [{"topic": "/_opros2_not_reserved", "type": "std_msgs/msg/String", "direction": "out"}]
    parse_config(c)
