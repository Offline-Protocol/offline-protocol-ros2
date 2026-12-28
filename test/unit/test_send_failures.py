# SPDX-License-Identifier: AGPL-3.0-only
"""Reliable messages whose send the SDK refused.

Found with the robot's state directory on a full disk
(test/netem/test_netem_faults.py): the SDK raised on every send that needed
its store, the bridge counted the message as ``not_sent_no_link_or_error``
and dropped it, so 34 of 100 reliable events were lost for good even after
the disk had space again. A reliable message the SDK refuses is now kept,
in order, and tried again every second; it is dropped only when the keep
queue is full or its ``ttl_ms`` has passed, and both are counted.
"""

import copy

from offline_protocol_ros2.config import parse_config
from offline_protocol_ros2.core import BridgeCore
from offline_protocol_ros2.envelope import decode

A = "off1q9c86j2ltxduygvwp89kg26wpxv5rrhc45n53kcl"
B = "off1qyv9uvunwft55mdmlgh9c0j7qerw3sh22s4c3j4f"


class Link:
    up = connected = session = True


class Mesh:
    """Runs callbacks at their due time on a fake clock; sends succeed only
    while ``ok`` is true."""

    def __init__(self, cfg, on_message, on_link, on_drop=None):
        self.links = {p.address: Link() for p in cfg.peers}
        self.stats = {}
        self.timers = []
        self.sent = []
        self.attempts = 0
        self.ok = True
        self.refuse = set()
        self.now = lambda: 0.0

    def start(self):
        return "off1qself0000000000000000000000000000000000"

    def stop(self):
        pass

    def call_soon(self, fn):
        fn()
        return True

    def call_later(self, delay, fn):
        self.timers.append((self.now() + delay, fn))
        return True

    def send(self, address, text, *, delivery, priority, ttl_ms, topic=None):
        self.attempts += 1
        if not self.ok or address in self.refuse:
            return False
        env = decode(text)
        self.sent.append((topic, env.data.decode(), address))
        return True

    def run_due(self):
        now = self.now()
        due = [t for t in self.timers if t[0] <= now]
        self.timers = [t for t in self.timers if t[0] > now]
        for _, fn in due:
            fn()


CFG = {
    "bridge": {"name": "robot", "state_dir": "/tmp/unused"},
    "peers": [{"name": "op", "address": A}],
    "topics": [
        {"topic": "/events", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "reliable", "max_rate_hz": 1000, "queue_depth": 20},
        {"topic": "/acks", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "reliable", "max_rate_hz": 1000, "ttl_ms": 2000},
        {"topic": "/pose", "type": "std_msgs/msg/String", "direction": "out", "max_rate_hz": 1000},
    ],
}


class World:
    def __init__(self, tmp_path, extra_peer=False):
        c = copy.deepcopy(CFG)
        if extra_peer:
            c["peers"].append({"name": "op2", "address": B})
        c["bridge"]["state_dir"] = str(tmp_path)
        self.mono = 100.0
        self.core = BridgeCore(parse_config(c), publish=lambda *a: None, mesh_factory=Mesh,
                               clock=lambda: self.mono, wall=lambda: 1_800_000_000.0 + self.mono)
        self.mesh = self.core.mesh
        self.mesh.now = lambda: self.mono
        self.core.start()

    def local(self, topic, text):
        self.core.on_local(topic, text.encode())

    def advance(self, seconds, step=0.05):
        end = self.mono + seconds
        while self.mono < end - 1e-9:
            self.mono += step
            self.mesh.run_due()

    def stats(self, topic):
        return self.core.status()["topics"][topic]

    def sent(self, topic, to=None):
        return [d for t, d, a in self.mesh.sent if t == topic and (to is None or a == to)]


def test_refused_reliable_messages_are_kept_and_sent_in_order_once_the_sdk_accepts_them(tmp_path):
    w = World(tmp_path)
    w.mesh.ok = False
    for i in range(10):
        w.local("/events", f"e{i}")
        w.advance(0.01, step=0.01)
    assert w.sent("/events") == []
    st = w.stats("/events")
    assert st["send_failed_kept"] == 10
    assert st["send_failed_waiting"] == 10
    assert st.get("not_sent_no_link_or_error", 0) == 0
    # Tried again about once a second, one message at a time, not in a loop.
    before = w.mesh.attempts
    w.advance(3.0)
    assert 2 <= w.mesh.attempts - before <= 4
    # A message published meanwhile waits behind the kept ones.
    w.local("/events", "e10")
    w.mesh.ok = True
    w.advance(1.5)
    assert w.sent("/events") == [f"e{i}" for i in range(11)]
    st = w.stats("/events")
    assert st["resent"] == 11
    assert st["out_sent"] == 11
    assert st.get("send_failed_dropped", 0) == 0
    assert st["send_failed_waiting"] == 0
    # And then it is back to sending at once.
    w.local("/events", "e11")
    assert w.sent("/events")[-1] == "e11"


def test_the_keep_queue_is_bounded_and_ttl_still_applies(tmp_path):
    w = World(tmp_path)
    w.mesh.ok = False
    for i in range(30):
        w.local("/events", f"e{i}")
        w.local("/acks", f"a{i}")
        w.advance(0.01, step=0.01)
    st = w.stats("/events")
    # Bounded by queue_depth (20): the oldest go first, counted.
    assert st["send_failed_dropped"] == 10
    w.advance(3.5)
    # ttl_ms 2000: by the next try after that the acks are no use any
    # more; dropped and counted, whether by the bound or the ttl.
    assert w.stats("/acks")["send_failed_dropped"] == 30
    w.mesh.ok = True
    w.advance(1.5)
    assert w.sent("/events") == [f"e{i}" for i in range(10, 30)]
    assert w.sent("/acks") == []


def test_latest_messages_are_not_kept(tmp_path):
    w = World(tmp_path)
    w.mesh.ok = False
    for i in range(5):
        w.local("/pose", f"p{i}")
        w.advance(0.1)
    st = w.stats("/pose")
    assert st["not_sent_no_link_or_error"] == 5
    assert st.get("send_failed_kept", 0) == 0
    w.mesh.ok = True
    w.advance(2.0)
    assert w.sent("/pose") == []


def test_one_peer_refusing_does_not_hold_up_the_others(tmp_path):
    w = World(tmp_path, extra_peer=True)
    w.mesh.refuse = {A}
    for i in range(5):
        w.local("/events", f"e{i}")
        w.advance(0.01, step=0.01)
    assert w.sent("/events", to=B) == [f"e{i}" for i in range(5)]
    assert w.sent("/events", to=A) == []
    assert w.stats("/events")["send_failed_waiting"] == 5
    w.mesh.refuse = set()
    w.advance(1.5)
    assert w.sent("/events", to=A) == [f"e{i}" for i in range(5)]
    assert w.sent("/events", to=B) == [f"e{i}" for i in range(5)]
    # Each message once in out_sent, however many peers it went to.
    assert w.stats("/events")["out_sent"] == 5


def test_frequent_offers_share_a_flush_timer(tmp_path):
    w = World(tmp_path)
    w.local("/pose", "first")
    baseline = len(w.mesh.timers)
    for i in range(1000):
        w.local("/pose", str(i))
    assert len(w.mesh.timers) == baseline + 1
    w.advance(0.1)
    assert w.sent("/pose") == ["first", "999"]


def test_retry_only_uses_remaining_ttl(tmp_path, monkeypatch):
    w = World(tmp_path)
    w.mesh.ok = False
    w.local("/acks", "a")
    ttls = []
    monkeypatch.setattr(w.mesh, "send", lambda *a, **kw: ttls.append(kw["ttl_ms"]) or True)
    w.mono += 1.25
    w.mesh.run_due()
    assert ttls == [750]
