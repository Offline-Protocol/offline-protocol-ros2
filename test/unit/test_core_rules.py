# SPDX-License-Identifier: AGPL-3.0-only
"""BridgeCore's inbound and outbound rules with a fake mesh (no SDK, no ROS)."""

from offline_protocol_ros2.config import parse_config
from offline_protocol_ros2.core import BridgeCore
from offline_protocol_ros2.envelope import Envelope

A = "off1q9c86j2ltxduygvwp89kg26wpxv5rrhc45n53kcl"
B = "off1qyxx6fhr06l55jer5arrq6yhyz7xl3d72gpmq7wv"
STRANGER = "off1qstranger000000000000000000000000000000"


class FakeLink:
    def __init__(self, up):
        self.up = up
        self.connected = up
        self.session = up


class FakeMesh:
    def __init__(self, cfg, on_message, on_link, on_drop=None):
        self.cfg = cfg
        self.on_message = on_message
        self.on_link = on_link
        self.on_drop = on_drop
        self.sent = []
        self.up = {p.address: True for p in cfg.peers}
        self.stats = {}
        self.running = True
        self.later = []

    @property
    def links(self):
        return {a: FakeLink(u) for a, u in self.up.items()}

    def start(self):
        return "off1qself0000000000000000000000000000000000"

    def stop(self):
        pass

    def call_soon(self, fn):
        if not self.running:
            return False
        fn()
        return True

    def call_later(self, delay, fn):
        self.later.append((delay, fn))
        return self.running

    def send(self, address, text, *, delivery, priority, ttl_ms, topic=None):
        if delivery == "latest" and not self.up.get(address):
            return False
        self.sent.append((address, text, delivery, priority, ttl_ms))
        return True


CFG = {
    "bridge": {"name": "me", "state_dir": "/tmp/unused"},
    "peers": [
        {"name": "alpha", "address": A, "namespace": "/alpha"},
        {"name": "bravo", "address": B},
    ],
    "topics": [
        {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "in",
         "peers": ["alpha"], "on_link_loss": "publish_zero"},
        {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "in",
         "max_rate_hz": 1000},
        {"topic": "/events", "type": "std_msgs/msg/String", "direction": "in",
         "delivery": "reliable", "max_rate_hz": 1000},
        {"topic": "/odom", "type": "nav_msgs/msg/Odometry", "direction": "out",
         "peers": ["bravo"], "priority": "high", "max_rate_hz": 1000},
        {"topic": "/team", "type": "std_msgs/msg/String", "direction": "both",
         "remap": "/team", "delivery": "reliable", "max_rate_hz": 1000, "ttl_ms": 1234},
    ],
}


def make(validate=None, cfg=None, clock=None):
    published, zeros = [], []
    kw = {"clock": clock} if clock else {}
    core = BridgeCore(
        parse_config(cfg or CFG),
        publish=lambda local, t, data: published.append((local, data)),
        validate=validate,
        publish_zero=lambda local, t: zeros.append(local),
        mesh_factory=FakeMesh,
        **kw,
    )
    core.start()
    return core, published, zeros


def env(topic, seq, *, origin="alpha", boot="b1", type_="geometry_msgs/msg/PoseStamped", data=b"x"):
    return Envelope(origin, boot, seq, topic, type_, 0, data).encode()


def test_inbound_happy_path_and_namespace():
    core, published, _ = make()
    core.mesh.on_message(A, env("/pose", 1))
    core.mesh.on_message(B, env("/pose", 1, origin="bravo"))
    assert published == [("/alpha/pose", b"x"), ("/pose", b"x")]


def test_inbound_drops_with_reasons():
    core, published, _ = make(validate=lambda t, d: d != b"garbage")
    m = core.mesh.on_message
    m(STRANGER, env("/pose", 1))
    m(A, "just some chat text")
    m(A, '{"opros2":1, nope')
    m(A, env("/not_listed", 1))
    m(A, env("/odom", 1, type_="nav_msgs/msg/Odometry"))  # out only here
    m(A, env("/pose", 1, origin="me"))
    m(B, env("/cmd_vel", 1, origin="bravo", type_="geometry_msgs/msg/Twist"))
    m(A, env("/pose", 2, type_="std_msgs/msg/String"))
    m(A, env("/pose", 3, data=b"y" * 70000))
    m(A, env("/pose", 5))
    m(A, env("/pose", 5))
    m(A, env("/pose", 4))
    m(A, env("/pose", 6, data=b"garbage"))
    s = core.stats
    assert s["in_unknown_peer"] == 1
    assert s["in_not_an_envelope"] == 1
    assert s["in_malformed"] == 1
    assert s["in_unlisted_topic"] == 2
    assert s["in_own_origin"] == 1
    assert s["in_peer_not_allowed"] == 1
    assert s["in_type_mismatch"] == 1
    assert s["in_oversize"] == 1
    assert s["in_duplicate"] == 1
    assert s["in_stale"] == 1
    assert s["in_invalid_payload"] == 1
    assert published == [("/alpha/pose", b"x")]


def test_reliable_accepts_reordering_and_sender_restart():
    core, published, _ = make()
    m = core.mesh.on_message
    t = "std_msgs/msg/String"
    m(A, env("/events", 2, type_=t, data=b"2"))
    m(A, env("/events", 1, type_=t, data=b"1"))
    m(A, env("/events", 1, type_=t, data=b"1"))
    m(A, env("/events", 1, type_=t, boot="b2", data=b"new"))
    assert [d for _, d in published] == [b"2", b"1", b"new"]


def test_outbound_goes_only_to_listed_peers_with_options():
    core, _, _ = make()
    core.on_local("/odom", b"o1")
    core.on_local("/pose", b"ignored: not outbound")
    assert [(a, d, p) for a, _, d, p, _ in core.mesh.sent] == [(B, "latest", "high")]
    core.mesh.sent.clear()
    core.on_local("/team", b"t1")
    assert sorted(a for a, *_ in core.mesh.sent) == sorted([A, B])
    assert {x[4] for x in core.mesh.sent} == {1234}


def test_both_direction_echo_is_not_sent_back():
    core, published, _ = make()
    core.mesh.on_message(A, env("/team", 1, type_="std_msgs/msg/String", data=b"from-alpha"))
    assert published == [("/team", b"from-alpha")]
    # Our own subscription on /team hears our publication: not re-sent.
    core.on_local("/team", b"from-alpha")
    assert core.mesh.sent == []
    assert core.topic_stats["/team"]["echo_suppressed"] == 1
    # A genuinely local message with the same name is sent.
    core.on_local("/team", b"local")
    assert len(core.mesh.sent) == 2


def test_link_loss_publishes_zero_only_where_configured():
    core, _, zeros = make()
    core.mesh.on_link(B, False)
    assert zeros == []  # /cmd_vel only accepts alpha
    core.mesh.on_link(A, False)
    assert zeros == ["/alpha/cmd_vel"]
    core.mesh.on_link(STRANGER, False)
    assert zeros == ["/alpha/cmd_vel"]


def test_latest_without_link_is_counted_not_queued():
    core, _, _ = make()
    core.mesh.up[B] = False
    for i in range(10):
        core.on_local("/odom", bytes([i]))
    assert core.mesh.sent == []
    # At most one value waits for the next rate token; nothing accumulates.
    assert core.outbound["/odom"].pending() <= 1
    assert core.topic_stats["/odom"]["not_sent_no_link_or_error"] >= 1


def test_status_shape():
    core, _, _ = make()
    st = core.status()
    assert st["bridge"] == "me"
    assert {p["name"] for p in st["peers"]} == {"alpha", "bravo"}
    assert "out_offered" in st["topics"]["/odom"]


def test_mesh_level_drops_are_counted_as_inbound():
    # MeshLink refuses unknown and unencrypted senders before the core sees
    # them, and reports each through on_drop.
    core, published, _ = make()
    core.mesh.on_drop("unknown_peer")
    core.mesh.on_drop("unencrypted")
    assert core.stats["in_unknown_peer"] == 1
    assert core.stats["in_unencrypted"] == 1
    assert published == []


def test_deeply_nested_json_is_counted_as_malformed():
    core, published, _ = make()
    core.mesh.on_message(A, '{"opros2":' + "[" * 100000)
    assert core.stats["in_malformed"] == 1
    assert published == []


def test_wake_is_not_lost_while_the_mesh_loop_is_down():
    core, _, _ = make()
    core.mesh.running = False
    core.on_local("/odom", b"o1")
    assert core.mesh.sent == []
    assert core._wake_pending is False
    core.mesh.running = True
    core.on_local("/odom", b"o2")
    assert [x[0] for x in core.mesh.sent] == [B]


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def stale_cfg():
    import copy
    c = copy.deepcopy(CFG)
    c["topics"][0]["stale_after_ms"] = 500
    return c


def test_stale_watchdog_publishes_one_zero_per_silence():
    clock = Clock()
    core, published, zeros = make(cfg=stale_cfg(), clock=clock)
    # Scheduled on the mesh thread at start.
    assert core.mesh.later and core.mesh.later[0][0] <= 0.1
    twist = "geometry_msgs/msg/Twist"
    # Nothing has arrived yet: no zero at start-up.
    clock.t += 10
    assert core.check_stale(clock.t) == []
    core.mesh.on_message(A, env("/cmd_vel", 1, type_=twist))
    clock.t += 0.4
    assert core.check_stale(clock.t) == []
    core.mesh.on_message(A, env("/cmd_vel", 2, type_=twist))
    clock.t += 0.45
    assert core.check_stale(clock.t) == []
    clock.t += 0.1
    assert core.check_stale(clock.t) == ["/alpha/cmd_vel"]
    assert zeros == ["/alpha/cmd_vel"]
    # Only once per silence.
    clock.t += 5
    assert core.check_stale(clock.t) == []
    # Armed again by the next message.
    core.mesh.on_message(A, env("/cmd_vel", 3, type_=twist))
    clock.t += 0.6
    assert core.check_stale(clock.t) == ["/alpha/cmd_vel"]
    assert core.topic_stats["/cmd_vel"]["stale_zero_published"] == 2


def test_link_loss_zero_disarms_the_stale_watchdog():
    clock = Clock()
    core, _, zeros = make(cfg=stale_cfg(), clock=clock)
    core.mesh.on_message(A, env("/cmd_vel", 1, type_="geometry_msgs/msg/Twist"))
    core.mesh.on_link(A, False)
    assert zeros == ["/alpha/cmd_vel"]
    clock.t += 5
    assert core.check_stale(clock.t) == []
    assert zeros == ["/alpha/cmd_vel"]


def test_boot_id_counts_runs_in_the_state_dir(tmp_path):
    from offline_protocol_ros2.core import next_boot_id
    from offline_protocol_ros2.envelope import boot_epoch

    a, b = next_boot_id(str(tmp_path)), next_boot_id(str(tmp_path))
    assert boot_epoch(a) == 1 and boot_epoch(b) == 2
    # No state directory: random id, which receivers treat as unordered.
    c = next_boot_id(str(tmp_path / "missing"))
    assert boot_epoch(c) is None and len(c) == 16


def test_reliable_dedup_across_interleaved_sender_runs():
    clock = Clock()
    core, published, _ = make(clock=clock)
    t = "std_msgs/msg/String"

    def m(sender, text):
        clock.t += 0.1  # stay under the inbound rate limit
        core.mesh.on_message(sender, text)

    # Run 1 sent seq 1 and 2; run 2 starts; the SDK then redelivers run 1's
    # messages between run 2's.
    m(A, env("/events", 1, type_=t, boot="1.aa", data=b"old1"))
    m(A, env("/events", 1, type_=t, boot="2.bb", data=b"new1"))
    m(A, env("/events", 1, type_=t, boot="1.aa", data=b"old1"))
    m(A, env("/events", 2, type_=t, boot="1.aa", data=b"old2"))
    m(A, env("/events", 2, type_=t, boot="2.bb", data=b"new2"))
    m(A, env("/events", 2, type_=t, boot="1.aa", data=b"old2"))
    assert [d for _, d in published] == [b"old1", b"new1", b"old2", b"new2"]
    assert core.stats["in_duplicate"] == 2


def test_failed_stop_does_not_disarm_watchdog(monkeypatch):
    from unittest.mock import Mock

    from offline_protocol_ros2 import core as core_module

    # ROS pytest plugins replace the root logging handlers in the images.
    report_failure = Mock()
    monkeypatch.setattr(core_module.log, "exception", report_failure)
    clock = Clock()
    core, _, zeros = make(cfg=stale_cfg(), clock=clock)
    publish = core._publish_zero

    def fail(local, topic):
        raise RuntimeError("temporary publisher failure")

    core._publish_zero = fail
    core.mesh.on_message(A, env("/cmd_vel", 1, type_="geometry_msgs/msg/Twist"))
    core.mesh.on_link(A, False)
    clock.t += 1
    assert core.check_stale(clock.t) == []
    assert core.topic_stats["/cmd_vel"].get("zero_publish_errors") == 2
    report_failure.assert_called_once_with("publishing a zero on %s failed", "/alpha/cmd_vel")
    clock.t += 60
    assert core.check_stale(clock.t) == []
    assert core.topic_stats["/cmd_vel"]["zero_publish_errors"] == 3
    assert report_failure.call_count == 2
    core._publish_zero = publish
    assert core.check_stale(clock.t) == ["/alpha/cmd_vel"]
    assert core.check_stale(clock.t) == []
    assert zeros == ["/alpha/cmd_vel"]


def test_failed_publication_cannot_hide_a_real_local_message():
    core, _, _ = make()

    def fail(local, topic, data):
        raise RuntimeError("temporary publisher failure")

    core._publish = fail
    core.mesh.on_message(A, env("/team", 1, type_="std_msgs/msg/String", data=b"ready"))
    assert core.stats["in_publish_error"] == 1
    core.on_local("/team", b"ready")
    assert {addr for addr, *_ in core.mesh.sent} == {A, B}
