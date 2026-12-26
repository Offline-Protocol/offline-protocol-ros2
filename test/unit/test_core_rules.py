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
    def __init__(self, cfg, on_message, on_link):
        self.cfg = cfg
        self.on_message = on_message
        self.on_link = on_link
        self.sent = []
        self.up = {p.address: True for p in cfg.peers}
        self.stats = {}

    @property
    def links(self):
        return {a: FakeLink(u) for a, u in self.up.items()}

    def start(self):
        return "off1qself0000000000000000000000000000000000"

    def stop(self):
        pass

    def call_soon(self, fn):
        fn()

    def call_later(self, delay, fn):
        pass

    def send(self, address, text, *, delivery, priority, ttl_ms):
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


def make(validate=None):
    published, zeros = [], []
    core = BridgeCore(
        parse_config(CFG),
        publish=lambda local, t, data: published.append((local, data)),
        validate=validate,
        publish_zero=lambda local, t: zeros.append(local),
        mesh_factory=FakeMesh,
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
