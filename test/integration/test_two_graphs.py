# SPDX-License-Identifier: AGPL-3.0-only
"""End to end: two ROS 2 graphs that cannot see each other, bridged only
through two bridge nodes over the Offline Protocol SDK.

Graph A runs in ROS_DOMAIN_ID 11 and graph B in ROS_DOMAIN_ID 22, both with
discovery limited to localhost, so DDS gives them no path to each other. The
only path is bridge A <-> Offline Protocol peer stream (MLS encrypted) <->
bridge B. This test process joins both domains with two rclpy contexts to
publish on one side and listen on the other.

Needs a sourced ROS 2 workspace with this package built, and the
offline-protocol-sdk wheel installed. Run with ``pytest -s test/integration``.
"""

from __future__ import annotations

import json
import os
import secrets
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from typing import Any, Callable, Dict, List

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("offline_protocol_sdk")

import yaml  # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Int32, String  # noqa: E402

DOMAIN_A = 11
DOMAIN_B = 22
PORT_A = 47878
PORT_B = 47879
STATUS = "/offline_protocol_bridge/status"
LINK_TIMEOUT = 90.0
ARTIFACTS = os.environ.get("TEST_ARTIFACTS")


def isolation_env() -> Dict[str, str]:
    env = dict(os.environ)
    env.pop("ROS_DOMAIN_ID", None)
    distro = env.get("ROS_DISTRO", "")
    if distro in ("humble", "iron"):
        env["ROS_LOCALHOST_ONLY"] = "1"
    else:
        env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        env.pop("ROS_LOCALHOST_ONLY", None)
    env["PYTHONUNBUFFERED"] = "1"
    return env


# The test process itself must use the same discovery limits.
for _k, _v in isolation_env().items():
    if _k.startswith("ROS_"):
        os.environ[_k] = _v


def until(pred: Callable[[], Any], timeout: float, what: str, dump: Callable[[], str] = None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = pred()
        if value:
            return value
        time.sleep(0.05)
    extra = ("\n" + dump()) if dump else ""
    raise AssertionError(f"{what}: not within {timeout:g} s{extra}")


class Graph:
    """One rclpy context in one domain, spun on its own thread."""

    def __init__(self, name: str, domain: int) -> None:
        self.ctx = rclpy.context.Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.node = rclpy.create_node(f"probe_{name}", context=self.ctx)
        self.exe = SingleThreadedExecutor(context=self.ctx)
        self.exe.add_node(self.node)
        self.received: Dict[str, List[Any]] = {}
        self._arrivals: Dict[str, Dict[str, float]] = {}
        self.lock = threading.Lock()
        self.status: Dict[str, Any] = {}
        self._pubs: Dict[str, Any] = {}
        self._subs = []
        self.listen(STATUS, String, self._on_status)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self) -> None:
        try:
            self.exe.spin()
        except Exception:
            pass

    def _on_status(self, msg: String) -> None:
        try:
            self.status = json.loads(msg.data)
        except ValueError:
            pass

    def listen(self, topic: str, cls, cb=None, best_effort: bool = False,
               transient_local: bool = False) -> None:
        qos = QoSProfile(depth=100)
        if best_effort:
            qos.reliability = ReliabilityPolicy.BEST_EFFORT
        if transient_local:
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        def record(msg, topic=topic):
            now = time.monotonic()
            with self.lock:
                self.received.setdefault(topic, []).append(msg)
                data = getattr(msg, "data", None)
                if isinstance(data, str):
                    self._arrivals.setdefault(topic, {}).setdefault(data, now)

        self._subs.append(self.node.create_subscription(cls, topic, cb or record, qos))

    def got(self, topic: str) -> List[Any]:
        with self.lock:
            return list(self.received.get(topic, []))

    def arrivals(self, topic: str) -> Dict[str, float]:
        with self.lock:
            return dict(self._arrivals.get(topic, {}))

    def publisher(self, topic: str, cls):
        if topic not in self._pubs:
            self._pubs[topic] = self.node.create_publisher(cls, topic, QoSProfile(depth=100))
        return self._pubs[topic]

    def publish(self, topic: str, msg) -> None:
        self.publisher(topic, type(msg)).publish(msg)

    def wait_for_subscriber(self, topic: str, timeout: float = 20.0) -> None:
        pub = self._pubs[topic]
        until(lambda: pub.get_subscription_count() > 0, timeout, f"bridge subscribed to {topic}")

    def topic(self, name: str) -> Dict[str, int]:
        return (self.status.get("topics") or {}).get(name, {})

    def link_up(self) -> bool:
        peers = self.status.get("peers") or []
        return bool(peers) and all(p.get("link_up") for p in peers)

    def close(self) -> None:
        self.exe.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


def config(name: str, state: str, port: int, key_env: str) -> Dict[str, Any]:
    return {
        "bridge": {
            "name": name,
            "state_dir": state,
            "store_key_env": key_env,
            "status_period_s": 0.25,
            "link_check_period_s": 0.2,
        },
        "transport": {"lan": {"listen_host": "127.0.0.1", "listen_port": port}},
        "peers": [],
        "topics": [],
    }


A_TOPICS = [
    {"topic": "/chatter", "type": "std_msgs/msg/String", "direction": "out",
     "delivery": "reliable", "max_rate_hz": 100, "queue_depth": 100, "ttl_ms": 120000},
    {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "out",
     "delivery": "latest", "max_rate_hz": 5},
    {"topic": "/scan", "type": "sensor_msgs/msg/LaserScan", "direction": "out",
     "delivery": "latest", "max_rate_hz": 10, "max_message_bytes": 8192},
    {"topic": "/big", "type": "std_msgs/msg/String", "direction": "out",
     "delivery": "reliable", "max_rate_hz": 100, "max_message_bytes": 200},
    {"topic": "/rx_limited", "type": "std_msgs/msg/String", "direction": "out",
     "delivery": "reliable", "max_rate_hz": 100, "max_message_bytes": 10000},
    {"topic": "/rate_out", "type": "std_msgs/msg/Int32", "direction": "out",
     "delivery": "reliable", "max_rate_hz": 5, "queue_depth": 0},
    {"topic": "/rate_in", "type": "std_msgs/msg/Int32", "direction": "out",
     "delivery": "reliable", "max_rate_hz": 100, "queue_depth": 200},
    {"topic": "/typed", "type": "std_msgs/msg/String", "direction": "out",
     "delivery": "reliable", "max_rate_hz": 100},
    {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "in",
     "max_rate_hz": 50, "on_link_loss": "publish_zero", "stale_after_ms": 1000},
    {"topic": "/both", "type": "std_msgs/msg/String", "direction": "both",
     "delivery": "reliable", "max_rate_hz": 100, "remap": "/both"},
]

B_TOPICS = [
    # transient_local so messages published by a freshly restarted bridge
    # reach subscribers that match its new publisher a moment later.
    {"topic": "/chatter", "type": "std_msgs/msg/String", "direction": "in",
     "delivery": "reliable", "max_rate_hz": 100,
     "qos": {"reliability": "reliable", "durability": "transient_local", "depth": 50}},
    {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "in",
     "max_rate_hz": 100},
    {"topic": "/scan", "type": "sensor_msgs/msg/LaserScan", "direction": "in",
     "max_rate_hz": 100, "max_message_bytes": 8192},
    {"topic": "/big", "type": "std_msgs/msg/String", "direction": "in",
     "delivery": "reliable", "max_rate_hz": 100, "max_message_bytes": 10000},
    {"topic": "/rx_limited", "type": "std_msgs/msg/String", "direction": "in",
     "delivery": "reliable", "max_rate_hz": 100, "max_message_bytes": 300},
    {"topic": "/rate_out", "type": "std_msgs/msg/Int32", "direction": "in",
     "delivery": "reliable", "max_rate_hz": 100},
    {"topic": "/rate_in", "type": "std_msgs/msg/Int32", "direction": "in",
     "delivery": "reliable", "max_rate_hz": 2},
    {"topic": "/typed", "type": "std_msgs/msg/Int32", "direction": "in",
     "delivery": "reliable", "max_rate_hz": 100},
    {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "out",
     "delivery": "latest", "max_rate_hz": 50},
    {"topic": "/both", "type": "std_msgs/msg/String", "direction": "both",
     "delivery": "reliable", "max_rate_hz": 100, "remap": "/both"},
    # Listed as inbound here, but bridge A does not list it at all: the
    # sender's allowlist is what keeps it on robot A.
    {"topic": "/secret", "type": "std_msgs/msg/String", "direction": "in"},
]


class Bridges:
    def __init__(self) -> None:
        self.tmp = tempfile.mkdtemp(prefix="opros2-it-")
        self.env = isolation_env()
        self.env["OPROS2_KEY_A"] = secrets.token_hex(32)
        self.env["OPROS2_KEY_B"] = secrets.token_hex(32)
        self.procs: Dict[str, subprocess.Popen] = {}
        self.logs: Dict[str, str] = {}
        a = config("robot_a", os.path.join(self.tmp, "a"), PORT_A, "OPROS2_KEY_A")
        b = config("robot_b", os.path.join(self.tmp, "b"), PORT_B, "OPROS2_KEY_B")
        addr_a = self.identity(a)
        addr_b = self.identity(b)
        assert addr_a != addr_b
        # The identity is stable across runs of the tool.
        assert self.identity(a) == addr_a
        self.addr_a, self.addr_b = addr_a, addr_b
        a["peers"] = [{"name": "robot_b", "address": addr_b}]
        b["peers"] = [{"name": "robot_a", "address": addr_a,
                       "endpoint": f"127.0.0.1:{PORT_A}", "namespace": "/robot_a"}]
        a["topics"] = A_TOPICS
        b["topics"] = B_TOPICS
        self.paths = {"a": self.write("a.yaml", a), "b": self.write("b.yaml", b)}

    def write(self, name: str, data: Dict[str, Any]) -> str:
        path = os.path.join(self.tmp, name)
        with open(path, "w") as fh:
            yaml.safe_dump(data, fh, sort_keys=False)
        return path

    def identity(self, cfg: Dict[str, Any]) -> str:
        path = self.write(cfg["bridge"]["name"] + "-identity.yaml", cfg)
        out = subprocess.run(
            ["ros2", "run", "offline_protocol_ros2", "identity", "--config", path, "--json"],
            env=self.env, capture_output=True, text=True, timeout=120,
        )
        assert out.returncode == 0, out.stderr
        data = json.loads(out.stdout.strip().splitlines()[-1])
        assert data["name"] == cfg["bridge"]["name"]
        assert data["address"].startswith("off1")
        return data["address"]

    def start(self, which: str) -> None:
        env = dict(self.env)
        env["ROS_DOMAIN_ID"] = str(DOMAIN_A if which == "a" else DOMAIN_B)
        log_path = os.path.join(self.tmp, f"bridge_{which}.log")
        self.logs[which] = log_path
        log = open(log_path, "a")
        self.procs[which] = subprocess.Popen(
            ["ros2", "run", "offline_protocol_ros2", "bridge", "--ros-args",
             "-p", f"config_file:={self.paths[which]}"],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )

    def stop(self, which: str, sig=signal.SIGINT) -> None:
        proc = self.procs.pop(which, None)
        if proc is None:
            return
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(10)

    def pause(self, which: str) -> None:
        """SIGSTOP: the process stops sending, but its TCP stream stays open
        and the kernel keeps acknowledging, like a radio that goes quiet."""
        os.killpg(self.procs[which].pid, signal.SIGSTOP)

    def resume(self, which: str) -> None:
        os.killpg(self.procs[which].pid, signal.SIGCONT)

    def alive(self) -> bool:
        """Fails at once if a bridge process has exited."""
        for which, proc in self.procs.items():
            code = proc.poll()
            if code is not None:
                raise AssertionError(f"bridge {which} exited with code {code}\n{self.dump()}")
        return True

    def dump(self) -> str:
        parts = []
        for which, path in self.logs.items():
            try:
                with open(path) as fh:
                    lines = fh.readlines()[-60:]
            except OSError:
                lines = []
            parts.append(f"--- bridge {which} log (tail) ---\n" + "".join(lines))
        return "\n".join(parts)

    def close(self) -> None:
        for which in list(self.procs):
            self.stop(which)
        print(self.dump())
        if ARTIFACTS:
            os.makedirs(ARTIFACTS, exist_ok=True)
            for which, path in self.logs.items():
                shutil.copy(path, os.path.join(ARTIFACTS, os.path.basename(path)))
        shutil.rmtree(self.tmp, ignore_errors=True)


@pytest.fixture(scope="module")
def world():
    bridges = Bridges()
    ga = Graph("a", DOMAIN_A)
    gb = Graph("b", DOMAIN_B)
    try:
        bridges.start("a")
        bridges.start("b")
        until(lambda: bridges.alive() and ga.link_up() and gb.link_up(), LINK_TIMEOUT,
              "bridges linked over Offline Protocol", bridges.dump)
        # Listeners on B (and A) for everything the tests check.
        gb.listen("/robot_a/chatter", String, transient_local=True)
        gb.listen("/robot_a/pose", PoseStamped)
        gb.listen("/robot_a/scan", LaserScan)
        gb.listen("/robot_a/big", String)
        gb.listen("/robot_a/rx_limited", String)
        gb.listen("/robot_a/rate_out", Int32)
        gb.listen("/robot_a/rate_in", Int32)
        gb.listen("/robot_a/typed", Int32)
        gb.listen("/robot_a/secret", String)
        gb.listen("/secret", String)
        gb.listen("/robot_a/not_bridged", String)
        gb.listen("/not_bridged", String)
        gb.listen("/both", String)
        gb.listen("/cmd_vel", Twist)
        ga.listen("/cmd_vel", Twist)
        ga.listen("/both", String)
        time.sleep(2.0)
        yield bridges, ga, gb
    finally:
        bridges.close()
        ga.close()
        gb.close()


def test_graphs_are_isolated_without_the_bridge(world):
    bridges, ga, gb = world
    pub = ga.publisher("/isolation_probe", String)
    ga.publish("/isolation_probe", String(data="x"))
    time.sleep(2.0)
    # Graph B cannot discover graph A's publisher: different domain, localhost only.
    assert gb.node.count_publishers("/isolation_probe") == 0
    assert ga.node.count_publishers("/isolation_probe") >= 1
    # Each graph sees exactly one bridge status publisher: its own.
    assert gb.node.count_publishers(STATUS) == 1
    assert ga.node.count_publishers(STATUS) == 1
    assert ga.status["bridge"] == "robot_a" and gb.status["bridge"] == "robot_b"
    del pub


def test_std_msgs_string_reliable_arrives_complete_and_in_order(world):
    _, ga, gb = world
    ga.publisher("/chatter", String)
    ga.wait_for_subscriber("/chatter")
    for i in range(30):
        ga.publish("/chatter", String(data=f"hello {i}"))
        time.sleep(0.03)
    until(lambda: len(gb.got("/robot_a/chatter")) >= 30, 30, "30 chatter messages")
    time.sleep(0.5)
    assert [m.data for m in gb.got("/robot_a/chatter")] == [f"hello {i}" for i in range(30)]


def test_pose_stamped_latest_is_rate_limited_and_newest_wins(world):
    _, ga, gb = world
    ga.publisher("/pose", PoseStamped)
    ga.wait_for_subscriber("/pose")
    start = time.monotonic()
    for i in range(100):  # 2 s at 50 Hz into a 5 Hz topic
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(i)
        msg.pose.orientation.w = 1.0
        ga.publish("/pose", msg)
        time.sleep(0.02)
    elapsed = time.monotonic() - start
    until(lambda: gb.got("/robot_a/pose") and gb.got("/robot_a/pose")[-1].pose.position.x == 99.0,
          10, "the newest pose")
    got = gb.got("/robot_a/pose")
    limit = int(5 * (elapsed + 1.0)) + 2
    assert 5 <= len(got) <= limit, (len(got), limit)
    assert got[-1].header.frame_id == "map"
    xs = [m.pose.position.x for m in got]
    assert xs == sorted(xs), "latest delivery never goes backwards"
    assert ga.topic("/pose").get("out_replaced_latest", 0) > 30


def test_sensor_msgs_laserscan_crosses_intact(world):
    _, ga, gb = world
    ga.publisher("/scan", LaserScan)
    ga.wait_for_subscriber("/scan")
    msg = LaserScan()
    msg.header.frame_id = "laser"
    msg.angle_min, msg.angle_max, msg.angle_increment = -3.14, 3.14, 6.28 / 360
    msg.range_min, msg.range_max = 0.1, 30.0
    msg.ranges = [float(i % 30) + 0.5 for i in range(360)]
    msg.intensities = [1.0] * 360
    for _ in range(3):
        ga.publish("/scan", msg)
        time.sleep(0.3)
    until(lambda: gb.got("/robot_a/scan"), 15, "a laser scan")
    got = gb.got("/robot_a/scan")[-1]
    assert got.header.frame_id == "laser"
    assert list(got.ranges) == pytest.approx(list(msg.ranges))
    assert len(got.intensities) == 360


def test_twist_crosses_only_in_the_configured_direction(world):
    _, ga, gb = world
    # B -> A is configured (B out, A in).
    gb.publisher("/cmd_vel", Twist)
    gb.wait_for_subscriber("/cmd_vel")
    t = Twist()
    t.linear.x = 0.5
    t.angular.z = 0.25
    for _ in range(5):
        gb.publish("/cmd_vel", t)
        time.sleep(0.1)
    until(lambda: any(m.linear.x == 0.5 for m in ga.got("/cmd_vel")), 15, "cmd_vel on robot A")
    # A -> B is not: A lists /cmd_vel as in only, so it has no subscription.
    ga.publisher("/cmd_vel", Twist)
    t2 = Twist()
    t2.linear.x = 99.0
    for _ in range(5):
        ga.publish("/cmd_vel", t2)
        time.sleep(0.1)
    time.sleep(2.0)
    assert not any(m.linear.x == 99.0 for m in gb.got("/cmd_vel"))
    assert "out_offered" not in ga.topic("/cmd_vel")


def test_unlisted_topics_do_not_cross(world):
    _, ga, gb = world
    for _ in range(10):
        ga.publish("/secret", String(data="classified"))
        ga.publish("/not_bridged", String(data="local only"))
        time.sleep(0.1)
    time.sleep(3.0)
    for topic in ("/secret", "/robot_a/secret", "/not_bridged", "/robot_a/not_bridged"):
        assert gb.got(topic) == [], topic
    # And A never subscribed to them.
    assert ga.node.count_subscribers("/secret") == 0
    assert ga.node.count_subscribers("/not_bridged") == 0


def test_size_limits_hold_on_sender_and_receiver(world):
    _, ga, gb = world
    ga.publisher("/big", String)
    ga.wait_for_subscriber("/big")
    ga.publish("/big", String(data="s" * 100))
    ga.publish("/big", String(data="L" * 1000))
    until(lambda: gb.got("/robot_a/big"), 15, "the small message")
    time.sleep(1.5)
    assert [m.data for m in gb.got("/robot_a/big")] == ["s" * 100]
    until(lambda: ga.topic("/big").get("out_dropped_oversize") == 1, 5, "sender oversize count")

    # A allows 10000 bytes, B allows 300: B refuses it.
    ga.publisher("/rx_limited", String)
    ga.wait_for_subscriber("/rx_limited")
    ga.publish("/rx_limited", String(data="m" * 1000))
    ga.publish("/rx_limited", String(data="ok"))
    until(lambda: gb.got("/robot_a/rx_limited"), 15, "the small rx_limited message")
    until(lambda: gb.topic("/rx_limited").get("in_oversize", 0) >= 1, 10, "receiver oversize count")
    assert [m.data for m in gb.got("/robot_a/rx_limited")] == ["ok"]


def test_rate_limits_hold_on_sender_and_receiver(world):
    _, ga, gb = world
    ga.publisher("/rate_out", Int32)
    ga.publisher("/rate_in", Int32)
    ga.wait_for_subscriber("/rate_out")
    ga.wait_for_subscriber("/rate_in")
    start = time.monotonic()
    # 7.5 s at 20 Hz. The receiver holds up to max_pending_per_peer (64)
    # over-rate reliable messages and publishes them at its own rate, so
    # this sends well over that to see the excess dropped.
    for i in range(150):
        ga.publish("/rate_out", Int32(data=i))
        ga.publish("/rate_in", Int32(data=i))
        time.sleep(0.05)
    elapsed = time.monotonic() - start
    time.sleep(3.0)
    sent_out = len(gb.got("/robot_a/rate_out"))
    got_in = len(gb.got("/robot_a/rate_in"))
    # Sender: 5 Hz, no queue, excess dropped at the source.
    assert 5 <= sent_out <= int(5 * elapsed) + 2, sent_out
    assert ga.topic("/rate_out").get("out_dropped_rate", 0) >= 30
    # Receiver: 2 Hz (with 20 % slack and a burst of 3). B publishes no
    # faster than that, holds a bounded backlog and drops the rest.
    assert 2 <= got_in <= int(2.4 * (elapsed + 3.0)) + 3, got_in
    assert gb.topic("/rate_in").get("in_rate", 0) >= 30
    assert gb.topic("/rate_in").get("in_held_for_rate", 0) >= 30
    # The held ones keep coming out at B's rate after the sender stopped.
    n = len(gb.got("/robot_a/rate_in"))
    time.sleep(3.0)
    assert len(gb.got("/robot_a/rate_in")) > n


def test_type_mismatch_is_refused(world):
    _, ga, gb = world
    ga.publisher("/typed", String)
    ga.wait_for_subscriber("/typed")
    for _ in range(3):
        ga.publish("/typed", String(data="not an int"))
        time.sleep(0.2)
    until(lambda: gb.topic("/typed").get("in_type_mismatch", 0) >= 3, 15, "type mismatch drops")
    assert gb.got("/robot_a/typed") == []


def test_both_directions_without_loops(world):
    _, ga, gb = world
    ga.publisher("/both", String)
    ga.wait_for_subscriber("/both")
    ga.publish("/both", String(data="ping-once"))
    until(lambda: [m.data for m in gb.got("/both")] == ["ping-once"], 15, "ping on B")
    time.sleep(3.0)
    # B published it once, its own subscription heard it and did not send it back.
    assert [m.data for m in gb.got("/both")] == ["ping-once"]
    assert [m.data for m in ga.got("/both")] == ["ping-once"]  # only the original
    assert gb.topic("/both").get("echo_suppressed", 0) >= 1
    # The other way round works too.
    gb.publisher("/both", String)
    gb.publish("/both", String(data="pong-once"))
    until(lambda: "pong-once" in [m.data for m in ga.got("/both")], 15, "pong on A")
    time.sleep(3.0)
    assert [m.data for m in ga.got("/both")].count("pong-once") == 1
    assert [m.data for m in gb.got("/both")].count("pong-once") == 1


def test_latency_through_two_bridges_on_loopback(world):
    """Measures publish-to-receive time through both bridges (one process
    clock, so no skew). Reported in the log; the bound is loose on purpose."""
    _, ga, gb = world
    ga.publisher("/chatter", String)
    stamps = {}
    for i in range(40):
        key = f"latency {i}"
        stamps[key] = time.monotonic()
        ga.publish("/chatter", String(data=key))
        time.sleep(0.1)
    until(lambda: set(stamps) <= {m.data for m in gb.got("/robot_a/chatter")}, 30, "latency probes")
    arrivals = gb.arrivals("/robot_a/chatter")
    lat = sorted((arrivals[k] - stamps[k]) * 1000 for k in stamps)
    p50, p95 = lat[len(lat) // 2], lat[int(len(lat) * 0.95) - 1]
    print(f"\nLATENCY reliable String via two bridges, loopback: p50 {p50:.1f} ms, p95 {p95:.1f} ms, max {lat[-1]:.1f} ms")
    assert p50 < 500


def test_silent_operator_gets_a_zero_from_the_staleness_watchdog(world):
    """The operator's bridge stops sending while its stream stays open (the
    case where link-loss detection takes about 30 s). Robot A's /cmd_vel has
    stale_after_ms: 1000, so A publishes a zero Twist about a second after
    the last command, with the link still reported up."""
    bridges, ga, gb = world
    gb.publisher("/cmd_vel", Twist)
    gb.wait_for_subscriber("/cmd_vel")
    t = Twist()
    t.linear.x = 0.3
    stop = threading.Event()

    def pump():
        while not stop.is_set():
            gb.publish("/cmd_vel", t)
            time.sleep(0.05)

    th = threading.Thread(target=pump, daemon=True)
    th.start()
    try:
        until(lambda: any(m.linear.x == 0.3 for m in ga.got("/cmd_vel")), 15, "cmd_vel 0.3 on A")
        time.sleep(0.5)
        stale_before = ga.topic("/cmd_vel").get("stale_zero_published", 0)
        n_before = len(ga.got("/cmd_vel"))
        bridges.pause("b")
        t0 = time.monotonic()
        until(lambda: any(m.linear.x == 0.0 for m in ga.got("/cmd_vel")[n_before:]), 10,
              "a zero Twist after the operator went quiet", bridges.dump)
        waited = time.monotonic() - t0
        print(f"\nSTALE zero Twist {waited * 1000:.0f} ms after the operator bridge went quiet "
              "(stale_after_ms 1000)")
        assert waited < 4.0, waited
        until(lambda: ga.topic("/cmd_vel").get("stale_zero_published", 0) > stale_before, 5,
              "stale counter")
        assert ga.link_up(), "the link is still up: the watchdog stopped the robot, not link loss"
        assert ga.topic("/cmd_vel").get("link_loss_zero_published", 0) == 0
    finally:
        bridges.resume("b")
        stop.set()
        th.join(5)
    until(lambda: bridges.alive() and ga.link_up() and gb.link_up(), LINK_TIMEOUT,
          "link after the operator bridge resumed", bridges.dump)
    # Let any command flushed on resume, and its own stale zero, pass.
    time.sleep(2.5)


def test_link_loss_stops_the_robot_and_nothing_piles_up(world):
    bridges, ga, gb = world
    zero_before = len([m for m in ga.got("/cmd_vel") if m.linear.x == 0.0 and m.angular.z == 0.0])
    bridges.stop("b")
    until(lambda: not ga.link_up(), 30, "A noticing the link is down", bridges.dump)
    # The inbound /cmd_vel gets a zero Twist so the base stops.
    until(
        lambda: len([m for m in ga.got("/cmd_vel") if m.linear.x == 0.0 and m.angular.z == 0.0])
        > zero_before,
        15, "a zero Twist on link loss",
    )
    until(lambda: ga.topic("/cmd_vel").get("link_loss_zero_published", 0) >= 1, 5,
          "link-loss counter")

    # Latest values while the link is down are dropped at once, not queued.
    drops_before = ga.status["mesh"]["no_link_drops"]
    for i in range(20):
        msg = PoseStamped()
        msg.pose.position.x = 1000.0 + i
        ga.publish("/pose", msg)
        time.sleep(0.05)
    until(lambda: ga.status["mesh"]["no_link_drops"] > drops_before, 10, "no-link drops counted")
    assert ga.topic("/pose").get("out_pending", 0) <= 1

    # Reliable messages wait in the SDK's bounded store and arrive after
    # the peer comes back.
    for i in range(3):
        ga.publish("/chatter", String(data=f"while you were away {i}"))
        time.sleep(0.1)
    time.sleep(1.0)
    old_boot = gb.status.get("boot")
    bridges.start("b")
    until(lambda: bridges.alive() and gb.status.get("boot") not in (None, old_boot)
          and ga.link_up() and gb.link_up(), LINK_TIMEOUT, "link back up", bridges.dump)
    # The restarted bridge received and published them...
    until(lambda: gb.topic("/chatter").get("published", 0) >= 3, 60,
          "queued reliable messages published by the restarted bridge",
          lambda: json.dumps([ga.status, gb.status], indent=1) + bridges.dump())
    # ...and they reached a subscriber in graph B. Order across a reconnect
    # is not guaranteed by the SDK, so compare as a set.
    wanted = {f"while you were away {i}" for i in range(3)}
    until(
        lambda: wanted <= {m.data for m in gb.got("/robot_a/chatter")},
        30, "queued reliable messages received in graph B",
        lambda: repr([m.data for m in gb.got("/robot_a/chatter")]) + "\n"
        + json.dumps(gb.status, indent=1),
    )
    # And live traffic flows again.
    msg = PoseStamped()
    msg.pose.position.x = 4242.0
    until_count = len(gb.got("/robot_a/pose"))
    for _ in range(10):
        ga.publish("/pose", msg)
        time.sleep(0.2)
        if len(gb.got("/robot_a/pose")) > until_count:
            break
    until(lambda: any(m.pose.position.x == 4242.0 for m in gb.got("/robot_a/pose")), 15,
          "pose after reconnect")
