# SPDX-License-Identifier: AGPL-3.0-only
"""A Humble robot and a Jazzy operator station, bridged over the Offline
Protocol stream.

Each side is its own container built from docker/Dockerfile for its distro,
with its own ROS graph (its own domain id, discovery limited to the
container's loopback). The two containers share one Docker network, and the
only thing that crosses it is the two bridge nodes' peer stream. Traffic is
made and checked with test/netem/probe.py running inside each container.

Runs on a Docker host, not inside ROS:

    docker build -f docker/Dockerfile --build-arg ROS_DISTRO=humble -t opros2:humble .
    docker build -f docker/Dockerfile --build-arg ROS_DISTRO=jazzy -t opros2:jazzy .
    OPROS2_CROSSDISTRO=1 python3 -m pytest -v -s test/crossdistro
"""

from __future__ import annotations

import json
import os
import queue
import secrets
import shutil
import subprocess
import threading
import time

import pytest
import yaml

if os.environ.get("OPROS2_CROSSDISTRO") != "1" or shutil.which("docker") is None:
    pytest.skip("set OPROS2_CROSSDISTRO=1 on a Docker host", allow_module_level=True)

NET = "opros2-crossdistro"
PORT = 7878
SRC = "/ws/src/offline_protocol_ros2"
SETUP = "source /opt/ros/$ROS_DISTRO/setup.bash && source /ws/install/setup.bash"
STR = "std_msgs/msg/String"
POSE = "geometry_msgs/msg/PoseStamped"
TWIST = "geometry_msgs/msg/Twist"
SCAN = "sensor_msgs/msg/LaserScan"
IMAGE = "sensor_msgs/msg/Image"


def docker(*args, check=True, **kw):
    out = subprocess.run(["docker", *args], capture_output=True, text=True, **kw)
    if check and out.returncode != 0:
        raise RuntimeError(f"docker {' '.join(args[:3])}: {out.stderr.strip()}")
    return out


def until(pred, timeout, what, dump=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = pred()
        if value:
            return value
        time.sleep(0.2)
    raise AssertionError(f"{what}: not within {timeout} s" + (("\n" + dump()) if dump else ""))


class Probe:
    """The JSON-lines probe from test/netem, inside a container."""

    def __init__(self, box: "Box") -> None:
        self.proc = subprocess.Popen(
            ["docker", "exec", "-i", box.name, "bash", "-c", f"{SETUP} && exec python3 -u {SRC}/test/netem/probe.py"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
        )
        self._q: "queue.Queue[dict]" = queue.Queue()
        self._id = 0
        self._lock = threading.Lock()
        threading.Thread(target=self._read, daemon=True).start()
        assert self._q.get(timeout=120).get("ready")

    def _read(self):
        for line in self.proc.stdout:
            try:
                self._q.put(json.loads(line))
            except ValueError:
                pass

    def cmd(self, op, timeout=60, **kw):
        with self._lock:
            self._id += 1
            rid = self._id
            self.proc.stdin.write(json.dumps(dict(kw, op=op, id=rid)) + "\n")
            self.proc.stdin.flush()
            while True:
                reply = self._q.get(timeout=timeout)
                if reply.get("id") == rid:
                    break
        assert not reply.get("error"), reply
        return reply

    def keys(self, topic):
        return self.cmd("got", topic=topic)["keys"]

    def got(self, topic):
        return self.cmd("got", topic=topic)

    def close(self):
        try:
            self.proc.stdin.write(json.dumps({"op": "quit"}) + "\n")
            self.proc.stdin.flush()
            self.proc.wait(10)
        except Exception:
            self.proc.kill()


class Box:
    """One container: one distro, one ROS graph, one bridge."""

    def __init__(self, name: str, distro: str, domain: int) -> None:
        self.name = name
        self.distro = distro
        env = ["-e", f"ROS_DOMAIN_ID={domain}", "-e", f"OPROS2_KEY={secrets.token_hex(32)}"]
        if distro == "humble":
            env += ["-e", "ROS_LOCALHOST_ONLY=1"]
        else:
            env += ["-e", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"]
        docker("rm", "-f", name, check=False)
        docker("run", "-d", "--rm", "--name", name, "--network", NET, *env,
               os.environ.get(f"OPROS2_IMAGE_{distro.upper()}", f"opros2:{distro}"), "sleep", "infinity")
        self.ip = docker("inspect", "-f", "{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}",
                         name).stdout.strip()
        self.cfg = {
            "bridge": {"name": name, "state_dir": "/tmp/state", "store_key_env": "OPROS2_KEY",
                       "status_period_s": 0.5, "link_check_period_s": 0.2},
            "transport": {"lan": {"listen_host": "0.0.0.0", "listen_port": PORT}},
            "peers": [],
            "topics": [],
        }
        self.write_config()
        out = self.sh("ros2 run offline_protocol_ros2 identity --config /tmp/bridge.yaml --json")
        self.address = json.loads(out.strip().splitlines()[-1])["address"]
        self.probe = None

    def sh(self, script: str) -> str:
        out = docker("exec", self.name, "bash", "-c", f"{SETUP} && {script}", timeout=180)
        return out.stdout

    def write_config(self) -> None:
        docker("exec", "-i", self.name, "tee", "/tmp/bridge.yaml", input=yaml.safe_dump(self.cfg))

    def start_bridge(self) -> None:
        self.write_config()
        docker("exec", "-d", self.name, "bash", "-c",
               f"{SETUP} && exec ros2 run offline_protocol_ros2 bridge --ros-args "
               f"-p config_file:=/tmp/bridge.yaml > /tmp/bridge.log 2>&1")

    def status(self):
        return self.probe.cmd("status")["status"] if self.probe else {}

    def log(self) -> str:
        return docker("exec", self.name, "tail", "-n", "60", "/tmp/bridge.log", check=False).stdout

    def close(self) -> None:
        if self.probe:
            self.probe.close()
        docker("rm", "-f", self.name, check=False)


@pytest.fixture
def boxes():
    docker("network", "rm", NET, check=False)
    docker("network", "create", NET)
    made = []
    try:
        robot = Box("robot-humble", "humble", 31)
        made.append(robot)
        op = Box("operator-jazzy", "jazzy", 32)
        made.append(op)
        yield robot, op
    finally:
        for b in made:
            if os.environ.get("TEST_ARTIFACTS"):
                os.makedirs(os.environ["TEST_ARTIFACTS"], exist_ok=True)
                with open(os.path.join(os.environ["TEST_ARTIFACTS"], f"crossdistro-{b.name}.log"), "w") as fh:
                    fh.write(b.log())
            b.close()
        docker("network", "rm", NET, check=False)


def test_a_humble_robot_and_a_jazzy_operator_station(boxes):
    robot, op = boxes
    robot.cfg["peers"] = [{"name": "operator", "address": op.address}]
    op.cfg["peers"] = [{"name": "robot", "address": robot.address, "endpoint": f"{robot.ip}:{PORT}",
                        "namespace": "/robot"}]
    robot.cfg["topics"] = [
        {"topic": "/chatter", "type": STR, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 50, "queue_depth": 100, "ttl_ms": 60000},
        {"topic": "/pose", "type": POSE, "direction": "out", "delivery": "latest", "max_rate_hz": 10},
        {"topic": "/scan", "type": SCAN, "direction": "out", "delivery": "latest", "max_rate_hz": 5,
         "max_message_bytes": 8192},
        {"topic": "/camera", "type": IMAGE, "direction": "out", "delivery": "latest", "max_rate_hz": 5,
         "max_message_bytes": 120000},
        {"topic": "/cmd_vel", "type": TWIST, "direction": "in", "max_rate_hz": 50},
    ]
    op.cfg["topics"] = [
        dict(t, direction="in") for t in robot.cfg["topics"] if t["direction"] == "out"
    ] + [{"topic": "/cmd_vel", "type": TWIST, "direction": "out", "delivery": "latest", "max_rate_hz": 50}]
    robot.start_bridge()
    op.start_bridge()
    robot.probe = Probe(robot)
    op.probe = Probe(op)

    def dump():
        return "\n".join(f"--- {b.name} ---\n{b.log()}\n{json.dumps(b.status(), sort_keys=True)}"
                         for b in (robot, op))

    until(lambda: all((b.status().get("peers") or [{}])[0].get("link_up") for b in (robot, op)), 120,
          "the Humble and Jazzy bridges linked", dump)

    op.probe.cmd("sub", topic="/robot/chatter", type=STR, qos={"depth": 1000})
    op.probe.cmd("sub", topic="/robot/pose", type=POSE)
    op.probe.cmd("sub", topic="/robot/scan", type=SCAN)
    op.probe.cmd("sub", topic="/robot/camera", type=IMAGE)
    op.probe.cmd("sub", topic="/secret", type=STR)
    op.probe.cmd("sub", topic="/robot/secret", type=STR)
    robot.probe.cmd("sub", topic="/cmd_vel", type=TWIST)
    for topic, ty in (("/chatter", STR), ("/pose", POSE), ("/scan", SCAN), ("/camera", IMAGE)):
        assert robot.probe.cmd("wait_subscribers", topic=topic, type=ty, timeout_s=30)["ok"], topic
    assert op.probe.cmd("wait_subscribers", topic="/cmd_vel", type=TWIST, timeout_s=30)["ok"]
    for topic in ("/robot/chatter", "/robot/pose", "/robot/scan", "/robot/camera"):
        assert op.probe.cmd("wait_publishers", topic=topic, timeout_s=30)["ok"], topic

    robot.probe.cmd("pub", topic="/chatter", type=STR, count=50, rate_hz=10, tag="c")
    robot.probe.cmd("pub", topic="/pose", type=POSE, count=50, rate_hz=10, tag="p")
    robot.probe.cmd("pub", topic="/scan", type=SCAN, count=20, rate_hz=5, size=1440, tag="s")
    robot.probe.cmd("pub", topic="/camera", type=IMAGE, count=10, rate_hz=2, size=100000, tag="i")
    robot.probe.cmd("pub", topic="/secret", type=STR, count=20, rate_hz=10, tag="x")

    want = [f"c:{i}" for i in range(50)]
    until(lambda: set(want) <= set(op.probe.keys("/robot/chatter")), 60, "50 strings from Humble on Jazzy", dump)
    until(lambda: len(op.probe.keys("/robot/camera")) >= 3, 60, "images from Humble on Jazzy", dump)
    until(lambda: robot.probe.cmd("job", job="/camera:i").get("done"), 60, "the images published", dump)
    time.sleep(1)
    # The commands go after the images: while a 100 KB image is being
    # received, the operator's SDK sends nothing else, so with both at
    # once how many 10 Hz commands get through depends on the runner's
    # speed (26 and 9 of 50 in two CI runs). That effect is measured on its
    # own in test/netem/test_netem_load.py::test_commands_while_large_messages_arrive.
    op.probe.cmd("pub", topic="/cmd_vel", type=TWIST, count=50, rate_hz=10, start=1)
    until(lambda: len([k for k in robot.probe.keys("/cmd_vel") if k != "ZERO"]) >= 40, 60,
          "Twists from Jazzy on Humble", dump)
    time.sleep(3)
    chatter = op.probe.keys("/robot/chatter")
    poses = op.probe.keys("/robot/pose")
    scans = op.probe.got("/robot/scan")
    images = op.probe.got("/robot/camera")
    cmds = [int(k) for k in robot.probe.keys("/cmd_vel") if k != "ZERO"]
    assert chatter == want, chatter[:10]
    assert len(poses) >= 25 and poses == sorted(poses, key=lambda k: int(k.split(":")[1]))
    assert len(scans["keys"]) >= 5
    assert images["intact"], "an image arrived with different bytes"
    assert cmds == sorted(cmds) and set(cmds) <= set(range(1, 51))
    # Not listed: never crosses, under either name.
    assert op.probe.keys("/secret") == [] and op.probe.keys("/robot/secret") == []
    # The graphs cannot see each other: the Jazzy graph has no /chatter at all.
    assert op.probe.cmd("count", topic="/chatter")["publishers"] == 0
    assert robot.probe.cmd("count", topic="/robot/chatter")["subscribers"] == 0
    rs, os_ = robot.status(), op.status()
    print("\nCROSSDISTRO " + json.dumps({
        "chatter": len(chatter), "poses": len(poses), "scans": len(scans["keys"]),
        "images": len(images["keys"]), "cmd_vel": len(cmds),
        "robot": robot.distro, "operator": op.distro,
        "robot_topics": rs.get("topics"), "operator_topics": os_.get("topics"),
        "robot_mesh": rs.get("mesh"), "operator_mesh": os_.get("mesh")}, sort_keys=True))
