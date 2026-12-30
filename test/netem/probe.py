# SPDX-License-Identifier: AGPL-3.0-only
"""A remote-controlled ROS 2 probe for the network-impairment tests.

Runs inside one machine's network namespace (``ip netns exec``), joins that
machine's ROS graph, and takes one JSON command per line on stdin. Each
command gets one JSON reply line on stdout with the same ``id``.

Every message the probe publishes carries a tag and a sequence number in a
field that survives the trip (``data`` of a String, ``frame_id`` of a
header, ``linear.x`` of a Twist, ``data`` of an Int32), and payload bytes
that can be checked on arrival. Subscriptions record, per topic, the keys
that arrived, in arrival order, with their arrival time and whether the
payload was intact.
"""

from __future__ import annotations

import array
import json
import sys
import threading
import time
import traceback

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

STATUS = "/offline_protocol_bridge/status"


def qos_from(spec) -> QoSProfile:
    spec = spec or {}
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=int(spec.get("depth", 100)),
        reliability=(ReliabilityPolicy.BEST_EFFORT if spec.get("reliability") == "best_effort"
                     else ReliabilityPolicy.RELIABLE),
        durability=(DurabilityPolicy.TRANSIENT_LOCAL if spec.get("durability") == "transient_local"
                    else DurabilityPolicy.VOLATILE),
    )


def payload(i: int, size: int) -> bytes:
    if size <= 0:
        return b""
    unit = (i.to_bytes(4, "big") + b"opros2-probe")
    return (unit * (size // len(unit) + 1))[:size]


def build(cls_name: str, tag: str, i: int, size: int):
    cls = get_message(cls_name)
    msg = cls()
    key = f"{tag}:{i}"
    if cls_name == "std_msgs/msg/String":
        pad = size - len(key) - 1
        msg.data = key + ":" + ("p" * max(0, pad))
    elif cls_name == "std_msgs/msg/Int32":
        msg.data = i
    elif cls_name == "geometry_msgs/msg/Twist":
        msg.linear.x = float(i)
        msg.angular.z = 1.0
    elif hasattr(msg, "header"):
        msg.header.frame_id = key
        if hasattr(msg, "pose") and hasattr(msg.pose, "position"):
            msg.pose.position.x = float(i)
            msg.pose.orientation.w = 1.0
        if cls_name == "sensor_msgs/msg/Image":
            data = payload(i, size)
            msg.height, msg.width, msg.encoding, msg.step = 1, len(data), "mono8", len(data)
            msg.data = array.array("B", data)
        elif cls_name == "sensor_msgs/msg/PointCloud2":
            data = payload(i, size - size % 16)
            msg.height, msg.width, msg.point_step = 1, len(data) // 16, 16
            msg.row_step = len(data)
            msg.data = array.array("B", data)
        elif cls_name == "sensor_msgs/msg/LaserScan":
            n = max(1, size // 4)
            msg.ranges = [float((i + k) % 30) for k in range(n)]
    else:
        raise ValueError(f"the probe cannot build {cls_name}")
    return msg


def key_of(cls_name: str, msg):
    """(key, intact) for a received message."""
    if cls_name == "std_msgs/msg/String":
        parts = msg.data.split(":", 2)
        return (":".join(parts[:2]), True)
    if cls_name == "std_msgs/msg/Int32":
        return (str(msg.data), True)
    if cls_name == "geometry_msgs/msg/Twist":
        if msg.linear.x == 0.0 and msg.angular.z == 0.0:
            return ("ZERO", True)
        return (str(int(msg.linear.x)), True)
    if hasattr(msg, "header"):
        key = msg.header.frame_id
        if not key:
            return ("ZERO", True)
        intact = True
        if cls_name in ("sensor_msgs/msg/Image", "sensor_msgs/msg/PointCloud2"):
            try:
                i = int(key.rsplit(":", 1)[1])
            except (IndexError, ValueError):
                i = -1
            data = bytes(msg.data)
            intact = data == payload(i, len(data))
        return (key, intact)
    return (repr(msg)[:40], True)


class Probe:
    def __init__(self) -> None:
        rclpy.init()
        self.node = rclpy.create_node("netem_probe")
        # One executor thread. With rclpy's MultiThreadedExecutor on Jazzy
        # the executor threads held the GIL for up to a second at a time, so
        # the publishing threads below fell behind and then sent their
        # backlog at once; a `latest` topic rightly keeps only the newest of
        # such a burst, which showed up as Twist commands "lost" on a clean
        # link (60 to 96 of 100 on Jazzy, 98 to 100 on Humble). The callbacks
        # here only record what arrived, so one thread is enough.
        self.exe = SingleThreadedExecutor()
        self.exe.add_node(self.node)
        self.lock = threading.Lock()
        self.subs = {}
        self.pubs = {}
        self.got = {}
        self.status = {}
        self.status_history = []
        self.jobs = {}
        self._sub(STATUS, "std_msgs/msg/String", {"depth": 10}, status=True)
        threading.Thread(target=self.exe.spin, daemon=True).start()

    def _sub(self, topic, type_name, qos, status=False, name=None):
        cls = get_message(type_name)
        rec_name = name or topic

        def cb(msg, type_name=type_name, rec_name=rec_name):
            now = time.monotonic()
            if status:
                try:
                    self.status = json.loads(msg.data)
                except ValueError:
                    return
                with self.lock:
                    self.status_history.append((now, self.status))
                    del self.status_history[:-600]
                return
            key, intact = key_of(type_name, msg)
            with self.lock:
                self.got.setdefault(rec_name, []).append((key, now, intact))

        sub = self.node.create_subscription(cls, topic, cb, qos_from(qos))
        self.subs.setdefault(rec_name, []).append(sub)

    # -- commands -------------------------------------------------------------

    def cmd_sub(self, c):
        self._sub(c["topic"], c["type"], c.get("qos"), name=c.get("name"))
        return {}

    def cmd_unsub(self, c):
        for sub in self.subs.pop(c.get("name") or c["topic"], []):
            self.node.destroy_subscription(sub)
        return {}

    def _publisher(self, c):
        key = (c["topic"], c.get("pub_id", 0))
        if key not in self.pubs:
            qos = c.get("qos")
            self.pubs[key] = self.node.create_publisher(get_message(c["type"]), c["topic"], qos_from(qos))
        return self.pubs[key]

    def cmd_pub(self, c):
        """Publish ``count`` messages at ``rate_hz`` in a thread; returns at once."""
        pub = self._publisher(c)
        job = c.get("job") or f"{c['topic']}:{c.get('tag', 'm')}"
        state = {"done": False, "sent": 0, "error": None, "times": []}
        self.jobs[job] = state
        tag, size = c.get("tag", "m"), int(c.get("size", 0))
        start, count = int(c.get("start", 0)), int(c.get("count", 1))
        period = 1.0 / float(c["rate_hz"]) if c.get("rate_hz") else 0.0

        def run():
            try:
                t0 = time.monotonic()
                for k in range(count):
                    if state.get("stop"):
                        break
                    msg = build(c["type"], tag, start + k, size)
                    state["times"].append(time.monotonic())
                    pub.publish(msg)
                    state["sent"] += 1
                    if period:
                        delay = t0 + (k + 1) * period - time.monotonic()
                        if delay > 0:
                            time.sleep(delay)
            except Exception as exc:  # reported through the job state
                state["error"] = repr(exc)
            state["done"] = True

        threading.Thread(target=run, daemon=True).start()
        return {"job": job}

    def cmd_job(self, c):
        return dict(self.jobs.get(c["job"], {"done": True, "sent": 0, "missing": True}))

    def cmd_stop_job(self, c):
        if c["job"] in self.jobs:
            self.jobs[c["job"]]["stop"] = True
        return {}

    def cmd_got(self, c):
        name = c.get("name") or c["topic"]
        with self.lock:
            items = list(self.got.get(name, []))
        return {"keys": [k for k, _, _ in items], "times": [t for _, t, _ in items],
                "intact": all(ok for _, _, ok in items), "now": time.monotonic()}

    def cmd_clear(self, c):
        with self.lock:
            self.got.pop(c.get("name") or c["topic"], None)
        return {}

    def cmd_clear_status(self, c):
        """Forgets the last status, so the next one comes from a bridge
        started after this call."""
        self.status = {}
        return {}

    def cmd_status(self, c):
        return {"status": self.status}

    def cmd_status_history(self, c):
        with self.lock:
            return {"history": list(self.status_history)}

    def cmd_count(self, c):
        return {"publishers": self.node.count_publishers(c["topic"]),
                "subscribers": self.node.count_subscribers(c["topic"])}

    def cmd_wait_subscribers(self, c):
        pub = self._publisher(c)
        deadline = time.monotonic() + float(c.get("timeout_s", 20))
        while time.monotonic() < deadline:
            if pub.get_subscription_count() >= int(c.get("n", 1)):
                return {"ok": True}
            time.sleep(0.05)
        return {"ok": False}

    def cmd_wait_publishers(self, c):
        """Waits until this graph knows ``n`` publishers on ``topic`` (for a
        subscription made just before traffic starts)."""
        deadline = time.monotonic() + float(c.get("timeout_s", 20))
        while time.monotonic() < deadline:
            if self.node.count_publishers(c["topic"]) >= int(c.get("n", 1)):
                return {"ok": True}
            time.sleep(0.05)
        return {"ok": False}

    def cmd_now(self, c):
        return {"now": time.monotonic(), "wall": time.time()}


def main() -> int:
    probe = Probe()
    print(json.dumps({"id": 0, "ready": True}), flush=True)
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            c = json.loads(line)
        except ValueError:
            continue
        if c.get("op") == "quit":
            break
        try:
            out = getattr(probe, "cmd_" + c["op"])(c)
            out["id"] = c.get("id")
        except Exception as exc:
            out = {"id": c.get("id"), "error": f"{type(exc).__name__}: {exc}",
                   "trace": traceback.format_exc()[-800:]}
        print(json.dumps(out), flush=True)
    probe.exe.shutdown()
    probe.node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
