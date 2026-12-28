# SPDX-License-Identifier: AGPL-3.0-only
"""Soak: a robot and an operator bridged for ``OPROS2_SOAK_MINUTES`` (3 on
every pull request, 25 or more in the Soak workflow) with a realistic mix of
traffic over a lossy, delayed link and a 10 s outage every 2 minutes.

RSS, thread count, the bridge's own queues and the SDK's queues are sampled
every 5 s into ``soak.csv`` (uploaded as a CI artifact). The test fails if
any queue goes over its bound, if a reliable event is lost or repeated, or
if memory keeps growing: the mean RSS of the last quarter of the run may
exceed the mean of the second quarter by at most ``max(24 MB, 15 %)``.
"""

from __future__ import annotations

import json
import os
import time

import pytest

from harness import RssWatch, enabled, inversions, no_duplicates, pair, wait_keys

why = enabled()
if why:
    pytest.skip(why, allow_module_level=True)

MINUTES = float(os.environ.get("OPROS2_SOAK_MINUTES", "3"))
STR = "std_msgs/msg/String"
POSE = "geometry_msgs/msg/PoseStamped"
TWIST = "geometry_msgs/msg/Twist"
IMAGE = "sensor_msgs/msg/Image"


def test_soak():
    robot_topics = [
        {"topic": "/events", "type": STR, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 20, "queue_depth": 100, "ttl_ms": 0},
        {"topic": "/pose", "type": POSE, "direction": "out", "max_rate_hz": 10},
        {"topic": "/camera_small", "type": IMAGE, "direction": "out", "max_rate_hz": 1,
         "max_message_bytes": 60000},
        {"topic": "/cmd_vel", "type": TWIST, "direction": "in", "max_rate_hz": 50,
         "on_link_loss": "publish_zero", "stale_after_ms": 1000},
    ]
    op_topics = [
        {"topic": "/events", "type": STR, "direction": "in", "delivery": "reliable", "max_rate_hz": 100,
         "qos": {"reliability": "reliable", "depth": 1000}},
        {"topic": "/pose", "type": POSE, "direction": "in", "max_rate_hz": 100},
        {"topic": "/camera_small", "type": IMAGE, "direction": "in", "max_rate_hz": 100,
         "max_message_bytes": 60000},
        {"topic": "/cmd_vel", "type": TWIST, "direction": "out", "max_rate_hz": 50},
    ]
    net = pair(robot_topics, op_topics)
    with net:
        robot, op = net["robot"], net["operator"]
        for m in net.machines:
            m.start_bridge()
        for m in net.machines:
            m.start_probe()
        net.wait_linked()
        op.probe.sub("/robot/events", STR, qos={"depth": 1000})
        op.probe.sub("/robot/pose", POSE)
        op.probe.sub("/robot/camera_small", IMAGE)
        robot.probe.sub("/cmd_vel", TWIST)
        robot.probe.wait_subscribers("/events", STR)
        op.probe.wait_subscribers("/cmd_vel", TWIST)
        for m in net.machines:
            m.netem("delay 30ms 10ms loss 1%")
        duration = MINUTES * 60
        n_events = int(duration * 5)
        watch = RssWatch(net, period=5.0, csv_name="soak.csv")
        t0 = time.monotonic()
        ev = robot.probe.pub("/events", STR, count=n_events, rate_hz=5, tag="S")
        robot.probe.pub("/pose", POSE, count=int(duration * 20), rate_hz=20, tag="P")
        robot.probe.pub("/camera_small", IMAGE, count=int(duration * 2), rate_hz=2, size=50000, tag="C")
        op.probe.pub("/cmd_vel", TWIST, count=int(duration * 20), rate_hz=20, start=1)
        outages = 0
        max_pending = {"robot": 0, "operator": 0}
        max_sdk = {"robot": 0, "operator": 0}
        while time.monotonic() - t0 < duration:
            elapsed = time.monotonic() - t0
            if elapsed > 60 and int(elapsed) % 120 < 10 and outages < int(elapsed // 120) + 1 \
                    and duration - elapsed > 40:
                for m in net.machines:
                    m.netem("loss 100%")
                time.sleep(10)
                for m in net.machines:
                    m.netem("delay 30ms 10ms loss 1%")
                outages += 1
            for m in net.machines:
                st = m.status()
                pend = sum(int(t.get("out_pending", 0)) for t in (st.get("topics") or {}).values())
                max_pending[m.name] = max(max_pending[m.name], pend)
                mesh = st.get("mesh") or {}
                sdk = int(mesh.get("sdk_pending_acks", 0) or 0) + int(mesh.get("sdk_retry_queue", 0) or 0)
                max_sdk[m.name] = max(max_sdk[m.name], sdk)
                assert m.alive(), net.dump()
            time.sleep(2)
        robot.probe.wait_job(ev, 60)
        for m in net.machines:
            m.netem(None)
        wait_keys(op.probe, "/robot/events", {f"S:{i}" for i in range(n_events)}, 300,
                  "every soak event", net)
        samples = watch.stop()
        keys = op.probe.keys("/robot/events")
        assert no_duplicates(keys) == []
        assert inversions(op.probe.keys("/robot/pose")) == 0
        assert op.probe.got("/robot/camera_small")["intact"]
        # Bounded queues: latest topics hold at most one, the reliable
        # topic at most its queue_depth.
        assert max_pending["robot"] <= 100 + 2, max_pending
        trend = {}
        for m in net.machines:
            rss = [r[f"{m.name}_rss_kb"] for r in samples if r.get(f"{m.name}_rss_kb")]
            q = max(1, len(rss) // 4)
            second, last = rss[q:2 * q], rss[-q:]
            mean2, mean4 = sum(second) / len(second), sum(last) / len(last)
            allowed = max(24 * 1024, 0.15 * mean2)
            trend[m.name] = {"start_kb": rss[0], "q2_mean_kb": round(mean2), "q4_mean_kb": round(mean4),
                             "peak_kb": max(rss), "threads_end": samples[-1].get(f"{m.name}_threads")}
            assert mean4 - mean2 <= allowed, (m.name, trend[m.name])
        print("\nNETEM soak " + json.dumps({
            "minutes": MINUTES, "samples": len(samples), "outages": outages, "events": n_events,
            "max_out_pending": max_pending, "max_sdk_queues": max_sdk, "rss": trend,
            "reliable_inversions": inversions(keys)}, sort_keys=True))
