# SPDX-License-Identifier: AGPL-3.0-only
"""Large messages, many topics, floods, many local clients, QoS profiles
and a hostile client on the bridge's TCP port, between graphs in separate
network namespaces."""

from __future__ import annotations

import json
import os
import subprocess
import time

import pytest

from harness import HERE, PORT, Net, RssWatch, enabled, inversions, no_duplicates, pair, until, wait_keys

why = enabled()
if why:
    pytest.skip(why, allow_module_level=True)

STR = "std_msgs/msg/String"
INT = "std_msgs/msg/Int32"
POSE = "geometry_msgs/msg/PoseStamped"
IMAGE = "sensor_msgs/msg/Image"
CLOUD = "sensor_msgs/msg/PointCloud2"
RSS_GROWTH_KB = 120 * 1024


def report(name, **numbers):
    print(f"\nNETEM {name} " + json.dumps(numbers, sort_keys=True))


def start(net):
    for m in net.machines:
        if m.cfg["peers"]:
            m.start_bridge()
    for m in net.machines:
        if m.probe is None and m.cfg["peers"]:
            m.start_probe()
    linked = [m for m in net.machines if m.cfg["peers"]]
    until(lambda: all(m.alive() and all(p.get("link_up") for p in (m.status().get("peers") or [{}]))
                      for m in linked), 120, "bridges linked", net.dump)


def mirror(topics, **override):
    out = []
    for t in topics:
        t = dict(t, direction="in")
        t.update(override.get(t["topic"], {}))
        out.append(t)
    return out


def test_large_messages_up_to_and_past_the_size_limit_over_a_slow_link():
    """Images and point clouds up to the 190000-byte limit cross intact over
    a 2 Mbit/s link with 20 ms delay; one byte over the limit is dropped
    by the sender and counted; a receiver with a smaller limit drops what
    is over its own; nothing piles up while the link is slower than the
    offered load."""
    robot_topics = [
        {"topic": "/camera", "type": IMAGE, "direction": "out", "delivery": "latest",
         "max_rate_hz": 2, "max_message_bytes": 190000},
        {"topic": "/cloud", "type": CLOUD, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 2, "max_message_bytes": 190000, "queue_depth": 5, "ttl_ms": 0},
        {"topic": "/edge", "type": IMAGE, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 5, "max_message_bytes": 190000, "ttl_ms": 0, "queue_depth": 10},
        {"topic": "/small_rx", "type": IMAGE, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 5, "max_message_bytes": 190000, "ttl_ms": 0},
    ]
    op_topics = mirror(robot_topics, **{"/small_rx": {"max_message_bytes": 50000}})
    for t in op_topics:
        t["max_rate_hz"] = 100
        t["qos"] = {"reliability": "reliable", "depth": 50}
    net = pair(robot_topics, op_topics)
    with net:
        robot, op = net["robot"], net["operator"]
        start(net)
        for t, ty in (("/robot/camera", IMAGE), ("/robot/cloud", CLOUD), ("/robot/edge", IMAGE),
                      ("/robot/small_rx", IMAGE)):
            op.probe.sub(t, ty, qos={"depth": 50})
        for t, ty in (("/camera", IMAGE), ("/cloud", CLOUD), ("/edge", IMAGE), ("/small_rx", IMAGE)):
            robot.probe.wait_subscribers(t, ty)
        time.sleep(2)
        base = {m.name: m.rss_kb() for m in net.machines}
        watch = RssWatch(net)
        robot.netem("delay 20ms rate 2mbit limit 1000")
        t0 = time.monotonic()
        cam = robot.probe.pub("/camera", IMAGE, count=100, rate_hz=5, size=150000, tag="cam")
        cloud = robot.probe.pub("/cloud", CLOUD, count=20, rate_hz=1, size=120000, tag="cloud")
        robot.probe.wait_job(cam)
        robot.probe.wait_job(cloud)
        elapsed = time.monotonic() - t0
        wait_keys(op.probe, "/robot/cloud", {f"cloud:{i}" for i in range(20)}, 180,
                  "every point cloud (reliable)", net)
        cams = op.probe.got("/robot/camera")
        clouds = op.probe.got("/robot/cloud")
        pend = robot.topic("/camera").get("out_pending", 0)
        # Edges of the limit: a payload that serializes just under 190000
        # bytes, and one that is over.
        robot.netem(None)
        robot.probe.pub("/edge", IMAGE, count=1, size=189800, tag="under")
        robot.probe.pub("/edge", IMAGE, count=1, size=190001, tag="over", job="over")
        robot.probe.pub("/small_rx", IMAGE, count=1, size=100000, tag="big")
        robot.probe.pub("/small_rx", IMAGE, count=1, size=1000, tag="ok", job="ok")
        until(lambda: "under:0" in op.probe.keys("/robot/edge"), 60, "the image just under the limit")
        until(lambda: "ok:0" in op.probe.keys("/robot/small_rx"), 60, "the small image")
        until(lambda: robot.topic("/edge").get("out_dropped_oversize", 0) == 1, 10, "sender oversize count")
        until(lambda: op.topic("/small_rx").get("in_oversize", 0) == 1, 10, "receiver oversize count")
        watch.stop()
        edge = op.probe.got("/robot/edge")
        assert "over:0" not in edge["keys"]
        assert "big:0" not in op.probe.keys("/robot/small_rx")
        assert cams["intact"] and clouds["intact"] and edge["intact"], "payload bytes changed in transit"
        assert 1 <= len(cams["keys"]) <= int(2 * elapsed) + 3, (len(cams["keys"]), elapsed)
        assert inversions(cams["keys"]) == 0
        assert no_duplicates(clouds["keys"]) == []
        assert pend <= 1
        for m in net.machines:
            assert watch.peak_kb(m.name) - base[m.name] < RSS_GROWTH_KB, (m.name, base, watch.peak_kb(m.name))
        # Goodput over the shaped link: payload bytes of the images and
        # clouds that arrived, over the time from the first publish to the
        # last arrival (probe times are on the same monotonic clock).
        payload = len(cams["keys"]) * 150000 + len(clouds["keys"]) * 120000
        last = max(cams["times"] + clouds["times"])
        report("large-messages-2mbit", images=len(cams["keys"]), image_offered=100, clouds=len(clouds["keys"]),
               publish_s=round(elapsed, 1), delivery_s=round(last - t0, 1),
               goodput_kbit_s=round(payload * 8 / 1000 / max(0.1, last - t0)),
               rss_kb={m.name: [base[m.name], watch.peak_kb(m.name)] for m in net.machines})


TWIST = "geometry_msgs/msg/Twist"


def command_numbers(sent_times, got, start):
    """Delivered fraction, latencies and the longest gap of Twist commands
    numbered from ``start``."""
    first = {}
    for k, t in zip(got["keys"], got["times"]):
        if k != "ZERO":
            first.setdefault(int(k), t)
    lat = sorted((first[start + i] - t) * 1000 for i, t in enumerate(sent_times) if start + i in first)
    arrivals = sorted(first.values())
    gaps = [b - a for a, b in zip(arrivals, arrivals[1:])]
    if not lat:
        return {"delivered": 0}
    return {"delivered": len(lat), "offered": len(sent_times), "p50_ms": round(lat[len(lat) // 2]),
            "p95_ms": round(lat[max(0, int(len(lat) * 0.95) - 1)]), "max_ms": round(lat[-1]),
            "max_gap_ms": round(max(gaps) * 1000) if gaps else None}


def test_commands_while_large_messages_arrive():
    """The SDK handles a received message on its event loop, which also
    sends: a large message keeps every other message of that bridge waiting
    (about 175 ms for 100 KB on an Apple M-series laptop with SDK 0.36.0).
    This measures 10 Hz Twist commands from the operator while 100 KB
    images arrive from the robot, against the same commands alone, on an
    unshaped link. It fails only if commands stop altogether."""
    robot_topics = [
        {"topic": "/camera", "type": IMAGE, "direction": "out", "delivery": "latest",
         "max_rate_hz": 5, "max_message_bytes": 190000},
        {"topic": "/cmd_vel", "type": TWIST, "direction": "in", "max_rate_hz": 50},
    ]
    op_topics = [
        {"topic": "/camera", "type": IMAGE, "direction": "in", "max_rate_hz": 100,
         "max_message_bytes": 190000},
        {"topic": "/cmd_vel", "type": TWIST, "direction": "out", "delivery": "latest", "max_rate_hz": 50},
    ]
    net = pair(robot_topics, op_topics)
    with net:
        robot, op = net["robot"], net["operator"]
        start(net)
        op.probe.sub("/robot/camera", IMAGE)
        robot.probe.sub("/cmd_vel", TWIST)
        robot.probe.wait_subscribers("/camera", IMAGE)
        op.probe.wait_subscribers("/cmd_vel", TWIST)
        time.sleep(1)
        alone = op.probe.wait_job(op.probe.pub("/cmd_vel", TWIST, count=100, rate_hz=10, start=1))
        time.sleep(2)
        quiet = command_numbers(alone["times"], robot.probe.got("/cmd_vel"), 1)
        robot.probe.clear("/cmd_vel")
        cam = robot.probe.pub("/camera", IMAGE, count=100000, rate_hz=2, size=100000, tag="cam", job="cam")
        time.sleep(2)
        busy_job = op.probe.wait_job(op.probe.pub("/cmd_vel", TWIST, count=100, rate_hz=10, start=1001))
        time.sleep(2)
        robot.probe.cmd("stop_job", job=cam)
        busy = command_numbers(busy_job["times"], robot.probe.got("/cmd_vel"), 1001)
        images = len(op.probe.keys("/robot/camera"))
        report("commands-while-images", alone=quiet, with_100kb_images_at_2hz=busy, images=images,
               operator_cmd_vel=op.topic("/cmd_vel"))
        assert quiet["delivered"] >= 90, quiet
        assert images >= 10
        assert busy["delivered"] >= 10, busy
        assert busy["max_gap_ms"] is not None and busy["max_gap_ms"] < 3000, busy


def test_many_topics_floods_and_many_local_clients():
    n_topics = 50
    robot_topics = [{"topic": f"/t{i:02d}", "type": INT, "direction": "out", "delivery": "latest",
                     "max_rate_hz": 5} for i in range(n_topics)]
    robot_topics += [
        {"topic": "/flood", "type": STR, "direction": "out", "delivery": "latest", "max_rate_hz": 10},
        {"topic": "/flood_rel", "type": STR, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 20, "queue_depth": 10, "ttl_ms": 0},
        {"topic": "/events", "type": STR, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 20, "queue_depth": 100, "ttl_ms": 0},
        {"topic": "/crowd", "type": STR, "direction": "out", "delivery": "latest", "max_rate_hz": 50},
    ]
    op_topics = mirror(robot_topics)
    for t in op_topics:
        t["max_rate_hz"] = 1000
    net = pair(robot_topics, op_topics)
    with net:
        robot, op = net["robot"], net["operator"]
        start(net)
        for i in range(n_topics):
            op.probe.sub(f"/robot/t{i:02d}", INT)
        op.probe.sub("/robot/flood", STR)
        op.probe.sub("/robot/flood_rel", STR, qos={"depth": 1000})
        op.probe.sub("/robot/events", STR, qos={"depth": 1000})
        for k in range(20):
            op.probe.sub("/robot/crowd", STR, name=f"crowd{k}")
        robot.probe.wait_subscribers("/t49", INT)
        robot.probe.wait_subscribers("/flood_rel", STR)
        time.sleep(2)
        base = {m.name: m.rss_kb() for m in net.machines}
        watch = RssWatch(net)
        t0 = time.monotonic()
        for i in range(n_topics):
            robot.probe.pub(f"/t{i:02d}", INT, count=30, rate_hz=2, start=i * 1000)
        for k in range(20):
            robot.probe.pub("/crowd", STR, count=50, rate_hz=5, tag=f"c{k}", pub_id=k + 1)
        flood = robot.probe.pub("/flood", STR, count=20000, rate_hz=0, tag="F")
        flood_rel = robot.probe.pub("/flood_rel", STR, count=20000, rate_hz=0, tag="FR")
        ev = robot.probe.pub("/events", STR, count=100, rate_hz=10, tag="E")
        robot.probe.wait_job(flood, 120)
        robot.probe.wait_job(flood_rel, 120)
        robot.probe.wait_job(ev)
        flood_s = time.monotonic() - t0
        pend_flood = robot.topic("/flood_rel").get("out_pending", 0)
        wait_keys(op.probe, "/robot/events", {f"E:{i}" for i in range(100)}, 60,
                  "every reliable event while two topics were flooded", net)
        time.sleep(16)
        elapsed = time.monotonic() - t0
        watch.stop()
        missing = [i for i in range(n_topics) if len(op.probe.keys(f"/robot/t{i:02d}")) < 5]
        assert missing == [], f"topics with fewer than 5 messages: {missing}"
        f = op.probe.keys("/robot/flood")
        fr = op.probe.keys("/robot/flood_rel")
        assert len(f) <= 10 * elapsed + 3, (len(f), elapsed)
        assert len(fr) <= 20 * elapsed + 3, (len(fr), elapsed)
        assert inversions(f) == 0
        assert no_duplicates(fr) == []
        assert pend_flood <= 10
        # DDS may drop some of the flood before the bridge sees it; what
        # reaches the bridge is coalesced or dropped there, never queued.
        assert robot.topic("/flood").get("out_replaced_latest", 0) > 0
        assert robot.topic("/flood_rel").get("out_dropped_queue_full", 0) > 0
        crowd = [len(op.probe.keys("/robot/crowd", name=f"crowd{k}")) for k in range(20)]
        assert min(crowd) > 0, crowd
        for m in net.machines:
            assert watch.peak_kb(m.name) - base[m.name] < RSS_GROWTH_KB
        report("many-topics-floods", topics=n_topics, flood_published=20000, flood_s=round(flood_s, 1),
               flood_seen_by_bridge=robot.topic("/flood").get("out_offered", 0),
               flood_rel_seen_by_bridge=robot.topic("/flood_rel").get("out_offered", 0),
               flood_delivered=len(f), flood_rel_delivered=len(fr),
               crowd_min=min(crowd), crowd_max=max(crowd),
               rss_kb={m.name: [base[m.name], watch.peak_kb(m.name)] for m in net.machines})


def test_qos_profiles():
    """Best effort, reliable and transient local (late joiner gets the last
    ``depth``) across the bridge."""
    be = {"reliability": "best_effort", "durability": "volatile", "depth": 10}
    rel = {"reliability": "reliable", "durability": "volatile", "depth": 100}
    tl = {"reliability": "reliable", "durability": "transient_local", "depth": 5}
    robot_topics = [
        {"topic": "/be", "type": STR, "direction": "out", "delivery": "latest", "max_rate_hz": 100, "qos": be},
        {"topic": "/rel", "type": STR, "direction": "out", "delivery": "reliable", "max_rate_hz": 100,
         "queue_depth": 100, "ttl_ms": 0, "qos": rel},
        {"topic": "/tl", "type": STR, "direction": "out", "delivery": "reliable", "max_rate_hz": 100,
         "queue_depth": 100, "ttl_ms": 0, "qos": dict(tl, depth=10)},
    ]
    op_topics = mirror(robot_topics, **{"/tl": {"qos": tl}})
    net = pair(robot_topics, op_topics)
    with net:
        robot, op = net["robot"], net["operator"]
        start(net)
        op.probe.sub("/robot/be", STR, qos=be)
        op.probe.sub("/robot/rel", STR, qos=rel)
        robot.probe.wait_subscribers("/be", STR, qos=be)
        robot.probe.wait_subscribers("/rel", STR, qos=rel)
        robot.probe.wait_subscribers("/tl", STR, qos=dict(tl, depth=10))
        robot.probe.pub("/be", STR, count=50, rate_hz=20, tag="be", qos=be)
        robot.probe.pub("/rel", STR, count=50, rate_hz=20, tag="rel", qos=rel)
        robot.probe.pub("/tl", STR, count=10, rate_hz=20, tag="tl", qos=dict(tl, depth=10))
        until(lambda: {f"rel:{i}" for i in range(50)} <= set(op.probe.keys("/robot/rel")), 30, "reliable")
        until(lambda: op.probe.keys("/robot/be"), 30, "best effort")
        until(lambda: op.topic("/tl").get("published", 0) >= 10, 30, "transient local published")
        op.probe.sub("/robot/tl", STR, qos=tl, name="late")
        until(lambda: len(op.probe.keys("/robot/tl", name="late")) >= 5, 30, "late joiner history")
        late = op.probe.keys("/robot/tl", name="late")
        assert late == [f"tl:{i}" for i in range(5, 10)], late
        report("qos", best_effort=len(op.probe.keys("/robot/be")), reliable=len(op.probe.keys("/robot/rel")),
               late_joiner=late)


def hostile_world():
    """A robot that listens, an operator that dials it, and an attacker
    namespace with ten addresses of its own, with poses flowing."""
    net = Net(["robot", "operator", "attacker"])
    try:
        robot, op, att = net["robot"], net["operator"], net["attacker"]
        robot.cfg["peers"] = [op.peer_entry(dial=False)]
        op.cfg["peers"] = [robot.peer_entry(dial=True, namespace="/robot")]
        robot.cfg["topics"] = [{"topic": "/pose", "type": POSE, "direction": "out", "max_rate_hz": 10}]
        op.cfg["topics"] = [{"topic": "/pose", "type": POSE, "direction": "in", "max_rate_hz": 100}]
        start(net)
        sources = []
        for k in range(10):
            ip = f"10.77.0.{100 + k}"
            att.exec("ip", "addr", "add", f"{ip}/24", "dev", att.dev)
            sources.append(ip)
        op.probe.sub("/robot/pose", POSE)
        robot.probe.wait_subscribers("/pose", POSE)
        robot.probe.pub("/pose", POSE, count=100000, rate_hz=10, tag="P", job="pose")
        until(lambda: op.probe.keys("/robot/pose"), 30, "poses before the attack")
        time.sleep(2)
    except BaseException:
        net.close()
        raise
    return net, robot, op, att, sources


def attack(net, att, robot, mode, secs, sources):
    """Runs one attack from the attacker namespace; returns its counters and
    how many poses reached the operator while it ran."""
    op = net["operator"]
    n = len(op.probe.keys("/robot/pose"))
    t0 = time.monotonic()
    fuzz = os.path.join(HERE, "stream_fuzz.py")
    out = subprocess.run(["ip", "netns", "exec", att.ns, "python3", fuzz, robot.ip, str(PORT),
                          mode, str(secs), *sources], capture_output=True, text=True, timeout=secs + 60)
    counts = json.loads(out.stdout.strip().splitlines()[-1]) if out.stdout.strip() else out.stderr[-300:]
    poses = len(op.probe.keys("/robot/pose")) - n
    return counts, poses, round(time.monotonic() - t0, 1)


def test_hostile_client_on_the_listen_port():
    """An attacker in a third namespace throws garbage, malformed frames
    (bodies up to 4 KiB), slow idle connections and connection churn at the
    robot's listen port while the operator's link carries traffic. The
    bridge stays up, the existing link keeps working, memory stays bounded,
    and after the attack a restarted operator bridge links again."""
    net, robot, op, att, sources = hostile_world()
    with net:
        base = robot.rss_kb()
        watch = RssWatch(net)
        results = {}
        for mode, secs in (("garbage", 20), ("frames", 20), ("churn", 15)):
            counts, poses, took = attack(net, att, robot, mode, secs, sources)
            results[mode] = dict(counts, poses_during=poses, seconds=took) if isinstance(counts, dict) else counts
            assert robot.alive(), net.dump()
            # 10 Hz offered: at least half must get through during the attack.
            assert poses > secs * 5, (f"poses stalled during {mode}", results[mode])
            assert robot.peer_up("operator") and op.peer_up("robot"), f"link dropped during {mode}"
        # Idle connections from ten addresses held open, and the operator's
        # bridge restarted in the middle: can it get a stream?
        fuzz = os.path.join(HERE, "stream_fuzz.py")
        slow = subprocess.Popen(["ip", "netns", "exec", att.ns, "python3", fuzz, robot.ip, str(PORT), "slow",
                                 "60", *sources], stdout=subprocess.PIPE, text=True)
        time.sleep(10)
        op.stop_bridge()
        op.start_bridge()
        t0 = time.monotonic()
        linked_during = None
        try:
            until(lambda: op.peer_up("robot"), 45, "the operator linking while idle connections are held")
            linked_during = round(time.monotonic() - t0, 1)
        except AssertionError:
            pass
        slow_out, _ = slow.communicate(timeout=120)
        results["slow"] = json.loads(slow_out.strip().splitlines()[-1]) if slow_out.strip() else None
        until(lambda: op.peer_up("robot"), 120, "the operator linking after the attack", net.dump)
        n = len(op.probe.keys("/robot/pose"))
        until(lambda: len(op.probe.keys("/robot/pose")) > n + 10, 30, "poses after the attack")
        robot.probe.cmd("stop_job", job="pose")
        watch.stop()
        assert robot.alive()
        assert watch.peak_kb("robot") - base < RSS_GROWTH_KB
        assert inversions(op.probe.keys("/robot/pose")) == 0
        report("hostile-client", relink_while_idle_connections_held_s=linked_during, attack=results,
               rss_kb=[base, watch.peak_kb("robot")],
               mesh=robot.status().get("mesh"), inbound=robot.status().get("inbound"))


@pytest.mark.xfail(strict=True, reason=(
    "SDK 0.36.0 verifies an unauthenticated first frame of up to 1 MiB on its event loop "
    "(about 1.3 s of CPU per 1 MiB frame), so anyone who can reach the listen port can stall "
    "the bridge; see docs/SDK-ASKS.md. Strict: this starts failing when the SDK is fixed."))
def test_large_unauthenticated_preambles_stall_the_bridge():
    """Complete 64 KiB to 1 MiB first frames from an address that is not a
    peer. Recorded as a known failure: poses do not keep flowing."""
    net, robot, op, att, sources = hostile_world()
    with net:
        counts, poses, took = attack(net, att, robot, "bigpreamble", 20, sources)
        report("hostile-big-preamble", attack=counts, poses_during=poses, seconds=took)
        assert robot.alive(), net.dump()
        assert poses > 20 * 5, f"poses stalled: {poses} in {took} s"


def test_the_firewall_rule_from_the_docs_keeps_the_attack_out():
    """The mitigation in the README: accept the listen port only from the
    peers' addresses. With that rule in the robot's namespace the same
    large-preamble attack, and the frames and churn attacks, from other
    addresses do not slow the link."""
    net, robot, op, att, sources = hostile_world()
    with net:
        rules = [
            ["iptables", "-A", "INPUT", "-p", "tcp", "--dport", str(PORT), "-s", op.ip, "-j", "ACCEPT"],
            ["iptables", "-A", "INPUT", "-p", "tcp", "--dport", str(PORT), "-j", "DROP"],
        ]
        for rule in rules:
            robot.exec(*rule)
        results = {}
        for mode, secs in (("bigpreamble", 20), ("frames", 10), ("churn", 10)):
            counts, poses, took = attack(net, att, robot, mode, secs, sources)
            results[mode] = dict(counts, poses_during=poses, seconds=took) if isinstance(counts, dict) else counts
            assert robot.alive(), net.dump()
            assert poses > secs * 5, (f"poses stalled during {mode} behind the firewall", results[mode])
            assert robot.peer_up("operator") and op.peer_up("robot"), f"link dropped during {mode}"
        # The operator itself still gets in: restart it and it links again.
        op.stop_bridge()
        op.start_bridge()
        until(lambda: op.peer_up("robot"), 60, "the operator linking through the firewall", net.dump)
        report("hostile-behind-firewall", attack=results)
