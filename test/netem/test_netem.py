# SPDX-License-Identifier: AGPL-3.0-only
"""Two and three ROS 2 graphs in separate network namespaces, bridged only by
the bridge nodes over the Offline Protocol stream, under impairment made
with ``tc netem`` on the veth links between them.

Every scenario prints a ``NETEM`` line with what it measured, so the CI log
holds the numbers. See harness.py for the setup.
"""

from __future__ import annotations

import json
import time

import pytest

from harness import RssWatch, enabled, inversions, no_duplicates, pair, until, wait_keys

why = enabled()
if why:
    pytest.skip(why, allow_module_level=True)

STR = "std_msgs/msg/String"
POSE = "geometry_msgs/msg/PoseStamped"
TWIST = "geometry_msgs/msg/Twist"

#: RSS growth allowed for one bridge over one scenario. A bridge starts at
#: roughly 60 to 120 MB; this bound is far below what an unbounded queue of
#: the traffic in these tests would reach.
RSS_GROWTH_KB = 80 * 1024

ROBOT_TOPICS = [
    {"topic": "/events", "type": STR, "direction": "out", "delivery": "reliable",
     "max_rate_hz": 50, "queue_depth": 500, "ttl_ms": 600000},
    {"topic": "/pose", "type": POSE, "direction": "out", "delivery": "latest", "max_rate_hz": 10},
    {"topic": "/cmd_vel", "type": TWIST, "direction": "in", "max_rate_hz": 50,
     "on_link_loss": "publish_zero", "stale_after_ms": 1000},
]
OPERATOR_TOPICS = [
    {"topic": "/events", "type": STR, "direction": "in", "delivery": "reliable", "max_rate_hz": 100,
     "qos": {"reliability": "reliable", "depth": 1000}},
    {"topic": "/pose", "type": POSE, "direction": "in", "max_rate_hz": 100},
    {"topic": "/cmd_vel", "type": TWIST, "direction": "out", "delivery": "latest", "max_rate_hz": 50},
]


def start(net, *names):
    for m in net.machines:
        if not names or m.name in names:
            m.start_bridge()
    for m in net.machines:
        if m.probe is None:
            m.start_probe()
    return net.wait_linked()


def standard_world():
    net = pair(ROBOT_TOPICS, OPERATOR_TOPICS)
    try:
        linked = start(net)
        robot, op = net["robot"], net["operator"]
        op.probe.sub("/robot/events", STR, qos={"depth": 1000})
        op.probe.sub("/robot/pose", POSE)
        robot.probe.sub("/cmd_vel", TWIST)
        robot.probe.wait_subscribers("/events", STR)
        robot.probe.wait_subscribers("/pose", POSE)
        op.probe.wait_subscribers("/cmd_vel", TWIST)
    except BaseException:
        net.close()
        raise
    return net, robot, op, linked


def check_rss(watch, net, base):
    for m in net.machines:
        peak = watch.peak_kb(m.name)
        assert peak - base[m.name] < RSS_GROWTH_KB, (m.name, base[m.name], peak)


def baseline(net):
    time.sleep(2.0)
    return {m.name: m.rss_kb() for m in net.machines}


def latencies(sent_times, keys, times, tag):
    arrival = {}
    for k, t in zip(keys, times):
        arrival.setdefault(k, t)
    lat = [(arrival[f"{tag}:{i}"] - t) * 1000 for i, t in enumerate(sent_times) if f"{tag}:{i}" in arrival]
    lat.sort()
    if not lat:
        return {}
    return {"p50_ms": round(lat[len(lat) // 2]), "p95_ms": round(lat[max(0, int(len(lat) * 0.95) - 1)]),
            "max_ms": round(lat[-1]), "n": len(lat)}


def report(name, **numbers):
    print(f"\nNETEM {name} " + json.dumps(numbers, sort_keys=True))


@pytest.mark.parametrize("loss", [5, 20, 50])
def test_packet_loss(loss):
    """Loss on both directions. Reliable messages (long ttl) all arrive once;
    latest values never go backwards; memory stays bounded; the link
    recovers and carries fresh traffic once the loss stops."""
    net, robot, op, linked = standard_world()
    with net:
        base = baseline(net)
        watch = RssWatch(net, csv_name=f"loss{loss}.csv")
        for m in net.machines:
            m.netem(f"loss {loss}%")
        t0 = time.monotonic()
        ev = robot.probe.pub("/events", STR, count=200, rate_hz=10, tag="L")
        robot.probe.pub("/pose", POSE, count=400, rate_hz=20, tag="P")
        op.probe.pub("/cmd_vel", TWIST, count=200, rate_hz=10, start=1)
        robot.probe.wait_job(ev)
        want = {f"L:{i}" for i in range(200)}
        complete_under_loss = None
        try:
            until(lambda: want <= set(op.probe.keys("/robot/events")), 120 if loss < 50 else 60,
                  f"200 reliable events under {loss}% loss")
            complete_under_loss = round(time.monotonic() - t0, 1)
        except AssertionError:
            if loss < 50:
                raise
        for m in net.machines:
            m.netem(None)
        recovered = net.wait_linked(180)
        wait_keys(op.probe, "/robot/events", want, 180, f"all 200 reliable events after {loss}% loss ended", net)
        fresh = robot.probe.pub("/events", STR, count=20, rate_hz=10, tag="R")
        robot.probe.wait_job(fresh)
        wait_keys(op.probe, "/robot/events", {f"R:{i}" for i in range(20)}, 60,
                  "fresh reliable events after recovery", net)
        samples = watch.stop()
        keys = op.probe.keys("/robot/events")
        poses = op.probe.keys("/robot/pose")
        assert no_duplicates(keys) == [], no_duplicates(keys)[:10]
        assert inversions(poses) == 0, "a latest value went backwards"
        assert len(poses) > 0
        assert all(m.alive() for m in net.machines), net.dump()
        check_rss(watch, net, base)
        report(f"loss={loss}%", linked_s=round(linked, 1), complete_under_loss_s=complete_under_loss,
               relink_after_clear_s=round(recovered, 1), reliable_inversions=inversions(keys),
               poses=len(poses), cmd_vel=len(robot.probe.keys("/cmd_vel")),
               link_down_events=robot.status().get("inbound", {}).get("link_down_events", 0),
               rss_kb={m.name: [base[m.name], watch.peak_kb(m.name)] for m in net.machines},
               samples=len(samples))


def test_delay_jitter_reordering_and_duplication():
    """300 ms delay with 100 ms jitter, 25 % reordering and 10 % duplicated
    packets in both directions."""
    net, robot, op, linked = standard_world()
    with net:
        base = baseline(net)
        watch = RssWatch(net)
        for m in net.machines:
            m.netem("delay 300ms 100ms reorder 25% 50% duplicate 10%")
        ev = robot.probe.pub("/events", STR, count=200, rate_hz=10, tag="D")
        robot.probe.pub("/pose", POSE, count=400, rate_hz=20, tag="P")
        op.probe.pub("/cmd_vel", TWIST, count=200, rate_hz=10, start=1)
        job = robot.probe.wait_job(ev)
        want = {f"D:{i}" for i in range(200)}
        wait_keys(op.probe, "/robot/events", want, 120, "200 events under delay", net)
        got = op.probe.got("/robot/events")
        lat = latencies(job["times"], got["keys"], got["times"], "D")
        for m in net.machines:
            m.netem(None)
        watch.stop()
        poses = op.probe.keys("/robot/pose")
        assert no_duplicates(got["keys"]) == []
        assert inversions(poses) == 0
        cmd = robot.probe.keys("/cmd_vel")
        assert inversions([k for k in cmd if k != "ZERO"]) == 0
        check_rss(watch, net, base)
        report("delay300ms+jitter100ms+reorder25%+dup10%", reliable_latency=lat,
               reliable_inversions=inversions(got["keys"]), poses=len(poses), cmd_vel=len(cmd),
               stale_zeros=robot.topic("/cmd_vel").get("stale_zero_published", 0))


@pytest.mark.parametrize("how", ["silent", "interface_down"])
def test_thirty_second_outage_and_recovery(how):
    """The radio goes away for 30 s mid-traffic: ``silent`` drops every
    packet (the stream stays open), ``interface_down`` takes the robot's
    interface down. The robot gets a zero Twist from the staleness watchdog
    within about a second, nothing piles up, and after the outage the link
    comes back, reliable events sent during it arrive once, and live traffic
    flows again."""
    net, robot, op, linked = standard_world()
    with net:
        base = baseline(net)
        watch = RssWatch(net, csv_name=f"outage_{how}.csv")
        robot.probe.pub("/events", STR, count=120, rate_hz=2, tag="O")
        robot.probe.pub("/pose", POSE, count=900, rate_hz=10, tag="P")
        op.probe.pub("/cmd_vel", TWIST, count=900, rate_hz=10, start=1)
        until(lambda: [k for k in robot.probe.keys("/cmd_vel") if k != "ZERO"], 20, "cmd_vel flowing")
        time.sleep(5)
        n_before = len(robot.probe.keys("/cmd_vel"))
        t_out = time.monotonic()
        if how == "silent":
            for m in net.machines:
                m.netem("loss 100%")
        else:
            robot.link(False)
        until(lambda: "ZERO" in robot.probe.keys("/cmd_vel")[n_before:], 10,
              "a zero Twist on the robot after the link went away", net.dump)
        zero_after = time.monotonic() - t_out
        pend_max = 0
        while time.monotonic() - t_out < 30:
            st = robot.status()
            pend_max = max(pend_max, int((st.get("topics") or {}).get("/pose", {}).get("out_pending", 0)))
            time.sleep(1)
        down_seen = robot.status().get("inbound", {}).get("link_down_events", 0)
        if how == "silent":
            for m in net.machines:
                m.netem(None)
        else:
            robot.link(True)
        t_back = time.monotonic()
        relink = net.wait_linked(120)
        n_cmd = len(robot.probe.keys("/cmd_vel"))
        until(lambda: [k for k in robot.probe.keys("/cmd_vel")[n_cmd:] if k != "ZERO"], 30,
              "cmd_vel flowing again after the outage", net.dump)
        n_pose = len(op.probe.keys("/robot/pose"))
        until(lambda: len(op.probe.keys("/robot/pose")) > n_pose, 30, "poses flowing again", net.dump)
        wait_keys(op.probe, "/robot/events", {f"O:{i}" for i in range(120)}, 120,
                  "every event sent before, during and after the outage", net)
        watch.stop()
        keys = op.probe.keys("/robot/events")
        assert no_duplicates(keys) == []
        assert inversions(op.probe.keys("/robot/pose")) == 0
        assert pend_max <= 1, "a latest topic queued during the outage"
        assert zero_after < 3.0, zero_after
        assert all(m.alive() for m in net.machines), net.dump()
        check_rss(watch, net, base)
        report(f"outage30s-{how}", zero_twist_after_s=round(zero_after, 2),
               link_down_events_during=down_seen, relink_s=round(relink, 1),
               link_loss_zeros=robot.topic("/cmd_vel").get("link_loss_zero_published", 0),
               stale_zeros=robot.topic("/cmd_vel").get("stale_zero_published", 0),
               reliable_inversions=inversions(keys), recovered_after_s=round(time.monotonic() - t_back, 1))


def test_kill_and_restart_each_side_mid_traffic():
    """SIGKILL each bridge while traffic flows, and start it again."""
    net, robot, op, linked = standard_world()
    with net:
        base = baseline(net)
        # The robot's bridge dies and comes back.
        robot.probe.pub("/pose", POSE, count=100000, rate_hz=10, tag="P", job="pose")
        op.probe.pub("/cmd_vel", TWIST, count=100000, rate_hz=10, start=1, job="cmd")
        robot.probe.pub("/events", STR, count=40, rate_hz=10, tag="K1")
        time.sleep(2)
        robot.kill_bridge()
        time.sleep(3)
        robot.start_bridge()
        relink_robot = net.wait_linked(120)
        n_pose = len(op.probe.keys("/robot/pose"))
        until(lambda: len(op.probe.keys("/robot/pose")) > n_pose + 5, 30,
              "poses from the restarted robot bridge (newer run accepted)", net.dump)
        # Events published while the robot's bridge was dead are lost (its
        # subscription did not exist); the rest arrive once.
        k1 = [k for k in op.probe.keys("/robot/events") if k.startswith("K1:")]
        assert no_duplicates(k1) == []

        # Now the operator's bridge dies while the robot keeps sending
        # reliable events: they wait in the robot's SDK store.
        ev = robot.probe.pub("/events", STR, count=50, rate_hz=10, tag="K2")
        time.sleep(1)
        op.kill_bridge()
        robot.probe.wait_job(ev)
        time.sleep(1)
        op.start_bridge()
        relink_op = net.wait_linked(120)
        wait_keys(op.probe, "/robot/events", {f"K2:{i}" for i in range(50)}, 120,
                  "every event sent while the operator's bridge was dead", net)
        n_cmd = len(robot.probe.keys("/cmd_vel"))
        until(lambda: [k for k in robot.probe.keys("/cmd_vel")[n_cmd:] if k != "ZERO"], 30,
              "cmd_vel from the restarted operator bridge", net.dump)
        robot.probe.cmd("stop_job", job="pose")
        op.probe.cmd("stop_job", job="cmd")
        keys = op.probe.keys("/robot/events")
        assert no_duplicates(keys) == []
        assert "ZERO" in robot.probe.keys("/cmd_vel"), "no zero Twist when the operator's bridge died"
        # A killed process closes its stream: that zero comes from link
        # loss, not only from the staleness watchdog.
        assert robot.topic("/cmd_vel").get("link_loss_zero_published", 0) >= 1, robot.topic("/cmd_vel")
        assert inversions(op.probe.keys("/robot/pose")) == 0
        assert all(m.alive() for m in net.machines)
        report("kill-restart", relink_robot_s=round(relink_robot, 1), relink_operator_s=round(relink_op, 1),
               k1_delivered=len(k1), rss_kb={m.name: [base[m.name], m.rss_kb()] for m in net.machines})


def test_transient_local_data_survives_either_bridge_restarting():
    """A latched map (transient local, published once) reaches a late
    subscriber on the other graph, including after either bridge restarts,
    and including when it was published before the link first came up."""
    map_out = {"topic": "/map", "type": STR, "direction": "out", "delivery": "reliable", "ttl_ms": 0,
               "max_rate_hz": 10, "qos": {"reliability": "reliable", "durability": "transient_local", "depth": 1}}
    map_in = dict(map_out, direction="in")
    info_out = {"topic": "/info", "type": STR, "direction": "out", "delivery": "latest", "max_rate_hz": 10,
                "qos": {"reliability": "reliable", "durability": "transient_local", "depth": 1}}
    info_in = dict(info_out, direction="in")
    latched = {"reliability": "reliable", "durability": "transient_local", "depth": 1}
    net = pair([map_out, info_out], [map_in, info_in])
    with net:
        robot, op = net["robot"], net["operator"]
        # The robot publishes both latched topics before the link exists.
        robot.start_bridge()
        robot.start_probe()
        robot.probe.pub("/map", STR, tag="map", qos=latched)
        robot.probe.pub("/info", STR, tag="info", qos=latched)
        time.sleep(3)
        op.start_bridge()
        op.start_probe()
        net.wait_linked()
        results = {}

        def late_subscriber(label):
            op.probe.sub("/robot/map", STR, qos=latched, name=f"map-{label}")
            op.probe.sub("/robot/info", STR, qos=latched, name=f"info-{label}")
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                m = op.probe.keys("/robot/map", name=f"map-{label}")
                i = op.probe.keys("/robot/info", name=f"info-{label}")
                if m and i:
                    break
                time.sleep(0.2)
            results[label] = {"map": "map:0" in m, "info": "info:0" in i}

        late_subscriber("first-link")
        op.stop_bridge()
        op.start_bridge()
        net.wait_linked()
        late_subscriber("operator-restarted")
        robot.stop_bridge()
        robot.start_bridge()
        net.wait_linked()
        late_subscriber("robot-restarted")
        report("transient-local", **results)
        for label, got in results.items():
            assert got == {"map": True, "info": True}, (label, results)


def test_clock_skew_and_a_clock_that_goes_backwards():
    """The robot's wall clock runs 60 s behind the operator's. Later the
    operator's clock jumps back by an hour while traffic flows. Nothing
    crashes; latest topics and reliable topics without an expiry are not
    affected; reliable topics with a ttl_ms still arrive."""
    robot_topics = [
        {"topic": "/events", "type": STR, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 50, "queue_depth": 100, "ttl_ms": 5000},
        {"topic": "/log", "type": STR, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 50, "queue_depth": 100, "ttl_ms": 0},
        {"topic": "/pose", "type": POSE, "direction": "out", "delivery": "latest", "max_rate_hz": 10},
        {"topic": "/ack", "type": STR, "direction": "in", "delivery": "reliable", "max_rate_hz": 50},
        {"topic": "/cmd_vel", "type": TWIST, "direction": "in", "max_rate_hz": 50, "stale_after_ms": 1000},
    ]
    op_topics = [
        {"topic": "/events", "type": STR, "direction": "in", "delivery": "reliable", "max_rate_hz": 100},
        {"topic": "/log", "type": STR, "direction": "in", "delivery": "reliable", "max_rate_hz": 100},
        {"topic": "/pose", "type": POSE, "direction": "in", "max_rate_hz": 100},
        {"topic": "/ack", "type": STR, "direction": "out", "delivery": "reliable", "max_rate_hz": 50,
         "queue_depth": 100, "ttl_ms": 5000},
        {"topic": "/cmd_vel", "type": TWIST, "direction": "out", "delivery": "latest", "max_rate_hz": 50},
    ]
    net = pair(robot_topics, op_topics)
    with net:
        robot, op = net["robot"], net["operator"]
        robot.set_clock_offset(-60)
        op.set_clock_offset(0)
        start(net)
        for t, ty in (("/robot/events", STR), ("/robot/log", STR), ("/robot/pose", POSE)):
            op.probe.sub(t, ty, qos={"depth": 1000})
        robot.probe.sub("/ack", STR, qos={"depth": 1000})
        robot.probe.sub("/cmd_vel", TWIST)
        # Every publisher the rounds use exists and is matched before the
        # first round, so a message is never lost to DDS discovery (the
        # probe keeps one publisher per topic across rounds).
        robot.probe.wait_subscribers("/events", STR)
        robot.probe.wait_subscribers("/log", STR)
        robot.probe.wait_subscribers("/pose", POSE)
        op.probe.wait_subscribers("/ack", STR)
        op.probe.wait_subscribers("/cmd_vel", TWIST)
        for t in ("/robot/events", "/robot/log", "/robot/pose"):
            op.probe.wait_publishers(t)
        robot.probe.wait_publishers("/ack")
        until(lambda: abs(robot.status().get("time", 0) - op.status().get("time", 0) + 60) < 5, 20,
              "the robot's bridge running 60 s behind")
        results = {}

        def round_trip(label):
            robot.probe.pub("/events", STR, count=20, rate_hz=10, tag=f"e{label}")
            robot.probe.pub("/log", STR, count=20, rate_hz=10, tag=f"l{label}")
            robot.probe.pub("/pose", POSE, count=30, rate_hz=10, tag=f"p{label}")
            op.probe.pub("/ack", STR, count=20, rate_hz=10, tag=f"a{label}")
            op.probe.pub("/cmd_vel", TWIST, count=30, rate_hz=10, start=1)
            time.sleep(15)
            ev = [k for k in op.probe.keys("/robot/events") if k.startswith(f"e{label}:")]
            lg = [k for k in op.probe.keys("/robot/log") if k.startswith(f"l{label}:")]
            ps = [k for k in op.probe.keys("/robot/pose") if k.startswith(f"p{label}:")]
            ak = [k for k in robot.probe.keys("/ack") if k.startswith(f"a{label}:")]
            results[label] = {"events_ttl5s": len(ev), "log_no_ttl": len(lg), "pose_latest": len(ps),
                              "ack_ttl5s": len(ak),
                              "robot_out": {t: robot.topic(t) for t in ("/events", "/log", "/pose")},
                              "op_in": {t: op.topic(t) for t in ("/events", "/log", "/pose")},
                              "robot_ack": robot.topic("/ack"), "op_ack": op.topic("/ack"),
                              "op_status_peer": (op.status().get("peers") or [{}])[0],
                              "robot_status_peer": (robot.status().get("peers") or [{}])[0]}

        round_trip("skew60")
        op.set_clock_offset(-3600)
        # The status topic keeps coming (the bridge's timers run on the
        # steady clock) and shows the operator's clock an hour back.
        try:
            until(lambda: abs(op.status().get("time", 0) - time.time() + 3600) < 5, 20,
                  "the operator's bridge status, with its clock an hour back")
            results["status_after_jump"] = True
        except AssertionError:
            results["status_after_jump"] = False
        round_trip("back1h")
        report("clock", **results)
        assert results["status_after_jump"], "the status topic stopped after the clock went back"
        assert all(m.alive() for m in net.machines), net.dump()
        for label in ("skew60", "back1h"):
            r = results[label]
            assert r["log_no_ttl"] == 20, (label, r)
            assert r["pose_latest"] >= 10, (label, r)
            assert r["events_ttl5s"] == 20, (label, r)
            assert r["ack_ttl5s"] == 20, (label, r)


def test_three_graphs_under_impairment():
    """Two robots and an operator, each its own namespace and graph, with
    10 % loss and 50 ms delay everywhere. The operator sees both robots'
    poses, each robot takes commands only from the operator, a shared
    ``both`` topic reaches every other machine once and does not loop, and
    one robot dying does not disturb the other."""
    from harness import Net

    net = Net(["robot1", "robot2", "operator"])
    with net:
        r1, r2, op = net["robot1"], net["robot2"], net["operator"]
        team = {"topic": "/team", "type": STR, "direction": "both", "delivery": "reliable",
                "max_rate_hz": 50, "queue_depth": 100, "ttl_ms": 600000}
        for r in (r1, r2):
            other = r2 if r is r1 else r1
            r.cfg["peers"] = [op.peer_entry(dial=False, namespace="/operator"),
                              other.peer_entry(dial=(r is r2), namespace="/" + other.name)]
            r.cfg["topics"] = [
                {"topic": "/pose", "type": POSE, "direction": "out", "peers": ["operator"], "max_rate_hz": 10},
                {"topic": f"/{r.name}/cmd_vel", "type": TWIST, "direction": "in", "peers": ["operator"],
                 "remap": "/cmd_vel", "on_link_loss": "publish_zero", "stale_after_ms": 1000},
                team,
            ]
        op.cfg["peers"] = [r1.peer_entry(dial=True, namespace="/robot1"),
                           r2.peer_entry(dial=True, namespace="/robot2")]
        op.cfg["topics"] = [
            {"topic": "/pose", "type": POSE, "direction": "in", "max_rate_hz": 100},
            {"topic": "/robot1/cmd_vel", "type": TWIST, "direction": "out", "peers": ["robot1"],
             "max_rate_hz": 50},
            {"topic": "/robot2/cmd_vel", "type": TWIST, "direction": "out", "peers": ["robot2"],
             "max_rate_hz": 50},
            team,
        ]
        start(net)
        for m in net.machines:
            m.netem("delay 50ms 10ms loss 10%")
        op.probe.sub("/robot1/pose", POSE)
        op.probe.sub("/robot2/pose", POSE)
        for m in net.machines:
            for other in net.machines:
                if other is not m:
                    m.probe.sub(f"/{other.name}/team", STR, qos={"depth": 1000})
            m.probe.sub("/team", STR, qos={"depth": 1000}, name="own-team")
        r1.probe.sub("/cmd_vel", TWIST)
        r2.probe.sub("/cmd_vel", TWIST)
        for m in net.machines:
            m.probe.wait_subscribers("/team", STR)
        r1.probe.pub("/pose", POSE, count=200, rate_hz=10, tag="r1")
        r2.probe.pub("/pose", POSE, count=200, rate_hz=10, tag="r2")
        op.probe.pub("/robot1/cmd_vel", TWIST, count=200, rate_hz=10, start=1000)
        op.probe.pub("/robot2/cmd_vel", TWIST, count=200, rate_hz=10, start=2000)
        for m in net.machines:
            m.probe.pub("/team", STR, count=30, rate_hz=5, tag=m.name)
        time.sleep(10)
        for m in net.machines:
            for other in net.machines:
                if other is m:
                    continue
                want = {f"{other.name}:{i}" for i in range(30)}
                until(lambda m=m, other=other, want=want: want <= set(m.probe.keys(f"/{other.name}/team")),
                      120, f"{m.name} has every /team message from {other.name}", net.dump)
        # Nothing looped back: each machine's own /team topic has only its own messages.
        time.sleep(3)
        for m in net.machines:
            own = m.probe.keys("/team", name="own-team")
            assert set(own) == {f"{m.name}:{i}" for i in range(30)}, (m.name, sorted(set(own))[:10])
            for other in net.machines:
                if other is not m:
                    keys = m.probe.keys(f"/{other.name}/team")
                    assert no_duplicates(keys) == [], (m.name, other.name)
                    assert all(k.startswith(other.name + ":") for k in keys), (m.name, other.name)
        until(lambda: op.probe.keys("/robot1/pose") and op.probe.keys("/robot2/pose"), 30, "both poses")
        c1 = {int(k) for k in r1.probe.keys("/cmd_vel") if k != "ZERO"}
        c2 = {int(k) for k in r2.probe.keys("/cmd_vel") if k != "ZERO"}
        assert c1 and all(1000 <= k < 2000 for k in c1), "robot1 got another robot's commands"
        assert c2 and all(2000 <= k < 3000 for k in c2), "robot2 got another robot's commands"
        # robot2 dies; robot1 keeps its poses flowing to the operator.
        r2.kill_bridge()
        n1 = len(op.probe.keys("/robot1/pose"))
        time.sleep(5)
        assert len(op.probe.keys("/robot1/pose")) > n1 + 10
        until(lambda: not op.peer_up("robot2"), 60, "the operator noticing robot2 is gone")
        assert op.peer_up("robot1")
        assert all(m.alive() for m in (r1, op))
        report("three-graphs", r1_poses=len(op.probe.keys("/robot1/pose")),
               r2_poses=len(op.probe.keys("/robot2/pose")), r1_cmds=len(c1), r2_cmds=len(c2))
