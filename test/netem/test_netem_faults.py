# SPDX-License-Identifier: AGPL-3.0-only
"""Bad configurations, a busy port, a wrong store key, and a state directory
that is read-only or full, with the real bridge node in a network namespace.

Each bad start must end the process quickly with a message that names the
problem (no traceback) and the exit code the failure table in
docs/ARCHITECTURE.md gives, so launch and systemd do not keep a half-started
bridge around. A disk that fills while the bridge runs must not hang it.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import time

import pytest
import yaml

from harness import Net, bridge_executable, enabled, no_duplicates, pair, sh, until, wait_keys

why = enabled()
if why:
    pytest.skip(why, allow_module_level=True)

STR = "std_msgs/msg/String"
POSE = "geometry_msgs/msg/PoseStamped"
START_LIMIT_S = 60


def report(name, **numbers):
    print(f"\nNETEM {name} " + json.dumps(numbers, sort_keys=True))


def run_once(m, cfg=None, *, raw=None, path=None, env=None, params=True, timeout=START_LIMIT_S):
    """Runs the bridge once in ``m``'s namespace and waits for it to exit.
    Returns (exit code, output, seconds); fails if it is still running
    after ``timeout``."""
    if path is None:
        path = os.path.join(m.net.tmp, f"fault-{time.monotonic_ns()}.yaml")
        with open(path, "w") as fh:
            if raw is not None:
                fh.write(raw)
            else:
                yaml.safe_dump(cfg, fh, sort_keys=False)
    cmd = ["ip", "netns", "exec", m.ns, bridge_executable()]
    if params:
        cmd += ["--ros-args", "-p", f"config_file:={path}"]
    t0 = time.monotonic()
    try:
        out = subprocess.run(cmd, env=env or m.env(), capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        text = (exc.stdout or b"").decode(errors="replace") + (exc.stderr or b"").decode(errors="replace")
        raise AssertionError(f"the bridge was still running after {timeout} s:\n{text[-3000:]}") from None
    return out.returncode, out.stdout + out.stderr, time.monotonic() - t0


def good_config(a, b):
    cfg = json.loads(json.dumps(a.cfg))
    cfg["peers"] = [b.peer_entry(dial=True)]
    cfg["topics"] = [{"topic": "/events", "type": STR, "direction": "out", "delivery": "reliable"}]
    return cfg


def with_changes(cfg, fn):
    cfg = json.loads(json.dumps(cfg))
    fn(cfg)
    return cfg


def test_bad_starts_end_quickly_with_a_message_naming_the_problem():
    net = Net(["a", "b"])
    with net:
        a, b = net["a"], net["b"]
        good = good_config(a, b)
        results = {}

        def check(name, code, want_code, out, secs, *fragments):
            results[name] = {"code": code, "s": round(secs, 1)}
            lines = [line for line in out.splitlines() if "offline_protocol_bridge:" in line]
            assert code == want_code, f"{name}: exit code {code}, wanted {want_code}\n{out[-2000:]}"
            assert lines, f"{name}: no offline_protocol_bridge: line\n{out[-2000:]}"
            for f in fragments:
                assert f in out, f"{name}: {f!r} not in the output\n{out[-2000:]}"
            assert "Traceback" not in out, f"{name}: traceback\n{out[-3000:]}"

        # Configuration errors: code 2.
        code, out, secs = run_once(a, raw="bridge: [name, \n  : x\n")
        check("not-yaml", code, 2, out, secs, "not valid YAML")
        code, out, secs = run_once(a, with_changes(good, lambda c: c["bridge"].update(nmae="x")))
        check("unknown-key", code, 2, out, secs, "nmae")
        code, out, secs = run_once(a, with_changes(good, lambda c: c["topics"].append(
            {"topic": "/x", "type": "nope_msgs/msg/Nope", "direction": "out"})))
        check("type-not-installed", code, 2, out, secs, "cannot load message type nope_msgs/msg/Nope")
        code, out, secs = run_once(a, with_changes(good, lambda c: c["peers"][0].update(address="off1notanaddress")))
        check("bad-peer-address", code, 2, out, secs, "address")
        code, out, secs = run_once(a, with_changes(good, lambda c: c["topics"][0].update(max_rate_hz=-1)))
        check("negative-rate", code, 2, out, secs, "max_rate_hz")
        code, out, secs = run_once(a, path=os.path.join(net.tmp, "missing", "nope.yaml"))
        check("file-missing", code, 2, out, secs, "cannot read", "nope.yaml")
        code, out, secs = run_once(a, params=False)
        check("no-config-file-parameter", code, 2, out, secs, "config_file is required")

        # The environment: code 1, with how to fix it.
        env = a.env()
        env.pop(a.key_env, None)
        code, out, secs = run_once(a, good, env=env)
        check("store-key-unset", code, 1, out, secs, f"{a.key_env} is not set")

        # A wrong store key for an existing state directory: refused, and
        # the identity is not replaced.
        env = a.env()
        env[a.key_env] = "11" * 32
        code, out, secs = run_once(a, good, env=env)
        check("wrong-store-key", code, 1, out, secs)
        a.cfg = good
        a.start_bridge()
        a.start_probe()
        until(lambda: a.status().get("address"), 60, "the bridge up with the right key", net.dump)
        assert a.status()["address"] == a.address, "the identity changed after a start with a wrong key"
        a.stop_bridge()

        # The listen port is taken by another process.
        holder = subprocess.Popen(["ip", "netns", "exec", a.ns, "python3", "-c",
                                   "import socket,time; s=socket.socket(); s.bind(('0.0.0.0', 7878)); "
                                   "s.listen(); print('bound', flush=True); time.sleep(600)"],
                                  stdout=subprocess.PIPE, text=True)
        try:
            assert holder.stdout.readline().strip() == "bound"
            code, out, secs = run_once(a, good)
            check("port-in-use", code, 1, out, secs, "7878")
        finally:
            holder.kill()
            holder.wait()

        # A state directory on a read-only file system.
        ro = os.path.join(net.tmp, "ro")
        os.makedirs(ro)
        sh("mount", "-t", "tmpfs", "-o", "size=1m,ro", "tmpfs", ro)
        try:
            cfg = with_changes(good, lambda c: c["bridge"].update(state_dir=os.path.join(ro, "state")))
            code, out, secs = run_once(a, cfg)
            check("state-dir-read-only", code, 1, out, secs, ro)
        finally:
            sh("umount", ro, check=False)

        # A state directory on a full file system, at start.
        full = os.path.join(net.tmp, "full")
        os.makedirs(full)
        sh("mount", "-t", "tmpfs", "-o", "size=1m", "tmpfs", full)
        try:
            fill(full)
            cfg = with_changes(good, lambda c: c["bridge"].update(state_dir=os.path.join(full, "state")))
            code, out, secs = run_once(a, cfg)
            results["state-dir-full-at-start"] = {"code": code, "s": round(secs, 1),
                                                  "message": [line for line in out.splitlines()
                                                              if "offline_protocol_bridge:" in line][-1:]}
            assert code != 0, out[-2000:]
            assert "Traceback" not in out, out[-3000:]
        finally:
            sh("umount", full, check=False)

        slowest = max(r["s"] for r in results.values())
        report("bad-starts", slowest_s=round(slowest, 1), cases=results)


def fill(path):
    """Fills the file system that holds ``path``."""
    sh("dd", "if=/dev/zero", f"of={os.path.join(path, 'fill')}", "bs=64k", check=False)
    st = os.statvfs(path)
    assert st.f_bavail == 0, st


def test_the_state_disk_filling_up_while_the_bridge_runs():
    """The robot's state directory is on a small file system that fills up
    while reliable events and latest poses flow. The SDK then refuses some
    or all sends (its error says "EncryptFailed: ... Malformed plaintext").
    The bridge must say the disk is full, keep the refused reliable events,
    and, once there is space, deliver all of them once, without a restart;
    a restart afterwards keeps the identity and the link."""
    robot_topics = [
        {"topic": "/events", "type": STR, "direction": "out", "delivery": "reliable",
         "max_rate_hz": 50, "queue_depth": 500, "ttl_ms": 600000},
        {"topic": "/pose", "type": POSE, "direction": "out", "delivery": "latest", "max_rate_hz": 10},
    ]
    op_topics = [
        {"topic": "/events", "type": STR, "direction": "in", "delivery": "reliable", "max_rate_hz": 100,
         "qos": {"reliability": "reliable", "depth": 1000}},
        {"topic": "/pose", "type": POSE, "direction": "in", "max_rate_hz": 100},
    ]
    net = pair(robot_topics, op_topics)
    with net:
        robot, op = net["robot"], net["operator"]
        # Move the robot's state (its identity) onto a small tmpfs.
        saved = robot.state + ".saved"
        shutil.copytree(robot.state, saved, symlinks=True)
        used_kb = int(sh("du", "-sk", saved).stdout.split()[0])
        os.makedirs(robot.state, exist_ok=True)
        sh("mount", "-t", "tmpfs", "-o", f"size={used_kb + 8192}k", "tmpfs", robot.state)
        try:
            sh("cp", "-a", saved + "/.", robot.state)
            for m in (robot, op):
                m.start_bridge()
            for m in (robot, op):
                m.start_probe()
            net.wait_linked(120)
            op.probe.sub("/robot/events", STR, qos={"depth": 1000})
            op.probe.sub("/robot/pose", POSE)
            robot.probe.wait_subscribers("/events", STR)
            robot.probe.wait_subscribers("/pose", POSE)
            robot.probe.pub("/pose", POSE, count=100000, rate_hz=10, tag="P", job="pose")
            robot.probe.pub("/events", STR, count=20, rate_hz=10, tag="E0")
            wait_keys(op.probe, "/robot/events", {f"E0:{i}" for i in range(20)}, 60, "events before the disk filled", net)

            fill(robot.state)
            t_full = time.monotonic()
            poses_before = len(op.probe.keys("/robot/pose"))
            job = robot.probe.pub("/events", STR, count=100, rate_hz=5, tag="E1")
            robot.probe.wait_job(job, 60)
            time.sleep(5)
            alive_full = robot.alive()
            st_full = robot.status()
            during = {
                "alive": alive_full,
                "exit": None if alive_full else robot.proc.returncode,
                "poses": len(op.probe.keys("/robot/pose")) - poses_before,
                "reliable_arrived": len([k for k in op.probe.keys("/robot/events") if k.startswith("E1:")]),
                "robot_link_up": robot.peer_up("operator"),
                "operator_link_up": op.peer_up("robot"),
                "mesh": st_full.get("mesh"),
                "events": robot.topic("/events"),
                "log": [line for line in robot.log_tail(400).splitlines()
                        if "WARN" in line or "ERROR" in line][-6:],
            }
            report("state-disk-full-during", **during)

            os.remove(os.path.join(robot.state, "fill"))
            t_free = time.monotonic()
            recovered_alone = None
            if robot.alive():
                try:
                    net.wait_linked(120)
                    recovered_alone = round(time.monotonic() - t_free, 1)
                except AssertionError:
                    recovered_alone = None
            restarted = False
            if recovered_alone is None:
                robot.stop_bridge()
                robot.start_bridge()
                restarted = True
                net.wait_linked(120)
            robot.probe.wait_subscribers("/events", STR)
            robot.probe.pub("/events", STR, count=50, rate_hz=10, tag="E2")
            wait_keys(op.probe, "/robot/events", {f"E2:{i}" for i in range(50)}, 120,
                      "events sent after the disk had space again", net)
            # The events refused while the disk was full were kept and go
            # once the SDK accepts them again.
            wait_keys(op.probe, "/robot/events", {f"E1:{i}" for i in range(100)}, 60,
                      "events sent while the disk was full", net)
            after = robot.topic("/events")
            # The store survived: a restart keeps the identity and the link.
            robot.stop_bridge()
            robot.start_bridge()
            net.wait_linked(120)
            assert robot.status()["address"] == robot.address
            robot.probe.wait_subscribers("/events", STR)
            robot.probe.pub("/events", STR, count=20, rate_hz=10, tag="E3")
            wait_keys(op.probe, "/robot/events", {f"E3:{i}" for i in range(20)}, 120,
                      "events after a restart that followed the full disk", net)
            keys = op.probe.keys("/robot/events")
            robot.probe.cmd("stop_job", job="pose")
            report("state-disk-full", full_for_s=round(t_free - t_full, 1), recovered_alone_s=recovered_alone,
                   restarted=restarted, reliable_sent_while_full=100,
                   kept=after.get("send_failed_kept", 0), resent=after.get("resent", 0),
                   dropped=after.get("send_failed_dropped", 0))
            assert no_duplicates(keys) == []
            assert after.get("send_failed_dropped", 0) == 0, after
            # It must not fail in silence: if it could not send, it said
            # why, naming the disk.
            if (during["mesh"] or {}).get("send_errors"):
                assert any("is full" in line for line in during["log"]), during
                assert "is full" in str(during["mesh"].get("last_send_error")), during
            elif not alive_full:
                assert during["exit"] != 0, during
            # Once there is space it recovers without being restarted, or
            # it had exited and a restart brought it back.
            assert alive_full is False or recovered_alone is not None, (during, "no recovery without a restart")
        finally:
            for m in net.machines:
                m.stop_bridge()
            sh("umount", robot.state, check=False)
