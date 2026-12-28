# SPDX-License-Identifier: AGPL-3.0-only
"""Two bridge cores over a real Offline Protocol link on loopback.

No ROS here: the publish, validate and zero callbacks are recorders. This
exercises the SDK wiring (identity, peer streams, MLS session, ephemeral and
queued sends, link-loss detection) and the core's rules end to end.
"""

from __future__ import annotations

import json
import os
import secrets
import socket
import tempfile
import threading
import time

import pytest

pytest.importorskip("offline_protocol_sdk")

from offline_protocol_ros2.config import parse_config  # noqa: E402
from offline_protocol_ros2.core import BridgeCore  # noqa: E402
from offline_protocol_ros2.identity import main as identity_main  # noqa: E402
from offline_protocol_ros2.mesh import MeshLink  # noqa: E402


def free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class Recorder:
    def __init__(self) -> None:
        self.items = []
        self.times = []
        self.lock = threading.Lock()

    def publish(self, local, tcfg, data):
        with self.lock:
            self.items.append((local, data))
            self.times.append(time.monotonic())

    def zero(self, local, tcfg):
        with self.lock:
            self.items.append((local, b"ZERO"))
            self.times.append(time.monotonic())

    def on(self, local):
        with self.lock:
            return [d for n, d in self.items if n == local]

    def on_timed(self, local):
        with self.lock:
            return [(t, d) for (n, d), t in zip(self.items, self.times) if n == local]


def until(pred, timeout=30.0, what="condition", dump=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return
        time.sleep(0.05)
    raise AssertionError(f"{what} not within {timeout} s" + ("\n" + dump() if dump else ""))


def base(name, state, port, key_env):
    return {
        "bridge": {"name": name, "state_dir": state, "store_key_env": key_env,
                   "link_check_period_s": 0.2},
        "transport": {"lan": {"listen_host": "127.0.0.1", "listen_port": port}},
        "peers": [],
        "topics": [],
    }


def address_of(cfg_dict, tmp, capsys):
    import yaml
    path = os.path.join(tmp, cfg_dict["bridge"]["name"] + "-id.yaml")
    with open(path, "w") as fh:
        yaml.safe_dump(cfg_dict, fh)
    assert identity_main(["--config", path]) == 0
    return capsys.readouterr().out.strip().splitlines()[-1]


class EventLog:
    """Records the ``encrypted`` flag of every message event the SDK hands
    to any MeshLink in this test."""

    def __init__(self, monkeypatch):
        self.flags = []
        orig = MeshLink._handle_event

        def wrapped(link, event):
            if event.get("type") == "message_received":
                self.flags.append(event.get("encrypted"))
            return orig(link, event)

        monkeypatch.setattr(MeshLink, "_handle_event", wrapped)


@pytest.fixture
def pair(capsys, monkeypatch):
    events = EventLog(monkeypatch)
    tmp = tempfile.mkdtemp(prefix="opros2-")
    monkeypatch.setenv("OPROS2_KEY_A", secrets.token_hex(32))
    monkeypatch.setenv("OPROS2_KEY_B", secrets.token_hex(32))
    pa, pb = free_port(), free_port()
    a = base("robot_a", os.path.join(tmp, "a"), pa, "OPROS2_KEY_A")
    b = base("robot_b", os.path.join(tmp, "b"), pb, "OPROS2_KEY_B")
    addr_a = address_of(a, tmp, capsys)
    addr_b = address_of(b, tmp, capsys)
    assert addr_a.startswith("off1") and addr_b.startswith("off1") and addr_a != addr_b
    # Same identity on a second run.
    assert address_of(a, tmp, capsys) == addr_a

    a["peers"] = [{"name": "robot_b", "address": addr_b}]
    b["peers"] = [{"name": "robot_a", "address": addr_a, "endpoint": f"127.0.0.1:{pa}",
                   "namespace": "/robot_a"}]
    a["topics"] = [
        {"topic": "/chatter", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "reliable", "max_rate_hz": 100, "queue_depth": 50},
        {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "out",
         "delivery": "latest", "max_rate_hz": 5},
        {"topic": "/big", "type": "std_msgs/msg/String", "direction": "out",
         "max_message_bytes": 100, "max_rate_hz": 100},
        {"topic": "/typed", "type": "std_msgs/msg/String", "direction": "out", "max_rate_hz": 100},
        {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "in",
         "on_link_loss": "publish_zero"},
        {"topic": "/both", "type": "std_msgs/msg/String", "direction": "both", "max_rate_hz": 100},
        {"topic": "/secret", "type": "std_msgs/msg/String", "direction": "in"},
        {"topic": "/cmd_watch", "type": "geometry_msgs/msg/Twist", "direction": "in",
         "max_rate_hz": 100, "stale_after_ms": 300},
    ]
    b["topics"] = [
        {"topic": "/chatter", "type": "std_msgs/msg/String", "direction": "in",
         "delivery": "reliable", "max_rate_hz": 100},
        {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "in",
         "max_rate_hz": 100},
        {"topic": "/big", "type": "std_msgs/msg/String", "direction": "in", "max_rate_hz": 100},
        {"topic": "/typed", "type": "std_msgs/msg/Int32", "direction": "in", "max_rate_hz": 100},
        {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "out",
         "delivery": "latest", "max_rate_hz": 50},
        {"topic": "/both", "type": "std_msgs/msg/String", "direction": "both",
         "remap": "/both", "max_rate_hz": 100},
        {"topic": "/secret", "type": "std_msgs/msg/String", "direction": "out"},
        {"topic": "/cmd_watch", "type": "geometry_msgs/msg/Twist", "direction": "out",
         "delivery": "latest", "max_rate_hz": 50},
    ]
    ra, rb = Recorder(), Recorder()
    core_a = BridgeCore(parse_config(a), publish=ra.publish, publish_zero=ra.zero)
    core_b = BridgeCore(parse_config(b), publish=rb.publish, publish_zero=rb.zero)
    core_a.start()
    core_b.start()
    until(lambda: core_a.mesh.link_up(addr_b) and core_b.mesh.link_up(addr_a), 45, "session")
    yield core_a, core_b, ra, rb, events
    core_b.stop()
    core_a.stop()


def test_everything_over_one_link(pair):
    core_a, core_b, ra, rb, events = pair
    # Boot ids carry a run counter kept in the state directory.
    assert core_a.boot.startswith("1.") and core_b.boot.startswith("1.")

    # Reliable: every message arrives, in order, under the peer namespace.
    for i in range(20):
        core_a.on_local("/chatter", f"m{i}".encode())
    until(lambda: len(rb.on("/robot_a/chatter")) == 20, what="20 chatter messages",
          dump=lambda: json.dumps([core_a.status(), core_b.status()], indent=1))
    assert rb.on("/robot_a/chatter") == [f"m{i}".encode() for i in range(20)]

    # Latest at 5 Hz: a 2 s burst at 50 Hz is coalesced, newest wins.
    start = time.monotonic()
    for i in range(100):
        core_a.on_local("/pose", f"p{i}".encode())
        time.sleep(0.02)
    elapsed = time.monotonic() - start
    time.sleep(1.0)
    got = rb.on("/robot_a/pose")
    assert 5 <= len(got) <= int(5 * (elapsed + 1.0)) + 2, (len(got), elapsed)
    assert got[-1] == b"p99"

    # Size limit on the sender.
    core_a.on_local("/big", b"x" * 50)
    core_a.on_local("/big", b"x" * 500)
    until(lambda: len(rb.on("/robot_a/big")) == 1, what="small message")
    time.sleep(0.5)
    assert rb.on("/robot_a/big") == [b"x" * 50]
    assert core_a.outbound["/big"].stats["dropped_oversize"] == 1

    # Type mismatch is refused by the receiver.
    core_a.on_local("/typed", b"\x00\x01\x00\x00\x02\x00\x00\x00hi\x00")
    until(lambda: core_b.stats.get("in_type_mismatch", 0) == 1, what="type mismatch drop")
    assert rb.on("/robot_a/typed") == []

    # Direction: B's /secret is out, but A lists it as in, so it would cross;
    # A's /cmd_vel is in only, so a local A message is never sent.
    core_a.on_local("/cmd_vel", b"never")
    core_b.on_local("/cmd_vel", b"twist1")
    until(lambda: ra.on("/cmd_vel") == [b"twist1"], what="cmd_vel to A")
    assert rb.on("/cmd_vel") == []

    # Both directions with the same local name: no echo back.
    core_a.on_local("/both", b"hello-both")
    until(lambda: rb.on("/both") == [b"hello-both"], what="both to B")
    # B's own subscription hears its publication; the echo filter stops it.
    core_b.on_local("/both", b"hello-both")
    time.sleep(1.0)
    assert ra.on("/both") == []
    assert core_b.topic_stats["/both"].get("echo_suppressed") == 1

    # Staleness watchdog: B sends commands, then goes quiet with the link
    # still up; A publishes one zero about 300 ms after the last command.
    for i in range(10):
        core_b.on_local("/cmd_watch", f"w{i}".encode())
        time.sleep(0.05)
    until(lambda: ra.on("/cmd_watch")[-1:] == [b"w9"], 10, "last watched command")
    t_last = time.monotonic()
    until(lambda: ra.on("/cmd_watch")[-1:] == [b"ZERO"], 5, "zero after silence")
    quiet = time.monotonic() - t_last
    assert quiet < 2.0, quiet
    assert core_a.mesh.link_up(core_b.address), "the zero came from the watchdog, not link loss"
    time.sleep(1.0)
    timed = ra.on_timed("/cmd_watch")
    last = max(i for i, (_, d) in enumerate(timed) if d == b"w9")
    # One zero for the silence after the last command, and no more.
    assert [d for _, d in timed[last + 1:]] == [b"ZERO"], timed[last:]
    # A shared CI runner can stall for more than 300 ms between two of the
    # commands; that is a real silence and gets its own zero. Any zero
    # before the last command must follow such a gap.
    for i, (t, d) in enumerate(timed[:last]):
        if d == b"ZERO":
            assert i > 0 and t - timed[i - 1][0] >= 0.25, ("zero without a silence", timed)
    zeros = sum(1 for _, d in timed if d == b"ZERO")
    assert core_a.topic_stats["/cmd_watch"]["stale_zero_published"] == zeros

    # Every message the SDK delivered in this test was reported encrypted.
    assert len(events.flags) >= 30 and all(f is True for f in events.flags), events.flags[:5]

    # Link loss: stopping B makes A publish a zero Twist on /cmd_vel.
    core_b.stop()
    until(lambda: ra.on("/cmd_vel")[-1:] == [b"ZERO"], 30, "zero on link loss")
    # Latest while down: dropped, not queued.
    before = core_a.mesh.stats["no_link_drops"]
    core_a.on_local("/pose", b"while-down")
    until(lambda: core_a.mesh.stats["no_link_drops"] > before, what="no-link drop")
    assert core_a.outbound["/pose"].pending() == 0


def test_wrong_store_key_is_refused(capsys, monkeypatch):
    import yaml
    tmp = tempfile.mkdtemp(prefix="opros2-key-")
    cfg = base("robot_k", os.path.join(tmp, "k"), free_port(), "OPROS2_KEY_K")
    monkeypatch.setenv("OPROS2_KEY_K", secrets.token_hex(32))
    first = address_of(cfg, tmp, capsys)
    assert first.startswith("off1")
    monkeypatch.setenv("OPROS2_KEY_K", secrets.token_hex(32))
    path = os.path.join(tmp, "k-id.yaml")
    with open(path, "w") as fh:
        yaml.safe_dump(cfg, fh)
    assert identity_main(["--config", path]) == 2
    err = capsys.readouterr().err
    assert "could not open the identity" in err and "another store key" in err
    assert "Traceback" not in err


@pytest.mark.skipif(hasattr(os, "geteuid") and os.geteuid() == 0, reason="root ignores modes")
def test_unwritable_state_dir_is_explained(capsys, monkeypatch, tmp_path):
    import yaml
    locked = tmp_path / "locked"
    locked.mkdir()
    locked.chmod(0o500)
    try:
        monkeypatch.setenv("OPROS2_KEY_P", secrets.token_hex(32))
        cfg = base("robot_p", str(locked / "state"), free_port(), "OPROS2_KEY_P")
        path = tmp_path / "p.yaml"
        path.write_text(yaml.safe_dump(cfg))
        assert identity_main(["--config", str(path)]) == 2
        err = capsys.readouterr().err
        assert "cannot create or open the state directory" in err and "install -d" in err
    finally:
        locked.chmod(0o700)


def test_engine_failure_after_start_is_reported(capsys, monkeypatch, tmp_path):
    monkeypatch.setenv("OPROS2_KEY_F", secrets.token_hex(32))
    cfg = base("robot_f", str(tmp_path / "f"), free_port(), "OPROS2_KEY_F")
    core = BridgeCore(parse_config(cfg), publish=lambda *a: None)
    core.start()
    assert not core.mesh.failed
    # Simulate the engine's loop dying underneath the bridge.
    core.mesh._loop.call_soon_threadsafe(core.mesh._main_task.cancel)
    until(lambda: core.mesh.failed, 20, "failure noticed")
    assert core.mesh.failure is not None
    # Later wakes do not wedge: the flag is cleared when nothing can run.
    core.on_local("/nothing", b"x")
    core._wake()
    assert core._wake_pending is False
    core.stop()
    # A clean stop is not a failure.
    core2 = BridgeCore(parse_config(base("robot_g", str(tmp_path / "g"), free_port(),
                                         "OPROS2_KEY_F")), publish=lambda *a: None)
    core2.start()
    core2.stop()
    assert not core2.mesh.failed


def test_missing_store_key_is_reported(capsys, monkeypatch, tmp_path):
    import yaml
    monkeypatch.delenv("OPROS2_KEY_MISSING", raising=False)
    cfg = base("robot_m", str(tmp_path / "m"), free_port(), "OPROS2_KEY_MISSING")
    path = tmp_path / "m.yaml"
    path.write_text(yaml.safe_dump(cfg))
    assert identity_main(["--config", str(path)]) == 2
    assert "OPROS2_KEY_MISSING is not set" in capsys.readouterr().err


@pytest.mark.parametrize("which", ["bridge", "identity"])
def test_partial_start_releases_the_state_directory(which, monkeypatch, tmp_path):
    import asyncio

    from offline_protocol_sdk import ProtocolManager

    from offline_protocol_ros2.identity import _address

    monkeypatch.setenv("OPROS2_KEY_REOPEN", secrets.token_hex(32))
    cfg = parse_config(base("reopen", str(tmp_path), free_port(), "OPROS2_KEY_REOPEN"))
    original = ProtocolManager.start
    managers = []

    async def fail_after_start(manager):
        await original(manager)
        managers.append(manager)  # A retained reference must not keep the store locked.
        raise RuntimeError("simulated startup failure")

    with monkeypatch.context() as m:
        m.setattr(ProtocolManager, "start", fail_after_start)
        with pytest.raises(RuntimeError, match="simulated startup failure"):
            if which == "bridge":
                MeshLink(cfg, on_message=lambda *a: None).start()
            else:
                asyncio.run(_address(cfg))
    assert managers
    assert asyncio.run(_address(cfg))
