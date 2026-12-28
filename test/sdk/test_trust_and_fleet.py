# SPDX-License-Identifier: AGPL-3.0-only
"""Who a bridge trusts, and more than two bridges, over real SDK links.

No ROS: the publish callbacks are recorders, and a bridge's own local
subscription hearing its publication is simulated with ``on_local``.
"""

from __future__ import annotations

import os
import secrets
import tempfile
import time

import pytest

pytest.importorskip("offline_protocol_sdk")

from test_core_over_sdk import Recorder, address_of, base, free_port, until  # noqa: E402

from offline_protocol_ros2.config import parse_config  # noqa: E402
from offline_protocol_ros2.core import BridgeCore  # noqa: E402

TEAM = {"topic": "/team", "type": "std_msgs/msg/String", "direction": "both",
        "delivery": "reliable", "max_rate_hz": 100}
SHARED = {"topic": "/shared", "type": "std_msgs/msg/String", "direction": "both",
          "delivery": "reliable", "max_rate_hz": 100, "remap": "/shared"}


def node(name, tmp, capsys, monkeypatch):
    key_env = "OPROS2_KEY_" + name.upper()
    monkeypatch.setenv(key_env, secrets.token_hex(32))
    port = free_port()
    cfg = base(name, os.path.join(tmp, name), port, key_env)
    return {"cfg": cfg, "port": port, "address": address_of(cfg, tmp, capsys)}


def peer(n, *, dial=False, namespace=None):
    p = {"name": n["cfg"]["bridge"]["name"], "address": n["address"]}
    if dial:
        p["endpoint"] = f"127.0.0.1:{n['port']}"
    if namespace:
        p["namespace"] = namespace
    return p


def start(n):
    rec = Recorder()
    core = BridgeCore(parse_config(n["cfg"]), publish=rec.publish, publish_zero=rec.zero)
    core.start()
    n["core"], n["rec"] = core, rec
    return core, rec


@pytest.fixture
def world(capsys, monkeypatch):
    tmp = tempfile.mkdtemp(prefix="opros2-fleet-")
    nodes = {k: node(k, tmp, capsys, monkeypatch) for k in ("ra", "rb", "rc", "stranger", "pinner")}
    ra, rb, rc = nodes["ra"], nodes["rb"], nodes["rc"]
    # A full mesh of three: B dials A, C dials A and B.
    ra["cfg"]["peers"] = [peer(rb, namespace="/rb"), peer(rc, namespace="/rc")]
    rb["cfg"]["peers"] = [peer(ra, dial=True, namespace="/ra"), peer(rc, namespace="/rc")]
    rc["cfg"]["peers"] = [peer(ra, dial=True, namespace="/ra"), peer(rb, dial=True, namespace="/rb")]
    for n in (ra, rb, rc):
        n["cfg"]["topics"] = [dict(TEAM), dict(SHARED)]
    # A stranger that knows A, but A does not list it.
    nodes["stranger"]["cfg"]["peers"] = [peer(ra, dial=True)]
    nodes["stranger"]["cfg"]["topics"] = [dict(TEAM, direction="out")]
    # A bridge that dials A's endpoint but expects B's identity there.
    nodes["pinner"]["cfg"]["peers"] = [dict(peer(rb), endpoint=f"127.0.0.1:{ra['port']}")]
    nodes["pinner"]["cfg"]["topics"] = [dict(TEAM, direction="out")]
    started = []
    try:
        for k in ("ra", "rb", "rc"):
            started.append(start(nodes[k])[0])
        until(lambda: all(n["core"].mesh.link_up(p["address"])
                          for n in (ra, rb, rc) for p in n["cfg"]["peers"]),
              60, "three-way links")
        yield nodes, started
    finally:
        for core in reversed(started):
            core.stop()


def test_three_bridges_share_a_topic_once_each_without_loops(world):
    nodes, _ = world
    ra, rb, rc = nodes["ra"], nodes["rb"], nodes["rc"]
    ra["core"].on_local("/team", b"from-a")
    rb["core"].on_local("/team", b"from-b")
    until(lambda: rb["rec"].on("/ra/team") and rc["rec"].on("/ra/team")
          and ra["rec"].on("/rb/team") and rc["rec"].on("/rb/team"), 30, "team messages")
    time.sleep(1.5)
    assert rb["rec"].on("/ra/team") == [b"from-a"]
    assert rc["rec"].on("/ra/team") == [b"from-a"]
    assert ra["rec"].on("/rb/team") == [b"from-b"]
    assert rc["rec"].on("/rb/team") == [b"from-b"]
    assert ra["rec"].on("/rc/team") == [] and rb["rec"].on("/rc/team") == []

    # Same local name on all three (remap): B and C publish A's message on
    # /shared, their own subscriptions hear it, and nothing goes back out.
    ra["core"].on_local("/shared", b"one-shared")
    until(lambda: rb["rec"].on("/shared") and rc["rec"].on("/shared"), 30, "shared on B and C")
    rb["core"].on_local("/shared", b"one-shared")
    rc["core"].on_local("/shared", b"one-shared")
    time.sleep(1.5)
    assert rb["rec"].on("/shared") == [b"one-shared"]
    assert rc["rec"].on("/shared") == [b"one-shared"]
    assert ra["rec"].on("/shared") == []
    assert rb["core"].topic_stats["/shared"]["echo_suppressed"] == 1
    assert rc["core"].topic_stats["/shared"]["echo_suppressed"] == 1


def test_unknown_identity_is_dropped_before_ros(world):
    nodes, started = world
    ra, stranger = nodes["ra"], nodes["stranger"]
    core_s, _ = start(stranger)
    started.append(core_s)
    until(lambda: core_s.mesh.link_up(ra["address"]), 45, "stranger's session with A")
    for i in range(3):
        core_s.on_local("/team", f"intruder {i}".encode())
        time.sleep(0.1)
    until(lambda: ra["core"].mesh.stats["unknown_sender"] >= 3, 30, "unknown sender drops")
    st = ra["core"].status()
    assert st["inbound"]["in_unknown_peer"] >= 3
    assert st["mesh"]["unknown_sender"] >= 3
    assert all(b"intruder" not in d for _, d in ra["rec"].items)


def test_dialled_stream_is_pinned_to_the_configured_identity(world):
    nodes, started = world
    ra, rb, pinner = nodes["ra"], nodes["rb"], nodes["pinner"]
    core_p, _ = start(pinner)
    started.append(core_p)
    core_p.on_local("/team", b"meant for B")
    time.sleep(8.0)
    # The stream to A's endpoint is closed because A is not B.
    connected = core_p.mesh._pm.peer_stream.connected_peers()
    assert ra["address"] not in connected and rb["address"] not in connected, connected
    assert not core_p.mesh.link_up(rb["address"])
    assert core_p.status()["peers"][0]["connected"] is False
    assert pinner["address"] not in ra["core"].mesh._pm.peer_stream.connected_peers()
    assert all(d != b"meant for B" for _, d in ra["rec"].items)
    assert all(d != b"meant for B" for _, d in rb["rec"].items)
