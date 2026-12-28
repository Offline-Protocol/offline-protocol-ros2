# SPDX-License-Identifier: AGPL-3.0-only
import copy
import os

import pytest
import yaml

from offline_protocol_ros2.config import (
    HARD_MAX_MESSAGE_BYTES,
    ConfigError,
    effective_qos,
    load_config,
    parse_config,
)

ADDR = "off1q9c86j2ltxduygvwp89kg26wpxv5rrhc45n53kcl"
ADDR2 = "off1qyxx6fhr06l55jer5arrq6yhyz7xl3d72gpmq7wv"

BASE = {
    "bridge": {"name": "robot1", "state_dir": "/tmp/x"},
    "peers": [
        {"name": "robot2", "address": ADDR, "endpoint": "10.0.0.7:7878", "namespace": "/robot2"},
        {"name": "base", "address": ADDR2},
    ],
    "topics": [
        {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "in",
         "peers": ["base"], "on_link_loss": "publish_zero"},
        {"topic": "/odom", "type": "nav_msgs/msg/Odometry", "direction": "out"},
        {"topic": "/map_updates", "type": "std_msgs/msg/String", "direction": "both",
         "delivery": "reliable", "qos": {"reliability": "reliable", "depth": 5}},
    ],
}


def cfg(mutate=None):
    data = copy.deepcopy(BASE)
    if mutate:
        mutate(data)
    return parse_config(data)


def test_defaults_and_names():
    c = cfg()
    assert c.store_key_env == "OFFLINE_PROTOCOL_STORE_KEY"
    assert c.transport.lan.listen_port == 7878
    cmd, odom, maps = c.topics
    assert cmd.receives and not cmd.sends
    assert odom.sends and not odom.receives
    assert maps.sends and maps.receives
    assert odom.delivery == "latest" and odom.max_message_bytes == 65536
    robot2 = c.peer_by_name("robot2")
    base = c.peer_by_name("base")
    assert c.local_inbound_name(maps, robot2) == "/robot2/map_updates"
    assert c.local_inbound_name(maps, base) == "/map_updates"
    assert [p.name for p in c.topic_peers(cmd)] == ["base"]
    assert [p.name for p in c.topic_peers(odom)] == ["robot2", "base"]
    assert c.peer_by_address(ADDR).name == "robot2"
    assert c.peer_by_address("off1nobody") is None


def test_qos_defaults():
    c = cfg()
    cmd, odom, maps = c.topics
    assert effective_qos(odom, "sub").reliability == "best_effort"
    assert effective_qos(odom, "pub").reliability == "reliable"
    assert effective_qos(maps, "sub").depth == 5


def test_remap_wins():
    c = cfg(lambda d: d["topics"][2].update(remap="/fleet/maps"))
    assert c.local_inbound_name(c.topics[2], c.peer_by_name("robot2")) == "/fleet/maps"


@pytest.mark.parametrize(
    "mutate, needle",
    [
        (lambda d: d["bridge"].pop("name"), "bridge.name"),
        (lambda d: d["bridge"].update(colour="red"), "unknown key"),
        (lambda d: d["topics"][0].update(direction="sideways"), "direction"),
        (lambda d: d["topics"][0].update(topic="cmd_vel"), "absolute"),
        (lambda d: d["topics"][0].update(type="Twist"), "geometry_msgs/msg/Twist"),
        (lambda d: d["topics"][0].update(peers=["ghost"]), "no peer named"),
        (lambda d: d["topics"][1].update(max_message_bytes=HARD_MAX_MESSAGE_BYTES + 1), "max_message_bytes"),
        (lambda d: d["topics"][1].update(max_rate_hz=0), "max_rate_hz"),
        (lambda d: d["topics"][1].update(on_link_loss="publish_zero"), "on_link_loss"),
        (lambda d: d["topics"].append(dict(d["topics"][1])), "listed twice"),
        (lambda d: d["peers"].append(dict(d["peers"][0])), "duplicate"),
        (lambda d: d["peers"][0].update(address="robot2"), "off1"),
        (lambda d: d["peers"][0].update(endpoint="10.0.0.7"), "host:port"),
        (lambda d: d["peers"][0].update(name="robot1"), "bridge's name"),
        (lambda d: d["transport"] if False else d.update(transport={"lan": {"enabled": False}}), "at least one"),
        (lambda d: d.update(transport={"relay_url": "http://x"}), "ws://"),
        (lambda d: d["topics"][2].update(qos={"reliability": "sometimes"}), "reliability"),
        (lambda d: d["topics"][1].update(validate="yes"), "true or false"),
        (lambda d: d["topics"][1].update(stale_after_ms=500), "stale_after_ms"),
        (lambda d: d["topics"][0].update(stale_after_ms=10), "at least 50"),
        (lambda d: d["topics"][0].update(stale_after_ms=-1), "stale_after_ms"),
        (lambda d: d["topics"].append({"topic": "/robot2/map_updates", "type": "std_msgs/msg/Int32",
                                       "direction": "out"}), "would carry"),
    ],
)
def test_errors_name_the_key(mutate, needle):
    with pytest.raises(ConfigError) as err:
        cfg(mutate)
    assert needle in str(err.value)


def test_load_from_file(tmp_path):
    p = tmp_path / "c.yaml"
    p.write_text(yaml.safe_dump(BASE))
    assert load_config(str(p)).name == "robot1"
    p.write_text("bridge: [unclosed")
    with pytest.raises(ConfigError, match="YAML"):
        load_config(str(p))


def test_state_dir_expands_env(monkeypatch):
    monkeypatch.setenv("OPROS2_TEST_DIR", "/data")
    c = cfg(lambda d: d["bridge"].update(state_dir="$OPROS2_TEST_DIR/bridge"))
    assert c.state_dir == "/data/bridge"


def test_shipped_examples_are_valid():
    here = os.path.dirname(__file__)
    folder = os.path.abspath(os.path.join(here, "..", "..", "config"))
    found = [f for f in os.listdir(folder) if f.endswith(".yaml") and not f.endswith("params.yaml")]
    assert found, "no example configs"
    for name in found:
        load_config(os.path.join(folder, name))


def test_engine_pending_ttl_covers_longest_topic():
    from offline_protocol_ros2.mesh import engine_pending_ttl_ms

    assert engine_pending_ttl_ms(cfg()) == 60_000
    c = cfg(lambda d: d["topics"][2].update(ttl_ms=600_000))
    assert engine_pending_ttl_ms(c) == 600_000


def test_stale_after_ms():
    c = cfg(lambda d: d["topics"][0].update(stale_after_ms=500))
    assert c.topics[0].stale_after_ms == 500
    assert cfg().topics[0].stale_after_ms == 0


def test_a_config_file_that_cannot_be_read_is_a_configuration_error(tmp_path):
    """The node loads the file itself when started with ``ros2 run`` (as the
    systemd unit does). A missing file came out as a FileNotFoundError and
    exit code 1, where every other configuration problem is a
    ConfigError and code 2."""
    with pytest.raises(ConfigError, match=r"cannot read .*nope\.yaml: No such file"):
        load_config(str(tmp_path / "nope.yaml"))
    with pytest.raises(ConfigError, match="cannot read"):
        load_config(str(tmp_path))  # a directory
