# SPDX-License-Identifier: AGPL-3.0-only
import pytest
import yaml

from offline_protocol_ros2.config import ConfigError
from offline_protocol_ros2.preflight import config_file_from_params, preflight

GOOD = {
    "bridge": {"name": "r1", "state_dir": "/tmp/x", "store_key_env": "OPROS2_PREFLIGHT_KEY"},
    "topics": [{"topic": "/t", "type": "std_msgs/msg/String", "direction": "out"}],
}


def test_good_config_passes(tmp_path, monkeypatch):
    monkeypatch.setenv("OPROS2_PREFLIGHT_KEY", "00" * 32)
    p = tmp_path / "c.yaml"
    p.write_text(yaml.safe_dump(GOOD))
    assert preflight(str(p), check_types=False).name == "r1"


def test_missing_file_bad_key_and_missing_store_key(tmp_path, monkeypatch):
    with pytest.raises(ConfigError, match="cannot read"):
        preflight(str(tmp_path / "nope.yaml"))
    bad = dict(GOOD, bridge=dict(GOOD["bridge"], colour="red"))
    p = tmp_path / "bad.yaml"
    p.write_text(yaml.safe_dump(bad))
    with pytest.raises(ConfigError, match="colour"):
        preflight(str(p))
    monkeypatch.delenv("OPROS2_PREFLIGHT_KEY", raising=False)
    p.write_text(yaml.safe_dump(GOOD))
    with pytest.raises(RuntimeError, match="OPROS2_PREFLIGHT_KEY is not set"):
        preflight(str(p), check_types=False)


def test_config_file_from_params(tmp_path):
    p = tmp_path / "params.yaml"
    p.write_text(yaml.safe_dump({"/**": {"ros__parameters": {"config_file": "/etc/x.yaml"}}}))
    assert config_file_from_params(str(p)) == "/etc/x.yaml"
    p.write_text(yaml.safe_dump({"node": {"ros__parameters": {"log_level": "info"}}}))
    assert config_file_from_params(str(p)) is None


def test_shipped_params_file_names_a_config():
    import os
    here = os.path.dirname(__file__)
    path = os.path.join(here, "..", "..", "config", "bridge_params.yaml")
    assert config_file_from_params(path).endswith(".yaml")
