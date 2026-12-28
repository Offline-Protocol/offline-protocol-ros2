# SPDX-License-Identifier: AGPL-3.0-only
import os
import sys

# Make the package importable from a plain checkout (no colcon build needed
# for the unit and SDK tests).
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))


import pytest  # noqa: E402

# Unit tests build bridges on placeholder state directories shared by many
# tests. The delivered record (offline_protocol_ros2/delivered.py) is read
# back at start, so a record left by one test would drop messages in the
# next. Each test gets its own directory for it; tests of the record itself
# pass a real tmp_path, which is used as given.
_PLACEHOLDER_STATE_DIRS = {"/tmp/unused", "/tmp/x", "/tmp/opros2-fuzz", "/tmp/state"}


@pytest.fixture(autouse=True)
def _own_delivered_record(tmp_path_factory, monkeypatch):
    from offline_protocol_ros2 import core
    from offline_protocol_ros2.delivered import DeliveredRecord

    own = str(tmp_path_factory.mktemp("delivered"))

    def make(state_dir, *args, **kwargs):
        if str(state_dir) in _PLACEHOLDER_STATE_DIRS:
            state_dir = own
        return DeliveredRecord(state_dir, *args, **kwargs)

    monkeypatch.setattr(core, "DeliveredRecord", make)
