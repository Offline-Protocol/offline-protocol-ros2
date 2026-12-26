"""MeshLink's event filter, without starting the SDK."""

from offline_protocol_ros2.config import parse_config
from offline_protocol_ros2.mesh import MeshLink

A = "off1q9c86j2ltxduygvwp89kg26wpxv5rrhc45n53kcl"
STRANGER = "off1qstranger000000000000000000000000000000"

CFG = {
    "bridge": {"name": "me", "state_dir": "/tmp/unused"},
    "peers": [{"name": "alpha", "address": A}],
    "topics": [],
}


def make():
    got, drops = [], []
    link = MeshLink(
        parse_config(CFG),
        on_message=lambda s, t: got.append((s, t)),
        on_drop=drops.append,
    )
    return link, got, drops


def test_unknown_and_unencrypted_senders_never_reach_the_bridge():
    link, got, drops = make()
    link._handle_event({"type": "message_received", "sender": STRANGER, "content": "x",
                        "encrypted": True})
    link._handle_event({"type": "message_received", "sender": A, "content": "x",
                        "encrypted": False})
    link._handle_event({"type": "message_received", "sender": A, "content": "ok",
                        "encrypted": True})
    assert got == [(A, "ok")]
    assert drops == ["unknown_peer", "unencrypted"]
    assert link.stats["unknown_sender"] == 1
    assert link.stats["unencrypted_dropped"] == 1
    assert link.stats["received"] == 1


def test_counters_are_present_from_the_start():
    link, _, _ = make()
    assert link.stats["unknown_sender"] == 0 and link.stats["unencrypted_dropped"] == 0


def test_not_started_is_not_failed_and_scheduling_reports_it():
    link, _, _ = make()
    assert link.failed is False
    assert link.call_soon(lambda: None) is False
    assert link.call_later(0.1, lambda: None) is False
