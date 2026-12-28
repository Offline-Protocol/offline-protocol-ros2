# SPDX-License-Identifier: AGPL-3.0-only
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


def test_send_failures_are_logged_once_a_minute_and_shown_in_the_status(monkeypatch):
    """Found with the state directory on a full disk: sends failed and
    nothing reached the peer, and the bridge said nothing at all (send
    errors were logged at debug only). The SDK's own error for it is
    "EncryptFailed: ... Malformed plaintext", which does not point at the
    disk. Now the first failure is a warning with the SDK's message and,
    when the state directory's file system is full, says so; then one a
    minute with a count; and the last error is in the status."""
    from offline_protocol_ros2 import mesh as mesh_module

    lines = []

    class Log:
        def warning(self, fmt, *args):
            lines.append(fmt % args)

        def __getattr__(self, name):
            return lambda *a, **k: None

    monkeypatch.setattr(mesh_module, "log", Log())
    clock = [1000.0]
    monkeypatch.setattr(mesh_module.time, "monotonic", lambda: clock[0])

    class Protocol:
        def send_message_rich(self, *a, **k):
            raise RuntimeError("EncryptFailed: Failed to encrypt message: Malformed plaintext")

    class Full:
        f_bavail = 0
        f_frsize = 4096

    monkeypatch.setattr(mesh_module.os, "statvfs", lambda path: Full())

    class PM:
        protocol = Protocol()

    link, _, _ = make()
    link._pm = PM()
    for _ in range(500):
        assert link.send(A, "x", delivery="reliable") is False
        clock[0] += 0.05
    assert link.stats["send_errors"] == 500
    assert len(lines) == 1 and "Malformed plaintext" in lines[0], lines
    assert "the file system of the state directory /tmp/unused is full" in lines[0], lines
    assert "is full" in link.last_send_error
    clock[0] += 60
    link.send(A, "x", delivery="reliable")
    assert len(lines) == 2 and "500 failed since the last report" in lines[1], lines


def test_start_timeout_cancels_pending_start_and_closes_manager(tmp_path, monkeypatch):
    import asyncio
    import threading

    import pytest

    from offline_protocol_ros2 import mesh as module

    entered = threading.Event()
    closed = threading.Event()

    class Manager:
        def __init__(self, *args, **kwargs):
            pass

        async def start(self):
            entered.set()
            await asyncio.Event().wait()

        async def close(self):
            closed.set()

    monkeypatch.setattr(module, "_sdk", lambda: (Manager,))
    monkeypatch.setattr(module, "protocol_config", lambda *args: None)
    cfg = parse_config(dict(CFG, bridge={"name": "me", "state_dir": str(tmp_path)}))
    monkeypatch.setenv(cfg.store_key_env, "01" * 32)
    link = MeshLink(cfg, on_message=lambda *a: None)

    def timeout_during_start(timeout):
        assert entered.wait(5)
        return False

    monkeypatch.setattr(link._ready, "wait", timeout_during_start)
    try:
        with pytest.raises(RuntimeError, match="did not start in time"):
            link.start()
        link._thread.join(2)
        assert not link._thread.is_alive()
        assert closed.is_set()
    finally:
        if link._thread.is_alive():
            link._loop.call_soon_threadsafe(link._main_task.cancel)
            link._thread.join(5)
