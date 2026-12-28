# SPDX-License-Identifier: AGPL-3.0-only
"""Mutated and hostile message content from a listed peer, over a real SDK
link on loopback.

The unit fuzz tests drive the core with a fake mesh. Here the text goes
through the SDK: one side is a bare :class:`MeshLink` that sends whatever it
is given (as a buggy or compromised peer could), the other a
:class:`BridgeCore` with recorders. Properties: the receiving bridge never
raises and keeps its link; every well-formed envelope sent between the junk
is published once, intact; nothing else is published unless it decodes to
an allowed envelope; and every message the core saw is either published or
counted as a drop.
"""

from __future__ import annotations

import json
import os
import secrets
import tempfile
import time

import pytest

pytest.importorskip("offline_protocol_sdk")

from test_core_over_sdk import Recorder, address_of, base, free_port, until  # noqa: E402

from offline_protocol_ros2.config import parse_config  # noqa: E402
from offline_protocol_ros2.core import BridgeCore  # noqa: E402
from offline_protocol_ros2.envelope import Envelope, EnvelopeError, decode  # noqa: E402
from offline_protocol_ros2.mesh import MeshLink  # noqa: E402

SCALE = max(1, int(os.environ.get("OPROS2_FUZZ_SCALE", "1")))
SEED = int(os.environ.get("OPROS2_FUZZ_SEED", "20261226"))
STR = "std_msgs/msg/String"


def test_mutated_content_from_a_listed_peer_over_the_sdk(capsys, monkeypatch):
    import random
    import sys

    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "unit"))
    from test_fuzz import mutate_text, random_json, structured_envelope

    rng = random.Random(f"{SEED}:over-sdk")
    tmp = tempfile.mkdtemp(prefix="opros2-fuzz-sdk-")
    monkeypatch.setenv("OPROS2_KEY_S", secrets.token_hex(32))
    monkeypatch.setenv("OPROS2_KEY_R", secrets.token_hex(32))
    ps, pr = free_port(), free_port()
    s = base("sender", os.path.join(tmp, "s"), ps, "OPROS2_KEY_S")
    r = base("receiver", os.path.join(tmp, "r"), pr, "OPROS2_KEY_R")
    addr_s, addr_r = address_of(s, tmp, capsys), address_of(r, tmp, capsys)
    s["peers"] = [{"name": "receiver", "address": addr_r, "endpoint": f"127.0.0.1:{pr}"}]
    r["peers"] = [{"name": "sender", "address": addr_s}]
    s["topics"] = [{"topic": "/chatter", "type": STR, "direction": "out"}]
    r["topics"] = [
        {"topic": "/chatter", "type": STR, "direction": "in", "delivery": "reliable",
         "max_rate_hz": 1000, "max_message_bytes": 4096},
        {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "in", "max_rate_hz": 1000},
    ]
    rec = Recorder()
    receiver = BridgeCore(parse_config(r), publish=rec.publish, publish_zero=rec.zero)
    sender = MeshLink(parse_config(s), on_message=lambda *a: None)
    receiver.start()
    sender.start()
    try:
        until(lambda: sender.link_up(addr_r) and receiver.mesh.link_up(addr_s), 45, "session")
        n = 1000 * min(SCALE, 4)
        texts, markers = [], []
        for i in range(n):
            if i % 10 == 0:
                env = Envelope("sender", "1.aa", len(markers) + 1, "/chatter", STR, time.time_ns(),
                               f"ok:{i}".encode())
                markers.append(env.data)
                texts.append(env.encode())
                continue
            kind = rng.random()
            template = Envelope("sender", "9.ff", 10_000 + i, "/chatter", STR, 0, f"mut:{i}".encode()).encode()
            if kind < 0.5:
                texts.append(mutate_text(rng, template))
            elif kind < 0.75:
                texts.append(structured_envelope(rng))
            elif kind < 0.85:
                texts.append(json.dumps(random_json(rng)))
            elif kind < 0.9:
                # Wrong type, unlisted topic, oversize payload, own origin.
                texts.append(rng.choice([
                    Envelope("sender", "8.ee", i, "/chatter", "std_msgs/msg/Int32", 0, b"\x01").encode(),
                    Envelope("sender", "8.ee", i, "/unlisted", STR, 0, b"x").encode(),
                    Envelope("sender", "8.ee", i, "/chatter", STR, 0, b"x" * 5000).encode(),
                    Envelope("receiver", "8.ee", i, "/chatter", STR, 0, b"x").encode(),
                ]))
            else:
                texts.append(rng.choice(["", " ", "{", "\x00" * 10, "opros2", "{\"opros2\":1}",
                                         "{\"opros2\":" + "[" * 5000, "A" * 200_000]))

        def send_chunk(chunk):
            for t in chunk:
                sender.send(addr_r, t, delivery="reliable", ttl_ms=0)

        # Paced at about 40 messages a second: a reliable send to one peer
        # beyond what the link drains waits in the SDK's outbox, which drops
        # with "Outbox capacity exceeded" once full. That is load, not
        # content, and not what this test is about.
        t0 = time.monotonic()
        for k in range(0, len(texts), 8):
            chunk = texts[k:k + 8]
            assert sender.call_soon(lambda chunk=chunk: send_chunk(chunk))
            time.sleep(0.2)
        until(lambda: set(markers) <= set(rec.on("/chatter")), 180, "every well-formed envelope published",
              dump=lambda: str((receiver.status(), sender.stats)))
        time.sleep(2.0)
        took = time.monotonic() - t0

        published = rec.on("/chatter")
        # Every marker exactly once and intact.
        assert sorted(d for d in published if d in set(markers)) == sorted(markers)
        # Anything else that was published decodes, from a text that was
        # sent, to an allowed envelope with that payload.
        allowed = set()
        for t in texts:
            try:
                e = decode(t)
            except EnvelopeError:
                continue
            if e.topic == "/chatter" and e.type == STR and e.origin != "receiver" and len(e.data) <= 4096:
                allowed.add(e.data)
        extra = [d for d in published if d not in set(markers)]
        assert set(extra) <= allowed
        # Accounting: what the mesh layer handed over is published or counted.
        handed = receiver.mesh.stats["received"]
        drops = sum(v for k, v in receiver.stats.items() if k.startswith("in_"))
        held = receiver.held_count()
        beacons = receiver.stats.get("clock_beacons_received", 0)
        everything = len(rec.items)  # on every topic, /pose included
        assert handed == everything + drops + held + beacons, (
            handed, everything, drops, held, beacons, receiver.stats)
        # Sent minus what the sender's SDK refused to send, minus nothing:
        # no message was lost between the two engines.
        assert handed == len(texts) - sender.stats["send_errors"], (handed, sender.stats)
        assert receiver.mesh.link_up(addr_s) and not receiver.mesh.failed and not sender.failed
        assert sender.stats["events_failed"] == 0, sender.stats
        print(f"\nFUZZ-OVER-SDK sent={len(texts)} sdk_send_errors={sender.stats['send_errors']} "
              f"received={handed} published={len(published)} drops={drops} seconds={took:.1f}")
    finally:
        sender.stop()
        receiver.stop()
