# SPDX-License-Identifier: AGPL-3.0-only
"""Generated and mutated input for every parser and every inbound path.

Seeded, so a failure is reproducible: the case number and seed are in the
assertion message. ``OPROS2_FUZZ_SCALE`` multiplies the case counts (the
scheduled soak workflow runs with a larger scale).

Each test states one property that must hold for every input:

- the envelope decoder returns an :class:`Envelope` or raises
  :class:`EnvelopeError`, nothing else, and round-trips what it encodes;
- the bridge core never raises on any text from any sender, publishes only
  envelopes that pass every rule, and counts everything it drops;
- the configuration loader returns a :class:`BridgeConfig` or raises
  :class:`ConfigError` naming the key, for any YAML document;
- the rate, queue, ordering and echo rules keep their bounds under random
  traffic and a clock that jumps around (including backwards).
"""

from __future__ import annotations

import base64
import copy
import json
import os
import random
import string

import pytest
import yaml

from offline_protocol_ros2.config import ConfigError, parse_config
from offline_protocol_ros2.core import BridgeCore
from offline_protocol_ros2.envelope import Envelope, EnvelopeError, decode
from offline_protocol_ros2.policy import EchoFilter, InboundOrder, OutboundTopic, TokenBucket
from offline_protocol_ros2.preflight import config_file_from_params

SCALE = max(1, int(os.environ.get("OPROS2_FUZZ_SCALE", "1")))
SEED = int(os.environ.get("OPROS2_FUZZ_SEED", "20261226"))

A = "off1q9c86j2ltxduygvwp89kg26wpxv5rrhc45n53kcl"
B = "off1qyxx6fhr06l55jer5arrq6yhyz7xl3d72gpmq7wv"
STRANGER = "off1qstranger000000000000000000000000000000"


def rng_for(name: str) -> random.Random:
    return random.Random(f"{SEED}:{name}")


# -- envelope ------------------------------------------------------------------

def good_envelope(rng: random.Random) -> Envelope:
    return Envelope(
        origin=rng.choice(["alpha", "bravo", "me", "x" * 64, ""]),
        boot=rng.choice(["1.ab", "b1", "18446744073709551615.ff", "", "0." + "f" * 40]),
        seq=rng.choice([0, 1, 2, 255, 2**31, 2**63, 2**80]),
        topic=rng.choice(["/pose", "/events", "/team", "/cmd_vel", "/x/y", ""]),
        type=rng.choice(["geometry_msgs/msg/PoseStamped", "std_msgs/msg/String", "x"]),
        stamp_ns=rng.choice([0, -1, 1766760000000000000, 2**64]),
        data=bytes(rng.randrange(256) for _ in range(rng.choice([0, 1, 2, 3, 17, 300]))),
    )


JSON_JUNK = ['{', '}', '[', ']', '"', ',', ':', '0', '-', 'e', '.', '\\', '\\u0000', '\\ud800',
             'null', 'true', '1e999', 'NaN', 'Infinity', '\x00', '\u2028', ' ', '"opros2":1']


def mutate_text(rng: random.Random, text: str) -> str:
    s = list(text)
    for _ in range(rng.randint(1, 6)):
        op = rng.random()
        pos = rng.randrange(len(s) + 1)
        if op < 0.3 and s:
            s[min(pos, len(s) - 1)] = chr(rng.choice([rng.randrange(32, 127), rng.randrange(0, 0x10FFFF)]))
        elif op < 0.6:
            s.insert(pos, rng.choice(JSON_JUNK))
        elif op < 0.8 and s:
            del s[min(pos, len(s) - 1): min(pos, len(s) - 1) + rng.randint(1, 8)]
        else:
            # Duplicate a slice: repeated keys, doubled values.
            a = rng.randrange(len(s) + 1)
            b = min(len(s), a + rng.randint(1, 20))
            s[pos:pos] = s[a:b]
    return "".join(s)


def random_json(rng: random.Random, depth: int = 0):
    r = rng.random()
    if depth > 4 or r < 0.35:
        return rng.choice([None, True, False, 0, -1, 1.5, 2**70, "", "x", "AAAA", "%%%", [], {}])
    if r < 0.7:
        return {rng.choice(["opros2", "o", "b", "s", "t", "y", "ts", "d", "zz"]): random_json(rng, depth + 1)
                for _ in range(rng.randint(0, 9))}
    return [random_json(rng, depth + 1) for _ in range(rng.randint(0, 4))]


def structured_envelope(rng: random.Random) -> str:
    """A JSON object shaped like an envelope with each field replaced by a
    random value some of the time."""
    e = good_envelope(rng)
    obj = json.loads(e.encode())
    for key in list(obj):
        r = rng.random()
        if r < 0.15:
            obj[key] = random_json(rng)
        elif r < 0.2:
            del obj[key]
    if rng.random() < 0.1:
        obj["extra"] = random_json(rng)
    text = json.dumps(obj, separators=(",", ":"))
    if not text.startswith('{"opros2":'):
        text = '{"opros2":1,' + text[1:]
    return text


def check_decode(text: str, case: str):
    try:
        out = decode(text)
    except EnvelopeError:
        return None
    except Exception as exc:  # pragma: no cover - this is the failure
        raise AssertionError(f"{case}: decode raised {type(exc).__name__}: {exc!r} on {text[:200]!r}")
    assert isinstance(out, Envelope), case
    assert isinstance(out.data, bytes) and isinstance(out.seq, int) and out.seq >= 0, case
    return out


def test_envelope_round_trip_for_generated_envelopes():
    rng = rng_for("roundtrip")
    for i in range(3000 * SCALE):
        e = good_envelope(rng)
        assert decode(e.encode()) == e, f"case {i} seed {SEED}"


def test_envelope_decoder_survives_mutated_text():
    rng = rng_for("mutate")
    base = [good_envelope(rng).encode() for _ in range(50)]
    accepted = 0
    for i in range(20000 * SCALE):
        text = mutate_text(rng, rng.choice(base))
        if check_decode(text, f"case {i} seed {SEED}") is not None:
            accepted += 1
    # Most mutations break the JSON; some leave a valid envelope. Both are fine.
    assert accepted < 20000 * SCALE


def test_envelope_decoder_survives_wrong_field_types():
    rng = rng_for("structured")
    for i in range(10000 * SCALE):
        check_decode(structured_envelope(rng), f"case {i} seed {SEED}")


def test_envelope_decoder_survives_hostile_documents():
    cases = [
        '{"opros2":' + "[" * 200000,
        '{"opros2":1,"o":"a","b":"b","s":' + "9" * 5000 + ',"t":"/t","y":"y","d":""}',
        '{"opros2":1,"o":"a","b":"b","s":1,"t":"/t","y":"y","ts":' + "9" * 5000 + ',"d":""}',
        '{"opros2":1,"o":"a","b":"b","s":1,"t":"/t","y":"y","d":"' + "A" * 1_000_001 + '"}',
        '{"opros2":1,"o":"a","b":"b","s":1,"t":"/t","y":"y","d":"AAA=AAA="}',
        '{"opros2":1,"o":"a","b":"b","s":1.0,"t":"/t","y":"y","d":""}',
        '{"opros2":1,"o":"a","b":"b","s":1e3,"t":"/t","y":"y","d":""}',
        '{"opros2":1,"o":"a","b":"b","s":-0,"t":"/t","y":"y","d":""}',
        '{"opros2":1,"o":"a","b":"b","s":1,"t":"/t","y":"y","d":"","d":"AA=="}',
        '{"opros2":true,"o":"a","b":"b","s":1,"t":"/t","y":"y","d":""}',
        '{"opros2":1.0,"o":"a","b":"b","s":1,"t":"/t","y":"y","d":""}',
        '{"opros2":1,"o":"\\ud800","b":"b","s":1,"t":"/t","y":"y","d":""}',
        '{"opros2":1}' + " " * 100000,
        '{"opros2":1,"o":"a","b":"b","s":1,"t":"/t","y":"y","d":""}garbage',
    ]
    for i, text in enumerate(cases):
        check_decode(text, f"hostile case {i}")


# -- the core's inbound path ---------------------------------------------------

class _Link:
    def __init__(self, up):
        self.up = self.connected = self.session = up


class FuzzMesh:
    def __init__(self, cfg, on_message, on_link, on_drop=None):
        self.cfg = cfg
        self.on_message = on_message
        self.on_link = on_link
        self.on_drop = on_drop
        self.sent = []
        self.stats = {}
        self.links = {p.address: _Link(True) for p in cfg.peers}

    def start(self):
        return "off1qself0000000000000000000000000000000000"

    def stop(self):
        pass

    def call_soon(self, fn):
        fn()
        return True

    def call_later(self, delay, fn):
        return True

    def send(self, address, text, **kw):
        self.sent.append((address, text))
        return True


CORE_CFG = {
    "bridge": {"name": "me", "state_dir": "/nonexistent/opros2-fuzz"},
    "peers": [
        {"name": "alpha", "address": A, "namespace": "/alpha"},
        {"name": "bravo", "address": B},
    ],
    "topics": [
        {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "in",
         "max_rate_hz": 1000, "max_message_bytes": 256, "stale_after_ms": 100},
        {"topic": "/events", "type": "std_msgs/msg/String", "direction": "in",
         "delivery": "reliable", "max_rate_hz": 1000},
        {"topic": "/team", "type": "std_msgs/msg/String", "direction": "both",
         "remap": "/team", "delivery": "reliable", "max_rate_hz": 1000},
        {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "in",
         "peers": ["alpha"], "on_link_loss": "publish_zero"},
    ],
}


def test_core_survives_fuzzed_inbound_traffic(tmp_path):
    rng = rng_for("core")
    cfg = copy.deepcopy(CORE_CFG)
    cfg["bridge"]["state_dir"] = str(tmp_path)
    published = []
    t = [0.0]

    def clock():
        return t[0]

    core = BridgeCore(
        parse_config(cfg),
        publish=lambda local, tc, data: published.append((local, tc.topic, data)),
        validate=lambda tc, data: not data.startswith(b"\xde\xad"),
        publish_zero=lambda local, tc: published.append((local, tc.topic, b"ZERO")),
        mesh_factory=FuzzMesh,
        clock=clock,
    )
    core.start()
    valid = []
    for _ in range(40):
        e = good_envelope(rng)
        e = Envelope(rng.choice(["alpha", "bravo", "me"]), rng.choice(["1.a", "2.b", "zz"]), e.seq,
                     rng.choice(["/pose", "/events", "/team", "/cmd_vel", "/nope"]),
                     rng.choice(["geometry_msgs/msg/PoseStamped", "std_msgs/msg/String",
                                 "geometry_msgs/msg/Twist"]), 0, e.data)
        valid.append(e.encode())
    n = 30000 * SCALE
    for i in range(n):
        r = rng.random()
        if r < 0.3:
            text = rng.choice(valid)
        elif r < 0.6:
            text = mutate_text(rng, rng.choice(valid))
        elif r < 0.85:
            text = structured_envelope(rng)
        else:
            text = "".join(rng.choice(string.printable) for _ in range(rng.randint(0, 80)))
        sender = rng.choice([A, A, B, B, STRANGER, "", "off1"])
        # Time moves forward mostly, sometimes jumps back.
        t[0] += rng.choice([0.0, 0.001, 0.01, 0.2, -0.5])
        try:
            core.mesh.on_message(sender, text)
            if rng.random() < 0.01:
                core.mesh.on_link(rng.choice([A, B, STRANGER]), rng.random() < 0.5)
            if rng.random() < 0.01:
                core.check_stale(t[0])
        except Exception as exc:  # pragma: no cover - this is the failure
            raise AssertionError(f"case {i} seed {SEED}: {type(exc).__name__}: {exc!r} "
                                 f"from {sender!r}: {text[:200]!r}")
    # Everything published is either a zero or an envelope that passes every rule.
    allowed_local = {"/alpha/pose", "/pose", "/alpha/events", "/events", "/team", "/alpha/cmd_vel"}
    for local, topic, data in published:
        assert local in allowed_local, local
        if data != b"ZERO":
            assert not data.startswith(b"\xde\xad")
            if topic == "/pose":
                assert len(data) <= 256
    assert "/cmd_vel" not in {lc for lc, tp, d in published if lc == "/cmd_vel"}
    # Inbound traffic never makes the bridge send data back out. The only
    # sends are clock beacons, which the random link-up events trigger.
    assert all(decode(text).topic == "/_opros2/clock" for _, text in core.mesh.sent)
    dropped = sum(v for k, v in core.stats.items() if k.startswith("in_"))
    messages = sum(1 for p in published if p[2] != b"ZERO")
    assert dropped + messages <= n
    assert core.stats.get("in_unknown_peer", 0) > 0
    assert core.stats.get("in_malformed", 0) > 0
    # Bounded state: one order table and one rate table per (peer, topic).
    assert len(core._order) <= 2 * 4 and len(core._in_rate) <= 2 * 4
    assert len(core._last_rx) <= 2 * 4
    assert len(core.echo._entries) <= core.echo.capacity


def test_core_publishes_exactly_what_was_sent(tmp_path):
    """Payload bytes are passed through unchanged for every byte pattern."""
    rng = rng_for("passthrough")
    cfg = copy.deepcopy(CORE_CFG)
    cfg["bridge"]["state_dir"] = str(tmp_path)
    published = []
    t = [0.0]

    def clock():
        t[0] += 0.01  # 100 Hz, under the topic's 1000 Hz limit
        return t[0]

    core = BridgeCore(parse_config(cfg), publish=lambda local, tc, data: published.append(data),
                      mesh_factory=FuzzMesh, clock=clock)
    core.start()
    sent = []
    for seq in range(1, 2001 * SCALE):
        data = bytes(rng.randrange(256) for _ in range(rng.randint(0, 64)))
        sent.append(data)
        core.mesh.on_message(B, Envelope("bravo", "1.a", seq, "/events", "std_msgs/msg/String", 0,
                                         data).encode())
    assert published == sent


# -- configuration -------------------------------------------------------------

GOOD_CFG = {
    "bridge": {"name": "robot1", "state_dir": "/tmp/opros2-fuzz", "status_period_s": 1.0},
    "transport": {"lan": {"listen_host": "0.0.0.0", "listen_port": 7878}},
    "peers": [{"name": "op", "address": A, "endpoint": "10.0.0.2:7878", "namespace": "/op"}],
    "topics": [
        {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "in",
         "on_link_loss": "publish_zero", "stale_after_ms": 500, "qos": {"depth": 3}},
        {"topic": "/events", "type": "std_msgs/msg/String", "direction": "out",
         "delivery": "reliable", "ttl_ms": 600000, "peers": ["op"]},
    ],
}

ATOMS = [None, True, False, 0, 1, -1, 2**70, 0.5, 1e308, float("nan"), float("inf"), "", "x",
         "/a", "/a/b", "op", "robot1", A, "10.0.0.2:7878", "geometry_msgs/msg/Twist", "latest",
         "reliable", "both", "in", "out", "publish_zero", "transient_local", [], {}, [1, "a"],
         {"a": 1}, {1: 2}, {None: 1, "z": 2}, {True: 1, 2.5: "x"}]
KEYS = ["bridge", "transport", "peers", "topics", "name", "state_dir", "lan", "topic", "type",
        "direction", "qos", "depth", "address", "endpoint", "namespace", "remap", "delivery",
        "max_rate_hz", "ttl_ms", "listen_port", "ble", "relay_url", "x", 1, None, 2.5, True]


def random_value(rng, depth=0):
    r = rng.random()
    if depth > 3 or r < 0.45:
        return rng.choice(ATOMS)
    if r < 0.75:
        return {rng.choice(KEYS): random_value(rng, depth + 1) for _ in range(rng.randint(0, 4))}
    return [random_value(rng, depth + 1) for _ in range(rng.randint(0, 3))]


def mutate_config(rng, obj):
    obj = copy.deepcopy(obj)

    def walk(x):
        if isinstance(x, dict) and x:
            k = rng.choice(list(x))
            r = rng.random()
            if r < 0.3:
                x[k] = random_value(rng)
            elif r < 0.4:
                del x[k]
            elif r < 0.5:
                x[rng.choice(KEYS)] = random_value(rng)
            else:
                walk(x[k])
        elif isinstance(x, list) and x:
            i = rng.randrange(len(x))
            r = rng.random()
            if r < 0.3:
                x[i] = random_value(rng)
            elif r < 0.4:
                x.append(copy.deepcopy(x[i]))
            else:
                walk(x[i])

    for _ in range(rng.randint(1, 3)):
        walk(obj)
    return obj


def check_config(data, case):
    try:
        cfg = parse_config(data)
    except ConfigError as exc:
        assert str(exc), case
        return None
    except Exception as exc:  # pragma: no cover - this is the failure
        raise AssertionError(f"{case}: parse_config raised {type(exc).__name__}: {exc!r} on {data!r:.300}")
    # A config that loads is internally consistent.
    names = [p.name for p in cfg.peers]
    assert len(set(names)) == len(names), case
    for t in cfg.topics:
        assert set(t.peers) <= set(names), case
        assert 1 <= t.max_message_bytes <= 190000, case
    return cfg


def test_config_survives_mutated_documents():
    rng = rng_for("config")
    ok = 0
    for i in range(30000 * SCALE):
        data = random_value(rng) if i % 4 == 0 else mutate_config(rng, GOOD_CFG)
        if check_config(data, f"case {i} seed {SEED}") is not None:
            ok += 1
    assert ok > 0


def test_config_rejects_non_string_keys_with_a_config_error():
    for data in (
        {1: {}, "bridge": {}},
        {"bridge": {"name": "a", "state_dir": "/x", 1: 2, "zz": 3}},
        {"bridge": {"name": "a", "state_dir": "/x", None: 1}},
        {"bridge": {"name": "a", "state_dir": "/x"},
         "topics": [{"topic": "/t", "type": "std_msgs/msg/String", "direction": "in", 2.5: 1, "q": 1}]},
    ):
        with pytest.raises(ConfigError):
            parse_config(data)


def test_config_loader_survives_random_yaml_text(tmp_path):
    from offline_protocol_ros2.config import load_config

    rng = rng_for("yaml")
    base = yaml.safe_dump(GOOD_CFG, sort_keys=False)
    junk = [":", "-", " ", "\n", "  ", "{", "}", "[", "]", "&a", "*a", "!!python/object:os.system",
            "!!binary", "? ", "|", ">", "'", '"', "#", "%", "@", "`", "\t", "\x00", "<<: *a"]
    path = tmp_path / "c.yaml"
    for i in range(2000 * SCALE):
        s = list(base)
        for _ in range(rng.randint(1, 5)):
            p = rng.randrange(len(s) + 1)
            if rng.random() < 0.6:
                s.insert(p, rng.choice(junk))
            elif s:
                del s[min(p, len(s) - 1)]
        path.write_text("".join(s), encoding="utf-8", errors="replace")
        try:
            load_config(str(path))
        except ConfigError:
            pass
        except Exception as exc:  # pragma: no cover - this is the failure
            raise AssertionError(f"case {i} seed {SEED}: {type(exc).__name__}: {exc!r}\n{''.join(s)[:400]}")


def test_parameter_file_reader_survives_random_yaml(tmp_path):
    rng = rng_for("params")
    path = tmp_path / "p.yaml"
    for i in range(2000 * SCALE):
        doc = random_value(rng)
        if rng.random() < 0.5:
            doc = {"offline_protocol_bridge": {"ros__parameters": random_value(rng)}}
        path.write_text(yaml.safe_dump(doc), encoding="utf-8")
        try:
            out = config_file_from_params(str(path))
        except ConfigError:
            continue
        except Exception as exc:  # pragma: no cover - this is the failure
            raise AssertionError(f"case {i}: {type(exc).__name__}: {exc!r} on {doc!r:.300}")
        assert out is None or isinstance(out, str)


# -- rules under random traffic and a jumping clock -----------------------------

def test_token_bucket_recovers_after_the_clock_goes_backwards():
    b = TokenBucket(10.0, now=1000.0)
    assert b.try_take(1000.0)
    assert not b.try_take(1000.0)
    # The injected clock jumps back by 990 s. A tenth of a second later (on
    # the new time line) a token must be available again, not in 990 s.
    b.try_take(10.0)
    assert b.try_take(10.2), "the bucket stayed empty after the clock went back"


def test_outbound_topic_without_a_queue_is_bounded_when_the_mesh_thread_stalls():
    """queue_depth 0 lets through what the rate allows. If the mesh thread
    does not poll (blocked in a slow send), that must not pile up."""
    out = OutboundTopic(delivery="reliable", max_rate_hz=100.0, max_message_bytes=10,
                        queue_depth=0, now=0.0)
    for i in range(6000):  # 60 s at 100 Hz with no poll
        out.offer(b"x", i / 100.0)
    assert out.pending() <= OutboundTopic.NO_QUEUE_CAP
    assert out.stats["dropped_queue_full"] > 0


def test_outbound_topic_bounds_hold_under_random_traffic():
    rng = rng_for("outbound")
    for trial in range(200 * SCALE):
        delivery = rng.choice(["latest", "reliable"])
        rate = rng.choice([0.5, 1.0, 5.0, 50.0])
        depth = rng.choice([0, 1, 5, 50])
        limit = rng.choice([1, 10, 100])
        now = rng.uniform(0, 1e6)
        out = OutboundTopic(delivery=delivery, max_rate_hz=rate, max_message_bytes=limit,
                            queue_depth=depth, now=now)
        start = now
        sent = 0
        for _ in range(300):
            r = rng.random()
            now += rng.choice([0.0, 0.001, 0.05, 0.3, 2.0])
            if r < 0.6:
                out.offer(b"x" * rng.randint(0, limit * 2), now)
            else:
                items, wait = out.poll(now)
                sent += len(items)
                assert all(len(i) <= limit for i in items)
                assert wait == -1.0 or wait >= 0.0
            if delivery == "latest":
                cap = 1
            else:
                cap = depth if depth > 0 else OutboundTopic.NO_QUEUE_CAP
            assert out.pending() <= cap, (trial, delivery, depth, out.pending())
        elapsed = now - start
        assert sent <= rate * elapsed + 2, (trial, sent, rate, elapsed)


def test_inbound_order_invariants_under_random_traffic():
    rng = rng_for("order")
    for trial in range(300 * SCALE):
        delivery = rng.choice(["latest", "reliable"])
        o = InboundOrder(delivery, window=rng.choice([4, 16, 256]), runs=rng.choice([1, 2, 8]))
        boots = rng.sample(["1.a", "2.b", "3.c", "aa", "bb", "9.z", "x.y", "10.q"], 4)
        published = {}
        for _ in range(400):
            boot = rng.choice(boots)
            seq = rng.randint(0, 40)
            ok, why = o.accept(boot, seq)
            assert why in ("ok", "duplicate", "stale")
            if ok:
                # Never the same (run, seq) twice while it is in the window.
                key = (boot, seq)
                # (A run whose table was forgotten, with more runs than
                # ``runs``, or a seq that left the window, may repeat.)
                assert published.get(key, 0) == 0 or o._runs < len(boots) or o._window < 41
                published[key] = published.get(key, 0) + 1
        assert len(o._tables) <= max(1, o._runs) + 1
        for table in o._tables.values():
            assert len(table.seen) <= o._window


def test_latest_order_never_goes_backwards_within_a_run():
    rng = rng_for("latest-run")
    for _ in range(300 * SCALE):
        o = InboundOrder("latest")
        last = -1
        for _ in range(200):
            seq = rng.randint(0, 100)
            ok, _ = o.accept("5.a", seq)
            if ok:
                assert seq > last
                last = seq


def test_echo_filter_stays_bounded():
    rng = rng_for("echo")
    f = EchoFilter(ttl_s=1.0, capacity=64)
    now = 0.0
    for i in range(20000 * SCALE):
        now += rng.choice([0.0, 0.001, 0.1, -0.05])
        data = bytes([rng.randrange(8)]) * rng.randint(0, 3)
        if rng.random() < 0.5:
            f.note_published(rng.choice(["/a", "/b"]), data, now)
        else:
            f.is_echo(rng.choice(["/a", "/b"]), data, now)
        assert len(f._entries) <= 64


def test_base64_payload_variants_are_strict():
    """Only canonical base64 is accepted for the payload."""
    raw = b"\x00\x01\x02\xff"
    good = base64.b64encode(raw).decode()
    for bad in (good + "\n", " " + good, good.replace("=", ""), good + "==", "*" + good[1:]):
        text = json.dumps({"opros2": 1, "o": "a", "b": "b", "s": 1, "t": "/t", "y": "y", "d": bad},
                          separators=(",", ":"))
        with pytest.raises(EnvelopeError):
            decode(text)
