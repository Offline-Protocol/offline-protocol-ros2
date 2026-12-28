# SPDX-License-Identifier: AGPL-3.0-only
import json

import pytest

from offline_protocol_ros2.envelope import Envelope, EnvelopeError, decode, encoded_size, is_envelope


def env(**kw):
    base = dict(origin="r1", boot="ab", seq=1, topic="/t", type="std_msgs/msg/String",
                stamp_ns=5, data=b"\x00\x01\xff")
    base.update(kw)
    return Envelope(**base)


def test_round_trip():
    e = env()
    text = e.encode()
    assert is_envelope(text)
    assert decode(text) == e


def test_size_bound():
    for n in (0, 1, 1000, 65536):
        e = env(data=b"x" * n, topic="/" + "a" * 100, type="geometry_msgs/msg/PoseWithCovarianceStamped")
        assert len(e.encode()) <= encoded_size(n, header_len=300)


@pytest.mark.parametrize(
    "text",
    [
        "hello",
        '{"opros2":2,"o":"r","b":"b","s":1,"t":"/t","y":"a/msg/B","d":""}',
        '{"opros2":1,"o":"r","b":"b","s":-1,"t":"/t","y":"a/msg/B","d":""}',
        '{"opros2":1,"o":"r","b":"b","s":true,"t":"/t","y":"a/msg/B","d":""}',
        '{"opros2":1,"o":"r","b":"b","s":1,"t":"/t","y":"a/msg/B","d":"***"}',
        '{"opros2":1,"o":"r","b":"b","s":1,"t":"/t","y":"a/msg/B"}',
        '{"opros2":1,"o":5,"b":"b","s":1,"t":"/t","y":"a/msg/B","d":""}',
        '{"opros2":1, broken',
    ],
)
def test_rejects_bad_input(text):
    with pytest.raises(EnvelopeError):
        decode(text)


def test_other_app_messages_are_not_envelopes():
    assert not is_envelope(json.dumps({"hello": 1}))
    assert not is_envelope("plain chat text")


def test_deep_nesting_is_rejected_not_raised():
    with pytest.raises(EnvelopeError):
        decode('{"opros2":' + "[" * 100000)


@pytest.mark.parametrize(
    "boot, epoch",
    [("12.ab34", 12), ("1.x", 1), ("3f2a9c0011223344", None), ("x.1", None), ("12.", None),
     ("\u00b2.ab", None), ("1" * 19 + ".a", None)],
)
def test_boot_epoch(boot, epoch):
    from offline_protocol_ros2.envelope import boot_epoch

    assert boot_epoch(boot) == epoch
