"""The adapter's wire format, carried as the text content of an SDK message.

The SDK's message API carries text, so a ROS message travels as one JSON
object with its serialized (CDR) bytes in base64::

    {"opros2": 1, "o": "robot1", "b": "3f2a...", "s": 42,
     "t": "/cmd_vel", "y": "geometry_msgs/msg/Twist",
     "ts": 1766760000000000000, "d": "AAEAAAAA..."}

``o`` is the sending bridge's name, ``b`` a random id chosen each time that
bridge starts, ``s`` a per-topic sequence number that restarts with ``b``,
``t`` the topic name on the wire, ``y`` the ROS type, ``ts`` the sender's
wall clock in nanoseconds (diagnostics only), ``d`` the payload.

Nothing here imports ROS or the SDK.
"""

from __future__ import annotations

import base64
import binascii
import json
from dataclasses import dataclass

VERSION = 1
MARKER = "opros2"


class EnvelopeError(ValueError):
    """A message that is not a well-formed adapter envelope."""


@dataclass(frozen=True)
class Envelope:
    origin: str
    boot: str
    seq: int
    topic: str
    type: str
    stamp_ns: int
    data: bytes

    def encode(self) -> str:
        return json.dumps(
            {
                MARKER: VERSION,
                "o": self.origin,
                "b": self.boot,
                "s": self.seq,
                "t": self.topic,
                "y": self.type,
                "ts": self.stamp_ns,
                "d": base64.b64encode(self.data).decode("ascii"),
            },
            separators=(",", ":"),
        )


def encoded_size(payload_len: int, header_len: int = 200) -> int:
    """An upper bound on the encoded text size for a payload length."""
    return 4 * ((payload_len + 2) // 3) + header_len


def is_envelope(text: str) -> bool:
    """A cheap check before parsing: the adapter's envelopes start this way."""
    return text.startswith('{"' + MARKER + '":')


def decode(text: str) -> Envelope:
    if not isinstance(text, str) or not is_envelope(text):
        raise EnvelopeError("not an adapter envelope")
    try:
        obj = json.loads(text)
    except json.JSONDecodeError as exc:
        raise EnvelopeError(f"bad JSON: {exc}") from None
    if not isinstance(obj, dict):
        raise EnvelopeError("not an object")
    version = obj.get(MARKER)
    if version != VERSION:
        raise EnvelopeError(f"unsupported envelope version {version!r}")
    try:
        origin = obj["o"]
        boot = obj["b"]
        seq = obj["s"]
        topic = obj["t"]
        msg_type = obj["y"]
        stamp = obj.get("ts", 0)
        raw = obj["d"]
    except KeyError as exc:
        raise EnvelopeError(f"missing field {exc}") from None
    if not all(isinstance(v, str) for v in (origin, boot, topic, msg_type, raw)):
        raise EnvelopeError("wrong field type")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        raise EnvelopeError("bad sequence number")
    if not isinstance(stamp, int) or isinstance(stamp, bool):
        raise EnvelopeError("bad timestamp")
    try:
        data = base64.b64decode(raw, validate=True)
    except (binascii.Error, ValueError):
        raise EnvelopeError("payload is not base64") from None
    return Envelope(origin, boot, seq, topic, msg_type, stamp, data)
