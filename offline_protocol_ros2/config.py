# SPDX-License-Identifier: AGPL-3.0-only
"""Bridge configuration: loading, defaults and validation.

This module has no ROS or SDK imports so it can be tested anywhere. The
bridge node reads one YAML file (the ``config_file`` ROS parameter) and turns
it into a :class:`BridgeConfig`. Every mistake found here is reported with
the path of the offending key, before anything touches the network.
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

import yaml

#: The SDK refuses a message whose text content is over 262144 bytes. The
#: adapter base64-encodes the serialized message (4/3 growth) and adds a small
#: JSON header, so this is the largest serialized ROS message that can fit.
HARD_MAX_MESSAGE_BYTES = 190_000

DIRECTIONS = ("in", "out", "both")
DELIVERIES = ("latest", "reliable")
PRIORITIES = ("low", "medium", "high", "critical")
RELIABILITIES = ("reliable", "best_effort")
DURABILITIES = ("volatile", "transient_local")
LINK_LOSS_ACTIONS = ("none", "publish_zero")

#: Topic names under this prefix are the adapter's own (the clock beacon).
RESERVED_PREFIX = "/_opros2"

_TOPIC_RE = re.compile(r"^/[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*$")
_NAMESPACE_RE = re.compile(r"^(/[A-Za-z_][A-Za-z0-9_]*)+$")
_TYPE_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*/msg/[A-Z][A-Za-z0-9]*$")
_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,64}$")
_ADDRESS_RE = re.compile(r"^off1[0-9a-z]{20,120}$")
_ENDPOINT_RE = re.compile(r"^(\[[0-9A-Fa-f:.]+\]|[A-Za-z0-9_.-]+):\d{1,5}$")


class ConfigError(ValueError):
    """A configuration problem, with the key path in the message."""


@dataclass
class QosConfig:
    reliability: str = "reliable"
    durability: str = "volatile"
    depth: int = 10


@dataclass
class PeerConfig:
    name: str
    address: str
    endpoint: Optional[str] = None
    namespace: str = ""


@dataclass
class TopicConfig:
    topic: str
    type: str
    direction: str
    peers: List[str] = field(default_factory=list)
    remap: Optional[str] = None
    delivery: str = "latest"
    max_rate_hz: float = 10.0
    max_message_bytes: int = 65536
    ttl_ms: int = 5000
    queue_depth: int = 10
    priority: str = "medium"
    validate: bool = True
    on_link_loss: str = "none"
    #: Inbound: publish one zero message when nothing has arrived from a peer
    #: on this topic for this long (0 = off). Independent of link state.
    stale_after_ms: int = 0
    #: None means the role-based defaults in :func:`effective_qos`.
    qos: Optional[QosConfig] = None

    @property
    def sends(self) -> bool:
        return self.direction in ("out", "both")

    @property
    def receives(self) -> bool:
        return self.direction in ("in", "both")


@dataclass
class LanConfig:
    enabled: bool = True
    listen_host: str = "0.0.0.0"
    listen_port: Optional[int] = 7878
    discover: bool = False
    advertise: bool = False


@dataclass
class TransportConfig:
    lan: LanConfig = field(default_factory=LanConfig)
    ble: bool = False
    relay_url: Optional[str] = None


@dataclass
class BridgeConfig:
    name: str
    state_dir: str
    store_key_env: str = "OFFLINE_PROTOCOL_STORE_KEY"
    app_label: str = "offline-protocol-ros2"
    status_topic: str = "/offline_protocol_bridge/status"
    status_period_s: float = 1.0
    link_check_period_s: float = 0.5
    max_pending_per_peer: int = 64
    max_pending_global: int = 1024
    #: Seconds after start during which inbound ``reliable`` messages wait
    #: for the local publisher to have a subscriber (0 = off).
    startup_hold_s: float = 5.0
    transport: TransportConfig = field(default_factory=TransportConfig)
    peers: List[PeerConfig] = field(default_factory=list)
    topics: List[TopicConfig] = field(default_factory=list)

    def peer_by_name(self, name: str) -> PeerConfig:
        for peer in self.peers:
            if peer.name == name:
                return peer
        raise KeyError(name)

    def peer_by_address(self, address: str) -> Optional[PeerConfig]:
        for peer in self.peers:
            if peer.address == address:
                return peer
        return None

    def topic_peers(self, topic: TopicConfig) -> List[PeerConfig]:
        """The peers a topic entry applies to (all peers when none listed)."""
        if not topic.peers:
            return list(self.peers)
        return [self.peer_by_name(n) for n in topic.peers]

    def local_inbound_name(self, topic: TopicConfig, peer: PeerConfig) -> str:
        """The local topic an inbound message from ``peer`` is published on."""
        if topic.remap:
            return topic.remap
        if peer.namespace:
            return peer.namespace.rstrip("/") + topic.topic
        return topic.topic


def _expect(cond: bool, path: str, message: str) -> None:
    if not cond:
        raise ConfigError(f"{path}: {message}")


def _take(mapping: Dict[str, Any], path: str, allowed: tuple) -> Dict[str, Any]:
    _expect(isinstance(mapping, dict), path, "must be a mapping")
    # YAML allows keys such as 1, 2.5, true or null; they are never valid
    # here, and mixing them with strings would break the sort below.
    odd = [k for k in mapping if not isinstance(k, str)]
    _expect(not odd, path, f"keys must be names, got {', '.join(repr(k) for k in odd)}")
    unknown = sorted(set(mapping) - set(allowed))
    _expect(not unknown, path, f"unknown key(s) {unknown}; allowed: {sorted(allowed)}")
    return mapping


def _bool(value: Any, path: str) -> bool:
    _expect(isinstance(value, bool), path, "must be true or false")
    return value


def _int(value: Any, path: str, lo: int, hi: int) -> int:
    _expect(isinstance(value, int) and not isinstance(value, bool), path, "must be an integer")
    _expect(lo <= value <= hi, path, f"must be between {lo} and {hi}")
    return value


def _num(value: Any, path: str, lo: float, hi: float) -> float:
    _expect(
        isinstance(value, (int, float)) and not isinstance(value, bool), path, "must be a number"
    )
    _expect(lo <= float(value) <= hi, path, f"must be between {lo} and {hi}")
    return float(value)


def _choice(value: Any, path: str, choices: tuple) -> str:
    _expect(value in choices, path, f"must be one of {list(choices)}, got {value!r}")
    return value


def _str(value: Any, path: str) -> str:
    _expect(isinstance(value, str) and value != "", path, "must be a non-empty string")
    return value


def _parse_qos(raw: Any, path: str) -> QosConfig:
    raw = _take(raw or {}, path, ("reliability", "durability", "depth"))
    qos = QosConfig()
    if "reliability" in raw:
        qos.reliability = _choice(raw["reliability"], f"{path}.reliability", RELIABILITIES)
    if "durability" in raw:
        qos.durability = _choice(raw["durability"], f"{path}.durability", DURABILITIES)
    if "depth" in raw:
        qos.depth = _int(raw["depth"], f"{path}.depth", 1, 1000)
    return qos


def _parse_peer(raw: Any, path: str) -> PeerConfig:
    raw = _take(raw, path, ("name", "address", "endpoint", "namespace"))
    name = _str(raw.get("name"), f"{path}.name")
    _expect(bool(_NAME_RE.match(name)), f"{path}.name", "use letters, digits, '_', '.', '-'")
    address = _str(raw.get("address"), f"{path}.address")
    _expect(
        bool(_ADDRESS_RE.match(address)),
        f"{path}.address",
        "must be the peer's off1... address (run the identity command on that machine)",
    )
    peer = PeerConfig(name=name, address=address)
    if raw.get("endpoint") is not None:
        peer.endpoint = _str(raw["endpoint"], f"{path}.endpoint")
        _expect(bool(_ENDPOINT_RE.match(peer.endpoint)), f"{path}.endpoint", "must be host:port")
    if raw.get("namespace"):
        ns = _str(raw["namespace"], f"{path}.namespace")
        _expect(bool(_NAMESPACE_RE.match(ns)), f"{path}.namespace", "must look like /robot2")
        peer.namespace = ns
    return peer


def _reserved(name: str) -> bool:
    return name == RESERVED_PREFIX or name.startswith(RESERVED_PREFIX + "/")


def _parse_topic(raw: Any, path: str) -> TopicConfig:
    keys = (
        "topic", "type", "direction", "peers", "remap", "delivery", "max_rate_hz",
        "max_message_bytes", "ttl_ms", "queue_depth", "priority", "validate",
        "on_link_loss", "stale_after_ms", "qos",
    )
    raw = _take(raw, path, keys)
    topic = _str(raw.get("topic"), f"{path}.topic")
    _expect(bool(_TOPIC_RE.match(topic)), f"{path}.topic", "must be an absolute ROS topic name")
    _expect(not _reserved(topic), f"{path}.topic", f"names under {RESERVED_PREFIX} are reserved")
    msg_type = _str(raw.get("type"), f"{path}.type")
    _expect(
        bool(_TYPE_RE.match(msg_type)), f"{path}.type", "must look like geometry_msgs/msg/Twist"
    )
    t = TopicConfig(
        topic=topic,
        type=msg_type,
        direction=_choice(raw.get("direction"), f"{path}.direction", DIRECTIONS),
    )
    if "peers" in raw:
        _expect(isinstance(raw["peers"], list), f"{path}.peers", "must be a list of peer names")
        t.peers = [_str(p, f"{path}.peers[{i}]") for i, p in enumerate(raw["peers"])]
    if raw.get("remap"):
        t.remap = _str(raw["remap"], f"{path}.remap")
        _expect(bool(_TOPIC_RE.match(t.remap)), f"{path}.remap", "must be an absolute topic name")
    if "delivery" in raw:
        t.delivery = _choice(raw["delivery"], f"{path}.delivery", DELIVERIES)
    if "max_rate_hz" in raw:
        t.max_rate_hz = _num(raw["max_rate_hz"], f"{path}.max_rate_hz", 0.01, 1000.0)
    if "max_message_bytes" in raw:
        t.max_message_bytes = _int(
            raw["max_message_bytes"], f"{path}.max_message_bytes", 1, HARD_MAX_MESSAGE_BYTES
        )
    if "ttl_ms" in raw:
        t.ttl_ms = _int(raw["ttl_ms"], f"{path}.ttl_ms", 0, 86_400_000)
    if "queue_depth" in raw:
        t.queue_depth = _int(raw["queue_depth"], f"{path}.queue_depth", 0, 1000)
    if "priority" in raw:
        t.priority = _choice(raw["priority"], f"{path}.priority", PRIORITIES)
    if "validate" in raw:
        t.validate = _bool(raw["validate"], f"{path}.validate")
    if "on_link_loss" in raw:
        t.on_link_loss = _choice(raw["on_link_loss"], f"{path}.on_link_loss", LINK_LOSS_ACTIONS)
        _expect(
            t.on_link_loss == "none" or t.receives,
            f"{path}.on_link_loss",
            "only applies to topics with direction in or both",
        )
    if "stale_after_ms" in raw:
        t.stale_after_ms = _int(raw["stale_after_ms"], f"{path}.stale_after_ms", 0, 3_600_000)
        _expect(
            t.stale_after_ms == 0 or t.receives,
            f"{path}.stale_after_ms",
            "only applies to topics with direction in or both",
        )
        _expect(
            t.stale_after_ms == 0 or t.stale_after_ms >= 50,
            f"{path}.stale_after_ms",
            "must be 0 (off) or at least 50",
        )
    if "qos" in raw:
        t.qos = _parse_qos(raw["qos"], f"{path}.qos")
    return t


def effective_qos(topic: TopicConfig, role: str) -> QosConfig:
    """The QoS the bridge uses for its local subscription (``role="sub"``,
    outbound topics) or publisher (``role="pub"``, inbound topics).

    Without an explicit ``qos`` block the defaults are chosen to match the
    most local endpoints: a best-effort subscription matches both reliable
    and best-effort publishers, and a reliable publisher matches both kinds
    of subscriber.
    """
    if topic.qos is not None:
        return topic.qos
    if role == "sub":
        if topic.delivery == "latest":
            return QosConfig(reliability="best_effort", durability="volatile", depth=1)
        return QosConfig(reliability="reliable", durability="volatile", depth=max(1, topic.queue_depth))
    return QosConfig(reliability="reliable", durability="volatile", depth=10)


def parse_config(data: Any) -> BridgeConfig:
    """Builds and validates a :class:`BridgeConfig` from parsed YAML."""
    root = _take(
        data,
        "<root>",
        ("bridge", "transport", "peers", "topics"),
    )
    b = _take(
        root.get("bridge"),
        "bridge",
        (
            "name", "state_dir", "store_key_env", "app_label", "status_topic",
            "status_period_s", "link_check_period_s", "max_pending_per_peer",
            "max_pending_global", "startup_hold_s",
        ),
    )
    name = _str(b.get("name"), "bridge.name")
    _expect(bool(_NAME_RE.match(name)), "bridge.name", "use letters, digits, '_', '.', '-'")
    state_dir = os.path.expanduser(os.path.expandvars(_str(b.get("state_dir"), "bridge.state_dir")))
    cfg = BridgeConfig(name=name, state_dir=state_dir)
    if "store_key_env" in b:
        cfg.store_key_env = _str(b["store_key_env"], "bridge.store_key_env")
    if "app_label" in b:
        cfg.app_label = _str(b["app_label"], "bridge.app_label")
    if "status_topic" in b:
        cfg.status_topic = _str(b["status_topic"], "bridge.status_topic")
        _expect(bool(_TOPIC_RE.match(cfg.status_topic)), "bridge.status_topic", "must be absolute")
    if "status_period_s" in b:
        cfg.status_period_s = _num(b["status_period_s"], "bridge.status_period_s", 0.1, 3600)
    if "link_check_period_s" in b:
        cfg.link_check_period_s = _num(
            b["link_check_period_s"], "bridge.link_check_period_s", 0.05, 60
        )
    if "max_pending_per_peer" in b:
        cfg.max_pending_per_peer = _int(b["max_pending_per_peer"], "bridge.max_pending_per_peer", 1, 10_000)
    if "max_pending_global" in b:
        cfg.max_pending_global = _int(b["max_pending_global"], "bridge.max_pending_global", 1, 100_000)
    if "startup_hold_s" in b:
        cfg.startup_hold_s = _num(b["startup_hold_s"], "bridge.startup_hold_s", 0, 60)

    tr = _take(root.get("transport") or {}, "transport", ("lan", "ble", "relay_url"))
    if "lan" in tr:
        lan_raw = _take(
            tr["lan"] or {},
            "transport.lan",
            ("enabled", "listen_host", "listen_port", "discover", "advertise"),
        )
        lan = LanConfig()
        if "enabled" in lan_raw:
            lan.enabled = _bool(lan_raw["enabled"], "transport.lan.enabled")
        if "listen_host" in lan_raw:
            lan.listen_host = _str(lan_raw["listen_host"], "transport.lan.listen_host")
        if "listen_port" in lan_raw:
            port = lan_raw["listen_port"]
            lan.listen_port = None if port is None else _int(port, "transport.lan.listen_port", 0, 65535)
        if "discover" in lan_raw:
            lan.discover = _bool(lan_raw["discover"], "transport.lan.discover")
        if "advertise" in lan_raw:
            lan.advertise = _bool(lan_raw["advertise"], "transport.lan.advertise")
        cfg.transport.lan = lan
    if "ble" in tr:
        cfg.transport.ble = _bool(tr["ble"], "transport.ble")
    if tr.get("relay_url"):
        cfg.transport.relay_url = _str(tr["relay_url"], "transport.relay_url")
        _expect(
            cfg.transport.relay_url.startswith(("ws://", "wss://")),
            "transport.relay_url",
            "must start with ws:// or wss://",
        )
    _expect(
        cfg.transport.lan.enabled or cfg.transport.ble or cfg.transport.relay_url is not None,
        "transport",
        "enable at least one transport",
    )

    peers_raw = root.get("peers") or []
    _expect(isinstance(peers_raw, list), "peers", "must be a list")
    seen_names, seen_addrs = set(), set()
    for i, p in enumerate(peers_raw):
        peer = _parse_peer(p, f"peers[{i}]")
        _expect(peer.name not in seen_names, f"peers[{i}].name", f"duplicate peer {peer.name!r}")
        _expect(peer.address not in seen_addrs, f"peers[{i}].address", "duplicate address")
        _expect(peer.name != cfg.name, f"peers[{i}].name", "a peer cannot share the bridge's name")
        seen_names.add(peer.name)
        seen_addrs.add(peer.address)
        cfg.peers.append(peer)

    topics_raw = root.get("topics") or []
    _expect(isinstance(topics_raw, list), "topics", "must be a list")
    seen_topics: Dict[tuple, int] = {}
    for i, t in enumerate(topics_raw):
        topic = _parse_topic(t, f"topics[{i}]")
        for j, pname in enumerate(topic.peers):
            _expect(pname in seen_names, f"topics[{i}].peers[{j}]", f"no peer named {pname!r}")
        key = (topic.topic,)
        _expect(key not in seen_topics, f"topics[{i}].topic", f"{topic.topic} is listed twice")
        seen_topics[key] = i
        cfg.topics.append(topic)

    # Two remote peers must not be fanned into one local topic of different
    # types, and an inbound local name must not collide with a different type.
    local_types: Dict[str, tuple] = {}
    for i, topic in enumerate(cfg.topics):
        names = []
        if topic.sends:
            names.append(topic.topic)
        if topic.receives:
            names.extend(cfg.local_inbound_name(topic, p) for p in cfg.topic_peers(topic))
        for n in names:
            prev = local_types.get(n)
            _expect(
                prev is None or prev[0] == topic.type,
                f"topics[{i}]",
                f"local topic {n} would carry {topic.type} and {prev[0] if prev else ''}",
            )
            local_types[n] = (topic.type, i)
    return cfg


def load_config(path: str) -> BridgeConfig:
    try:
        fh = open(path, "r", encoding="utf-8")
    except OSError as exc:
        raise ConfigError(f"cannot read {path}: {exc.strerror or exc}") from None
    with fh:
        try:
            data = yaml.safe_load(fh)
        except yaml.YAMLError as exc:
            raise ConfigError(f"{path}: not valid YAML: {exc}") from exc
        except (OSError, UnicodeDecodeError) as exc:
            raise ConfigError(f"cannot read {path}: {exc}") from None
    try:
        return parse_config(data)
    except ConfigError as exc:
        raise ConfigError(f"{path}: {exc}") from None
