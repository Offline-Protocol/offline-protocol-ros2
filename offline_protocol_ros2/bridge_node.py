"""The ROS 2 bridge node.

Parameters
----------
config_file (string, required)
    Path to the bridge YAML (see docs/CONFIGURATION.md).
log_level (string, default "info")
    Log level for the adapter's own Python loggers.

The node subscribes (raw, serialized) to every topic with direction ``out``
or ``both`` and creates a publisher for every local name an ``in`` or
``both`` topic can arrive on. Everything else is in :mod:`core`.
"""

from __future__ import annotations

import json
import logging
import sys
import time
from typing import Dict

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

from .config import ConfigError, TopicConfig, effective_qos, load_config
from .core import BridgeCore


def _qos(topic: TopicConfig, role: str) -> QoSProfile:
    q = effective_qos(topic, role)
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=q.depth,
        reliability=(
            ReliabilityPolicy.RELIABLE if q.reliability == "reliable" else ReliabilityPolicy.BEST_EFFORT
        ),
        durability=(
            DurabilityPolicy.TRANSIENT_LOCAL
            if q.durability == "transient_local"
            else DurabilityPolicy.VOLATILE
        ),
    )


class BridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("offline_protocol_bridge")
        self.declare_parameter("config_file", "")
        self.declare_parameter("log_level", "info")
        level = str(self.get_parameter("log_level").value).upper()
        logging.basicConfig(
            level=getattr(logging, level, logging.INFO),
            format="[%(levelname)s] [%(name)s]: %(message)s",
        )
        # The SDK logs every engine event at DEBUG; keep it at WARNING unless
        # the operator asked for debug output.
        if level != "DEBUG":
            logging.getLogger("offline_protocol_sdk").setLevel(logging.WARNING)
        path = str(self.get_parameter("config_file").value)
        if not path:
            raise ConfigError("parameter config_file is required")
        self.cfg = load_config(path)
        self._types: Dict[str, type] = {}
        for t in self.cfg.topics:
            try:
                self._types[t.topic] = get_message(t.type)
            except (AttributeError, ModuleNotFoundError, ValueError) as exc:
                raise ConfigError(f"topic {t.topic}: cannot load message type {t.type}: {exc}")

        self.core = BridgeCore(
            self.cfg,
            publish=self._publish,
            validate=self._validate,
            publish_zero=self._publish_zero,
        )
        self._publishers: Dict[str, object] = {}
        self._subs = []
        for t in self.cfg.topics:
            cls = self._types[t.topic]
            if t.receives:
                for peer in self.cfg.topic_peers(t):
                    local = self.cfg.local_inbound_name(t, peer)
                    if local not in self._publishers:
                        self._publishers[local] = self.create_publisher(cls, local, _qos(t, "pub"))
            if t.sends:
                self._subs.append(
                    self.create_subscription(
                        cls,
                        t.topic,
                        lambda data, name=t.topic: self.core.on_local(name, data),
                        _qos(t, "sub"),
                        raw=True,
                    )
                )
        self._status_pub = self.create_publisher(String, self.cfg.status_topic, 10)
        address = self.core.start()
        self.get_logger().info(
            f"bridge {self.cfg.name} up as {address}; "
            f"{sum(t.sends for t in self.cfg.topics)} outbound and "
            f"{sum(t.receives for t in self.cfg.topics)} inbound topics, "
            f"{len(self.cfg.peers)} peers"
        )
        self.create_timer(self.cfg.status_period_s, self._publish_status)

    # Called on the mesh thread. rclpy publishers are safe to use from
    # another thread than the executor's.
    def _publish(self, local: str, topic: TopicConfig, data: bytes) -> None:
        self._publishers[local].publish(data)

    def _validate(self, topic: TopicConfig, data: bytes) -> bool:
        try:
            deserialize_message(data, self._types[topic.topic])
            return True
        except Exception:
            return False

    def _publish_zero(self, local: str, topic: TopicConfig) -> None:
        msg = self._types[topic.topic]()
        self._publishers[local].publish(serialize_message(msg))

    def _publish_status(self) -> None:
        status = self.core.status()
        status["time"] = time.time()
        self._status_pub.publish(String(data=json.dumps(status, sort_keys=True)))

    def shutdown(self) -> None:
        self.core.stop()


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = BridgeNode()
        rclpy.spin(node)
    except ConfigError as exc:
        print(f"offline_protocol_bridge: configuration error: {exc}", file=sys.stderr)
        code = 2
    except RuntimeError as exc:
        print(f"offline_protocol_bridge: {exc}", file=sys.stderr)
        code = 1
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # rclpy raises its own type on shutdown by signal
        if type(exc).__name__ != "ExternalShutdownException":
            raise
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
