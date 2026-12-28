# SPDX-License-Identifier: AGPL-3.0-only
"""``quickstart``: set up two bridges on one machine to try the adapter.

    ros2 run offline_protocol_ros2 quickstart --dir ~/opros2-demo

Creates two store keys, two identities and two configurations (robot_a and
robot_b) that point at each other over loopback, and prints the commands to
run them in two ROS domains. Nothing is started.
"""

from __future__ import annotations

import argparse
import asyncio
import os
import secrets
import sys
from pathlib import Path

import yaml

from .config import parse_config
from .identity import _address

ROBOT_A_TOPICS = [
    {"topic": "/chatter", "type": "std_msgs/msg/String", "direction": "out",
     "delivery": "reliable", "max_rate_hz": 10},
    {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "out",
     "delivery": "latest", "max_rate_hz": 5, "max_message_bytes": 512},
    {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "in",
     "max_rate_hz": 20, "max_message_bytes": 256, "on_link_loss": "publish_zero",
     "stale_after_ms": 1000},
]
ROBOT_B_TOPICS = [
    {"topic": "/chatter", "type": "std_msgs/msg/String", "direction": "in",
     "delivery": "reliable", "max_rate_hz": 10},
    {"topic": "/pose", "type": "geometry_msgs/msg/PoseStamped", "direction": "in",
     "max_rate_hz": 5, "max_message_bytes": 512},
    {"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist", "direction": "out",
     "delivery": "latest", "max_rate_hz": 20, "max_message_bytes": 256},
]


def _base(name: str, state: Path, port: int, key_env: str) -> dict:
    return {
        "bridge": {"name": name, "state_dir": str(state), "store_key_env": key_env},
        "transport": {"lan": {"listen_host": "127.0.0.1", "listen_port": port}},
        "peers": [],
        "topics": [],
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="quickstart", description=__doc__.splitlines()[0])
    parser.add_argument("--dir", required=True, help="directory to write the demo into")
    parser.add_argument("--port-a", type=int, default=47878)
    parser.add_argument("--port-b", type=int, default=47879)
    if argv is None:
        argv = sys.argv[1:]
    if "--ros-args" in argv:
        argv = argv[: argv.index("--ros-args")]
    args = parser.parse_args(argv)

    root = Path(os.path.expanduser(args.dir)).resolve()
    root.mkdir(parents=True, exist_ok=True)
    os.chmod(root, 0o700)
    keys = {"OPROS2_DEMO_KEY_A": secrets.token_hex(32), "OPROS2_DEMO_KEY_B": secrets.token_hex(32)}
    env_file = root / "env.sh"
    if env_file.exists():
        # Keep the keys of an earlier run, so the identities stay the same.
        for line in env_file.read_text().splitlines():
            if line.startswith("export OPROS2_DEMO_KEY_"):
                k, v = line[len("export "):].split("=", 1)
                keys[k] = v
    os.environ.update(keys)

    a = _base("robot_a", root / "state_a", args.port_a, "OPROS2_DEMO_KEY_A")
    b = _base("robot_b", root / "state_b", args.port_b, "OPROS2_DEMO_KEY_B")
    addr_a = asyncio.run(_address(parse_config(a)))
    addr_b = asyncio.run(_address(parse_config(b)))
    a["peers"] = [{"name": "robot_b", "address": addr_b}]
    b["peers"] = [{"name": "robot_a", "address": addr_a,
                   "endpoint": f"127.0.0.1:{args.port_a}", "namespace": "/robot_a"}]
    a["topics"] = ROBOT_A_TOPICS
    b["topics"] = ROBOT_B_TOPICS
    for name, data in (("robot_a.yaml", a), ("robot_b.yaml", b)):
        parse_config(data)
        (root / name).write_text(yaml.safe_dump(data, sort_keys=False))

    distro = os.environ.get("ROS_DISTRO", "")
    if distro in ("humble", "iron"):
        isolation = "export ROS_LOCALHOST_ONLY=1"
    else:
        isolation = "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
    lines = [f"export {k}={v}" for k, v in keys.items()] + [isolation]
    env_file.write_text("# Demo keys and settings. Keys seal the demo identities.\n" + "\n".join(lines) + "\n")
    os.chmod(env_file, 0o600)

    print(f"""Demo written to {root}
  robot_a  {addr_a}
  robot_b  {addr_b}

In each terminal: source ROS and this workspace, then: source {env_file}

  1. robot A (domain 11):  ROS_DOMAIN_ID=11 ros2 run offline_protocol_ros2 bridge --ros-args -p config_file:={root}/robot_a.yaml
  2. robot B (domain 22):  ROS_DOMAIN_ID=22 ros2 run offline_protocol_ros2 bridge --ros-args -p config_file:={root}/robot_b.yaml
  3. publish on A:         ROS_DOMAIN_ID=11 ros2 topic pub -r 1 /chatter std_msgs/msg/String "{{data: hello from A}}"
  4. listen on B:          ROS_DOMAIN_ID=22 ros2 topic echo /robot_a/chatter
  5. drive A from B:       ROS_DOMAIN_ID=22 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{{linear: {{x: 0.2}}}}"
                           ROS_DOMAIN_ID=11 ros2 topic echo /cmd_vel
  6. bridge status:        ROS_DOMAIN_ID=11 ros2 topic echo /offline_protocol_bridge/status --field data
""")
    return 0


if __name__ == "__main__":
    sys.exit(main())
