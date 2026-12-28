# SPDX-License-Identifier: AGPL-3.0-only
"""Starts one bridge node.

    ros2 launch offline_protocol_ros2 bridge.launch.py config_file:=/etc/offline-protocol-ros2/robot1.yaml

The store key is read from the environment variable named in the config
(OFFLINE_PROTOCOL_STORE_KEY by default), so export it before launching.

The configuration, the message types and the store key are checked before
the node starts: a mistake there ends the launch with a message instead of
a respawn loop. After a successful start the node is respawned (2 s delay)
if it exits, unless respawn:=false.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _preflight(context, *args, **kwargs):
    from offline_protocol_ros2.preflight import preflight

    path = LaunchConfiguration("config_file").perform(context)
    try:
        preflight(path)
    except (ValueError, RuntimeError) as exc:
        raise RuntimeError(f"offline_protocol_bridge: configuration error: {exc}") from None
    return []


def _node(respawn):
    return Node(
        package="offline_protocol_ros2",
        executable="bridge",
        name=LaunchConfiguration("node_name"),
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        emulate_tty=True,
        respawn=respawn,
        respawn_delay=2.0,
        parameters=[
            {
                "config_file": LaunchConfiguration("config_file"),
                "log_level": LaunchConfiguration("log_level"),
            }
        ],
        condition=(IfCondition if respawn else UnlessCondition)(LaunchConfiguration("respawn")),
    )


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", description="Path to the bridge YAML"),
            DeclareLaunchArgument("node_name", default_value="offline_protocol_bridge"),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument(
                "respawn", default_value="true", description="Restart the node if it exits"
            ),
            OpaqueFunction(function=_preflight),
            _node(True),
            _node(False),
        ]
    )
