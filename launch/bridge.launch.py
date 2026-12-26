"""Starts one bridge node.

    ros2 launch offline_protocol_ros2 bridge.launch.py config_file:=/etc/offline-protocol-ros2/robot1.yaml

The store key is read from the environment variable named in the config
(OFFLINE_PROTOCOL_STORE_KEY by default), so export it before launching.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", description="Path to the bridge YAML"),
            DeclareLaunchArgument("node_name", default_value="offline_protocol_bridge"),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("log_level", default_value="info"),
            Node(
                package="offline_protocol_ros2",
                executable="bridge",
                name=LaunchConfiguration("node_name"),
                namespace=LaunchConfiguration("namespace"),
                output="screen",
                emulate_tty=True,
                respawn=True,
                respawn_delay=2.0,
                parameters=[
                    {
                        "config_file": LaunchConfiguration("config_file"),
                        "log_level": LaunchConfiguration("log_level"),
                    }
                ],
            ),
        ]
    )
