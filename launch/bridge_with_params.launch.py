"""Starts one bridge node from a ROS parameter file.

    ros2 launch offline_protocol_ros2 bridge_with_params.launch.py \
        params_file:=/etc/offline-protocol-ros2/bridge_params.yaml

See config/bridge_params.yaml for the parameter file format.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", description="ROS 2 parameter file"),
            Node(
                package="offline_protocol_ros2",
                executable="bridge",
                name="offline_protocol_bridge",
                output="screen",
                emulate_tty=True,
                respawn=True,
                respawn_delay=2.0,
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
