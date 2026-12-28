# SPDX-License-Identifier: AGPL-3.0-only
"""Starts one bridge node from a ROS parameter file.

    ros2 launch offline_protocol_ros2 bridge_with_params.launch.py \
        params_file:=/etc/offline-protocol-ros2/bridge_params.yaml

See config/bridge_params.yaml for the parameter file format. As in
bridge.launch.py, the bridge configuration named in the parameter file is
checked before the node starts, and the node is respawned only after a
successful start (respawn:=false turns that off).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _preflight(context, *args, **kwargs):
    from offline_protocol_ros2.preflight import config_file_from_params, preflight

    params = LaunchConfiguration("params_file").perform(context)
    try:
        path = config_file_from_params(params)
        if not path:
            raise ValueError(f"{params} sets no config_file parameter")
        preflight(path)
    except (ValueError, RuntimeError) as exc:
        raise RuntimeError(f"offline_protocol_bridge: configuration error: {exc}") from None
    return []


def _node(respawn):
    return Node(
        package="offline_protocol_ros2",
        executable="bridge",
        name="offline_protocol_bridge",
        output="screen",
        emulate_tty=True,
        respawn=respawn,
        respawn_delay=2.0,
        parameters=[LaunchConfiguration("params_file")],
        condition=(IfCondition if respawn else UnlessCondition)(LaunchConfiguration("respawn")),
    )


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", description="ROS 2 parameter file"),
            DeclareLaunchArgument(
                "respawn", default_value="true", description="Restart the node if it exits"
            ),
            OpaqueFunction(function=_preflight),
            _node(True),
            _node(False),
        ]
    )
