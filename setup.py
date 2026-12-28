# SPDX-License-Identifier: AGPL-3.0-only
from glob import glob

from setuptools import setup

package_name = "offline_protocol_ros2"

setup(
    name=package_name,
    version="0.1.2",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "LICENSE"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Offline Protocol",
    maintainer_email="legal@offlineprotocol.com",
    description="ROS 2 topic bridge over the Offline Protocol mesh",
    license="AGPL-3.0-only",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bridge = offline_protocol_ros2.bridge_node:main",
            "identity = offline_protocol_ros2.identity:main",
            "quickstart = offline_protocol_ros2.quickstart:main",
        ],
    },
)
