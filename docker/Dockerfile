# SPDX-License-Identifier: AGPL-3.0-only
# The bridge in a container, on the official ROS 2 image.
#
#   docker build -f docker/Dockerfile --build-arg ROS_DISTRO=jazzy -t offline-protocol-ros2:jazzy .
#
# CI builds this image for Humble and Jazzy on x86_64 and arm64 and runs the
# whole test suite inside it.
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

ARG ROS_DISTRO
ARG SDK_VERSION=0.36.0
ENV ROS_DISTRO=${ROS_DISTRO} \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_NO_CACHE_DIR=1 \
    PYTHONUNBUFFERED=1

RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-pip python3-pytest python3-yaml \
 && rm -rf /var/lib/apt/lists/*

# The Offline Protocol SDK has no rosdep key; it comes from PyPI.
RUN pip3 install "offline-protocol-sdk==${SDK_VERSION}" \
 && python3 -c "import offline_protocol_sdk, importlib.metadata as m; print('offline-protocol-sdk', m.version('offline-protocol-sdk'))"

WORKDIR /ws
COPY . /ws/src/offline_protocol_ros2
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && colcon build --packages-select offline_protocol_ros2 \
 && rm -rf build log

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "offline_protocol_ros2", "bridge.launch.py", "config_file:=/config/bridge.yaml"]
