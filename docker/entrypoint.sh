#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-only
set -e
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /ws/install/setup.bash
exec "$@"
