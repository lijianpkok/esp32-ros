#!/usr/bin/env bash
set -Eeuo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
source /opt/ros/noetic/setup.bash
cd "$project_dir/ros_ws"
find src -path '*/scripts/*.py' -exec chmod +x {} +
catkin_make "$@"
