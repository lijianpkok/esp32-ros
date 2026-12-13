#!/usr/bin/env bash
# Build and inspect only: no roscore, hardware launch or motion commands.
set -Eeuo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
out="$project_dir/outputs/verification/roscarapp-tspi-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$out"
exec > >(tee "$out/verify.log") 2>&1
set +u
source /opt/ros/noetic/setup.bash
set -u
test "$(rosversion -d)" = noetic
rospack find rosbridge_server
python3 "$project_dir/tools/build/check_structure.py"
cd "$project_dir/ros_ws"
find src -path '*/scripts/*.py' -exec chmod +x {} +
catkin_make -DCMAKE_BUILD_TYPE=Release -j2 -l2
set +u
source devel/setup.bash
set -u
export PYTHONDONTWRITEBYTECODE=1
python3 -m unittest discover -s "$project_dir/tests/ros" -p 'test_*.py' -v
roslaunch --dump-params robot_navigation app_base.launch > "$out/app-base-params.yaml"
roslaunch --dump-params robot_navigation mapping_core.launch > "$out/mapping-core-params.yaml"
roslaunch --dump-params robot_navigation nav_core.launch map_file:="$project_dir/maps/stage6-real-driven-map.yaml" > "$out/nav-core-params.yaml"
python3 "$project_dir/tests/check_app_launch.py" "$out"
g++ -std=c++11 -Wall -Wextra -I "$project_dir/ros_ws/src/manager_pkg/include" \
  "$project_dir/tests/test_map_name.cpp" -o "$out/test-map-name"
"$out/test-map-name"
echo "PASS_ROSCARAPP_NOETIC_BUILD_AND_OFFLINE_CHECKS"
echo "Evidence: $out"
echo "No hardware nodes started; T1-T8 remain separate supervised checks."
