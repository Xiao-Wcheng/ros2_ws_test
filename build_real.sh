#!/usr/bin/env bash
# Ubuntu 22.04 / ROS 2 Humble. Builds the existing packages plus lidar/odometry.
set -euo pipefail

task_install_deps=false
case "${1:-}" in
  --install-deps) task_install_deps=true ;;
  '') ;;
  -h|--help)
    echo 'Usage: bash build_real.sh [--install-deps]'
    echo 'Use --install-deps once if ROS/system dependencies are missing.'
    exit 0 ;;
  *) echo "Unknown argument: $1" >&2; exit 2 ;;
esac
if [[ $# -gt 1 ]]; then
  echo 'Usage: bash build_real.sh [--install-deps]' >&2
  exit 2
fi

task_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo 'ROS 2 Humble is missing. Run this script on the Ubuntu ROS computer.' >&2
  exit 1
fi
# Start from a fresh terminal, without sourcing the old 1008 workspace.
set +u
source /opt/ros/humble/setup.bash
set -u
cd -- "$task_ws"

if $task_install_deps; then
  sudo apt-get update
  sudo apt-get install -y \
    build-essential cmake libncurses-dev libeigen3-dev libboost-dev \
    python3-colcon-common-extensions python3-setuptools python3-yaml \
    ros-humble-ament-cmake ros-humble-ament-index-python \
    ros-humble-rclcpp ros-humble-rclpy ros-humble-rmw \
    ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime \
    ros-humble-launch ros-humble-launch-ros \
    ros-humble-std-msgs ros-humble-std-srvs ros-humble-sensor-msgs \
    ros-humble-geometry-msgs ros-humble-nav-msgs ros-humble-visualization-msgs \
    ros-humble-tf2 ros-humble-tf2-ros ros-humble-tf2-geometry-msgs \
    ros-humble-eigen3-cmake-module ros-humble-slam-toolbox ros-humble-rviz2 \
    ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joint-state-publisher
fi

for task_command in cmake colcon c++ python3; do
  if ! command -v "$task_command" >/dev/null 2>&1; then
    echo "Missing $task_command. Run: bash build_real.sh --install-deps" >&2
    exit 1
  fi
done

# Reuse the Snap7 installation that already runs cart_control. Check linkage
# only: this program is never executed and never connects to the PLC.
mkdir -p build
task_snap7_probe="$task_ws/build/.snap7_link_check"
if ! printf '#include <snap7.h>\nint main() { return Cli_Create() == 0; }\n' |
    c++ -x c++ - -L/usr/local/lib -lsnap7 -o "$task_snap7_probe"; then
  echo 'Snap7 development files are missing: snap7.h and libsnap7.so.' >&2
  echo 'Reuse the existing cart_control Snap7 installation on this Ubuntu computer.' >&2
  echo 'Common locations: /usr/local/include/snap7.h and /usr/local/lib/libsnap7.so.' >&2
  exit 1
fi
rm -f -- "$task_snap7_probe"

task_sdk_prefix="$task_ws/build/ydlidar_sdk_install"
cmake -S third_party/YDLidar-SDK -B build/ydlidar_sdk \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$task_sdk_prefix" \
  -DBUILD_EXAMPLES=OFF -DBUILD_TEST=OFF -DBUILD_SHARED_LIBS=OFF \
  -DCMAKE_DISABLE_FIND_PACKAGE_SWIG=TRUE -DSWIG_FOUND=FALSE
cmake --build build/ydlidar_sdk --parallel 2
cmake --install build/ydlidar_sdk
export CMAKE_PREFIX_PATH="$task_sdk_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"

# The package named gazebo also holds the existing scan-filter scripts.
# Its CMake needs only ament_cmake; this neither builds nor starts Gazebo.
colcon build --symlink-install --packages-select \
  cart_control description bringup rebar_coverage rebar_navigation gazebo \
  ydlidar_ros2_driver rf2o_laser_odometry \
  --parallel-workers 2 --cmake-force-configure \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

# Check installed entry points without starting any node or connecting to PLC.
set +u
source "$task_ws/install/setup.bash"
set -u
python3 - <<'PY'
import os
from pathlib import Path
import runpy
import sys
from ament_index_python.packages import get_package_prefix

entries = {
    'tf2_ros': ('static_transform_publisher',),
    'ydlidar_ros2_driver': ('ydlidar_ros2_driver_node',),
    'gazebo': ('lidar_self_filter.py', 'gazebo_motion_bridge.py', 'generate_rebar_grid.py'),
    'bringup': ('arm_home.py',),
    'rf2o_laser_odometry': ('rf2o_laser_odometry_node',),
    'slam_toolbox': ('sync_slam_toolbox_node',),
    'robot_state_publisher': ('robot_state_publisher',),
    'joint_state_publisher': ('joint_state_publisher',),
    'cart_control': ('s7_plc_bridge',),
    'rebar_navigation': ('execute_real',),
    'rviz2': ('rviz2',),
}
for package, programs in entries.items():
    directory = Path(get_package_prefix(package)) / 'lib' / package
    for program in programs:
        path = directory / program
        if not path.is_file() or not os.access(path, os.X_OK):
            raise SystemExit(f'Missing or non-executable installed program: {path}')
directory = Path(get_package_prefix('gazebo')) / 'lib' / 'gazebo'
sys.path.insert(0, str(directory))
runpy.run_path(str(directory / 'lidar_self_filter.py'), run_name='_installation_check')
from rebar_navigation.real_executor_node import RealExecutor
print('Installed real-robot executables and Python imports verified; no nodes started.')
PY

echo "Build complete. In the test terminal: source '$task_ws/install/setup.bash'"
