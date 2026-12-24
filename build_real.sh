#!/usr/bin/env bash
# Ubuntu 22.04 / ROS 2 Humble.
set -euo pipefail

usage() {
  echo "用法：bash build_real.sh [--s7-only | --chassis-only] [--check | --install-deps]"
  echo "  默认仅构建真机工作区，不下载依赖、不启动节点。"
  echo "  --chassis-only      构建消息接口、S7 通信桥和诊断工具。--s7-only 是同义选项。"
  echo "  --check          只读检查本机依赖，不编译、不联网、不调用 sudo。"
  echo "  --install-deps   先用 sudo 和 apt 安装常用依赖，再构建。Snap7 优先使用项目内的副本。"
}

task_install_deps=false
task_check=false
task_chassis_only=false
for arg in "$@"; do
  case "$arg" in
    --install-deps) task_install_deps=true ;;
    --check) task_check=true ;;
    --chassis-only|--s7-only) task_chassis_only=true ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知选项 $arg" >&2; usage >&2; exit 2 ;;
  esac
done
if $task_check && $task_install_deps; then
  echo "--check 与 --install-deps 不能同时使用。" >&2
  exit 2
fi

task_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
task_ros=/opt/ros/humble
task_usr=/usr
cd -- "$task_ws"

# Mirror the two dependency sets in both the offline check and optional apt step.
ros_packages=(ament_cmake ament_index_python rclcpp std_msgs std_srvs launch launch_ros
              rosidl_default_generators rosidl_default_runtime)
system_packages=(build-essential cmake python3-colcon-common-extensions
                 python3-setuptools python3-yaml)
if ! $task_chassis_only; then
  ros_packages+=(rclpy rcl_interfaces rmw sensor_msgs geometry_msgs nav_msgs builtin_interfaces trajectory_msgs
                 tf2 tf2_ros tf2_ros_py tf2_geometry_msgs eigen3_cmake_module slam_toolbox rviz2
                 xacro robot_state_publisher joint_state_publisher joint_state_publisher_gui)
  system_packages+=(libeigen3-dev python3-opencv python3-numpy python3-pil)
fi

missing=0
report_missing() {
  echo "[缺少] $1"
  missing=$((missing + 1))
}
require_file() {
  local label=$1 path
  shift
  for path in "$@"; do
    [[ -f "$path" && -r "$path" ]] && return 0
  done
  report_missing "$label"
}

# Select the header and library as a pair. A partial checkout should never
# silently combine a local header with a different system library.
snap7_root="$task_ws/third_party/snap7"
snap7_include="$snap7_root/release/wrappers/c-cpp"
snap7_library="$snap7_root/build/bin/linux/libsnap7.so"
check_snap7() {
  if [[ -d "$snap7_root" ]]; then
    echo "Snap7 使用项目目录 $snap7_root"
    require_file "$snap7_include/snap7.h" "$snap7_include/snap7.h"
    require_file "${snap7_library}（可用 make -C third_party/snap7/build/linux all 生成）" "$snap7_library"
  else
    require_file "Snap7 头文件 snap7.h" "$task_usr/local/include/snap7.h" "$task_usr/include/snap7.h"
    require_file "Snap7 开发库 libsnap7.so" "$task_usr/local/lib/libsnap7.so" "$task_usr/lib/libsnap7.so" "$task_usr/lib"/*-linux-gnu/libsnap7.so
  fi
}

check_controller_files() {
  local path
  # Both build profiles generate the complete robot_interfaces package.
  for path in src/system/robot_interfaces/{msg/ChassisCommand.msg,msg/BindingState.msg,srv/Bind.srv} \
      src/control/chassis_control/CMakeLists.txt; do
    require_file "$path" "$path"
  done
  if ! $task_chassis_only; then
    for path in src/control/arm_control/{CMakeLists.txt,config/arm.yaml,launch/arm.launch.py} \
        src/control/binding_control/{CMakeLists.txt,config/binding.yaml,launch/binding_mock.launch.py} \
        src/system/robot_description/{launch/display.launch.py,urdf/robot.urdf.xacro} \
        src/system/robot_description/config/{arm_home.yaml,arm_controllers.yaml,assembly.rviz,assembly_calibration.yaml} \
        src/system/robot_bringup/scripts/{arm_home,arm_home_core,arm_feedback,arm_feedback_core}.py \
        src/system/robot_bringup/launch/{real_robot,arm_feedback,arm_control}.launch.py \
        src/system/robot_bringup/config/real_robot.yaml \
        third_party/arm_sdk/include/{rm_interface,rm_define,rm_interface_global,rm_version}.h \
        third_party/arm_sdk/{LICENSE,lib/linux_x86_64/libapi_cpp.so}; do
      require_file "$path" "$path"
    done
  fi
}

check_environment() {
  local package tool
  local include="$task_usr/include" python="$task_usr/bin/python3"
  if $task_chassis_only; then
    echo "只读检查 S7 通信与诊断工具依赖"
  else
    echo "只读检查真机工作区依赖（不含完整 Gazebo 仿真环境）"
  fi
  for tool in cmake colcon c++ make python3; do
    command -v "$tool" >/dev/null || report_missing "命令 $tool"
  done
  if [[ ! -x "$python" ]]; then
    report_missing "系统 Python 3（${python}）"
  else
    "$python" -IB -c 'import sys; sys.exit(sys.version_info[:2] != (3, 10))' ||
      report_missing "Ubuntu 22.04 / ROS 2 Humble 对应的系统 Python 3.10"
    local modules=(yaml setuptools)
    if ! $task_chassis_only; then
      modules+=(cv2 numpy PIL)
    fi
    for package in "${modules[@]}"; do
      "$python" -IB -c 'import importlib.util, sys; sys.exit(importlib.util.find_spec(sys.argv[1]) is None)' "$package" ||
        case "$package" in
          cv2) report_missing "系统 Python 模块 cv2（python3-opencv）" ;;
          PIL) report_missing "系统 Python 模块 PIL（python3-pil）" ;;
          *) report_missing "系统 Python 模块 ${package}（python3-${package}）" ;;
        esac
    done
  fi
  if [[ -n "${CONDA_PREFIX:-}" || -n "${VIRTUAL_ENV:-}" || ! "$(command -v python3 || true)" -ef "$python" ]]; then
    echo "[提示] Conda、虚拟环境或自定义 Python 路径可能干扰 ROS。建议用系统 Python 3.10 的干净终端。"
  fi
  check_snap7
  check_controller_files
  if ! $task_chassis_only; then
    require_file "Eigen3（libeigen3-dev）" "$include/eigen3/Eigen/Core"
    require_file "仓库内 YDLidar-SDK 源码" third_party/YDLidar-SDK/CMakeLists.txt
  fi
  require_file "ROS 2 Humble 初始化脚本 $task_ros/setup.bash" "$task_ros/setup.bash"
  for package in "${ros_packages[@]}"; do
    require_file "ROS 包 ${package}（ros-humble-${package//_/-}）" "$task_ros/share/$package/package.xml"
  done
  echo "共缺少 $missing 项。仅检查项目文件、系统路径、命令和 Python，未验证链接、设备或通信。"
  [[ $missing -eq 0 ]]
}

if $task_check; then
  check_environment
  exit 0
fi
if [[ ! -f "$task_ros/setup.bash" ]]; then
  echo 'ROS 2 Humble is missing. Run this script on the Ubuntu ROS computer.' >&2
  exit 1
fi
# Start from a fresh terminal without sourcing another workspace.
set +u
source "$task_ros/setup.bash"
# The camera overlay is runtime-only. setup.bash loads it for ROS clients.
set -u

if $task_install_deps; then
  for package in "${ros_packages[@]}"; do
    system_packages+=("ros-humble-${package//_/-}")
  done
  sudo apt-get update
  sudo apt-get install -y "${system_packages[@]}"
fi

for task_command in cmake colcon c++ python3; do
  if ! command -v "$task_command" >/dev/null 2>&1; then
    echo "Missing $task_command. Run: bash build_real.sh --install-deps" >&2
    exit 1
  fi
done

# Link only. Never run the probe or contact a PLC.
check_snap7
check_controller_files
(( missing == 0 )) || exit 1
snap7_flags=(-I/usr/local/include -L/usr/local/lib)
if [[ -d "$snap7_root" ]]; then
  snap7_flags=("-I$snap7_include" "-L${snap7_library%/*}")
fi
mkdir -p build
task_snap7_probe="$task_ws/build/.snap7_link_check"
if ! printf '#include <snap7.h>\nint main() { return Cli_Create() == 0; }\n' |
    c++ "${snap7_flags[@]}" -x c++ - -lsnap7 -o "$task_snap7_probe"; then
  echo 'Snap7 链接失败，请核对头文件、动态库架构和编译器输出。' >&2
  exit 1
fi
rm -f -- "$task_snap7_probe"

if $task_chassis_only; then
  # Restrict discovery, too. Other ROS packages and the SDK may be absent.
  task_selection=(--base-paths src/system/robot_interfaces src/control/chassis_control
                  --packages-select robot_interfaces chassis_control)
  task_controls=(-DCHASSIS_WITH_BINDING=OFF)
else
  task_sdk_prefix="$task_ws/build/ydlidar_sdk_install"
  cmake -S third_party/YDLidar-SDK -B build/ydlidar_sdk \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$task_sdk_prefix" \
    -DBUILD_EXAMPLES=OFF -DBUILD_TEST=OFF -DBUILD_SHARED_LIBS=OFF \
    -DCMAKE_DISABLE_FIND_PACKAGE_SWIG=TRUE -DSWIG_FOUND=FALSE
  cmake --build build/ydlidar_sdk --parallel 2
  cmake --install build/ydlidar_sdk
  export CMAKE_PREFIX_PATH="$task_sdk_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"

  # Install the simulation resources too. No simulator or device is started.
  task_selection=(--base-paths src --packages-select robot_interfaces chassis_control
                  robot_sensors robot_description robot_navigation robot_executor
                  rebar_coverage rebar_gazebo robot_bringup ydlidar_ros2_driver rf2o_laser_odometry
                  arm_control binding_control)
  # Restore the control packages' defaults (ON) after a mock or chassis-only
  # build. Cache removal does not inject unused definitions into unrelated packages.
  task_controls=(-UCHASSIS_WITH_BINDING -UARM_BUILD_SDK)
fi

# Clear cached paths so a previous system SDK cannot override the local pair.
colcon build --symlink-install "${task_selection[@]}" \
  --parallel-workers 2 --cmake-force-configure \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
    -USNAP7_INCLUDE_DIR -USNAP7_LIBRARY \
    -UCHASSIS_BUILD_S7 "${task_controls[@]}"

if $task_chassis_only; then
  for entry in s7_plc_bridge plc_scanner; do
    if [[ ! -x "install/chassis_control/lib/chassis_control/$entry" ]]; then
      echo "缺少 chassis_control 可执行文件 $entry" >&2
      exit 1
    fi
  done
  echo "chassis_control 已构建，未启动节点。环境脚本为 $task_ws/install/setup.bash"
  exit 0
fi

# Check installed entry points without starting any node or connecting to PLC.
set +u
source "$task_ws/install/setup.bash"
set -u
python3 -B - <<'PY'
import os
from pathlib import Path
import runpy
import sys
from xml.etree import ElementTree as ET
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from robot_interfaces.msg import BindingState
from robot_interfaces.srv import Bind

for package, option in (
    ('arm_control', 'ARM_BUILD_SDK'),
    ('chassis_control', 'CHASSIS_BUILD_S7'),
    ('chassis_control', 'CHASSIS_WITH_BINDING'),
):
    lines = (Path('build') / package / 'CMakeCache.txt').read_text().splitlines()
    if f'{option}:BOOL=ON' not in lines:
        raise SystemExit(f'{package} did not enable {option}')

entries = {
    'tf2_ros': ('static_transform_publisher',),
    'ydlidar_ros2_driver': ('ydlidar_ros2_driver_node',),
    'robot_sensors': ('lidar_self_filter.py', 'lidar_self_filter_core.py'),
    'rebar_gazebo': ('gazebo_motion_bridge.py', 'generate_rebar_grid.py'),
    'robot_bringup': ('arm_home.py', 'arm_feedback.py'),
    'rf2o_laser_odometry': ('rf2o_laser_odometry_node',),
    'slam_toolbox': ('sync_slam_toolbox_node',),
    'robot_state_publisher': ('robot_state_publisher',),
    'joint_state_publisher': ('joint_state_publisher',),
    'joint_state_publisher_gui': ('joint_state_publisher_gui',),
    'chassis_control': ('s7_plc_bridge', 'plc_scanner'),
    'arm_control': ('arm_driver',),
    'binding_control': ('binding_mock',),
    'robot_navigation': ('detour_manager',),
    'robot_executor': ('execute_real',),
    'rviz2': ('rviz2',),
}
for package, programs in entries.items():
    directory = Path(get_package_prefix(package)) / 'lib' / package
    for program in programs:
        path = directory / program
        if not path.is_file() or not os.access(path, os.X_OK):
            raise SystemExit(f'Missing or non-executable installed program: {path}')
sdk = Path(get_package_prefix('arm_control')) / 'lib/arm_control/sdk/libapi_cpp.so'
if not sdk.is_file():
    raise SystemExit(f'Missing installed RealMan SDK: {sdk}')
for package, resources in {
    'arm_control': ('launch/arm.launch.py', 'config/arm.yaml'),
    'binding_control': ('launch/binding_mock.launch.py', 'config/binding.yaml'),
    'robot_bringup': ('launch/real_robot.launch.py', 'launch/arm_feedback.launch.py',
                      'launch/arm_control.launch.py', 'config/real_robot.yaml', 'rviz/real_robot.rviz'),
    'robot_navigation': ('config/slam_mapping.yaml', 'config/robot_navigation.yaml'),
    'robot_description': ('urdf/robot.urdf.xacro', 'config/arm_home.yaml', 'launch/display.launch.py',
                          'config/arm_controllers.yaml', 'config/assembly.rviz', 'config/assembly_calibration.yaml'),
}.items():
    share = Path(get_package_prefix(package)) / 'share' / package
    for resource in resources:
        if not (share / resource).is_file():
            raise SystemExit(f'Missing installed resource: {share / resource}')
for package, scripts in {
    'robot_sensors': ('lidar_self_filter.py',),
    'robot_bringup': ('arm_home.py', 'arm_feedback.py'),
}.items():
    directory = Path(get_package_prefix(package)) / 'lib' / package
    sys.path.insert(0, str(directory))
    for script in scripts:
        runpy.run_path(str(directory / script), run_name='_installation_check')
    sys.path.pop(0)

# Expand both display branches from the install tree without constructing nodes.
bringup = Path(get_package_share_directory('robot_bringup'))
model = Path(get_package_share_directory('robot_description'))
mount = yaml.safe_load((bringup / 'config/real_robot.yaml').read_text())['real_executor']['ros__parameters']
launch = runpy.run_path(str(bringup / 'launch/real_robot.launch.py'))
for mode in ('home', 'hardware'):
    xml, _ = launch['display_description'](mount, arm_display=mode)
    for mesh in ET.fromstring(xml).iter('mesh'):
        uri = mesh.attrib['filename']
        prefix = 'package://robot_description/'
        if not uri.startswith(prefix) or not (model / uri[len(prefix):]).is_file():
            raise SystemExit(f'Missing installed {mode} mesh: {uri}')
from robot_executor.real_executor_node import RealExecutor
print('Verified installed programs, imports and both display models. No nodes started.')
PY

echo "Build complete. In the test terminal: source '$task_ws/setup.bash'"
