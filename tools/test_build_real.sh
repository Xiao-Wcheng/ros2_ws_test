#!/usr/bin/env bash
# Exercise the CLI in a disposable fixture. No real ROS, installer or compiler.
set -euo pipefail
project="$(cd "$(dirname "$0")/.." && pwd)"
tmp_base=$(cd -- "${TMPDIR:-/tmp}" && pwd -P)
fixture=$(mktemp -d "$tmp_base/g-robot-build-check.XXXXXXXX")
trap 'rm -rf -- "$fixture"' EXIT
cd "$fixture"
mkdir -p usr/bin ros src/control/chassis_control src/system/robot_interfaces/{msg,srv}
touch src/control/chassis_control/CMakeLists.txt src/system/robot_interfaces/msg/ChassisCommand.msg
touch src/system/robot_interfaces/msg/BindingState.msg src/system/robot_interfaces/srv/Bind.srv
sed -e "s|^task_ros=.*|task_ros=$fixture/ros|" \
    -e "s|^task_usr=.*|task_usr=$fixture/usr|" "$project/build_real.sh" > build_real.sh
export PATH="$fixture/usr/bin:$PATH"
export TRACE="$fixture/calls"
for command in sudo apt-get curl wget cmake colcon c++ make; do
  cat > "usr/bin/$command" <<'MOCK'
#!/bin/bash
echo "${0##*/} $*" >> "$TRACE"
exit 90
MOCK
  chmod +x "usr/bin/$command"
done

expect_status() {
  local expected=$1 rc=0
  shift
  output="$(bash build_real.sh "$@" 2>&1)" || rc=$?
  if [[ $rc != "$expected" ]]; then
    printf 'Expected %s, got %s for %s\n%s\n' "$expected" "$rc" "$*" "$output" >&2
    exit 1
  fi
}
contains() { [[ $output == *"$1"* ]] || { echo "Missing $1 in $output" >&2; exit 1; }; }

expect_status 2 --check --install-deps
expect_status 2 --unexpected
expect_status 1 --check
for missing in snap7.h libsnap7.so python3 rclcpp slam_toolbox rcl_interfaces \
    arm_control binding_control rm_interface.h libapi_cpp.so joint_state_publisher_gui \
    display.launch.py assembly.rviz assembly_calibration.yaml arm_controllers.yaml \
    arm_home.py arm_home_core.py arm_feedback.py arm_feedback_core.py \
    arm_feedback.launch.py arm_control.launch.py trajectory_msgs builtin_interfaces; do
  contains "$missing"
done
expect_status 1 --chassis-only --check
contains snap7.h
[[ $output != *slam_toolbox* && $output != *YDLidar* && $output != *arm_sdk* && $output != *binding_control* ]]
[[ $output != *joint_state_publisher_gui* && $output != *robot_description* &&
   $output != *robot_bringup* && $output != *trajectory_msgs* && $output != *builtin_interfaces* ]]
[[ ! -e build && ! -e install && ! -e "$TRACE" ]]

# Synthetic Humble installation with only chassis_control prerequisites.
mkdir -p usr/include usr/local/include usr/lib/aarch64-linux-gnu
touch usr/local/include/snap7.h usr/lib/aarch64-linux-gnu/libsnap7.so
for package in ament_cmake rclcpp std_msgs std_srvs launch launch_ros \
    rosidl_default_generators rosidl_default_runtime ament_index_python; do
  mkdir -p "ros/share/$package"
  touch "ros/share/$package/package.xml"
done
echo 'echo sourced >> "$TRACE"' > ros/setup.bash
printf '#!/bin/bash\nexit 0\n' > usr/bin/python3
chmod +x usr/bin/python3
mv src/system/robot_interfaces/msg/ChassisCommand.msg hidden.msg
expect_status 1 --check --chassis-only
contains ChassisCommand.msg
mv hidden.msg src/system/robot_interfaces/msg/ChassisCommand.msg
for interface in msg/BindingState.msg srv/Bind.srv; do
  mv "src/system/robot_interfaces/$interface" hidden.interface
  expect_status 1 --check --chassis-only
  contains "${interface##*/}"
  mv hidden.interface "src/system/robot_interfaces/$interface"
done
CONDA_PREFIX=/dummy expect_status 0 --check --chassis-only
contains Conda
expect_status 1 --check
contains slam_toolbox
[[ ! -e "$TRACE" && ! -e build && ! -e install ]]

# The local SDK takes precedence even when only one of its files is present.
sdk=third_party/snap7
mkdir -p "$sdk/release/wrappers/c-cpp" "$sdk/build/bin/linux"
touch "$sdk/release/wrappers/c-cpp/snap7.h"
expect_status 1 --check --s7-only
contains "$sdk/build/bin/linux/libsnap7.so"
touch "$sdk/build/bin/linux/libsnap7.so"
expect_status 0 --check --s7-only
contains "$sdk"
mv "$sdk/release/wrappers/c-cpp/snap7.h" "$sdk/release/wrappers/c-cpp/snap7.hidden"
expect_status 1 --check --chassis-only
contains "$sdk/release/wrappers/c-cpp/snap7.h"
mv "$sdk/release/wrappers/c-cpp/snap7.hidden" "$sdk/release/wrappers/c-cpp/snap7.h"
expect_status 0 --check --chassis-only
[[ ! -e "$TRACE" && ! -e build && ! -e install ]]

# Full build adds both controllers, the vendor SDK, and extra ROS packages.
for package in rcl_interfaces rclpy rmw sensor_msgs geometry_msgs nav_msgs builtin_interfaces trajectory_msgs \
    tf2 tf2_ros tf2_ros_py tf2_geometry_msgs eigen3_cmake_module slam_toolbox rviz2 xacro \
    robot_state_publisher joint_state_publisher; do
  mkdir -p "ros/share/$package"
  touch "ros/share/$package/package.xml"
done
mkdir -p usr/include/eigen3/Eigen third_party/YDLidar-SDK
touch usr/include/eigen3/Eigen/Core third_party/YDLidar-SDK/CMakeLists.txt
mkdir -p src/control/{arm_control,binding_control}/{launch,config}
touch src/control/{arm_control,binding_control}/CMakeLists.txt \
  src/control/arm_control/{launch/arm.launch.py,config/arm.yaml} \
  src/control/binding_control/{launch/binding_mock.launch.py,config/binding.yaml}
arm=third_party/arm_sdk
mkdir -p "$arm/include" "$arm/lib/linux_x86_64"
touch "$arm/LICENSE" "$arm/include"/{rm_interface,rm_define,rm_interface_global,rm_version}.h
expect_status 1 --check
contains "$arm/lib/linux_x86_64/libapi_cpp.so"
touch "$arm/lib/linux_x86_64/libapi_cpp.so"
# Preview resources are part of the full workspace. A desktop session is
# never required to build, and the chassis-only profile needs no GUI package.
model=src/system/robot_description
bringup=src/system/robot_bringup
mkdir -p "$bringup"/{launch,config,scripts}
touch "$bringup"/scripts/{arm_feedback,arm_feedback_core,arm_home,arm_home_core}.py \
      "$bringup"/launch/{real_robot,arm_feedback,arm_control}.launch.py "$bringup/config/real_robot.yaml"
mkdir -p "$model"/{launch,config,urdf}
touch "$model"/{launch/display.launch.py,config/assembly.rviz,config/assembly_calibration.yaml} \
      "$model"/{config/arm_home.yaml,config/arm_controllers.yaml,urdf/robot.urdf.xacro}
expect_status 1 --check
contains joint_state_publisher_gui
expect_status 0 --check --s7-only
mkdir -p ros/share/joint_state_publisher_gui
touch ros/share/joint_state_publisher_gui/package.xml
for resource in "$model"/{launch/display.launch.py,config/assembly.rviz,config/assembly_calibration.yaml} \
    "$model"/config/{arm_home,arm_controllers}.yaml \
    "$bringup"/scripts/{arm_feedback,arm_feedback_core,arm_home,arm_home_core}.py \
    "$bringup"/launch/{real_robot,arm_feedback,arm_control}.launch.py "$bringup/config/real_robot.yaml"; do
  mv "$resource" hidden.resource
  expect_status 1 --check
  contains "$resource"
  mv hidden.resource "$resource"
done
for package in trajectory_msgs builtin_interfaces; do
  mv "ros/share/$package/package.xml" hidden.package
  expect_status 1 --check
  contains "$package"
  mv hidden.package "ros/share/$package/package.xml"
done
expect_status 0 --check
mv "$arm/include/rm_define.h" hidden.h
expect_status 1 --check
contains rm_define.h
mv hidden.h "$arm/include/rm_define.h"
[[ ! -e "$TRACE" && ! -e build && ! -e install ]]

# Only mocks run below, even on systems where the real tools are installed.
cat > usr/bin/c++ <<'MOCK'
#!/bin/bash
echo "$*" >> "$TRACE"
cat >/dev/null
MOCK
cat > usr/bin/colcon <<'MOCK'
#!/bin/bash
echo "$*" >> "$TRACE"
mkdir -p install/chassis_control/lib/chassis_control
for entry in s7_plc_bridge plc_scanner; do
  cp usr/bin/python3 "install/chassis_control/lib/chassis_control/$entry"
done
touch install/setup.bash
MOCK
expect_status 0 --s7-only
output="$(cat "$TRACE")"
contains "-I$fixture/$sdk/release/wrappers/c-cpp"
contains "-L$fixture/$sdk/build/bin/linux"
contains '-USNAP7_INCLUDE_DIR -USNAP7_LIBRARY'
contains '-DCHASSIS_WITH_BINDING=OFF'
: > "$TRACE"
expect_status 0 --chassis-only
output="$(cat "$TRACE")"
contains '--base-paths src/system/robot_interfaces src/control/chassis_control'
contains '--packages-select robot_interfaces chassis_control'
contains '-UCHASSIS_BUILD_S7'
contains '-DCHASSIS_WITH_BINDING=OFF'
[[ $output != *ydlidar* && $output != *robot_navigation* && $output != *arm_control* && $output != *binding_control* ]]
cat > usr/bin/cmake <<'MOCK'
#!/bin/bash
echo "$*" >> "$TRACE"
MOCK
: > "$TRACE"
expect_status 0
output="$(cat "$TRACE")"
contains 'third_party/YDLidar-SDK'
contains '--packages-select robot_interfaces chassis_control robot_sensors robot_description robot_navigation robot_executor rebar_coverage rebar_gazebo robot_bringup ydlidar_ros2_driver rf2o_laser_odometry arm_control binding_control'
contains '-UCHASSIS_BUILD_S7'
contains '-UCHASSIS_WITH_BINDING'
contains '-UARM_BUILD_SDK'
[[ $output != *sudo* && $output != *apt-get* ]]
echo 'All offline build-script tests passed.'
