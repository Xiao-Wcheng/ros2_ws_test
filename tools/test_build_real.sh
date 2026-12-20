#!/usr/bin/env bash
# Exercise the CLI in a disposable fixture. No real ROS, installer or compiler.
set -euo pipefail
project="$(cd "$(dirname "$0")/.." && pwd)"
fixture="$(mktemp -d)"
trap 'rm -rf -- "$fixture"' EXIT
cd "$fixture"
mkdir -p usr/bin ros src/cart_control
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
for missing in snap7.h libsnap7.so python3 rclcpp slam_toolbox; do
  contains "$missing"
done
expect_status 1 --cart-only --check
contains snap7.h
[[ $output != *slam_toolbox* && $output != *YDLidar* ]]
[[ ! -e build && ! -e install && ! -e "$TRACE" ]]

# Synthetic Humble installation with only cart_control prerequisites.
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
CONDA_PREFIX=/dummy expect_status 0 --check --cart-only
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
expect_status 1 --check --cart-only
contains "$sdk/release/wrappers/c-cpp/snap7.h"
mv "$sdk/release/wrappers/c-cpp/snap7.hidden" "$sdk/release/wrappers/c-cpp/snap7.h"
expect_status 0 --check --cart-only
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
mkdir -p install/cart_control/lib/cart_control
for entry in s7_plc_bridge plc_scanner; do
  cp usr/bin/python3 "install/cart_control/lib/cart_control/$entry"
done
touch install/setup.bash
MOCK
expect_status 0 --s7-only
output="$(cat "$TRACE")"
contains "-I$fixture/$sdk/release/wrappers/c-cpp"
contains "-L$fixture/$sdk/build/bin/linux"
contains '-USNAP7_INCLUDE_DIR -USNAP7_LIBRARY'
: > "$TRACE"
expect_status 0 --cart-only
output="$(cat "$TRACE")"
contains '--packages-select cart_control'
contains '-DCART_BUILD_S7=ON'
[[ $output != *ydlidar* && $output != *rebar_navigation* ]]
cat > usr/bin/cmake <<'MOCK'
#!/bin/bash
echo "$*" >> "$TRACE"
MOCK
: > "$TRACE"
expect_status 0
output="$(cat "$TRACE")"
contains 'third_party/YDLidar-SDK'
contains '--packages-select cart_control description bringup rebar_coverage rebar_navigation gazebo ydlidar_ros2_driver rf2o_laser_odometry'
contains '-DCART_BUILD_S7=ON'
[[ $output != *sudo* && $output != *apt-get* ]]
echo 'All offline build-script tests passed.'
