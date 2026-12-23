#!/usr/bin/env bash
# Read-only monitor for an already configured G-Robot ROS domain.
set -e
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
ws="$(cd -- "$here/../../.." && pwd -P)"
if [[ -f "$ws/setup.bash" && -d "$ws/src/system/robot_description" ]]; then
  source "$ws/setup.bash"
elif [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
else
  echo "未找到 ROS 2 Humble。离线仿真可直接打开 ui/index.html。" >&2
  exit 1
fi
cd "$here"
exec /usr/bin/python3 -B studio_bridge.py "$@"
