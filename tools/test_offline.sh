#!/usr/bin/env bash
# Build in a disposable directory. Run no robot node, scanner, package manager or PLC client.
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
tmp=$(mktemp -d "${TMPDIR:-/tmp}/ros2-cart-test.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
export PIP_NO_INDEX=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$tmp/ros"
cd "$tmp"
bash "$root/tools/test_build_real.sh"
colcon build --base-paths "$root/src/cart_control" --packages-select cart_control \
  --cmake-args -DCART_BUILD_S7=OFF -DBUILD_TESTING=ON
source "$tmp/install/setup.bash"
ctest --test-dir build/cart_control --output-on-failure

export PYTHONPATH="$root/src/rebar_coverage:$root/src/rebar_navigation:$root/src/gazebo/scripts:$root/src/bringup/scripts:${PYTHONPATH:-}"
python3 -B - <<'PY'
from cart_control.msg import CartCommand
from rclpy.serialization import deserialize_message, serialize_message
from rebar_navigation.real_executor_node import RealExecutor

for number in [0, 1, 2**64 - 1]:
    message = CartCommand(cmd=12, value=1.0, request_id=number)
    if deserialize_message(serialize_message(message), CartCommand) != message:
        raise SystemExit("CartCommand serialization round trip failed")
print('CartCommand serialization and executor imports passed')
PY
python3 -B -m pytest -p no:cacheprovider -q --tb=short -rs "$root/src"
