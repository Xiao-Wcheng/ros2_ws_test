#!/usr/bin/env bash
# Build in a disposable directory, with both hardware backends disabled.
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
tmp_base=$(cd -- "${TMPDIR:-/tmp}" && pwd -P)
tmp=$(mktemp -d "$tmp_base/g-robot-offline.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
export TMPDIR="$tmp" COLCON_LOG_PATH="$tmp/log" PIP_NO_INDEX=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$tmp/ros"
cd "$tmp"
bash "$root/tools/test_build_real.sh"
colcon build --base-paths "$root/src/system/robot_interfaces" \
  "$root/src/control/chassis_control" "$root/src/control/binding_control" "$root/src/control/arm_control" \
  --packages-select robot_interfaces chassis_control binding_control arm_control --parallel-workers 2 \
  --cmake-args -DCHASSIS_BUILD_S7=OFF -DARM_BUILD_SDK=OFF -DBUILD_TESTING=ON
source "$tmp/install/setup.bash"
for package in chassis_control binding_control arm_control; do
  ctest --test-dir "build/$package" --output-on-failure --no-tests=error
done

for module in tasks/rebar_coverage navigation/robot_navigation tasks/robot_executor \
    simulation/rebar_gazebo/scripts perception/robot_sensors/scripts system/robot_bringup/scripts; do
  export PYTHONPATH="$root/src/$module${PYTHONPATH:+:$PYTHONPATH}"
done
python3 -B - <<'PY'
from robot_interfaces.msg import BindingState, ChassisCommand
from robot_interfaces.srv import Bind
from rclpy.serialization import deserialize_message, serialize_message
from robot_executor.real_executor_node import RealExecutor

def round_trip(message):
    if deserialize_message(serialize_message(message), type(message)) != message:
        raise SystemExit(f"{type(message).__name__} serialization round trip failed")

for number in [0, 1, 2**64 - 1]:
    round_trip(ChassisCommand(cmd=12, value=1.0, request_id=number))
    round_trip(BindingState(phase=BindingState.BUSY, request_id=number, busy=True))
    round_trip(Bind.Request(session_id=number, request_id=number))
round_trip(Bind.Response(accepted=True, detail='trigger only'))
print('Chassis and binding interface serialization and executor imports passed')
PY
python3 -B -m pytest -p no:cacheprovider --basetemp="$tmp/pytest" -q --tb=short -rs "$root/src"

if command -v node >/dev/null && node -e 'process.exit(Number(process.versions.node.split(".")[0]) >= 18 ? 0 : 1)'; then
  (cd "$root/src/system/robot_hmi" && node --test test/*.test.cjs)
else
  echo 'SKIP Studio JavaScript tests (Node.js 18+ unavailable). Run node --test test/*.test.cjs in src/system/robot_hmi on a development host.'
fi
