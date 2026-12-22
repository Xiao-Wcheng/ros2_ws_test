"""Cross-package contracts checked without importing ROS or opening devices."""

import ast
from pathlib import Path
import xml.etree.ElementTree as ET


BRINGUP = Path(__file__).resolve().parents[1]
SRC = BRINGUP.parents[1]


def read(relative):
    return (SRC / relative).read_text(encoding="utf-8")


def test_real_launch_uses_robot_packages_and_the_automatic_plc_channel():
    launch = ast.parse(read("system/robot_bringup/launch/real_robot.launch.py"))
    executables = {}
    for node in ast.walk(launch):
        if not isinstance(node, ast.Call) or getattr(node.func, "id", "") != "Node":
            continue
        args = {arg.arg: arg.value for arg in node.keywords}
        name = ast.literal_eval(args["executable"])
        executables[name] = ast.literal_eval(args["package"])
        if name == "s7_plc_bridge":
            overrides = args["parameters"].elts[-1]
            values = dict(zip(map(ast.literal_eval, overrides.keys), overrides.values))
            assert ast.literal_eval(values["manual_mode"]) is False
    assert executables["s7_plc_bridge"] == "chassis_control"
    assert executables["lidar_self_filter.py"] == "robot_sensors"
    assert executables["execute_real"] == "robot_executor"
    assert "rebar_gazebo" not in executables.values()
    deps = ET.parse(BRINGUP / "package.xml").getroot().findall("exec_depend")
    assert executables["arm_feedback.py"] == "robot_bringup"
    assert set(executables.values()) - {"robot_bringup"} <= {dep.text for dep in deps}


def test_shared_command_and_control_channels_agree_across_packages():
    message = read("system/robot_interfaces/msg/ChassisCommand.msg")
    fields = [line.strip() for line in message.splitlines() if line.strip() and not line.startswith("#")]
    assert fields == ["uint8 cmd", "float32 value", "uint64 request_id"]
    bridge = read("control/chassis_control/src/s7_plc_bridge.cpp")
    executor = read("tasks/robot_executor/robot_executor/real_executor_node.py")
    simulation = read("simulation/rebar_gazebo/scripts/gazebo_motion_bridge.py")
    coverage = read("tasks/rebar_coverage/rebar_coverage/path_executor_node.py")
    assert "robot_interfaces::msg::ChassisCommand" in bridge
    for source in (executor, simulation, coverage):
        assert "from robot_interfaces.msg import ChassisCommand" in source
    for name in ("/plc/chassis_command", "/chassis_ready", "/chassis_command_ack",
                 "/plc_motion_complete", "/plc_motion_fault"):
        assert name in bridge and name in executor
    for source in (simulation, coverage):
        assert "/chassis_command" in source and "/plc/chassis_command" not in source


def test_real_and_simulated_sensors_use_the_same_filter():
    for filename in ("system/robot_bringup/launch/real_robot.launch.py",
                     "simulation/rebar_gazebo/launch/spawn_robot.launch.py"):
        source = read(filename)
        assert "package='robot_sensors'" in source
        assert "executable='lidar_self_filter.py'" in source
    for name in ("lidar_self_filter.py", "lidar_self_filter_core.py"):
        assert (SRC / "perception/robot_sensors/scripts" / name).is_file()
        assert "scripts/" + name in read("perception/robot_sensors/CMakeLists.txt")
