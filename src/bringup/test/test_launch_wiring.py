"""Text-level launch wiring tests that do not require ROS imports."""

from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE_SRC = PACKAGE.parent


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def test_spawn_robot_processes_xacro_and_exposes_arm_flag():
    path = WORKSPACE_SRC / "gazebo" / "launch" / "spawn_robot.launch.py"
    text = read(path)
    assert "robot.urdf.xacro" in text
    assert "xacro " in text
    assert "use_arm_control" in text
    assert "use_robot_collision" in text
    assert "robot_full_abs.urdf" not in text


def test_safe_sensor_launch_defaults_arm_control_off():
    text = read(PACKAGE / "launch" / "gazebo_sensor_motion.launch.py")
    assert "DeclareLaunchArgument" in text
    assert "'use_arm_control'" in text
    assert "default_value='false'" in text


def test_full_arm_launch_explicitly_enables_arm_control():
    text = read(PACKAGE / "launch" / "gazebo_sensor_arm_motion.launch.py")
    assert "gazebo_sensor_motion.launch.py" in text
    assert "'use_arm_control': 'true'" in text
    assert "'start_arm_home': 'true'" in text


def test_arm_control_launch_spawns_broadcaster_controller_and_home():
    text = read(PACKAGE / "launch" / "arm_control.launch.py")
    assert "joint_state_broadcaster" in text
    assert "arm_controller" in text
    assert "arm_home.py" in text
    assert "IfCondition" in text
