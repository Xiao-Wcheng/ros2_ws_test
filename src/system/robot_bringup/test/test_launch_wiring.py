"""Text-level launch wiring tests that do not require ROS imports."""

from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE_SRC = PACKAGE.parents[1]


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def test_spawn_robot_processes_xacro_and_exposes_arm_flag():
    path = WORKSPACE_SRC / "simulation" / "rebar_gazebo" / "launch" / "spawn_robot.launch.py"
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


def test_legacy_motion_launch_uses_unpaused_sensor_simulation():
    text = read(PACKAGE / "launch" / "gazebo_motion.launch.py")
    assert "gazebo_sensor_motion.launch.py" in text
    assert "gazebo_world.launch.py" not in text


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


def test_real_lidar_odometry_cannot_compete_with_the_executor():
    import yaml

    config = yaml.safe_load(read(PACKAGE / "config/real_robot.yaml"))
    lidar = config["rf2o_laser_odometry"]["ros__parameters"]
    assert lidar["odom_topic"] == "/odom_lidar"
    assert lidar["odom_frame_id"] == "odom_lidar"
    assert lidar["base_frame_id"] == "base_footprint"
    assert lidar["publish_tf"] is False
    assert config["real_executor"]["ros__parameters"]["rebar_pitch_m"] == (
        config["s7_plc_bridge"]["ros__parameters"]["rebar_pitch_m"]
    )


def test_avoidance_checks_home_and_passes_the_configured_pitch(tmp_path):
    import runpy
    from types import SimpleNamespace

    import pytest

    pytest.importorskip("launch_ros")
    fn = runpy.run_path(str(PACKAGE / "launch/gazebo_avoidance.launch.py"))["prepare_simulation"]
    config = tmp_path / "test.yaml"
    context = SimpleNamespace(launch_configurations={
        "use_arm_control": "true", "coverage_config": str(config),
    })
    for value in ["0", "-0.05", ".nan", ".inf", "0.2"]:
        config.write_text(f"rebar_path_executor:\n  ros__parameters:\n    rebar_pitch_m: {value}\n")
        if value != "0.2":
            with pytest.raises(ValueError):
                fn(context)
        else:
            fn(context)
            assert context.launch_configurations["rebar_pitch_m"] == "0.2"
    context.launch_configurations["use_arm_control"] = "false"
    with pytest.raises(ValueError, match="HOME"):
        fn(context)
