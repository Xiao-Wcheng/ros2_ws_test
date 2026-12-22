"""Tests for arm HOME configuration validation."""

import importlib.util
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace

import pytest
import yaml


CORE_PATH = Path(__file__).resolve().parents[1] / "scripts" / "arm_home_core.py"


def load_core():
    spec = importlib.util.spec_from_file_location("arm_home_core", CORE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_validate_home_configuration_accepts_six_joint_pose():
    core = load_core()
    names, positions = core.validate_home_configuration(
        [f"joint{i}" for i in range(1, 7)],
        [0.0, -0.2, 0.4, -0.2, 0.0, 0.0],
        5.0,
        5,
    )
    assert names == [f"joint{i}" for i in range(1, 7)]
    assert positions[2] == pytest.approx(0.4)


def test_validate_home_configuration_rejects_length_mismatch():
    core = load_core()
    with pytest.raises(ValueError, match="same length"):
        core.validate_home_configuration(
            ["joint1", "joint2"],
            [0.0],
            3.0,
            5,
        )


def test_validate_home_configuration_rejects_duplicates_and_bad_timing():
    core = load_core()
    with pytest.raises(ValueError, match="unique"):
        core.validate_home_configuration(
            ["joint1", "joint1"],
            [0.0, 0.0],
            3.0,
            5,
        )
    with pytest.raises(ValueError, match="positive"):
        core.validate_home_configuration(["joint1"], [0.0], 0.0, 5)
    with pytest.raises(ValueError, match="at least 1"):
        core.validate_home_configuration(["joint1"], [0.0], 1.0, 0)


def test_simulated_home_uses_shared_config_and_preserves_wrist_turn(monkeypatch):
    """Check the actual publisher's message without starting ROS or a controller."""
    description = CORE_PATH.parents[2] / "robot_description"
    config = yaml.safe_load((description / "config/arm_home.yaml").read_text(encoding="utf-8"))
    defaults = config["arm_home_publisher"]["ros__parameters"]
    params = {"use_sim_time": False}
    topics = []

    class Node:
        def __init__(self, name):
            self.name = name

        def declare_parameter(self, key, default):
            return SimpleNamespace(value=params.setdefault(key, default))

        def get_parameter(self, key):
            return SimpleNamespace(value=params[key])

        def create_publisher(self, msg, topic, depth):
            topics.append(topic)

        def create_timer(self, period, callback):
            pass

        def get_clock(self):
            return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: "sim"))

        def get_logger(self):
            return SimpleNamespace(info=lambda _: None)

    modules = {
        "rclpy": {}, "rclpy.node": {"Node": Node},
        "ament_index_python.packages": {"get_package_share_directory": lambda _: description},
        "builtin_interfaces.msg": {"Duration": SimpleNamespace},
        "trajectory_msgs.msg": {
            "JointTrajectory": lambda: SimpleNamespace(header=SimpleNamespace()),
            "JointTrajectoryPoint": SimpleNamespace,
        },
    }
    for name, contents in modules.items():
        monkeypatch.setitem(sys.modules, name, SimpleNamespace(**contents))
    monkeypatch.setitem(sys.modules, "arm_home_core", load_core())
    publisher = runpy.run_path(str(CORE_PATH.with_name("arm_home.py")))["ArmHomePublisher"]
    with pytest.raises(ValueError, match="use_sim_time"):
        publisher()
    assert topics == []
    params["use_sim_time"] = True
    trajectory = publisher()._build_message()
    assert topics == ["/arm_controller/joint_trajectory"]
    assert trajectory.joint_names == [f"joint{i}" for i in range(1, 7)]
    point, = trajectory.points
    assert point.positions == defaults["positions"]
    assert point.positions[5] == pytest.approx(-0.06947522778610349)
    assert point.time_from_start.sec == 5 and point.time_from_start.nanosec == 0
    params["joint_names"] = [*trajectory.joint_names[:-1], "joint7"]
    with pytest.raises(ValueError, match="joint_names"):
        publisher()
    assert len(topics) == 1
