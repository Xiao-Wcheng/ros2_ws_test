"""Tests for arm HOME configuration validation."""

import importlib.util
from pathlib import Path

import pytest


CORE_PATH = Path(__file__).resolve().parents[1] / "scripts" / "arm_home_core.py"


def load_core():
    spec = importlib.util.spec_from_file_location("arm_home_core", CORE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_validate_home_configuration_accepts_six_joint_pose():
    core = load_core()
    names, positions = core.validate_home_configuration(
        [f"J-RB{i}" for i in range(1, 7)],
        [0.0, -0.2, 0.4, -0.2, 0.0, 0.0],
        3.0,
        5,
    )
    assert names == [f"J-RB{i}" for i in range(1, 7)]
    assert positions[2] == pytest.approx(0.4)


def test_validate_home_configuration_rejects_length_mismatch():
    core = load_core()
    with pytest.raises(ValueError, match="same length"):
        core.validate_home_configuration(
            ["J-RB1", "J-RB2"],
            [0.0],
            3.0,
            5,
        )


def test_validate_home_configuration_rejects_duplicates_and_bad_timing():
    core = load_core()
    with pytest.raises(ValueError, match="unique"):
        core.validate_home_configuration(
            ["J-RB1", "J-RB1"],
            [0.0, 0.0],
            3.0,
            5,
        )
    with pytest.raises(ValueError, match="positive"):
        core.validate_home_configuration(["J-RB1"], [0.0], 0.0, 5)
    with pytest.raises(ValueError, match="at least 1"):
        core.validate_home_configuration(["J-RB1"], [0.0], 1.0, 0)
