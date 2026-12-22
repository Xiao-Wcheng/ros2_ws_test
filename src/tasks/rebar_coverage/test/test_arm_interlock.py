import math
from pathlib import Path

import pytest
import yaml

from rebar_coverage.arm_interlock import joints_within_home_tolerance


CONFIG = Path(__file__).resolve().parents[3] / 'system/robot_description/config/arm_home.yaml'
HOME = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))['arm_home_publisher']['ros__parameters']
HOME_NAMES = tuple(HOME['joint_names'])
HOME_POSITIONS = tuple(HOME['positions'])


def test_home_check_accepts_reordered_joint_state_message():
    names = ('joint6', 'joint5', 'joint2', 'joint1', 'joint4', 'joint3')
    positions = tuple(HOME_POSITIONS[i] - 0.02 for i in (5, 4, 1, 0, 3, 2))

    assert joints_within_home_tolerance(
        names,
        positions,
        HOME_NAMES,
        HOME_POSITIONS,
        tolerance_rad=0.03,
    )


def test_home_check_rejects_missing_or_out_of_tolerance_joint():
    assert not joints_within_home_tolerance(
        HOME_NAMES[:-1],
        HOME_POSITIONS[:-1],
        HOME_NAMES,
        HOME_POSITIONS,
        tolerance_rad=0.03,
    )
    moved = list(HOME_POSITIONS)
    moved[2] += 0.031
    assert not joints_within_home_tolerance(
        HOME_NAMES,
        moved,
        HOME_NAMES,
        HOME_POSITIONS,
        tolerance_rad=0.03,
    )


@pytest.mark.parametrize("value", [
    0.0, -HOME_POSITIONS[5], HOME_POSITIONS[5] + 0.031,
    HOME_POSITIONS[5] + 2 * math.pi, float("nan"), float("inf"),
])
def test_home_check_rejects_bad_wrist_feedback(value):
    assert not joints_within_home_tolerance(
        HOME_NAMES, HOME_POSITIONS[:-1] + (value,), HOME_NAMES, HOME_POSITIONS, 0.03
    )


def test_home_check_rejects_invalid_configuration():
    with pytest.raises(ValueError, match='same length'):
        joints_within_home_tolerance(
            HOME_NAMES,
            HOME_POSITIONS,
            HOME_NAMES,
            HOME_POSITIONS[:-1],
            tolerance_rad=0.03,
        )
    with pytest.raises(ValueError, match='non-negative'):
        joints_within_home_tolerance(
            HOME_NAMES,
            HOME_POSITIONS,
            HOME_NAMES,
            HOME_POSITIONS,
            tolerance_rad=-0.01,
        )


def test_conflicting_joint_values_fail_closed():
    assert not joints_within_home_tolerance(
        ('joint1',) + HOME_NAMES, (2.0,) + HOME_POSITIONS,
        HOME_NAMES, HOME_POSITIONS, tolerance_rad=0.03,
    )
