import pytest

from rebar_coverage.arm_interlock import joints_within_home_tolerance


HOME_NAMES = ('J-RB1', 'J-RB2', 'J-RB3', 'J-RB4', 'J-RB5', 'J-RB6')
HOME_POSITIONS = (0.0, -0.824, 1.568, 0.0, 0.7, -1.5707963267948966)


def test_home_check_accepts_reordered_joint_state_message():
    names = ('J-RB6', 'J-RB5', 'J-RB2', 'J-RB1', 'J-RB4', 'J-RB3')
    positions = (HOME_POSITIONS[5] - 0.02, 0.701, -0.823, 0.0, -0.001, 1.567)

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
    0.0, -HOME_POSITIONS[5], HOME_POSITIONS[5] + 0.031, float("nan"), float("inf")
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
        ('J-RB1',) + HOME_NAMES, (2.0,) + HOME_POSITIONS,
        HOME_NAMES, HOME_POSITIONS, tolerance_rad=0.03,
    )
