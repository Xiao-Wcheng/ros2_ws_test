from pathlib import Path


ROOT = Path(__file__).parents[1]
NODE = ROOT / 'rebar_coverage' / 'path_executor_node.py'
LAUNCH = ROOT / 'launch' / 'coverage.launch.py'


def test_navigation_coverage_has_optional_home_interlock():
    source = NODE.read_text(encoding='utf-8')

    assert 'JointState' in source
    assert 'qos_profile_sensor_data' in source
    assert 'require_arm_home' in source
    assert 'arm_home_confirm_duration_sec' in source
    assert 'joints_within_home_tolerance' in source
    assert 'arm_interlock_stop_retry' in source
    assert 'Cannot start coverage: arm is not confirmed at HOME.' in source
    assert 'Cannot resume coverage: arm is not confirmed at HOME.' in source


def test_coverage_launch_exposes_home_interlock_argument():
    source = LAUNCH.read_text(encoding='utf-8')

    assert "'require_arm_home'" in source
    assert "default_value='false'" in source
