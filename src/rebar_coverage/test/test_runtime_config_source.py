from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]


def test_runtime_yaml_requires_explicit_area_and_speeds():
    data = yaml.safe_load((ROOT / 'config' / 'coverage_runtime.yaml').read_text())
    params = data['rebar_path_executor']['ros__parameters']

    assert float(params['width_m']) == 0.0
    assert float(params['length_m']) == 0.0
    assert float(params['longitudinal_speed_m_s']) == 0.0
    assert float(params['lateral_speed_m_s']) == 0.0
    assert int(params['lateral_step_rebars']) == 3


def test_default_coverage_launch_uses_runtime_config_not_test_route():
    source = (ROOT / 'launch' / 'coverage.launch.py').read_text()

    assert 'coverage_runtime.yaml' in source
    assert 'coverage_test.yaml' not in source
