from pathlib import Path

import pytest
import yaml

from rebar_coverage.path_generator import generate_serpentine_path


CONFIG = Path(__file__).parents[1] / 'config' / 'coverage_test.yaml'


def test_single_demo_config_keeps_three_steps_and_enough_longitudinal_room():
    data = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    params = data['rebar_path_executor']['ros__parameters']
    path = generate_serpentine_path(
        width_m=float(params['width_m']),
        length_m=float(params['length_m']),
        rebar_pitch_m=float(params['rebar_pitch_m']),
        lateral_step_rebars=int(params['lateral_step_rebars']),
        longitudinal_speed_m_s=float(params['longitudinal_speed_m_s']),
        lateral_speed_m_s=float(params['lateral_speed_m_s']),
        start_longitudinal_direction=str(
            params['start_longitudinal_direction']
        ),
    )

    assert [(step.direction, round(step.distance_m, 3)) for step in path] == [
        ('+Y', 2.0),
        ('+X', 0.45),
        ('-Y', 2.0),
    ]


def test_navigation_demo_route_defaults_to_four_by_four_integer_step_area():
    demo = CONFIG.with_name('coverage_navigation_demo.yaml')
    data = yaml.safe_load(demo.read_text(encoding='utf-8'))
    params = data['rebar_path_executor']['ros__parameters']
    path = generate_serpentine_path(
        width_m=float(params['width_m']),
        length_m=float(params['length_m']),
        rebar_pitch_m=float(params['rebar_pitch_m']),
        lateral_step_rebars=int(params['lateral_step_rebars']),
        longitudinal_speed_m_s=float(params['longitudinal_speed_m_s']),
        lateral_speed_m_s=float(params['lateral_speed_m_s']),
        start_longitudinal_direction=str(params['start_longitudinal_direction']),
    )
    assert float(params['width_m']) == 4.0
    assert float(params['length_m']) == 4.0
    assert len(path) == 17
    assert sum(step.direction in ('+Y', '-Y') for step in path) == 9
    assert sum(step.direction == '+X' for step in path) == 8
    assert path[-1].target_x_m == pytest.approx(3.60)
    assert all(
        step.rebar_count == pytest.approx(3.0)
        for step in path
        if step.direction == '+X'
    )
