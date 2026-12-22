"""Exercise the simulated HOME gate without creating or spinning a ROS node."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rebar_coverage.path_executor import ExecutionState


def _node(monkeypatch):
    from rebar_coverage import path_executor_node as module

    node = object.__new__(module.PathExecutorNode)
    node.require_arm_home = True
    node.arm_home_joint_names = ('joint1', 'joint2')
    node.arm_home_positions = (0.0, 1.0)
    node.arm_home_tolerance_rad = 0.03
    node.arm_home_confirm_duration_sec = 0.5
    node.arm_home_feedback_timeout_sec = 0.5
    node.arm_home_candidate_since_s = None
    node.arm_feedback = None
    node.arm_in_home = False
    node.coverage_started = False
    node.reset_in_progress = False
    node.pause_in_progress = False
    node.arm_interlock_stop_retry = False
    node.task_initialized = False
    node.coverage_parameters = object()
    node.machine = Mock(state=ExecutionState.READY)
    node.machine.next_command.return_value = None
    node.get_logger = Mock()
    node.report_state_change = Mock()
    node.sim_stop_client = Mock()
    node.sim_stop_client.service_is_ready.return_value = False
    node.refresh_coverage_task_from_parameters = Mock(return_value=(True, ''))
    node.now_seconds = lambda: clock.ros
    clock = SimpleNamespace(ros=1.0, steady=5.0)
    monkeypatch.setattr(module, 'monotonic', lambda: clock.steady, raising=False)
    return node, clock


def _sample(node, clock, advance=0.0, lag=0.0):
    clock.ros += advance
    clock.steady += advance
    ns = round((clock.ros - lag) * 1e9)
    sec, nanosec = divmod(ns, 1000000000)
    node.joint_state_callback(SimpleNamespace(
        name=node.arm_home_joint_names,
        position=node.arm_home_positions,
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
    ))


def _confirmed(monkeypatch):
    node, clock = _node(monkeypatch)
    _sample(node, clock)
    _sample(node, clock, 0.25)
    _sample(node, clock, 0.25)
    assert node.arm_in_home
    return node, clock


def test_sparse_or_delayed_samples_never_confirm(monkeypatch):
    node, clock = _node(monkeypatch)
    _sample(node, clock)
    _sample(node, clock, 0.75)
    assert not node.arm_in_home
    _sample(node, clock, 0.25, lag=0.75)
    _sample(node, clock, 0.25)
    assert not node.arm_in_home
    _sample(node, clock, 0.25)
    _sample(node, clock, 0.25)
    assert node.arm_in_home


@pytest.mark.parametrize('ros, steady', [(0.6, 0.1), (0.0, 0.6), (-0.1, 0.1)])
def test_start_and_resume_expire_even_without_a_timer(monkeypatch, ros, steady):
    node, clock = _confirmed(monkeypatch)
    clock.ros += ros
    clock.steady += steady
    res = node.coverage_start_callback(None, SimpleNamespace())
    assert not res.success and not node.arm_in_home
    node.refresh_coverage_task_from_parameters.assert_not_called()
    node.machine.state = ExecutionState.PAUSED
    res = node.coverage_resume_callback(None, SimpleNamespace())
    assert not res.success
    node.machine.resume.assert_not_called()


def test_stale_timer_pauses_before_next_command(monkeypatch):
    node, clock = _confirmed(monkeypatch)
    node.coverage_started = True
    clock.ros += 0.6
    node.command_timer_callback()
    node.machine.next_command.assert_not_called()
    node.machine.pause.assert_called_once()
    assert node.arm_interlock_stop_retry
    node.machine.state = ExecutionState.PAUSED
    for _ in range(3):
        _sample(node, clock, 0.25)
    assert node.arm_in_home
    assert not node.coverage_resume_callback(None, SimpleNamespace()).success
    node.machine.resume.assert_not_called()


def test_lost_and_recovered_stream_cannot_bridge_a_gap(monkeypatch):
    node, clock = _confirmed(monkeypatch)
    node.coverage_started = True
    _sample(node, clock, 0.6)
    assert not node.arm_in_home
    node.machine.pause.assert_called_once()
    _sample(node, clock, 0.25)
    assert not node.arm_in_home
    _sample(node, clock, 0.25)
    assert node.arm_in_home
    node.machine.resume.assert_not_called()


def test_disabled_gate_never_requests_stop(monkeypatch):
    node, clock = _node(monkeypatch)
    node.require_arm_home = False
    node.coverage_started = True
    clock.steady += 100
    node.command_timer_callback()
    node.machine.next_command.assert_called_once()
    node.machine.pause.assert_not_called()


def test_home_config_follows_description_and_explicit_overrides(monkeypatch, tmp_path):
    import ament_index_python.packages as index

    node, _ = _node(monkeypatch)
    (tmp_path / 'config').mkdir()
    (tmp_path / 'config' / 'arm_home.yaml').write_text(
        'arm_home_publisher:\n  ros__parameters:\n'
        '    joint_names: [joint1, joint2]\n'
        '    positions: [0.01, -0.02]\n',
        encoding='utf-8',
    )
    lookup = Mock(return_value=str(tmp_path))
    monkeypatch.setattr(index, 'get_package_share_directory', lookup)
    params = {'require_arm_home': True, 'arm_home_positions': [0.03, -0.04]}

    def declare(key, default):
        return SimpleNamespace(value=params.setdefault(key, default))

    node.declare_parameter = declare
    node.get_parameter = lambda key: SimpleNamespace(value=params[key])
    node.declare_and_read_arm_interlock_parameters()
    lookup.assert_called_once_with('robot_description')
    assert node.arm_home_joint_names == ('joint1', 'joint2')
    assert node.arm_home_positions == (0.03, -0.04)
    del params['arm_home_positions']
    node.declare_and_read_arm_interlock_parameters()
    assert node.arm_home_positions == (0.01, -0.02)
    params['arm_home_feedback_timeout_sec'] = float('nan')
    with pytest.raises(ValueError, match='arm_home_feedback_timeout_sec'):
        node.declare_and_read_arm_interlock_parameters()


def test_detour_cannot_release_stale_pause(monkeypatch):
    node, clock = _confirmed(monkeypatch)
    node.coverage_started = True
    node.machine.state = ExecutionState.PAUSED
    clock.steady += 0.6
    node.detour_path_callback(SimpleNamespace())
    node.machine.inject_detour.assert_not_called()
    assert not node.arm_in_home
