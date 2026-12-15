from rebar_navigation.manager_core import (
    Action,
    ManagerState,
    ObstacleManagerCore,
    parse_coverage_state,
)


def test_parse_coverage_state_keeps_state_and_source():
    assert parse_coverage_state('WAITING_FOR_TARGET:detour') == (
        'WAITING_FOR_TARGET',
        'detour',
    )


def test_high_level_does_not_brake_normal_coverage_on_local_hazard():
    core = ObstacleManagerCore()

    actions = core.update(
        now_s=1.0,
        coverage_state='WAITING_FOR_TARGET',
        active_source='coverage',
        hazard=True,
        scan_fresh=True,
        robot_stopped=False,
    )

    assert actions == ()
    assert core.state is ManagerState.IDLE


def test_high_level_does_not_brake_normal_coverage_on_stale_scan():
    core = ObstacleManagerCore()

    actions = core.update(
        now_s=1.0,
        coverage_state='WAITING_FOR_TARGET',
        active_source='coverage',
        hazard=False,
        scan_fresh=False,
        robot_stopped=False,
    )

    assert actions == ()
    assert core.state is ManagerState.IDLE


def test_high_level_does_not_rebrake_active_detour_on_local_hazard():
    core = ObstacleManagerCore()
    core.state = ManagerState.DETOUR_RUNNING
    core.detour_source_seen = True

    actions = core.update(
        now_s=4.0,
        coverage_state='WAITING_FOR_TARGET',
        active_source='detour',
        hazard=True,
        scan_fresh=True,
        robot_stopped=False,
    )

    assert actions == ()
    assert core.state is ManagerState.DETOUR_RUNNING


def test_physical_stop_state_waits_for_paused_stopped_robot():
    core = ObstacleManagerCore(wait_timeout_s=5.0, clear_confirm_s=1.0)
    core.state = ManagerState.PAUSE_REQUESTED

    actions = core.update(
        now_s=10.2,
        coverage_state='PAUSED',
        active_source='coverage',
        hazard=True,
        scan_fresh=True,
        robot_stopped=True,
    )
    assert actions == ()
    assert core.state is ManagerState.WAITING_FOR_CLEAR


def test_clear_for_one_second_resumes_without_detour():
    core = ObstacleManagerCore(wait_timeout_s=5.0, clear_confirm_s=1.0)
    core.state = ManagerState.PAUSE_REQUESTED
    core.update(0.1, 'PAUSED', 'coverage', True, True, True)

    assert core.update(0.5, 'PAUSED', 'coverage', False, True, True) == ()
    assert core.update(1.4, 'PAUSED', 'coverage', False, True, True) == ()
    assert core.update(1.5, 'PAUSED', 'coverage', False, True, True) == (
        Action.REQUEST_RESUME,
    )
    assert core.state is ManagerState.RESUME_REQUESTED


def test_persistent_obstacle_requests_plan_after_five_seconds():
    core = ObstacleManagerCore(wait_timeout_s=5.0, clear_confirm_s=1.0)
    core.state = ManagerState.PAUSE_REQUESTED
    core.update(0.1, 'PAUSED', 'coverage', True, True, True)

    assert core.update(5.0, 'PAUSED', 'coverage', True, True, True) == ()
    assert core.update(5.1, 'PAUSED', 'coverage', True, True, True) == (
        Action.REQUEST_PLAN,
    )
    assert core.state is ManagerState.PLANNING


def test_detour_physical_stop_uses_same_wait_replan_flow():
    core = ObstacleManagerCore(wait_timeout_s=5.0, clear_confirm_s=1.0)
    core.state = ManagerState.PAUSE_REQUESTED

    core.update(2.2, 'PAUSED', 'detour', True, True, True)
    assert core.update(7.2, 'PAUSED', 'detour', True, True, True) == (
        Action.REQUEST_PLAN,
    )


def test_failed_plan_retries_at_configured_interval():
    core = ObstacleManagerCore(replan_retry_s=2.0)
    core.state = ManagerState.PLANNING

    core.plan_finished(success=False, now_s=10.0)

    assert core.state is ManagerState.SAFE_STOP
    assert core.update(11.9, 'PAUSED', 'coverage', True, True, True) == ()
    assert core.update(12.0, 'PAUSED', 'coverage', True, True, True) == (
        Action.REQUEST_PLAN,
    )


def test_successful_plan_waits_until_detour_source_was_seen_before_reset():
    core = ObstacleManagerCore()
    core.state = ManagerState.PLANNING
    core.plan_finished(success=True, now_s=1.0)

    assert core.state is ManagerState.DETOUR_RUNNING

    # The coverage executor may need one callback cycle before it accepts the
    # published detour path. Seeing the old coverage source here must not end
    # the detour state prematurely.
    assert core.update(
        2.0,
        'PAUSED',
        'coverage',
        False,
        True,
        True,
    ) == ()
    assert core.state is ManagerState.DETOUR_RUNNING

    assert core.update(
        2.1,
        'WAITING_FOR_TARGET',
        'detour',
        False,
        True,
        False,
    ) == ()
    assert core.state is ManagerState.DETOUR_RUNNING

    assert core.update(
        3.0,
        'WAITING_FOR_TARGET',
        'coverage',
        False,
        True,
        False,
    ) == ()
    assert core.state is ManagerState.IDLE


def test_failed_pause_request_returns_to_idle_without_local_retrigger():
    core = ObstacleManagerCore()
    core.state = ManagerState.PAUSE_REQUESTED

    core.pause_request_failed()

    assert core.state is ManagerState.IDLE
    assert core.update(
        0.1,
        'WAITING_FOR_TARGET',
        'coverage',
        True,
        True,
        False,
    ) == ()


def test_failed_resume_request_returns_to_waiting_for_clear():
    core = ObstacleManagerCore()
    core.state = ManagerState.RESUME_REQUESTED

    core.resume_request_failed()

    assert core.state is ManagerState.WAITING_FOR_CLEAR
    assert core.clear_started_s is None


def test_active_detour_does_not_pause_on_stale_scan_either():
    core = ObstacleManagerCore()
    core.state = ManagerState.DETOUR_RUNNING
    core.detour_source_seen = True

    actions = core.update(
        now_s=4.0,
        coverage_state='READY',
        active_source='detour',
        hazard=False,
        scan_fresh=False,
        robot_stopped=True,
    )

    assert actions == ()
    assert core.state is ManagerState.DETOUR_RUNNING


def test_unaccepted_detour_path_is_replanned_instead_of_hanging_paused():
    core = ObstacleManagerCore(
        replan_retry_s=2.0,
        detour_accept_timeout_s=1.0,
    )
    core.state = ManagerState.PLANNING
    core.plan_finished(success=True, now_s=10.0)

    assert core.update(
        10.9,
        'PAUSED',
        'coverage',
        True,
        True,
        True,
    ) == ()
    assert core.update(
        11.0,
        'PAUSED',
        'coverage',
        True,
        True,
        True,
    ) == (Action.REQUEST_PLAN,)
    assert core.state is ManagerState.PLANNING
