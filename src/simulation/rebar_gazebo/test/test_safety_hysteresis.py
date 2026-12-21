from chassis_scan_guard import safety_hazard_with_hysteresis


def test_latched_obstacle_stays_hazardous_above_stop_threshold_until_release():
    assert safety_hazard_with_hysteresis(
        clearance_m=0.40,
        stop_distance_m=0.35,
        release_distance_m=0.55,
        latched=True,
        reason='obstacle',
        scan_fresh=True,
    ) is True


def test_removed_obstacle_releases_latched_hazard():
    assert safety_hazard_with_hysteresis(
        clearance_m=None,
        stop_distance_m=0.35,
        release_distance_m=0.55,
        latched=True,
        reason='obstacle',
        scan_fresh=True,
    ) is False


def test_unlatched_motion_uses_stop_threshold():
    assert safety_hazard_with_hysteresis(
        clearance_m=0.34,
        stop_distance_m=0.35,
        release_distance_m=0.55,
        latched=False,
        reason='clear',
        scan_fresh=True,
    ) is True
    assert safety_hazard_with_hysteresis(
        clearance_m=0.36,
        stop_distance_m=0.35,
        release_distance_m=0.55,
        latched=False,
        reason='clear',
        scan_fresh=True,
    ) is False


def test_stale_scan_is_always_hazardous():
    assert safety_hazard_with_hysteresis(
        clearance_m=None,
        stop_distance_m=0.35,
        release_distance_m=0.55,
        latched=False,
        reason='scan_stale',
        scan_fresh=False,
    ) is True
