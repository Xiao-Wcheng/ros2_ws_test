from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
SIMULATION = PACKAGE.parents[1] / "simulation" / "rebar_gazebo"


def test_motion_bridge_checks_scan_before_every_motion_increment():
    text = (SIMULATION / 'scripts/gazebo_motion_bridge.py').read_text()
    assert "'/motion_safety/hazard'" in text
    assert "'/motion_safety/stop_event'" in text
    loop = text[text.index('for i in range(steps + 1):'):]
    assert 'self.motion_is_safe(' in loop
    assert loop.index('self.motion_is_safe(') < loop.index('self.set_gazebo_pose(')


def test_detour_manager_consumes_authoritative_motion_safety_state():
    text = (
        PACKAGE / 'robot_navigation/detour_manager_node.py'
    ).read_text()
    assert "'/motion_safety/hazard'" in text
    assert "'/motion_safety/stop_event'" in text
    assert 'arm_physical_obstacle_stop(' in text
    assert "'stop_event'" in text
    assert "self.arm_physical_obstacle_stop('safety_timer')" not in text
    assert 'scan_to_base_rays(' in text
    assert 'lookup_transform(\n                self.base_frame' not in text


def test_manager_core_has_no_duplicate_external_stop_entrypoint():
    text = (
        PACKAGE / 'robot_navigation/manager_core.py'
    ).read_text()
    assert 'def external_safety_stop' not in text
