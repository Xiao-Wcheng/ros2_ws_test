from pathlib import Path

import yaml


ROOT = Path(__file__).parents[1]
NODE = ROOT / 'robot_navigation' / 'detour_manager_node.py'
CONFIG = ROOT / 'config' / 'robot_navigation.yaml'
LAUNCH = ROOT / 'launch' / 'avoidance.launch.py'


def test_detour_manager_uses_filtered_scan_and_sensor_qos():
    source = NODE.read_text(encoding='utf-8')

    assert "'/scan'" in source or '"/scan"' in source
    assert '/scan_raw' not in source
    assert 'qos_profile_sensor_data' in source
    assert 'MultiThreadedExecutor' in source
    assert 'spin_thread=False' in source
    assert 'REQUEST_PAUSE' in source
    assert 'REQUEST_RESUME' in source
    assert 'pause_request_failed' in source
    assert 'resume_request_failed' in source
    assert 'plan_return_detour' in source
    assert 'normalize_laser_range' in source
    assert 'ObservedSpace' in source
    assert 'populate_grid' in source
    assert 'assess_directional_hazard' in source
    assert 'select_motion_direction' in source
    assert 'self.local_grid_timer' in source
    assert 'publish_local_grid' in source
    assert 'grid_qos' in source
    assert 'mark_occlusion_shadow' in source


def test_detour_manager_never_publishes_cmd_vel_and_only_observes_chassis_command():
    source = NODE.read_text(encoding='utf-8')

    assert '/cmd_vel' not in source
    assert 'from robot_interfaces.msg import ChassisCommand' in source
    assert "'/chassis_command'" in source
    assert 'chassis_command_callback' in source
    assert 'create_publisher(\n            ChassisCommand' not in source
    assert "'detour_path_topic': '/detour_path'" in source
    assert 'self.detour_path_topic' in source


def test_navigation_config_contains_approved_safety_values():
    data = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    params = data['detour_manager']['ros__parameters']

    assert params['scan_topic'] == '/scan'
    assert params['footprint_x_min_m'] == -0.3379
    assert params['footprint_x_max_m'] == 0.7447
    assert params['footprint_y_min_m'] == -0.3325
    assert params['footprint_y_max_m'] == 0.3325
    assert params['dynamic_extra_margin_m'] == 0.10
    assert params['obstacle_detection_distance_m'] == 0.10
    assert params['reaction_time_s'] == 0.0
    assert params['assumed_deceleration_m_s2'] == 0.40
    assert params['stop_buffer_m'] == 0.0
    assert params['dynamic_obstacle_shadow_m'] == 0.30
    assert params['local_grid_display_size_m'] == 6.0
    assert params['local_grid_publish_frequency_hz'] == 1.0
    assert params['observed_space_update_frequency_hz'] == 2.0
    assert params['obstacle_wait_timeout_s'] == 5.0
    assert params['clear_confirm_duration_s'] == 1.0
    assert params['detour_accept_timeout_s'] == 1.5
    assert params['local_window_sizes_m'] == [6.0]
    assert params['unknown_is_blocked'] is False
    assert params['boundary_detour_enabled'] is True
    assert params['boundary_clearance_m'] == 0.10
    assert params['boundary_hidden_extent_m'] == 0.30


def test_avoidance_launch_loads_configured_manager_node():
    source = LAUNCH.read_text(encoding='utf-8')

    assert "package='robot_navigation'" in source
    assert "executable='detour_manager'" in source
    assert 'robot_navigation.yaml' in source


def test_manager_defaults_to_planar_base_frame_and_exposes_safety_diagnostics():
    source = NODE.read_text(encoding='utf-8')

    assert "'base_frame': 'base_footprint'" in source
    assert '/robot_navigation/safety_status' in source
    assert '/robot_navigation/safety_corridor' in source
    assert 'publish_safety_corridor' in source
    assert 'validate_safety_parameters' in source


def test_runtime_safety_uses_base_frame_scan_and_direct_sim_stop():
    source = NODE.read_text(encoding='utf-8')

    assert 'safety_obstacle_points_base' in source
    assert 'assess_directional_hazard' in source
    assert 'select_motion_direction' in source
    assert "Trigger,\n            '/sim_stop'" in source
    assert 'request_emergency_stop' in source


def test_fixed_obstacle_wait_uses_monotonic_deadline_without_wall_timer():
    source = NODE.read_text(encoding='utf-8')

    # The user-facing 5 s wait is measured with a monotonic wall deadline,
    # but the 20 Hz ROS timer must stay on the node clock.  A separate steady
    # timer can out-run slow Gazebo callbacks and starve /odom and /scan.
    assert 'time.monotonic()' in source
    assert 'self.stop_deadline.due(deadline_now_s)' in source
    assert 'ClockType.STEADY_TIME' not in source
    assert 'clock=self.safety_wall_clock' not in source

    # The timer may measure/consume an already-armed deadline, but it must not
    # create a new physical stop cycle from lagging odom or residual hazard.
    assert "self.arm_physical_obstacle_stop('safety_timer')" not in source
    assert 'should_arm_from_timer' not in source


def test_only_stop_event_starts_a_physical_stop_cycle():
    source = NODE.read_text(encoding='utf-8')

    # The low-level bridge is the sole authority for declaring a real stop.
    # Periodic status and the high-level timer may observe hazard state, but
    # must never manufacture a second stop while an accepted detour is moving.
    assert "'/motion_safety/status'" not in source
    assert 'motion_safety_status_callback' not in source
    assert "'stop_event'" in source
    assert "self.arm_physical_obstacle_stop('safety_timer')" not in source
    assert 'should_arm_from_timer' not in source
