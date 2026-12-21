from pathlib import Path

import yaml


ROOT = Path(__file__).parents[1]
BRINGUP_LAUNCH = ROOT.resolve().parents[1] / 'system' / 'robot_bringup' / 'launch'


def load_params(name):
    data = yaml.safe_load(
        (ROOT / 'config' / name).read_text(encoding='utf-8')
    )
    return data['slam_toolbox']['ros__parameters']


def test_mapping_uses_project_frames_and_filtered_scan():
    params = load_params('slam_mapping.yaml')

    assert params['mode'] == 'mapping'
    assert params['odom_frame'] == 'odom'
    assert params['map_frame'] == 'map'
    assert params['base_frame'] == 'base_footprint'
    assert params['scan_topic'] == '/scan'
    assert params['max_laser_range'] == 8.0


def test_localization_loads_serialized_pose_graph():
    params = load_params('slam_localization.yaml')

    assert params['mode'] == 'localization'
    assert params['base_frame'] == 'base_footprint'
    assert params['scan_topic'] == '/scan'
    assert 'map_file_name' in params


def test_mapping_and_localization_launch_correct_slam_executables():
    mapping = (ROOT / 'launch' / 'mapping.launch.py').read_text()
    localization = (ROOT / 'launch' / 'localization.launch.py').read_text()

    assert "executable='sync_slam_toolbox_node'" in mapping
    assert 'slam_mapping.yaml' in mapping
    assert "executable='localization_slam_toolbox_node'" in localization
    assert 'serialized_map' in localization
    assert 'slam_localization.yaml' in localization


def test_combined_gazebo_launch_reuses_existing_robot_and_coverage_stacks():
    avoidance = (BRINGUP_LAUNCH / 'gazebo_avoidance.launch.py').read_text()
    mapping = (BRINGUP_LAUNCH / 'gazebo_mapping.launch.py').read_text()

    assert 'gazebo_sensor_motion.launch.py' in avoidance
    assert "FindPackageShare('robot_bringup')" in avoidance
    assert 'coverage.launch.py' in avoidance
    assert "FindPackageShare('rebar_coverage')" in avoidance
    assert "FindPackageShare('robot_navigation')" in avoidance
    assert "'avoidance.launch.py'" in avoidance
    assert "default_value='true'" in avoidance
    assert "'require_arm_home': 'true'" in avoidance
    assert 'gazebo_avoidance.launch.py' in mapping
    assert "FindPackageShare('robot_bringup')" in mapping
    assert "FindPackageShare('robot_navigation')" in mapping
    assert "'mapping.launch.py'" in mapping


def test_gazebo_localization_passes_map_prefix_to_navigation():
    source = (BRINGUP_LAUNCH / 'gazebo_localization.launch.py').read_text()
    assert "FindPackageShare('robot_bringup')" in source
    assert "'gazebo_avoidance.launch.py'" in source
    assert "FindPackageShare('robot_navigation')" in source
    assert "'localization.launch.py'" in source
    assert "'serialized_map': serialized_map" in source


def test_rviz_displays_map_filtered_scan_detour_and_footprint():
    rviz = (ROOT / 'rviz' / 'robot_navigation.rviz').read_text()

    assert 'Fixed Frame: map' in rviz
    assert 'Value: /map' in rviz
    assert 'Value: /scan' in rviz
    assert 'Value: /detour_path' in rviz
    assert 'Value: /robot_navigation/local_grid' in rviz
    assert 'Value: /robot_navigation/footprint' in rviz
    assert 'Value: /robot_navigation/safety_corridor' in rviz
    assert 'Pose Style: Arrows' in rviz
    local_grid_section = rviz.split('Name: Local Grid', 1)[1].split(
        '- Class:', 1
    )[0]
    assert 'Durability Policy: Transient Local' in local_grid_section


def test_full_navigation_demo_launch_spawns_known_safe_test_obstacle():
    demo = (BRINGUP_LAUNCH / 'gazebo_navigation_demo.launch.py').read_text()
    assert "FindPackageShare('robot_bringup')" in demo
    assert "FindPackageShare('rebar_gazebo')" in demo
    assert 'gazebo_mapping.launch.py' in demo
    assert 'coverage_navigation_demo.yaml' in demo
    assert 'navigation_test_obstacle.sdf' in demo
    assert "'-x', '0.375'" in demo
    assert "'-y', '2.20'" in demo
