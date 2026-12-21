"""Check the standalone launch entry points without starting ROS or the lidar."""

import ast
from pathlib import Path
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parents[1]
LAUNCH = ROOT / 'launch'


def calls(tree, name):
    return [node for node in ast.walk(tree)
            if isinstance(node, ast.Call) and getattr(node.func, 'id', '') == name]


def test_humble_entry_points_share_one_driver_definition():
    main = 'ydlidar_launch.py'
    for filename in (main, 'ydlidar.py', 'ydlidar_launch_view.py'):
        tree = ast.parse((LAUNCH / filename).read_text())
        assert any(isinstance(node, ast.FunctionDef) and node.name == 'generate_launch_description'
                   for node in tree.body), filename
        assert not calls(tree, 'LifecycleNode')
        if filename == main:
            executables = [ast.literal_eval(kw.value) for node in calls(tree, 'Node')
                           for kw in node.keywords if kw.arg == 'executable']
            assert sorted(executables) == [
                'rviz2', 'static_transform_publisher', 'ydlidar_ros2_driver_node']
        else:
            assert len(calls(tree, 'IncludeLaunchDescription')) == 1
            assert main in [node.value for node in ast.walk(tree) if isinstance(node, ast.Constant)]
            assert not calls(tree, 'Node')


def test_launch_dependencies_and_installed_resources():
    package = ElementTree.parse(ROOT / 'package.xml')
    deps = {node.text for node in package.getroot() if node.tag in ('depend', 'exec_depend')}
    assert {'launch', 'launch_ros', 'ament_index_python', 'tf2_ros', 'rviz2', 'rmw'} <= deps
    for path in ('params/ydlidar.yaml', 'params/X2.yaml', 'config/ydlidar.rviz'):
        assert (ROOT / path).is_file()


def test_scan_client_uses_the_actual_ranges_length():
    client = (ROOT / 'src/ydlidar_ros2_driver_client.cpp').read_text()
    assert 'scan->ranges.size()' in client
    assert 'scan->time_increment' not in client
