"""Check the real executor's ROS package and console entry point."""

from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


def test_executor_installs_its_own_entry_point():
    setup = (ROOT / 'setup.py').read_text()
    assert "package_name = 'robot_executor'" in setup
    assert 'execute_real = robot_executor.real_executor_node:main' in setup
    assert (ROOT / 'resource' / 'robot_executor').is_file()
    config = (ROOT / 'setup.cfg').read_text()
    assert 'script_dir=$base/lib/robot_executor' in config
    assert 'install_scripts=$base/lib/robot_executor' in config


def test_executor_declares_its_runtime_dependencies():
    manifest = ET.parse(ROOT / 'package.xml').getroot()
    assert manifest.findtext('name') == 'robot_executor'
    assert manifest.findtext('export/build_type') == 'ament_python'
    dependencies = {
        element.text for element in manifest
        if element.tag in {'depend', 'exec_depend'}
    }
    assert {
        'rclpy', 'robot_interfaces', 'robot_navigation', 'rebar_coverage',
        'geometry_msgs', 'nav_msgs', 'sensor_msgs', 'std_msgs', 'std_srvs',
        'tf2_ros',
    } <= dependencies
    assert 'robot_bringup' not in dependencies
