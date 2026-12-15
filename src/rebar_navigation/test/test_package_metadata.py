from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).parents[1]


def test_python_package_metadata_installs_runtime_resources():
    setup_source = (ROOT / 'setup.py').read_text(encoding='utf-8')

    assert "name=package_name" in setup_source
    assert (
        "'detour_manager = rebar_navigation.detour_manager_node:main'"
        in setup_source
    )
    assert "glob('config/*.yaml')" in setup_source
    assert "glob('launch/*.launch.py')" in setup_source
    assert "glob('rviz/*.rviz')" in setup_source
    assert "glob('maps/*')" in setup_source


def test_package_manifest_declares_ros_humble_runtime_dependencies():
    root = ET.parse(ROOT / 'package.xml').getroot()
    dependencies = {
        element.text
        for element in root
        if element.tag in {'depend', 'exec_depend'}
    }

    assert {
        'rclpy',
        'geometry_msgs',
        'nav_msgs',
        'sensor_msgs',
        'std_msgs',
        'std_srvs',
        'tf2_ros',
        'ament_index_python',
        'launch',
        'launch_ros',
        'slam_toolbox',
        'rviz2',
        'bringup',
        'rebar_coverage',
    } <= dependencies
    assert root.findtext('export/build_type') == 'ament_python'


def test_ament_resource_and_setup_cfg_exist():
    assert (ROOT / 'resource' / 'rebar_navigation').is_file()
    setup_cfg = (ROOT / 'setup.cfg').read_text(encoding='utf-8')
    assert 'script_dir=$base/lib/rebar_navigation' in setup_cfg
    assert 'install_scripts=$base/lib/rebar_navigation' in setup_cfg


def test_package_documentation_describes_supported_interfaces():
    readme = (ROOT / 'README.md').read_text(encoding='utf-8')

    assert '/scan' in readme
    assert '/detour_path' in readme
    assert '/cart_command' in readme
    assert '四邻域' in readme
    assert 'slam_toolbox' in readme
