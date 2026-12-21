"""Static checks for ROS wiring that do not require ROS to be installed."""

from pathlib import Path


NODE = Path(__file__).parents[1] / 'rebar_coverage' / 'path_executor_node.py'
PACKAGE_XML = Path(__file__).parents[1] / 'package.xml'


def test_executor_uses_standard_detour_and_status_topics():
    source = NODE.read_text(encoding='utf-8')

    assert '"/detour_path"' in source
    assert '"/coverage_state"' in source
    assert '"/coverage_active_segment"' in source
    assert '"/coverage_original_segment"' in source
    assert 'waypoints_to_motion_steps' in source


def test_executor_remains_only_one_chassis_command_publisher():
    source = NODE.read_text(encoding='utf-8')

    assert source.count('ChassisCommand,\n            "/chassis_command"') == 1


def test_manifest_declares_standard_status_message_dependencies():
    manifest = PACKAGE_XML.read_text(encoding='utf-8')

    assert '<depend>std_msgs</depend>' in manifest
    assert '<depend>geometry_msgs</depend>' in manifest
