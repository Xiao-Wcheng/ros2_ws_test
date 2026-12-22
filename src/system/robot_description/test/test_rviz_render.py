"""Check the RViz-only GLX fallback without relying on a GPU or a desktop."""
from pathlib import Path
import runpy
import sys

import pytest


ENTRY = Path(__file__).resolve().parents[1] / 'launch/display.launch.py'
SOFTWARE = {'LIBGL_ALWAYS_SOFTWARE': '1', '__GLX_VENDOR_LIBRARY_NAME': 'mesa'}


@pytest.fixture
def desktop(tmp_path):
    # A real subprocess, on an isolated PATH, models a GLX loader that requires
    # both Mesa vendor selection and software rendering on a broken GPU driver.
    executable = tmp_path / 'glxinfo'
    executable.write_text(f'#!{sys.executable}\n' + """
import os
import sys
assert sys.argv[1:] == ['-B']
working = os.getenv('TEST_DRIVER')
mesa = os.getenv('__GLX_VENDOR_LIBRARY_NAME') == 'mesa'
software = os.getenv('LIBGL_ALWAYS_SOFTWARE') == '1'
if working == 'incomplete' and not mesa:
    print('name of display: :1')
    sys.exit(0)
if working == 'normal' or working in ('incomplete', 'broken') and mesa and software:
    print('OpenGL version string: 4.5')
    sys.exit(0)
sys.exit(1)
""")
    executable.chmod(0o755)
    return {'PATH': str(tmp_path), 'DISPLAY': ':1', 'TEST_DRIVER': 'broken'}


def options(mode, env):
    entry = runpy.run_path(str(ENTRY))
    assert 'rviz_environment' in entry, 'Preview cannot select a working GLX renderer'
    return entry['rviz_environment'](mode, env)


def test_auto_falls_back_only_for_broken_glx(desktop):
    original = desktop.copy()
    assert options('auto', desktop) == SOFTWARE
    assert desktop == original
    assert options('auto', dict(desktop, TEST_DRIVER='incomplete')) == SOFTWARE
    assert options('auto', dict(desktop, TEST_DRIVER='normal')) == {}


def test_no_working_renderer_does_not_leave_only_sliders(desktop):
    with pytest.raises(RuntimeError, match='GLX'):
        options('auto', dict(desktop, TEST_DRIVER='missing'))


def test_renderer_overrides_and_optional_probe(desktop):
    assert options('system', desktop) == {}
    assert options('auto', {'PATH': '', 'DISPLAY': ':1'}) == {}
    assert options('auto', {}) == {}
    assert options('software', {}) == SOFTWARE


def test_ros_preview_nodes_use_the_working_renderer(desktop):
    pytest.importorskip('launch.actions')
    from launch.actions import OpaqueFunction, LogInfo
    from launch_ros.actions import Node
    from launch import LaunchContext
    from launch.substitutions import LaunchConfiguration
    from launch.conditions import IfCondition

    entry = runpy.run_path(str(ENTRY))
    context = LaunchContext()
    context.launch_configurations.update(rviz_render='auto', rviz='true')
    launch_actions = entry['preview_rviz'](ENTRY.parents[1], name='arm_display_rviz',
                                          condition=IfCondition(LaunchConfiguration('rviz')))
    action, = [a for a in launch_actions if isinstance(a, OpaqueFunction)]
    context.launch_configurations['rviz'] = 'false'
    assert not action.condition.evaluate(context)
    context.launch_configurations['rviz'] = 'true'
    assert action.condition.evaluate(context)
    # Isolate temporary changes to the launch context's environment.
    with pytest.MonkeyPatch.context() as patch:
        for key, value in desktop.items():
            patch.setenv(key, value)
        for key in SOFTWARE:
            patch.delenv(key, raising=False)
        info, node = action.execute(context)
        assert isinstance(info, LogInfo) and isinstance(node, Node)
        assert {context.perform_substitution(k): context.perform_substitution(v)
                for [k], [v] in node.additional_env} == SOFTWARE
        assert all(key not in context.environment for key in SOFTWARE)


def test_optional_rviz_keeps_config_and_does_not_shutdown_other_nodes(monkeypatch):
    pytest.importorskip('launch.actions')
    from launch import LaunchContext
    import launch_ros.actions

    entry = runpy.run_path(str(ENTRY))
    monkeypatch.setattr(launch_ros.actions, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations['rviz_render'] = 'software'
    params = [{'use_sim_time': False}]
    topics = [('/scan', '/scan_stationary')]
    config = ENTRY.parent / 'example.rviz'
    action = entry['rviz_action'](config, name='real_rviz', parameters=params, remappings=topics)
    _, node = action.execute(context)
    assert node['arguments'] == ['-d', str(config)]
    assert node['name'] == 'real_rviz' and node['additional_env'] == SOFTWARE
    assert node['parameters'] == params and node['remappings'] == topics
    assert not node.get('on_exit')
    _, preview = entry['preview_rviz'](ENTRY.parents[1])[-1].execute(context)
    assert preview['on_exit']


def test_failed_optional_probe_only_skips_rviz(desktop, monkeypatch):
    pytest.importorskip('launch.actions')
    from launch import LaunchContext
    from launch.actions import LogInfo

    entry = runpy.run_path(str(ENTRY))
    for key, value in dict(desktop, TEST_DRIVER='missing').items():
        monkeypatch.setenv(key, value)
    context = LaunchContext()
    context.launch_configurations['rviz_render'] = 'auto'
    notice, = entry['rviz_action']('example.rviz', name='real_rviz').execute(context)
    assert isinstance(notice, LogInfo)
    with pytest.raises(RuntimeError, match='GLX'):
        entry['preview_rviz'](ENTRY.parents[1])[-1].execute(context)
