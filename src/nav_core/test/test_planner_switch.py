"""Run with pytest after sourcing the complete nav_ws install."""

from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml


def load_launch(package, name):
    return runpy.run_path(str(Path(get_package_share_directory(package)) / 'launch' / name))


def launch_context(module, **values):
    context = LaunchContext()
    context.launch_configurations.update(values)
    for action in module['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


@pytest.mark.parametrize('terrain', ['flat', 'floor'])
@pytest.mark.parametrize('fixed', [False, True])
def test_local_selection_changes_only_plugin_and_viewer_label(tmp_path, terrain, fixed):
    core = load_launch('nav_core', 'nav_core.launch.py')
    config = Path(get_package_share_directory('nav_core')) / 'config/nav_core.yaml'
    settings = yaml.safe_load(config.read_text())
    settings.update(terrain=terrain, global_planner='fixed_route_planner' if fixed else False,
                    plan_optimizer=False, controller='pid_go2_controller')
    config = tmp_path / 'nav_core.yaml'
    # Capture the node specifications before ROS encodes them as process arguments.
    scope = core['setup'].__globals__
    scope.update(Node=dict, PythonLaunchDescriptionSource=str,
                 IncludeLaunchDescription=lambda path, launch_arguments: (path, dict(launch_arguments)))
    common = None
    for package in core['IMPLEMENTATIONS']['local']:
        settings['local_planner'] = package
        config.write_text(yaml.safe_dump(settings))
        actions = core['setup'](launch_context(core, config=str(config)))
        nodes = [a for a in actions if isinstance(a, dict)]
        (path, args), = [a for a in actions if isinstance(a, tuple)]
        assert Path(path).is_file() and Path(path).parent.parent.name == package
        assert args['terrain'] == terrain and not args['planner_config']
        assert args['use_reference_path'] == str(fixed).lower()
        viewer, = [n for n in nodes if n['executable'] == 'nav_rviz']
        viewer.pop('condition')
        assert viewer['parameters'][-1].pop('configuration.local_planner') == package
        assert any(n['package'] == 'fixed_route_planner' for n in nodes) == fixed
        assert any(n['package'] == 'pid_go2_controller' for n in nodes)
        if common is None:
            common = nodes, args
        assert (nodes, args) == common
        plugin = runpy.run_path(path)
        plugin['setup'].__globals__['Node'] = dict
        local = plugin['setup'](launch_context(plugin, **args))
        planner, = [n for n in local if isinstance(n, dict) and n['executable'] == 'local_planner']
        assert planner['package'] == package
        files = [Path(p) for p in planner['parameters'] if isinstance(p, str)]
        assert all(p.is_file() for p in files)
        floor = terrain == 'floor'
        expected = {
            'ego_planner_2d_go2': 'planner_floor.yaml' if floor else 'planner.yaml',
            'ego_planner_3d_go2': 'planner.yaml' if floor else 'planner_flat.yaml',
            'cmu_planner_go2': ('local_planner_floor_fixed.yaml' if fixed
                                else 'local_planner_floor.yaml') if floor else 'local_planner.yaml',
        }
        if package in expected:
            assert files[-1].name == expected[package]


def test_terrain_override_and_disabled_local_stage(tmp_path):
    core = load_launch('nav_core', 'nav_core.launch.py')
    settings = yaml.safe_load(
        (Path(get_package_share_directory('nav_core')) / 'config/nav_core.yaml').read_text()
    )
    settings.update(terrain='flat', global_planner=False, local_planner=False,
                    plan_optimizer=False, controller='pid_go2_controller')
    config = tmp_path / 'nav_core.yaml'
    config.write_text(yaml.safe_dump(settings))
    context = launch_context(core, config=str(config), terrain='floor')
    assert core['terrain_profile'](context) == 'floor'
    core['setup'].__globals__['Node'] = dict
    nodes = core['setup'](context)
    assert not any(isinstance(a, core['IncludeLaunchDescription']) for a in nodes)
    task, = [n for n in nodes if isinstance(n, dict) and n['executable'] == 'nav_core']
    switches = task['parameters'][-1]
    assert not any(switches[k] for k in (
        'use_global_planner', 'use_local_planner', 'use_plan_optimizer'
    ))
    settings['terrain'] = 'unknown'
    config.write_text(yaml.safe_dump(settings))
    with pytest.raises(ValueError, match='terrain'):
        core['terrain_profile'](launch_context(core, config=str(config)))
