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


@pytest.mark.parametrize('world', ['', '100.world', '300.world', '500.world', 'floor.world'])
@pytest.mark.parametrize('fixed', [False, True])
def test_local_selection_changes_only_plugin_and_viewer_label(tmp_path, world, fixed):
    core = load_launch('nav_core', 'nav_core.launch.py')
    config = Path(get_package_share_directory('nav_core')) / 'config/nav_core.yaml'
    settings = yaml.safe_load(config.read_text())
    settings.update(
        global_planner='fixed_route_planner' if fixed else False,
        plan_optimizer=False,
        controller='pid_go2_controller',
    )
    config = tmp_path / 'nav_core.yaml'
    # Capture the node specifications before ROS encodes them as process arguments.
    scope = core['setup'].__globals__
    scope.update(
        Node=dict,
        PythonLaunchDescriptionSource=str,
        IncludeLaunchDescription=lambda path, launch_arguments: (path, dict(launch_arguments)),
    )
    sim = load_launch('nav_core', 'nav_core_sim_go2.launch.py')
    assert 'terrain' not in settings
    common = None
    for package in core['IMPLEMENTATIONS']['local']:
        settings['local_planner'] = package
        config.write_text(yaml.safe_dump(settings))
        launch_values = dict(world=world, planner_config='', config=str(config))
        modules = sim['selected_modules'](settings)
        override = sim['simulation_planner_config'](launch_values.get, modules) if world else ''

        actions = core['setup'](launch_context(core, config=str(config), planner_config=override))
        nodes = [a for a in actions if isinstance(a, dict)]
        ((path, args),) = [a for a in actions if isinstance(a, tuple)]
        assert Path(path).is_file() and Path(path).parent.parent.name == package
        assert 'terrain' not in args and args['planner_config'] == override
        assert args['use_reference_path'] == str(fixed).lower()

        (viewer,) = [n for n in nodes if n['executable'] == 'nav_rviz']
        viewer.pop('condition')
        assert viewer['parameters'][-1].pop('configuration.local_planner') == package
        assert any(n['package'] == 'fixed_route_planner' for n in nodes) == fixed
        assert any(n['package'] == 'pid_go2_controller' for n in nodes)

        shared = {k: v for k, v in args.items() if k != 'planner_config'}
        if common is None:
            common = nodes, shared
        assert (nodes, shared) == common

        plugin = runpy.run_path(path)
        plugin['setup'].__globals__['Node'] = dict
        local = plugin['setup'](launch_context(plugin, **args))
        (planner,) = [
            n for n in local if isinstance(n, dict) and n['executable'] == 'local_planner'
        ]
        assert planner['package'] == package
        files = [Path(p) for p in planner['parameters'] if isinstance(p, str)]
        assert all(p.is_file() for p in files)

        expected = {
            'ego_planner_2d_go2': 'planner.yaml',
            'ego_planner_3d_go2': 'planner.yaml',
            'cmu_planner_go2': 'local_planner.yaml',
        }
        if world == 'floor.world':
            expected['ego_planner_2d_go2'] = 'planner_floor.yaml'
            expected['cmu_planner_go2'] = (
                'local_planner_floor_fixed.yaml' if fixed else 'local_planner_floor.yaml'
            )
        elif world:
            expected['ego_planner_3d_go2'] = 'planner_flat.yaml'

        if package in expected:
            assert files[-1].name == expected[package]


def test_explicit_override_and_disabled_local_stage(tmp_path):
    core = load_launch('nav_core', 'nav_core.launch.py')
    settings = yaml.safe_load(
        (Path(get_package_share_directory('nav_core')) / 'config/nav_core.yaml').read_text()
    )
    settings.update(
        global_planner=False,
        local_planner=False,
        plan_optimizer=False,
        controller='pid_go2_controller',
    )
    config = tmp_path / 'nav_core.yaml'
    config.write_text(yaml.safe_dump(settings))
    context = launch_context(core, config=str(config))
    assert 'terrain' not in context.launch_configurations
    sim = load_launch('nav_core', 'nav_core_sim_go2.launch.py')
    values = dict(config=str(config), world='floor.world', planner_config='')
    modules = sim['selected_modules'](settings)
    assert sim['simulation_planner_config'](values.get, modules) == ''
    values['planner_config'] = '/tmp/explicit.yaml'
    assert sim['simulation_planner_config'](values.get, modules) == values['planner_config']
    core['setup'].__globals__['Node'] = dict
    nodes = core['setup'](context)
    assert not any(isinstance(a, core['IncludeLaunchDescription']) for a in nodes)
    (task,) = [n for n in nodes if isinstance(n, dict) and n['executable'] == 'nav_core']
    switches = task['parameters'][-1]
    assert not any(
        switches[k] for k in ('use_global_planner', 'use_local_planner', 'use_plan_optimizer')
    )


@pytest.mark.parametrize(
    'key, selection',
    [
        ('global_planner', True),
        ('local_planner', 'unknown_planner'),
        ('plan_optimizer', 'unknown_optimizer'),
        ('controller', False),
    ],
)
def test_invalid_selection_rejected_by_both_launches(tmp_path, key, selection):
    settings = {'controller': 'pid_go2_controller'}
    settings[key] = selection
    config = tmp_path / 'invalid.yaml'
    config.write_text(yaml.safe_dump(settings))

    for name in ('nav_core.launch.py', 'nav_core_sim_go2.launch.py'):
        module = load_launch('nav_core', name)
        context = launch_context(module, config=str(config))
        with pytest.raises(ValueError, match=key):
            module['setup'](context)


@pytest.mark.parametrize('mode', ['nav', 'mapping'])
def test_simulator_shares_configured_interfaces(tmp_path, mode):
    interfaces = {
        'cmd_vel_topic': '/test/velocity',
        'raw_cloud_topic': '/test/points',
        'lidar_frame': 'test_lidar',
    }
    config = tmp_path / 'go2.yaml'
    settings = {'controller': 'pid_go2_controller', 'interfaces': interfaces}
    config.write_text(yaml.safe_dump(settings))

    sim = load_launch('nav_core', 'nav_core_sim_go2.launch.py')
    sim['setup'].__globals__.update(
        Node=dict,
        PythonLaunchDescriptionSource=str,
        IncludeLaunchDescription=lambda path, launch_arguments: (path, dict(launch_arguments)),
        gazebo_action=lambda value: None,
    )
    actions = sim['setup'](launch_context(sim, config=str(config), mode=mode))
    includes = {Path(a[0]).name: a[1] for a in actions if isinstance(a, tuple)}
    spawn_args = includes['spawn.launch.py']
    assert interfaces.items() <= spawn_args.items()

    if mode == 'nav':
        assert interfaces.items() <= includes['nav_core.launch.py'].items()
    else:
        keyboard = load_launch('go2_sim', 'keyboard.launch.py')
        keyboard['generate_launch_description'].__globals__['Node'] = dict
        context = launch_context(keyboard, **includes['keyboard.launch.py'])
        actions = keyboard['generate_launch_description']().entities
        (node,) = [a for a in actions if isinstance(a, dict)]
        remaps = dict(node['remappings'])
        assert remaps['cmd_vel'].perform(context) == spawn_args['cmd_vel_topic']

    spawn = load_launch('go2_sim', 'spawn.launch.py')
    spawn['setup'].__globals__['Node'] = dict
    context = launch_context(spawn, **spawn_args)
    nodes = spawn['setup'](context)
    for name in ('sensors_lidar', 'locomotion.py'):
        (node,) = [n for n in nodes if n.get('name', n['executable']) == name]
        frame = node['parameters'][-1]['lidar_frame']
        assert frame.perform(context) == interfaces['lidar_frame']
