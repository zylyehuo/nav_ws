# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
"""Start Gazebo and Go2 with the shared nav pipeline or mapping keyboard."""
import os
import runpy
import shlex
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

# Use the same interface defaults and YAML overrides as the standalone navigation launch.
_navigation = runpy.run_path(
    str(Path(get_package_share_directory('nav_core')) / 'launch/nav_core.launch.py')
)
INTERFACE_DEFAULTS = _navigation['INTERFACE_DEFAULTS']
load_config = _navigation['load_config']
interface_values = _navigation['interface_values']
selected_modules = _navigation['selected_modules']


def gazebo_action(value):
    world = value('world')
    if not Path(world).is_file():
        raise FileNotFoundError(world)
    args = '-r -v 2 ' + ('' if value('gui').lower() == 'true' else '-s ') + shlex.quote(world)
    # Keep the Fortress ABI compatibility and EGL selection local to Gazebo.
    # Never preload them into ROS nodes, localization or RViz.
    compatibility = str(Path(get_package_prefix('go2_sim')) / 'lib/libfortress_serialization.so')
    if not Path(compatibility).is_file():
        raise FileNotFoundError(f"Build go2_sim first: {compatibility}")
    gazebo_actions = [
        SetEnvironmentVariable(
            'LD_PRELOAD', ' '.join(filter(None, [compatibility, os.environ.get('LD_PRELOAD', '')]))
        )
    ]
    nvidia_egl = Path('/usr/share/glvnd/egl_vendor.d/10_nvidia.json')
    if (
        value('software_rendering').lower() != 'true'
        and nvidia_egl.is_file()
        and Path('/sys/module/nvidia').exists()
        and not os.environ.get('__EGL_VENDOR_LIBRARY_FILENAMES')
    ):
        gazebo_actions.append(
            SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', str(nvidia_egl))
        )
    gazebo_actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': args, 'on_exit_shutdown': 'true'}.items(),
        )
    )
    return GroupAction(actions=gazebo_actions, scoped=True)


def spawn_go2(value):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory('go2_sim')) / 'launch/spawn.launch.py')
        ),
        launch_arguments={
            key: value(key)
            for key in [
                'locomotion',
                'terrain_assist',
                'world_name',
                'x',
                'y',
                'z',
                'yaw',
                'cmd_vel_topic',
                'robot_description_topic',
                'raw_cloud_topic',
                'lidar_frame',
                'imu_topic',
                'imu_frame',
                'tf_topic',
                'tf_static_topic',
                'lidar_rate',
                'imu_rate',
            ]
        }.items(),
    )


def simulation_planner_config(value, modules):
    # Only the Gazebo launch knows about the bundled worlds. Standalone
    # navigation keeps each package's default and its explicit override.
    explicit = value('planner_config')
    world = Path(value('world')).name
    if explicit or world not in ('100.world', '300.world', '500.world', 'floor.world'):
        return explicit

    local = modules['local']
    if local is None:
        return ''

    folder = Path(get_package_share_directory(local['package'])) / 'config'
    suffix = 'floor' if world == 'floor.world' else 'flat'
    names = [f'planner_{suffix}.yaml', f'local_planner_{suffix}.yaml']
    global_planner = modules['global']
    if global_planner and global_planner['package'] == 'fixed_route_planner':
        names.insert(0, f'local_planner_{suffix}_fixed.yaml')

    for name in names:
        path = folder / name
        if path.is_file():
            return str(path)
    return ''


def setup(context):
    config = load_config(context)
    interfaces = interface_values(context, config)

    def value(key):
        if key in interfaces:
            return interfaces[key]
        setting = LaunchConfiguration(key).perform(context)
        if key == 'terrain_assist' and setting == 'auto':
            return 'true' if Path(value('world')).name == 'floor.world' else 'false'
        return setting

    mode = value('mode')
    if mode not in ('mapping', 'nav'):
        raise ValueError('mode must be mapping or nav')

    robot = value('robot')
    if robot not in ('go2', 'none'):
        raise ValueError('robot must be go2 or none')

    rviz_frame = value('rviz_frame')  # Empty: respect Fixed Frame in nav_core.rviz.
    actions = []
    if value('software_rendering').lower() == 'true':
        actions.append(SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'))
    actions.append(gazebo_action(value))

    if robot == 'go2':
        actions.append(spawn_go2(value))

    if mode == 'mapping':
        actions.append(
            Node(
                package='rviz_plugins',
                executable='nav_rviz',
                name='nav_rviz',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=[
                    '--gpu-rendering' if value('rviz_gpu').lower() == 'true' else '--cpu-rendering',
                    '--show-robot-model'
                    if value('rviz_robot_model').lower() == 'true'
                    else '--hide-robot-model',
                    '--show-tf' if value('rviz_tf').lower() == 'true' else '--hide-tf',
                    '-d',
                    str(Path(get_package_share_directory('nav_core')) / 'rviz/nav_core.rviz'),
                ]
                + (['-f', rviz_frame] if rviz_frame else []),
                parameters=[{'use_sim_time': True}],
                remappings=[
                    ('/robot_description', value('robot_description_topic')),
                    ('/lidar_points', value('raw_cloud_topic')),
                    ('/lio/cloud_world', value('cloud_topic')),
                    ('/lio/global_map', value('map_cloud_topic')),
                    ('/lio/path', value('robot_path_topic')),
                    ('/tf', value('tf_topic')),
                    ('/tf_static', value('tf_static_topic')),
                ],
            )
        )
        if robot == 'go2':
            go2_share = Path(get_package_share_directory('go2_sim'))
            keyboard = go2_share / 'launch/keyboard.launch.py'
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(keyboard)),
                    launch_arguments={'cmd_vel_topic': value('cmd_vel_topic')}.items(),
                )
            )
    else:
        modules = selected_modules(config)
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(Path(get_package_share_directory('nav_core')) / 'launch/nav_core.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'body_height': LaunchConfiguration('body_height'),
                    'rviz': LaunchConfiguration('rviz'),
                    'rviz_gpu': LaunchConfiguration('rviz_gpu'),
                    'rviz_robot_model': LaunchConfiguration('rviz_robot_model'),
                    'rviz_tf': LaunchConfiguration('rviz_tf'),
                    'rviz_frame': rviz_frame,
                    'config': LaunchConfiguration('config'),
                    'planner_config': simulation_planner_config(value, modules),
                    'global_planner_config': LaunchConfiguration('global_planner_config'),
                    **{k: value(k) for k in INTERFACE_DEFAULTS},
                }.items(),
            )
        )
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('nav_core'))
    return LaunchDescription(
        [SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")]
        + [
            DeclareLaunchArgument('rviz', default_value='true'),
            DeclareLaunchArgument('rviz_gpu', default_value='true'),
            DeclareLaunchArgument('rviz_robot_model', default_value='true'),
            DeclareLaunchArgument('rviz_tf', default_value='true'),
            DeclareLaunchArgument('rviz_frame', default_value=''),
            DeclareLaunchArgument('lidar_rate', default_value='10.0'),
            DeclareLaunchArgument('imu_rate', default_value='200.0'),
            DeclareLaunchArgument(
                'locomotion', default_value='robot_lab', choices=['robot_lab', 'planar']
            ),
            DeclareLaunchArgument(
                'terrain_assist', default_value='auto', choices=['auto', 'true', 'false'],
                description='Use forward lidar to adapt the Go2 walking policy on uneven ground.',
            ),
            DeclareLaunchArgument('body_height', default_value='0.3'),
            DeclareLaunchArgument('mode', default_value='nav'),
            DeclareLaunchArgument('config', default_value=str(share / 'config/nav_core.yaml')),
            DeclareLaunchArgument('planner_config', default_value=''),
            DeclareLaunchArgument('global_planner_config', default_value=''),
            # default 仿真
            # DeclareLaunchArgument(
            #     'world',
            #     default_value=str(
            #         Path(get_package_share_directory('default_world')) / 'worlds/default.world'
            #     ),
            # ),
            # DeclareLaunchArgument('world_name', default_value='default'),
            # DeclareLaunchArgument('x', default_value='-21.0'),
            # DeclareLaunchArgument('y', default_value='0.0'),
            # DeclareLaunchArgument('z', default_value='0.34'),
            # DeclareLaunchArgument('yaw', default_value='0.0'),
            # floor 跨楼层仿真
            # DeclareLaunchArgument(
            #     'world',
            #     default_value=str(
            #         Path(get_package_share_directory('floor_world')) / 'worlds/floor.world'
            #     ),
            # ),
            # DeclareLaunchArgument('world_name', default_value='default'),
            # DeclareLaunchArgument('x', default_value='-5.3'),
            # DeclareLaunchArgument('y', default_value='6.5'),
            # DeclareLaunchArgument('z', default_value='0.40'),
            # DeclareLaunchArgument('yaw', default_value='-1.57079632679'),
            # 障碍物仿真
            DeclareLaunchArgument(
                'world',
                default_value=str(
                    Path(get_package_share_directory('obstacles_world')) / 'worlds/500.world'
                ),
            ),
            DeclareLaunchArgument('world_name', default_value='default'),
            DeclareLaunchArgument('x', default_value='-21.0'),
            DeclareLaunchArgument('y', default_value='0.0'),
            DeclareLaunchArgument('z', default_value='0.34'),
            DeclareLaunchArgument('yaw', default_value='0.0'),
            DeclareLaunchArgument('robot', default_value='go2'),
            DeclareLaunchArgument('gui', default_value='true'),
            DeclareLaunchArgument('software_rendering', default_value='false'),
            *[DeclareLaunchArgument(k, default_value='') for k in INTERFACE_DEFAULTS],
            OpaqueFunction(function=setup),
        ]
    )
