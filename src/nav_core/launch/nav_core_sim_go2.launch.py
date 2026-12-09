# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
"""Start Gazebo and Go2 with the shared nav pipeline or mapping keyboard."""
import os
import shlex
import runpy
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    GroupAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def interface_defaults():
    defaults = runpy.run_path(
        str(Path(get_package_share_directory('nav_core')) / 'launch/nav_core.launch.py')
    )['INTERFACE_DEFAULTS']
    return defaults


def setup(context):
    interface_module = runpy.run_path(
        str(Path(get_package_share_directory('nav_core')) / 'launch/nav_core.launch.py')
    )
    interfaces = interface_module['interface_values'](context)
    value = (
        lambda key: interfaces[key]
        if key in interfaces
        else LaunchConfiguration(key).perform(context)
    )
    mode = value("mode")
    if mode not in ("mapping", "nav"):
        raise ValueError("mode must be mapping or nav")
    rviz_frame = value('rviz_frame')  # Empty: respect Fixed Frame in nav_core.rviz.
    actions = []
    if value('software_rendering').lower() == 'true':
        actions.append(SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'))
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
    actions.append(GroupAction(actions=gazebo_actions, scoped=True))
    robot = value('robot')
    if robot == 'go2':
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(Path(get_package_share_directory('go2_sim')) / 'launch/spawn.launch.py')
                ),
                launch_arguments={
                    key: value(key)
                    for key in [
                        'locomotion',
                        'world_name',
                        'x',
                        'y',
                        'z',
                        'yaw',
                        'cmd_vel_topic',
                        'robot_description_topic',
                        'raw_cloud_topic',
                        'imu_topic',
                        'imu_frame',
                        'tf_topic',
                        'tf_static_topic',
                        'lidar_rate',
                        'imu_rate',
                    ]
                }.items(),
            )
        )
    elif robot != 'none':
        raise ValueError('robot must be go2 or none')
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
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(
                            Path(get_package_share_directory('go2_sim'))
                            / 'launch/keyboard.launch.py'
                        )
                    )
                )
            )
    else:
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
                    'planner_config': LaunchConfiguration('planner_config'),
                    'global_planner_config': LaunchConfiguration('global_planner_config'),
                    **{k: value(k) for k in interface_defaults()},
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
            *[DeclareLaunchArgument(k, default_value='') for k in interface_defaults()],
            OpaqueFunction(function=setup),
        ]
    )
