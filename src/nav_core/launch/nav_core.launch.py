# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
"""Algorithm-independent task orchestration and visualization."""
import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def interface_defaults():
    """Read defaults from the same editable YAML as module selections."""
    config = Path(get_package_share_directory('nav_core')) / 'config/nav_core.yaml'
    defaults = {
        'robot_base_frame': '',
        'robot_description_topic': '/robot_description',
        'pose_source': 'odom',
        'odom_topic': '/nav/odom',
        'tf_topic': '/tf',
        'tf_static_topic': '/tf_static',
        'goal_topic': '/goal_pose',
        'global_plan_topic': '/global_plan',
        'local_plan_topic': '/local_plan',
        'opt_plan_topic': '/opt_plan',
        'controller_cmd_topic': '/controller/cmd_vel',
    }
    defaults.update(yaml.safe_load(config.read_text()).get('interfaces', {}))
    return defaults


INTERFACE_DEFAULTS = interface_defaults()


def load_config(context):
    path = Path(LaunchConfiguration('config').perform(context))
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or not isinstance(config.get('interfaces', {}), dict):
        raise ValueError(f'Expected a navigation configuration with named interfaces in {path}')
    return config


def interface_values(context, config):
    configured = config.get('interfaces', {})
    values = {}
    for key, default in INTERFACE_DEFAULTS.items():
        override = LaunchConfiguration(key).perform(context)
        # The selected YAML owns common interfaces; launch values are fallbacks only.
        value = configured[key] if key in configured else (override or default)
        values[key] = str(value).lower() if isinstance(value, bool) else str(value)
    return values


# Internal launch wiring. A selection names its package and executable by default.
# Register a new implementation here once; runtime choices stay in nav_core.yaml.
IMPLEMENTATIONS = {
    'global': {
        'fixed_route_planner': {
            'config': 'config/route.yaml',
            'parameters': {'frame_id': '$global_frame'},
        }
    },
    'local': {
        name: {'launch': 'local_planner.launch.py'}
        for name in (
            'scan_planner_go2',
            'ego_planner_2d_go2',
            'ego_planner_3d_go2',
            'art_planner_go2',
            'cmu_planner_go2',
        )
    },
    'optimizer': {},  # Register only genuinely independent path post-processors.
    'controller': {
        'pid_go2_controller': {
            'config': 'config/controllers.yaml',
            'remappings': [('body_pose', '/odom'), ('cmd_vel', '/controller/cmd_vel')],
        },
    },
}


def selected_modules(config):
    """Resolve optional stages and the required controller before starting any nodes."""
    selected = {}
    for stage, key in (
        ('global', 'global_planner'),
        ('local', 'local_planner'),
        ('optimizer', 'plan_optimizer'),
        ('controller', 'controller'),
    ):
        name = config.get(key, False)
        if name is False and stage != 'controller':
            selected[stage] = None
            continue

        implementations = IMPLEMENTATIONS[stage]
        if not isinstance(name, str) or name not in implementations:
            raise ValueError(f'Unregistered {stage} implementation for {key}: {name!r}')

        selected[stage] = {
            'package': name,
            'executable': name,
            **implementations[name],
        }

    return selected


def topic_remappings(value):
    topics = {
        '/odom': value('odom_topic'),
        '/sensor_pose': value('sensor_pose_topic'),
        '/lidar_points': value('cloud_topic'),
        '/raw_cloud': value('raw_cloud_topic'),
        '/imu': value('imu_topic'),
        '/global_plan': value('global_plan_topic'),
        '/local_plan': value('local_plan_topic'),
        '/opt_plan': value('opt_plan_topic'),
        '/pause': value('pause_topic'),
        '/emergency_stop': value('emergency_stop_topic'),
        '/cmd_vel': value('cmd_vel_topic'),
        '/controller/cmd_vel': value('controller_cmd_topic'),
        '/map': value('occupancy_map_topic'),
        '/goal_pose': value('goal_topic'),
        '/tf': value('tf_topic'),
        '/tf_static': value('tf_static_topic'),
    }
    for stage in ("global_plan", "local_plan", "opt_plan"):
        topics["/" + stage + "/visualization"] = value(stage + "_topic") + "/visualization"
    topics['/global_plan/points'] = value('global_plan_topic') + '/points'
    return topics


def odometry_nodes(transform, value, common):
    if not transform.get('enabled', False):
        return []

    nodes = []
    parent = transform['frame_id']
    child = transform['child_frame_id']
    xyz = transform['translation']
    rpy = transform['rotation_rpy']
    if not parent or not child or parent == child or child != value('robot_base_frame'):
        raise ValueError(
            'TF requires distinct frames and child_frame_id must equal robot_base_frame'
        )
    if len(xyz) != 3 or len(rpy) != 3 or not all(math.isfinite(float(x)) for x in xyz + rpy):
        raise ValueError('Extrinsics require three finite translation and RPY values')
    if value('localization_odom_topic') == value('odom_topic'):
        raise ValueError('Localization input and robot odometry output must differ')
    nodes.append(
        Node(
            package='nav_core',
            executable='odom_robo',
            output='screen',
            parameters=[
                common,
                {
                    'frame_id': parent,
                    'child_frame_id': child,
                    'translation': [float(x) for x in xyz],
                    'rotation_rpy': [float(x) for x in rpy],
                },
            ],
            remappings=[
                ('localization_odom', value('localization_odom_topic')),
                ('robot_odom', value('odom_topic')),
            ],
        )
    )
    if transform.get('publish_tf', True):
        nodes.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='odom_robo_tf',
                parameters=[common],
                arguments=[
                    '--frame-id',
                    parent,
                    '--child-frame-id',
                    child,
                    '--x',
                    str(xyz[0]),
                    '--y',
                    str(xyz[1]),
                    '--z',
                    str(xyz[2]),
                    '--roll',
                    str(rpy[0]),
                    '--pitch',
                    str(rpy[1]),
                    '--yaw',
                    str(rpy[2]),
                ],
                remappings=[
                    ('/tf', value('tf_topic')),
                    ('/tf_static', value('tf_static_topic')),
                ],
            )
        )
    return nodes


def rviz_node(context, share, value, common, remaps, config):
    rviz_config = str(share / 'rviz/nav_core.rviz')
    viewer_args = [
        '--gpu-rendering' if value('rviz_gpu').lower() == 'true' else '--cpu-rendering',
        '--show-robot-model'
        if value('rviz_robot_model').lower() == 'true'
        else '--hide-robot-model',
        '--show-tf' if value('rviz_tf').lower() == 'true' else '--hide-tf',
    ]
    return Node(
        package='rviz_plugins',
        executable='nav_rviz',
        name='nav_rviz',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=viewer_args
        + ['-d', rviz_config]
        + (
            ['-f', value('rviz_frame')]
            if context.launch_configurations.get('rviz_frame', '')
            else []
        ),
        parameters=[
            common,
            {
                f'configuration.{name}': '关闭'
                if config.get(name, False) is False
                else config[name]
                for name in ('global_planner', 'local_planner', 'plan_optimizer', 'controller')
            },
        ],
        remappings=[
            ('/robot_description', value('robot_description_topic')),
            ('/lidar_points', value('raw_cloud_topic')),
            ('/lio/cloud_world', value('cloud_topic')),
            ('/lio/global_map', value('map_cloud_topic')),
            ('/lio/path', value('robot_path_topic')),
        ]
        + [(a, b) for a, b in remaps if a != '/lidar_points'],
    )


def module_node(spec, value, common, topics, config_override=''):
    """Apply package defaults, optional overrides and the shared ROS interfaces."""
    parameters = []
    if 'config' in spec:
        share = Path(get_package_share_directory(spec['package']))
        parameters.append(str(share / spec['config']))
    if config_override:
        parameters.append(config_override)

    # A frame name is a string, even if its spelling is also a YAML keyword.
    bindings = {}
    for key, setting in spec.get('parameters', {}).items():
        if isinstance(setting, str) and setting.startswith('$'):
            setting = value(setting[1:])
        bindings[key] = setting
    parameters.extend([common, bindings])

    # Package-specific ports take precedence over the shared topic names.
    ports = [
        (source, topics.get(target, target))
        for source, target in spec.get('remappings', [])
    ]
    overridden = {'/' + source.lstrip('/') for source, _ in ports}
    shared = [(source, target) for source, target in topics.items() if source not in overridden]

    return Node(
        package=spec['package'],
        executable=spec['executable'],
        output='screen',
        parameters=parameters,
        remappings=ports + shared,
    )


def setup(context):
    share = Path(get_package_share_directory('nav_core'))

    def launch_value(key):
        return LaunchConfiguration(key).perform(context)

    config = load_config(context)
    modules = selected_modules(config)
    interfaces = interface_values(context, config)

    def value(key):
        configured_value = interfaces[key] if key in interfaces else launch_value(key)
        if key == 'robot_base_frame' and not configured_value:
            return config.get('odom_robo', {}).get('child_frame_id', 'base_link')
        return configured_value

    global_planner = modules['global']
    local = modules['local']
    optimizer = modules['optimizer']

    goal_tolerance = config.get('goal_tolerance', 0.20)
    if (
        type(goal_tolerance) not in (int, float)
        or not math.isfinite(goal_tolerance)
        or goal_tolerance <= 0
    ):
        raise ValueError('goal_tolerance must be a finite, positive distance in metres')

    common = {'use_sim_time': value('use_sim_time').lower() == 'true'}
    topics = topic_remappings(value)
    remaps = list(topics.items())

    nodes = [
        Node(
            package='nav_core',
            executable='nav_core',
            output='screen',
            remappings=remaps,
            parameters=[
                common,
                {
                    'frame_id': value('global_frame'),
                    'robot_base_frame': value('robot_base_frame'),
                    'pose_source': value('pose_source'),
                    'use_global_planner': global_planner is not None,
                    'use_local_planner': local is not None,
                    'goal_tolerance': float(goal_tolerance),
                    'goal_dimensions': 3,  # Task goals keep XYZ semantics for every planner.
                    'use_plan_optimizer': optimizer is not None,
                },
            ],
        )
    ]
    nodes.extend(odometry_nodes(config.get('odom_robo', {}), value, common))

    if global_planner is not None:
        nodes.append(
            module_node(global_planner, value, common, topics, value('global_planner_config'))
        )

    if local is not None:
        share_local = Path(get_package_share_directory(local['package']))
        launch_file = share_local / 'launch' / local['launch']
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_file)),
                launch_arguments={
                    'use_sim_time': value('use_sim_time'),
                    'use_reference_path': str(global_planner is not None).lower(),
                    'planner_config': value('planner_config'),
                    'body_height': value('body_height'),
                    **{k: value(k) for k in INTERFACE_DEFAULTS},
                }.items(),
            )
        )

    if optimizer is not None:
        nodes.append(module_node(optimizer, value, common, topics))

    nodes.append(module_node(modules['controller'], value, common, topics))

    if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp' and not os.environ.get(
        'CYCLONEDDS_URI'
    ):
        nodes.insert(
            0, SetEnvironmentVariable('CYCLONEDDS_URI', (share / 'config/cyclonedds.xml').as_uri())
        )
    nodes.append(rviz_node(context, share, value, common, remaps, config))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('nav_core'))
    return LaunchDescription(
        [SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")]
        + [
            DeclareLaunchArgument(k, default_value=v)
            for k, v in [
                ('rviz', 'true'),
                ('rviz_frame', ''),
                ('rviz_gpu', 'false'),
                ('rviz_robot_model', 'false'),
                ('rviz_tf', 'true'),
                ('body_height', '0.3'),
                ('use_sim_time', 'false'),
                ('config', str(share / 'config/nav_core.yaml')),
                ('planner_config', ''),
                ('global_planner_config', ''),
            ]
        ]
        + [DeclareLaunchArgument(k, default_value='') for k in INTERFACE_DEFAULTS]
        + [OpaqueFunction(function=setup)]
    )
