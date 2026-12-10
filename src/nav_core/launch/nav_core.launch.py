# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
"""Algorithm-independent task orchestration and visualization."""
from pathlib import Path
import yaml
import math
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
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


def interface_values(context):
    config = Path(LaunchConfiguration('config').perform(context))
    configured = yaml.safe_load(config.read_text()).get('interfaces', {})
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
        'scan_planner_go2': {'launch': 'local_planner.launch.py'},
        'ego_planner_2d_go2': {'launch': 'local_planner.launch.py'},
        **{
            name: {'launch': 'local_planner.launch.py'}
            for name in ('ego_planner_3d_go2', 'art_planner_go2', 'cmu_planner_go2')
        },
    },
    'optimizer': {},  # Register only genuinely independent path post-processors.
    'controller': {
        'pid_go2_controller': {
            'config': 'config/controllers.yaml',
            'remappings': [('body_pose', '/odom'), ('cmd_vel', '/controller/cmd_vel')],
        },
    },
}


def setup(context):
    share = Path(get_package_share_directory('nav_core'))

    def launch_value(key):
        return LaunchConfiguration(key).perform(context)

    with open(launch_value('config')) as stream:
        modules = yaml.safe_load(stream)

    interfaces = interface_values(context)

    def value(key):
        configured_value = interfaces[key] if key in interfaces else launch_value(key)
        if key == 'robot_base_frame' and not configured_value:
            return modules.get('odom_robo', {}).get('child_frame_id', 'base_link')
        return configured_value

    registry = IMPLEMENTATIONS
    global_planner = modules.get('global_planner', False)
    local_planner = modules.get('local_planner', False)
    optimizer = modules.get('plan_optimizer', False)
    goal_tolerance = modules.get('goal_tolerance', 0.20)
    if (
        type(goal_tolerance) not in (int, float)
        or not math.isfinite(goal_tolerance)
        or goal_tolerance <= 0
    ):
        raise ValueError('goal_tolerance must be a finite, positive distance in metres')

    def resolve(stage, name):
        if not isinstance(name, str) or name not in registry.get(stage, {}):
            raise ValueError(f'Unregistered {stage} implementation: {name!r}')
        return {'package': name, 'executable': name, **registry[stage][name]}

    local = resolve('local', local_planner) if local_planner is not False else None
    controller = modules.get('controller')
    if not isinstance(controller, str) or controller == 'auto' or not controller.strip():
        raise ValueError(
            'controller is required: select a registered controller; disabling is not supported'
        )
    controller_spec = resolve('controller', controller)
    # Controller overrides are selected independently of the planning stages.
    controller_config = modules.get('controller_config')
    if controller_config:
        profile = Path(launch_value('config')).resolve().parent / controller_config
        if not profile.is_file():
            raise ValueError(f'Controller parameter file does not exist: {profile}')
        controller_spec['parameter_files'] = [str(profile)]
    common = {'use_sim_time': value('use_sim_time').lower() == 'true'}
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
    remaps = list(topics.items())

    def substitute(v):
        return yaml.safe_load(value(v[1:])) if isinstance(v, str) and v.startswith('$') else v

    def module_node(spec, extra=None):
        params = []
        if 'config' in spec:
            params.append(str(Path(get_package_share_directory(spec['package'])) / spec['config']))
        params.extend(spec.get('parameter_files', []))
        params.extend(
            [common, {k: substitute(v) for k, v in spec.get('parameters', {}).items()}, extra or {}]
        )
        own = [(a, topics.get(b, b)) for a, b in spec.get('remappings', [])]
        overridden = {'/' + a.lstrip('/') for a, b in own}
        return Node(
            package=spec['package'],
            executable=spec['executable'],
            output='screen',
            parameters=params,
            remappings=own + [r for r in remaps if r[0] not in overridden],
        )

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
                    'use_global_planner': global_planner is not False,
                    'use_local_planner': local is not None,
                    'goal_tolerance': float(goal_tolerance),
                    'goal_dimensions': 3,  # Task goals keep XYZ semantics for every planner.
                    'use_plan_optimizer': optimizer is not False,
                },
            ],
        )
    ]
    transform = modules.get('odom_robo', {})
    if transform.get('enabled', False):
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
    if global_planner is not False:
        spec = resolve('global', global_planner)
        if value('global_planner_config'):
            spec['parameter_files'] = [value('global_planner_config')]
        nodes.append(module_node(spec))
    if local:
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(
                        Path(get_package_share_directory(local['package']))
                        / 'launch'
                        / local['launch']
                    )
                ),
                launch_arguments={
                    'use_sim_time': value('use_sim_time'),
                    'use_reference_path': str(global_planner is not False).lower(),
                    'planner_config': value('planner_config'),
                    'body_height': value('body_height'),
                    **{k: value(k) for k in INTERFACE_DEFAULTS},
                }.items(),
            )
        )
    if optimizer is not False:
        nodes.append(module_node(resolve('optimizer', optimizer)))
    nodes.append(module_node(controller_spec))
    rviz_config = str(share / 'rviz/nav_core.rviz')
    viewer_args = [
        '--gpu-rendering' if value('rviz_gpu').lower() == 'true' else '--cpu-rendering',
        '--show-robot-model'
        if value('rviz_robot_model').lower() == 'true'
        else '--hide-robot-model',
        '--show-tf' if value('rviz_tf').lower() == 'true' else '--hide-tf',
    ]
    if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp' and not os.environ.get(
        'CYCLONEDDS_URI'
    ):
        nodes.insert(
            0, SetEnvironmentVariable('CYCLONEDDS_URI', (share / 'config/cyclonedds.xml').as_uri())
        )
    nodes.append(
        Node(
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
                    'configuration.global_planner': "关闭"
                    if global_planner is False
                    else global_planner,
                    'configuration.local_planner': "关闭"
                    if local_planner is False
                    else local_planner,
                    'configuration.plan_optimizer': "关闭" if optimizer is False else optimizer,
                    'configuration.controller': controller,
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
    )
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
