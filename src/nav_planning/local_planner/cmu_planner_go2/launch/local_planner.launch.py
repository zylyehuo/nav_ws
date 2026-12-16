import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    trace = os.environ.get('NAV_PLANNER_TRACE_DIR')
    v = lambda k: LaunchConfiguration(k).perform(context)
    share = Path(get_package_share_directory('cmu_planner_go2'))
    if v('cloud_is_world').lower() != 'true':
        raise ValueError('This planner requires registered world-frame cloud')
    override = v('planner_config')
    if not override and v('terrain') == 'floor':
        suffix = '_fixed' if v('use_reference_path').lower() == 'true' else ''
        override = str(share / 'config' / f'local_planner_floor{suffix}.yaml')
    nodes = []
    for exe in ('terrain_analysis', 'local_planner'):
        params = [str(share / 'config' / f'{exe}.yaml')]
        if override and exe == 'local_planner':
            params.append(override)
        params.append(
            {'use_sim_time': v('use_sim_time').lower() == 'true', 'global_frame': v('global_frame')}
        )
        if exe == 'local_planner':
            params.append(
                {
                    **({'debug_input_file': str(Path(trace) / 'primitive_query')} if trace else {}),
                    'use_reference_path': v('use_reference_path').lower() == 'true',
                    'pathFolder': str(share / 'paths'),
                    'global_frame': v('global_frame'),
                }
            )
        nodes.append(
            Node(
                package='cmu_planner_go2',
                executable=exe,
                output='screen',
                parameters=params,
                remappings=[
                    ('raw_cloud', v('raw_cloud_topic')),
                    ('imu', v('imu_topic')),
                    ('odom', v('odom_topic')),
                    ('cloud', v('cloud_topic')),
                    ('local_plan', v('local_plan_topic')),
                    ('global_plan', v('global_plan_topic')),
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(k, default_value=v)
            for k, v in {
                'use_sim_time': 'false',
                'global_frame': 'map',
                'body_height': '0.3',
                'terrain': 'flat',
                'planner_config': '',
                'use_reference_path': 'false',
                'cloud_is_world': 'true',
                'odom_topic': '/nav/odom',
                'raw_cloud_topic': '/utlidar/cloud',
                'imu_topic': '/utlidar/imu',
                'cloud_topic': '/lio/cloud_world',
                'local_plan_topic': '/local_plan',
                'global_plan_topic': '/global_plan',
            }.items()
        ]
        + [OpaqueFunction(function=setup)]
    )
