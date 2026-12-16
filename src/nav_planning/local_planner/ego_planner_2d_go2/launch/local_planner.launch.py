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
    if v('cloud_is_world').lower() != 'true':
        raise ValueError('EGO-Planner-2D requires registered world-frame cloud')
    profile = 'planner_floor.yaml' if v('terrain') == 'floor' else 'planner.yaml'
    return [
        Node(
            package='ego_planner_2d_go2',
            executable='local_planner',
            output='screen',
            parameters=[
                v('planner_config')
                or str(
                    Path(get_package_share_directory('ego_planner_2d_go2')) / 'config' / profile
                )
            ]
            + [
                {
                    'use_sim_time': v('use_sim_time').lower() == 'true',
                    'global_frame': v('global_frame'),
                    **({'debug_input_directory': str(Path(trace) / 'solver_inputs')} if trace else {}),
                    'use_reference_path': v('use_reference_path').lower() == 'true',
                    'body_height': float(v('body_height')),
                }
            ],
            remappings=[
                ('raw_cloud', v('raw_cloud_topic')),
                ('imu', v('imu_topic')),
                ('odom', v('odom_topic')),
                ('cloud', v('cloud_topic')),
                ('local_plan', v('local_plan_topic')),
                ('global_plan', v('global_plan_topic')),
            ],
        )
    ]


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
