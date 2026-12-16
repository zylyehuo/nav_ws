"""SCAN-Planner adapter for the common nav planner contract."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    val = lambda key: LaunchConfiguration(key).perform(context)
    config = val('planner_config') or str(
        Path(get_package_share_directory('scan_planner_go2')) / 'config/planner.yaml'
    )
    trace = os.environ.get('NAV_PLANNER_TRACE_DIR')
    diagnostics = {'manager.debug_spline_stages_file': str(Path(trace) / 'stages.jsonl')} if trace else {}
    height = float(val('body_height'))
    return [
        Node(
            package='scan_planner_go2',
            executable='local_planner',
            output='screen',
            parameters=[
                config,
                {
                    **diagnostics,
                    'use_sim_time': val('use_sim_time') == 'true',
                    'fsm.navi_mode': 3 if val('use_reference_path') == 'true' else 1,
                    'grid_map.frame_id': val('global_frame'),
                    'grid_map.cloud_is_world': val('cloud_is_world') == 'true',
                    'grid_map.body_height': height,
                    'grid_map.ground_height': -height,
                },
            ],
            remappings=[
                ('raw_cloud', val('raw_cloud_topic')),
                ('imu', val('imu_topic')),
                ('body_pose', val('odom_topic')),
                ('sensor_pose', val('sensor_pose_topic')),
                ('cloud', val('cloud_topic')),
                ('/tf', val('tf_topic')),
                ('/tf_static', val('tf_static_topic')),
                ('/global_plan', val('global_plan_topic')),
                ('/local_plan', val('local_plan_topic')),
                ('/opt_plan', val('opt_plan_topic')),
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(k, default_value=v)
            for k, v in [
                ('use_sim_time', 'false'),
                ('use_reference_path', 'false'),
                ('body_height', '0.3'),
                ('planner_config', ''),
                ('global_frame', 'map'),
                ('cloud_is_world', 'true'),
                ('odom_topic', '/nav/odom'),
                ('sensor_pose_topic', '/lio/cloud_odom'),
                ('cloud_topic', '/lio/cloud_world'),
                ('raw_cloud_topic', '/utlidar/cloud'),
                ('imu_topic', '/utlidar/imu'),
                ('tf_topic', '/tf'),
                ('tf_static_topic', '/tf_static'),
                ('global_plan_topic', '/global_plan'),
                ('local_plan_topic', '/local_plan'),
                ('opt_plan_topic', '/opt_plan'),
            ]
        ]
        + [OpaqueFunction(function=setup)]
    )
