from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    v = lambda k: LaunchConfiguration(k).perform(context)
    # Elevation mapping consumes the sensor scan, not the localization scan
    # after feature filtering. Its native sensor processor uses localization TF
    # at the scan stamp to transform into map; no simulation truth is used.
    config = v('planner_config') or str(
        Path(get_package_share_directory('art_planner_go2')) / 'config/planner.yaml'
    )
    with open(config, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    parameters = next(iter(data.values()))['ros__parameters']
    learned = parameters.get('planner_mode', 'lazy_prm_star_min_update') == 'prm_motion_cost'
    cost_nodes = (
        [
            Node(
                package='art_planner_go2',
                executable='cost_query_server.py',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': v('use_sim_time').lower() == 'true',
                        'device': parameters.get('motion_cost_device', 'cuda'),
                    }
                ],
            )
        ]
        if learned
        else []
    )
    return cost_nodes + [
        Node(
            package='art_planner_go2',
            executable='elevation_mapping',
            name='art_elevation_mapping',
            output='screen',
            parameters=[
                str(Path(get_package_share_directory('art_planner_go2')) / 'config/elevation.yaml'),
                {
                    'use_sim_time': v('use_sim_time').lower() == 'true',
                    'map_frame_id': v('global_frame'),
                    'init_submap_height_offset': -float(v('body_height')),
                    'robot_odom_topic': v('odom_topic'),
                    'lidar.topic': v('raw_cloud_topic'),
                    'lidar.sensor_processor.sensor_frame': '',  # Read PointCloud2.header.frame_id.
                    'robot_base_frame_id': v('robot_base_frame'),
                    'track_point_frame_id': v('robot_base_frame'),
                    'target_frame_init_submap': v('robot_base_frame'),
                },
            ],
            remappings=[
                ('raw_cloud', v('raw_cloud_topic')),
                ('imu', v('imu_topic')),
                ('/tf', v('tf_topic')),
                ('/tf_static', v('tf_static_topic')),
            ],
        ),
        Node(
            package='art_planner_go2',
            executable='local_planner',
            output='screen',
            parameters=[
                v('planner_config')
                or str(Path(get_package_share_directory('art_planner_go2')) / 'config/planner.yaml')
            ]
            + [
                {
                    'use_sim_time': v('use_sim_time').lower() == 'true',
                    'global_frame': v('global_frame'),
                    'body_height': float(v('body_height')),
                    'use_reference_path': v('use_reference_path').lower() == 'true',
                }
            ],
            remappings=[
                ('raw_cloud', v('raw_cloud_topic')),
                ('imu', v('imu_topic')),
                ('odom', v('odom_topic')),
                ('elevation_map', '/art/elevation_map'),
                ('local_plan', v('local_plan_topic')),
                ('global_plan', v('global_plan_topic')),
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(k, default_value=v)
            for k, v in {
                'use_sim_time': 'false',
                'robot_base_frame': 'base_link',
                'tf_topic': '/tf',
                'tf_static_topic': '/tf_static',
                'global_frame': 'map',
                'body_height': '0.3',
                'terrain': 'flat',
                'planner_config': '',
                'use_reference_path': 'false',
                'cloud_is_world': 'true',
                'odom_topic': '/nav/odom',
                'raw_cloud_topic': '/utlidar/cloud',
                'lidar_frame': 'utlidar_lidar',
                'imu_topic': '/utlidar/imu',
                'cloud_topic': '/lio/cloud_world',
                'local_plan_topic': '/local_plan',
                'global_plan_topic': '/global_plan',
            }.items()
        ]
        + [OpaqueFunction(function=setup)]
    )
