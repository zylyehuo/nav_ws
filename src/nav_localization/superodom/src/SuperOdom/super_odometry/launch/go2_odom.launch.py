"""Standalone, mapless Go2 LiDAR-IMU odometry."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('super_odometry'))
    defaults = {
        'use_sim_time': 'false',
        'init_mode': 'origin',
        'initial_pose_topic': '/initialpose',
        'config': str(share / 'config/go2.yaml'),
        'calibration_file': str(share / 'config/go2_calibration.yaml'),
        'global_frame': 'map',
        'imu_frame': 'imu',
        'odom_topic': '/lio/odom',
        'cloud_odom_topic': '/lio/cloud_odom',
        'registered_cloud_topic': '/lio/cloud_world',
        'map_cloud_topic': '/lio/global_map',
        'robot_path_topic': '/lio/path',
        'tf_topic': '/tf',
        'tf_static_topic': '/tf_static',
        'lidar_frame': 'utlidar_lidar',
    }
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    clock = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    common = [
        LaunchConfiguration('config'),
        {
            'use_sim_time': clock,
            'calibration_file': LaunchConfiguration('calibration_file'),
            'world_frame': LaunchConfiguration('global_frame'),
            'world_frame_rot': [LaunchConfiguration('global_frame'), '_rot'],
            'sensor_frame': LaunchConfiguration('lidar_frame'),
            'sensor_frame_rot': [LaunchConfiguration('lidar_frame'), '_rot'],
        },
    ]
    nodes = [
        Node(
            package='super_odometry',
            executable=exe,
            parameters=common,
            output='screen',
            remappings=[
                ('/tf', '/superodom/tf'),
                ('/tf_static', '/superodom/tf_static'),
                ('/superodom/registered_scan', '/superodom/registered_scan_native'),
                ('/superodom/laser_cloud_map', '/superodom/laser_cloud_map_native'),
            ],
        )
        for exe in ('feature_extraction_node', 'imu_preintegration_node', 'laser_mapping_node')
    ]
    nodes.append(
        Node(
            package='super_odometry',
            executable='odom_imu',
            output='screen',
            parameters=[
                {
                    'use_sim_time': clock,
                    'calibration_file': LaunchConfiguration('calibration_file'),
                    'imu_frame': LaunchConfiguration('imu_frame'),
                    'global_frame': LaunchConfiguration('global_frame'),
                    'init_mode': LaunchConfiguration('init_mode'),
                }
            ],
            remappings=[
                ('/initialpose', LaunchConfiguration('initial_pose_topic')),
                ('cloud_in', '/superodom/registered_scan_native'),
                ('cloud_out', LaunchConfiguration('registered_cloud_topic')),
                ('map_in', '/superodom/laser_cloud_map_native'),
                ('map_out', LaunchConfiguration('map_cloud_topic')),
                ('odom_in', '/superodom/state_estimation'),
                ('odom_out', LaunchConfiguration('odom_topic')),
                ('cloud_odom_in', '/superodom/laser_odometry'),
                ('cloud_odom_out', LaunchConfiguration('cloud_odom_topic')),
                ('/lio/path', LaunchConfiguration('robot_path_topic')),
                ('/tf', LaunchConfiguration('tf_topic')),
                ('/tf_static', LaunchConfiguration('tf_static_topic')),
            ],
        )
    )
    return LaunchDescription(args + nodes)
