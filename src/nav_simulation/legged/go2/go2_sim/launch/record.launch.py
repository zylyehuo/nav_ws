from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('output', default_value='go2_mapping_bag'),
            ExecuteProcess(
                cmd=[
                    'ros2',
                    'bag',
                    'record',
                    '-o',
                    LaunchConfiguration('output'),
                    '/utlidar/cloud',
                    '/utlidar/imu',
                    '/lidar_points',
                    '/data',
                    '/rslidar_points_front',
                    '/imu/data/front',
                    '/clock',
                ],
                output='screen',
            ),
        ]
    )
