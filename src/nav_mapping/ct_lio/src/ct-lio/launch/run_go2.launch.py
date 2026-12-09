from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('ct_lio')
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument('rviz', default_value='true'),
            GroupAction([
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        PathJoinSubstitution([share, 'launch/mapping.launch.py'])
                    ),
                    launch_arguments={
                        'config_path': PathJoinSubstitution([share, 'config/mapping_go2.yaml']),
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                    }.items(),
                ),
            ]),
            Node(
                package='rviz2', executable='rviz2',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', PathJoinSubstitution([share, 'launch/rviz.rviz'])],
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                arguments=['--frame-id', 'base_link', '--child-frame-id', 'imu'],
            ),
        ]
    )
