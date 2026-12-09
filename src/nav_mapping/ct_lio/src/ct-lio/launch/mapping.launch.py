from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    framework = IfCondition(LaunchConfiguration('framework_topics'))
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument('config_path'),
            DeclareLaunchArgument('framework_topics', default_value='true'),
            DeclareLaunchArgument(
                'map_path',
                default_value='map.pcd',
            ),
            SetRemap(src='/tf', dst='/mapping/ct_lio/tf', condition=framework),
            SetRemap(src='/tf_static', dst='/mapping/ct_lio/tf_static', condition=framework),
            SetRemap(src='scan', dst='/mapping/ct_lio/cloud', condition=framework),
            SetRemap(src='scan_lidar', dst='/mapping/ct_lio/cloud_lidar', condition=framework),
            SetRemap(src='/odom', dst='/mapping/ct_lio/odom', condition=framework),
            SetRemap(src='/odometry_path', dst='/mapping/ct_lio/path', condition=framework),
            Node(
                package='ct_lio',
                executable='ct_lio_eskf',
                name='ct_lio_mapping',
                output='screen',
                parameters=[
                    {
                        'config_path': LaunchConfiguration('config_path'),
                        'map_path': ParameterValue(LaunchConfiguration('map_path'), value_type=str),
                        'use_sim_time': ParameterValue(
                            LaunchConfiguration('use_sim_time'), value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )
