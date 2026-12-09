from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument(
                'config_path',
                default_value=PathJoinSubstitution(
                    [FindPackageShare('ligo'), 'config', 'go2.yaml']
                ),
            ),
            Node(
                package='ligo',
                executable='ligo_mapping',
                name='ligo_mapping',
                output='screen',
                parameters=[
                    LaunchConfiguration('config_path'),
                    {
                        'use_sim_time': ParameterValue(
                            LaunchConfiguration('use_sim_time'), value_type=bool
                        )
                    },
                ],
                remappings=[
                    ('/tf', '/mapping/ligo/tf'),
                    ('/tf_static', '/mapping/ligo/tf_static'),
                    ('/cloud_registered', '/mapping/ligo/cloud_registered'),
                    ('/cloud_registered_body', '/mapping/ligo/cloud_registered_body'),
                    ('/cloud_effected', '/mapping/ligo/cloud_effected'),
                    ('/Laser_map', '/mapping/ligo/Laser_map'),
                    ('/Odometry', '/mapping/ligo/Odometry'),
                    ('/aft_mapped_to_init', '/mapping/ligo/aft_mapped_to_init'),
                    ('/path', '/mapping/ligo/path'),
                    ('/body_pose', '/mapping/ligo/body_pose'),
                    ('/planner_normal', '/mapping/ligo/planner_normal'),
                    ('/map_save', '/mapping/ligo/map_save'),
                    ('/mapping_status', '/mapping/ligo/mapping_status'),
                    ('/relocalization_status', '/mapping/ligo/relocalization_status'),
                ],
            ),
        ]
    )
