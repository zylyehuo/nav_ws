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
                    [FindPackageShare('fast_lio'), 'config', 'go2.yaml']
                ),
            ),
            Node(
                package='fast_lio',
                executable='fastlio_mapping',
                name='fast_lio2_mapping',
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
                    ('/tf', '/mapping/fast_lio2/tf'),
                    ('/tf_static', '/mapping/fast_lio2/tf_static'),
                    ('/cloud_registered', '/mapping/fast_lio2/cloud_registered'),
                    ('/cloud_registered_body', '/mapping/fast_lio2/cloud_registered_body'),
                    ('/cloud_effected', '/mapping/fast_lio2/cloud_effected'),
                    ('/Laser_map', '/mapping/fast_lio2/Laser_map'),
                    ('/Odometry', '/mapping/fast_lio2/Odometry'),
                    ('/aft_mapped_to_init', '/mapping/fast_lio2/aft_mapped_to_init'),
                    ('/path', '/mapping/fast_lio2/path'),
                    ('/body_pose', '/mapping/fast_lio2/body_pose'),
                    ('/planner_normal', '/mapping/fast_lio2/planner_normal'),
                    ('/map_2d', '/mapping/fast_lio2/map_2d'),
                    ('/cloud_slice', '/mapping/fast_lio2/cloud_slice'),
                    ('/cloud_slice_2d', '/mapping/fast_lio2/cloud_slice_2d'),
                    ('/body_box', '/mapping/fast_lio2/body_box'),
                    ('/map_save', '/mapping/fast_lio2/map_save'),
                    ('/mapping_status', '/mapping/fast_lio2/mapping_status'),
                    ('/relocalization_status', '/mapping/fast_lio2/relocalization_status'),
                ],
            ),
        ]
    )
