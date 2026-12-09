from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('ligo')
    clock = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='ligo', executable='ligo_mapping', output='screen',
            parameters=[
                PathJoinSubstitution([share, 'config', 'mid360.yaml']),
                {'use_sim_time': clock},
            ],
        ),
        Node(
            package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', PathJoinSubstitution([share, 'rviz_cfg/loam_livox.rviz'])],
            remappings=[('/Odometry', '/aft_mapped_to_init')],
            parameters=[{'use_sim_time': clock}],
        ),
    ])
