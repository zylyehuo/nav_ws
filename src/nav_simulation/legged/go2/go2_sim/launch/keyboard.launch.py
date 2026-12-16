from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
            Node(
                package='go2_sim',
                executable='keyboard.py',
                output='screen',
                remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
            ),
        ]
    )
