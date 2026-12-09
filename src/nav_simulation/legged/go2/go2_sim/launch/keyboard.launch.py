from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package='go2_sim', executable='keyboard.py', output='screen')])
