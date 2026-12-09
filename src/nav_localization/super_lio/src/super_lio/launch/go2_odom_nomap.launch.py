"""Go2 online LiDAR-inertial odometry; no prior PCD or initial pose required."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    share = Path(get_package_share_directory('super_lio'))
    common = {}
    if value('use_sim_time'):
        common['use_sim_time'] = value('use_sim_time').lower() == 'true'
    remaps = [
        ('/lio/odom', value('odom_topic')),
        ('/lio/cloud_odom', value('cloud_odom_topic')),
        ('/lio/cloud_world', value('registered_cloud_topic')),
        ('/lio/global_map', value('map_cloud_topic')),
        ('/lio/path', value('robot_path_topic')),
        ('/tf', value('tf_topic')),
        ('/tf_static', value('tf_static_topic')),
    ]
    # Reuse the hardware/simulation sensor profile. The native online node
    # does not load its relocation settings or prior PCD map.
    parameters = [
        value('config'),
        common,
        {
            'lio.ros.global_frame': value('global_frame'),
            'lio.ros.imu_frame': value('imu_frame'),
            'lio.map.save_map': False,
        },
    ]
    return [
        Node(
            package='super_lio',
            executable='super_lio_node',
            output='screen',
            parameters=parameters,
            remappings=remaps,
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', str(share / 'rviz/lio.rviz'), '-f', value('global_frame')],
            parameters=[value('config'), common],
            remappings=remaps,
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('super_lio'))
    defaults = {
        'config': str(share / 'config/go2_loc.yaml'),
        'use_sim_time': '',
        'rviz': 'false',
        'global_frame': 'map',
        'imu_frame': 'imu',
        'odom_topic': '/lio/odom',
        'cloud_odom_topic': '/lio/cloud_odom',
        'registered_cloud_topic': '/lio/cloud_world',
        'map_cloud_topic': '/lio/global_map',
        'robot_path_topic': '/lio/path',
        'tf_topic': '/tf',
        'tf_static_topic': '/tf_static',
    }
    return LaunchDescription(
        [DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
