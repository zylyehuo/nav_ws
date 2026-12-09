"""Go2 map localization; the same sensor/nav interfaces in hardware and Gazebo."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    share = Path(get_package_share_directory('super_lio'))
    map_parameters = {}
    if value('map'):
        path = Path(value('map')).expanduser()
        if not path.is_absolute():
            raise ValueError('map must be an absolute PCD path')
        path = path.resolve()
        if not path.is_file():
            raise FileNotFoundError(f'Map does not exist: {path}')
        map_parameters = {'lio.map.save_map_dir': str(path.parent), 'lio.map.map_name': path.name}
    # With no overrides, use the YAML profile.
    common = {}
    if value('use_sim_time'):
        common['use_sim_time'] = value('use_sim_time').lower() == 'true'
    remaps = [
        ('/lio/odom', value('odom_topic')),
        ('/lio/cloud_odom', value('cloud_odom_topic')),
        ('/lio/cloud_world', value('registered_cloud_topic')),
        ('/lio/global_map', value('map_cloud_topic')),
        ('/lio/path', value('robot_path_topic')),
        ('/initialpose', value('initial_pose_topic')),
        ('/tf', value('tf_topic')),
        ('/tf_static', value('tf_static_topic')),
    ]
    return [
        Node(
            package='super_lio',
            executable='relocation_node',
            output='screen',
            parameters=[
                value('config'),
                common,
                {
                    'lio.ros.global_frame': value('global_frame'),
                    'lio.ros.imu_frame': value('imu_frame'),
                    **map_parameters,
                },
            ],
            remappings=remaps,
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', str(share / 'rviz/relocation.rviz'), '-f', value('global_frame')],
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
        'initial_pose_topic': '/initialpose',
        'tf_topic': '/tf',
        'tf_static_topic': '/tf_static',
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'map',
                default_value='',
                description='Optional map override; otherwise use the YAML map settings',
            )
        ]
        + [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
