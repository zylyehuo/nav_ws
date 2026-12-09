"""Go2 FAST-LIO2 with the shared nav sensor/odometry interfaces."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    mapped = True
    settings = yaml.safe_load(Path(value('config')).read_text())['/**']['ros__parameters']
    sim = value('use_sim_time')
    params = [
        value('config'),
        {'use_sim_time': sim.lower() == 'true' if sim else settings['use_sim_time']},
    ]
    overrides = {}
    remaps = [
        (a, value(b))
        for a, b in [
            ('/lio/odom', 'odom_topic'),
            ('/lio/cloud_odom', 'cloud_odom_topic'),
            ('/lio/cloud_world', 'registered_cloud_topic'),
            ('/lio/global_map', 'map_cloud_topic'),
            ('/lio/path', 'robot_path_topic'),
            ('/initialpose', 'initial_pose_topic'),
            ('/tf', 'tf_topic'),
            ('/tf_static', 'tf_static_topic'),
        ]
    ]
    extra = {
        'localization.use_prior_map': mapped,
        'global_frame': value('global_frame') or settings['global_frame'],
        'imu_frame': value('imu_frame') or settings['imu_frame'],
    }
    if mapped:
        path = Path(value('map') or settings['localization']['map_file']).expanduser()
        if not path.is_absolute():
            raise ValueError('localization.map_file / map must be an absolute PCD path')
        path = path.resolve()
        if not path.is_file():
            raise FileNotFoundError(f'Prior map does not exist: {path}')
        extra['localization.map_file'] = str(path)
    return [
        Node(
            package='fast_lio',
            executable='fastlio_mapping',
            output='screen',
            parameters=params + [overrides],
            remappings=[
                ('/Odometry', '/fast_lio/odom'),
                ('/cloud_registered_body', '/fast_lio/cloud_body'),
                ('/cloud_registered', '/fast_lio/cloud_world'),
                ('/path', '/fast_lio/path'),
                ('/Laser_map', '/fast_lio/map'),
                ('/tf', '/fast_lio/tf'),
            ],
        ),
        Node(
            package='fast_lio',
            executable='go2_localization',
            output='screen',
            parameters=params + [extra],
            remappings=remaps,
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('fast_lio'))
    defaults = {
        'config': str(share / 'config/go2.yaml'),
        'use_sim_time': '',
        'global_frame': '',
        'imu_frame': '',
        'odom_topic': '/lio/odom',
        'cloud_odom_topic': '/lio/cloud_odom',
        'registered_cloud_topic': '/lio/cloud_world',
        'map_cloud_topic': '/lio/global_map',
        'robot_path_topic': '/lio/path',
        'initial_pose_topic': '/initialpose',
        'tf_topic': '/tf',
        'tf_static_topic': '/tf_static',
    }
    defaults['map'] = ''  # Empty: use localization.map_file from config.
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
