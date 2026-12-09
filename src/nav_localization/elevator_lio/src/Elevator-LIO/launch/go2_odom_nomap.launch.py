"""Go2 Elevator-LIO; isolated sensor profile and standard nav interfaces."""
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    share = Path(get_package_share_directory('lio'))
    folder = tempfile.TemporaryDirectory(prefix='elevator_lio_')
    root = Path(folder.name)
    config = yaml.safe_load(Path(value('config')).read_text())
    for key in ('sensor_config', 'runtime_config', 'logging_config'):
        file = Path(config[key])
        if not file.is_absolute():
            file = share / 'yaml' / file
        section = yaml.safe_load(file.read_text())
        if key == 'logging_config':
            section['log']['file']['enabled'] = False
        dest = root / (key + '.yaml')
        dest.write_text(yaml.safe_dump(section))
        config[key] = str(dest)
    config_file = root / 'go2.yaml'
    config_file.write_text(yaml.safe_dump(config))
    params = {'use_sim_time': value('use_sim_time').lower() == 'true'}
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
        'localization.use_prior_map': False,
        'global_frame': value('global_frame'),
        'imu_frame': value('imu_frame'),
    }
    extra.update({'localization.' + k: v for k, v in config.get('localization', {}).items()})
    if False:
        file = Path(value('map') or config['localization']['map_file']).expanduser()
        if not file.is_absolute():
            raise ValueError('localization.map_file / map must be an absolute PCD path')
        file = file.resolve()
        if not file.is_file():
            raise FileNotFoundError(file)
        extra['localization.map_file'] = str(file)

    def cleanup(context):
        folder.cleanup()
        return []

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(
            package='lio',
            executable='lio',
            name='elevator_lio',
            output='screen',
            parameters=[params, {'config_path': str(config_file)}],
            remappings=[('/tf', '/elevator_lio/tf'), ('/tf_static', '/elevator_lio/tf_static')],
        ),
        Node(
            package='lio',
            executable='go2_localization',
            output='screen',
            parameters=[params, extra],
            remappings=remaps,
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('lio'))
    defaults = {
        'config': str(share / 'yaml/go2.yaml'),
        'use_sim_time': 'true',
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
    if False:
        defaults['map'] = ''  # Use the absolute localization.map_file in YAML.
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
