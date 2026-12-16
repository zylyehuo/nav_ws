# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
"""Insert Go2 into an existing Gazebo world."""
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node


def setup(context):
    share = Path(get_package_share_directory("go2_sim"))
    description = Path(get_package_share_directory("go2_description"))
    # Resolve installed resources before sending the SDF to an already
    # running server; its environment need not contain our resource paths.
    sdf = (share / "models/go2/model.sdf").read_text()
    sdf = sdf.replace("model://go2_description/", description.as_uri() + "/")
    sdf = sdf.replace(
        "libgo2_locomotion_system.so",
        str(Path(get_package_prefix("go2_sim")) / "lib/libgo2_locomotion_system.so"),
    )
    # Plugin Configure runs before the create service applies its requested pose.
    # The legacy planar backend needs the same explicit initial pose.
    initial = [float(LaunchConfiguration(k).perform(context)) for k in ("x", "y", "z", "yaw")]
    root = ET.fromstring(sdf)
    plugin = root.find("./model/plugin[@name='go2_sim::LocomotionSystem']")
    ET.SubElement(plugin, "imu_rate").text = LaunchConfiguration("imu_rate").perform(context)
    root.find('./model/link/sensor[@type="gpu_lidar"]/update_rate').text = LaunchConfiguration(
        "lidar_rate"
    ).perform(context)
    ET.SubElement(
        plugin, "initial_pose"
    ).text = f"{initial[0]} {initial[1]} {initial[2]} 0 0 {initial[3]}"
    policy_name = LaunchConfiguration("locomotion").perform(context)
    dynamic = policy_name != "planar"
    if dynamic:
        cfg = yaml.safe_load((share / "policy" / policy_name / "config.yaml").read_text())[
            "go2/" + policy_name
        ]
        ET.SubElement(plugin, "kp").text = str(cfg["rl_kp"][0])
        ET.SubElement(plugin, "kd").text = str(cfg["rl_kd"][0])
        ET.SubElement(plugin, "stand_kp").text = str(cfg["fixed_kp"][0])
        ET.SubElement(plugin, "stand_kd").text = str(cfg["fixed_kd"][0])
        sdk = [
            leg + "_" + joint + "_joint"
            for leg in ("FR", "FL", "RR", "RL")
            for joint in ("hip", "thigh", "calf")
        ]
        nominal = {sdk[i]: q for i, q in zip(cfg["joint_mapping"], cfg["default_dof_pos"])}
        ET.SubElement(plugin, "initial_joints").text = " ".join(
            str(nominal[leg + "_" + joint + "_joint"])
            for leg in ("FL", "FR", "RL", "RR")
            for joint in ("hip", "thigh", "calf")
        )
        plugin.set("name", "go2_sim::LocomotionSystem")
        plugin.set(
            "filename",
            str(Path(get_package_prefix("go2_sim")) / "lib/libgo2_locomotion_system.so"),
        )
        for gravity in root.findall("./model/link/gravity"):
            gravity.text = "true"
    else:
        plugin.set("name", "go2_sim::PlanarSystem")
        plugin.set(
            "filename",
            str(Path(get_package_prefix("go2_sim")) / "lib/libgo2_planar_system.so"),
        )
        for gravity in root.findall("./model/link/gravity"):
            gravity.text = "false"
    sdf = ET.tostring(root, encoding="unicode")
    nodes = []
    if dynamic:
        terrain_assist = LaunchConfiguration("terrain_assist").perform(context)
        nodes.append(Node(package="go2_sim", executable="joint_commands", output="screen"))
        nodes.append(
            Node(
                package="go2_sim",
                executable="locomotion.py",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "policy": policy_name,
                        "lidar_frame": LaunchConfiguration("lidar_frame"),
                        "terrain_assist": terrain_assist == "true",
                    }
                ],
                remappings=[
                    ("/cmd_vel", LaunchConfiguration("cmd_vel_topic")),
                    ("/utlidar/cloud", LaunchConfiguration("raw_cloud_topic")),
                ],
            )
        )
    return nodes + [
        Node(
            package="ros_gz_sim",
            executable="create",
            output="screen",
            arguments=[
                "-world",
                LaunchConfiguration("world_name"),
                "-name",
                "go2",
                "-string",
                sdf,
                "-x",
                LaunchConfiguration("x"),
                "-y",
                LaunchConfiguration("y"),
                "-z",
                LaunchConfiguration("z"),
                "-Y",
                LaunchConfiguration("yaw"),
            ],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            output="screen",
            parameters=[{"config_file": str(share / "config/bridge.yaml"), "use_sim_time": True}],
            remappings=[("/cmd_vel", LaunchConfiguration("cmd_vel_topic"))],
        ),
        Node(
            package="go2_sim",
            executable="sensors",
            name="sensors_lidar",
            output="screen",
            parameters=[
                str(share / "config/sensors.yaml"),
                {
                    "use_sim_time": True,
                    "stream": "cloud",
                    "lidar_frame": LaunchConfiguration("lidar_frame"),
                },
            ],
            remappings=[
                ("/utlidar/cloud", LaunchConfiguration("raw_cloud_topic")),
                ("/utlidar/imu", LaunchConfiguration("imu_topic")),
            ],
        ),
        Node(
            package="go2_sim",
            executable="sensors",
            name="sensors_imu",
            output="screen",
            parameters=[
                str(share / "config/sensors.yaml"),
                {
                    "use_sim_time": True,
                    "stream": "imu",
                    "imu_frame": LaunchConfiguration("imu_frame"),
                },
            ],
            remappings=[
                ("/utlidar/cloud", LaunchConfiguration("raw_cloud_topic")),
                ("/utlidar/imu", LaunchConfiguration("imu_topic")),
            ],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "robot_description": Command(
                        [
                            "xacro ",
                            str(description / "xacro/robot.xacro"),
                            " use_gazebo:=false lidar_frame:=",
                            LaunchConfiguration("lidar_frame"),
                            " imu_frame:=",
                            LaunchConfiguration("imu_frame"),
                        ]
                    ),
                    "use_sim_time": True,
                }
            ],
            remappings=[
                ("/robot_description", LaunchConfiguration("robot_description_topic")),
                ("/tf", LaunchConfiguration("tf_topic")),
                ("/tf_static", LaunchConfiguration("tf_static_topic")),
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "locomotion", default_value="robot_lab", choices=["planar", "robot_lab"]
            ),
            DeclareLaunchArgument("terrain_assist", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
            DeclareLaunchArgument("robot_description_topic", default_value="/robot_description"),
            DeclareLaunchArgument("lidar_rate", default_value="10.0"),
            DeclareLaunchArgument("imu_rate", default_value="250.0"),
            DeclareLaunchArgument("raw_cloud_topic", default_value="/utlidar/cloud"),
            DeclareLaunchArgument("lidar_frame", default_value="utlidar_lidar"),
            DeclareLaunchArgument("imu_frame", default_value="utlidar_imu"),
            DeclareLaunchArgument("imu_topic", default_value="/utlidar/imu"),
            DeclareLaunchArgument("tf_topic", default_value="/tf"),
            DeclareLaunchArgument("tf_static_topic", default_value="/tf_static"),
            DeclareLaunchArgument("world_name", default_value="default"),
            DeclareLaunchArgument("x", default_value="-19.0"),
            DeclareLaunchArgument("y", default_value="1.0"),
            DeclareLaunchArgument("z", default_value="0.34"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            OpaqueFunction(function=setup),
        ]
    )
