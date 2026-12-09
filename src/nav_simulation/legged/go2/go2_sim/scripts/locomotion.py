#!/usr/bin/env python3
# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
"""Go2 locomotion inference with the pinned rl_sar observation/action contract.
Inputs are body IMU and measured joints; no map, trajectory, or world pose.
"""
from pathlib import Path
import numpy as np
import torch
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory


class Locomotion(Node):
    def __init__(self):
        super().__init__("go2_locomotion")
        torch.set_num_threads(1)
        policy_name = self.declare_parameter("policy", "robot_lab").value
        root = Path(get_package_share_directory("go2_sim")) / "policy" / policy_name
        self.cfg = yaml.safe_load((root / "config.yaml").read_text())["go2/" + policy_name]
        self.policy = torch.jit.load(str(root / self.cfg["model_name"]), map_location="cpu").eval()
        sdk_names = [
            leg + "_" + joint + "_joint"
            for leg in ("FR", "FL", "RR", "RL")
            for joint in ("hip", "thigh", "calf")
        ]
        self.names = [sdk_names[i] for i in self.cfg["joint_mapping"]]
        self.rest = np.array(self.cfg["default_dof_pos"], dtype=np.float32)
        self.scale = np.array(self.cfg["action_scale"], dtype=np.float32)
        self.action = np.zeros(12, dtype=np.float32)
        self.history = np.zeros((6, 45), dtype=np.float32)
        self.imu_msg = None
        self.command = np.zeros(3, dtype=np.float32)
        self.last_command = -1.0
        self.last_step = -1.0
        self.start = None
        self.policy_active = False
        self.idle_since = None
        self.stand_start = None
        self.stand_from = None
        self.mode_pub = self.create_publisher(String, "sim/locomotion_state", 10)
        self.pub = self.create_publisher(JointState, "sim/joint_targets", 10)
        self.create_subscription(JointState, "joint_states", self.joint_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, "sim/imu_raw", self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, "cmd_vel", self.cmd_cb, 10)
        self.get_logger().info(
            policy_name + " loaded: measured joints + IMU -> PD joint targets; no pose override"
        )

    def cmd_cb(self, m):
        values = np.array([m.linear.x, m.linear.y, m.angular.z], dtype=np.float32)
        if not np.all(np.isfinite(values)):
            return
        self.command = values
        self.last_command = self.get_clock().now().nanoseconds * 1e-9

    def imu_cb(self, m):
        self.imu_msg = m

    def joint_cb(self, m):
        if self.imu_msg is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t < self.last_step:
            self.start = None
            self.policy_active = False
            self.idle_since = None
            self.stand_start = None
            self.stand_from = None
            self.last_step = -1.0
            self.history.fill(0)
            self.action.fill(0)
        if t - self.last_step < 0.02 - 1e-6:
            return
        if self.start is None:
            self.start = t
        self.last_step = t
        try:
            ids = [m.name.index(n) for n in self.names]
            q = np.array(m.position, dtype=np.float32)[ids]
            dq = np.array(m.velocity, dtype=np.float32)[ids]
        except (ValueError, IndexError):
            return
        imu = self.imu_msg
        quat = imu.orientation
        imu_t = imu.header.stamp.sec + imu.header.stamp.nanosec * 1e-9
        if abs(t - imu_t) > 0.1 or not np.all(np.isfinite(q)) or not np.all(np.isfinite(dq)):
            return
        x, y, z, w = quat.x, quat.y, quat.z, quat.w
        gravity = np.array(
            [2 * (w * y - x * z), -2 * (y * z + w * x), 2 * (x * x + y * y) - 1],
            dtype=np.float32,
        )
        omega = np.array(
            [imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z],
            dtype=np.float32,
        )
        now = self.get_clock().now().nanoseconds * 1e-9
        command = (
            self.command if 0 <= now - self.last_command < 0.3 else np.zeros(3, dtype=np.float32)
        )
        terms = {
            "commands": command * np.array(self.cfg["commands_scale"]),
            "ang_vel": omega * self.cfg["ang_vel_scale"],
            "gravity_vec": gravity,
            "dof_pos": (q - self.rest) * self.cfg["dof_pos_scale"],
            "dof_vel": dq * self.cfg["dof_vel_scale"],
            "actions": self.action,
        }
        observation = np.concatenate([terms[k] for k in self.cfg["observations"]]).astype(
            np.float32
        )
        self.history[1:] = self.history[:-1].copy()
        self.history[0] = np.clip(observation, -100, 100)
        # Match Unitree's FixedStand -> Velocity bring-up: do not run the
        # locomotion policy before a velocity command has actually been requested.
        # This also provides a stationary interval for lidar-IMU initialization.
        # Only an explicit zero command requests fixed stand. A small nonzero
        # path-following command must still reach the locomotion policy.
        moving = np.any(np.abs(command) > 1e-6)
        if moving:
            self.idle_since = None
            self.stand_start = None
            if t - self.start >= 1.0:
                self.policy_active = True
        else:
            if self.idle_since is None:
                self.idle_since = t
            if self.policy_active and t - self.idle_since >= 0.5:
                # Unitree's fixed-stand transition interpolates joint targets;
                # the body remains unconstrained and supported by contact forces.
                self.policy_active = False
                self.stand_start = t
                self.stand_from = q.copy()
        if not self.policy_active:
            if self.stand_start is None:
                target = self.rest
            else:
                alpha = min(1.0, (t - self.stand_start) / 2.0)
                target = (1.0 - alpha) * self.stand_from + alpha * self.rest
            self.action.fill(0)
        else:
            with torch.inference_mode():
                self.action = (
                    self.policy(
                        torch.from_numpy(
                            self.history.reshape(1, -1)
                            if self.cfg["observations_history"]
                            else self.history[:1]
                        )
                    )
                    .numpy()
                    .reshape(12)
                )
            if not np.all(np.isfinite(self.action)):
                self.get_logger().error("Non-finite policy action")
                return
            self.action = np.clip(self.action, -100, 100)
            target = self.rest + self.action * self.scale
        out = JointState()
        out.header = m.header
        out.name = self.names
        out.position = target.astype(float).tolist()
        out.velocity = [0.0] * 12
        out.effort = [0.0] * 12
        self.mode_pub.publish(String(data="walking" if self.policy_active else "standing"))
        self.pub.publish(out)


def main():
    rclpy.init()
    node = Locomotion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
