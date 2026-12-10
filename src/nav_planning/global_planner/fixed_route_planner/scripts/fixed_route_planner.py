#!/usr/bin/env python3
# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
"""Publish configured geometry, without search, smoothing or obstacle avoidance."""
import math
from pathlib import Path

import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_interfaces.msg import NavPlan, NavGoal, NavStatus


def load_route(values, filename='', z_offset=0.0):
    if filename:
        data = yaml.safe_load(Path(filename).expanduser().read_text())
        if not isinstance(data, dict):
            raise ValueError('Route file must be a YAML mapping')
        if 'fsm' in data:
            fsm = data['fsm']
            count = fsm.get('waypoint_num')
            if isinstance(count, bool) or not isinstance(count, int) or count < 2:
                raise ValueError('fsm.waypoint_num must be at least 2')
            values = [fsm[f'waypoint{i}_{axis}'] for i in range(count) for axis in 'xyz']
        else:
            params = data.get(
                'scan_planner_node', data.get('/scan_planner_node', data.get('/**', {}))
            ).get('ros__parameters', {})
            values = params.get('fsm.waypoints', params.get('fsm', {}).get('waypoints'))
    if values is None or len(values) < 6 or len(values) % 3:
        raise ValueError('Configure at least two xyz waypoints')
    if any(
        isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
        for v in values
    ):
        raise ValueError('Waypoints must contain finite numbers')
    if not math.isfinite(z_offset):
        raise ValueError('route_z_offset must be finite')
    points = [tuple(float(v) for v in values[i : i + 3]) for i in range(0, len(values), 3)]
    return [(x, y, z + z_offset) for x, y, z in points]


class FixedRoutePlanner(Node):
    def __init__(self):
        super().__init__('fixed_route_planner')
        self.frame = self.declare_parameter('frame_id', 'map').value
        route_frame = self.declare_parameter('route_frame', 'map').value
        if route_frame != self.frame:
            raise ValueError(
                'route_frame must equal global_frame; transform route coordinates first'
            )
        filename = self.declare_parameter('route_file', '').value
        values = self.declare_parameter('waypoints', rclpy.Parameter.Type.DOUBLE_ARRAY).value
        offset = self.declare_parameter('route_z_offset', 0.0).value
        self.points = load_route(values, filename, offset)
        self.tolerance = self.declare_parameter('goal_tolerance', 0.2).value
        if not math.isfinite(self.tolerance) or self.tolerance <= 0:
            raise ValueError('goal_tolerance must be positive and finite')
        self.publisher = self.create_publisher(NavPlan, 'global_plan', 10)
        self.status = self.create_publisher(NavStatus, 'nav/global_status', 10)
        self.create_subscription(NavGoal, 'nav/global_goal', self.goal_cb, 10)

    def goal_cb(self, goal):
        p = goal.pose.position
        if (
            goal.header.frame_id != self.frame
            or not all(math.isfinite(v) for v in (p.x, p.y, p.z))
            or math.dist((p.x, p.y, p.z), self.points[-1]) > self.tolerance
        ):
            self.status.publish(
                NavStatus(
                    task_id=goal.task_id,
                    data='FAILED: goal does not match configured route endpoint/frame',
                )
            )
            self.get_logger().error('Goal must match the fixed route endpoint and frame')
            return
        plan = NavPlan()
        plan.task_id = goal.task_id
        plan.representation = NavPlan.PATH
        plan.path.header.frame_id = self.frame
        plan.path.header.stamp = self.get_clock().now().to_msg()
        for x, y, z in self.points:
            pose = PoseStamped()
            pose.header = plan.path.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            pose.pose.orientation.w = 1.0
            plan.path.poses.append(pose)
        self.publisher.publish(plan)


def main():
    rclpy.init()
    node = None
    try:
        node = FixedRoutePlanner()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
