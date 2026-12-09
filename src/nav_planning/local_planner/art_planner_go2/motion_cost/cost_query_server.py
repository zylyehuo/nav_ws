#!/usr/bin/env python3
"""ROS 2 transport for upstream ART's ANYmal motion-cost network.

Network architecture, trained weights and edge-cost evaluation are upstream.
This wrapper uses the exact planning-map stamp and default grid buffer order.
"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent / "runtime"))
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
import torch
from grid_map_msgs.msg import GridMap
from art_planner_go2.srv import CostQuery as CostQueryService
from predictor import CostPredictor, CostQuery


class CostServer(Node):
    def __init__(self):
        super().__init__('art_motion_cost')
        model = self.declare_parameter(
            'model_file', str(Path(__file__).parent / 'models/grid-1998-blind-light-2.pt')
        ).value
        device = self.declare_parameter('device', 'cuda').value
        torch.set_num_threads(1)
        self.predictor = CostPredictor({'model_file': model, 'device': device})
        self.query = CostQuery(self.predictor, {})
        self.maps = {}
        self.feature_stamp = None
        self.center = np.zeros(2)
        self.create_subscription(GridMap, 'art/cost_map', self.on_map, 5)
        self.create_service(CostQueryService, 'art/cost_query', self.update_query)
        self.create_service(CostQueryService, 'art/cost_query_no_update', self.cached_query)
        self.get_logger().info('Upstream ANYmal motion-cost weights loaded; not Go2 calibrated')

    @staticmethod
    def key(header):
        return (header.frame_id, header.stamp.sec, header.stamp.nanosec)

    def on_map(self, msg):
        self.maps[self.key(msg.header)] = msg
        while len(self.maps) > 5:
            del self.maps[next(iter(self.maps))]

    def update_query(self, request, response):
        key = self.key(request.header)
        msg = self.maps.get(key)
        if msg is None:
            return response
        try:
            if msg.outer_start_index or msg.inner_start_index:
                raise ValueError('Cost map must have default buffer order')
            layer = msg.data[msg.layers.index('elevation')]
            cols, rows = (d.size for d in layer.layout.dim)
            offset = layer.layout.data_offset
            grid = np.asarray(layer.data[offset:], dtype=np.float32).reshape(
                (rows, cols), order='F'
            )
            # GridMap indices decrease with world x/y; the network indexes +x/+y.
            grid = grid[::-1, ::-1].copy()
            valid = np.isfinite(grid)
            if not valid.any():
                return response
            if not valid.all():
                lo, hi = grid[valid].min(), grid[valid].max()
                if hi - lo < 1e-6:
                    grid[~valid] = lo
                else:
                    mask = (~valid).astype(np.uint8)
                    image = np.where(valid, (grid - lo) * 255 / (hi - lo), 0).astype(np.uint8)
                    grid = cv2.inpaint(image, mask, 3, cv2.INPAINT_TELEA).astype(np.float32)
                    grid = grid * (hi - lo) / 255 + lo
            self.query.setMapParams(msg.info.resolution, msg.info.length_x, msg.info.length_y)
            self.predictor.updateFeatures(grid)
            self.center = np.array([msg.info.pose.position.x, msg.info.pose.position.y])
            self.feature_stamp = key
            return self.cached_query(request, response)
        except Exception as exc:
            self.get_logger().error(f'Motion cost map rejected: {exc}')
            return response

    def cached_query(self, request, response):
        if self.feature_stamp != self.key(request.header) or len(request.query_poses) % 6:
            return response
        try:
            values = np.asarray(request.query_poses, dtype=np.float32).reshape(-1, 6).copy()
            if len(values) == 0:
                return response
            values[:, :2] -= self.center
            values[:, 3:5] -= self.center
            power, duration, risk = self.query(values)
            if not all(np.isfinite(v).all() for v in (power, duration, risk)):
                raise ValueError('Non-finite neural cost')
            response.cost_power = power.astype(float).tolist()
            response.cost_time = duration.astype(float).tolist()
            response.cost_risk = risk.astype(float).tolist()
        except Exception as exc:
            self.get_logger().error(f'Motion cost query rejected: {exc}')
        return response


def main():
    rclpy.init()
    node = CostServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
