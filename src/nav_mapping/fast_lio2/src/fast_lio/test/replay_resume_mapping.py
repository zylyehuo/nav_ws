#!/usr/bin/env python3
"""Opt-in Dandong integration check. Run in an unused ROS_DOMAIN_ID after building.

Exercises normal save, saved-pose initialization in a transformed map, map
persistence with visualization disabled, and a second restart. No launch file
starts playback; this diagnostic alone creates and cleans up its own bag players.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import re

import numpy as np
import yaml
import rclpy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data


def read_grid_state(pcd):
    base = pcd.with_suffix('')
    with Path(str(base) + '_2d.state').open('rb') as stream:
        assert stream.readline() == b'FLIO2D1\n'
        length = int(stream.readline())
        header = yaml.safe_load(stream.read(length))
        cells = np.frombuffer(stream.read(), dtype=np.float32).copy()
    assert cells.size == header['width'] * header['height']
    return header, cells


def trinary(cells):
    probability = np.floor(100 / (1 + np.exp(-cells)) + 0.5)
    return np.where(
        np.isnan(cells), -1, np.where(probability >= 65, 100, np.where(probability <= 35, 0, -1))
    ).astype(np.int8)


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def quaternion_product(left, right):
    """Hamilton product for XYZW quaternions, used for fixture transforms."""
    a, b = np.asarray(left), np.asarray(right)
    return np.r_[
        a[3] * b[:3] + b[3] * a[:3] + np.cross(a[:3], b[:3]), a[3] * b[3] - np.dot(a[:3], b[:3])
    ]


def read_pcd(path):
    with path.open('rb') as stream:
        while stream.readline().strip() != b'DATA binary':
            if stream.tell() >= path.stat().st_size:
                raise RuntimeError('Expected binary XYZI PCD')
        return np.frombuffer(stream.read(), dtype='<f4').reshape(-1, 4).copy()


def write_pcd(path, points):
    header = (
        '# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
        'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'
    ) % (len(points), len(points))
    path.write_bytes(header.encode() + points.astype('<f4').tobytes())


def fingerprint(points):
    value = 14695981039346656037
    for byte in points.astype('<f4').tobytes():
        value = ((value ^ byte) * 1099511628211) & ((1 << 64) - 1)
    return str(value)


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)


def run(workspace, bag_path, out, name, duration, old_map=None):
    node = rclpy.create_node('resume_check_' + name)
    status, trajectory, times = [], [], []
    grids, slices, poses, transforms = [], {}, {}, []
    flat_count = [0]
    clocks = [None, None]
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/mapping_status', lambda m: status.append(m.data), qos)
    node.create_subscription(OccupancyGrid, '/map_2d', lambda m: grids.append(m), qos)
    node.create_subscription(
        TFMessage,
        '/tf_static',
        lambda m: transforms.extend(t for t in m.transforms if t.child_frame_id == 'map_2d'),
        qos,
    )

    def slice_cloud(msg):
        assert msg.header.frame_id == 'map'
        fields = {f.name: f.offset for f in msg.fields}
        dtype = np.dtype(
            {
                'names': ['x', 'y', 'z'],
                'formats': ['<f4'] * 3,
                'offsets': [fields[k] for k in ['x', 'y', 'z']],
                'itemsize': msg.point_step,
            }
        )
        points = np.frombuffer(msg.data, dtype=dtype)
        slices[msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec] = np.column_stack(
            [points[k] for k in ['x', 'y', 'z']]
        )

    def flat_cloud(msg):
        assert msg.header.frame_id == 'map_2d'
        if msg.width * msg.height == 0:
            flat_count[0] += 1
            return
        z_offset = next(f.offset for f in msg.fields if f.name == 'z')
        z = np.ndarray(
            (msg.width * msg.height,),
            dtype='<f4',
            buffer=msg.data,
            offset=z_offset,
            strides=(msg.point_step,),
        )
        assert np.all(z == 0), 'Flattened cloud must have z=0'
        flat_count[0] += 1

    node.create_subscription(PointCloud2, '/cloud_slice', slice_cloud, 10)
    node.create_subscription(PointCloud2, '/cloud_slice_2d', flat_cloud, 10)

    def odometry(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        trajectory.append([t, p.x, p.y, p.z])
        times.append(t - clocks[0])
        poses[msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec] = msg.pose.pose

    node.create_subscription(Odometry, '/Odometry', odometry, 100)

    def clock(msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        clocks[1] = t
        if clocks[0] is None:
            clocks[0] = t

    node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
    client = node.create_client(Trigger, '/map_save')
    output = out / (name + '.pcd')
    if old_map and (old_map.parent / 'map_info.json').exists():
        # A registered input owns its ID and catalog, even when the default
        # output path would otherwise imply a different catalog directory.
        output = out / 'unused_output_dir' / (name + '.pcd')
    command = [
        str(workspace / 'install/fast_lio/lib/fast_lio/fastlio_mapping'),
        '--ros-args',
        '--params-file',
        str(workspace / 'src/fast_lio/config/dandong_rslidar32.yaml'),
        '-p',
        'use_sim_time:=true',
        '-p',
        'publish.map_en:=false',
        '-p',
        'map_file_path:=' + str(output),
        '-p',
        'timing_log_enable:=true',
    ]
    if old_map:
        command += ['-p', 'resume.enabled:=true', '-p', 'resume.map_path:=' + str(old_map)]
    children = []
    try:
        with (out / (name + '.log')).open('w') as log, (out / (name + '_bag.log')).open(
            'w'
        ) as bag_log:
            mapper = subprocess.Popen(
                command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
            )
            children.append(mapper)
            deadline = time.monotonic() + 20
            while not status and time.monotonic() < deadline and mapper.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.1)
            assert status, 'Mapper failed to start: ' + name
            if old_map and Path(str(old_map.with_suffix('')) + '_2d.state').exists():
                header, saved_cells = read_grid_state(old_map)
                deadline = time.monotonic() + 5
                while (not grids or not transforms) and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert grids and transforms, 'Saved 2D map/TF must publish before relocalization'
                assert np.array_equal(np.array(grids[0].data), trinary(saved_cells))
                assert np.allclose(
                    rotation(transforms[0].transform.rotation),
                    np.array(header['world_R_grid']).reshape(3, 3),
                )
                assert not trajectory and not slices, 'Waiting stage inserted new 2D data'
            player = subprocess.Popen(
                [
                    'ros2',
                    'bag',
                    'play',
                    str(bag_path),
                    '--clock',
                    '100',
                    '--rate',
                    '1.0',
                    '--delay',
                    '2',
                    '--read-ahead-queue-size',
                    '300',
                    '--disable-keyboard-controls',
                    '--topics',
                    '/rslidar_points_front',
                    '/imu/data/front',
                ],
                stdout=bag_log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            children.append(player)
            deadline = time.monotonic() + duration + 40
            while clocks[0] is None or clocks[1] - clocks[0] < duration:
                rclpy.spin_once(node, timeout_sec=0.02)
                assert mapper.poll() is None, 'Mapper exited'
                assert time.monotonic() < deadline, 'Playback timeout'
            assert trajectory, 'No odometry after valid initialization'
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            assert future.done() and future.result().success, 'Map save failed'
            saved = json.loads(future.result().message)
            output = Path(saved['map_root']) / saved['map_3d']
            catalog = json.loads((Path(saved['map_root']) / 'maps.json').read_text())
            assert sum(m['map_id'] == saved['map_id'] for m in catalog['maps']) == 1
            if old_map and (old_map.parent / 'map_info.json').exists():
                original_id = json.loads((old_map.parent / 'map_info.json').read_text())['map_id']
                assert saved['map_id'] == original_id, 'Resume changed the original map ID'
                assert Path(saved['map_root']) == old_map.parent.parent
            assert output.exists() and Path(str(output) + '.yaml').exists()
            first_hash = hashlib.sha256(output.read_bytes()).hexdigest()
            again = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, again, timeout_sec=10)
            assert again.done() and again.result().success, 'Repeated map save failed'
            second = json.loads(again.result().message)
            assert second['map_id'] == saved['map_id'] + (0 if old_map else 1)
            if old_map:
                assert second['revision'] == saved['revision'] + 1
            assert second['map_name'] != saved['map_name']
            assert (
                hashlib.sha256(output.read_bytes()).hexdigest() == first_hash
            ), 'History was overwritten'
            after = json.loads((Path(saved['map_root']) / 'maps.json').read_text())
            assert len(after['maps']) == len(catalog['maps']) + (0 if old_map else 1)
            assert after['next_id'] == catalog['next_id'] + (0 if old_map else 1)
    finally:
        for process in reversed(children):
            stop(process)
        node.destroy_node()
    xyz = np.array(trajectory)[:, 1:]
    expected = np.array([20.0, -10.0, 3.0]) if old_map else np.zeros(3)
    error = float(np.max(np.linalg.norm(xyz - expected, axis=1)))
    assert error < 0.08, ('Position drift/jump', name, error)
    np.savetxt(out / (name + '_trajectory.csv'), trajectory, delimiter=',', header='time,x,y,z')
    result = dict(
        name=name,
        odometry=len(trajectory),
        first_odom_seconds=min(times),
        max_position_error_m=error,
        map_voxels=len(read_pcd(output)),
        status=status,
        map_id=saved['map_id'],
        revision=saved['revision'],
    )
    assert grids and flat_count[0] and transforms, 'Missing 2D output'
    assert all(m.header.frame_id == 'map_2d' for m in grids)
    assert len(transforms) == 1, 'The gravity-aligned map frame must stay fixed'
    assert all(v in (-1, 0, 100) for v in grids[-1].data)
    header, cells = read_grid_state(output)
    metadata = yaml.safe_load(Path(str(output) + '.yaml').read_text())
    assert header['pcd_fingerprint'] == metadata['pcd_fingerprint']
    up = -np.array(metadata['gravity'])
    up /= np.linalg.norm(up)
    min_height_limit, max_height_limit, min_range, max_range = header['parameters'][:4]
    box = header.get('body_box', {'enabled': False})
    max_height = 0.0
    checked = 0
    for stamp, cloud in slices.items():
        if stamp not in poses or not len(cloud):
            continue
        pose = poses[stamp]
        origin = np.array([pose.position.x, pose.position.y, pose.position.z]) + rotation(
            pose.orientation
        ) @ np.array(metadata['extrinsic_T'])
        delta = cloud - origin
        heights = delta @ up
        max_height = max(max_height, float(np.abs(heights).max()))
        # Final saved gravity differs slightly from per-frame gravity; allow 2 cm.
        assert (
            heights.min() >= min_height_limit - 0.02 and heights.max() <= max_height_limit + 0.02
        ), 'Slice is outside relative height band'
        assert np.linalg.norm(delta - heights[:, None] * up, axis=1).max() <= max_range + 0.02
        if box['enabled']:
            position = np.array([pose.position.x, pose.position.y, pose.position.z])
            body = (cloud - position) @ rotation(pose.orientation)
            inside = np.all(body >= np.array(box['min']) + 1e-5, axis=1) & np.all(
                body <= np.array(box['max']) - 1e-5, axis=1
            )
            assert not np.any(inside), 'Body envelope points leaked into slice'
        checked += 1
    assert checked > 10, 'Insufficient synchronized slice/pose pairs'
    classified = trinary(cells)
    # Interior of min_range is free even without rays; check the current scan pose
    # against a grid published at exactly that scan-end timestamp.
    clear_checks = 0
    world_R_grid = np.array(header['world_R_grid']).reshape(3, 3)
    world_t_grid = np.array(header['world_t_grid'])
    for msg in grids:
        stamp = msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec
        if stamp not in poses or min_range == 0:
            continue
        pose = poses[stamp]
        lidar = np.array([pose.position.x, pose.position.y, pose.position.z]) + rotation(
            pose.orientation
        ) @ np.array(metadata['extrinsic_T'])
        sensor = world_R_grid.T @ (lidar - world_t_grid)
        xs = msg.info.origin.position.x + (np.arange(msg.info.width) + 0.5) * msg.info.resolution
        ys = msg.info.origin.position.y + (np.arange(msg.info.height) + 0.5) * msg.info.resolution
        disk = (ys[:, None] - sensor[1]) ** 2 + (xs[None, :] - sensor[0]) ** 2 < (
            min_range - 1e-4
        ) ** 2
        assert np.any(disk)
        assert np.all(
            np.array(msg.data).reshape(msg.info.height, msg.info.width)[disk] == 0
        ), 'min_range disk is not free'
        clear_checks += 1
    assert clear_checks, 'No synchronized min_range/map check'
    counts = {str(k): int(np.sum(classified == k)) for k in [-1, 0, 100]}
    assert all(counts[k] > 0 for k in counts), 'Expected unknown, free and occupied cells'
    base = str(output.with_suffix('')) + '_2d'
    map_yaml = yaml.safe_load(Path(base + '.yaml').read_text())
    assert map_yaml['image'] == Path(base + '.pgm').name
    assert Path(base + '.pgm').exists()
    timings = [
        float(x)
        for x in re.findall(
            r'Frame processing time: ([0-9.]+) ms', (out / (name + '.log')).read_text()
        )
    ]
    result.update(
        grid_cells=counts,
        slice_frames=checked,
        min_range_checks=clear_checks,
        max_slice_height_m=max_height,
        processing_ms_mean=float(np.mean(timings)),
        processing_ms_p95=float(np.percentile(timings, 95)),
        processing_ms_max=float(np.max(timings)),
    )
    print(json.dumps(result), flush=True)
    return output, result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--bag', default='/home/zzh/dataset/dandong/slam/rosbag2_2026_05_13-15_40_47_0.db3'
    )
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    workspace = Path(__file__).resolve().parents[3]
    rclpy.init(args=[])
    try:
        baseline, a = run(workspace, args.bag, out, 'normal', 8)
        points = read_pcd(baseline)
        yaw, pitch = 0.7, 0.15
        rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        ry = np.array(
            [[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]]
        )
        rotation = rz @ ry
        points[:, :3] = points[:, :3] @ rotation.T + [20, -10, 3]
        marker = np.array([[250.0, 250.0, 30.0, 123.0]], dtype='<f4')
        points = np.concatenate([points, marker])
        old = out / 'old_transformed.pcd'
        write_pcd(old, points)
        metadata = yaml.safe_load(Path(str(baseline) + '.yaml').read_text())
        metadata['gravity'] = (rotation @ metadata['gravity']).tolist()
        if 'saved_pose' in metadata:
            pose = metadata['saved_pose']
            pose['position'] = (rotation @ np.array(pose['position']) + [20, -10, 3]).tolist()
            q = [
                -np.sin(yaw / 2) * np.sin(pitch / 2),
                np.cos(yaw / 2) * np.sin(pitch / 2),
                np.sin(yaw / 2) * np.cos(pitch / 2),
                np.cos(yaw / 2) * np.cos(pitch / 2),
            ]
            pose['orientation_xyzw'] = quaternion_product(q, pose['orientation_xyzw']).tolist()
        metadata['pcd_fingerprint'] = fingerprint(points)
        Path(str(old) + '.yaml').write_text(yaml.safe_dump(metadata))
        continued, b = run(workspace, args.bag, out, 'continued', 6, old)
        assert (
            np.min(np.linalg.norm(read_pcd(continued)[:, :3] - marker[0, :3], axis=1)) < 0.001
        ), 'Old map point was lost'
        reloaded, c = run(workspace, args.bag, out, 'reloaded', 6, continued)
        assert b['map_id'] == c['map_id'], 'Restarted resume changed the map ID'
        assert c['revision'] > b['revision']
        assert np.min(np.linalg.norm(read_pcd(reloaded)[:, :3] - marker[0, :3], axis=1)) < 0.001
        (out / 'summary.json').write_text(json.dumps([a, b, c], indent=2) + '\n')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
