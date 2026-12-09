#!/usr/bin/env python3
"""Opt-in saved-pose relocalization regression using the stationary Dandong bag.

Run in an unused ROS_DOMAIN_ID after building and sourcing the workspace. No
external pose is published. The test creates and stops its own mapper/player
processes; all maps and deliberately modified seeds stay under --output.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
import yaml

from replay_resume_mapping import quaternion_product, run, stop


def stamp(message):
    return message.sec + message.nanosec * 1e-9


def hashes(root):
    return {
        str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in root.rglob('*')
        if path.is_file() and path.name != '.maps.lock'
    }


class Session:
    def __init__(self, workspace, output, name, old_map, timeout=30.0):
        self.node = rclpy.create_node('saved_pose_check_' + name)
        self.status, self.mapping, self.odometry, self.clocks = [], [], [], []
        self.children, self.logs = [], []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(
            String, '/relocalization_status', lambda m: self.status.append(json.loads(m.data)), qos
        )
        self.node.create_subscription(
            String, '/mapping_status', lambda m: self.mapping.append(m.data), qos
        )
        self.node.create_subscription(Odometry, '/Odometry', self.odometry.append, 100)
        self.node.create_subscription(
            Clock, '/clock', lambda m: self.clocks.append(stamp(m.clock)), qos_profile_sensor_data
        )
        self.clients = {
            name: self.node.create_client(Trigger, '/' + name)
            for name in ['relocalize', 'relocalization_result', 'map_save']
        }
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
            'map_file_path:=' + str(output / (name + '.pcd')),
            '-p',
            'resume.enabled:=true',
            '-p',
            'resume.map_path:=' + str(old_map),
            '-p',
            'resume.timeout:=' + str(float(timeout)),
        ]
        try:
            self.mapper = self.launch(command, output / (name + '.log'))
            self.wait(lambda: self.status and self.mapping, 15, 'mapper startup')
            for service, client in self.clients.items():
                self.wait(lambda: client.service_is_ready(), 5, service + ' discovery')
        except BaseException:
            self.close()
            raise

    def launch(self, command, log_path):
        log = log_path.open('w')
        self.logs.append(log)
        child = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        self.children.append(child)
        return child

    def wait(self, predicate, timeout, operation):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert self.mapper.poll() is None, 'Mapper exited during ' + operation
            assert time.monotonic() < deadline, 'Timed out during ' + operation
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def call(self, service, timeout=5):
        future = self.clients[service].call_async(Trigger.Request())
        self.wait(future.done, timeout, service)
        assert future.exception() is None, str(future.exception())
        return future.result()

    def result(self):
        reply = self.call('relocalization_result')
        return reply.success, json.loads(reply.message)

    def play(self, bag, output, name):
        return self.launch(
            [
                'ros2',
                'bag',
                'play',
                str(bag),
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
            output / (name + '_bag.log'),
        )

    def close(self):
        for child in reversed(self.children):
            stop(child)
        for log in self.logs:
            log.close()
        self.node.destroy_node()


def assert_saved_pose(pcd, odometry):
    metadata = yaml.safe_load(Path(str(pcd) + '.yaml').read_text())
    pose = metadata['saved_pose']
    assert pose['frame_id'] == 'map' and pose['child_frame_id'] == 'body'
    matching = min(odometry, key=lambda m: abs(stamp(m.header.stamp) - pose['timestamp']))
    assert (
        abs(stamp(matching.header.stamp) - pose['timestamp']) < 1e-5
    ), 'Saved pose is not a scan pose'
    p, q = matching.pose.pose.position, matching.pose.pose.orientation
    assert np.allclose(pose['position'], [p.x, p.y, p.z], atol=1e-6, rtol=0)
    assert abs(abs(np.dot(pose['orientation_xyzw'], [q.x, q.y, q.z, q.w])) - 1) < 1e-6
    return pose


def test_saved_seed(workspace, bag, output, old_map):
    metadata_path = Path(str(old_map) + '.yaml')
    metadata = yaml.safe_load(metadata_path.read_text())
    pose = metadata['saved_pose']
    expected = np.asarray(pose['position'])
    offset = np.array([0.15, -0.08, 0.04])
    pose['position'] = (expected + offset).tolist()
    pose['orientation_xyzw'] = quaternion_product(
        [0.0, 0.0, np.sin(0.02 / 2), np.cos(0.02 / 2)], pose['orientation_xyzw']
    ).tolist()
    # This is an initial guess from history, never a newly timestamped external measurement.
    pose['timestamp'] = 1.0
    metadata_path.write_text(yaml.safe_dump(metadata))
    original_info = json.loads((old_map.parent / 'map_info.json').read_text())
    original_files = hashes(old_map.parent)
    session = Session(workspace, output, 'saved_offset', old_map)
    try:
        success, pending = session.result()
        assert not success and pending['state'] == 'waiting', pending
        assert pending['source'] == 'saved', pending
        assert not session.call('map_save').success, 'Saving was allowed before relocalization'
        completion = session.clients['relocalize'].call_async(Trigger.Request())
        session.play(bag, output, 'saved_offset')
        session.wait(
            lambda: len(session.clocks) > 1 and session.clocks[-1] - session.clocks[0] >= 6,
            25,
            'saved-pose playback',
        )
        session.wait(completion.done, 5, 'saved-pose service completion')
        response = completion.result()
        assert response.success, response.message
        result = json.loads(response.message)
        assert result['state'] == 'succeeded' and result['source'] == 'saved', result
        success, queried = session.result()
        assert success and queried['state'] == 'succeeded', queried
        assert session.odometry and 'mapping' in session.mapping
        positions = np.array(
            [
                [m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z]
                for m in session.odometry
            ]
        )
        error = np.linalg.norm(positions - expected, axis=1)
        assert error.max() < 0.08, ('Saved seed did not converge', error.max(), result)
        assert (
            error[0] < np.linalg.norm(offset) / 2
        ), 'Initial pose was merely copied without matching'
        saved = session.call('map_save', 10)
        assert saved.success, saved.message
        bundle = json.loads(saved.message)
        assert bundle['map_id'] == original_info['map_id'], 'Update changed map ID'
        new_map = Path(bundle['map_root']) / bundle['map_3d']
        assert new_map.parent != old_map.parent, 'Update overwrote the historical snapshot'
        assert_saved_pose(new_map, session.odometry)
        assert hashes(old_map.parent) == original_files, 'History changed during update'
        return dict(
            case='offset_saved_seed',
            result=result,
            odometry=len(session.odometry),
            max_error_m=float(error.max()),
            map_id=bundle['map_id'],
        )
    finally:
        session.close()


def test_bad_seed(workspace, bag, output, old_map):
    metadata_path = Path(str(old_map) + '.yaml')
    metadata = yaml.safe_load(metadata_path.read_text())
    metadata['saved_pose']['position'][0] += 1000.0
    metadata_path.write_text(yaml.safe_dump(metadata))
    original_files = hashes(old_map.parent.parent)
    session = Session(workspace, output, 'saved_bad', old_map)
    try:
        completion = session.clients['relocalize'].call_async(Trigger.Request())
        session.play(bag, output, 'saved_bad')
        session.wait(completion.done, 20, 'bad-seed rejection')
        response = completion.result()
        assert not response.success, 'A distant seed was accepted'
        result = json.loads(response.message)
        assert result['state'] == 'failed' and result['detail'], result
        success, queried = session.result()
        assert not success and queried['state'] == 'failed', queried
        assert (
            not session.odometry and 'mapping' not in session.mapping
        ), 'Failed seed enabled mapping'
        saved = session.call('map_save')
        assert not saved.success and saved.message, 'Saving was allowed after failed matching'
        assert hashes(old_map.parent.parent) == original_files, 'Failed matching modified map files'
        return dict(case='distant_seed', result=result, odometry=len(session.odometry))
    finally:
        session.close()


def test_paused_clock_timeout(workspace, output, old_map):
    original_files = hashes(old_map.parent.parent)
    session = Session(workspace, output, 'saved_timeout', old_map, timeout=1.0)
    try:
        session.wait(
            lambda: session.status[-1]['state'] == 'failed', 5, 'initial wall-clock timeout'
        )
        success, first = session.result()
        assert not success and first['state'] == 'failed' and first['detail'], first
        assert not session.clocks, 'Timeout test must have no simulated-clock publisher'
        # Retry uses a deferred response; status/map-save services must remain responsive
        # while that request waits for sensor data which will deliberately never arrive.
        start = time.monotonic()
        completion = session.clients['relocalize'].call_async(Trigger.Request())
        session.wait(lambda: session.status[-1]['state'] == 'waiting', 2, 'retry started')
        assert not completion.done(), 'Retry acknowledged success/failure before checking inputs'
        success, pending = session.result()
        assert not success and pending['state'] == 'waiting', pending
        assert not session.call('map_save').success
        session.wait(completion.done, 4, 'retry wall-clock timeout')
        elapsed = time.monotonic() - start
        response = completion.result()
        assert not response.success, response.message
        result = json.loads(response.message)
        assert result['state'] == 'failed' and result['detail'], result
        assert 0.5 < elapsed < 4, ('Timeout did not use wall time', elapsed)
        assert not session.odometry and 'mapping' not in session.mapping
        assert hashes(old_map.parent.parent) == original_files, 'Timeout modified map files'
        return dict(case='paused_clock_retry_timeout', result=result, elapsed_seconds=elapsed)
    finally:
        session.close()


def test_missing_saved_pose(workspace, output, old_map):
    metadata_path = Path(str(old_map) + '.yaml')
    metadata = yaml.safe_load(metadata_path.read_text())
    del metadata['saved_pose']
    metadata_path.write_text(yaml.safe_dump(metadata))
    original_files = hashes(old_map.parent.parent)
    session = Session(workspace, output, 'missing_saved_pose', old_map)
    try:
        success, initial = session.result()
        assert not success and initial['state'] == 'failed' and initial['detail'], initial
        assert 'pose' in initial['detail'].lower(), 'Missing pose failure needs a useful reason'
        start = time.monotonic()
        retried = session.call('relocalize', 2)
        result = json.loads(retried.message)
        assert not retried.success and result['state'] == 'failed' and result['detail'], result
        assert time.monotonic() - start < 2, 'Missing pose retry waited for unavailable inputs'
        assert not session.call('map_save').success
        assert not session.odometry and 'mapping' not in session.mapping and not session.clocks
        assert (
            hashes(old_map.parent.parent) == original_files
        ), 'Missing pose attempt modified map files'
        return dict(case='missing_saved_pose', result=result)
    finally:
        session.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[3])
    parser.add_argument(
        '--bag', default='/home/zzh/dataset/dandong/slam/rosbag2_2026_05_13-15_40_47_0.db3'
    )
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    try:
        baseline, baseline_result = run(args.workspace, args.bag, output, 'normal', 8)
        saved = yaml.safe_load(Path(str(baseline) + '.yaml').read_text())['saved_pose']
        trajectory = np.loadtxt(output / 'normal_trajectory.csv', delimiter=',')
        nearest = trajectory[np.argmin(abs(trajectory[:, 0] - saved['timestamp']))]
        assert (
            abs(nearest[0] - saved['timestamp']) < 1e-5
        ), 'Saved timestamp does not match odometry'
        assert np.allclose(nearest[1:], saved['position'], atol=1e-6, rtol=0)
        results = [
            baseline_result,
            test_saved_seed(args.workspace, args.bag, output, baseline),
            test_bad_seed(args.workspace, args.bag, output, baseline),
            test_paused_clock_timeout(args.workspace, output, baseline),
            test_missing_saved_pose(args.workspace, output, baseline),
        ]
        (output / 'summary.json').write_text(json.dumps(results, indent=2) + '\n')
        print(json.dumps(results, indent=2), flush=True)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
