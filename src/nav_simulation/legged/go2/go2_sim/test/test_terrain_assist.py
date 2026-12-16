"""Exercise the gait adapter with synthetic lidar and measured joint states."""
import importlib.util
import unittest
from pathlib import Path
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

file = Path(__file__).resolve().parents[1] / "scripts/locomotion.py"
spec = importlib.util.spec_from_file_location("go2_locomotion", file)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


class StepRestartTest(unittest.TestCase):
    def test_reverse_request_starts_after_stillness(self):
        restart = mod.StepRestart()
        cmd = np.array([-.126, -.027, -.008])
        dq = np.zeros(12)
        np.testing.assert_array_equal(restart.command(1., cmd, dq), cmd)
        stride = restart.command(1.26, cmd, dq)
        self.assertAlmostEqual(np.linalg.norm(stride[:2]), .21)
        self.assertAlmostEqual(stride[1]/stride[0], cmd[1]/cmd[0])
        self.assertEqual(stride[2], cmd[2])
        np.testing.assert_array_equal(restart.command(1.28, cmd, dq+1.), cmd)
        np.testing.assert_array_equal(restart.command(1.30, cmd, dq), cmd)

    def test_balance_correction_during_static_request(self):
        restart = mod.StepRestart()
        cmd = np.array([-.08, -.07, .01])
        dq = np.zeros(12)
        dq[2] = .7
        restart.command(.1, cmd, dq)
        np.testing.assert_array_equal(restart.command(.5, cmd, dq), cmd)
        restart.command(1., cmd, dq * 0.)
        restart.command(1.1, cmd, dq)
        self.assertAlmostEqual(np.linalg.norm(restart.command(1.26, cmd, dq)[:2]), .21)
        np.testing.assert_array_equal(restart.command(1.28, cmd, np.full(12, .6)), cmd)
        np.testing.assert_array_equal(restart.command(1.31, cmd, dq * 0.), cmd)
        np.testing.assert_array_equal(restart.command(1.6, cmd, dq * 2.), cmd)

    def test_stop_turn_and_clock_reset(self):
        for interrupt in (np.zeros(3), np.array([.15, 0., .5]), np.array([1., 0., 0.])):
            restart = mod.StepRestart()
            cmd = np.array([.15, 0., 0.])
            dq = np.zeros(12)
            restart.command(1., cmd, dq)
            np.testing.assert_array_equal(restart.command(1.3, interrupt, dq), interrupt)
            np.testing.assert_array_equal(restart.command(1.4, cmd, dq), cmd)
            np.testing.assert_array_equal(restart.command(.2, cmd, dq), cmd)


class GaitTest(unittest.TestCase):
    def create_subscription(self, *args):
        self.assertEqual(args[1], "utlidar/cloud")
        return args

    def setUp(self):
        self.a = mod.TerrainAssist(self)
        self.g = np.array([0, 0, -1], dtype=np.float32)
        self.cmd = np.array([1.5, 0.1, 0.2], dtype=np.float32)
        self.a.references(1.0, self.g, self.cmd, np.zeros(12))
        self.msg = PointCloud2(width=20, height=1, point_step=32, row_step=640)
        self.msg.header.frame_id = "utlidar_lidar"
        self.msg.header.stamp.sec = 1
        self.msg.fields = [
            PointField(name=k, offset=4 * i, datatype=7, count=1) for i, k in enumerate("xyz")
        ]
        self.p = np.zeros((20, 8), dtype="<f4")
        self.p[:, 0] = np.tile(np.linspace(0.50, 0.90, 5), 4)
        self.p[:, 1] = np.repeat(np.linspace(-0.2, 0.2, 4), 5)

    def scan(self, z):
        self.p[:, 2] = z
        self.msg.data = self.p.tobytes()
        self.a.scan(self.msg)

    def test_stationary_landing_releases_climb_even_with_new_returns(self):
        self.a.level = 1.
        for i in range(25):
            t = 1. + i * .02
            self.a.last_rise = t
            stride, g = self.a.references(t, self.g, np.zeros(3), np.zeros(12))
        np.testing.assert_array_equal(stride, np.zeros(3))
        np.testing.assert_array_equal(g, self.g)
        self.assertTrue(self.a.ready_to_stand())
        self.a.references(1.50, self.g, self.cmd, np.zeros(12))
        self.assertGreater(self.a.level, 0.)
        self.a.level = 1.
        self.a.references(1.52, np.array([-.2, 0., -.98]), np.zeros(3), np.zeros(12))
        self.assertEqual(self.a.level, 1.)
        self.assertFalse(self.a.ready_to_stand())

    def test_stop_releases_shoulder_bias_before_fixed_stand(self):
        self.a.level = 1.
        for i in range(25):
            t = 1. + i * .02
            self.a.last_rise = t
            self.a.references(t, np.array([-.16, -.04, -.986]), np.zeros(3), np.zeros(12))
        self.assertEqual(self.a.level, 0.)
        self.assertFalse(self.a.ready_to_stand())
        self.a.references(1.50, self.g, np.zeros(3), np.zeros(12))
        self.assertTrue(self.a.ready_to_stand())

    def test_slope_hold_releases_on_motion_or_tilt(self):
        for cause in ('request', 'tilt', 'rotation', 'reset'):
            self.a.reset()
            self.a.gravity = np.array([-.2, 0., -.98])
            idle = np.zeros(3)
            dq = np.zeros(12)
            def apply(t, u, cmd=idle, gyro=idle):
                return self.a.hold_on_slope(t, cmd, gyro, dq, u)
            x, y = np.zeros(12), np.ones(12)
            apply(1., y)
            apply(1.1, y)
            for t in (1.20, 1.22, 1.24, 1.26, 1.28):
                apply(t, x)
            np.testing.assert_array_equal(apply(1.3, x), .2*y)
            np.testing.assert_array_equal(apply(1.4, y), .2*y)
            if cause == 'tilt':
                self.a.gravity[1] += .1
            np.testing.assert_array_equal(apply(.1 if cause == 'reset' else 1.5, y,
                                                self.cmd if cause == 'request' else idle,
                                                self.cmd if cause == 'rotation' else idle), y)
            self.assertIsNone(self.a.support)

    def test_brake_keeps_loaded_front_foot_until_support_expires(self):
        q = np.tile([0., .945, -1.76], 4)
        dq = np.tile([0., .65, -5.42], 4)
        self.a.gravity = np.array([.02, .01, -.99])
        self.a.level = 1.
        self.a.front_support[4] = 62.142
        for t in (62.162, 62.222, 62.282):
            u = np.tile([-.41, 2.70, -4.53], 4)
            self.a.tick = t
            self.a.constrain(np.zeros(3), q, dq, u)
            np.testing.assert_allclose(u[4:6], [.85, -1.58] if t < 62.262 else [2.70,-4.53])
            self.assertEqual(self.a.front_support[4], 62.142)
            np.testing.assert_array_equal(u[1:3], [2.70,-4.53])

    def test_support_during_braking_on_riser(self):
        self.a.gravity = np.array([.12, .01, -.99])
        self.a.level = 1.
        q = np.tile([0., .91, -1.71], 4)
        q[7:9] = [1.12, -.91]
        u = np.array([0., 1.14, -3., 0., .15, -.32, 0., 1.01, -.91, 0., .9, -1.24])
        self.a.constrain(np.zeros(3), q, q*0, u)
        np.testing.assert_allclose(u[1:3], [.65, -1.30])
        np.testing.assert_allclose(u[4:6], [.15, -.32])
        self.assertEqual(u[8], -1.85)
        self.assertEqual(u[11], -1.24)

    def test_reverse_stance_at_landing(self):
        rest = np.tile([0., .8, -1.6], 4)
        request = np.array([-.31, .16, .14])
        for i in range(20):
            stride, _ = self.a.references(2. + i*.02, self.g, request, np.zeros(12))
            np.testing.assert_array_equal(stride, request)
        u = self.a.stance(rest)
        np.testing.assert_allclose(u, np.tile([0., .62, -1.24], 4))
        np.testing.assert_array_equal(rest, np.tile([0., .8, -1.6], 4))
        for i in range(20):
            self.a.references(3. + i*.02, self.g, np.zeros(3), np.zeros(12))
        np.testing.assert_array_equal(self.a.stance(rest), rest)
        self.assertTrue(self.a.ready_to_stand())

    def test_configured_lidar_frame(self):
        self.a = mod.TerrainAssist(self, lidar_frame="test_lidar")
        self.a.references(1.0, self.g, self.cmd, np.zeros(12))

        self.scan(-0.33)
        self.assertLess(self.a.last_rise, 0.)

        self.msg.header.frame_id = "test_lidar"
        self.scan(-0.33)
        self.assertEqual(self.a.last_rise, 1.)

    def test_ignored(self):
        self.scan(-0.48)
        self.scan(np.nan)
        self.msg.fields[1].offset = 12
        self.scan(-0.33)
        self.msg.fields[1].offset = 4
        self.msg.header.frame_id = "world"
        self.scan(-0.33)
        self.msg.header.frame_id = "utlidar_lidar"
        self.p[:, 1] = 0.1
        self.scan(-0.33)
        v, g = self.a.references(1.1, self.g, self.cmd, np.zeros(12))
        self.assertEqual(self.a.level, 0)
        np.testing.assert_array_equal(self.cmd, v)
        np.testing.assert_array_equal(self.g, g)

    def test_turn_into_rise(self):
        self.p[:, 1] += 0.22
        self.scan(-0.33)
        self.assertLess(self.a.last_rise, 0.)
        self.a.references(1.0, self.g, np.array([0.62, 0.20, 0.74]), np.zeros(12))
        self.scan(-0.33)
        self.assertEqual(self.a.last_rise, 1.)
        self.a.reset()
        self.assertEqual(self.a.travel_angle, 0.)

    def test_far_edge(self):
        self.p[:, 0] += 0.66
        self.scan(-0.33)
        self.assertLess(self.a.last_rise, 0.)
        self.p[:10, 0] = 1.41
        self.p[10:, 0] = 1.53
        self.p[:, 1] = -0.33
        for i in range(2):
            self.msg.header.stamp.nanosec = i * 100000000
            self.scan(np.repeat([-0.45, -0.474], 10))
        self.assertEqual(self.a.last_drop, 1.1)

    def test_descending_edge(self):
        self.p[:10, 0] = 0.57
        self.p[10:, 0] = 0.81
        self.p[:, 1] = 0.44
        self.scan(np.repeat([-0.44, -0.48], 10))
        self.a.references(1.01, self.g, self.cmd, np.zeros(12))
        self.assertEqual(self.a.drop, 0)
        self.msg.header.stamp.nanosec = 100000000
        self.scan(np.repeat([-0.44, -0.48], 10))
        for i in range(16):
            stride, _ = self.a.references(1.1 + 0.02 * i, self.g, self.cmd, np.zeros(12))
        self.assertAlmostEqual(stride[0], 0.40)
        self.assertEqual(self.a.drop, 1)
        self.assertEqual(self.a.level, 0)
        q = np.tile([0.0, 0.8, -1.5], 4)
        u = self.a.stance(q)
        np.testing.assert_array_equal(q[::3], u[::3])
        self.assertTrue(np.all((u - q)[2::3] > 0.0))
        np.testing.assert_allclose(q[1::3] + q[2::3] / 2, u[1::3] + u[2::3] / 2)
        self.a.reset()
        np.testing.assert_array_equal(self.a.stance(q), q)

    def test_front_and_rear_support_on_descent(self):
        self.a.drop = 1.0
        q = np.tile([0.0, 0.8, -1.5], 4)
        u = self.a.stance(q)
        np.testing.assert_allclose(u[1::3] + u[2::3] / 2, q[1::3] + q[2::3] / 2)
        np.testing.assert_allclose(u[2::3], [-0.90, -0.90, -0.90, -0.90])
        self.a.level = 1.
        np.testing.assert_allclose(self.a.stance(q)[2::3], [-1.30, -1.30, -1.50, -1.50])

    def test_down_step_swing_braking(self):
        self.a.drop = 1.
        q = np.tile([0., 0.8, -1.5], 4)
        q[4:6] = [0.35, -1.09]
        dq = np.zeros(12)
        dq[4:6] = [-1.86, 5.72]
        u = q.copy()
        u[4:6] = [0.38, -0.91]
        self.a.constrain(self.cmd, q, dq, u)
        self.assertAlmostEqual(u[4], 0.75)
        self.assertAlmostEqual(u[5], -0.91)
        np.testing.assert_array_equal(u[6:], q[6:])
        u = q.copy()
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_array_equal(u, q)

    def test_thigh_braking_through_knee_stop(self):
        self.a.drop = 1.
        q = np.tile([0., 0.8, -1.5], 4)
        for thigh, knee, dt, dk in ((.21, -1.50, -5.46, 7.63),
                                   (.26, -1.09, 7.02, 3.07),
                                   (.32, -.84, 7.15, 0.),
                                   (.45, -1.55, -7.51, 3.05),
                                   (.38, -.85, 5.59, -11.17)):
            q[1:3] = [thigh, knee]
            dq = np.zeros(12)
            dq[1:3] = [dt, dk]
            u = q.copy()
            self.a.constrain(self.cmd, q, dq, u)
            self.assertAlmostEqual(u[1], .60 if knee < -1.4 else .75)
            self.assertAlmostEqual(u[2], knee)

    def test_braking_after_descent(self):
        self.a.drop = 1.
        self.a.last_drop = 1.
        v, _ = self.a.references(1., self.g, np.array([.34,.04,-.12]), np.ones(12))
        self.assertAlmostEqual(v[0], .221)
        for i in range(17):
            v, _ = self.a.references(1.02 + i * .02, self.g, np.zeros(3), np.zeros(12))
        np.testing.assert_array_equal(v, np.zeros(3))
        self.assertEqual(self.a.drop, 0.)

    def test_landing_command_precedes_measured_extension(self):
        self.a.drop = 1.
        q = np.tile([0., .8, -1.5], 4)
        q[4:6] = [.59, -1.14]
        dq = np.zeros(12)
        dq[4:6] = [-3.51, -1.72]
        u = q.copy()
        u[4:6] = [.39, -.95]
        self.a.constrain(self.cmd, q, dq, u)
        self.assertGreaterEqual(u[4], .72)
        self.assertAlmostEqual(u[5], -.95)

    def test_short_leading_step_before_knee_extension(self):
        self.a.drop = 1.
        q = np.tile([0., .43, -1.39], 4)
        dq = np.tile([0., -3.41, -.89], 4)
        u = np.tile([0., .30, -1.37], 4)
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[1::3], [.55,.55,.30,.30])

    def test_predict_leading_step_while_knee_still_flexing(self):
        self.a.drop = 1.
        q = np.tile([0., .68, -1.53], 4)
        dq = np.tile([0., -4.76, -12.10], 4)
        u = np.tile([0., .335, -1.43], 4)
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[1::3], [.55, .55, .335, .335])

    def test_extension_beyond_knee_stop(self):
        self.a.drop = 1.
        q = np.tile([0., .58, -.96], 4)
        dq = np.tile([0., .85, .98], 4)
        u = np.tile([0., .11, -.45], 4)
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[1::3], .55)

    def test_rear_landing_with_flexed_knee(self):
        self.a.drop = 1.
        self.a.gravity = np.array([-.10, .02, -.995])
        q = np.tile([0., .804, -1.759], 4)
        dq = np.tile([0., -3.68, 4.63], 4)
        u = np.tile([0., .783, -1.285], 4)
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[1::3], [.783, .783, .85, .85])
        np.testing.assert_allclose(u[2::3], -1.285)

    def test_shank_support_under_load(self):
        self.a.drop = 1.
        q = np.tile([0., .52, -.90], 4)
        dq = np.tile([0., 3.46, -5.44], 4)
        u = np.tile([0., .75, -.86], 4)
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[2::3], -.60)
        q[1::3] = .68
        u = np.tile([0., .75, -.86], 4)
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[2::3], -.86)

    def test_early_landing(self):
        self.a.drop = 1.0
        q = np.tile([0.0, 0.8, -1.5], 4)
        q[1:3] = [0.63, -1.85]
        q[7:9] = [0.85, -1.78]
        u = self.a.stance(q)
        self.assertGreater(u[1] + u[2], q[1] + q[2])
        self.assertGreater(u[7] + u[8], q[7] + q[8])

    def test_shoulder_support(self):
        self.a.level = 1.
        q = np.tile([0.0, 0.8, -1.5], 4)
        u = self.a.stance(q)
        self.assertTrue(np.all(u[2:6:3] > q[2:6:3]))
        np.testing.assert_allclose(q[1::3]+q[2::3]/2, u[1::3]+u[2::3]/2)
        np.testing.assert_array_equal(u[6:], q[6:])

    def test_folded_front_leg(self):
        self.a.level = 1.0
        q = np.tile([0.0, 0.8, -1.5], 4)
        q[3:6] = [0.2, 1.27, -2.15]
        dq = np.zeros(12)
        dq[4] = 5.0
        u = q.copy()
        u[3:6] = [1.42, 2.62, -4.70]
        self.a.constrain(self.cmd, q, dq, u)
        self.assertAlmostEqual(u[5], -1.65)
        self.assertLess(u[4], q[4])
        self.assertLessEqual(abs(u[3]), 0.55)
        np.testing.assert_array_equal(u[6:], q[6:])

    def test_front_toe_off_and_opposite_leg(self):
        q = np.tile([0.0, 0.8, -1.5], 4)
        dq = np.zeros(12)
        self.a.level = 1.0
        q[4:6] = [0.87, -1.57]
        dq[5] = -6.21
        q[7], dq[7] = 1.23, 12.0
        u = q.copy()
        u[5], u[7] = -1.93, 2.09
        self.a.constrain(self.cmd, q, dq, u)
        self.assertAlmostEqual(u[5], -2.17)
        self.assertLess(u[7], 1.45)
        self.a.gravity = np.array([-0.25, 0., -0.968])
        u[5], u[7] = -1.93, 2.09
        self.a.constrain(self.cmd, q, dq, u)
        self.assertAlmostEqual(u[5], -2.17)
        self.assertAlmostEqual(u[7], 2.09)
        np.testing.assert_array_equal(u[:3], q[:3])

    def test_stop_and_turn(self):
        for v in ([0, 0, 0], [0, 0, 1], [0.02, 0.01, 0], [0.1, 0.04, -0.8]):
            cmd = np.array(v, dtype=np.float32)
            out, _ = self.a.references(1.0, self.g, cmd, np.zeros(12))
            np.testing.assert_array_equal(cmd, out)
        cmd = np.array([0.09, -0.09, 0])
        out, _ = self.a.references(1.0, self.g, cmd, np.zeros(12))
        self.assertGreater(np.linalg.norm(out), 0.2)
        self.assertAlmostEqual(out[0], -out[1])

    def test_no_step_and_stop(self):
        cmd = np.array([0.2533, 0.0279, -0.0112])
        for i in range(36):
            v, _ = self.a.references(1 + i * 0.02, self.g, cmd, np.zeros(12))
        self.assertGreater(v[0], 0.50)
        self.assertLessEqual(np.linalg.norm(v[:2]), 0.62001)
        for i in range(60):
            v, _ = self.a.references(2 + i * 0.02, self.g, cmd, np.ones(12))
        np.testing.assert_array_equal(v, cmd)
        for i in range(36):
            self.a.references(4 + i * 0.02, self.g, cmd, np.zeros(12))
        v, _ = self.a.references(5, self.g, np.zeros(3), np.zeros(12))
        np.testing.assert_array_equal(v, np.zeros(3))

    def test_rise_with_moving_joints_and_slow_tracking_reference(self):
        self.scan(-0.33)
        cmd = np.array([0.182, 0.022, 0.017])
        for i in range(22):
            stride, _ = self.a.references(1 + i * 0.02, self.g, cmd, np.ones(12))
        self.assertAlmostEqual(stride[0], 0.50)
        # Existing low-speed compensation acts on both planar components.
        self.assertAlmostEqual(stride[1], cmd[1] * 0.21 / np.linalg.norm(cmd[:2]))
        self.assertEqual(stride[2], cmd[2])
        for command in ([0., 0., 0.], [0.26, 0., 0.8], [0.22, 0.3, 0.]):
            stride, _ = self.a.references(1.5, self.g, np.array(command), np.ones(12))
            np.testing.assert_array_equal(stride, command)

    def test_climbing_from_static_stance_with_large_request(self):
        self.scan(-0.33)
        cmd = np.array([0.87, -0.018, -0.035])
        for i in range(55):
            stride, _ = self.a.references(1 + i * 0.02, self.g, cmd, np.zeros(12))
            self.assertLessEqual(stride[0], cmd[0])
            if i == 22:
                self.assertAlmostEqual(stride[0], 0.50)
        self.assertAlmostEqual(stride[0], 0.80)
        self.assertAlmostEqual(stride[1] / stride[0], cmd[1] / cmd[0])
        self.assertEqual(stride[2], cmd[2])
        stride, _ = self.a.references(2.12, self.g, cmd, np.ones(12))
        self.assertAlmostEqual(stride[0], 0.50)
        self.assertIsNone(self.a.stance_since)
        stride, _ = self.a.references(2.14, self.g, np.zeros(3), np.zeros(12))
        np.testing.assert_array_equal(stride, np.zeros(3))

    def test_unload_extended_hind_leg_only_in_persistent_stance(self):
        self.scan(-0.33)
        cmd = np.array([0.92, -0.027, 0.002])
        q = np.array([-.20,.63,-1.31, .49,.62,-1.84, -.12,1.46,-1.31, .06,1.33,-2.07])
        for i in range(60):
            self.a.references(1 + i * 0.02, self.g, cmd, np.zeros(12))
            u = q.copy()
            self.a.constrain(cmd, q, np.zeros(12), u)
            if i == 35:
                self.assertAlmostEqual(u[8], -1.85)
        self.assertAlmostEqual(u[8], -2.25)
        self.assertEqual(u[11], q[11])
        self.a.references(2.2, self.g, cmd, np.ones(12))
        self.assertEqual(self.a.unload, 0)
        self.a.reset()
        self.assertEqual(self.a.unload, 0)

    def test_static_rise_with_small_forward_request(self):
        self.scan(-0.33)
        cmd = np.array([0.16, 0.05, -0.05])
        q = np.tile([0., .8, -1.5], 4)
        q[7:9] = [1.36, -1.29]
        for i in range(60):
            stride, _ = self.a.references(1 + i * 0.02, self.g, cmd, np.zeros(12))
        self.assertAlmostEqual(stride[0], 0.62)
        u = q.copy()
        self.a.constrain(cmd, q, np.zeros(12), u)
        self.assertAlmostEqual(u[8], -2.25)
        stride, _ = self.a.references(2.21, self.g, np.zeros(3), np.zeros(12))
        np.testing.assert_array_equal(stride, np.zeros(3))
        self.assertEqual(self.a.unload, 0.)

    def test_rocking_hind_leg(self):
        self.scan(-0.33)
        cmd = np.array([0.18, 0.02, -0.02])
        q = np.tile([0., .8, -1.5], 4)
        q[7:9], q[10:12] = [1.41, -1.35], [1.53, -2.10]
        for i in range(60):
            dq = np.full(12, (-1.)**i)
            self.a.references(1 + i * 0.02, np.array([-.33, -.13, -.935]), cmd, dq)
            u = q.copy()
            self.a.constrain(cmd, q, dq, u)
        self.assertAlmostEqual(u[8], -2.25)
        np.testing.assert_array_equal(u[10:], q[10:])
        q[7:9] = [1.29, -1.52]
        u = q.copy()
        self.a.constrain(cmd, q, dq, u)
        self.assertAlmostEqual(u[8], -2.25)
        q[7] = 0.9
        u = q.copy()
        self.a.constrain(cmd, q, dq, u)
        self.assertIsNone(self.a.trailing_since[7])
        np.testing.assert_array_equal(u[7:9], q[7:9])

    def test_folded_hind_support(self):
        self.a.level = 1.
        for hip, sign in ((6, 1.), (9, -1.)):
            q = np.tile([0., .8, -1.5], 4)
            q[hip:hip+3] = [.43 * sign, 1.29, -1.41]
            u = q.copy()
            u[hip+2] = -3.57
            self.a.constrain(self.cmd, q, np.zeros(12), u)
            self.assertAlmostEqual(u[hip], sign * .2)
            self.assertAlmostEqual(u[hip+2], -1.85)

    def test_hind_support_before_front_shank_touches_tread(self):
        self.a.level = 1.
        self.a.gravity = np.array([-.27, .15, -.95])
        q = np.array([0., .88, -1.58, 0., .62, -1.79,
                      0., 1.55, -1.95, 0., 1.45, -1.73])
        for thigh, expected in [(1.55, -1.65), (1.1, -2.0)]:
            q[7] = thigh
            u = q.copy()
            u[8] = -2.0
            self.a.constrain(self.cmd, q, np.zeros(12), u)
            self.assertAlmostEqual(u[8], expected)

    def test_rear_support_at_high_pitch(self):
        self.scan(-0.33)
        g = np.array([-.45, -.14, -.882])
        for i in range(60):
            _, observed = self.a.references(1 + i * .02, g, self.cmd, np.zeros(12))
        np.testing.assert_array_equal(observed, g)
        q = np.tile([0., .8, -1.5], 4)
        q[7:9] = [1.42, -1.35]
        u = q.copy()
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertAlmostEqual(u[8], -1.65)
        np.testing.assert_array_equal(u[9:], q[9:])

    def test_diagonal_support_after_unsuccessful_lift(self):
        self.scan(-0.33)
        q = np.array([-.29,.58,-1.45, .43,.63,-1.81, -.09,1.58,-1.65, .03,1.35,-2.17])
        cmd = np.array([.88, .04, -.01])
        for i in range(80):
            self.a.references(1 + i * .02, np.array([-.34, -.2, -.92]), cmd, np.zeros(12))
            u = q.copy()
            self.a.constrain(cmd, q, np.zeros(12), u)
            if i == 60:
                np.testing.assert_array_equal(u[:6], q[:6])
        self.assertAlmostEqual(u[3], .2)
        self.assertAlmostEqual(u[5], -1.2)
        np.testing.assert_array_equal(u[:3], q[:3])

    def test_hind_lift_before_retrying_swing(self):
        self.a.level = 1.
        self.a.tick = 3.35
        self.a.trailing_since[7] = 1.
        q = np.tile([0., .8, -1.5], 4)
        q[7:9] = [1.40, -1.55]
        u = q.copy()
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[7:9], [1.50, -2.65])
        q[8] = -1.90
        u = q.copy()
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertAlmostEqual(u[7], .75)

    def test_repeated_lift_clears_braced_toe(self):
        self.a.level = 1.
        self.a.tick = 4.15
        self.a.trailing_since[7] = 1.
        q = np.tile([0., .8, -1.5], 4)
        q[7:9] = [1.49, -1.78]
        u = q.copy()
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[7:9], [.75, -2.65])

    def test_rear_foot_support_through_lateral_slip(self):
        self.a.level = 1.
        for side,leg in [(1,7),(-1,10)]:
            self.a.gravity = np.array([-.45,-side*.41,-.79])
            q = np.tile([0., 1.13, -1.80], 4)
            u = np.tile([0., -.24, -2.66], 4)
            self.a.constrain(self.cmd, q, np.zeros(12), u)
            np.testing.assert_allclose(u[leg:leg+2], [1., -1.55])

    def test_lateral_support(self):
        self.a.level = 1.
        self.a.gravity = np.array([-.34, -.18, -.92])
        q = np.tile([0., .8, -1.5], 4)
        u = q.copy()
        u[8] = u[11] = -2.25
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertAlmostEqual(u[8], -1.65)
        self.assertAlmostEqual(u[11], -2.25)

    def test_diagonal_recovery_prevents_rearward_front_swing(self):
        self.a.level = 1.
        self.a.tick = 2.5
        self.a.trailing_since[7] = 1.
        q = np.tile([0., .8, -1.5], 4)
        q[7:9] = [1.4, -1.54]
        q[1:3] = [.38, -.84]
        u = q.copy()
        u[4:6] = [2.57, -2.05]
        u[1] = -.54
        dq = np.zeros(12)
        dq[1] = -16.98
        self.a.constrain(self.cmd, q, dq, u)
        self.assertAlmostEqual(u[1], .55)
        self.assertAlmostEqual(u[4], .85)
        self.assertAlmostEqual(u[5], -1.20)

    def test_lift_before_swing(self):
        self.a.level = 1.
        self.a.tick = 2.5
        self.a.trailing_since[7] = 1.
        q = np.tile([0., .8, -1.5], 4)
        q[7:9] = [1.38, -1.67]
        u = q.copy()
        u[7] = .45
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertGreater(u[7], q[7])
        self.assertLess(u[8], q[8])
        q[8] = -1.98
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertLess(u[7], q[7])

    def test_trailing_calf_clearance_on_rise(self):
        self.a.level = 1.
        self.a.gravity = np.array([-.48, .21, -.85])
        q = np.tile([0., .8, -1.5], 4)
        q[10:12] = [1.84, -1.68]
        u = q.copy()
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertAlmostEqual(u[10], 1.)
        self.assertAlmostEqual(u[11], -2.)

    def test_bounded_wait_for_loaded_knee(self):
        self.a.level = 1.
        self.a.tick = 3.35
        self.a.trailing_since[7] = 1.
        q = np.tile([0., .8, -1.5], 4)
        q[7:9] = [1.62, -1.75]
        u = q.copy()
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertAlmostEqual(u[7], .75)
        self.assertAlmostEqual(u[8], -2.25)
        self.assertAlmostEqual(u[5], -1.2)

    def test_support_before_front_knee_folds(self):
        self.a.level = 1.
        q = np.tile([0., .8, -1.5], 4)
        q[4:6] = [1.16, -1.98]
        dq = np.zeros(12)
        dq[4:6] = [3.1, -5.7]
        u = q.copy()
        u[3:6] = [.66, 1.10, -3.11]
        self.a.constrain(self.cmd, q, dq, u)
        self.assertAlmostEqual(u[4], .90)
        self.assertAlmostEqual(u[5], -1.65)

    def test_support_during_velocity_reversal(self):
        self.a.level = 1.
        self.a.front_support[4] = 10.882
        q = np.tile([0., .8, -1.5], 4)
        for t, expected in [(10.902, -1.65), (10.982, -1.65), (11.062, -1.65), (11.202, -2.85)]:
            self.a.tick = t
            u = q.copy()
            u[3:6] = [.55, 1.15, -2.85]
            self.a.constrain(self.cmd, q, np.zeros(12), u)
            self.assertAlmostEqual(u[5], expected)
        self.a.reset()
        self.assertLess(self.a.front_support[4], 0.)

    def test_front_support_during_roll(self):
        self.a.level = 1.
        self.a.gravity = np.array([-.39, .41, -.82])
        q = np.tile([0., .47, -1.22], 4)
        u = np.tile([.55, 2.40, -2.46], 4)
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[4:6], [.90, -1.55])
        np.testing.assert_allclose(u[1:3], [2.40, -2.46])

    def test_release_extended_leg_on_turn(self):
        self.a.drop = 1.
        q = np.tile([0., 1.09, -.84], 4)
        u = np.tile([0., .25, .98], 4)
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[1::3], .25)
        np.testing.assert_allclose(u[2::3], -.84)

    def test_front_support_before_saturation(self):
        self.a.level = 1.
        self.a.gravity = np.array([.10, -.12, -.99])
        q = np.tile([0., .8, -1.3], 4)
        q[1:3] = [1.04, -1.9]
        u = q.copy()
        u[1:3] = [.85, -2.31]
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[1:3], [.65, -1.30])
        np.testing.assert_allclose(u[3:], q[3:])

    def test_front_support_before_fast_knee_fold(self):
        self.a.level = 1.
        self.a.gravity = np.array([.08, -.06, -.995])
        q = np.tile([0., .8, -1.5], 4)
        q[4:6] = [.90, -1.70]
        dq = np.zeros(12)
        dq[4:6] = [11.55, -20.06]
        u = q.copy()
        u[4:6] = [1.47, -3.37]
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[4:6], [.70, -1.37])

    def test_front_support_when_tipping_forward(self):
        self.a.level = 1.
        self.a.gravity = np.array([.14, .06, -.99])
        q = np.tile([0., 1.19, -2.15], 4)
        u = np.tile([.55, 1.1, -3.56], 4)
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[1:6:3], .65)
        np.testing.assert_allclose(u[2:6:3], -1.30)

    def test_fold_at_neutral_abduction(self):
        self.a.level = 1.
        q = np.tile([0., 1.27, -1.96], 4)
        dq = np.tile([0., 2., -5.], 4)
        u = np.tile([-.27, 1.10, -4.15], 4)
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[1:6:3], .90)
        np.testing.assert_allclose(u[2:6:3], -1.65)

    def test_front_toe_against_riser(self):
        self.a.level = 1.
        self.a.gravity = np.array([-.07, .1, -.99])
        for leg, angle in [([1.05,-1.8], 1.13), ([1.10,-1.94], .92)]:
            q = np.tile([0., .8, -1.5], 4)
            q[4:6] = leg
            u = q.copy()
            u[4:6] = [.75, -2.1]
            self.a.constrain(self.cmd, q, np.zeros(12), u)
            np.testing.assert_allclose(u[4:6], [angle, -2.45])

    def test_extended_hind_foot_against_edge(self):
        self.a.level = 1.
        self.a.gravity = np.array([-.34, -.18, -.92])
        q = np.tile([0., .8, -1.5], 4)
        q[7:9] = [1.64, -1.28]
        dq = np.zeros(12)
        dq[7:9] = [.74, 2.14]
        u = q.copy()
        self.a.constrain(self.cmd, q, dq, u)
        np.testing.assert_allclose(u[7:9], [1.4, -2.45])

    def test_rolling_trunk_preserves_stance_width(self):
        self.a.level = 1.
        self.a.gravity = np.array([-.32, -.24, -.92])
        q = np.tile([0., .8, -1.5], 4)
        u = q.copy()
        u[0] = u[3] = .55
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertAlmostEqual(u[0], .10)
        self.assertAlmostEqual(u[3], .55)

    def test_stop_with_hind_feet_still_climbing(self):
        self.a.last_drop = 1.
        incline = np.array([-.32, -.06, -.945])
        self.a.references(1.02, incline, self.cmd, np.zeros(12))
        self.assertEqual(self.a.drop, 0.)
        v, _ = self.a.references(1.04, incline, np.zeros(3), np.zeros(12))
        np.testing.assert_array_equal(v, np.zeros(3))
        self.assertFalse(self.a.ready_to_stand())
        self.a.references(1.06, self.g, self.cmd, np.zeros(12))
        self.assertTrue(self.a.ready_to_stand())
        self.assertEqual(self.a.drop, 0.)

    def test_diagonal_command_on_stair_landing(self):
        self.a.level = 1.
        self.a.last_rise = 1.
        cmd = np.array([.93, -.26, .21])
        v, _ = self.a.references(1.02, self.g, cmd, np.ones(12))
        self.assertAlmostEqual(v[1] / v[0], cmd[1] / cmd[0])
        self.assertAlmostEqual(v[2], cmd[2])
        self.a.references(1.04, self.g, np.zeros(3), np.zeros(12))
        self.assertFalse(self.a.ready_to_stand())

    def test_support_precedes_another_lift(self):
        self.a.level = 1.
        self.a.gravity = np.array([-.07, .02, -.99])
        self.a.front_support[1] = .96
        self.a.tick = 1.
        q = np.tile([0., 1.05, -1.80], 4)
        u = np.tile([-.24, .9, -3.1], 4)
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        self.assertAlmostEqual(u[2], -1.65)
        self.assertAlmostEqual(u[5], -2.45)

    def test_hip_splay_on_braced_front_pair(self):
        self.a.level = 1.
        self.a.tick = 25.862
        for side in (1, 4):
            self.a.front_support[side] = 25.842
            q = np.tile([0., .8, -1.5], 4)
            q[:6] = [-.12, 1.13, -1.55, .15, .76, -1.07]
            for knee, limit in [(-1.55, .25), (-1.90, .55)]:
                q[side + 1] = knee
                u = q.copy()
                u[0], u[3] = -.55, .55
                self.a.constrain(self.cmd, q, np.zeros(12), u)
                np.testing.assert_allclose(u[[0, 3]], [-limit, limit])
            self.a.front_support[side] = -float("inf")

    def test_braced_pair_stays_loaded_during_forward_pitch(self):
        self.a.level = 1.
        self.a.gravity = np.array([.16, -.07, -.98])
        self.a.tick = 103.48
        self.a.front_support[1] = 103.46
        q = np.tile([0., .8, -1.5], 4)
        q[:6] = [-.25, 1.22, -1.78, .26, .88, -1.54]
        u = q.copy()
        u[:6] = [-.55, 1.1, -2.2, .55, .36, -1.12]
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[[0, 3]], [-.25, .25])

    def test_braced_thigh_rejects_intermittent_fold_on_riser(self):
        self.a.level = 1.
        self.a.tick = 57.622
        self.a.front_support[4] = 57.602
        q = np.tile([0., .8, -1.5], 4)
        q[4:6] = [1.25, -1.62]
        u = q.copy()
        u[4:6] = [1.92, -2.70]
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[4:6], [.90, -1.65])
        self.a.tick += .14
        u[4:6] = [1.92, -2.70]
        self.a.constrain(self.cmd, q, np.zeros(12), u)
        np.testing.assert_allclose(u[4:6], [1.92, -2.70])

    def test_rise_decay(self):
        self.scan(-0.33)
        for t in range(20):
            v, g = self.a.references(1.1 + t * 0.02, self.g, self.cmd, np.zeros(12))
        self.assertAlmostEqual(self.a.level, 1.0)
        self.assertGreater(g[0], 0)
        self.assertAlmostEqual(np.linalg.norm(g), 1.0)
        self.assertLess(v[0], self.cmd[0])
        self.assertAlmostEqual(v[1] / v[0], self.cmd[1] / self.cmd[0])
        self.assertEqual(v[2], self.cmd[2])
        self.assertEqual(self.cmd[0], 1.5)
        self.assertEqual(self.g[0], 0.0)
        for t in range(22):
            v, g = self.a.references(4 + t * 0.02, self.g, self.cmd, np.zeros(12))
        self.assertEqual(self.a.level, 0.0)
        np.testing.assert_array_equal(self.cmd, v)
        np.testing.assert_array_equal(self.g, g)
        self.a.reset()
        self.assertIsNone(self.a.gravity)


if __name__ == "__main__":
    unittest.main()
