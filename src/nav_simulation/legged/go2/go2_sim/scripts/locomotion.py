#!/usr/bin/env python3
# Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
"""Go2 locomotion inference with the pinned rl_sar observation/action contract.
The optional terrain adapter also uses forward lidar returns. Neither mode
uses a map, planned trajectory, or world pose.
"""
from pathlib import Path
import numpy as np
import torch
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Imu, PointCloud2
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory


class StepRestart:
    """Request a step only when a slow translation leaves the joints idle."""

    def __init__(self):
        self.since = None

    def command(self, t, command, dq):
        speed = np.linalg.norm(command[:2])
        # A single knee balancing the stance can cross the idle
        # threshold for a few ticks. Use hysteresis only after all
        # joints have settled. A swing or coordinated motion resets it.
        peak = np.max(np.abs(dq))
        quiet = peak < .5 or (
            self.since is not None and t >= self.since
            and peak < 1. and np.mean(np.square(dq)) < .35 ** 2
        )
        if not (.07 < speed < .21 and abs(command[2]) < .35 and quiet):
            self.since = None
            return command
        if self.since is None or t < self.since:
            self.since = t
        # Match the terrain adapter's minimum walking request. Keep
        # the actual controller command and an explicit stop intact.
        ramp = np.clip((t - self.since - .15) / .10, 0., 1.)
        stride = command.copy()
        stride[:2] *= 1. + ramp * (.21 / speed - 1.)
        return stride


class TerrainAssist:
    """Adapt the policy's pitch reference and joint targets on detected rises.

    Input is in the Go2 simulator lidar frame, 15 cm above the trunk. This
    adapter never publishes IMU, odometry, or velocity commands.
    """

    def __init__(self, node, lidar_frame="utlidar_lidar"):
        self.lidar_frame = lidar_frame
        self.reset()
        self.subscription = node.create_subscription(
            PointCloud2, "utlidar/cloud", self.scan, qos_profile_sensor_data
        )

    def reset(self):
        self.gravity = None
        self.travel_angle = 0.0
        self.last_rise = -float("inf")
        self.last_drop = -float("inf")
        self.drop_candidate = -float("inf")
        self.drop = 0.0
        self.reverse = 0.0
        self.brake_since = None
        self.support = None
        self.brake_targets = []
        self.restart_speed = 0.0
        self.level = 0.0
        self.stance_since = None
        self.unload = 0.0
        self.trailing_since = {7: None, 10: None}
        self.tick = 0.0
        self.front_support = {1: -float("inf"), 4: -float("inf")}

    def scan(self, msg):
        if self.gravity is None or msg.header.frame_id != self.lidar_frame:
            return
        # sensors.cpp publishes contiguous float32 XYZ at the start of each point.
        if (
            msg.is_bigendian
            or msg.point_step != 32
            or msg.row_step != 32 * msg.width
            or len(msg.data) != msg.row_step * msg.height
            or [(f.name, f.offset, f.datatype, f.count) for f in msg.fields[:3]]
            != [("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1)]
        ):
            return
        points = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 8)
        box = points[(points[:, 0] > 0.34) & (points[:, 0] < 1.6) & (abs(points[:, 1]) < 0.65), :3]
        g = self.gravity
        height = -box[:, 0] * g[0] - box[:, 1] * g[1] - (box[:, 2] + 0.15) * g[2]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        raised = box[(box[:, 0] < 1.1) & (height > -0.245) & (height < -0.045)]
        # During a turn the leading front foot can reach the next step
        # before the trunk faces it. Also check the direction of travel.
        def spans_path(angle):
            x, y = raised[:, 0], raised[:, 1]
            lateral = y * np.cos(angle) - x * np.sin(angle)
            mask = abs(lateral) < 0.45
            return (np.count_nonzero(mask) > 10 and lateral[mask].min() < -0.12
                    and lateral[mask].max() > 0.12 and np.ptp(x[mask]) > 0.12)

        if spans_path(0.0) or (abs(self.travel_angle) > 0.1 and spans_path(self.travel_angle)):
            self.last_rise = stamp
            self.drop_candidate = self.last_drop = -float("inf")
            return
        # The trunk occludes some downward beams in the centre. Check the
        # two sides independently so oblique edges don't average away.
        support = (height > -0.46) & (height < -0.245)
        for side in (-1, 1):
            mask = support & (side * box[:, 1] > 0)
            x, z = box[mask, 0], height[mask]
            previous = None
            # Look farther for drops to allow two scans, a stride to
            # extend the legs and time to brake before the leading foot.
            for centre in (0.45, 0.57, 0.69, 0.81, 0.93, 1.05, 1.17, 1.29, 1.41, 1.53):
                samples = z[abs(x - centre) < 0.06]
                if len(samples) < 10:
                    continue
                current = np.median(samples)
                if previous is not None and previous - current > 0.020:
                    # A single lateral return while turning can come from
                    # an adjacent tread. Wait for a second, distinct scan.
                    if 0.0 < stamp - self.drop_candidate < 0.25:
                        self.last_drop = stamp
                    self.drop_candidate = stamp
                    return
                previous = current
        self.drop_candidate = -float("inf")

    def references(self, t, gravity, command, dq):
        self.tick = t
        self.gravity = gravity
        self.travel_angle = (np.clip(np.arctan2(command[1], command[0]), -0.5, 0.5)
                             if command[0] > 0.15 else 0.0)
        stride = command.copy()
        speed = np.linalg.norm(command[:2])
        # Keep terminal position corrections above the policy's walking
        # dead zone. Preserve the direction and explicit stop commands.
        if 0.07 < speed < 0.21 and abs(command[2]) < 0.35:
            stride[:2] *= 0.21 / speed
        # The policy can settle into static balance on a step even with
        # a forward command. Ramp up the walking request only after measured
        # joint motion has ceased, and release it as soon as stepping resumes.
        forward = command[0] > 0.07 and abs(command[2]) < 0.35
        if not forward:
            self.trailing_since = {7: None, 10: None}
        if forward and np.max(np.abs(dq)) < 0.5:
            if self.stance_since is None or t < self.stance_since:
                self.stance_since = t
        else:
            self.stance_since = None
        still = 0.0 if self.stance_since is None else t - self.stance_since
        if forward and speed < 0.62:
            quiet = still > 0.25
            self.restart_speed = np.clip(self.restart_speed + (0.02 if quiet else -0.01), 0, 0.55)
            if self.restart_speed > 0.0:
                stride[:2] *= min(0.62, max(speed, 0.21) + self.restart_speed) / max(speed, 0.21)
        else:
            self.restart_speed = 0.0
        # On a rise the policy can rock against the riser with active
        # joints but no forward step. Maintain the climbing cadence as
        # tracking feedback slows the reference. Leave turns and small
        # terminal corrections alone.
        if command[0] > 0.50 or (
            command[0] >= 0.15 and abs(command[1]) < command[0] and abs(command[2]) < 0.35
        ):
            stride[0] += self.level * (0.50 - stride[0])
        # A trailing shank can catch a lip while backing across a
        # landing. Lengthen all four legs smoothly before the lip is
        # crossed. The forward lidar cannot anticipate a rear step.
        reverse = np.clip((-command[0] - 0.05) / 0.20, 0., 1.)
        self.reverse += np.clip(reverse - self.reverse, -0.06, 0.06)
        # Hold through the close blind spot until the rear feet clear the edge.
        age = t - self.last_rise
        active = 0 <= age < (3.5 if gravity[0] < -0.1 else 2.8) and command[0] >= 0.0
        # A rise ahead of a level landing is relevant to the next stride,
        # not to a stop. Fade the pitch bias and shoulder lift together.
        # Keep the observation so motion can resume with step assistance.
        # Shoulder lift alone can pitch a stationary trunk past the
        # fixed-stand threshold. Use the climb threshold below to
        # release lift, but still require level balance to stand.
        if (np.max(np.abs(command)) <= 1e-6 and -.18 < gravity[0] < .10
                and abs(gravity[1]) < .10):
            active = False
        self.level += np.clip(float(active) - self.level, -0.05, 0.06)
        # At the top the lidar can already see a lower surface on
        # the landing while the hind feet are still climbing. Wait for
        # a fresh observation after the trunk levels out.
        if gravity[0] < -.18:
            self.last_drop = self.drop_candidate = -float("inf")
        descending = 0 <= t - self.last_drop < 3.6 and command[0] > 0.05 and not active
        # The second confirming scan can arrive only half a metre before
        # the edge. Reach the extended stance within one stride (0.32 s
        # at 50 Hz), then ease out once the rear feet have crossed.
        # The extended posture lengthens the step. Shorten it during
        # braking and settle promptly when the controller requests zero.
        release = 0.06 if speed < 0.05 else 0.03
        self.drop += np.clip(float(descending) - self.drop, -release, 0.065)
        if stride[0] > 0.:
            capped = min(0.40, 0.65 * stride[0])
            stride[0] += self.drop * (capped - stride[0])
        # Test for static stance independently of the speed caps. A slow
        # request can stall on the same riser as a fast one. Apply the
        # restart after the climbing cadence so it cannot be overwritten.
        if still > 0.5:
            extra = min(still - 0.5, 0.30)
            if command[0] > 0.50 and stride[0] < command[0]:
                stride[0] = min(command[0], stride[0] + extra)
            elif self.level > 0.1 and abs(command[1]) < command[0]:
                stride[0] += self.level * min(extra, max(0., 0.62 - stride[0]))
        # Reducing only the forward component changes the commanded
        # heading on turns. Scale the lateral component as well when
        # terrain assistance shortens the stride.
        if 0. < stride[0] < command[0]:
            stride[1] *= stride[0] / command[0]
        # If the speed ramp did not restart a step, progressively
        # unload a trailing hind foot until the joints move again.
        self.unload = np.clip((still - 0.8) / 0.2, 0.0, 1.0)
        # Request more front clearance on approach. Unload the correction
        # as the measured trunk pitch follows the rise.
        # Renew shoulder clearance as the trunk levels between treads.
        # Unload again once the body follows the slope.
        pitch = (0.11 + 0.10 * np.clip((gravity[0] + 0.20) / 0.15, 0, 1)) * self.level
        # Near 25 degrees of nose-up pitch the rear legs carry most of
        # the load. Restore the true inclination to the balance policy.
        pitch *= np.clip((gravity[0] + 0.43) / 0.07, 0., 1.)
        g = gravity.copy()
        g[0] = np.cos(pitch) * gravity[0] - np.sin(pitch) * gravity[2]
        g[2] = np.cos(pitch) * gravity[2] + np.sin(pitch) * gravity[0]
        return stride, g

    def hold_on_slope(self, t, command, omega, dq, target):
        # A zero request on a slope can restart the walking cycle after
        # the feet have settled. Retain the loaded PD targets only while
        # stationary and balanced. Do not force a level standing posture.
        moving = np.any(np.abs(command) > 1e-6)
        if moving or self.gravity[0] > -.10 or self.brake_since is None or t < self.brake_since:
            self.brake_since = None if moving else t
            self.support = None
            self.brake_targets.clear()
            return target
        if self.support is not None:
            pose, angles = self.support
            if np.linalg.norm(omega) < .65 and np.linalg.norm(self.gravity - pose) < .08:
                return angles
            self.brake_since = t
            self.brake_targets.clear()
            self.support = None
        # Use the mean load over the last five policy ticks. Isolated
        # joint corrections need not restart a complete gait cycle.
        self.brake_targets.append(target.copy())
        self.brake_targets = self.brake_targets[-5:]
        if (t - self.brake_since >= .25 and np.mean(np.square(dq)) < .5 ** 2
                and np.max(np.abs(dq)) < 1.5 and np.linalg.norm(omega) < .4):
            self.support = self.gravity.copy(), np.mean(self.brake_targets, axis=0)
            return self.support[1]
        return target

    def ready_to_stand(self):
        # The fixed stance assumes a level support plane. On a stair,
        # keep balancing with zero velocity instead of locking the legs.
        return (self.gravity is not None and max(abs(self.gravity[:2])) < .10
                and self.level == 0. and self.drop == 0. and self.reverse == 0.)

    def stance(self, rest):
        # A longer leg reduces the angle of the shank on a down-step.
        # Equal link lengths make thigh + knee / 2 the hip-to-foot angle.
        # Shift the observation and target origins together, so the policy
        # tracks the same swing and stance motion around the new posture.
        if self.drop <= 0.0 and self.level <= 0.0 and self.reverse <= 0.0:
            return rest
        centre = rest.copy()
        offset = max(0.30 * self.drop, 0.18 * self.reverse) * (1.0 - self.level)
        centre[1::3] -= offset
        centre[2::3] += 2.0 * offset
        # Raise the shoulders before a climb without changing the fore-aft
        # angle of either front leg.
        front = 0.10 * self.level
        centre[1:6:3] -= front
        centre[2:6:3] += 2.0 * front
        return centre

    def constrain(self, command, q, dq, target):
        # An extending leg can reach past a downward lip with the foot
        # clear but the backward-sloping shank still above the edge.
        # Brake forward thigh swing and keep the shank upright during
        # the transition from touchdown to load bearing.
        if self.drop > 0.1 and self.level <= 0.1 and command[0] > 0.05:
            for thigh in (1, 4, 7, 10):
                knee = thigh + 1
                # Allow three policy ticks for braking. When the knee
                # reaches its extension stop, velocity drops to zero
                # before touchdown. Keep the thigh guard through this
                # interval instead of releasing it on predicted overshoot.
                extending = dq[knee] > 0.5 and q[knee] + 0.06 * dq[knee] > -1.15
                # Keep the shank nearly vertical while passing the lip,
                # including the brief re-flexion on a loaded foot.
                # At low speed the policy may request extension one
                # tick before the measured knee starts to straighten.
                extended = q[knee] > -1.05 or (q[knee] > -1.20 and target[knee] > -1.05)
                fast_swing = dq[thigh] < -5. and dq[knee] > 0.5 and q[knee] > -1.65
                # On the leading pair, keep a short step from the
                # start of forward swing. Even a moderate swing can
                # carry the shank past the edge before knee extension.
                if thigh < 6 and dq[thigh] < 0. and q[thigh] + .04 * dq[thigh] < .60:
                    target[thigh] += self.drop * max(0., .55 - target[thigh])
                # Near touchdown an extension request beyond the knee
                # stop cannot counteract a forward thigh target. Limit
                # the requested shank inclination using the actual stop.
                if q[knee] > -1.10 and target[knee] > -0.84 and q[thigh] < .65:
                    target[thigh] += self.drop * max(0., .55 - target[thigh])
                if ((extending or extended or fast_swing)
                        and q[thigh] + 0.04 * min(0., dq[thigh]) < 0.56):
                    brake = 0.60 + 0.15 * np.clip((q[knee] + 1.40) / 0.30, 0., 1.)
                    target[thigh] += self.drop * max(0.0, brake - target[thigh])
                # As the foot rolls off a lip the knee can flex again
                # under load. A thigh correction alone cannot overcome
                # this. Maintain extension until the shank is upright.
                shank = q[thigh] + q[knee] + np.arcsin(np.clip(self.gravity[0], -1., 1.))
                # A trailing leg can reach the lower surface with the
                # knee still bent. Brake its forward swing as extension
                # starts, before the shank bears against the edge.
                if (thigh >= 6 and shank < -.8 and dq[knee] > .5
                        and dq[thigh] < -3. and target[knee] > q[knee]):
                    target[thigh] += self.drop * max(0., .85 - target[thigh])
                if (q[knee] > -1.0 and .40 < q[thigh] < .65 and shank < -.30
                        and dq[knee] < 0. and dq[thigh] > 0.):
                    target[knee] += self.drop * max(0., -.60 - target[knee])
                # Release the back-swing of a loaded leg. Forcing the
                # thigh farther back here pitches the trunk forward.
                if q[thigh] > .85 and q[knee] > -1.10:
                    target[knee] = min(target[knee], -.84)
                if (thigh < 6 and q[knee] > -1.30 and q[thigh] < .56
                        and target[knee] > max(-1.10, q[knee])):
                    target[thigh] += self.drop * max(0., .70 - target[thigh])
        if self.level <= 0.1 or command[0] <= 0.05:
            self.trailing_since = {7: None, 10: None}
            # Keep the loaded front foot down during braking. A new
            # pitch-down can start just after the stop, before the
            # previous support guard was active.
            stopped_on_rise = self.level > .1 and np.max(np.abs(command)) < 1e-6
            for thigh in (1, 4):
                tipping = stopped_on_rise and self.gravity[0] > .035
                if ((tipping or 0. <= self.tick - self.front_support[thigh] < .12)
                        and target[thigh + 1] < -1.8):
                    self.brace_front(thigh, target)
            # Do not latch a nearly straight hind leg reaching back
            # across a step. Finish the same toe lift as while walking.
            if stopped_on_rise:
                for thigh in (7, 10):
                    angle = q[thigh] + .5 * q[thigh + 1]
                    if angle > .50 and q[thigh + 1] > -1.38:
                        target[thigh + 1] = min(target[thigh + 1], -1.85)
            return
        # robot_lab order is FR, FL, RR, RL. Look ahead two policy ticks
        # to brake a swinging front thigh before the shank strikes a lip.
        # Once pitched up, preserve the policy's balance corrections.
        approaching = self.gravity[0] > -0.08
        for thigh in (1, 4):
            knee = thigh + 1
            # Increase clearance at toe-off without shortening a supporting
            # leg. Keep the hip from splaying when a foot catches a riser.
            if -2.1 < q[knee] < -1.45 and dq[knee] < -2.0 and target[knee] < -1.8:
                target[knee] -= 0.24 * self.level
                target[thigh] += 0.10 * self.level
            target[thigh - 1] = np.clip(target[thigh - 1], -0.55, 0.55)
            # Once the foot is lifted, further rearward rotation folds
            # it under the trunk instead of clearing the edge.
            if q[thigh] > 1.1 and dq[thigh] > 0.0:
                target[thigh] = min(target[thigh], 1.10)
            if q[thigh] + 0.04 * dq[thigh] < 0.35 and (q[knee] < -1.5 or dq[thigh] < -5.):
                target[thigh] = max(target[thigh], 0.55)
        # With equal link lengths thigh + knee/2 is the hip-to-foot angle.
        # Flex a trailing, nearly extended hind leg to lift it over a riser.
        for thigh in (7, 10):
            # The opposite leg can swing far behind the hip if a front
            # foot catches. Keep its next support point under the body.
            if approaching and q[thigh] + 0.04 * dq[thigh] > 1.45:
                target[thigh] = min(target[thigh], 1.35)
            angle = q[thigh] + 0.5 * q[thigh + 1]
            # A planted foot can rock back and forth without taking a
            # step. Track its position independently of joint velocity.
            since = self.trailing_since[thigh]
            if angle < 0.35 or command[0] <= 0.07 or abs(command[2]) >= 0.35:
                since = None
            elif angle > 0.60 and (since is None or since > self.tick):
                since = self.tick
            self.trailing_since[thigh] = since
            if angle > 0.50 and q[thigh + 1] > -1.38:
                target[thigh + 1] = min(target[thigh + 1], -1.85 - 0.40 * self.unload)
            if since is not None and self.tick - since > 0.8:
                # Keep flexing through the first motion until the foot
                # actually comes back beneath the hip.
                lift = min(1., (self.tick - since - 0.8) / 0.25)
                target[thigh + 1] = min(target[thigh + 1], -1.85 - 0.40 * lift)
                # Lift before swinging. Driving the thigh forward with
                # the foot still against the riser forces the body back.
                swing = np.clip((-q[thigh + 1] - 1.70) / 0.25, 0., 1.)
                folded = np.clip(q[thigh] + 0.10, 1.30, 1.55)
                goal = (1. - swing) * folded + swing * 0.95
                # If the diagonal front leg stays folded, the planted
                # rear foot cannot unload. Set the diagonal foot down
                # before retrying, easing in and out over a stride.
                if self.tick - since > 1.25:
                    front = 4 if thigh == 7 else 1
                    phase = (self.tick - since - 1.25) % 0.8
                    weight = np.clip(min(phase, 0.5 - phase) / 0.16, 0., 1.)
                    # A loaded knee may never attain the free-swing
                    # angle. Bound that wait while the diagonal foot is
                    # down so repeated attempts cannot rock in place.
                    if self.tick - since > 2.05:
                        # If a planted toe is still below the edge,
                        # strengthen the lift before pulling it forward.
                        # A hard pull on an extended leg drives the base
                        # backwards and can unseat both front feet.
                        flex = np.clip((-q[thigh + 1] - 1.55) / .20, 0., 1.)
                        # A toe can remain braced against the riser
                        # despite a bent knee. After a full failed cycle
                        # maintain clearance through the swing itself.
                        repeated = self.tick - since > 2.85
                        bend = .40 * weight * (1. if repeated else 1. - flex)
                        target[thigh + 1] = min(target[thigh + 1], -2.25 - bend)
                        swing = max(swing, flex * np.clip(min(phase - .15, .58 - phase) / .12, 0., 1.))
                        goal = (1. - swing) * folded + swing * .75
                    target[thigh] = goal
                    hip = front - 1
                    target[hip] += weight * (np.clip(target[hip], -.20, .20) - target[hip])
                    # Extend beneath the shoulder. Extending a leg
                    # driven behind the shoulder tips the trunk sideways.
                    target[front] += weight * (np.clip(target[front], .45, .85) - target[front])
                    target[front + 1] += weight * max(0., -1.20 - target[front + 1])
                else:
                    target[thigh] = min(target[thigh], 1.45 - 0.45 * lift)
            # Preserve rear support when the trunk starts tipping back.
            # A hard knee flexion here can slide both front feet downhill.
            # Also support the downhill leg if a lateral lean develops.
            side = 1. if thigh == 7 else -1.
            support = max((-self.gravity[0] - 0.36) / 0.07,
                          (-side * self.gravity[1] - 0.14) / 0.04)
            if support > 0.:
                target[thigh + 1] = max(target[thigh + 1], -2.25 + 0.60 * min(1., support))
            # A backward slide with both hind legs trailing pulls a
            # planted front foot past the shoulder. Recover hind support
            # before the pitched trunk settles onto the front shank.
            if (self.gravity[0] < -.24 and min(q[7], q[10]) > 1.35
                    and min(q[2] + 2. * q[1], q[5] + 2. * q[4]) < -.35):
                target[thigh + 1] = max(target[thigh + 1], -1.65)
            # If the leg is already reaching behind the tread, retract
            # it before the calf is pulled against the next edge.
            if angle > .75 and q[thigh] + .04 * dq[thigh] > 1.60:
                if q[thigh + 1] > -1.40 and dq[thigh + 1] >= 0.:
                    # An extended leg still straightening against the
                    # riser needs vertical clearance before retraction.
                    target[thigh] = 1.40
                    target[thigh + 1] = -2.45
                else:
                    target[thigh] = min(target[thigh], 1.)
                    target[thigh + 1] = min(target[thigh + 1], -2.)
            # Keep the low-side hind foot under load through a
            # lateral slip. Flexion alone cannot arrest the fall if
            # the thigh swings abruptly forward beneath the base.
            if -side * self.gravity[1] > .25:
                target[thigh] = max(target[thigh], min(1., q[thigh]))
                target[thigh + 1] = max(target[thigh + 1], -1.55)
            # On a cross-slope the downhill hip can adduct under load.
            # Do not keep folding that supporting knee as it collapses.
            if side * q[thigh - 1] > 0.30:
                target[thigh - 1] = side * min(0.20, side * target[thigh - 1])
                target[thigh + 1] = max(target[thigh + 1], -1.85)

        # A braced front foot can skate sideways along the riser.
        # Keep the loaded pair from splaying while the knee is held.
        # During a nose dive the loaded knee flexes too. Keep the hip
        # constraint until the nose recovers, even past toe-off angle.
        if (min(self.tick - t for t in self.front_support.values()) < .12
                and (min(q[2], q[5]) > -1.75 or self.gravity[0] >= .035)):
            target[0] = max(target[0], -.25)
            target[3] = min(target[3], .25)

        # During a failed toe-off the policy may drive the front knee
        # past its limit even with a neutral hip abduction angle.
        # Anticipate the fold by two policy ticks. At the measured
        # toe-off speed, reacting only after the fold leaves the trunk
        # pitching forward before support can be established.
        for thigh in (1, 4):
            knee = thigh + 1
            # Do not start a large rearward swing on the low side
            # during pronounced roll. The shoulder needs support before
            # joint velocity can reveal the impending collapse.
            low_side = self.gravity[1] if thigh == 4 else -self.gravity[1]
            if low_side > .20:
                # Keep the low-side foot outside the trunk centreline.
                # A sudden inward hip target narrows the support base
                # just as the trunk is rolling onto that foot.
                inward = 1. if thigh == 1 else -1.
                target[thigh - 1] = inward * min(.10, inward * target[thigh - 1])
            if low_side > .30 and target[thigh] > 1.10 and target[knee] < -1.80:
                target[thigh] = .90
                target[knee] = -1.55
            # A near-vertical front leg flexing against a riser must
            # clear the lip before it can carry weight. Fold first, then
            # reach forward while the foot is still above the tread.
            if (self.tick - self.front_support[thigh] >= .12
                    and -.18 < self.gravity[0] < .035 and target[knee] < -1.8
                    and .75 < q[thigh] < 1.16 and -2.12 < q[knee] < -1.5
                    and q[thigh] + .5 * q[knee] > -.08 and abs(dq[knee]) < 4.):
                target[knee] = -2.45
                target[thigh] = .92 if q[knee] < -1.85 else 1.13
                continue
            # A toe can slide down a riser without saturating the
            # knee. Once the nose dips, finish the lift and plant
            # that foot rather than waiting for a full fold.
            # At fast toe-off the knee can pass the support threshold
            # within a single policy tick while the nose is already down.
            loaded_knee = q[knee] + .02 * min(dq[knee], 0.)
            tipping = self.gravity[0] >= .035 and loaded_knee < -1.75 and target[knee] < -1.8
            # The policy can alternate a saturated knee with a large
            # rearward thigh swing just shy of saturation. Do not lift
            # the supporting toe off a riser for that single tick.
            renewed_fold = (0. <= self.tick - self.front_support[thigh] < .12
                            and target[thigh] > 1.10 and target[knee] < -1.80)
            if not tipping and not renewed_fold and target[knee] >= -2.72:
                continue
            # A single tick of support reverses the measured velocity,
            # but the policy may still be demanding the same extreme
            # fold. Hold through that reversal, only while saturated.
            folding = (q[knee] < -1.75 and q[knee] + .04 * min(dq[knee], 0.) < -2.10
                       and q[thigh] + .04 * max(dq[thigh], 0.) > 1.10)
            if tipping or folding or 0. <= self.tick - self.front_support[thigh] < .12:
                self.front_support[thigh] = self.tick
                self.brace_front(thigh, target)

    def brace_front(self, thigh, target):
        # Lower the front foot as the trunk pitches down against a step.
        tip = np.clip(self.gravity[0] / .10, 0., 1.)
        target[thigh + 1] = -1.65 + .35 * tip
        target[thigh] = min(target[thigh], .90 - .25 * tip)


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
        self.restart = StepRestart() if policy_name == "robot_lab" else None
        self.assist = None
        if self.declare_parameter("terrain_assist", False).value:
            if policy_name != "robot_lab" or self.names != sdk_names:
                raise ValueError("Terrain assist requires the robot_lab Go2 joint order")
            lidar_frame = self.declare_parameter("lidar_frame", "utlidar_lidar").value
            self.assist = TerrainAssist(self, lidar_frame)
            self.get_logger().info("Terrain assist enabled using forward lidar")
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
            if self.restart:
                self.restart.since = None
            if self.assist:
                self.assist.reset()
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
        policy_command = command
        if self.assist:
            policy_command, gravity = self.assist.references(t, gravity, command, dq)
        elif self.restart:
            policy_command = self.restart.command(t, command, dq)
        centre = self.assist.stance(self.rest) if self.assist else self.rest
        terms = {
            "commands": policy_command * np.array(self.cfg["commands_scale"]),
            "ang_vel": omega * self.cfg["ang_vel_scale"],
            "gravity_vec": gravity,
            "dof_pos": (q - centre) * self.cfg["dof_pos_scale"],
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
            if self.assist and not self.assist.ready_to_stand():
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
            target = centre + self.action * self.scale
            if self.assist:
                self.assist.constrain(command, q, dq, target)
                target = self.assist.hold_on_slope(t, command, omega, dq, target)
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
