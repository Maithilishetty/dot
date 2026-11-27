"""
Tests for the PC-side leg maths and gait.

    cd Software/YertleUI && python3 -m unittest -v test_kinematics

The simulator tests run PyBullet headless (no window).
"""
import math
import os
import unittest

import kinematics as kin
from gait import TrotGait

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, os.pardir, os.pardir, "Simulation", "yertle.URDF")


class FirmwareIkTest(unittest.TestCase):
    """Hand-worked values for the firmware IK (ServoClass::Ik)."""

    def test_neutral_stance(self):
        # Foot 15 cm straight below the shoulder: hip-foot line vertical,
        # ang1 = acos(15 / 26).
        r = kin.protocol_ik((0, 0, 0))
        ang1 = math.degrees(math.acos(15 / 26))
        self.assertAlmostEqual(r.theta1, 0.0, delta=0.01)
        self.assertAlmostEqual(r.theta2, -ang1, delta=0.01)
        self.assertAlmostEqual(r.theta3, 90 - ang1, delta=0.01)
        self.assertFalse(r.clamped or r.out_of_reach)

    def test_forward_foot(self):
        # Foot 5 cm forward: line tilts by atan2(5, 15) towards +x.
        r = kin.protocol_ik((5, 0, 0))
        d = math.hypot(5, 15)
        ang1 = math.degrees(math.acos(d / 26))
        tilt = math.degrees(math.atan2(5, 15))
        self.assertAlmostEqual(r.theta2, tilt - ang1, delta=0.01)
        self.assertAlmostEqual(r.theta3, 90 - tilt - ang1, delta=0.01)

    def test_sideways_foot(self):
        r = kin.protocol_ik((0, 0, 4))
        self.assertAlmostEqual(r.theta1, math.degrees(math.atan2(4, 15)), delta=0.01)

    def test_out_of_reach_is_reported_not_nan(self):
        r = kin.protocol_ik((0, 20, 0))   # 35 cm down, legs are 26 cm
        self.assertTrue(r.out_of_reach)
        for a in r.angles():
            self.assertFalse(math.isnan(a))

    def test_limits_match_firmware(self):
        r = kin.protocol_ik((10, -6, 0))  # far forward and high: tibia below 13 deg
        self.assertTrue(r.clamped)
        self.assertGreaterEqual(r.theta3, kin.THETA3_LIMITS[0])

    def test_limit_reach(self):
        foot = kin.limit_reach((0, 20, 0))
        self.assertLessEqual(foot[1] + kin.FIRMWARE_Y_OFFSET, kin.MAX_REACH_CM)
        self.assertEqual(kin.limit_reach((1, 2, 3)), (1, 2, 3))

    def test_command_format(self):
        feet = {leg: (1, -2.25, 0) for leg in kin.LEGS}
        self.assertEqual(kin.format_feet_command(feet), "f " + " ".join(["1.0 -2.2 0.0"] * 4))


class GaitTest(unittest.TestCase):
    def run_gait(self, gait, seconds, dt=0.02):
        out = []
        for _ in range(int(seconds / dt)):
            out.append(gait.update(dt))
        return out

    def test_standing_still_means_no_offsets(self):
        g = TrotGait()
        for frame in self.run_gait(g, 1.0):
            for off in frame.values():
                self.assertEqual(off, (0.0, 0.0, 0.0))

    def test_diagonal_pairs_alternate(self):
        g = TrotGait()
        g.set_command(1, 0, 0)
        frames = self.run_gait(g, 3.0)
        for frame in frames[-50:]:
            lf_up, rb_up = frame["lf"][1] < 0, frame["rb"][1] < 0
            rf_up, lb_up = frame["rf"][1] < 0, frame["lb"][1] < 0
            self.assertEqual(lf_up, rb_up)
            self.assertEqual(rf_up, lb_up)
            self.assertFalse(lf_up and rf_up, "both pairs in the air at once")

    def test_stops_and_sets_feet_down(self):
        g = TrotGait()
        g.set_command(1, 0, 0)
        self.run_gait(g, 2.0)
        g.stop()
        frames = self.run_gait(g, 2.0)
        self.assertFalse(g.walking)
        for off in frames[-1].values():
            self.assertEqual(off, (0.0, 0.0, 0.0))

    def test_command_is_rate_limited(self):
        g = TrotGait()
        g.set_command(1, 0, 0)
        g.update(0.02)
        self.assertLess(g.cmd[0], 0.1)

    def test_stance_foot_moves_at_constant_speed(self):
        g = TrotGait()
        g.set_command(1, 0, 0)
        self.run_gait(g, 2.0)
        xs = []
        for frame in self.run_gait(g, 1.0):
            if frame["lf"][1] == 0.0:
                xs.append(frame["lf"][0])
        steps = [b - a for a, b in zip(xs, xs[1:]) if b < a]   # within one stance
        self.assertTrue(steps)
        self.assertLess(max(steps) - min(steps), 0.05)


class SimulatorTest(unittest.TestCase):
    """The simulator must put each foot exactly where the robot is told to."""

    @classmethod
    def setUpClass(cls):
        import pybullet as p
        import numpy as np
        cls.p, cls.np = p, np
        cls.client = p.connect(p.DIRECT)
        cls.robot = p.loadURDF(URDF, [0, 0, 0], [0, 0, 0, 1], useFixedBase=True)
        cls.joint = {p.getJointInfo(cls.robot, j)[1].decode(): j for j in range(p.getNumJoints(cls.robot))}

    @classmethod
    def tearDownClass(cls):
        cls.p.disconnect(cls.client)

    def _foot_from_hip(self, leg):
        p, np = self.p, self.np
        shin = p.getLinkState(self.robot, self.joint[leg + "_shin"], computeForwardKinematics=True)
        hip = p.getLinkState(self.robot, self.joint[leg + "_thigh"], computeForwardKinematics=True)
        rot = np.array(p.getMatrixFromQuaternion(shin[5])).reshape(3, 3)
        foot = np.array(shin[4]) + rot @ np.array([0, 0, -kin.TIBIA_CM / 100])
        d = (foot - np.array(hip[4])) * 100
        # world: x forward, y left, z up  ->  protocol: x forward, y down, z right
        return (d[0], -d[2] - kin.FIRMWARE_Y_OFFSET, -d[1])

    def test_feet_land_where_commanded(self):
        for target in [(0, 0, 0), (5, 0, 0), (-5, 0, 0), (0, -4, 0), (0, 5, 0), (0, 0, 4), (0, 0, -4), (3, 2, -2)]:
            feet = {leg: target for leg in kin.LEGS}
            joints, problems = kin.feet_to_sim(feet)
            self.assertEqual(problems, [], target)
            for i, angle in enumerate(joints):
                self.p.resetJointState(self.robot, i + 1, angle)
            for leg in kin.LEGS:
                got = self._foot_from_hip(leg)
                for g, t in zip(got, target):
                    self.assertAlmostEqual(g, t, delta=0.05, msg="%s %s -> %s" % (leg, target, got))


class WalkingTest(unittest.TestCase):
    """Full physics: the gait must actually move the robot the right way."""

    def trial(self, cmd, seconds=4.0):
        import pybullet as p
        import sim_process as sp
        robot = sp.build_world(os.path.abspath(URDF), gui=False)
        try:
            g = TrotGait()
            stand = kin.body_pose_to_feet((0, 0, 0), (0, 0, 0))
            for _ in range(100):
                sp.apply_targets(robot, kin.feet_to_sim(stand)[0])
                for _ in range(5):
                    p.stepSimulation()
            start = sp.body_state(robot)
            g.set_command(*cmd)
            worst_tilt = 0.0
            for _ in range(int(seconds * 50)):
                feet = kin.body_pose_to_feet((0, 0, 0), (0, 0, 0), g.update(0.02))
                sp.apply_targets(robot, kin.feet_to_sim(feet)[0])
                for _ in range(5):
                    p.stepSimulation()
                s = sp.body_state(robot)
                worst_tilt = max(worst_tilt, abs(s["roll"]), abs(s["pitch"]))
            end = sp.body_state(robot)
        finally:
            p.disconnect()
        return ((end["x"] - start["x"]) * 100, (end["y"] - start["y"]) * 100,
                end["yaw"] - start["yaw"], worst_tilt)

    def test_forward(self):
        dx, dy, dyaw, tilt = self.trial((1, 0, 0))
        self.assertGreater(dx, 30)
        self.assertLess(tilt, 20)

    def test_backward(self):
        dx, _, _, _ = self.trial((-1, 0, 0))
        self.assertLess(dx, -30)

    def test_turn_left(self):
        _, _, dyaw, tilt = self.trial((0, 0, 1))
        self.assertGreater(dyaw, 45)
        self.assertLess(tilt, 20)

    def test_side_step_right(self):
        _, dy, _, _ = self.trial((0, 1, 0))
        self.assertLess(dy, -20)   # world +y is the robot's left


if __name__ == "__main__":
    unittest.main()
