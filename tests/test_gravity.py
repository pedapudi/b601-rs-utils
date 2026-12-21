"""Offline tests of the hand-following gravity feed-forward path."""
import importlib.util
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import b601_kin as kin
from b601_can import FeedbackFault
from b601_gravity import measured_gravity_torques

spec = importlib.util.spec_from_file_location("follow-hand", SCRIPTS / "follow-hand.py")
fh = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fh)

ARM = [0.1, 0.5, 0.4, 0.2, -0.1, 0.3]
GRIPPER = 2.0


def expected_torques(arm, scale):
    return [scale * k * torque for k, torque in zip(
        (1.0, 0.95, 0.95, 0.885, 1.0, 1.0), kin.gravity(arm)
    )]


class GravityTests(unittest.TestCase):
    def test_scales_six_arm_joints_and_adds_zero_for_gripper(self):
        for pose in (ARM, ARM + [GRIPPER]):
            with self.subTest(pose=pose):
                n = len(pose)
                torques = measured_gravity_torques(
                    dict(enumerate(pose, 1)), 0.4, n, measured_at=1.0, now=1.01, max_age=0.1,
                )
                for actual, expected in zip(torques[:6], expected_torques(ARM, 0.4)):
                    self.assertAlmostEqual(actual, expected)
                self.assertEqual(torques[6:], [0.0] * (n - 6))

    def test_nonzero_scale_rejects_incomplete_invalid_and_stale_feedback(self):
        valid = dict(enumerate(ARM + [GRIPPER], 1))
        for positions, measured_at in (
            (None, None), (dict(enumerate(ARM, 1)), 1.0),
            ({**valid, 7: float("nan")}, 1.0), (valid, None),
            (valid, 0.8), (valid, 1.1), (valid, float("nan")),
        ):
            with self.subTest(positions=positions, measured_at=measured_at), self.assertRaises(FeedbackFault):
                measured_gravity_torques(
                    positions, 1.0, 7, measured_at=measured_at, now=1.0, max_age=0.1,
                )

    def test_controller_uses_latest_measured_pose_and_preserves_zero_command(self):
        poses = [ARM + [GRIPPER], [0.2, 0.7, 0.2, 0.4, 0.0, 0.1, GRIPPER]]
        bus = SimpleNamespace(active_ids=list(range(1, 8)), s=object(), mit_all=Mock())
        bus.mit_all.side_effect = [
            {m: {"pos": q, "temp": 20.0, "mode": 2} for m, q in enumerate(pose, 1)}
            for pose in (*poses, poses[-1])
        ]
        target = [0.0] * 7
        with patch.object(fh.time, "monotonic", side_effect=[1.0, 1.01, 1.02, 1.2]):
            fh.control_tick(bus, target, 0.0, 0.0, 1.0)
            fh.control_tick(bus, target, 1.0, 0.2, 1.0)
            fh.control_tick(bus, target, 1.0, 0.6, 1.0)
            with self.assertRaisesRegex(FeedbackFault, "fresh motor feedback"):
                fh.control_tick(bus, target, 1.0, 1.0, 1.0)
        commands = bus.mit_all.call_args_list
        self.assertEqual(len(commands), 3)
        self.assertEqual(commands[0].args[2], [0.0] * 7)
        for command, pose, scale in zip(commands[1:], poses, (0.2, 0.6)):
            self.assertEqual(command.args[0], target)
            for actual, expected in zip(command.args[2], expected_torques(pose[:6], scale)):
                self.assertAlmostEqual(actual, expected)
            self.assertEqual(command.args[2][6], 0.0)
