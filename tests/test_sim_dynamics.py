"""Offline regressions for the diagonal plant integrator."""
import importlib.util
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
from b601_sim import step_joint


def load(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class SimDynamicsTests(unittest.TestCase):
    def test_damping_is_stable_at_j6_substep(self):
        # At dt = 2I/Kd the old explicit damper simply flipped the velocity.
        q, v = step_joint(0.3, 0.9, (0.3, 0.0, 0.0, 4.0, 0.0), 0.0, 0.002, 0.0, 0.001)
        self.assertAlmostEqual(v, 0.3)
        self.assertAlmostEqual(q, 0.3003)

    def test_dry_friction_sticks_and_breaks_away(self):
        for velocity in (0.0, 0.01, -0.01):
            with self.subTest(velocity=velocity):
                # A friction impulse of 0.0001 N*m*s cancels this motion.
                self.assertEqual(
                    step_joint(0.3, velocity, None, 0.0, 0.002, 0.1, 0.001),
                    (0.3, 0.0),
                )
        q, v = step_joint(0.3, 0.0, (0.3, 0.0, 0.0, 4.0, -0.4), 0.0, 0.002, 0.1, 0.001)
        self.assertAlmostEqual(v, -0.05)
        self.assertLess(q, 0.3)

    def test_each_diagonal_plant_settles_a_moving_j6_at_a_nonzero_pose(self):
        follow = load("sim-follow-hand")
        trace = load("sim-trace-circle")
        pose = [0.1, 0.4, 0.35, 0.1, -0.2, 0.3]
        for module in (follow, trace):
            with self.subTest(plant=module.__name__):
                plant = module.Plant(pose)
                scales = follow.fh.FF_SCALE if module is follow else trace.tc.FF_SCALE
                plant.v[5] = 1.0
                plant.enabled.add(6)
                plant.cmd[6] = (pose[5], 0.0, 0.0, 4.0, module.K.gravity(pose)[5] * scales[5])
                plant.step(0.01)
                self.assertEqual(plant.v[5], 0.0)
                self.assertGreater(plant.q[5], pose[5])

        fh = follow.fh
        with patch.object(fh.time, "monotonic", side_effect=[0.0, 0.01]):
            plant = fh.SimBus(fh.ARM_IDS, fh.KP_ARM, fh.KD_ARM, pose)
            plant.v[5] = 1.0
            plant.enabled_set.add(6)
            plant.cmd[6] = (pose[5], 0.0, 0.0, 4.0, fh.K.gravity(pose)[5] * fh.FF_SCALE[5])
            plant._advance()
        self.assertEqual(plant.v[5], 0.0)
        self.assertGreater(plant.q[5], pose[5])
