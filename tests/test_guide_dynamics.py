"""Optional coupled rigid-body check of the guide controller with no hardware."""
import contextlib
import importlib.util
import math
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
URDF = os.environ.get("B601_TEST_URDF")


def load(name):
    sys.path.insert(0, str(SCRIPTS))
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Clock:
    t = 0.0

    def monotonic(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds
        if self.t > 40:
            raise AssertionError("guide state machine did not finish")


@unittest.skipUnless(URDF, "set B601_TEST_URDF to run the optional 3D guide tests")
class GuideDynamicsTest(unittest.TestCase):
    def exercise(self, push, sticking):
        guide = load("hand-guide")
        scene = load("sim-follow-hand-3d")
        trace = guide.load_trace()
        clock = Clock()
        start = capture = None
        duration = 2 if push else guide.GUIDE_SECONDS
        initial = angles = None

        class Plant(scene.MuJoCoBus):
            decode = staticmethod(guide.GuideBus.decode)

            def read_param(self, *_):
                return 0  # Initial model state is folded and disabled.

            def step_physics(self, dt):
                # Apply an external 1 N*m joint torque after the stiffness ramp.
                if push and start is not None and 1.1 <= clock.t - start < 1.6:
                    p, v, kp, kd, ff = self.cmd[3]
                    self.cmd[3] = (p, v, kp, kd, ff + 1.0)
                super().step_physics(dt)

        bus = Plant(URDF, trace.IDS, trace.KP, trace.KD, realtime=False)
        if sticking:
            # Let the friction solver converge using the main solver's iteration cap.
            bus.model.opt.noslip_iterations = bus.model.opt.iterations

        def announce(_, message):
            nonlocal start, initial, capture, angles
            if message.startswith("Ready."):
                start = clock.t + 0.5
                initial = bus.qpos_copy()[:6]
            elif message.startswith("Holding here."):
                capture = clock.t
                angles = bus.qpos_copy()[:6]
            else:
                self.fail(message)

        def held(*_):
            return start is not None and start <= clock.t < start + duration

        def line(_):
            if capture is not None and clock.t > capture + 2:
                return b"RETURN"

        with contextlib.ExitStack() as stack:
            for name, replacement in (("time", clock), ("announce", announce),
                                      ("held", held), ("return_line", line)):
                stack.enter_context(patch.object(guide, name, replacement))
            stack.enter_context(patch.object(guide.termios, "tcflush"))
            stack.enter_context(patch("builtins.input", return_value="LIFT"))
            stack.enter_context(patch("socket.socket", side_effect=AssertionError("unexpected socket")))
            try:
                guide.run_hardware(bus, None, 57, None, trace)
            except guide.Abort as exc:
                # Soft constraints may allow the unpowered wrist to creep after folding.
                # Never treat a failed tracking check as a confirmed release.
                if sticking or capture is None or clock.t < capture + 2 + 3 + 5 + 1:
                    raise
                self.assertIn("tracking error", str(exc))
                self.assertTrue(bus.enabled)
                print(f"Soft friction at zero gain stopped release: {exc}")
            else:
                self.assertEqual(bus.enabled, [])
                self.assertFalse(bus.enabled_set)
        self.assertAlmostEqual(capture - start, duration, delta=2 * guide.DT)
        delta = [math.degrees(a - b) for a, b in zip(angles, initial)]
        print("Joint changes at capture (deg)", [round(d, 3) for d in delta])
        if push:
            self.assertGreater(delta[2], 0)
        else:
            self.assertLess(max(map(abs, delta)), 3.0)  # existing tracking envelope

    def test_no_push(self):
        self.exercise(push=False, sticking=True)

    def test_elbow_push(self):
        self.exercise(push=True, sticking=True)

    def test_default_soft_friction(self):
        self.exercise(push=False, sticking=False)
