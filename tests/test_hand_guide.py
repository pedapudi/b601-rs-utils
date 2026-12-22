import importlib.util
import io
import math
import os
import pty
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
spec = importlib.util.spec_from_file_location("hand_guide", SCRIPTS / "hand-guide.py")
guide = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guide)


class Clock:
    def __init__(self):
        self.t = 0.0

    def monotonic(self):
        return self.t

    def sleep(self, sec):
        self.t += sec


class FakeBus:
    def __init__(self):
        self.active_ids = list(range(1, 7))
        self.enabled = []
        self.commands = []
        self.disabled = []
        self.rest_mode = 0
        self.yaw_offset = 0.0

    def read_param(self, *_):
        return 0

    def enable(self, m):
        self.enabled.append(m)
        return {"pos": 0.0}

    def mit_all(self, q, scale, ff):
        if not self.enabled:
            assert scale == 0 and not any(ff)
            return {m: {"mode": self.rest_mode if m == 6 else 0, "pos": 0, "temp": 25}
                    for m in self.active_ids}
        self.commands.append((list(q), list(self.kp), list(self.kd), list(ff)))
        measured = list(q)
        if q[1] > 0.4:
            # Fixed elevated encoder reading, independent of the controller's target.
            measured[4] = self.yaw_offset
        if 1050 <= len(self.commands) < 1150 and self.kp[0] == 0:
            measured[0] += 0.0002  # operator slowly moves the base while guiding
        if len(self.commands) > 1500 and not any(self.kp) and not any(ff):
            measured[3] += math.radians(1.05)  # wrist settles on the folded links
        return {m: {"pos": measured[m-1], "vel": -0.055 if m == 4 else 0, "mode": 2, "temp": 25}
                for m in self.active_ids}

    def disable(self, m):
        self.disabled.append(m)
        return 0


class HandGuideTest(unittest.TestCase):
    def test_default_offline_push_and_release(self):
        with patch("socket.socket", side_effect=AssertionError("a real socket was requested")):
            displacement, peak, end = guide.simulate()
        # Angular impulse equals damping times net displacement after settling.
        self.assertAlmostEqual(displacement, 1.0 * 0.5 / 10.0, places=6)
        self.assertGreater(peak, 0.09)
        self.assertLess(abs(end), 1e-6)

    def test_boundaries(self):
        trace = guide.load_trace()
        path = guide.short_lift(trace, [0.0] * 6)
        ready = next(q for phase, q, _ in path if phase == "hold")
        self.assertIsNone(guide.guidance_bounds(ready, [0.0] * 6, ready))
        self.assertIn("speed", guide.guidance_bounds(ready, [0.51] * 6, ready))
        self.assertIn("boundary", guide.guidance_bounds([ready[0]+0.16, *ready[1:]], [0]*6, ready))
        with self.assertRaises(guide.FeedbackFault):
            guide.guidance_bounds(ready, [math.nan] * 6, ready)

    def test_ready_torque_transfer_is_local_and_bounded(self):
        trace = guide.load_trace()
        ready = [0.0, 0.58, 0.24, 0.34, 0.0, 0.0]
        positions = [[p + 0.001 for p in ready], [p + 0.0002 for p in ready]]
        bias = guide.support_bias(ready, positions, trace.KP)
        self.assertAlmostEqual(bias[2], -trace.KP[2] * 0.0006)
        # A large stationary position error cannot become unlimited free torque.
        observed = [p - 0.04 for p in ready]
        bias = guide.support_bias(ready, [observed], trace.KP)
        for actual, k, gravity in zip(bias, guide.FF_SCALE, guide.kin.gravity(observed)):
            self.assertAlmostEqual(actual, abs((1 - k) * gravity))

    def test_consent_hold_and_return(self):
        clock = Clock()
        bus = FakeBus()
        bus.yaw_offset = math.radians(0.18)
        trace = guide.load_trace()
        # Hold the selected control during seconds 9–12; withhold return authority until 15 s.
        with patch.object(guide, "time", clock), patch.object(guide, "held", lambda *_: 9 < clock.t < 12), \
             patch("builtins.input", return_value="LIFT"), patch.object(guide, "announce"), \
             patch.object(guide.termios, "tcflush"), \
             patch.object(guide, "return_line", lambda _: b"RETURN" if clock.t > 15 else None), \
             redirect_stdout(io.StringIO()):
            guide.run_hardware(bus, 0, guide.DEADMAN_KEYS["space"], 1, trace)
        _, kp, kd, ff = bus.commands[1100]
        self.assertEqual(kp, [0, 0, 0, 0, trace.KP[4], 0])
        for q, gains, _, _ in bus.commands[900:1800]:
            self.assertEqual((q[4], gains[4]), (0, trace.KP[4]))
        self.assertEqual(kd, trace.KD)
        self.assertGreater(abs(ff[2]), 1.0)
        self.assertAlmostEqual(bus.commands[1490][0][0] - bus.commands[800][0][0], 0.02)
        self.assertEqual(bus.commands[1490][0], bus.commands[1250][0])
        self.assertEqual(bus.commands[-1][1:], ([0.0]*6, [0.0]*6, [0.0]*6))
        self.assertEqual(bus.disabled, list(range(6, 0, -1)))

    def test_preflight_rechecked_after_consent(self):
        for changed in ("pose", "mode", "held", "current", "enabled", "invalid"):
            with self.subTest(changed=changed):
                self.check_changed_preflight(changed)

    def check_changed_preflight(self, changed):
        bus = FakeBus()
        confirmed = False

        def confirm(_):
            nonlocal confirmed
            confirmed = True
            if changed == "enabled":
                bus.rest_mode = 2
            return "LIFT"

        def read(m, index, _):
            if confirmed and m == 2:
                if changed == "pose" and index == 0x7019:
                    return math.radians(6)
                if changed == "mode" and index == 0x7005:
                    return 1
                if changed == "current" and index == 0x701A:
                    return 0.3
                if changed == "invalid" and index == 0x7019:
                    return math.nan
            return 0

        with patch("builtins.input", confirm), patch.object(bus, "read_param", read), \
             patch.object(guide, "held", lambda *_: confirmed and changed == "held"), \
             self.assertRaises(guide.Abort):
            guide.run_hardware(bus, 0, 57, 1, guide.load_trace())
        self.assertEqual(bus.enabled, [])
        self.assertEqual(bus.commands, [])

    def test_motion_prevents_stationary_confirmation(self):
        for step, speed in ((0.0001, 0.055), (0, 0.1)):
            window = guide.Stationary()
            for k in range(guide.QUIET_TICKS * 2):
                self.assertFalse(window.update([k * step] * 6, [speed] * 6, sampled_at=k * guide.DT))

    def test_stationary_rejects_motion_despite_noisy_velocities(self):
        window = guide.Stationary()
        count = guide.LIM[0]["p"] / 32767
        for k in range(guide.QUIET_TICKS + 1):
            # Zero-mean speed noise and one-count jitter at folded rest.
            quiet = window.update([count * (k % 2)] * 6, [(-1)**k * 0.27] * 6,
                                  sampled_at=k * guide.DT)
            self.assertEqual(quiet, k == guide.QUIET_TICKS)
        # Rapid step smaller than the total span limit still interrupts the window.
        self.assertFalse(window.update([0.002] * 6, [0] * 6, sampled_at=1.01))
        self.assertEqual(len(window.positions), 1)

    def test_stationary_resets_on_missing_consent_bad_time_and_bad_feedback(self):
        for t, speed, permitted in ((1.02, 0.51, True), (1.1, 0, True), (0.99, 0, True),
                                    (1.02, 0, False), (1.02, math.nan, True)):
            window = guide.Stationary()
            for k in range(guide.QUIET_TICKS + 1):
                window.update([0]*6, [0]*6, sampled_at=k * guide.DT)
            self.assertFalse(window.update([0]*6, [speed]*6, permitted, sampled_at=t))
            self.assertLessEqual(len(window.positions), 1)

    def test_nonblocking_terminal_requires_complete_fresh_line(self):
        master, slave = pty.openpty()
        try:
            os.set_blocking(slave, False)
            os.write(master, b"RET")
            self.assertIsNone(guide.return_line(slave))
            os.write(master, b"URN\n")
            self.assertEqual(guide.return_line(slave), b"RETURN")
            self.assertIsNone(guide.return_line(slave))
            with patch.object(guide.os, "write", side_effect=BlockingIOError):
                guide.announce(slave, "Holding")
        finally:
            os.close(slave)
            os.close(master)

    def test_selected_evdev_key(self):
        for key in guide.DEADMAN_KEYS.values():
            def populate(device, request, bitmap, mutate, key=key):
                self.assertEqual(request, 0x80604518)
                bitmap[key // 8] = 1 << (key % 8)
            with patch.object(guide.fcntl, "ioctl", populate):
                self.assertTrue(guide.held(0, key))
                self.assertFalse(guide.held(0, key + 1))

    def test_feedback_loss_leaves_drives_unconfirmed(self):
        clock, bus = Clock(), FakeBus()
        disabled_reply = bus.mit_all([0]*6, 0, [0]*6)
        with patch.object(guide, "time", clock), patch.object(guide, "held", return_value=False), \
             patch("builtins.input", return_value="LIFT"), \
             patch.object(bus, "mit_all", side_effect=[disabled_reply, guide.FeedbackFault("reply lost")]), \
             self.assertRaisesRegex(guide.FeedbackFault, "reply lost"):
            guide.run_hardware(bus, 0, guide.DEADMAN_KEYS["space"], 1, guide.load_trace())
        self.assertEqual(bus.disabled, [])
        self.assertEqual(bus.enabled, list(range(1, 7)))


if __name__ == "__main__":
    unittest.main()
