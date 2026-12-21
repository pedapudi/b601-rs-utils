import contextlib
import importlib.util
import io
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "move-joints.py"
SPEC = importlib.util.spec_from_file_location("move_joints", SCRIPT)
move_joints = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(move_joints)


class MoveJointsTests(unittest.TestCase):
    def test_release_dry_run_prints_stop_frames_without_opening_socket(self):
        output = io.StringIO()
        with patch.object(move_joints.socket, "socket") as socket, contextlib.redirect_stdout(output):
            self.assertEqual(move_joints.main(["release", "--dry-run", "1", "4"]), 0)
        socket.assert_not_called()
        self.assertEqual(output.getvalue().splitlines(), [
            "    tx 0400FD01#0000000000000000",
            "    tx 0400FD04#0000000000000000",
        ])

    def test_release_sends_stop_frames_to_allowed_joints(self):
        with patch.object(move_joints.socket, "socket") as socket, contextlib.redirect_stdout(io.StringIO()):
            transport = socket.return_value
            # First recv of each exchange checks for queued frames before sending.
            transport.recv.side_effect = [
                item for m in (1, 4) for item in (BlockingIOError(), move_joints.FRAME.pack(
                    move_joints.CAN_EFF_FLAG | (0x02 << 24) | (m << 8) | move_joints.HOST, 8, bytes(8)
                ))
            ]
            self.assertEqual(move_joints.main(["release", "1", "4"]), 0)
        transport.bind.assert_called_once_with(("can0",))
        self.assertEqual(transport.send.call_args_list, [
            call(move_joints.FRAME.pack(0x8400FD01, 8, bytes(8))),
            call(move_joints.FRAME.pack(0x8400FD04, 8, bytes(8))),
        ])

    def test_invalid_joint_after_valid_joint_is_rejected_before_io(self):
        cases = (
            ["release", "1", "2"],
            ["release", "1", "3"],
            ["release", "1", "8"],
            ["release", "1", "4=0"],
            ["move", "1=0", "2=0"],
            ["move", "1=0", "4"],
            ["move", "1=0", "4=nan"],
            ["move", "1=0", "4=inf"],
            ["move", "1=0", "4=721"],
            ["move", "--dry-run", "1=0", "4=11"],
        )
        for argv in cases:
            with self.subTest(argv=argv):
                self.assert_invalid_without_io(argv)

    def test_motion_limits_must_be_finite_and_positive(self):
        for flag in ("--max-move-deg", "--max-err-deg", "--max-speed-dps"):
            for value in ("0", "-1", "nan", "inf"):
                with self.subTest(flag=flag, value=value):
                    self.assert_invalid_without_io(["move", f"{flag}={value}", "1=0"])

    def assert_invalid_without_io(self, argv):
        with (
            patch.object(move_joints.socket, "socket") as socket,
            contextlib.redirect_stderr(io.StringIO()),
            contextlib.redirect_stdout(io.StringIO()) as output,
            self.assertRaises(SystemExit) as failure,
        ):
            move_joints.main(argv)
        self.assertEqual(failure.exception.code, 2)
        socket.assert_not_called()
        self.assertEqual(output.getvalue(), "")

    def test_cosine_move_stays_within_requested_speed(self):
        arm = Mock()
        arm.mit.side_effect = lambda m, pos, kp, kd, **kwargs: {"mode": 2, "pos": pos, "temp": 25.0}
        args = SimpleNamespace(dry_run=True, max_move_deg=10.0, max_err_deg=2.0, max_speed_dps=10.0)
        with contextlib.redirect_stdout(io.StringIO()):
            move_joints.move_joint(arm, 1, math.radians(10), args)

        hold_steps = int(0.5 * move_joints.RATE)
        positions = [math.degrees(command.args[1]) for command in arm.mit.call_args_list]
        motion = positions[1 + hold_steps:-hold_steps]
        self.assertEqual(motion[0], 0.0)
        self.assertAlmostEqual(motion[-1], 10.0)
        duration = (len(motion) - 1) / move_joints.RATE
        peak_speed = math.pi / 2 * 10 / duration
        self.assertLessEqual(peak_speed, args.max_speed_dps)
        for start, end in zip(motion, motion[1:]):
            self.assertLessEqual(abs(end - start) * move_joints.RATE, args.max_speed_dps)


if __name__ == "__main__":
    unittest.main()
