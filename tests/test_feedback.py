"""Wire-level and recovery regressions. No test requires a CAN device."""
import contextlib
import importlib.util
import io
from pathlib import Path
import socket
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import b601_can as can
import b601_motion as motion


def load(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


fh = load("follow-hand")
reader = load("read-joints")


def frame(m=1, *, kind=2, host=can.HOST, flags=can.CAN_EFF_FLAG, dlc=8, data=bytes(8), status=0):
    ident = flags | (kind << 24) | (status << 16) | (m << 8) | host
    return can.FRAME.pack(ident, dlc, data)


class WireTests(unittest.TestCase):
    def test_filters_destination_type_motor_flags_length_and_payload_size(self):
        sock = Mock()
        sock.recv.side_effect = [
            frame(host=42), frame(kind=17), frame(m=2), frame(flags=0),
            frame(flags=can.CAN_EFF_FLAG | socket.CAN_RTR_FLAG),
            frame(flags=can.CAN_EFF_FLAG | socket.CAN_ERR_FLAG),
            frame(dlc=7), frame()[:-1], frame(data=b"expected"),
        ]
        got = can.collect(sock, 2, [1], can.time.monotonic() + 1)
        self.assertEqual(got[1][1], b"expected")

    def test_one_deadline_includes_sending_and_late_receive(self):
        with patch.object(socket, "socket") as factory, patch.object(can.time, "monotonic") as now:
            bus = can.Bus("can0", [1], [50], [3])
            sock = factory.return_value
            now.return_value = 0.0

            def reply(_size):
                now.return_value = can.DT + 0.001
                return frame()

            def send(_data):
                now.return_value = can.DT / 2
                sock.recv.side_effect = reply

            sock.recv.side_effect = BlockingIOError
            sock.send.side_effect = send
            with self.assertRaisesRegex(can.FeedbackFault, "no status reply from J1"):
                bus.mit_all([0], 0, [0])
            self.assertEqual(sock.settimeout.call_args, call(can.DT / 2))

    def test_batch_discards_stale_replies_once_and_keeps_out_of_order_replies(self):
        with patch.object(socket, "socket") as factory:
            bus = can.Bus("can0", [1, 2], [50, 150], [3, 10])
            sock = factory.return_value
            sock.recv.side_effect = [frame(), BlockingIOError(), frame(m=2, status=128), frame(status=128)]
            got = bus.mit_all([0, 0], 0, [0, 0])
            self.assertEqual([got[m]["mode"] for m in (1, 2)], [2, 2])
            self.assertEqual(sock.send.call_count, 2)
            sock.setblocking.assert_called_once_with(False)

    def test_fault_or_reset_in_backlog_prevents_send(self):
        for raw in [frame(m=127, kind=0, host=0xFE), frame(kind=21), frame(status=1)]:
            with self.subTest(raw=raw), patch.object(socket, "socket") as factory:
                bus = can.Bus("can0", [1], [50], [3])
                factory.return_value.recv.return_value = raw
                with self.assertRaises(can.FeedbackFault):
                    bus.mit_all([0], 0, [0])
                factory.return_value.send.assert_not_called()

    def test_failed_enable_ack_does_not_get_treated_as_ready(self):
        for raw in [frame(status=0), frame(status=128, data=struct.pack(">HHHH", 0, 0, 0, 710))]:
            with self.subTest(raw=raw), patch.object(socket, "socket") as factory:
                bus = can.Bus("can0", [1], [50], [3])
                factory.return_value.recv.side_effect = [BlockingIOError(), raw]
                with self.assertRaises(can.FeedbackFault):
                    bus.enable(1)
                self.assertEqual(bus.enabled, [1])

    def test_duplicate_does_not_replace_an_earlier_status(self):
        sock = Mock()
        sock.recv.side_effect = [frame(), frame(), frame(m=2)]
        with self.assertRaisesRegex(can.FeedbackFault, "duplicate"):
            can.collect(sock, 2, [1, 2], can.time.monotonic() + 1)

    def test_read_correlates_host_index_reserved_bytes_and_checks_values(self):
        def param(index=0x7019, reserved=0, value=1.5, **kwargs):
            return frame(kind=17, data=struct.pack("<HHf", index, reserved, value), **kwargs)

        sock = Mock()
        sock.recv.side_effect = [BlockingIOError(), param(host=2, value=3.0),
                                 param(index=0x701C, value=3.0), param(reserved=1, value=3.0), param()]
        self.assertEqual(reader.read_param(sock, can.HOST, 1, 0x7019, "f32"), (1.5, None))
        sock.send.assert_called_once_with(can.FRAME.pack(0x9100FD01, 8, struct.pack("<H6x", 0x7019)))
        for bad in [param(value=float("nan")), param(value=float("inf")), param(status=1)]:
            sock.recv.side_effect = [BlockingIOError(), bad]
            with self.assertRaises(can.FeedbackFault):
                can.read_parameter(sock, 1, 0x7019, "f32")

    def test_invalid_read_ids_and_host_never_open_socket(self):
        for args in [["--ids", "0"], ["--ids", "7-2"], ["--ids", "1-8"], ["--host", "256"]]:
            with (self.subTest(args=args), patch.object(socket, "socket") as factory,
                  patch.object(sys, "argv", ["read-joints.py", *args]),
                  contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit)):
                try:
                    reader.main()
                finally:
                    factory.assert_not_called()


def statuses():
    return {m: dict(mode=2, pos=0.0, temp=25.0) for m in fh.ARM_IDS}


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.bus = Mock(active_ids=fh.ARM_IDS, enabled=list(fh.ARM_IDS), last_pos={m: 0.0 for m in fh.ARM_IDS})
        self.clock = Mock()
        self.clock.monotonic.return_value = 0.0

    def recover(self, reason):
        with contextlib.redirect_stdout(io.StringIO()):
            motion.recover_motion(self.bus, [0.0] * 6, reason, 0.05, lambda q, scale: [0] * 6, self.clock)

    def test_hard_fault_never_starts_recovery_or_cuts_torque(self):
        for reason in [can.FeedbackFault("reset"), OSError("CAN down")]:
            with self.assertRaisesRegex(can.FeedbackFault, "Motor state unknown"):
                self.recover(reason)
        self.bus.mit_all.assert_not_called()
        self.bus.disable.assert_not_called()

    def test_recovery_stops_on_first_bad_tick_even_during_gain_fade(self):
        for tick, failure in [(1, can.FeedbackFault("lost")), (2, OSError("bus down")),
                              (60, {}), (451, {**statuses(), 3: dict(mode=2, temp=25, pos=0.4)})]:
            with self.subTest(tick=tick):
                self.bus.mit_all.reset_mock()
                self.bus.mit_all.side_effect = [statuses()] * (tick - 1) + [failure]
                with self.assertRaisesRegex(can.FeedbackFault, "Motor state unknown"):
                    self.recover(can.Abort("interrupted"))
                self.assertEqual(self.bus.mit_all.call_count, tick)
                self.bus.disable.assert_not_called()

    def test_full_feedback_checked_before_treating_tracking_error_as_recoverable(self):
        sample = statuses()
        sample[1]["pos"] = 0.1
        sample[6]["pos"] = 0.02
        for field, value in [("mode", 0), ("temp", 71), ("pos", float("nan"))]:
            bad = {**sample, 6: {**sample[6], field: value}}
            with self.assertRaises(can.FeedbackFault):
                motion.record_status(self.bus, bad, [0] * 6, 0.05)
            self.assertEqual(self.bus.last_pos[1], 0.0)
        with self.assertRaisesRegex(can.Abort, "tracking error"):
            motion.record_status(self.bus, sample, [0] * 6, 0.05)
        self.assertEqual(self.bus.last_pos[6], 0.02)

    def test_disable_attempts_all_at_rest_and_keeps_only_unconfirmed_ids(self):
        self.bus.disable.side_effect = [None, 0, OSError("down"), 0, 2, 0]
        with self.assertRaisesRegex(can.FeedbackFault, "J6 no reply.*J4 down.*J2 mode 2"):
            motion.disable_confirmed(self.bus)
        self.assertEqual(self.bus.enabled, [2, 4, 6])
        self.assertEqual(self.bus.disable.call_args_list, [call(i) for i in range(6, 0, -1)])

    def test_unified_loop_latches_fault_and_rejects_new_arm_requests(self):
        args = fh.resolve_args(fh.build_arg_parser().parse_args(["--mode", "external", "--no-gripper",
                                                                   "--allow-hardware"]))
        ctrl = fh.ArmControl(start_armed=True, allow_hardware=True)
        self.bus.enable.return_value = dict(pos=0.0, mode=2, temp=25)
        self.bus.mit_all.side_effect = [statuses(), can.FeedbackFault("missing J3")]
        factory = Mock(return_value=(self.bus, [0.0] * 6))
        vis = SimpleNamespace(quit_requested=False, reanchor_requested=False, latest=lambda: (None, None))
        log = []

        def observe(status):
            log.append(status.copy())
            ctrl.request_arm()
            if len(log) >= 4:
                vis.quit_requested = True

        with (patch.object(fh, "time", self.clock), patch.object(fh.signal, "signal"),
              contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()),
              self.assertRaisesRegex(can.FeedbackFault, "missing J3")):
            fh.run_unified(None, factory, vis, [0.0] * 6, args, ctrl=ctrl, status_box={}, on_status=observe)
        factory.assert_called_once()
        self.assertFalse(ctrl.consume_arm())
        self.assertEqual(self.bus.mit_all.call_count, 2)
        self.bus.disable.assert_not_called()
        self.bus.close.assert_called_once()
        self.assertEqual([row["real_state"] for row in log], ["stiffening"] + ["faulted"] * 3)
        self.assertIn("unknown", log[-1]["real_error"])


if __name__ == "__main__":
    unittest.main()
