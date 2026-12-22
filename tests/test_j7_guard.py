import importlib
import socket
import struct
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
grip = importlib.import_module("marker-grip")
from b601_j7_guard import _serve, LEASE, guarded


class J7GuardTests(unittest.TestCase):
    def test_worker_deadline_never_replays_late_commands(self):
        for fault in ("stall", "late", "stale", "disconnect", "over_cap", "rearm", "stop", "lost_stop"):
            with self.subTest(fault=fault):
                clock = grip.SimClock()
                motor = grip.SimDrive(Mock(opened=1, contact_min=None, close=0.6))
                motor.effort = Mock(wraps=motor.effort)
                motor.disable = Mock(wraps=motor.disable)
                if fault == "lost_stop":
                    motor.disable.side_effect = grip.FeedbackFault("no stop ack")
                channel = Mock()
                def receive():
                    if not motor.possibly_enabled:
                        return ("enable", 0, 0)
                    if fault == "disconnect":
                        raise EOFError
                    clock.sleep(LEASE if fault == "late" else grip.DT)
                    if fault in ("stop", "lost_stop"):
                        return ("stop", grip.DT, 0)
                    if fault == "rearm":
                        return ("enable", grip.DT, 0)
                    return ("effort", 0 if fault == "stale" else grip.DT,
                            .02 if fault == "over_cap" else .01)
                channel.recv.side_effect = receive
                channel.poll.side_effect = lambda wait: not (fault == "stall" and motor.possibly_enabled)
                _serve(channel, motor, .01, clock)
                motor.disable.assert_called_once()
                self.assertTrue(all(call.args == (0,) for call in motor.effort.call_args_list))
                kind, result = channel.send.call_args.args[0]
                self.assertEqual(kind, "ended")
                if fault == "lost_stop":
                    self.assertIsNone(result["reset"])
                    self.assertIsNone(result["ack_ms"])
                    self.assertIn("unconfirmed", result["reason"])
                else:
                    self.assertEqual(result["reset"]["mode"], 0)
                    self.assertEqual(result["reason"] == "requested", fault == "stop")

    def test_separate_process_stops_on_lost_controller_and_normal_release(self):
        # UNIX datagrams exercise actual worker IPC and frame encoding without CAN.
        for stalled in (True, False):
            local, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
            with local, peer, self.subTest(stalled=stalled):
                frames = []
                peer.settimeout(3)
                def motor():
                    mode = 0
                    while True:
                        frame = peer.recv(grip.FRAME.size)
                        cid, _, payload = grip.FRAME.unpack(frame)
                        frames.append((cid & 0x1fffffff, payload))
                        kind = frames[-1][0] >> 24
                        if kind == 3:
                            mode = 2
                        if kind == 4:
                            mode = 0
                        reply = grip.CAN_EFF_FLAG | 0x020007fd | mode << 22
                        data = struct.pack(">HHHH", 32767, 32767, 32767, 180)
                        peer.send(grip.FRAME.pack(reply, 8, data))
                        if kind == 4:
                            return
                emulator = threading.Thread(target=motor)
                emulator.start()
                drive = grip.J7Drive(local)
                if stalled:
                    with patch.object(grip, "parked", return_value={"J7_rad": 0, "J7_timeout_ms": 30}):
                        outcome = grip.test_controller_loss(drive)
                    self.assertEqual(outcome["reason"], "expired")
                    self.assertFalse(outcome["drive_timeout_verified"])
                else:
                    with guarded(drive, 0) as proxy:
                        self.assertEqual(proxy.effort(0)["mode"], 0)
                        self.assertEqual(proxy.enable()["mode"], 2)
                        self.assertEqual(proxy.effort(0)["mode"], 2)
                        self.assertEqual(proxy.disable()["mode"], 0)
                        with self.assertRaises(grip.FeedbackFault):
                            proxy.enable()
                emulator.join(1)
                self.assertFalse(emulator.is_alive())
                self.assertEqual(frames[-1], (0x0400fd07, bytes(8)))
                self.assertEqual([c for c, _ in frames if c >> 24 != 1], [0x0300fd07, 0x0400fd07])
                for cid, payload in frames:
                    if cid >> 24 == 1:
                        self.assertEqual((cid, payload), (0x017fff07, bytes.fromhex("7fff7fff00000000")))

    def test_periodic_fault_is_not_a_reset(self):
        raw = grip.FRAME.pack(grip.CAN_EFF_FLAG | 0x180407fd, 8, bytes(8))
        with self.assertRaisesRegex(grip.FeedbackFault, "over-temperature"):
            grip.parse_frame(raw)

    def test_controller_loss_check_needs_attendance_and_watchdog(self):
        with patch.object(sys.stdin, "isatty", return_value=False), patch("socket.socket") as factory:
            self.assertEqual(grip.main(["--test-controller-loss"]), 2)
            factory.assert_not_called()
        with patch.object(grip, "parked", return_value={"J7_timeout_ms": 0}), patch.object(grip, "guarded") as worker:
            with self.assertRaises(grip.Abort):
                grip.test_controller_loss(Mock())
            worker.assert_not_called()
