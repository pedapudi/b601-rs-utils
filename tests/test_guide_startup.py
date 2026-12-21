"""Startup may request parameters. No startup path may drive a motor."""
import math
import socket
import struct
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock, Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import b601_can as can
from test_hand_guide import FakeBus, guide


class StartupTest(unittest.TestCase):
    def setUp(self):
        self.values = {}
        self.sent = []
        self.sock = MagicMock()
        self.sock.send.side_effect = self.respond
        self.next_reply = None
        self.sock.recv.side_effect = self.recv
        for guard in (patch.object(guide, "require_free_can"), patch.object(socket, "socket"),
                      patch.object(guide.select, "select", return_value=([], [], []))):
            guard.start()
            self.addCleanup(guard.stop)
        socket.socket.return_value.__enter__.return_value = self.sock

    def respond(self, frame):
        ident, length, data = can.FRAME.unpack(frame)
        m = ident & 255
        index = struct.unpack_from("<H", data)[0]
        self.assertEqual(ident, can.CAN_EFF_FLAG | 17 << 24 | can.HOST << 8 | m)
        self.assertEqual(length, 8)
        self.assertEqual(data, struct.pack("<H6x", index))
        self.assertIn(m, range(1, 8))
        self.assertIn(index, (0x7019, 0x7005, 0x701A))
        self.sent.append((m, index))
        value = self.values.get((m, index), 0)
        payload = struct.pack("<H2xI" if index == 0x7005 else "<H2xf", index, value)
        self.next_reply = can.FRAME.pack(can.CAN_EFF_FLAG | 17 << 24 | m << 8 | can.HOST, 8, payload)

    def recv(self, _size):
        if self.next_reply is None:
            raise BlockingIOError
        raw, self.next_reply = self.next_reply, None
        return raw

    def inspect(self, commands):
        link = Mock(lost=False, return_on_loss=True, lift_requested=False)
        link.poll.side_effect = commands
        with patch.object(guide, "GuideBus") as motion:
            self.assertIn("No motion commands", guide.remote_session(link, True))
            motion.assert_not_called()
        self.assertFalse(link.lift_requested)
        return [(c.args[0], c.kwargs["snapshot"]) for c in link.poll.call_args_list]

    def test_fresh_inspection_uses_only_parameter_reads_and_never_infers_disable(self):
        self.values[7, 0x7019] = math.radians(2)
        (state, snapshot), = self.inspect(["quit"])
        self.assertEqual(state, "idle")
        self.assertEqual(snapshot["degrees"], [0] * 6 + [2])
        self.assertEqual(snapshot["filtered_current_A"], [0] * 7)
        self.assertEqual(snapshot["drive_enable"], "unknown")
        self.assertEqual(len(set(self.sent)), 20)
        socket.socket.return_value.__exit__.assert_called_once()

    def test_diagnostic_can_refresh_but_cannot_lift_or_return_an_unowned_arm(self):
        for m, index, value in [(2, 0x7019, 0.2), (7, 0x7019, -0.2), (4, 0x7005, 1),
                                (7, 0x701A, -0.03), (3, 0x7019, math.nan)]:
            with self.subTest(m=m, index=index, value=value):
                self.values = {(m, index): value}
                for state, snapshot in self.inspect(["lift", "status", "return"]):
                    self.assertEqual(state, "diagnostic")
                    self.assertTrue(snapshot["issues"])
                    self.assertEqual(snapshot["drive_enable"], "unknown")

    def test_status_rechecks_after_failed_probe_without_replaying_lift(self):
        guide.require_free_can.side_effect = [guide.Abort("busy"), None]
        states = self.inspect(["lift", "status", "quit"])
        self.assertEqual([s for s, _ in states], ["diagnostic", "diagnostic", "idle"])
        self.assertEqual(len(self.sent), 20)

    def test_no_reads_when_another_receiver_or_active_traffic_is_present(self):
        guide.require_free_can.side_effect = guide.Abort("busy")
        self.assertEqual(self.inspect(["return"])[0][0], "diagnostic")
        socket.socket.assert_not_called()
        guide.require_free_can.side_effect = None
        guide.select.select.return_value = ([self.sock], [], [])
        self.next_reply = can.FRAME.pack(can.CAN_EFF_FLAG | 2 << 24 | 2 << 22 | 2 << 8 | can.HOST, 8, bytes(8))
        self.assertIn("J2 feedback (enabled)", self.inspect(["quit"])[0][1]["issues"][0])
        self.assertFalse(self.sent)

    def test_interleaved_or_missing_replies_cannot_pass(self):
        self.sock.recv.side_effect = [BlockingIOError(), bytes(16), BlockingIOError(), TimeoutError()]
        for _ in range(2):
            self.assertEqual(self.inspect(["quit"])[0][0], "diagnostic")

    def test_lift_rechecks_pose_after_idle(self):
        link = Mock(lost=False, return_on_loss=True)
        link.poll.return_value = "lift"
        bus = FakeBus()
        bus.read_param = lambda m, index, kind: 0.3 if (m, index) == (3, 0x7019) else 0
        bus.close = Mock()
        with patch.object(guide, "GuideBus", return_value=bus), self.assertRaisesRegex(guide.Abort, "folded"):
            guide.remote_session(link, True)
        self.assertEqual(link.poll.call_args.args[0], "idle")
        self.assertFalse(bus.commands or bus.enabled)
        bus.close.assert_called_once()

    def test_simulated_inspection_never_opens_can(self):
        self.assertEqual(guide.inspect_arm(False)["drive_enable"], "simulated disabled")
        socket.socket.assert_not_called()
