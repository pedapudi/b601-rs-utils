"""Offline SSH link, consent expiry, and complete measured guide sessions."""
import contextlib
import io
import json
import math
import os
import socket
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import b601_guide_link as protocol
from test_hand_guide import Clock, FakeBus, guide


class PolicyTest(unittest.TestCase):
    def test_ssh_defaults_to_return_without_enabling_hardware(self):
        for flags, physical, auto in (([], False, True), (["--hardware"], True, True),
                                      (["--return-on-loss"], False, True), (["--hold-on-loss"], False, False)):
            with self.subTest(flags=flags), patch("b601_guide_client.run") as client:
                guide.main(["--ssh-control", "bragg.lan", *flags])
                client.assert_called_once_with("bragg.lan", hardware=physical, return_on_loss=auto, attach=False)

    def test_reconnect_cannot_change_policy(self):
        for policy in ("--return-on-loss", "--hold-on-loss"):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                guide.main(["--ssh-control", "bragg.lan", "--attach", policy])

    def test_legacy_worker_request_retains_hold(self):
        with patch.object(protocol, "worker") as worker:
            guide.main(["--ssh-worker", "--hardware"])
            self.assertEqual(worker.call_args.args[:3], (True, False, False))


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        listener.bind("")
        listener.listen(1)
        listener.setblocking(False)
        server, self.peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.addCleanup(self.peer.close)
        self.addCleanup(listener.close)
        self.addCleanup(server.close)
        self.peer.settimeout(1)
        self.link = protocol.Link(listener, server, False)
        timer = patch.object(protocol, "time", self.clock)
        timer.start()
        self.addCleanup(timer.stop)

    def test_stale_ack_cannot_extend_consent(self):
        self.link.poll("guiding", {})
        token = json.loads(self.peer.recv(1024))
        self.clock.sleep(protocol.LEASE)
        self.peer.send(json.dumps({"id": token["id"], "command": "guide on"}).encode())
        self.assertEqual(self.link.poll("guiding", {}), "")
        self.assertTrue(self.link.lost)
        self.assertIsNone(self.link.peer)

    def test_no_queue_across_states_or_replayed_ids(self):
        self.link.poll("lifting", {})
        self.peer.recv(1024)
        self.peer.send(b'{"id":1,"command":"guide on"}')
        self.assertEqual(self.link.poll("ready", {}), "")
        self.link.poll("ready", {})
        self.peer.recv(1024)
        self.peer.send(b'{"id":1,"command":"guide on"}')
        self.assertEqual(self.link.poll("ready", {}), "")
        self.assertTrue(self.link.lost)

    def test_connection_lost_before_enable(self):
        self.peer.close()
        with self.assertRaisesRegex(RuntimeError, "lost connection"):
            self.link.confirm_before_enable()

    def test_reconnect_does_not_reset_permission(self):
        self.link.poll("ready", {})
        self.peer.close()
        self.link.poll("ready", {})
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as new:
            new.settimeout(1)
            new.connect(self.link.listener.getsockname())
            self.link.poll("holding", {})
            self.addCleanup(self.link.peer.close)
            prompt = json.loads(new.recv(1024))
            self.assertEqual(prompt["state"], "holding")
            self.assertTrue(self.link.lost)
            self.assertIn("hold on loss", prompt["message"])

    def test_bind_collision_attaches_without_running_a_second_session(self):
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as listener:
            uid = f"test-{os.getpid()}"
            address = f"\0b601-guide-{uid}-hardware"
            listener.bind(address)
            listener.listen(1)
            with patch.object(protocol.os, "getuid", return_value=uid), \
                    patch.object(protocol, "connect_existing", return_value=0) as attach, \
                    patch.object(protocol.os, "fork", side_effect=AssertionError("unexpected controller")):
                self.assertEqual(protocol.worker(True, True, False, self.fail), 0)
                attach.assert_called_once_with(address)

    def test_busy_operator_cannot_preempt_or_change_policy(self):
        self.link.poll("guiding", {})
        self.peer.recv(1024)
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as new:
            new.settimeout(1)
            new.connect(self.link.listener.getsockname())
            self.link.poll("guiding", {})
            prompt = json.loads(new.recv(1024))
            self.assertEqual(prompt["state"], "busy")
            self.assertIn("guiding", prompt["message"])
            self.assertEqual(new.recv(1024), b"")
        self.peer.send(b'{"id":1,"command":"guide off"}')
        self.assertEqual(self.link.poll("guiding", {}), "guide off")
        self.assertFalse(self.link.lost)

    def test_immediate_reattach_discards_old_ack_and_never_restores_guide(self):
        self.link.poll("ready", {})
        self.peer.recv(1024)
        self.peer.send(b'{"id":1,"command":"guide on"}')
        self.peer.close()
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as new:
            new.settimeout(1)
            new.connect(self.link.listener.getsockname())
            self.assertEqual(self.link.poll("ready", {}), "")
            self.addCleanup(self.link.peer.close)
            prompt = json.loads(new.recv(1024))
            self.assertIn("Attached", prompt["message"])
            self.assertTrue(self.link.lost)
            new.send(b'{"id":2,"command":"guide on"}')
            self.assertEqual(self.link.poll("ready", {}), "")


class Operator:
    """Scripted operator for the robot-local loop. No transport or hardware."""
    def __init__(self, drop=None, auto=False):
        self.return_on_loss = auto
        self.lost = False
        self.drop = drop
        self.history = []
        self.phases = []
        self.ticks = 0

    def confirm_before_enable(self):
        if self.drop == "checking":
            raise RuntimeError("link lost before enable")

    def poll(self, state, _st):
        if not self.phases or self.phases[-1] != state:
            self.phases.append(state)
            self.ticks = 0
        self.ticks += 1
        if state == self.drop and self.ticks == 20:
            self.lost = True
        if self.lost and self.return_on_loss:
            return ""
        if state == "ready" and self.ticks == 25:
            return "guide on"
        if state == "guiding" and self.ticks == 45 and not self.lost:
            return "guide off"
        if state == "holding" and self.ticks == 140:
            return "return"
        return ""


class SessionTest(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.clock = Clock()
        self.trace = guide.load_trace()

    def session(self, operator):
        original = self.clock.sleep

        def advance(seconds):
            original(seconds)
            if self.clock.t > 40:
                self.fail(f"stuck in {operator.phases}")

        self.clock.sleep = advance
        with patch.object(guide, "time", self.clock):
            guide.run_hardware(self.bus, None, None, None, self.trace, link=operator)

    def test_explicit_guide_off_and_checked_return(self):
        operator = Operator()
        self.session(operator)
        self.assertIn("guide off, J5 held, five-axis zero stiffness ticks 45", operator.history)
        self.assertIn("operator return", operator.history)
        self.assertIn("checking return", operator.phases)
        self.assertTrue(any(kp == [0, 0, 0, 0, self.trace.KP[4], 0] and kd == self.trace.KD and abs(ff[2]) > 1
                            for _, kp, kd, ff in self.bus.commands))
        self.assertFalse(self.bus.enabled)

    def test_yaw_preload_survives_capture_disconnect_and_rejoin(self):
        for drop in (None, "softening", "guiding", "capturing"):
            with self.subTest(drop=drop):
                self.clock, self.bus = Clock(), FakeBus()
                self.bus.yaw_offset = math.radians(0.18)
                operator = Operator(drop=drop, auto=True)
                poll = operator.poll
                checked = set()

                def observe(phase, st):
                    if phase not in ("lifting", "releasing"):
                        target, kp, kd, _ = self.bus.commands[-1]
                        self.assertEqual(target[4], 0)
                        self.assertEqual(kp[4], self.trace.KP[4])
                        self.assertEqual(kd[4], self.trace.KD[4])
                        if phase != "returning":
                            self.assertEqual(st[5]["pos"], self.bus.yaw_offset)
                        checked.add(phase)
                    return poll(phase, st)

                operator.poll = observe
                self.session(operator)
                self.assertTrue({"capturing", "holding", "checking return", "returning"} <= checked)
                self.assertEqual(self.bus.commands[-1][1:], ([0]*6, [0]*6, [0]*6))
                self.assertFalse(self.bus.enabled)

    def test_held_yaw_is_still_monitored_during_guidance(self):
        operator = Operator(auto=True)
        poll = operator.poll

        def disturb(phase, st):
            if phase == "guiding":
                self.bus.yaw_offset = math.radians(1.1)
            return poll(phase, st)

        operator.poll = disturb
        self.session(operator)
        self.assertTrue(any("hands-off drift limit" in event for event in operator.history))
        self.assertIn("checking return", operator.phases)
        self.assertFalse(self.bus.enabled)

    def test_disconnect_during_guide_with_no_clearance_waits_for_authorization(self):
        operator = Operator(drop="guiding")
        self.session(operator)
        self.assertIn("operator return", operator.history)
        self.assertNotIn("automatic return", operator.history)
        self.assertIn("link lost, J5 held, five-axis zero stiffness ticks 20", operator.history)
        self.assertEqual(operator.message, "Guiding ended (link lost).")
        self.assertFalse(self.bus.enabled)

    def test_precleared_return_does_not_require_ssh(self):
        for phase in ("lifting", "softening", "guiding", "capturing", "returning"):
            with self.subTest(phase=phase):
                self.bus = FakeBus()
                self.clock = Clock()
                operator = Operator(drop=phase, auto=True)
                self.session(operator)
                self.assertTrue(operator.lost)
                self.assertIn("automatic return" if phase != "returning" else "operator return",
                              operator.history)
                self.assertFalse(self.bus.enabled)
                if phase in ("lifting", "softening"):
                    self.assertNotIn("guiding", operator.phases)

    def test_loss_before_enable_and_feedback_loss_fail_closed(self):
        with self.assertRaisesRegex(RuntimeError, "before enable"):
            self.session(Operator(drop="checking", auto=True))
        self.assertFalse(self.bus.enabled)
        mit = self.bus.mit_all

        def exchange(*args):
            if len(self.bus.commands) == 1030:
                raise guide.FeedbackFault("lost status")
            return mit(*args)

        self.clock = Clock()
        with patch.object(self.bus, "mit_all", exchange), self.assertRaisesRegex(guide.FeedbackFault, "lost status"):
            self.session(Operator(drop="guiding", auto=True))
        self.assertFalse(self.bus.disabled)
        self.assertTrue(self.bus.enabled)
