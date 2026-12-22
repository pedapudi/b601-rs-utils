import csv
import importlib.util
import io
import json
import math
import struct
import sys
import tempfile
import unittest
import uuid
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch

scripts = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(scripts))
spec = importlib.util.spec_from_file_location("marker_grip", scripts / "marker-grip.py")
grip = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = grip
spec.loader.exec_module(grip)


def calibration():
    return grip.Settings(close=0.6, opened=1.0, effort=0.04, yield_rad=0.02, speed=0.08,
                         trip_speed=0.5, trip_effort=0.08, release_tol=0.005, hold=1.0,
                         contact_min=0.79, contact_max=0.81)


class MarkerGripTests(unittest.TestCase):
    def test_observation_survives_missing_stop_ack(self):
        motor = Mock(possibly_enabled=True)
        motor.read.side_effect = lambda m, idx, kind: 600 if idx == 0x7028 else 0
        reset = dict(mode=0, temp=18, pos=0, tau=0)
        running = dict(reset, mode=2)
        motor.enable.return_value = running
        for final, result in [(reset, "confirmed reset, trial failed"),
                              (running, "still unconfirmed"),
                              (grip.FeedbackFault("no status"), "still unconfirmed")]:
            with self.subTest(result=result):
                motor.reset_mock()
                motor.effort.side_effect = [reset] + [running] * 4
                motor.disable.side_effect = [grip.FeedbackFault("no fresh J7 status"), final]
                with patch.object(grip, "watch_reports", side_effect=grip.FeedbackFault("no autonomous reset")):
                    with self.assertRaisesRegex(grip.FeedbackFault, "no fresh J7 status.*no autonomous reset.*" + result):
                        grip.check_timeout(motor, grip.SimClock(), stream=True)
                self.assertEqual(motor.disable.call_count, 2)
                self.assertEqual(motor.read.call_args.args, (7, 0x701A, "f32"))
                self.assertEqual(motor.enable.call_count, 1)

    def test_watchdog_trace_keeps_command_and_reply_ids_distinct(self):
        sock = Mock()
        sock.recv.return_value = grip.FRAME.pack(grip.CAN_EFF_FLAG | 0x188007fd, 8, bytes(8))
        trace = grip.WatchdogTrace(sock)
        trace.send(grip.FRAME.pack(grip.CAN_EFF_FLAG | 0x1800fd07, 8, bytes(8)))
        trace.recv(grip.FRAME.size)
        self.assertEqual([r[1:3] for r in trace.summary()], [["tx", "1800fd07"], ["rx", "188007fd"]])

    def test_silent_observation_brackets_reset_and_stops_first_even_on_fault(self):
        for modes in ([2, 2, 0], [2, 2], [0], [1], []):
            with self.subTest(modes=modes):
                sock, clock = Mock(), grip.SimClock()
                drive = grip.J7Drive(sock)
                drive.possibly_enabled = True
                # A periodic frame is queued during shutdown. An explicit
                # stop response must precede the reporting-off request.
                events = []
                def send(raw):
                    cid, _, data = grip.FRAME.unpack(raw)
                    kind = (cid >> 24) & 31
                    if kind == 4:
                        events.extend([(24, 2, .001), (2, 0, .001)])
                    elif data[6]:
                        events.append((2, 2, .001))
                        events.extend((24, m, .01) for m in modes)
                    else:
                        self.assertFalse(drive.possibly_enabled)
                        events.append((2, 0, .024))
                sock.send.side_effect = send
                def recv(length):
                    if not events:
                        raise grip.socket.timeout()
                    kind, mode, delay = events.pop(0)
                    clock.sleep(delay)
                    return grip.FRAME.pack(grip.CAN_EFF_FLAG | kind << 24 | 0x07fd | (mode << 22), 8,
                                           struct.pack(">HHHH", 32767, 32767, 32767, 200))
                sock.recv.side_effect = recv
                def verify(st, expected):
                    self.assertEqual(st["mode"], expected)
                if modes == [2, 2, 0]:
                    run, reset, state = grip.watch_reports(drive, clock, verify)
                    self.assertAlmostEqual(run, .021)
                    self.assertAlmostEqual(reset, .031)
                    self.assertEqual(state["mode"], 0)
                else:
                    with self.assertRaisesRegex(grip.FeedbackFault, "Explicit J7 stop confirmed"):
                        grip.watch_reports(drive, clock, verify)
                self.assertEqual(events, [])
                self.assertEqual([grip.FRAME.unpack(c.args[0]) for c in sock.send.call_args_list],
                                 [(grip.CAN_EFF_FLAG | cid, 8, data) for cid, data in
                                  [(0x1800fd07, bytes.fromhex("0102030405060100")),
                                   (0x0400fd07, bytes(8)),
                                   (0x1800fd07, bytes.fromhex("0102030405060000"))]])

    def test_watchdog_observes_reset_before_stop_and_never_requests_torque(self):
        for scenario in ("off", "set", "different", "ignored", "still_enabled", "late"):
            with self.subTest(scenario=scenario):
                initial = {"set": 600, "different": 500}.get(scenario, 0)
                ticks = initial
                clock = grip.SimClock()
                class Probe:
                    possibly_enabled = False
                    stops = writes = enables = 0
                    def read(self, m, index, kind):
                        return ticks if m == 7 and index == 0x7028 else 0
                    def effort(self, value):
                        assert value == 0
                        if clock.t and scenario == "late":
                            clock.sleep(.01)
                        run = self.possibly_enabled and (not clock.t or scenario == "still_enabled")
                        return dict(mode=2 if run else 0, pos=0, tau=0, temp=20)
                    def exchange(self, cid, data):
                        nonlocal ticks
                        assert cid == 0x1200FD07 and data == bytes.fromhex("2870000058020000")
                        self.writes += 1
                        if scenario != "ignored":
                            ticks = 600
                        return self.effort(0)
                    def enable(self):
                        self.possibly_enabled = True
                        self.enables += 1
                        return self.effort(0)
                    def disable(self):
                        self.possibly_enabled = False
                        self.stops += 1
                        return self.effort(0)
                probe = Probe()
                if scenario in ("off", "set"):
                    self.assertTrue(grip.check_timeout(probe, clock)["disable_confirmed"])
                else:
                    with self.assertRaises(grip.Abort):
                        grip.check_timeout(probe, clock)
                self.assertEqual(probe.writes, int(initial == 0))
                self.assertEqual(probe.enables, int(scenario not in ("different", "ignored")))
                self.assertEqual(probe.enables, probe.stops)
                self.assertFalse(probe.possibly_enabled)

    def test_timeout_check_is_separate_and_attended(self):
        with patch("socket.socket", side_effect=AssertionError("CAN opened")), redirect_stderr(io.StringIO()):
            with patch.object(sys.stdin, "isatty", return_value=False):
                self.assertEqual(grip.main(["--check-timeout"]), 2)
            for flag in ("--hardware", "--empty-close", "--adaptive", "--inspect"):
                with self.assertRaises(SystemExit):
                    grip.main(["--check-timeout", flag])

    def test_delayed_feedback_does_not_substitute_for_sustained_contact(self):
        detector = grip.Contact(calibration(), .0104, .002, .005)
        for t, q in [(0, .96), (.031, .957)]:
            self.assertFalse(detector.close(t, .955, -.009, q, -.009))
        for t in (.041, .076, .086):
            self.assertFalse(detector.close(t, .95, -.013, .956, -.013))
        self.assertTrue(detector.close(.096, .95, -.013, .956, -.013))

    def test_adaptive_stops_at_different_obstacles_without_an_angle_window(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            empty = Path(folder) / "empty.csv"
            self.assertEqual(grip.main(["--empty-close", "--record", str(empty)]), 0)
            for q in (0.71, 0.85, 0.91):
                path = Path(folder) / f"{q}.csv"
                self.assertEqual(grip.main(["--adaptive", "--empty-record", str(empty),
                                           "--sim-contact", str(q), "--record", str(path)]), 0)
                with path.open() as stream:
                    rows = list(csv.DictReader(stream))
                close = [r for r in rows if r["phase"] == "close"]
                hold = [r for r in rows if r["phase"] == "hold"]
                self.assertEqual(float(close[-1]["contact_rad"]), q)
                self.assertTrue(all(r["contact_rad"] == "" for r in close[:-1]))
                self.assertEqual(rows[-1]["phase"], "disabled")
                self.assertTrue(hold)
                self.assertGreater(float(close[-1]["target_rad"]), 0.6)
                for r in hold:
                    self.assertEqual(r["target_rad"], close[-1]["target_rad"])
                    self.assertEqual(r["requested_Nm"], close[-1]["requested_Nm"])
                    self.assertLess(abs(float(r["reported_Nm"])), 0.04)

    def test_empty_or_obstructed_search_cannot_claim_a_grip(self):
        for options in (["--sim-contact", "0"], ["--sim-breakaway", "0.1"],
                        ["--sim-contact", "1.0"], ["--sim-contact", "0.61"],
                        ["--torque-margin", ".04"]):
            with self.subTest(options=options), redirect_stdout(io.StringIO()) as output, \
                 redirect_stderr(io.StringIO()):
                self.assertEqual(grip.main(["--adaptive", *options]), 2)
                self.assertNotIn("Contact candidate", output.getvalue())

    def test_adaptive_torque_is_measured_and_does_not_identify_a_jam(self):
        a = calibration()
        for fault in ("no torque", "opposite sign", "load loss", "creep", "jam"):
            drive, clock = grip.SimDrive(a), grip.SimClock()
            detector = grip.Contact(a, .0104, .002, .005)
            phase = []
            original = drive.effort
            def feedback(t, original=original, phase=phase, fault=fault):
                sample = original(t)
                if phase and phase[-1] == "close":
                    if fault == "no torque":
                        sample["tau"] = 0
                    if fault == "opposite sign":
                        sample["tau"] = abs(t)
                if phase and phase[-1] == "hold":
                    if fault == "load loss":
                        sample["tau"] = -.0104
                    if fault == "creep":
                        sample["pos"] += .002 * phase.count("hold")
                        phase.append("hold")
                return sample
            with self.subTest(fault=fault), patch.object(drive, "effort", feedback):
                if fault == "jam":
                    # A jam after free movement looks just like an object.
                    grip.cycle(drive, a, clock, phase.append, contact=detector)
                    self.assertAlmostEqual(detector.angle, drive.contact)
                else:
                    with self.assertRaises(grip.FeedbackFault):
                        grip.cycle(drive, a, clock, phase.append, contact=detector)
                self.assertFalse(drive.possibly_enabled)

    def test_adaptive_against_compliant_wrap(self):
        a = calibration()
        # Linear spring on the barrel in series with the viscous plant.
        # Implicit Euler keeps contact passive during compression and release.
        class SoftDrive(grip.SimDrive):
            def effort(self, torque):
                step = grip.DT / .12
                free = self.pos + step * torque
                stiffness = 3.0
                self.pos = (free if free >= self.contact else
                            (free + step * stiffness * self.contact) / (1 + step * stiffness))
                return {"pos": self.pos, "tau": torque, "temp": 20, "mode": 2 if self.possibly_enabled else 0}
        detector = grip.Contact(a, .0104, .002, .005)
        arm = SoftDrive(a)
        hold, peak = grip.cycle(arm, a, grip.SimClock(), contact=detector)
        self.assertLess(detector.angle, arm.contact)
        self.assertAlmostEqual(hold[-1][0], arm.contact + hold[-1][1] / 3)
        self.assertLess(peak, a.effort)
        self.assertFalse(arm.possibly_enabled)

    def test_adaptive_disallows_missing_or_simulated_hardware_calibration(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()), \
             redirect_stderr(io.StringIO()), patch("socket.socket", side_effect=AssertionError("CAN opened")):
            empty = Path(folder) / "empty.csv"
            self.assertEqual(grip.main(["--empty-close", "--record", str(empty)]), 0)
            base = ["--adaptive", "--hardware", "--max-loss-ms", "30"]
            for field in grip.SETTINGS:
                base += ["--" + field.replace("_", "-"), str(getattr(calibration(), field))]
            with self.assertRaises(SystemExit):
                grip.main(base)
            with self.assertRaises(SystemExit):
                grip.main(base + ["--sim-contact", ".8"])
            self.assertEqual(grip.main(base + ["--torque-margin", ".002", "--hold-drift", ".005",
                                              "--empty-record", str(empty), "--empty-record", str(empty)]), 2)
            with self.assertRaisesRegex(ValueError, "distinct"):
                grip.load_empty([empty, empty], calibration(), "simulation")
            self.assertEqual(grip.main(["--adaptive", "--speed", ".05", "--empty-record", str(empty)]), 2)

    def test_default_never_opens_socket(self):
        with patch("socket.socket", side_effect=AssertionError("hardware accessed")):
            self.assertEqual(grip.main([]), 0)

    def test_cycle_and_torque_cap(self):
        a = calibration()
        drive = grip.SimDrive(a)
        phases = []
        with patch.object(drive, "effort", wraps=drive.effort) as command:
            samples, peak = grip.cycle(drive, a, grip.SimClock(), phases.append)
        self.assertEqual(phases, ["close", "hold", "release", "settle", "fade"])
        self.assertTrue(all(abs(call.args[0]) <= a.effort for call in command.call_args_list))
        self.assertAlmostEqual(samples[-1][0], drive.contact)
        self.assertAlmostEqual(samples[-1][1], -a.effort)
        self.assertAlmostEqual(peak, a.effort)
        self.assertAlmostEqual(drive.pos, a.opened, delta=a.release_tol)
        self.assertFalse(drive.possibly_enabled)

    def test_trip_and_missing_feedback_disable_only_gripper(self):
        for fault in ("overload", "missing", "jump", "interrupt"):
            with self.subTest(fault=fault):
                a = calibration()
                drive = grip.SimDrive(a)
                actual = drive.effort
                def effort(t, actual=actual, fault=fault, a=a):
                    st = actual(t)
                    if t:
                        if fault == "missing":
                            raise grip.FeedbackFault("missing reply")
                        if fault == "interrupt":
                            raise KeyboardInterrupt
                        if fault == "jump":
                            st["pos"] -= 0.1
                        if fault == "overload":
                            st["tau"] = a.trip_effort * 2
                    return st
                with patch.object(drive, "effort", effort), \
                     self.assertRaises((grip.FeedbackFault, KeyboardInterrupt)):
                    grip.cycle(drive, a, grip.SimClock())
                self.assertFalse(drive.possibly_enabled)

    def test_missing_marker_or_early_obstruction_cannot_pass_hold(self):
        a = calibration()
        for stop in (a.close, 0.93, a.opened):
            with self.subTest(stop=stop):
                drive = grip.SimDrive(a)
                drive.contact = stop
                with self.assertRaisesRegex(grip.FeedbackFault, "contact interval"):
                    grip.cycle(drive, a, grip.SimClock())
                self.assertFalse(drive.possibly_enabled)

    def test_release_obstruction_disables(self):
        a = calibration()
        drive = grip.SimDrive(a)
        original = drive.effort
        def stuck(t):
            return original(min(0, t))
        with patch.object(drive, "effort", stuck), self.assertRaisesRegex(grip.FeedbackFault, "release angle"):
            grip.cycle(drive, a, grip.SimClock())
        self.assertFalse(drive.possibly_enabled)

    def test_stall_in_host_timing_aborts(self):
        a = calibration()
        drive = grip.SimDrive(a)
        clock = grip.SimClock()
        with patch.object(clock, "sleep", lambda dt: setattr(clock, "t", clock.t + 1)), \
             self.assertRaisesRegex(grip.FeedbackFault, "deadline"):
            grip.cycle(drive, a, clock)
        self.assertFalse(drive.possibly_enabled)

    def test_preflight_reads_only_and_rejects_unfolded_or_loaded_joint(self):
        a = calibration()
        for bad in (None, "position", "current"):
            calls = []
            def read(m, index, kind, calls=calls, bad=bad):
                calls.append((m, index))
                if m == 3:
                    if bad == "position" and index == 0x7019: return math.radians(5)
                    if bad == "current" and index == 0x701A: return 0.01
                if m == 7 and index == 0x7019: return a.opened
                if m == 7 and index == 0x700B: return 14.0
                if m == 7 and index == 0x7028: return 600
                return 0
            drive = Mock(spec=["read"])
            drive.read.side_effect = read
            if bad:
                with self.assertRaises(grip.Abort):
                    grip.preflight(drive, a, 30)
            else:
                self.assertAlmostEqual(grip.preflight(drive, a, 30), 0.030)
                self.assertEqual({m for m, idx in calls}, set(range(1, 8)))
            self.assertTrue(all(index in (0x7019, 0x701A) for m, index in calls if m < 7))

    def test_timeout_off_short_or_over_budget_blocks_before_any_command(self):
        a = calibration()
        for ticks in (0, 200, 601):
            drive = Mock(spec=["read"])
            drive.read.side_effect = lambda m, i, k, ticks=ticks: ({
                0x7019: a.opened, 0x700B: 14.0, 0x7028: ticks,
            }.get(i, 0) if m == 7 else 0)
            with self.subTest(ticks=ticks), self.assertRaisesRegex(grip.Abort, "timeout"):
                grip.preflight(drive, a, 30)

    def test_inspection_works_with_timeout_off_and_uses_parameter_reads_only(self):
        stdout = io.StringIO()
        with patch("socket.socket") as factory, patch.object(grip, "read_parameter", return_value=0), \
             redirect_stdout(stdout):
            self.assertEqual(grip.main(["--inspect"]), 0)
        factory.return_value.__enter__.return_value.send.assert_not_called()
        state = json.loads(stdout.getvalue())
        self.assertEqual(state["J7_timeout_ms"], 0)
        self.assertEqual(state["drive_enable"], "unknown")

    def test_record_is_labeled_and_never_overwrites_a_trial(self):
        with tempfile.TemporaryDirectory() as temp, redirect_stdout(io.StringIO()) as output, redirect_stderr(io.StringIO()):
            path = Path(temp) / "trial.csv"
            self.assertEqual(grip.main(["--record", str(path)]), 0)
            with path.open() as f:
                samples = list(csv.DictReader(f))
            self.assertTrue(all(r["source"] == "simulation" for r in samples))
            self.assertEqual({r["phase"] for r in samples[:-1]}, {"close", "hold", "release", "settle", "fade"})
            self.assertEqual((samples[-1]["phase"], samples[-1]["drive_mode"]), ("disabled", "0"))
            run_id = samples[0]["run_id"]
            self.assertIn(f"run_id={run_id}", output.getvalue().splitlines())
            self.assertEqual(uuid.UUID(run_id).version, 4)
            self.assertTrue(all(r["run_id"] == run_id for r in samples))
            self.assertTrue(all(float(r["monotonic_s"]) <= float(r["reply_monotonic_s"]) for r in samples))
            self.assertAlmostEqual(float(samples[-1]["measured_rad"]), 1.0, delta=0.005)
            second = Path(temp) / "second.csv"
            self.assertEqual(grip.main(["--record", str(second)]), 0)
            with second.open() as f:
                self.assertNotEqual(next(csv.DictReader(f))["run_id"], run_id)
            self.assertEqual(float(samples[-1]["requested_Nm"]), 0)
            self.assertEqual(grip.main(["--record", str(path)]), 2)
            with path.open() as f:
                self.assertEqual(list(csv.DictReader(f)), samples)

    def test_fault_and_failed_reset_cannot_make_completion_row(self):
        a = calibration()
        with tempfile.TemporaryDirectory() as temp:
            for kind in ("close_fault", "disable_fault", "release_changed"):
                drive = grip.SimDrive(a, breakaway=0.1 if kind == "close_fault" else 0)
                if kind == "disable_fault":
                    drive.disable = Mock(side_effect=grip.FeedbackFault("no reset reply"))
                if kind == "release_changed":
                    drive.disable = Mock(return_value={"mode": 0, "pos": a.close, "tau": 0, "temp": 20})
                path = Path(temp) / f"{kind}.csv"
                def run(drive=drive, path=path):
                    return grip.run_cycle(drive, a, grip.SimClock(), hardware=False, record_path=path)
                with self.assertRaises(grip.FeedbackFault):
                    run()
                with path.open() as f:
                    rows = list(csv.DictReader(f))
                self.assertTrue(rows)
                self.assertFalse(any(r["phase"] == "disabled" for r in rows))

    def test_id_available_at_confirmation(self):
        with tempfile.TemporaryDirectory() as temp, redirect_stdout(io.StringIO()) as output:
            path = Path(temp) / "cancelled.csv"
            def cancel(prompt):
                line = next(s for s in output.getvalue().splitlines() if s.startswith("run_id="))
                self.assertEqual(uuid.UUID(line.removeprefix("run_id=")).version, 4)
                return "cancel"
            with patch("builtins.input", cancel), self.assertRaisesRegex(grip.Abort, "cancelled"):
                grip.run_cycle(None, calibration(), grip.SimClock(), hardware=True, record_path=path)
            self.assertFalse(path.exists())

    def test_cli_invalid_reset_fails_with_or_without_record(self):
        valid = {"mode": 0, "pos": 1.0, "tau": 0.0, "temp": 20}
        for reset in (None, {}, {**valid, "mode": 2}, {**valid, "pos": .8},
                      {**valid, "tau": None}, {**valid, "temp": math.nan}):
            for capture in (False, True):
                with self.subTest(reset=reset, capture=capture), tempfile.TemporaryDirectory() as temp:
                    path = Path(temp) / "incomplete.csv"
                    with patch.object(grip.SimDrive, "disable", return_value=reset), \
                         redirect_stdout(io.StringIO()) as output, redirect_stderr(io.StringIO()):
                        self.assertEqual(grip.main(["--record", str(path)] if capture else []), 2)
                    self.assertNotIn("Release angle reached", output.getvalue())
                    if capture:
                        with path.open() as f:
                            self.assertNotIn("disabled", [row["phase"] for row in csv.DictReader(f)])

    def test_reset_row_uses_reply_and_shared_clock(self):
        a = calibration()
        clock = grip.SimClock()
        class DelayedDrive(grip.SimDrive):
            def effort(self, torque):
                clock.sleep(0.001)
                return super().effort(torque)
            def disable(self):
                st = super().disable()
                st.update(temp=27.2, tau=0.013)
                return st
        rows = []
        grip.cycle(DelayedDrive(a), a, clock, record=rows)
        self.assertTrue(all(r[-1] > r[0] for r in rows))
        self.assertEqual(rows[-1][1], "disabled")
        self.assertEqual(rows[-1][5:8], (0.013, 0, 27.2))
        self.assertEqual(rows[-1][-1], clock.monotonic())

    def test_inspection_cannot_create_cycle_record(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "inspect.csv"
            with patch("socket.socket", side_effect=AssertionError("hardware accessed")), \
                 self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                grip.main(["--inspect", "--record", str(path)])
            self.assertFalse(path.exists())

    def test_stiction_beyond_effort_does_not_look_like_gripping(self):
        a = calibration()
        drive = grip.SimDrive(a, breakaway=0.100)
        phases = []
        with self.assertRaisesRegex(grip.FeedbackFault, "contact interval"):
            grip.cycle(drive, a, grip.SimClock(), phases.append)
        self.assertEqual(phases, ["close"])
        self.assertEqual(drive.pos, a.opened)
        self.assertFalse(drive.possibly_enabled)

    def test_disabled_watchdog_refuses_hardware_before_torque_or_enable(self):
        inputs = vars(calibration())
        args = ["--hardware", "--max-loss-ms", "30"]
        for key, value in inputs.items():
            args.extend(["--" + key.replace("_", "-"), str(value)])
        def parameters(sock, m, index, kind, **_):
            if m == 7 and index == 0x700B:
                return 14.0
            if m == 7 and index == 0x7019:
                return inputs["opened"]
            return 0
        err = io.StringIO()
        with patch("socket.socket") as factory, patch.object(grip, "read_parameter", parameters), \
             patch.object(sys.stdin, "isatty", return_value=True), redirect_stderr(err), \
             patch("builtins.input", side_effect=AssertionError("unexpected motion prompt")):
            self.assertEqual(grip.main(args), 2)
        self.assertIn("timeout is disabled", err.getvalue())
        factory.return_value.__enter__.return_value.send.assert_not_called()

    def test_actuation_frames_only_address_7_and_have_zero_gains(self):
        bus = grip.J7Drive(Mock())
        with patch.object(bus, "exchange", return_value={"mode": 0}) as send:
            bus.effort(-0.03999)
            bus.enable()
            bus.disable()
        self.assertEqual([call.args[0] >> 24 for call in send.call_args_list], [1, 3, 4])
        self.assertTrue(all(call.args[0] & 255 == 7 for call in send.call_args_list))
        cid, payload = send.call_args_list[0].args
        self.assertEqual(struct.unpack(">HHHH", payload), (32767, 32767, 0, 0))
        encoded = (((cid >> 8) & 65535) - 32767) * grip.TAU_LSB
        self.assertTrue(-0.03999 <= encoded < 0)
        with self.assertRaises(ValueError):
            bus.exchange(0x01000006, bytes(8))

    def test_disable_ack_required(self):
        bus = grip.J7Drive(Mock())
        bus.possibly_enabled = True
        with patch.object(bus, "exchange", return_value={"mode": 2}), self.assertRaises(grip.FeedbackFault):
            bus.disable()
        self.assertTrue(bus.possibly_enabled)

    def test_stale_frame_cannot_suppress_reset_or_confirm_disable(self):
        sock = Mock()
        bus = grip.J7Drive(sock)
        bus.possibly_enabled = True
        with patch.object(grip, "begin", side_effect=grip.FeedbackFault("late frame")), \
             self.assertRaisesRegex(grip.FeedbackFault, "disable unconfirmed"):
            bus.disable()
        self.assertTrue(bus.possibly_enabled)
        sock.send.assert_called_once_with(grip.FRAME.pack(
            grip.CAN_EFF_FLAG | (4 << 24) | (grip.HOST << 8) | 7, 8, bytes(8)))

    def test_invalid_torque_never_reaches_transport(self):
        bus = grip.J7Drive(Mock())
        for torque in (math.nan, math.inf, -1, 1):
            with self.assertRaises(grip.FeedbackFault):
                bus.effort(torque)
        bus.sock.send.assert_not_called()

    def test_calibration_required_and_low_effort_enforced(self):
        for name, value in (("effort", math.nan), ("speed", 1), ("effort", 1), ("speed", 0.0001),
                            ("trip_effort", 0.001), ("release_tol", 0.3), ("yield_rad", 0)):
            a = calibration()
            setattr(a, name, value)
            with self.assertRaises(ValueError):
                a.validate()
        for args in (["--hardware"], ["--hardware", "--max-loss-ms", "30"],
                     ["--inspect", "--hardware"], ["--sim-breakaway", "0", "--hardware"]):
            with patch("socket.socket", side_effect=AssertionError("hardware accessed")), \
                 self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                grip.main(args)


if __name__ == "__main__":
    unittest.main()
