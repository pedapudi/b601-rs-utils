#!/usr/bin/env python3
"""Commission stock J7 with a captive marker and the arm disabled at folded rest.

Default is an offline simulation. --inspect only reads parameters. Motion
requires an attended cutoff, a supported marker, hands outside the jaws,
an active drive timeout and explicitly calibrated inputs. --adaptive detects
a sustained rise over an empty close together with a shaft stall. This is
evidence of an obstruction, which could also be a jam.
Stage J7 at its release angle with the setup de-energized. Measure the angle
where the jaws clear the fixture and the lowest permissible angle before
crushing it. Measure allowable shaft torque using a compliant test fixture
and an independent load gauge. Neither marker diameter nor MIT status
establishes jaw normal force. --yield-rad is the servo displacement at which
the motor torque command saturates. Calibrate compliance and speed on the
fixture. Increasing J7 opens the stock fingers.

For retention testing, support the captive marker with a catch that permits
a small observable axial displacement. Mark the contact height on the
44 mm taper (13 mm lower, 12 mm upper). Each height has a different jaw
aperture. Avoid the cap, tip and taper transitions. Apply a known axial test load by
fixture during the timed hold and compare external witness marks against
the fingers before and after. Keep hands out throughout. Record load and
displacement independently. Motor feedback cannot verify retention or slip.
An interruption attempts J7 disable. A missing reset reply leaves its state
unknown. A zero drive timeout can leave torque applied after host loss.
Only --check-timeout and --observe-timeout can set J7's volatile watchdog.
Test with empty jaws and zero commanded effort. Keep power cutoff in reach.
"""
import argparse
import csv
import json
import math
import os
import signal
import socket
import struct
import sys
import time
import uuid
from contextlib import ExitStack
from dataclasses import dataclass

from b601_can import (
    CAN_EFF_FLAG,
    DT,
    FRAME,
    HOST,
    LIM,
    Abort,
    Bus,
    FeedbackFault,
    begin,
    collect,
    parse_frame,
    read_parameter,
    s16,
)
from b601_contact import SETTINGS, Contact, empty_peak, load_empty
from b601_j7_guard import LEASE, STOP_BUDGET, guarded

J7 = 7
LIMIT = LIM[J7 - 1]
POS_LSB = LIMIT["p"] / 32767
TAU_LSB = LIMIT["t"] / 32767
# Commissioning ceilings: reserve this utility for the lowest 1% of the shaft command
# range, and no more than ~3 mm/s nominal aperture change (2 × 7.353 mm/rad).
# Neither bound is a personnel or marker force rating.
LOW_EFFORT = 0.01 * LIMIT["t"]
SLOW_SPEED = 0.2
SETTLE_S = 1.0
MAX_RUN_S = 120  # finite attended commissioning cycle, including return
FEEDBACK_DEADLINE = 4 * DT  # bound on feedback age, including scheduler jitter
TIMEOUT_TICK_MS = 0.05  # J7 CAN_TIMEOUT units, 20,000 counts per second
WATCHDOG_TICKS = round(3 * DT * 1000 / TIMEOUT_TICK_MS)  # 3 control periods


@dataclass
class Settings:
    close: float
    opened: float
    effort: float
    yield_rad: float
    speed: float
    trip_speed: float
    trip_effort: float
    release_tol: float
    hold: float
    contact_min: float | None
    contact_max: float | None

    @property
    def travel_s(self):
        return (self.opened - self.close) / self.speed

    def validate(self, *, search=False):
        if not all(math.isfinite(getattr(self, field)) for field in (*SETTINGS, "hold")):
            raise ValueError("all settings must be finite")
        if not 0 < self.close < self.opened <= 4.5 or self.opened - self.close <= 2 * self.release_tol:
            raise ValueError("use distinct calibrated angles inside stock travel (0, 4.5] rad")
        if not POS_LSB <= self.release_tol or self.opened + self.release_tol > 4.5:
            raise ValueError("release tolerance must fit the calibrated free aperture and stock travel")
        if search:
            if self.opened - self.close <= 2 * self.yield_rad + self.release_tol:
                raise ValueError("need free motion and a stop margin inside the search travel")
        elif (self.contact_min is None or self.contact_max is None or
              not self.close < self.contact_min < self.contact_max < self.opened - self.release_tol):
            raise ValueError("contact interval must exclude both travel stops and the free aperture")
        if self.effort > LOW_EFFORT or self.speed > SLOW_SPEED:
            raise ValueError(f"commissioning ceilings are {LOW_EFFORT:g} N m and {SLOW_SPEED:g} rad/s")
        if not TAU_LSB <= self.effort < self.trip_effort <= LIMIT["t"]:
            raise ValueError("require representable torque cap < measured torque trip <= J7 range")
        if not POS_LSB < self.yield_rad <= self.opened - self.close:
            raise ValueError("yield displacement must exceed one position code and fit travel")
        if not 0 < self.speed < self.trip_speed <= LIMIT["v"] or not 0 < self.hold <= 30:
            raise ValueError("require 0 < speed < measured speed trip and a hold of at most 30 seconds")
        if 2 * self.travel_s + self.hold + 3 * SETTLE_S > MAX_RUN_S:
            raise ValueError("calibrated stroke and speed exceed the attended cycle timeout")


class J7Drive:
    def __init__(self, sock):
        self.sock = sock
        self.possibly_enabled = False

    def read(self, motor, index, kind):
        return read_parameter(self.sock, motor, index, kind, tries=1, exclusive=True)

    def exchange(self, cid, data):
        if cid & 255 != J7:
            raise ValueError("writes restricted to J7")
        deadline = begin(self.sock, DT, exclusive=True)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise FeedbackFault("CAN deadline expired before J7 transmission")
        self.sock.settimeout(remaining)
        self.sock.send(FRAME.pack(CAN_EFF_FLAG | cid, 8, data))
        reply = collect(self.sock, 2, [J7], deadline, exclusive=True).get(J7)
        if reply is None:
            raise FeedbackFault("no fresh J7 status")
        return Bus.decode(J7, *reply)

    def effort(self, torque):
        if not math.isfinite(torque) or abs(torque) > LOW_EFFORT:
            raise FeedbackFault("invalid or excessive J7 command")
        # With both gains zero, only the bounded torque field acts.
        code = 32767 + math.trunc(torque / TAU_LSB)  # round toward zero at the cap
        return self.exchange((1 << 24) | (code << 8) | J7,
                             struct.pack(">HHHH", s16(0, LIMIT["p"]), s16(0, LIMIT["v"]), 0, 0))

    def enable(self):
        self.possibly_enabled = True
        return self.exchange((3 << 24) | (HOST << 8) | J7, bytes(8))

    def disable(self):
        cid = (4 << 24) | (HOST << 8) | J7
        try:
            st = self.exchange(cid, bytes(8))
        except (Abort, OSError) as exc:
            # A delayed status could block exchange before it sends the stop.
            # Send a best-effort reset without trusting an ambiguous reply.
            self.sock.settimeout(DT)
            self.sock.send(FRAME.pack(CAN_EFF_FLAG | cid, 8, bytes(8)))
            raise FeedbackFault(f"J7 disable unconfirmed after communication fault: {exc}") from exc
        if not isinstance(st, dict) or type(st.get("mode")) is not int or st["mode"] != 0:
            raise FeedbackFault("J7 disable did not report reset mode")
        self.possibly_enabled = False
        return st


def check(st, mode, a):
    if not all(math.isfinite(st[k]) for k in ("pos", "tau", "temp")):
        raise FeedbackFault("invalid J7 feedback")
    if st["mode"] != mode or st["temp"] > 70 or abs(st["tau"]) > a.trip_effort:
        raise FeedbackFault(f"J7 mode, temperature or measured torque tripped: {st}")
    if not a.close - POS_LSB <= st["pos"] <= a.opened + a.release_tol:
        raise FeedbackFault(f"J7 left the calibrated travel envelope: {st['pos']:.4f} rad")


def inspect_gripper(drive):
    """Sequential type 17 reads only. A zero-current motor can still be enabled."""
    return {
        "arm_rad": [drive.read(m, 0x7019, "f32") for m in range(1, 7)],
        "current_A": [drive.read(m, 0x701A, "f32") for m in range(1, 8)],
        "J7_rad": drive.read(J7, 0x7019, "f32"),
        "J7_run_mode": drive.read(J7, 0x7005, "u8"),
        "J7_limit_Nm": drive.read(J7, 0x700B, "f32"),
        "J7_timeout_ms": drive.read(J7, 0x7028, "u32") * TIMEOUT_TICK_MS,
        "drive_enable": "unknown",
    }


def parked(drive):
    state = inspect_gripper(drive)
    for m in range(1, 7):
        if not abs(state["arm_rad"][m-1]) <= math.radians(4) or state["current_A"][m-1] != 0:
            raise Abort(f"J{m} folded pose/zero-current check failed")
    if state["J7_run_mode"] != 0 or state["current_A"][-1] != 0:
        raise Abort("J7 must be in MIT mode with zero filtered current")
    return state


class WatchdogTrace:
    """Keep the diagnostic transactions in memory through shutdown, even on errors."""
    def __init__(self, sock):
        self.sock = sock
        self.settimeout = sock.settimeout
        self.setblocking = sock.setblocking
        self.start = time.monotonic()
        self.frames = []

    def send(self, data):
        before = time.monotonic()
        n = self.sock.send(data)
        self.frames.append((before, "tx", data))
        return n

    def recv(self, length):
        data = self.sock.recv(length)
        self.frames.append((time.monotonic(), "rx", data))
        return data

    def summary(self):
        for t, direction, data in self.frames:
            ident, _, payload = FRAME.unpack(data)
            kind = (ident >> 24) & 31
            if kind != 17:
                yield [round(1000 * (t - self.start), 3), direction, f"{ident & 0x1fffffff:08x}", payload.hex()]


def watch_reports(drive, clock, verify):
    """Timestamp unsolicited status changes without sending a probe during silence."""
    sock = drive.sock
    def reporting(on):
        cid = CAN_EFF_FLAG | (24 << 24) | (HOST << 8) | J7
        sock.settimeout(DT)
        sock.send(FRAME.pack(cid, 8, bytes([1, 2, 3, 4, 5, 6, int(on), 0])))

    def receive(wait):
        sock.settimeout(wait)
        try:
            reply = parse_frame(sock.recv(FRAME.size))
        except socket.timeout:
            return None
        if (not reply or reply[0] >> 24 not in (2, 24)
                or reply[0] & 0xffff != (J7 << 8) | HOST):
            raise FeedbackFault("unexpected traffic in J7 status stream")
        status = Bus.decode(J7, *reply)
        if status["mode"] not in (0, 2):
            raise FeedbackFault(f"unexpected J7 report: {status}")
        verify(status, status["mode"])
        return reply[0] >> 24, status

    def control_reply(wait, expected):
        # A report can arrive before a command response. Only type 2
        # acknowledges the outstanding request on this firmware.
        end = clock.monotonic() + wait
        while (left := end - clock.monotonic()) > 0:
            frame = receive(left)
            if frame is None or clock.monotonic() > end:
                break
            if frame[0] == 2:
                verify(frame[1], expected)
                return
        raise FeedbackFault("missing J7 command acknowledgment during reporting")

    # Capture late resets for diagnosis. The acceptance deadline stays at 4 DT.
    start = clock.monotonic()
    last_run = None
    count = 0
    reporting_confirmed = False
    try:
        reporting(True)
        control_reply(DT, 2)
        reporting_confirmed = True
        end = start + 10 * FEEDBACK_DEADLINE
        while (left := end - clock.monotonic()) > 0:
            frame = receive(min(left, 2 * FEEDBACK_DEADLINE))
            if frame is None:
                break
            kind, status = frame
            if kind != 24:
                raise FeedbackFault("unsolicited command response during J7 silence")
            count += 1
            elapsed = clock.monotonic() - start
            if status["mode"] == 0:
                if last_run is None:
                    raise FeedbackFault("no running report before reset")
                return last_run, elapsed, status
            last_run = elapsed
        raise FeedbackFault(f"no autonomous reset observed in {count} reports, last running at {last_run} s")
    finally:
        # Stop and reporting-off both return type 2 without an index. Never
        # overlap them, discard the first reset reply or count it as automatic.
        observation = sys.exc_info()[1]
        try:
            try:
                sock.settimeout(DT)
                sock.send(FRAME.pack(CAN_EFF_FLAG | (4 << 24) | (HOST << 8) | J7, 8, bytes(8)))
                control_reply(DT, 0)
                if reporting_confirmed:
                    drive.possibly_enabled = False
            finally:
                reporting(False)
            # The output has already been stopped. Allow time for the
            # administrative reply during the drive's reset transition.
            control_reply(FEEDBACK_DEADLINE, 0)
        except (Abort, OSError) as exc:
            stop = "unconfirmed" if drive.possibly_enabled else "confirmed"
            raise FeedbackFault(f"J7 stop {stop}, reporting cleanup failed: {exc}. "
                                f"Watchdog observation: {observation}") from exc
        if observation is not None and not drive.possibly_enabled:
            raise FeedbackFault(f"{observation}. Explicit J7 stop confirmed") from observation


def check_timeout(drive, clock=time, *, stream=False, configure=True):
    """J7 only. Observe a reset after silence before requesting explicit disable."""
    state = parked(drive)
    ms = WATCHDOG_TICKS * TIMEOUT_TICK_MS
    if state["J7_timeout_ms"] not in (0, ms):
        raise Abort("existing J7 timeout differs, leave it unchanged")
    if not configure and state["J7_timeout_ms"] == 0:
        raise Abort("watchdog is off, no enable")
    origin = state["J7_rad"]

    def verify(st, mode):
        # Compare to staged position throughout, including the reset reply.
        if (st["mode"] != mode or not st["temp"] <= 70 or not abs(st["tau"]) <= LOW_EFFORT
                or not abs(st["pos"] - origin) <= math.radians(1)):
            raise FeedbackFault(f"unexpected J7 watchdog status, expected mode {mode}: {st}")

    verify(drive.effort(0), 0)
    if state["J7_timeout_ms"] == 0:
        payload = struct.pack("<H2xI", 0x7028, WATCHDOG_TICKS)
        verify(drive.exchange((0x12 << 24) | (HOST << 8) | J7, payload), 0)
    if drive.read(J7, 0x7028, "u32") != WATCHDOG_TICKS:
        raise FeedbackFault("J7 timeout readback mismatch, enable blocked")
    evidence = {}
    try:
        verify(drive.enable(), 2)
        if stream:
            # Exercise a full watchdog interval at the normal control cadence
            # before withdrawing the command stream.
            for _ in range(round(ms / (DT * 1000))):
                verify(drive.effort(0), 2)
                clock.sleep(DT)
        start = clock.monotonic()
        verify(drive.effort(0), 2)
        if stream:
            last_run, elapsed, status = watch_reports(drive, clock, verify)
            evidence = dict(last_running_report_ms=last_run*1000)
        else:
            last = clock.monotonic()
            clock.sleep(ms / 1000 + DT / 2)
            silence = clock.monotonic() - last
            status = drive.effort(0)
            elapsed = clock.monotonic() - start
            if silence < ms / 1000:
                raise FeedbackFault("watchdog probe was early")
            evidence = dict(silence_ms=silence*1000)
    finally:
        if drive.possibly_enabled:
            previous = sys.exc_info()[1]
            try:
                verify(drive.disable(), 0)
            except (Abort, OSError) as stop:
                reason = f"{stop}. Watchdog observation: {previous or evidence}"
                # An index-matched parameter reply separates the old status
                # traffic from a new stop. Never qualify the failed trial.
                try:
                    drive.read(J7, 0x701A, "f32")
                    verify(drive.disable(), 0)
                except (Abort, OSError) as failure:
                    raise FeedbackFault(f"{reason}. J7 disable still unconfirmed: {failure}") from stop
                raise FeedbackFault(f"{reason}. Separate J7 stop confirmed reset, trial failed") from stop
    if drive.read(J7, 0x7028, "u32") != WATCHDOG_TICKS:
        raise FeedbackFault("J7 lost watchdog setting at reset")
    if status["mode"] != 0 or elapsed > FEEDBACK_DEADLINE:
        raise FeedbackFault(f"J7 reset not verified by {FEEDBACK_DEADLINE*1000:g} ms, "
                            f"{evidence}, mode {status['mode']} at {elapsed*1000:.2f} ms, "
                            "explicit disable confirmed")
    verify(status, 0)
    return dict(previous_ms=state["J7_timeout_ms"], configured_ms=ms, **evidence,
                reset_observed_by_ms=elapsed*1000, probe=status, disable_confirmed=True)


def preflight(drive, a, max_loss_ms):
    state = parked(drive)
    if not a.effort <= state["J7_limit_Nm"] <= LIMIT["t"]:
        raise Abort("J7 torque limit is incompatible with this cycle")
    # Torque-only mode has no position spring to stop a closing jaw if the host
    # dies. Require a drive timeout inside the fixture's verified loss budget.
    if not state["J7_timeout_ms"]:
        raise Abort("J7 CAN timeout is disabled, torque-only gripping blocked")
    if not (math.isfinite(max_loss_ms) and DT * 1000 < state["J7_timeout_ms"] <= max_loss_ms):
        raise Abort("J7 timeout must exceed the command period and fit the verified loss budget")
    if not abs(state["J7_rad"] - a.opened) <= a.release_tol:
        raise Abort("stage the supported fixture with J7 at its calibrated release angle")
    return min(FEEDBACK_DEADLINE, state["J7_timeout_ms"] / 1000)


def test_controller_loss(drive):
    """Stall the producer at zero effort. Only the CAN worker may stop the drive."""
    state = parked(drive)
    if state["J7_timeout_ms"] != WATCHDOG_TICKS * TIMEOUT_TICK_MS:
        raise Abort("expected configured J7 watchdog, leaving it unchanged")
    origin = state["J7_rad"]

    def verify(st, mode):
        if (st["mode"] != mode or not st["temp"] <= 70 or not abs(st["tau"]) <= LOW_EFFORT
                or not abs(st["pos"] - origin) <= math.radians(1)):
            raise FeedbackFault(f"J7 zero-effort check failed: {st}")
        return st

    with guarded(drive, 0.0) as session:
        verify(session.effort(0), 0)
        try:
            verify(session.enable(), 2)
            # Supply zero commands for one full drive interval before stalling.
            start = time.monotonic()
            for tick in range(round(STOP_BUDGET / DT) + 1):
                time.sleep(max(0, start + tick * DT - time.monotonic()))
                verify(session.effort(0), 2)
            result = session.receive("ended", FEEDBACK_DEADLINE)
        finally:
            if session.possibly_enabled:
                session.disable()
    if (result["reason"] != "expired" or result["reset"] is None
            or not LEASE * 1000 <= result["ack_ms"] <= STOP_BUDGET * 1000):
        raise FeedbackFault(f"controller-loss stop outside acceptance window: {result}")
    verify(result["reset"], 0)
    after = parked(drive)
    if after["J7_timeout_ms"] != state["J7_timeout_ms"]:
        raise FeedbackFault("J7 watchdog configuration changed")
    return dict(test="controller_loss", **result, drive_timeout_verified=False)


def cycle(drive, a, clock, notice=lambda phase: None, *, deadline=FEEDBACK_DEADLINE, record=None,
          contact=None, empty=False):
    if contact and empty:
        raise ValueError("choose empty calibration or contact search")
    a.validate(search=empty or contact is not None)
    st = drive.effort(0)
    check(st, 0, a)
    if abs(st["pos"] - a.opened) > a.release_tol:
        raise Abort("J7 reset-mode position disagrees with staged release angle")
    try:
        st = drive.enable()
        check(st, 2, a)
        if abs(st["pos"] - a.opened) > a.release_tol:
            raise FeedbackFault("J7 moved during enable")
        start = prev = clock.monotonic()
        last_pos = st["pos"]
        torque = peak = 0.0
        hold_feedback = []
        stages = (("close", a.travel_s), ("hold", a.hold), ("release", a.travel_s),
                  ("settle", SETTLE_S), ("fade", SETTLE_S))
        for phase, duration in stages:
            if phase == "hold" and empty:
                continue
            # Check the last close reply before indicating a dwell to the operator.
            if phase == "hold":
                if contact:
                    if contact.angle is None:
                        raise FeedbackFault("no confirmed contact before end of search")
                elif not a.contact_min <= st["pos"] <= a.contact_max:
                    raise FeedbackFault("J7 outside the measured marker contact interval")
            notice(phase)
            phase_start = clock.monotonic()
            phase_origin = st["pos"]
            fraction = 0
            while fraction < 1:
                clock.sleep(max(0, DT - (clock.monotonic() - prev)))
                now = clock.monotonic()
                dt = now - prev
                if not 0 < dt < deadline or now - start > MAX_RUN_S:
                    raise FeedbackFault("missed J7 feedback/control deadline")
                fraction = min(1, (now - phase_start) / duration)
                frozen = contact and contact.target is not None and phase in ("close", "hold")
                if frozen:
                    target = contact.target
                elif phase == "close":
                    target = a.opened - fraction * (a.opened - a.close)
                elif phase == "hold":
                    target = a.close
                elif phase == "release":
                    target = phase_origin + fraction * (a.opened - phase_origin)
                else:
                    target = a.opened
                desired = a.effort * max(-1, min(1, (target - last_pos) / a.yield_rad))
                if frozen:
                    desired = contact.torque
                if phase == "fade":
                    desired *= 1 - fraction
                # Limit buildup to full command over at least half a second.
                step = 2 * a.effort * dt
                torque += max(-step, min(step, desired - torque))
                pushing_closed_stop = last_pos <= a.close and torque < 0
                pushing_open_stop = last_pos >= a.opened and torque > 0
                if pushing_closed_stop or pushing_open_stop:
                    torque = 0.0
                if phase == "fade" and fraction == 1:
                    torque = 0.0
                st = drive.effort(torque)
                if record is not None:
                    record.append((now, phase, target, torque, st["pos"], st["tau"], st["mode"],
                                   st["temp"], clock.monotonic()))
                check(st, 2, a)
                # Encoder differences include at most one code of quantization error.
                if abs(st["pos"] - last_pos) > a.trip_speed * dt + POS_LSB:
                    raise FeedbackFault("measured J7 speed exceeded the trip threshold")
                if phase == "close" and empty and (abs(torque) >= a.effort or abs(st["tau"]) >= a.effort):
                    raise FeedbackFault("empty close saturated, check friction or obstruction")
                if phase == "close" and contact and contact.close(now, target, torque, st["pos"], st["tau"]):
                    fraction = 1
                if phase == "hold":
                    if contact:
                        contact.hold(st["pos"], st["tau"])
                    elif not a.contact_min <= st["pos"] <= a.contact_max:
                        raise FeedbackFault("J7 outside the measured marker contact interval")
                    hold_feedback.append((st["pos"], st["tau"]))
                if phase in ("settle", "fade") and fraction == 1 and abs(st["pos"] - a.opened) > a.release_tol:
                    raise FeedbackFault("release angle not reached, check captive fixture")
                peak = max(peak, abs(st["tau"]))
                last_pos, prev = st["pos"], now
    finally:
        if drive.possibly_enabled:
            disable_start = clock.monotonic()
            reset = drive.disable()
            disable_reply = clock.monotonic()
        else:
            reset = None
    # Reaching this point excludes fault cleanup, even when its disable succeeded.
    if (not isinstance(reset, dict) or type(reset.get("mode")) is not int
            or any(type(reset.get(k)) not in (int, float) for k in ("pos", "tau", "temp"))):
        raise FeedbackFault("missing or malformed J7 reset status")
    check(reset, 0, a)
    if abs(reset["pos"] - a.opened) > a.release_tol:
        raise FeedbackFault("J7 reset position outside release tolerance")
    if record is not None:
        record.append((disable_start, "disabled", a.opened, 0.0, reset["pos"], reset["tau"],
                       reset["mode"], reset["temp"], disable_reply))
    return hold_feedback, peak


class SimDrive:
    """Illustrative viscous shaft, dry friction and unilateral jaw contact."""
    def __init__(self, a, breakaway=0.0):
        if not math.isfinite(breakaway) or breakaway < 0:
            raise ValueError("simulated breakaway must be finite and non-negative")
        self.breakaway = breakaway
        self.pos = a.opened
        self.contact = ((a.contact_min + a.contact_max) / 2 if a.contact_min is not None
                        else a.close)
        self.possibly_enabled = False

    def effort(self, torque):
        net = math.copysign(max(0.0, abs(torque) - self.breakaway), torque)
        self.pos = max(self.contact, self.pos + DT * net / 0.12)
        return {"pos": self.pos, "tau": torque, "temp": 20, "mode": 2 if self.possibly_enabled else 0}

    def enable(self):
        self.possibly_enabled = True
        return self.effort(0)

    def disable(self):
        self.possibly_enabled = False
        return self.effort(0.0)


class SimClock:
    def __init__(self):
        self.t = 0.0

    def monotonic(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


def interrupted(signum, _frame):
    raise Abort(f"operator process received signal {signum}")


def run_cycle(drive, a, clock, *, hardware, record_path, max_loss_ms=None, contact=None, empty=False):
    """Keep terminal and disk writes out of the feedback path."""
    with ExitStack() as stack:
        def notice(phase):
            pass
        deadline = FEEDBACK_DEADLINE
        if record_path:
            run_id = str(uuid.uuid4())
            print(f"run_id={run_id}", flush=True)
        if hardware:
            setup = "empty fixture, jaws clear" if empty else "captive marker supported"
            print(f"Confirm drives independently disabled, arm folded, {setup}, "
                  "calibrated limits and tested timeout, hands clear, cutoff attended.")
            action = "empty close" if empty else "close, timed hold"
            if input(f"Type GRIP J7 for zero-effort timeout test then {action}, release and disable: ") != "GRIP J7":
                raise Abort("cancelled")
            tty = os.open(os.ttyname(sys.stdin.fileno()), os.O_WRONLY | os.O_NONBLOCK | os.O_NOCTTY)
            stack.callback(os.close, tty)
            for sig in (signal.SIGHUP, signal.SIGTERM):
                stack.callback(signal.signal, sig, signal.signal(sig, interrupted))

            def notice(phase):
                try:
                    os.write(tty, f"J7 {phase}\n".encode())
                except BlockingIOError:
                    pass

            preflight(drive, a, max_loss_ms)
            result = check_timeout(drive, clock, configure=False)
            if result["reset_observed_by_ms"] > max_loss_ms:
                raise Abort("observed reset exceeded the fixture loss budget")
            deadline = preflight(drive, a, max_loss_ms)
            drive = stack.enter_context(guarded(drive, a.effort))
        writer = None
        if record_path:
            writer = csv.writer(stack.enter_context(open(record_path, "x", newline="")))
        samples = []
        try:
            result = cycle(drive, a, clock, notice, deadline=deadline, record=samples if writer or empty else None,
                           contact=contact, empty=empty)
            if empty:
                print(f"Empty approach peak closing effort {empty_peak(samples, a):.5f} N m")
            return result
        finally:
            if writer is not None:
                extra = []
                if empty:
                    extra = ["grip_mode", *("setup_" + key for key in SETTINGS)]
                if contact:
                    extra = ["grip_mode", "free_peak_Nm", "torque_margin_Nm", "hold_drift_rad", "contact_rad"]
                writer.writerow(["source", "monotonic_s", "phase", "target_rad", "requested_Nm",
                                 "measured_rad", "reported_Nm", "drive_mode", "temperature_C",
                                 "reply_monotonic_s", "run_id", *extra])
                source = "hardware" if hardware else "simulation"
                final_close = max((i for i, row in enumerate(samples) if row[1] == "close"), default=-1)
                for i, row in enumerate(samples):
                    values = []
                    if empty:
                        values = ["empty", *(getattr(a, key) for key in SETTINGS)]
                    if contact:
                        values = ["adaptive", contact.free_peak, contact.margin, contact.drift,
                                  contact.angle if i >= final_close else None]
                    writer.writerow((source, *row, run_id, *values))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--hardware", action="store_true")
    mode.add_argument("--inspect", action="store_true", help="read-only parameter snapshot, no enable")
    mode.add_argument("--check-timeout", action="store_true",
                      help="attended empty J7 only, set volatile 30 ms watchdog if off and test at zero effort")
    mode.add_argument("--observe-timeout", action="store_true",
                      help="like --check-timeout using temporary J7 periodic reports during host silence")
    mode.add_argument("--test-controller-loss", action="store_true",
                      help="attended empty J7 at zero effort, exercise the separate CAN worker stop")
    mode.add_argument("--sim-breakaway", type=float, help="offline dry friction in N m")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--empty-close", action="store_true", help="record unobstructed approach and release")
    action.add_argument("--adaptive", action="store_true", help="seek load and shaft stall without a marker angle")
    parser.add_argument("--empty-record", action="append", default=[], help="matching empty CSV, repeat for each run")
    parser.add_argument("--torque-margin", type=float, help="measured excess above free closing effort, N m")
    parser.add_argument("--hold-drift", type=float, help="allowed hold displacement from detected position, rad")
    parser.add_argument("--sim-contact", type=float, help="simulated obstacle position, rad, 0 for missing")
    parser.add_argument("--max-loss-ms", type=float, help="verified maximum time to reset after host loss")
    parser.add_argument("--record", help="new cycle CSV, written after attempted disable")
    parser.add_argument("--iface", default="can0")
    for dest, desc in (("close", "minimum permissible J7 angle in rad"),
                       ("opened", "calibrated release angle in rad"),
                       ("effort", "calibrated motor torque command cap in N m"),
                       ("yield-rad", "angular deflection at torque saturation"),
                       ("speed", "reference travel speed in rad/s"),
                       ("trip-speed", "measured shaft speed trip in rad/s"),
                       ("trip-effort", "measured motor torque trip in N m"),
                       ("release-tol", "calibrated free-aperture tolerance around opened, in rad"),
                       ("contact-min", "lowest acceptable shaft angle at the marked grip height, in rad"),
                       ("contact-max", "highest acceptable shaft angle at the marked grip height, in rad")):
        parser.add_argument("--" + dest, type=float, help=desc)
    parser.add_argument("--hold", type=float, default=5, help="timed hold in seconds (maximum 30)")
    args = parser.parse_args(argv)
    if args.check_timeout or args.observe_timeout or args.test_controller_loss:
        if any(value != parser.get_default(name) for name, value in vars(args).items()
               if name not in ("iface", "check_timeout", "observe_timeout", "test_controller_loss")):
            parser.error("timeout check is a separate empty-jaw operation")
        try:
            if not sys.stdin.isatty():
                raise Abort("use an attended terminal")
            print("Supported folded arm, empty jaws, drives disabled, clear and cutoff attended.")
            action = "controller loss" if args.test_controller_loss else "volatile drive timeout"
            if input(f"Type WATCH J7 for a {action} check with zero effort: ") != "WATCH J7":
                raise Abort("cancelled")
            with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
                sock.bind((args.iface,))
                with ExitStack() as stack:
                    for sig in (signal.SIGHUP, signal.SIGTERM):
                        stack.callback(signal.signal, sig, signal.signal(sig, interrupted))
                    if args.test_controller_loss:
                        result = test_controller_loss(J7Drive(sock))
                    else:
                        trace = WatchdogTrace(sock)
                        try:
                            result = check_timeout(J7Drive(trace), stream=args.observe_timeout)
                        finally:
                            print(json.dumps({"watchdog_ms_direction_id_data": list(trace.summary())}), file=sys.stderr)
                    print(json.dumps(result, allow_nan=False))
            return 0
        except (Abort, OSError, KeyboardInterrupt, EOFError) as exc:
            print(f"Timeout check stopped: {exc or 'interrupted'}. Verify state at cutoff.", file=sys.stderr)
            return 2
    search = args.adaptive or args.empty_close
    if args.inspect and (args.record or search):
        parser.error("inspection prints JSON only")
    if not args.adaptive and (args.empty_record or args.torque_margin is not None
                              or args.hold_drift is not None or args.sim_contact is not None):
        parser.error("contact search options require --adaptive")
    if args.sim_contact is not None and (args.hardware or not 0 <= args.sim_contact <= 4.5):
        parser.error("--sim-contact requires offline mode and a position from 0 to 4.5 rad")
    if search and (args.contact_min is not None or args.contact_max is not None):
        parser.error("empty and adaptive runs do not take expected contact angles")
    if args.empty_close and not args.record:
        parser.error("--empty-close requires --record")
    if args.hardware and args.adaptive and (args.torque_margin is None or args.hold_drift is None
                                           or len(args.empty_record) < 2):
        parser.error("adaptive hardware needs repeated empty records, --torque-margin and --hold-drift")
    if args.hardware and (args.max_loss_ms is None or not math.isfinite(args.max_loss_ms)
                          or args.max_loss_ms <= DT * 1000):
        parser.error("hardware needs a verified --max-loss-ms above the command period")
    names = ("close", "opened", "effort", "yield_rad", "speed", "trip_speed", "trip_effort",
             "release_tol", "contact_min", "contact_max")
    sim_values = (0.6, 1.0, 0.04, 0.02, 0.08, 0.5, 0.08, 0.005, 0.79, 0.81)
    if args.hardware and any(getattr(args, name) is None for name in (SETTINGS if search else names)):
        parser.error("hardware needs all calibrated angles, effort, compliance and speed settings")
    values = {name: getattr(args, name) if getattr(args, name) is not None else default
              for name, default in zip(names, sim_values)}
    if search:
        values["contact_min"] = values["contact_max"] = None
    a = Settings(**values, hold=args.hold)
    try:
        a.validate(search=search)
        contact = None
        if args.adaptive:
            if args.empty_record:
                free_peak = load_empty(args.empty_record, a, "hardware" if args.hardware else "simulation")
            else:
                # This branch is unreachable for hardware. Use the same plant
                # without an obstacle and measure a complete empty stroke.
                free = []
                cycle(SimDrive(a, args.sim_breakaway or 0), a, SimClock(), empty=True, record=free)
                free_peak = empty_peak(free, a)
            margin = args.torque_margin if args.torque_margin is not None else 0.002
            drift = args.hold_drift if args.hold_drift is not None else a.yield_rad / 4
            contact = Contact(a, free_peak, margin, drift)
        if args.hardware or args.inspect:
            if args.hardware and not sys.stdin.isatty():
                raise Abort("use an attended terminal")
            with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
                sock.bind((args.iface,))
                drive = J7Drive(sock)
                if args.inspect:
                    print(json.dumps(inspect_gripper(drive), allow_nan=False))
                    return 0
                preflight(drive, a, args.max_loss_ms)
                feedback, peak = run_cycle(drive, a, time, hardware=True, record_path=args.record,
                                           max_loss_ms=args.max_loss_ms, contact=contact, empty=args.empty_close)
        else:
            print("Offline illustrative contact simulation.")
            drive = SimDrive(a, args.sim_breakaway or 0)
            if args.adaptive:
                drive.contact = 0.8 if args.sim_contact is None else args.sim_contact
            feedback, peak = run_cycle(drive, a, SimClock(), hardware=False, record_path=args.record,
                                       contact=contact, empty=args.empty_close)
        if args.empty_close:
            print("Empty cycle released and J7 disabled.")
            return 0
        if contact:
            print(f"Contact candidate {contact.angle:.5f} rad, empty peak {contact.free_peak:.5f} N m. "
                  "A jam can give the same response.")
        angles, torques = zip(*feedback)
        print(f"Hold J7 angle {min(angles):.4f}..{max(angles):.4f} rad, "
              f"reported motor torque {min(torques):+.4f}..{max(torques):+.4f} N m. "
              f"Cycle peak {peak:.4f} N m. Release angle reached and J7 disabled.")
        print("Record axial witness-mark displacement and applied fixture load independently.")
        return 0
    except (Abort, OSError, ValueError, TypeError, KeyError, csv.Error, KeyboardInterrupt, EOFError) as exc:
        warning = " Confirm fixture and drive state at independent cutoff." if args.hardware else ""
        print(f"Stopped: {exc or 'interrupted'}.{warning}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
