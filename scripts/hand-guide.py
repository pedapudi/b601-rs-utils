#!/usr/bin/env python3
"""Gravity-compensated hand guiding. Default: simulate a push followed by release."""
import argparse
import fcntl
import importlib.util
import math
import os
import select
import socket
import struct
import sys
import termios
import time
from collections import deque
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import b601_kin as kin
from b601_can import (
    DT,
    FRAME,
    LIM,
    RATE,
    Abort,
    Bus,
    FeedbackFault,
    parse_frame,
    read_parameter,
    unexpected_traffic,
)
from b601_gravity import FF_SCALE, gravity_torques, measured_gravity_torques
from b601_motion import disable_confirmed, record_status

DEADMAN_KEYS = {"gamepad-a": 0x130, "space": 57}  # Linux BTN_SOUTH / KEY_SPACE
REST_LIMIT = math.radians(4)
GUIDE_SECONDS = 15
RAMP_TICKS = round(RATE)
REJOIN_TICKS = round(3 * RATE)
QUIET_TICKS = round(RATE)
GUIDE_SPEED = 0.5  # rad/s, instantaneous limit for guiding and stationary checks
QUIET_SPEED = 0.08  # rad/s, corroborated by both displacement and mean velocity
YAW = 4  # J5, zero-based. Only the other five joints become compliant.


class Stationary:
    """Check one second of encoder motion against noisy drive speed reports."""
    def __init__(self):
        self.positions = deque(maxlen=QUIET_TICKS + 1)
        self.velocities = deque(maxlen=QUIET_TICKS + 1)
        self.times = deque(maxlen=QUIET_TICKS + 1)

    def update(self, q, velocities, permitted=True, *, sampled_at):
        if (not permitted or len(q) != 6 or len(velocities) != 6
                or not all(math.isfinite(x) for x in (*q, *velocities, sampled_at))
                or max(map(abs, velocities)) > GUIDE_SPEED):
            self.positions.clear()
            self.velocities.clear()
            self.times.clear()
            return False
        if self.times:
            dt = sampled_at - self.times[-1]
            # Two rounded angles can differ by one additional encoder increment.
            if not 0 < dt <= 4 * DT or any(
                    abs(a - b) > QUIET_SPEED * dt + limit["p"] / 32767
                    for a, b, limit in zip(q, self.positions[-1], LIM)):
                self.positions.clear()
                self.velocities.clear()
                self.times.clear()
        self.positions.append(tuple(q))
        self.velocities.append(tuple(velocities))
        self.times.append(sampled_at)
        if len(self.times) <= QUIET_TICKS or self.times[-1] - self.times[0] < 1 - DT:
            return False
        # Individual type 2 speeds can exceed 0.2 rad/s even with disabled drives.
        # Reject sustained velocity as well as slow drift across the whole window.
        return (all(max(axis) - min(axis) < math.radians(0.25) for axis in zip(*self.positions))
                and all(abs(math.fsum(axis)) <= QUIET_SPEED * len(axis) for axis in zip(*self.velocities)))


def announce(terminal, message):
    try:
        os.write(terminal, (message + "\n").encode())
    except BlockingIOError:
        pass  # A full terminal output queue must not suspend the control loop.


def return_line(terminal):
    # Linux canonical tty lines are capped at 4096 bytes, including the newline.
    try:
        line = os.read(terminal, 4096)
    except BlockingIOError:
        return None
    if not line:
        raise FeedbackFault("operator terminal disconnected")
    return line.rstrip(b"\r\n")


def load_trace():
    spec = importlib.util.spec_from_file_location("trace_circle", Path(__file__).with_name("trace-circle.py"))
    trace = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(trace)
    return trace


def guidance_bounds(q, velocity, ready):
    """Small local demonstration envelope, with clearance above the folded links."""
    if any(not math.isfinite(v) for v in [*q, *velocity]):
        raise FeedbackFault("non-finite guide feedback")
    if max(map(abs, velocity)) > GUIDE_SPEED:
        return "speed exceeded 0.5 rad/s"
    for i, (angle, center, (lo, hi)) in enumerate(zip(q, ready, kin.LIMITS)):
        if abs(angle - center) > math.radians(8) or not lo + 0.05 < angle < hi - 0.05:
            return f"J{i + 1} at guide boundary"
    if kin.tip(q)[2] < kin.tip([0.0] * 6)[2] + 0.02:
        return "tip approached folded height"
    return None


def support_bias(ready, positions, gains):
    """Transfer the stationary holding effort when the position spring goes away.

    Keep the correction within one stock calibration adjustment in either
    direction. In particular, never transfer J1, J5 or J6 stiction to the guide.
    """
    mean = [math.fsum(axis) / len(positions) for axis in zip(*positions)]
    residual = [k * (goal - actual) for k, goal, actual in zip(gains, ready, mean)]
    limits = [abs((1 - scale) * g) for scale, g in zip(FF_SCALE, kin.gravity(mean))]
    limits[YAW] = 0.0  # Its position spring stays active even if gravity calibration changes.
    return [max(-limit, min(limit, value)) for value, limit in zip(residual, limits)]


class GuideBus(Bus):
    def read_param(self, m, index, kind):
        return read_parameter(self.s, m, index, kind, exclusive=True)

    @staticmethod
    def decode(m, ident, data):
        st = Bus.decode(m, ident, data)
        raw_v = struct.unpack_from(">H", data, 2)[0]
        st["vel"] = (raw_v - 32767) / 32767 * LIM[m - 1]["v"]
        return st


def key_bit(device, request, key):
    # Poll only a capability/status bitmap. Never read or retain input events.
    bits = bytearray(96)
    fcntl.ioctl(device, request, bits, True)
    return bool(bits[key // 8] & (1 << (key % 8)))


def held(device, key):
    return key_bit(device, 0x80604518, key)  # EVIOCGKEY(96)


def short_lift(trace, rest):
    args = SimpleNamespace(plane="front", forward=0.05, rise=0.05, diameter=0.10,
                           move_s=5.0, circle_s=DT, to_start_only=True)
    path, info = trace.plan(rest, args)
    problems, *_ = trace.check(path, rest, info, args)
    if problems:
        raise Abort(problems[0])
    return path


def read_rest(read):
    """One set of physical checks shared by inspection and the fresh lift preflight."""
    angles = [read(m, 0x7019, "f32") for m in range(1, 8)]
    modes = [read(m, 0x7005, "u8") for m in range(1, 7)]
    currents = [read(m, 0x701A, "f32") for m in range(1, 8)]
    if not all(math.isfinite(x) for x in angles + currents):
        raise FeedbackFault("invalid position or filtered current")
    issues = []
    if any(abs(q) > REST_LIMIT for q in angles[:6]):
        issues.append("J1–J6 outside the folded range")
    if any(modes):
        issues.append("J1–J6 must be in MIT mode")
    if abs(angles[6]) > 0.15:
        issues.append("stock gripper outside the closed range")
    if any(currents):
        issues.append("unexpected motor current at folded rest")
    return angles[:6], {
        "degrees": [round(math.degrees(q), 4) for q in angles],
        "run_mode_J1_J6": modes, "filtered_current_A": currents,
        "drive_enable": "unknown", "issues": issues,
    }


def preflight(bus, *, display=False):
    rest, status = read_rest(bus.read_param)
    if display:
        print("Startup inspection (J1–J7)", status)
    if status["issues"]:
        raise Abort(", ".join(status["issues"]))
    return rest


def require_free_can(iface="can0"):
    tables = list(Path("/proc/net/can").glob("rcvlist_*"))
    if not tables:
        raise Abort("cannot check CAN receivers")
    for table in tables:
        listing = table.read_text()
        if f"({iface}: no entry)" not in listing or "(any: no entry)" not in listing:
            raise Abort(f"another CAN receiver is active or {iface} is unavailable")


def inspect_arm(hardware):
    if not hardware:
        _, status = read_rest(lambda *_: 0)
        status["drive_enable"] = "simulated disabled"
        return status
    try:
        require_free_can()
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
            sock.bind(("can0",))
            # Listen through one control period before sending even parameter reads.
            if select.select([sock], [], [], DT)[0]:
                raise unexpected_traffic(parse_frame(sock.recv(FRAME.size)))
            _, status = read_rest(partial(read_parameter, sock, exclusive=True, tries=1))
            return status
    except (Abort, OSError) as exc:
        return {"drive_enable": "unknown", "issues": [str(exc)]}


def remote_session(link, hardware):
    policy = ("Hands OFF. Lift authorizes automatic return on link loss. Keep the entire path clear."
              if link.return_on_loss else "Link loss requests hold. Reconnect to check status and request return.")
    snapshot = None
    while not link.lost:
        if snapshot is None:
            snapshot = inspect_arm(hardware)
            state = "diagnostic" if snapshot["issues"] else "idle"
            if state == "diagnostic":
                link.message = "Lift blocked. Keep clear. Use status to recheck or quit to close."
            else:
                arm = ("Physical arm within folded limits. Typing lift confirms you verified locally "
                       "that drives are disabled and the gripper is empty."
                       if hardware else "Simulated arm.")
                link.message = f"{arm} J5 holds wrist yaw during guidance. {policy} Use status to refresh or quit to close."
        command = link.poll(state, {}, snapshot=snapshot)
        if command == "status":
            snapshot = None
        elif command == "lift" and state == "idle" and not link.lost:
            link.lift_requested = True
            break
        elif command in ("return", "quit"):
            return "Ended before lift. No motion commands."
        elif command:
            link.message = "Lift requires idle. Use status to recheck or quit to close."
        time.sleep(DT)
    else:
        return "Disconnected before lift. No motion commands."

    trace = load_trace()
    if hardware:
        require_free_can()
        bus = GuideBus("can0", trace.IDS, trace.KP, trace.KD)
    else:
        spec = importlib.util.spec_from_file_location("sim", Path(__file__).with_name("sim-trace-circle.py"))
        sim = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(sim)

        class DemoBus(sim.FakeBus):
            decode = staticmethod(GuideBus.decode)

            def read_param(self, *_):
                return 0

            def mit_all(self, *args):
                self.p.step(DT)
                return super().mit_all(*args)

        bus = DemoBus(sim.Plant([0.] * 6))
    try:
        run_hardware(bus, None, None, None, trace, link=link)
        time.sleep(0.25)
        status = bus.mit_all([0.0] * 6, 0.0, [0.0] * 6)
        if any(s["mode"] != 0 or abs(s["pos"]) > REST_LIMIT for s in status.values()):
            raise FeedbackFault("disabled folded state not confirmed")
        if any(bus.read_param(m, 0x701A, "f32") != 0 for m in range(1, 8)):
            raise FeedbackFault("unexpected current after release")
        return "Folded. J1–J6 disabled, J1–J7 filtered currents zero."
    finally:
        bus.close()


def rejoin_point(origin, ready, index, trace):
    s = trace.ease(index / REJOIN_TICKS)
    target = [a + (b - a) * s for a, b in zip(origin, ready)]
    # Keep the checked path and executed path identical. Using measured J5 as
    # the first target here would unload the wrist just as return begins.
    target[YAW] = ready[YAW]
    return target, s


def check_rejoin(origin, ready, trace, hold, state):
    """Check every rejoin sample while continuing the measured holding loop."""
    for k in range(1, REJOIN_TICKS + 1):
        q, _ = rejoin_point(origin, ready, k, trace)
        reason = guidance_bounds(q, [0.0] * 6, ready)
        if reason:
            return reason
        if k % 5 == 0:  # Spread FK work across ticks to preserve the 10 ms exchange.
            hold()
            measured, velocity, _ = state()
            if (guidance_bounds(measured, velocity, ready)
                    or max(abs(a-b) for a, b in zip(measured, origin)) >= math.radians(0.25)):
                return "motion during return check"
    return None


def ssh_guide(link, tick, state, ready, quiet, trace):
    """One remote guide interval. Loss of permission always ends guiding."""
    capture = ready
    spring = 1.0
    transfer = 0.0
    phase = "settling" if quiet else "holding"
    if not quiet:
        link.message = "Ready position did not settle. Guiding unavailable."
    stationary = Stationary()
    auto = False
    used = False
    peak = 0.0
    zero_ticks = 0
    settled = False
    while True:
        if phase == "settling" and settled:
            phase = "ready"
        command = tick(capture, spring, 1, 1, transfer, phase)
        q, v, sampled = state()
        settled = stationary.update(q, v, sampled_at=sampled)
        if link.lost and link.return_on_loss:
            auto = True
        if command == "guide on":
            if phase != "ready" or link.lost or not settled or guidance_bounds(q, v, ready):
                link.message = "Guide unavailable. Wait for a stationary ready pose."
                continue
            used = True
            reference = list(q)
            start = time.monotonic()
            # Hands-off commissioning limits unrestrained exposure to one second
            # after the one-second fade. Normal guiding uses its own 15 s cap.
            duration = 2.0 if link.return_on_loss else GUIDE_SECONDS
            reason = "guide time limit"
            while time.monotonic() - start < duration:
                q, v, _ = state()
                drift = max(abs(a - b) for a, b in zip(q, reference))
                peak = max(peak, math.degrees(drift))
                boundary = guidance_bounds(q, v, ready)
                if link.lost or boundary or (link.return_on_loss and drift > math.radians(1)):
                    reason = boundary or ("link lost" if link.lost else "hands-off drift limit")
                    break
                # Smooth transfer from the fixed reference used for the lift.
                # At zero stiffness track measured position for step-error checks.
                transfer = trace.ease((time.monotonic() - start) / 1.0)
                spring = 1.0 - transfer
                target = q if spring == 0 else ready
                zero_ticks += int(spring == 0)
                command = tick(target, spring, 1, 1, transfer,
                               "guiding" if spring == 0 else "softening")
                if command == "guide off":
                    reason = "guide off"
                    break
                if command:
                    link.message = "Use guide off before return."
            capture = state()[0]
            link.history.append(f"{reason}, J5 held, five-axis zero stiffness ticks {zero_ticks}")
            # The operator may reconnect after capture has already completed.
            # The phase in the prompt is live, this message explains the event.
            link.message = f"Guiding ended ({reason})."
            # Preserve the previous torque on an early OFF. Blend any remaining
            # spring target into the captured pose as stiffness comes back.
            for i in range(1, RAMP_TICKS + 1):
                s = trace.ease(i / RAMP_TICKS)
                target = [a + (b - a) * s for a, b in zip(ready, capture)] if spring else capture
                tick(target, spring + s * (1 - spring), 1, 1, transfer, "capturing")
            spring = 1.0
            stationary = Stationary()
            settled = False
            phase = "holding"
            continue
        if command == "guide off" and phase == "ready":
            phase = "holding"
        if command == "return" or auto:
            if settled:
                reason = guidance_bounds(q, v, ready)
                if not reason:
                    hold = partial(tick, capture, 1, 1, 1, transfer, "checking return")
                    reason = check_rejoin(q, ready, trace, hold, state)
                if not reason:
                    link.history.append("automatic return" if auto else "operator return")
                    link.history.append(f"guide used {used}, peak guide drift {peak:.4f} deg")
                    return q, transfer
                stationary = Stationary()
                settled = False
                phase = "holding"
                link.message = f"Return blocked by {reason}. Holding."
            elif command == "return":
                link.message = "Return requires a stationary hold. Check clearance and retry."


def run_hardware(bus, button, key, terminal, trace, *, link=None):
    ids = bus.active_ids
    if link is None:
        preflight(bus, display=True)
        print("Drive communication timeouts (50 µs/count, zero retains command):",
              [bus.read_param(m, 0x7028, "u32") for m in ids])
        if held(button, key) or input("Confirm disabled drives and clear lift path by typing LIFT: ") != "LIFT":
            raise Abort("lift cancelled")
    rest = preflight(bus)
    path = short_lift(trace, rest)
    ready = next(q for phase, q, _ in path if phase == "hold")
    # Even zero-gain MIT frames replace the last command on an energized drive.
    # Require live permission before this first command as well as before enable.
    if link is not None:
        link.confirm_before_enable()
    # Check the entire group before enabling even the first joint.
    resting = bus.mit_all(rest, 0.0, [0.0] * len(ids))
    for m in ids:
        status = resting[m]
        if (status["mode"] != 0 or not status["temp"] <= 70
                or not abs(status["pos"] - rest[m - 1]) <= math.radians(1)):
            raise FeedbackFault(f"J{m} disabled rest not confirmed")
    if link is None:
        if held(button, key):
            raise Abort("release the guide control before lift")
    else:
        link.confirm_before_enable()
    st = {}
    sampled = None
    deadline = time.monotonic()
    for m in ids:
        status = bus.enable(m)
        if abs(status["pos"] - rest[m - 1]) > math.radians(1):
            raise FeedbackFault(f"J{m} enable pose disagrees with mechPos")

    def consent():
        try:
            return held(button, key)
        except OSError:
            # A disconnected controller releases consent. The terminal can still authorize return.
            return False

    def pose():
        return [st[m]["pos"] for m in ids]

    def speeds():
        return [st[m]["vel"] for m in ids]

    bias = [0.0] * 6

    def tick(target, spring, damping, ff_scale, transfer=0.0, phase="lifting", *, hold_yaw=False):
        nonlocal st, sampled, deadline
        now = time.monotonic()
        if sampled is not None and now - sampled > 4 * DT:
            raise FeedbackFault("control feedback expired")
        ff = measured_gravity_torques(getattr(bus, "last_pos", {}), ff_scale, 6,
                                     measured_at=sampled, now=now, max_age=4 * DT)
        ff = [g + transfer * b for g, b in zip(ff, bias)]
        bus.kp = [v * spring for v in trace.KP]
        bus.kd = [v * damping for v in trace.KD]
        if hold_yaw:
            # Preserve the lift endpoint and its restoring torque. Never rewrite
            # the measured pose used by the drift, velocity and return checks.
            target = list(target)
            target[YAW] = ready[YAW]
            bus.kp[YAW] = trace.KP[YAW]
        st = bus.mit_all(target, 1.0, ff)
        sampled = now
        record_status(bus, st, target, math.radians(3), measured_at=sampled)
        if any(not math.isfinite(v) or abs(v) > 0.8 for v in speeds()):
            raise FeedbackFault("invalid or excessive joint speed")
        command = link.poll(phase, st) if link else None
        deadline = max(deadline + DT, time.monotonic())
        time.sleep(max(0, deadline - time.monotonic()))
        return command

    tick(rest, 0.0, 0.0, 0.0)
    for n in range(1, RAMP_TICKS + 1):
        tick(rest, n / RAMP_TICKS, n / RAMP_TICKS, 0)
    stationary = Stationary()
    quiet = False
    for phase, q, ff in path:
        if phase == "return":
            break
        tick(q, 1, 1, ff)
        if phase == "hold":
            quiet = stationary.update(pose(), speeds(), sampled_at=sampled)
    if quiet:
        # Learn only during the unloaded ready hold, before inviting contact.
        bias = support_bias(ready, stationary.positions, trace.KP)
    guide_tick = partial(tick, hold_yaw=True)
    if link is not None:
        origin, transfer = ssh_guide(link, guide_tick, lambda: (pose(), speeds(), sampled), ready, quiet, trace)
    else:
        if quiet:
            announce(terminal, "Ready. J5 holds wrist yaw. Release then hold the guide control. Release it to capture the pose.")
        else:
            announce(terminal, "Ready pose did not settle. Skipping hand guiding.")
        wait_start = time.monotonic()
        released = False
        while quiet and time.monotonic() - wait_start < GUIDE_SECONDS:
            pressed = consent()
            if pressed and released:
                break
            released |= not pressed
            guide_tick(ready, 1, 1, 1)
        else:
            released = False
        start = time.monotonic()
        spring = 1.0
        transfer = 0.0
        while released and consent() and time.monotonic() - start < GUIDE_SECONDS:
            reason = guidance_bounds(pose(), speeds(), ready)
            if reason:
                announce(terminal, reason)
                break
            spring = max(0.0, spring - DT)
            # While fading the spring, follow the measured position so no old target pulls back.
            transfer = 1.0
            guide_tick(pose(), spring, 1, 1, transfer)
        capture = pose()
        termios.tcflush(terminal, termios.TCIFLUSH)
        announce(terminal, "Holding here. J5 retains its target. Release the control, clear hands and path, then type RETURN.")
        stationary = Stationary()
        while True:
            spring = min(1, spring + DT)
            guide_tick(capture, spring, 1, 1, transfer)
            quiet = stationary.update(pose(), speeds(), not consent(), sampled_at=sampled)
            line = return_line(terminal)
            if line is not None:
                if line == b"RETURN" and quiet and spring == 1:
                    reason = guidance_bounds(pose(), speeds(), ready)
                    if reason is None:
                        break
                    announce(terminal, f"Return blocked: {reason}. Hold retained; use independent support.")
                    continue
                announce(terminal, "Release the control and wait until stationary for a second, then type RETURN.")
    # Rejoin the validated lift endpoint before replaying its checked Cartesian descent.
    if link is None:
        origin = pose()
    if guidance_bounds(origin, speeds(), ready):
        raise Abort("outside local return envelope; operator intervention required")
    for k in range(1, REJOIN_TICKS + 1):
        q, s = rejoin_point(origin, ready, k, trace)
        if guidance_bounds(q, [0.0] * 6, ready):
            raise Abort("return path leaves local guide envelope")
        tick(q, 1, 1, 1, transfer * (1 - s), "returning")
    for phase, q, ff in path:
        if phase == "return":
            tick(q, 1, 1, ff, phase="returning")
    for k in range(RAMP_TICKS, -1, -1):
        tick(rest, k / RAMP_TICKS, k / RAMP_TICKS, 0, phase="releasing")
    # Keep observing at zero effort while the folded links settle on their supports.
    stationary = Stationary()
    for _ in range(3 * QUIET_TICKS):
        tick(rest, 0, 0, 0, phase="releasing")
        if stationary.update(pose(), speeds(), max(map(abs, pose())) <= REST_LIMIT, sampled_at=sampled):
            break
    else:
        raise FeedbackFault("stationary folded rest not confirmed before disable")
    disable_confirmed(bus)


def simulate():
    trace = load_trace()
    path = short_lift(trace, [0.0] * 6)
    q = list(next(q for phase, q, _ in path if phase == "hold"))
    ready = list(q)
    v = [0.0] * 6
    # Illustrative diagonal inertia; the gravity load is evaluated separately from the command.
    inertia = [0.8, 1.0, 0.6, 0.18, 0.14, 0.12]
    peak = 0.0
    for k in range(400):
        t = k * DT
        pos = dict(enumerate(q, 1))
        ff = measured_gravity_torques(pos, 1, 6, measured_at=t, now=t, max_age=DT)
        load = gravity_torques(q)
        for i in range(6):
            push = 1.0 if i == 2 and t < 0.5 else 0.0
            spring = trace.KP[i] * (ready[i] - q[i]) if i == YAW else 0.0
            v[i] += DT * (ff[i] - load[i] + push + spring - trace.KD[i] * v[i]) / inertia[i]
            q[i] += DT * v[i]
        peak = max(peak, abs(v[2]))
        reason = guidance_bounds(q, v, ready)
        if reason:
            raise Abort(reason)
    print(f"Offline push/release: J3 moved {math.degrees(q[2]-ready[2]):.2f} deg; "
          f"peak speed {peak:.3f} rad/s; final speed {v[2]:.6f} rad/s.")
    return q[2] - ready[2], peak, v[2]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hardware", action="store_true")
    parser.add_argument("--iface", default="can0")
    parser.add_argument("--deadman", help="local Linux evdev input device path")
    parser.add_argument("--deadman-key", choices=DEADMAN_KEYS, default="gamepad-a",
                        help="hold gamepad A (default) or keyboard Space for guide consent")
    remote = parser.add_mutually_exclusive_group()
    remote.add_argument("--ssh-control", metavar="HOST", help="reconnect over SSH or start with a read-only inspection")
    remote.add_argument("--ssh-worker", action="store_true", help=argparse.SUPPRESS)
    policy = parser.add_mutually_exclusive_group()
    policy.add_argument("--return-on-loss", action="store_true", default=None,
                        help="SSH default: hands off, keep clear for checked return on disconnect")
    policy.add_argument("--hold-on-loss", dest="return_on_loss", action="store_false",
                        help="capture and hold on disconnect until an operator requests return")
    policy.add_argument("--attach", action="store_true",
                        help="only attach to an existing controller, never start a new session")
    a = parser.parse_args(argv)
    if a.ssh_control is not None or a.ssh_worker:
        if a.deadman or a.iface != "can0":
            parser.error("SSH uses can0 and its own consent.")
        if a.ssh_worker:
            from b601_guide_link import worker
            # Older clients omit the policy to request hold. Never make an old
            # operator session authorize unexpected motion after a worker upgrade.
            return worker(a.hardware, bool(a.return_on_loss), a.attach, lambda link: remote_session(link, a.hardware))
        from b601_guide_client import run
        return run(a.ssh_control, hardware=a.hardware, return_on_loss=a.return_on_loss is not False, attach=a.attach)
    if a.attach or a.return_on_loss is not None:
        parser.error("disconnect policy and --attach require --ssh-control HOST")
    if not a.hardware:
        simulate()
        return 0
    if not a.deadman or not sys.stdin.isatty():
        parser.error("--hardware needs an interactive terminal and --deadman /dev/input/eventN")
    bus = None
    try:
        with open(a.deadman, "rb", buffering=0) as button:
            key = DEADMAN_KEYS[a.deadman_key]
            if not key_bit(button, 0x80604521, key):  # EVIOCGBIT(EV_KEY, 96)
                raise Abort(f"device does not support selected control {a.deadman_key}")
            if held(button, key):
                raise Abort("release guide control before startup")
            terminal = os.open(os.ttyname(sys.stdin.fileno()), os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
            try:
                if not termios.tcgetattr(terminal)[3] & termios.ICANON:
                    raise Abort("use a line-oriented interactive terminal")
                trace = load_trace()
                require_free_can(a.iface)
                bus = GuideBus(a.iface, trace.IDS, trace.KP, trace.KD)
                run_hardware(bus, button, key, terminal, trace)
            finally:
                os.close(terminal)
            print("Returned to rest and confirmed J1–J6 disabled.")
    except (Abort, OSError, EOFError, KeyboardInterrupt) as exc:
        print(f"Stopped: {exc or 'interrupted'}", file=sys.stderr)
        if bus and bus.enabled:
            print(f"Unconfirmed drives {bus.enabled}. Torque may persist or the arm may drop. "
                  "Support the arm using the prepared independent means.", file=sys.stderr)
        return 2
    finally:
        if bus:
            bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
