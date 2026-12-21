#!/usr/bin/env python3
"""Gently move selected B601-RS joints to target angles, or release (disable) them.

  move-joints.py move 1=0 4=0 5=0 6=0      # joint=angle_deg (relative to the stored zero)
  move-joints.py move --dry-run 1=0         # print the plan and frames, send nothing
  move-joints.py release 1 4 5 6            # disable (torque off) those joints
  move-joints.py release --dry-run 1 4     # print stop frames, send nothing

RobStride private protocol, MIT mode (type 1), host 0xFD, same scaling and gains as
Seeed's reBotArm_control_py. Per joint, one at a time:
  1. read run_mode (must already be 0 = MIT; never written), limit_torque, mechPos
  2. send a zero-gain MIT command at the current position, enable (type 3), check the
     motor's reported position matches mechPos and no fault bits are set
  3. ramp kp/kd from 0 to Seeed's values over 0.5 s while holding the current position
  4. move the setpoint to the target with a cosine profile (>= 1 s)
  5. hold; the joint is left enabled and holding
On a fault, missing reply, tracking error or Ctrl-C the script requests disable
for the joints it enabled. Check the result for any unconfirmed drives.
Both actions exclude J2 and J3 because they can drop when disabled.
"""
import argparse
import math
import os
import socket
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from b601_can import (Abort, CAN_EFF_FLAG, CAN_EFF_MASK, DT, FRAME, HOST, RATE,
                      begin, collect, read_parameter, s16, u16)
from b601_motion import disable_confirmed

MODEL = {1: "rs06", 2: "rs06", 3: "rs06", 4: "rs00", 5: "rs00", 6: "rs00", 7: "rs00"}
LIM = {"rs06": dict(p=4 * math.pi, v=50.0, t=36.0, kp=5000.0, kd=100.0),
       "rs00": dict(p=4 * math.pi, v=33.0, t=14.0, kp=500.0, kd=5.0)}
GAINS = {1: (50.0, 3.0), 4: (50.0, 5.0), 5: (50.0, 4.0), 6: (50.0, 4.0), 7: (50.0, 4.0)}  # Seeed kp/kd
ALLOWED = set(GAINS)


class Arm:
    def __init__(self, iface, dry):
        self.dry = dry
        self.enabled = []
        if not dry:
            self.s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self.s.bind((iface,))

    def send(self, cid, data):
        if self.dry:
            print(f"    tx {cid & CAN_EFF_MASK:08X}#{data.hex().upper()}")
            return
        timeout = DT if cid >> 24 == 1 else 0.05
        self.deadline = begin(self.s, timeout)
        self.s.send(FRAME.pack(CAN_EFF_FLAG | cid, 8, data))

    def recv(self, want_type, motor):
        return collect(self.s, want_type, [motor], self.deadline).get(motor)

    def read_param(self, motor, index, kind):
        return read_parameter(self.s, motor, index, kind)

    def status(self, motor, r, what):
        if r is None:
            raise Abort(f"J{motor}: no status reply to {what}")
        ident, data = r
        lim = LIM[MODEL[motor]]
        p, v, t, temp = struct.unpack(">HHHH", data)
        return dict(mode=(ident >> 22) & 3, pos=(p - 32767) / 32767 * lim["p"],
                    vel=(v - 32767) / 32767 * lim["v"], tau=(t - 32767) / 32767 * lim["t"], temp=temp / 10)

    def mit(self, motor, pos, kp, kd, require=True):
        lim = LIM[MODEL[motor]]
        cid = (0x01 << 24) | (s16(0.0, lim["t"]) << 8) | motor
        self.send(cid, struct.pack(">HHHH", s16(pos, lim["p"]), s16(0.0, lim["v"]),
                                   u16(kp, lim["kp"]), u16(kd, lim["kd"])))
        if self.dry:
            return dict(mode=2, pos=pos, vel=0.0, tau=0.0, temp=0.0)
        r = self.recv(0x02, motor)
        if r is None and not require:
            return None
        return self.status(motor, r, "MIT command")

    def enable(self, motor):
        self.send((0x03 << 24) | (HOST << 8) | motor, bytes(8))
        if motor not in self.enabled:
            self.enabled.append(motor)
        if self.dry:
            return dict(mode=2, pos=0.0)
        return self.status(motor, self.recv(0x02, motor), "enable")

    def disable(self, motor):
        """Send type 4 (stop). Returns the mode bits from the status reply (0 = reset), or None."""
        self.send((0x04 << 24) | (HOST << 8) | motor, bytes(8))
        if self.dry:
            return None
        r = self.recv(0x02, motor)
        return None if r is None else (r[0] >> 22) & 3


def move_steps(m, p0, target, a):
    if not math.isfinite(p0):
        raise Abort(f"J{m}: motor reported a non-finite mechPos")
    delta = target - p0
    delta_deg = math.degrees(delta)
    if abs(delta) > math.radians(a.max_move_deg):
        raise Abort(f"J{m}: move of {delta_deg:+.1f} deg exceeds --max-move-deg {a.max_move_deg}")

    # The cosine profile's peak speed is pi/2 times its average speed.
    # Round the number of samples up so discretization cannot shorten the move.
    samples = max(RATE, (abs(delta_deg) * (math.pi / 2) / a.max_speed_dps) * RATE)
    if not math.isfinite(samples):
        raise Abort(f"J{m}: move duration is too large for --max-speed-dps {a.max_speed_dps}")
    return math.ceil(samples)


def move_joint(arm, m, target, a):
    kp, kd = GAINS[m]
    dt = 1.0 / RATE
    max_err = math.radians(a.max_err_deg)
    if a.dry_run:
        p0 = 0.0
        print(f"  J{m} ({MODEL[m]}): dry run, assuming current position 0; kp {kp} kd {kd}")
    else:
        run_mode = arm.read_param(m, 0x7005, "u8")
        if run_mode != 0:
            raise Abort(f"J{m}: run_mode is {run_mode}, not 0 (MIT); not changing it")
        ltq = arm.read_param(m, 0x700B, "f32")
        p0 = arm.read_param(m, 0x7019, "f32")
        print(f"  J{m} ({MODEL[m]}): at {math.degrees(p0):+.2f} deg, target {math.degrees(target):+.2f} deg, "
              f"limit_torque {ltq:.1f} Nm, kp {kp} kd {kd}")
    motion_steps = move_steps(m, p0, target, a)

    arm.mit(m, p0, 0.0, 0.0, require=False)          # zero-gain setpoint before enabling
    st = arm.enable(m)
    if not a.dry_run and (st["mode"] != 2 or st["temp"] > 70):
        raise Abort(f"J{m}: unexpected mode or temperature on enable: {st}")
    st = arm.mit(m, p0, 0.0, 0.0)                     # still zero gain, now enabled
    if st["mode"] != 2 or st["temp"] > 70:
        raise Abort(f"J{m}: unexpected mode or temperature after enable: {st}")
    if abs(st["pos"] - p0) > math.radians(1.0):
        raise Abort(f"J{m}: motor reports {math.degrees(st['pos']):+.2f} deg but mechPos was "
                    f"{math.degrees(p0):+.2f} deg; frames disagree, not applying gains")

    def step(p_des, kpi, kdi):
        t0 = time.monotonic()
        st = arm.mit(m, p_des, kpi, kdi)
        if st["mode"] != 2 or st["temp"] > 70.0:
            raise Abort(f"J{m}: unexpected mode or temperature: {st}")
        if abs(st["pos"] - p_des) > max_err:
            raise Abort(f"J{m}: tracking error {math.degrees(st['pos'] - p_des):+.2f} deg "
                        f"(setpoint {math.degrees(p_des):+.2f})")
        if not a.dry_run:
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        return st

    n = int(0.5 * RATE)
    for i in range(1, n + 1):                          # stiffen in place
        step(p0, kp * i / n, kd * i / n)
    for i in range(1, motion_steps + 1):               # cosine-eased move
        s = (1 - math.cos(math.pi * (i / motion_steps))) / 2
        step(p0 + (target - p0) * s, kp, kd)
    for _ in range(int(0.5 * RATE)):                   # settle
        st = step(target, kp, kd)
    if a.dry_run:
        return
    final = arm.read_param(m, 0x7019, "f32")
    print(f"    -> holding; mechPos {math.degrees(final):+.3f} deg "
          f"(error {math.degrees(final - target):+.3f} deg), torque {st['tau']:+.2f} Nm, {st['temp']:.1f} C")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["move", "release"])
    ap.add_argument("joints", nargs="+", help="move: J=deg ...; release: J ...")
    ap.add_argument("-i", "--iface", default="can0")
    ap.add_argument("--dry-run", action="store_true", help="print frames instead of sending")
    ap.add_argument("--max-move-deg", type=float, default=10.0)
    ap.add_argument("--max-err-deg", type=float, default=2.0)
    ap.add_argument("--max-speed-dps", type=float, default=10.0)
    a = ap.parse_args(argv)

    for name in ("max_move_deg", "max_err_deg", "max_speed_dps"):
        value = getattr(a, name)
        if not math.isfinite(value) or value <= 0:
            ap.error(f"--{name.replace('_', '-')} must be finite and positive")

    plan = []
    for spec in a.joints:
        joint, separator, angle = spec.partition("=")
        try:
            m = int(joint)
            if a.action == "move" and separator:
                deg = float(angle)
            elif a.action == "release" and not separator:
                deg = None
            else:
                raise ValueError
        except ValueError:
            expected = "J=deg" if a.action == "move" else "J"
            ap.error(f"invalid joint specification {spec!r}; expected {expected}")
        if m not in ALLOWED:
            ap.error(f"J{m} not supported (J2/J3 are gravity-loaded and drop when disabled)")
        if deg is None:
            plan.append((m, None))
            continue
        if not math.isfinite(deg):
            ap.error(f"J{m}: target angle must be finite")
        max_pos = LIM[MODEL[m]]["p"]
        target = math.radians(deg)
        if abs(target) > max_pos:
            ap.error(f"J{m}: target angle outside the MIT position range (±{math.degrees(max_pos):g} deg)")
        if a.dry_run:
            try:
                move_steps(m, 0.0, target, a)
            except Abort as e:
                ap.error(str(e))
        plan.append((m, target))

    arm = Arm(a.iface, a.dry_run)
    if a.action == "release":
        failed = False
        for m, _ in plan:
            try:
                mode = arm.disable(m)
            except (Abort, OSError) as exc:
                failed = True
                print(f"  J{m}: disable unconfirmed: {exc}")
                continue
            if a.dry_run:
                continue
            if mode == 0:
                print(f"  J{m}: disabled, motor reports reset mode (torque off)")
            else:
                failed = True
                print(f"  J{m}: WARNING: " + ("no reply to disable" if mode is None
                                              else f"motor still reports mode {mode}"))
        return 1 if failed else 0

    try:
        for m, target in plan:
            move_joint(arm, m, target, a)
    except (Abort, KeyboardInterrupt, OSError) as e:
        msg = "interrupted" if isinstance(e, KeyboardInterrupt) else str(e)
        print(f"\nABORT: {msg}\n  disabling {', '.join(f'J{x}' for x in arm.enabled) or 'nothing'}")
        if not arm.dry:
            try:
                disable_confirmed(arm)
            except Abort as exc:
                print(f"  {exc}. Motor state unknown. Torque may persist.", file=sys.stderr)
        return 2
    if not a.dry_run:
        print(f"\ndone; {', '.join(f'J{m}' for m, _ in plan)} enabled and holding. "
              f"Release with: scripts/move-joints.py release {' '.join(str(m) for m, _ in plan)}")


if __name__ == "__main__":
    sys.exit(main())
