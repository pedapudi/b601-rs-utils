#!/usr/bin/env python3
"""Gently move selected B601-RS joints to target angles, or release (disable) them.

  move-joints.py move 1=0 4=0 5=0 6=0      # joint=angle_deg (relative to the stored zero)
  move-joints.py move --dry-run 1=0         # print the plan and frames, send nothing
  move-joints.py release 1 4 5 6            # disable (torque off) those joints

RobStride private protocol, MIT mode (type 1), host 0xFD, same scaling and gains as
Seeed's reBotArm_control_py. Per joint, one at a time:
  1. read run_mode (must already be 0 = MIT; never written), limit_torque, mechPos
  2. send a zero-gain MIT command at the current position, enable (type 3), check the
     motor's reported position matches mechPos and no fault bits are set
  3. ramp kp/kd from 0 to Seeed's values over 0.5 s while holding the current position
  4. move the setpoint to the target with a cosine profile (>= 1 s)
  5. hold; the joint is left enabled and holding
Any fault bit, missing reply, tracking error > --max-err-deg, or Ctrl-C disables
(type 4) every joint this run enabled. J2/J3 (gravity-loaded; no brakes, they drop
when disabled) are refused.
"""
import argparse
import math
import socket
import struct
import sys
import time

CAN_EFF_FLAG, CAN_ERR_FLAG, CAN_EFF_MASK = 0x80000000, 0x20000000, 0x1FFFFFFF
FRAME = struct.Struct("=IB3x8s")
HOST = 0xFD
MODEL = {1: "rs06", 2: "rs06", 3: "rs06", 4: "rs00", 5: "rs00", 6: "rs00", 7: "rs00"}
LIM = {"rs06": dict(p=4 * math.pi, v=50.0, t=36.0, kp=5000.0, kd=100.0),
       "rs00": dict(p=4 * math.pi, v=33.0, t=14.0, kp=500.0, kd=5.0)}
GAINS = {1: (50.0, 3.0), 4: (50.0, 5.0), 5: (50.0, 4.0), 6: (50.0, 4.0), 7: (50.0, 4.0)}  # Seeed kp/kd
ALLOWED = set(GAINS)
FAULTS = {16: "under-voltage", 17: "over-current", 18: "over-temperature",
          19: "encoder fault", 20: "stall/overload", 21: "uncalibrated"}
RATE = 100.0  # Hz


class Abort(Exception):
    pass


def s16(x, xmax):
    x = max(-xmax, min(xmax, x))
    return int(round(x / xmax * 32767)) + 32767


def u16(x, xmax):
    return int(round(max(0.0, min(xmax, x)) / xmax * 65535))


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
        self.s.send(FRAME.pack(CAN_EFF_FLAG | cid, 8, data))

    def recv(self, want_type, motor, timeout=0.02):
        """Next frame of comm type want_type from motor, or None. Fault reports raise."""
        deadline = time.monotonic() + timeout
        while (left := deadline - time.monotonic()) > 0:
            self.s.settimeout(left)
            try:
                rid, _, data = FRAME.unpack(self.s.recv(16))
            except socket.timeout:
                return None
            if rid & CAN_ERR_FLAG or not rid & CAN_EFF_FLAG:
                continue
            ident = rid & CAN_EFF_MASK
            if ((ident >> 8) & 0xFF) != motor:
                continue
            ctype = ident >> 24
            if ctype == 0x15:
                fault, warn = struct.unpack("<II", data)
                raise Abort(f"J{motor} fault report: fault 0x{fault:08X} warning 0x{warn:08X}")
            if ctype == want_type:
                return ident, data
        return None

    def read_param(self, motor, index, kind):
        for _ in range(3):
            self.send((0x11 << 24) | (HOST << 8) | motor, struct.pack("<H6x", index))
            r = self.recv(0x11, motor, 0.05)
            if r and struct.unpack_from("<H", r[1])[0] == index:
                if (r[0] >> 16) & 0xFF:
                    raise Abort(f"J{motor} rejected read of 0x{index:04X}")
                return struct.unpack_from("<f", r[1], 4)[0] if kind == "f32" else r[1][4]
        raise Abort(f"J{motor}: no reply reading 0x{index:04X}")

    def status(self, motor, r, what):
        if r is None:
            raise Abort(f"J{motor}: no status reply to {what}")
        ident, data = r
        bad = [name for bit, name in FAULTS.items() if ident >> bit & 1]
        if bad:
            raise Abort(f"J{motor}: fault bits after {what}: {', '.join(bad)}")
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
        self.enabled.append(motor)
        if self.dry:
            return dict(mode=2, pos=0.0)
        return self.status(motor, self.recv(0x02, motor, 0.05), "enable")

    def disable(self, motor):
        """Send type 4 (stop). Returns the mode bits from the status reply (0 = reset), or None."""
        self.send((0x04 << 24) | (HOST << 8) | motor, bytes(8))
        if self.dry:
            return None
        r = self.recv(0x02, motor, 0.05)
        return None if r is None else (r[0] >> 22) & 3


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
    if abs(target - p0) > math.radians(a.max_move_deg):
        raise Abort(f"J{m}: move of {math.degrees(target - p0):+.1f} deg exceeds --max-move-deg {a.max_move_deg}")

    arm.mit(m, p0, 0.0, 0.0, require=False)          # zero-gain setpoint before enabling
    st = arm.enable(m)
    st = arm.mit(m, p0, 0.0, 0.0)                     # still zero gain, now enabled
    if st["mode"] != 2 and not a.dry_run:
        raise Abort(f"J{m}: not in run mode after enable (mode {st['mode']})")
    if abs(st["pos"] - p0) > math.radians(1.0):
        raise Abort(f"J{m}: motor reports {math.degrees(st['pos']):+.2f} deg but mechPos was "
                    f"{math.degrees(p0):+.2f} deg; frames disagree, not applying gains")

    def step(p_des, kpi, kdi):
        t0 = time.monotonic()
        st = arm.mit(m, p_des, kpi, kdi)
        if abs(st["pos"] - p_des) > max_err:
            raise Abort(f"J{m}: tracking error {math.degrees(st['pos'] - p_des):+.2f} deg "
                        f"(setpoint {math.degrees(p_des):+.2f})")
        if not a.dry_run:
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        return st

    n = int(0.5 * RATE)
    for i in range(1, n + 1):                          # stiffen in place
        step(p0, kp * i / n, kd * i / n)
    dur = max(1.0, abs(target - p0) / math.radians(a.max_speed_dps))
    n = int(dur * RATE)
    for i in range(1, n + 1):                          # cosine-eased move
        s = (1 - math.cos(math.pi * i / n)) / 2
        step(p0 + (target - p0) * s, kp, kd)
    for _ in range(int(0.5 * RATE)):                   # settle
        st = step(target, kp, kd)
    if a.dry_run:
        return
    final = arm.read_param(m, 0x7019, "f32")
    print(f"    -> holding; mechPos {math.degrees(final):+.3f} deg "
          f"(error {math.degrees(final - target):+.3f} deg), torque {st['tau']:+.2f} Nm, {st['temp']:.1f} C")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["move", "release"])
    ap.add_argument("joints", nargs="+", help="move: J=deg ...; release: J ...")
    ap.add_argument("-i", "--iface", default="can0")
    ap.add_argument("--dry-run", action="store_true", help="print frames instead of sending (move only)")
    ap.add_argument("--max-move-deg", type=float, default=10.0)
    ap.add_argument("--max-err-deg", type=float, default=2.0)
    ap.add_argument("--max-speed-dps", type=float, default=10.0)
    a = ap.parse_args()

    if a.action == "release":
        arm = Arm(a.iface, False)
        failed = False
        for j in a.joints:
            m = int(j)
            mode = arm.disable(m)
            if mode == 0:
                print(f"  J{m}: disabled, motor reports reset mode (torque off)")
            else:
                failed = True
                print(f"  J{m}: WARNING: " + ("no reply to disable" if mode is None
                                              else f"motor still reports mode {mode}"))
        sys.exit(1 if failed else 0)

    plan = []
    for spec in a.joints:
        j, _, deg = spec.partition("=")
        m = int(j)
        if m not in ALLOWED:
            sys.exit(f"J{m} not supported (J2/J3 are gravity-loaded and drop when disabled)")
        plan.append((m, math.radians(float(deg))))
    arm = Arm(a.iface, a.dry_run)
    try:
        for m, target in plan:
            move_joint(arm, m, target, a)
    except (Abort, KeyboardInterrupt, OSError) as e:
        msg = "interrupted" if isinstance(e, KeyboardInterrupt) else str(e)
        print(f"\nABORT: {msg}\n  disabling {', '.join(f'J{x}' for x in arm.enabled) or 'nothing'}")
        for x in reversed(arm.enabled):
            arm.disable(x)
        sys.exit(2)
    if not a.dry_run:
        print(f"\ndone; {', '.join(f'J{m}' for m, _ in plan)} enabled and holding. "
              f"Release with: scripts/move-joints.py release {' '.join(str(m) for m, _ in plan)}")


if __name__ == "__main__":
    main()
