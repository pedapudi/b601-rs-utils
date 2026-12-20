#!/usr/bin/env python3
"""Trace a slow circle with the gripper tip, then return to rest (Seeed reBot Arm B601-RS).

  trace-circle.py --plane front --preview circle.png --dry-run   # plan, check, render; send nothing
  trace-circle.py --plane front --to-start-only                  # stage 1: lift to circle start, hold, return
  trace-circle.py --plane front                                  # full run

Geometry (base_link frame, see b601_kin.py): the circle's lowest point is --rise above and
--forward in front of the tip's rest position; --plane front = vertical circle facing the
arm (J1 yaws), --plane side = vertical circle in the arm's own plane (J1 fixed).
The gripper is kept level (J4 = J2 - J3), J5 = J6 = 0. The gripper motor (J7) is not used.

Control: RobStride MIT (type 1) on J1-J6 at 100 Hz, Seeed's gains, gravity feed-forward
from the URDF model, and velocity feed-forward (v_des = dq_des/dt, scaled by --vel-ff; with
v_des = 0 the motor's kd term brakes every motion and the joint lags by about kd*v/kp). Before enabling: every joint must be near rest (|q| < 4 deg) and in
run_mode 0. Abort on any fault bit, missing replies, tracking error > --max-err-deg,
temperature > 70 C, or Ctrl-C: the arm freezes (holds where it is), then returns slowly to
its starting pose, then torque is ramped off on the hard stops. It never cuts torque in the
air (J2/J3 have no brakes). The power switch is the only true emergency stop.
"""
import argparse
import math
import os
import signal
import socket
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import b601_kin as K  # noqa: E402

CAN_EFF_FLAG, CAN_ERR_FLAG, CAN_EFF_MASK = 0x80000000, 0x20000000, 0x1FFFFFFF
FRAME = struct.Struct("=IB3x8s")
HOST = 0xFD
IDS = [1, 2, 3, 4, 5, 6]
LIM = [dict(p=4 * math.pi, v=50.0, t=36.0, kp=5000.0, kd=100.0)] * 3 + \
      [dict(p=4 * math.pi, v=33.0, t=14.0, kp=500.0, kd=5.0)] * 3
KP = [50.0, 150.0, 150.0, 50.0, 50.0, 50.0]   # Seeed rebotarm_rs.yaml
KD = [3.0, 10.0, 10.0, 5.0, 4.0, 4.0]
FF_SCALE = [1.0, 0.95, 0.95, 0.885, 1.0, 1.0]  # Seeed gravity calibration 2026-07-17 (model scale k)
FAULTS = {16: "under-voltage", 17: "over-current", 18: "over-temperature",
          19: "encoder fault", 20: "stall/overload", 21: "uncalibrated"}
RATE = 100.0
DT = 1.0 / RATE
STATE = {"last_pos": {}}  # most recent measured position per motor, for recovery


class Abort(Exception):
    pass


# ---------------------------------------------------------------- planning

def ease(s):
    return (1 - math.cos(math.pi * max(0.0, min(1.0, s)))) / 2


def plan(q_rest, a):
    """Return list of (phase, q_des[6], ff_scale) at 100 Hz, plus geometry info.

    ff_scale fades gravity feed-forward in over the first 10% of the lift's path and out over the last
    10% of the return: at rest the stops (J2/J3) and link-on-link contact (wrist) carry the load."""
    rest_tip = K.tip([0.0] * 6)
    bottom = [rest_tip[0] + a.forward, rest_tip[1], rest_tip[2] + a.rise]
    r = a.diameter / 2
    center = [bottom[0], bottom[1], bottom[2] + r]

    def circle_pt(th):
        s, c = math.sin(th), math.cos(th)
        if a.plane == "front":
            return [center[0], center[1] + r * s, center[2] - r * c]
        return [center[0] + r * s, center[1], center[2] - r * c]

    traj = []
    guess = [0.0, 0.2, 0.2]
    q_line0, _ = K.ik_level(rest_tip, guess)
    delta = [q_rest[i] - q_line0[i] for i in range(6)]  # rest pose's small departures from the model pose

    def line_phase(name, p_from, p_to, dur, delta_from, delta_to, ff_in):
        nonlocal guess
        n = max(1, int(dur * RATE))
        for k in range(1, n + 1):
            s = ease(k / n)
            ffs = min(1.0, s / 0.1) if ff_in else min(1.0, (1.0 - s) / 0.1)
            p = [p_from[i] + (p_to[i] - p_from[i]) * s for i in range(3)]
            q, err = K.ik_level(p, guess)
            if err > 1e-4:
                raise Abort(f"IK failed in {name} at {p} (error {err * 1000:.2f} mm)")
            guess = q[:3]
            d = [delta_from[i] + (delta_to[i] - delta_from[i]) * s for i in range(6)]
            traj.append((name, [q[i] + d[i] for i in range(6)], ffs))

    zero = [0.0] * 6
    line_phase("approach", rest_tip, bottom, a.move_s, delta, zero, True)
    traj.extend([("hold", traj[-1][1], 1.0)] * int(1.0 * RATE))
    n = int(a.circle_s * RATE)
    for k in range(1, n + 1):
        th = 2 * math.pi * ease(k / n)
        q, err = K.ik_level(circle_pt(th), guess)
        if err > 1e-4:
            raise Abort(f"IK failed on circle at theta {math.degrees(th):.0f} deg")
        guess = q[:3]
        traj.append(("circle", q, 1.0))
    traj.extend([("hold", traj[-1][1], 1.0)] * int(1.0 * RATE))
    if a.to_start_only:
        traj = [t for t in traj if t[0] != "circle"]  # approach, 2 s hold
    line_phase("return", bottom, rest_tip, a.move_s, zero, delta, False)
    return traj, dict(rest_tip=rest_tip, bottom=bottom, center=center, circle_pt=circle_pt)


def velocities(traj, q_start):
    """Target joint velocity for every trajectory point: central difference of q_des.

    q_start precedes the first point and the last point is held, so the ends see the (eased)
    zero velocity of the plan. Every phase starts and stops with zero velocity, so the result
    is continuous across phase boundaries."""
    qs = [q_start] + [q for _, q, _ in traj] + [traj[-1][1]]
    return [[(qs[k + 2][i] - qs[k][i]) / (2 * DT) for i in range(6)] for k in range(len(traj))]


def check(traj, q_rest, info, a):
    problems = []
    lo = [l for l, _ in K.LIMITS]
    hi = [h for _, h in K.LIMITS]
    vmax = [0.0] * 6
    tmax = [0.0] * 6
    min_tip_z = min_elbow_z = 9.0
    prev = q_rest
    rest_elbow_z = K.fk(q_rest)["origins"][2][2]
    for _, q, _ in traj:
        for i in range(6):
            margin = 0.0 if i in (1, 2) else 0.05  # J2/J3 rest on their lower stops by design
            if q[i] < lo[i] - 0.02 or q[i] > hi[i] - margin:
                problems.append(f"J{i + 1} {math.degrees(q[i]):.1f} deg outside limits")
            vmax[i] = max(vmax[i], abs(q[i] - prev[i]) * RATE)
        g = K.gravity(q)
        for i in range(6):
            tmax[i] = max(tmax[i], abs(g[i]))
        f = K.fk(q)
        min_tip_z = min(min_tip_z, f["tip"][2])
        min_elbow_z = min(min_elbow_z, f["origins"][2][2])
        prev = q
    if max(vmax) > 0.5:
        problems.append(f"joint speed up to {max(vmax):.2f} rad/s (> 0.5)")
    for i in range(6):
        if tmax[i] > 0.5 * K.EFFORT[i]:
            problems.append(f"J{i + 1} gravity torque {tmax[i]:.1f} N*m > 50% of {K.EFFORT[i]}")
    if min_tip_z < info["rest_tip"][2] - 0.005:
        problems.append(f"tip dips {1000 * (info['rest_tip'][2] - min_tip_z):.0f} mm below its rest height")
    if min_elbow_z < rest_elbow_z - 0.005:
        problems.append("elbow goes below its rest height")
    return problems, vmax, tmax, min_tip_z


def preview(path, traj, q_rest, info, a):
    from PIL import Image, ImageDraw  # optional; only for the picture
    W, H, S = 1500, 560, 900.0  # px, px, px per metre
    img = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(img)
    views = [("SIDE VIEW (from the arm's right; front = right)", 0, 2, 1, (-0.32, 0.48), (-0.02, 0.50)),
             ("FRONT VIEW (standing in front of the arm)", 1, 2, -1, (-0.22, 0.22), (-0.02, 0.50)),
             ("TOP VIEW (front = up)", 1, 0, -1, (-0.22, 0.22), (-0.32, 0.48))]
    panel = W // 3
    for vi, (title, ax_h, ax_v, sgn, hr, vr) in enumerate(views):
        x0 = vi * panel
        sc = min((panel - 40) / ((hr[1] - hr[0]) * S), (H - 60) / ((vr[1] - vr[0]) * S)) * S

        def P(p):
            h = sgn * p[ax_h] if ax_h == 1 else p[ax_h]
            hh = (h - (hr[0] if ax_h != 1 else hr[0])) * sc
            vv = (p[ax_v] - vr[0]) * sc
            return (x0 + 20 + hh, H - 30 - vv)
        d.text((x0 + 20, 8), title, fill="black")
        d.line([P([hr[0] if ax_h == 0 else 0, hr[0] if ax_h == 1 else 0, 0]),
                P([hr[1] if ax_h == 0 else 0, hr[1] if ax_h == 1 else 0, 0])], fill=(180, 180, 180)) \
            if ax_v == 2 else None

        def arm(q, color, w):
            f = K.fk(q)
            pts = [[0, 0, 0]] + f["origins"] + [f["tip"]]
            d.line([P(p) for p in pts], fill=color, width=w)
            for p in pts:
                x, y = P(p)
                d.ellipse([x - 3, y - 3, x + 3, y + 3], fill=color)
        arm(q_rest, (150, 150, 150), 5)
        start = next(q for ph, q, _ in traj if ph == "hold")
        arm(start, (60, 110, 220), 3)
        circ = [q for ph, q, _ in traj if ph == "circle"]
        if circ:
            arm(circ[len(circ) // 2], (60, 170, 90), 2)
        tips = [K.tip(q) for _, q, _ in traj]
        d.line([P(t) for t in tips], fill=(220, 40, 40), width=2)
    d.text((20, H - 22), "grey = rest (now)   blue = circle start   green = circle top   red = gripper-tip path   "
           "grey line = base plate level (z=0)", fill="black")
    img.save(path)


# ---------------------------------------------------------------- CAN

def s16(x, xmax):
    return int(round(max(-xmax, min(xmax, x)) / xmax * 32767)) + 32767


def u16(x, xmax):
    return int(round(max(0.0, min(xmax, x)) / xmax * 65535))


class Bus:
    def __init__(self, iface):
        self.s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.s.bind((iface,))
        self.enabled = []

    def send(self, cid, data):
        self.s.send(FRAME.pack(CAN_EFF_FLAG | cid, 8, data))

    def collect(self, want_type, motors, timeout):
        """Gather one frame of want_type from each motor in motors. Returns {motor: (ident, data)}."""
        got = {}
        deadline = time.monotonic() + timeout
        while len(got) < len(motors) and (left := deadline - time.monotonic()) > 0:
            self.s.settimeout(left)
            try:
                rid, _, data = FRAME.unpack(self.s.recv(16))
            except socket.timeout:
                break
            if rid & CAN_ERR_FLAG or not rid & CAN_EFF_FLAG:
                continue
            ident = rid & CAN_EFF_MASK
            m = (ident >> 8) & 0xFF
            if (ident >> 24) == 0x15 and m in motors:
                fault, warn = struct.unpack("<II", data)
                raise Abort(f"J{m} fault report: fault 0x{fault:08X} warning 0x{warn:08X}")
            if (ident >> 24) == want_type and m in motors:
                got[m] = (ident, data)
        return got

    def read_param(self, m, index, kind):
        for _ in range(3):
            self.send((0x11 << 24) | (HOST << 8) | m, struct.pack("<H6x", index))
            r = self.collect(0x11, [m], 0.05).get(m)
            if r and struct.unpack_from("<H", r[1])[0] == index:
                if (r[0] >> 16) & 0xFF:
                    raise Abort(f"J{m} rejected read of 0x{index:04X}")
                if kind == "f32":
                    return struct.unpack_from("<f", r[1], 4)[0]
                if kind == "u32":
                    return struct.unpack_from("<I", r[1], 4)[0]
                return r[1][4]
        raise Abort(f"J{m}: no reply reading 0x{index:04X}")

    @staticmethod
    def decode(m, ident, data):
        bad = [n for b, n in FAULTS.items() if ident >> b & 1]
        if bad:
            raise Abort(f"J{m}: fault bits {', '.join(bad)}")
        L = LIM[m - 1]
        p, _, t, temp = struct.unpack(">HHHH", data)
        return dict(mode=(ident >> 22) & 3, pos=(p - 32767) / 32767 * L["p"],
                    tau=(t - 32767) / 32767 * L["t"], temp=temp / 10)

    def mit_all(self, q_des, kp_scale, ff, v_des=None, motors=IDS):
        """One control tick: command every motor, collect every status. Returns {m: status}."""
        for m in motors:
            self.send_mit(m, q_des[m - 1], kp_scale, ff[m - 1], v_des[m - 1] if v_des else 0.0)
        got = self.collect(0x02, motors, 0.012)
        missing = [m for m in motors if m not in got]
        if missing:
            raise Abort(f"no status reply from {', '.join(f'J{m}' for m in missing)}")
        return {m: self.decode(m, *got[m]) for m in motors}

    def send_mit(self, m, q, kp_scale, ff, v=0.0):
        i = m - 1
        L = LIM[i]
        cid = (0x01 << 24) | (s16(ff, L["t"]) << 8) | m
        self.send(cid, struct.pack(">HHHH", s16(q, L["p"]), s16(v, L["v"]),
                                   u16(KP[i] * kp_scale, L["kp"]), u16(KD[i] * kp_scale, L["kd"])))

    def enable(self, m):
        self.send((0x03 << 24) | (HOST << 8) | m, bytes(8))
        self.enabled.append(m)
        r = self.collect(0x02, [m], 0.05).get(m)
        if r is None:
            raise Abort(f"J{m}: no reply to enable")
        return self.decode(m, *r)

    def disable(self, m):
        self.send((0x04 << 24) | (HOST << 8) | m, bytes(8))
        r = self.collect(0x02, [m], 0.05).get(m)
        return None if r is None else (r[0] >> 22) & 3


# ---------------------------------------------------------------- execution

def ff_for(q, scale):
    g = K.gravity(q)
    return [g[i] * FF_SCALE[i] * scale for i in range(6)]


def run(bus, traj, q_rest, a):
    stop = {"flag": False}

    def on_sigint(*_):
        stop["flag"] = True
    signal.signal(signal.SIGINT, on_sigint)
    max_err = math.radians(a.max_err_deg)
    last = {m: q_rest[m - 1] for m in IDS}
    worst = [0.0] * 6
    by_phase = {}
    cur = {"phase": "rest"}
    t_next = time.monotonic()

    def tick(q_des, kp_scale, ff_scale, v_des=None, check_err=True):
        nonlocal t_next
        st = bus.mit_all(q_des, kp_scale, ff_for(q_des, ff_scale), v_des)
        for m, s in st.items():
            last[m] = s["pos"]
            STATE["last_pos"][m] = s["pos"]
            e = s["pos"] - q_des[m - 1]
            worst[m - 1] = max(worst[m - 1], abs(e))
            w = by_phase.setdefault(cur["phase"], [0.0] * 6)
            w[m - 1] = max(w[m - 1], abs(e))
            if check_err and abs(e) > max_err:
                raise Abort(f"J{m} tracking error {math.degrees(e):+.2f} deg")
            if s["temp"] > 70:
                raise Abort(f"J{m} temperature {s['temp']:.0f} C")
            if s["mode"] != 2:
                raise Abort(f"J{m} left run mode (mode {s['mode']})")
        t_next += DT
        now = time.monotonic()
        if now - t_next > 2 * DT:   # fell behind: don't rush to catch up
            t_next = now
        time.sleep(max(0.0, t_next - now))
        return st

    # 1. enable each joint at zero gain on its current position
    for m in IDS:
        bus.send_mit(m, q_rest[m - 1], 0.0, 0.0)   # zero-gain setpoint first (no stale target)
        bus.collect(0x02, [m], 0.02)                # drain its status reply, if any
        st = bus.enable(m)
        if abs(st["pos"] - q_rest[m - 1]) > math.radians(1.0):
            raise Abort(f"J{m}: motor reports {math.degrees(st['pos']):+.2f} deg, mechPos was "
                        f"{math.degrees(q_rest[m - 1]):+.2f} deg")
    t_next = time.monotonic()
    tick(q_rest, 0.0, 0.0)
    print("  enabled J1-J6 at zero gain")
    # 2. stiffen in place (no feed-forward yet: the stops and link contact carry the load at rest)
    n = int(1.0 * RATE)
    for k in range(1, n + 1):
        tick(q_rest, k / n, 0.0)
        if stop["flag"]:
            raise Abort("interrupted")
    print("  holding at rest with full gains")
    # 3. the trajectory, with velocity feed-forward
    vel = velocities(traj, q_rest)
    phase = None
    for (ph, q, ffs), v in zip(traj, vel):
        if ph != phase:
            phase = ph
            cur["phase"] = ph
            print(f"  {ph} ...")
        tick(q, 1.0, ffs, [x * a.vel_ff for x in v])
        if stop["flag"]:
            raise Abort("interrupted")
    # 4. back at rest: fade gains and feed-forward to zero (joints settle onto their stops), then disable
    q_end = traj[-1][1]
    cur["phase"] = "release"
    for k in range(n, -1, -1):
        tick(q_end, k / n, 0.0, check_err=False)
    return worst, by_phase


def recover(bus, q_rest, reason):
    """Freeze where the arm is, glide back to the starting pose, fade torque, disable."""
    print(f"\nABORT: {reason}")
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # the recovery must not be interrupted half-way
    try:
        mot = list(bus.enabled)
        if not mot:
            return
        q_now = [STATE["last_pos"].get(m, q_rest[m - 1]) for m in IDS]
        print("  freezing at " + ", ".join(f"J{i + 1} {math.degrees(v):+.1f}" for i, v in enumerate(q_now)))
        t = time.monotonic()
        for _ in range(int(0.5 * RATE)):
            try:
                bus.mit_all(q_now, 1.0, ff_for(q_now, 1.0), motors=mot)
            except Abort:
                pass
            t += DT
            time.sleep(max(0.0, t - time.monotonic()))
        dist = max(abs(q_now[i] - q_rest[i]) for i in range(6))
        n = int(max(4.0, dist / 0.15) * RATE)
        print(f"  returning to rest over {n / RATE:.0f} s")
        for k in range(1, n + 1):
            s = ease(k / n)
            q = [q_now[i] + (q_rest[i] - q_now[i]) * s for i in range(6)]
            try:
                bus.mit_all(q, 1.0, ff_for(q, 1.0 - s), motors=mot)
            except Abort:
                pass
            t += DT
            time.sleep(max(0.0, t - time.monotonic()))
        for k in range(int(RATE), -1, -1):
            try:
                bus.mit_all(q_rest, k / RATE, [0.0] * 6, motors=mot)
            except Abort:
                pass
            t += DT
            time.sleep(max(0.0, t - time.monotonic()))
    finally:
        for m in reversed(bus.enabled):
            bus.disable(m)
        print("  disabled " + ", ".join(f"J{m}" for m in reversed(bus.enabled)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plane", choices=["front", "side"], required=True)
    ap.add_argument("--diameter", type=float, default=0.10)
    ap.add_argument("--rise", type=float, default=0.05, help="circle bottom above the rest tip (m)")
    ap.add_argument("--forward", type=float, default=0.05, help="circle bottom in front of the rest tip (m)")
    ap.add_argument("--move-s", type=float, default=5.0, help="seconds for the lift and for the return")
    ap.add_argument("--circle-s", type=float, default=20.0, help="seconds for one circle")
    ap.add_argument("--max-err-deg", type=float, default=3.0)
    ap.add_argument("--vel-ff", type=float, default=1.0,
                    help="velocity feed-forward scale, 0..1 (0 = v_des 0, as in the 2026-12-19 runs)")
    ap.add_argument("--to-start-only", action="store_true", help="lift to the circle start, hold, return")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--preview", help="write a PNG of the plan")
    ap.add_argument("-i", "--iface", default="can0")
    a = ap.parse_args()

    if not 0.0 <= a.vel_ff <= 1.0:
        sys.exit("--vel-ff must be between 0 and 1")
    bus = None
    if a.dry_run:
        q_rest = [0.0] * 6
    else:
        bus = Bus(a.iface)
        q_rest = [bus.read_param(m, 0x7019, "f32") for m in IDS]
        far = [m for m in IDS if abs(q_rest[m - 1]) > math.radians(4)]
        if far:
            sys.exit("not at rest: " + ", ".join(f"J{m} {math.degrees(q_rest[m - 1]):+.1f} deg" for m in far))
        modes = {m: bus.read_param(m, 0x7005, "u8") for m in IDS}
        if any(modes.values()):
            sys.exit(f"run_mode must be 0 (MIT) on J1-J6, got {modes}; not changing it")
        cto = [bus.read_param(m, 0x7028, "u32") for m in IDS]
        print("start pose: " + ", ".join(f"J{i + 1} {math.degrees(v):+.2f}" for i, v in enumerate(q_rest)))
        print(f"canTimeout: {cto} (0 = motors keep holding the last command if the host stops talking)")

    traj, info = plan(q_rest, a)
    problems, vmax, tmax, min_tip_z = check(traj, q_rest, info, a)
    bt = info["bottom"]
    print(f"plan: plane={a.plane}, diameter {a.diameter * 100:.0f} cm, bottom at "
          f"({bt[0]:.3f}, {bt[1]:.3f}, {bt[2]:.3f}) m, {len(traj) / RATE:.0f} s total")
    print("  joint ranges (deg): " + ", ".join(
        f"J{i + 1} {math.degrees(min(q[i] for _, q, _ in traj)):+.1f}..{math.degrees(max(q[i] for _, q, _ in traj)):+.1f}"
        for i in range(6)))
    print("  peak joint speed (rad/s): " + ", ".join(f"{v:.2f}" for v in vmax))
    print("  peak gravity torque (N*m): " + ", ".join(f"{t:.1f}" for t in tmax))
    vel = velocities(traj, q_rest)
    vpk = [max(abs(v[i]) for v in vel) for i in range(6)]
    print(f"  velocity feed-forward x{a.vel_ff:g}: peak kd*v_des (N*m) " +
          ", ".join(f"{KD[i] * vpk[i] * a.vel_ff:.2f}" for i in range(6)) +
          "; lag it removes (deg) " + ", ".join(f"{math.degrees(KD[i] * vpk[i] / KP[i]) * a.vel_ff:.2f}" for i in range(6)))
    if a.preview:
        preview(a.preview, traj, q_rest, info, a)
        print(f"  preview written to {a.preview}")
    if problems:
        print("PLAN REJECTED:\n  " + "\n  ".join(problems))
        sys.exit(1)
    print("  checks passed")
    if a.dry_run:
        return

    try:
        worst, by_phase = run(bus, traj, q_rest, a)
    except (Abort, OSError) as e:
        recover(bus, q_rest, str(e))
        sys.exit(2)
    for m in reversed(bus.enabled):
        mode = bus.disable(m)
        if mode != 0:
            print(f"  WARNING: J{m} did not confirm disable")
    print("done; back at rest, J1-J6 disabled")
    print("  worst tracking error (deg):")
    for ph, w in by_phase.items():
        print(f"    {ph:<9}" + "  ".join(f"J{i + 1} {math.degrees(v):5.2f}" for i, v in enumerate(w)))


if __name__ == "__main__":
    main()
