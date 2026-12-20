#!/usr/bin/env python3
"""Offline test & simulation harness for follow-hand.py. Sends nothing on any CAN bus.

Usage:
  python3 scripts/sim-follow-hand.py

Tests:
  1. Hand landmark openness interpolation (closed fist -> half -> open palm) and scale invariance.
  2. Coordinate mapping signs for both 'pov' and 'external' (with and without --mirror).
  3. Full closed-loop 7-motor physics simulation (J1-J6 arm + J7 gripper) exercising
     follow-hand.py's real run() and recover():
       - POV mode: lift, anchor, 3D follow, smooth palm open/close interpolation, hand loss
         hold & clutch re-anchor, clean return to rest & disable.
       - External mode: opposite X/Y mapping directions verified end-to-end.
       - Gripper grasping an object (J7 stalled mid-close) does NOT abort J1-J6.
       - Obstacle blocking J3 mid-follow triggers safe recover() and disables all 7 motors.
       - Unexpected motor reset announcement (type 0) mid-run triggers safe recover().
"""
import contextlib
import dataclasses
import importlib.util
import io
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
spec = importlib.util.spec_from_file_location("fh", os.path.join(HERE, "follow-hand.py"))
fh = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fh)
K = fh.K

INERTIA = [0.08, 0.15, 0.06, 0.01, 0.005, 0.002, 0.002]
COULOMB = [0.42, 0.3, 0.3, 0.3, 0.2, 0.1, 0.05]
SUB = 10


@dataclasses.dataclass
class Pt:
    x: float
    y: float
    z: float = 0.0


def synth_hand(openness, z_cam=0.60, u0=0.5, v0=0.5, pitch=0.0, ar=4.0 / 3.0):
    """Synthesize plausible 21-landmark world + projected 2D hand for openness in [0..1]."""
    # Local 3D palm in meters (y up, x right, z toward camera)
    world = [Pt(0.0, 0.0, 0.0) for _ in range(21)]
    world[0] = Pt(0.0, 0.0, 0.0)  # wrist
    # 4 fingers: MCPs along a gentle arc
    mcps = [(5, -0.035, 0.085), (9, -0.012, 0.092), (13, 0.012, 0.088), (17, 0.035, 0.078)]
    curl = (1.0 - openness) * math.radians(150.0)  # 0 = straight open, 150 deg = closed fist
    for idx, mx, my in mcps:
        world[idx] = Pt(mx, my, 0.0)
        # PIP at +0.035 m along finger, then DIP/TIP curling toward palm (+z then -y)
        l1, l2 = 0.035, 0.050
        a1 = curl * 0.45
        a2 = curl * 1.10
        pip = Pt(mx, my + l1 * math.cos(a1), l1 * math.sin(a1))
        dip = Pt(mx, pip.y + 0.5 * l2 * math.cos(a2), pip.z + 0.5 * l2 * math.sin(a2))
        tip = Pt(mx, pip.y + l2 * math.cos(a2), pip.z + l2 * math.sin(a2))
        world[idx + 1] = pip
        world[idx + 2] = dip
        world[idx + 3] = tip
    # Thumb: CMC(1), MCP(2), IP(3), TIP(4)
    world[1] = Pt(-0.028, 0.022, 0.01)
    world[2] = Pt(-0.048, 0.045, 0.015)
    world[3] = Pt(-0.062 + 0.030 * (1 - openness), 0.062, 0.02 + 0.02 * (1 - openness))
    world[4] = Pt(-0.082 + 0.075 * (1 - openness), 0.078 - 0.015 * (1 - openness), 0.02 + 0.035 * (1 - openness))

    # Rotate world by pitch around X and project with pinhole f = 0.9
    cp, sp = math.cos(pitch), math.sin(pitch)
    f = 0.9
    lms = []
    for p in world:
        rx = p.x
        ry = p.y * cp - p.z * sp
        rz = p.y * sp + p.z * cp
        z = max(0.15, z_cam - rz)
        u = u0 + (f * rx / z) / ar
        v = v0 - (f * ry / z)
        lms.append(Pt(u, v, -rz / z))
    return lms, world


class Plant:
    def __init__(self, q0):
        self.q = list(q0)
        self.v = [0.0] * len(q0)
        self.cmd = {m: None for m in range(1, len(q0) + 1)}
        self.enabled = set()
        self.j4_support = q0[3]
        self.block_j3_above = None
        self.block_j7_below = None  # simulates grasping an object in the gripper

    def step(self, dt):
        g6 = [x * k for x, k in zip(K.gravity(self.q[:6]), fh.FF_SCALE)]
        g = g6 + ([0.0] if len(self.q) > 6 else [])
        h = dt / SUB
        for _ in range(SUB):
            for i in range(len(self.q)):
                m = i + 1
                tau = -g[i]
                c = self.cmd[m]
                if m in self.enabled and c:
                    p, v, kp, kd, tff = c
                    tau += kp * (p - self.q[i]) + kd * (v - self.v[i]) + tff
                if abs(self.v[i]) < 1e-4 and abs(tau) <= COULOMB[i]:
                    self.v[i] = 0.0
                    continue
                tau -= math.copysign(COULOMB[i], self.v[i] if abs(self.v[i]) >= 1e-4 else tau)
                self.v[i] += tau / INERTIA[i] * h
                self.q[i] += self.v[i] * h
                if i in (1, 2) and self.q[i] < 0.0:
                    self.q[i], self.v[i] = 0.0, max(0.0, self.v[i])
                if i == 3 and self.q[1] < 0.02 and self.q[2] < 0.02 and self.q[i] < self.j4_support:
                    self.q[i], self.v[i] = self.j4_support, max(0.0, self.v[i])
                if i == 2 and self.block_j3_above is not None and self.q[i] > self.block_j3_above:
                    self.q[i], self.v[i] = self.block_j3_above, min(0.0, self.v[i])
                if i == 6:
                    if self.q[i] < 0.0:
                        self.q[i], self.v[i] = 0.0, max(0.0, self.v[i])
                    if self.block_j7_below is not None and self.q[i] < self.block_j7_below:
                        self.q[i], self.v[i] = self.block_j7_below, max(0.0, self.v[i])


class FakeTime:
    def __init__(self, plant):
        self.t = 0.0
        self.plant = plant
        self.hooks = []

    def monotonic(self):
        return self.t

    def sleep(self, dt):
        if dt <= 0:
            return
        self.plant.step(dt)
        self.t += dt
        for h in self.hooks:
            h(self.t)


def decode_signed(raw, xmax):
    return (raw - 32767) / 32767 * xmax


class FakeBus(fh.Bus):
    def __init__(self, plant, active_ids, kp_list, kd_list):
        self.active_ids = list(active_ids)
        self.kp = list(kp_list)
        self.kd = list(kd_list)
        self.enabled = []
        self.p = plant
        self.queue = []
        self.closed = False

    def close(self):
        self.closed = True

    def status(self, m, mode):
        i = m - 1
        L = fh.LIM[i]
        ident = (0x02 << 24) | (mode << 22) | (m << 8) | fh.HOST
        data = struct.pack(">HHHH", fh.s16(self.p.q[i], L["p"]), fh.s16(self.p.v[i], L["v"]),
                           fh.s16(0.0, L["t"]), 220)
        self.queue.append((ident, data))

    def inject_reset(self, m=0x7F):
        ident = (0x00 << 24) | (m << 8) | 0xFE
        self.queue.append((ident, bytes(8)))

    def send(self, cid, data):
        typ, m = cid >> 24, cid & 0xFF
        if typ == 0x01:
            i = m - 1
            L = fh.LIM[i]
            p, v, kp, kd = struct.unpack(">HHHH", data)
            self.p.cmd[m] = (
                decode_signed(p, L["p"]),
                decode_signed(v, L["v"]),
                kp / 65535 * L["kp"],
                kd / 65535 * L["kd"],
                decode_signed((cid >> 8) & 0xFFFF, L["t"]),
            )
            self.status(m, 2 if m in self.p.enabled else 0)
        elif typ == 0x03:
            self.p.enabled.add(m)
            self.status(m, 2)
        elif typ == 0x04:
            self.p.enabled.discard(m)
            self.status(m, 0)

    def collect(self, want_type, motors, timeout):
        got, rest = {}, []
        for ident, data in self.queue:
            ctype = ident >> 24
            m = (ident >> 8) & 0xFF
            if ctype == 0x00 and (ident & 0xFF) == 0xFE:
                self.queue = []
                raise fh.Abort(f"unexpected motor reset announcement (ID 0x{m:02X})")
            if ctype == want_type and m in motors and m not in got:
                got[m] = (ident, data)
            else:
                rest.append((ident, data))
        self.queue = rest
        return got


class ScriptedVision:
    """Feeds deterministic HandObs to run() at ~30 Hz using FakeTime."""
    def __init__(self, ft, fn, quit_at):
        self.ft = ft
        self.fn = fn
        self.quit_at = quit_at
        self.quit_requested = False
        self.reanchor_requested = False
        self._last_t = -1.0
        self._obs = None

    def latest(self):
        t = self.ft.monotonic()
        if t >= self.quit_at:
            self.quit_requested = True
        if t - self._last_t >= 1.0 / 30.0:
            self._last_t = t
            self._obs = self.fn(t)
        return self._obs, None


def make_args(mode, **overrides):
    ap = fh.build_arg_parser()
    a = ap.parse_args(["--mode", mode])
    for k, v in overrides.items():
        setattr(a, k, v)
    return a


def run_scenario(mode, hand_fn, quit_at=16.0, block_j3_at=None, block_j7_at=None, reset_at=None,
                 start_armed=True, events=None, **overrides):
    a = make_args(mode, **overrides)
    q_rest = [math.radians(x) for x in (0.5, 0.3, 0.06, -0.1, -1.2, 0.1)] + [0.0]
    plant = Plant(q_rest)
    ft = FakeTime(plant)
    fh.time = ft
    fh.STATE["last_pos"].clear()
    kp = fh.KP_ARM + [a.gripper_kp]
    kd = fh.KD_ARM + [a.gripper_kd]
    bus = FakeBus(plant, fh.ALL_IDS, kp, kd)
    vis = ScriptedVision(ft, hand_fn, quit_at=quit_at)
    ctrl = fh.ArmControl(start_armed=start_armed)
    status_box = {"state": "starting"}
    fired = set()

    trace = []
    def hook(t):
        if events:
            for idx, (ev_t, action) in enumerate(events):
                if idx not in fired and t >= ev_t:
                    fired.add(idx)
                    getattr(ctrl, action)()
        if block_j3_at is not None and t >= block_j3_at and plant.block_j3_above is None:
            plant.block_j3_above = plant.q[2]
        if block_j7_at is not None and t >= block_j7_at and plant.block_j7_below is None:
            plant.block_j7_below = 2.2  # object held at ~half open
        if reset_at is not None and abs(t - reset_at) < 0.005:
            bus.inject_reset(0x7F)
        trace.append((t, K.tip(plant.q[:6]), plant.q[6], status_box.get("state"), len(plant.enabled)))
    ft.hooks.append(hook)

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        try:
            worst = fh.run(bus, vis, q_rest, a, status_box=status_box, ctrl=ctrl, start_armed=start_armed)
            for m in reversed(list(bus.enabled)):
                bus.disable(m)
            outcome = "completed"
        except fh.Abort as e:
            fh.recover(bus, q_rest, a, str(e))
            worst = []
            outcome = f"aborted ({e}) -> recovered"
    return dict(outcome=outcome, trace=trace, final=list(plant.q), enabled=sorted(plant.enabled),
                worst=worst, log=buf.getvalue())


def test_unified_sim_and_real():
    """Verify ONE unified loop: always-on sim + on-demand real CAN ARM (with gentle ramp) & DISARM."""
    a = make_args("pov", anchor_mode="center", engage_s=2.0, move_s=2.0)
    q_rest_sim = [0.0] * 7
    q_rest_real = [math.radians(x) for x in (0.4, 0.2, 0.05, -0.08, -1.0, 0.05)] + [0.0]
    sim_plant = Plant(q_rest_sim)
    real_plant = Plant(q_rest_real)

    class DualTime:
        def __init__(self):
            self.t = 0.0
            self.hooks = []
        def monotonic(self):
            return self.t
        def sleep(self, dt):
            if dt <= 0:
                return
            sim_plant.step(dt)
            real_plant.step(dt)
            self.t += dt
            for h in self.hooks:
                h(self.t)

    dt_clk = DualTime()
    fh.time = dt_clk
    fh.STATE["last_pos"].clear()
    kp = fh.KP_ARM + [a.gripper_kp]
    kd = fh.KD_ARM + [a.gripper_kd]
    sim_bus = FakeBus(sim_plant, fh.ALL_IDS, kp, kd)
    real_buses = []
    connect_calls = {"n": 0}

    def make_real_bus():
        connect_calls["n"] += 1
        if connect_calls["n"] == 1:
            raise fh.Abort("can0: J1 no reply (arm power off)")
        b = FakeBus(real_plant, fh.ALL_IDS, kp, kd)
        real_buses.append(b)
        return b, list(real_plant.q)

    def hand_fn(t):
        return fh.HandObs(t, u=0.75, v=0.30, scale=1.5, openness=0.80, roll=0.0)

    vis = ScriptedVision(dt_clk, hand_fn, quit_at=45.0)
    ctrl = fh.ArmControl(start_armed=False)
    status_box = {"sim_state": "starting", "real_state": "disarmed", "real_error": ""}
    events = [
        (4.8, "request_arm"),       # 1st attempt: simulated CAN failure -> sim MUST stay live!
        (5.5, "request_arm"),       # 2nd attempt: connects real arm, lifts, gently ramps to hand!
        (12.5, "request_disarm"),   # controlled disarm back to rest -> closes CAN, sim stays live!
        (21.0, "request_arm"),      # re-arm a second time!
        (27.5, "request_quit"),     # quit while armed -> MUST smoothly disarm real arm first!
    ]
    fired = set()
    trace = []

    def hook(t):
        for idx, (ev_t, act) in enumerate(events):
            if idx not in fired and t >= ev_t:
                fired.add(idx)
                getattr(ctrl, act)()
        trace.append((
            t,
            K.tip(sim_plant.q[:6]),
            sim_plant.q[6],
            K.tip(real_plant.q[:6]),
            real_plant.q[6],
            status_box.get("sim_state"),
            status_box.get("real_state"),
            status_box.get("real_error"),
            len(real_plant.enabled),
        ))
    dt_clk.hooks.append(hook)

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        fh.run_unified(sim_bus, make_real_bus, vis, q_rest_sim, a, status_box=status_box, ctrl=ctrl)

    # 1. Before any ARM: simulation is ALREADY live at off-center hand while real robot has 0 motors enabled!
    pre = [row for row in trace if 4.4 <= row[0] <= 4.75]
    assert pre and all(r[6] == "disarmed" and r[8] == 0 for r in pre)
    assert pre[-1][1][1] < -0.08 and 3.0 < pre[-1][2] < 3.9, f"sim didn't track while real disarmed: {pre[-1]}"

    # 2. Failed CAN connect at t=4.8 surfaced error in UI without crashing sim
    err_rows = [r for r in trace if 4.9 <= r[0] <= 5.4]
    assert any("J1 no reply" in r[7] for r in err_rows), "CAN connect error not surfaced"
    assert all(r[8] == 0 for r in err_rows), "real motors enabled on failed connect"

    # 3. After successful ARM at t=5.5: real robot lifted, entered 'ramping', gently interpolated to hand & 80% gripper
    real_states = {r[6] for r in trace}
    assert {"disarmed", "stiffening", "lifting", "ramping", "tracking", "disarming", "releasing"}.issubset(real_states), real_states
    r_at_12 = next(r for r in trace if r[0] >= 12.2)
    assert r_at_12[3][1] < -0.09 and r_at_12[3][2] > 0.39, f"real arm didn't ramp to hand: {r_at_12[3]}"
    assert 3.3 < r_at_12[4] < 3.9, f"real gripper didn't ramp to 80%: {r_at_12[4]}"
    ramp_pts = [(r[0], r[3]) for r in trace if 8.6 <= r[0] <= 12.2]
    peak_v = max(math.dist(ramp_pts[i][1], ramp_pts[i - 1][1]) / max(ramp_pts[i][0] - ramp_pts[i - 1][0], 1e-4)
                 for i in range(1, len(ramp_pts)))
    assert peak_v <= 0.25, f"real engage ramp too fast: {peak_v:.3f} m/s"

    # 4. After DISARM (t=20.0..20.8): real arm back at rest (0 enabled, CAN closed) while sim is STILL live!
    mid = [r for r in trace if 20.0 <= r[0] <= 20.8]
    assert mid and all(r[6] == "disarmed" and r[8] == 0 for r in mid), f"didn't disarm cleanly: {mid[:3]}"
    assert real_buses[0].closed, "CAN socket not closed on disarm"
    assert mid[-1][1][1] < -0.08, "sim stopped tracking after real disarm"

    # 5. Final state after Quit while armed: real arm cleanly disarmed at rest, all buses closed & disabled
    assert real_plant.enabled == set() and sim_plant.enabled == set()
    assert all(b.closed for b in real_buses)
    assert all(abs(real_plant.q[i]) < math.radians(3.0) for i in range(6))
    print(f"[PASS] Unified sim + real ARM/DISARM: sim always live, CAN error handled cleanly, "
          f"real ramped smoothly (peak {peak_v:.2f} m/s -> y={r_at_12[3][1]:+.3f}, J7={r_at_12[4]:.2f} rad), "
          f"disarmed & closed CAN, re-armed & quit OK")


def test_gesture_math():
    opens = []
    for target in (0.0, 0.25, 0.5, 0.75, 1.0):
        lms, world = synth_hand(target)
        obs = fh.extract_hand_obs(lms, world, 4.0 / 3.0, 1.0)
        opens.append(obs.openness)
    assert opens[0] < 0.10, f"closed fist openness too high: {opens}"
    assert opens[-1] > 0.90, f"open palm openness too low: {opens}"
    assert all(opens[i] < opens[i + 1] for i in range(len(opens) - 1)), f"non-monotonic openness: {opens}"

    # Verify pose-invariant apparent scale under 30 deg palm pitch and open vs closed fingers
    obs_flat = fh.extract_hand_obs(*synth_hand(1.0, pitch=0.0), 4.0 / 3.0, 1.0)
    obs_closed = fh.extract_hand_obs(*synth_hand(0.0, pitch=0.0), 4.0 / 3.0, 1.0)
    obs_tilted = fh.extract_hand_obs(*synth_hand(1.0, pitch=math.radians(30)), 4.0 / 3.0, 1.0)
    assert abs(obs_flat.scale - obs_closed.scale) / obs_flat.scale < 0.02
    assert abs(obs_flat.scale - obs_tilted.scale) / obs_flat.scale < 0.08

    # Verify POV vs external mapping signs
    anc = fh.HandObs(0.0, u=0.5, v=0.5, scale=1.5, openness=0.0, roll=0.0)
    # Hand moves right in image (+du), up (-dv), and smaller scale (further from cam)
    moved = fh.HandObs(1.0, u=0.7, v=0.3, scale=1.2, openness=1.0, roll=0.2)
    (dx_p, dy_p, dz_p), _ = fh.map_hand_to_delta(moved, anc, "pov", 0.3, 0.45, 0.40)
    assert dx_p > 0 and dy_p < 0 and dz_p > 0, f"POV signs wrong: {(dx_p, dy_p, dz_p)}"

    (dx_e, dy_e, dz_e), _ = fh.map_hand_to_delta(moved, anc, "external", 0.3, 0.45, 0.40, mirror=False)
    assert dx_e < 0 and dy_e > 0 and dz_e > 0, f"external signs wrong: {(dx_e, dy_e, dz_e)}"

    (_, dy_em, _), _ = fh.map_hand_to_delta(moved, anc, "external", 0.3, 0.45, 0.40, mirror=True)
    assert dy_em < 0, f"external mirror Y sign wrong: {dy_em}"

    print(f"[PASS] gesture math: openness {[round(x, 2) for x in opens]}, scale & POV/external signs OK")


def _rot_mat(ax, th):
    x, y, z = ax
    c, s = math.cos(th), math.sin(th)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def test_wrist_3dof():
    """Verify 3-DOF palm rotation extraction & POV/external signs for J4 pitch, J5 yaw, J6 roll."""
    lms0, world0 = synth_hand(1.0)
    obs0 = fh.extract_hand_obs(lms0, world0, 4.0 / 3.0, 0.0)
    lms_c, world_c = synth_hand(0.0)
    obs_c = fh.extract_hand_obs(lms_c, world_c, 4.0 / 3.0, 0.0)
    # Finger open/close must not perturb wrist orientation
    dp_c, dy_c, dr_c = fh.map_hand_to_wrist_pyr(obs_c, obs0, "external")
    assert max(abs(dp_c), abs(dy_c), abs(dr_c)) < 0.02, f"finger curl perturbed wrist: {(dp_c, dy_c, dr_c)}"

    def rotated_obs(mode, robot_axis, deg):
        # Rotate palm_rot in robot base_link frame around robot_axis by deg, then map back to cam frame
        C = fh._cam_to_robot_mat(mode)
        R_r0 = fh._mat3_mul(C, obs0.palm_rot)
        R_r1 = fh._mat3_mul(_rot_mat(robot_axis, math.radians(deg)), R_r0)
        # C^T @ R_r1
        Ct = tuple(tuple(C[r][c] for r in range(3)) for c in range(3))
        R_cam1 = fh._mat3_mul(Ct, R_r1)
        return fh.HandObs(1.0, 0.5, 0.5, 1.5, 1.0, 0.0, palm_rot=R_cam1)

    for mode in ("pov", "external"):
        # +25 deg nose up = rotation around robot -Y
        p, y, r = fh.map_hand_to_wrist_pyr(rotated_obs(mode, (0, -1, 0), 25.0), obs0, mode)
        assert abs(math.degrees(p) - 25.0) < 0.5 and abs(y) < 0.01 and abs(r) < 0.01, (mode, p, y, r)
        # +30 deg yaw left = rotation around robot +Z
        p, y, r = fh.map_hand_to_wrist_pyr(rotated_obs(mode, (0, 0, 1), 30.0), obs0, mode)
        assert abs(math.degrees(y) - 30.0) < 0.5 and abs(p) < 0.01 and abs(r) < 0.01, (mode, p, y, r)
        # +40 deg CCW roll = rotation around robot -X
        p, y, r = fh.map_hand_to_wrist_pyr(rotated_obs(mode, (-1, 0, 0), 40.0), obs0, mode)
        assert abs(math.degrees(r) - 40.0) < 0.5 and abs(p) < 0.01 and abs(y) < 0.01, (mode, p, y, r)

    # Mirror in external: pitch unchanged, yaw & roll flipped
    p, y, r = fh.map_hand_to_wrist_pyr(rotated_obs("external", (0, -1, 0), 20.0), obs0, "external", mirror=True)
    assert abs(math.degrees(p) - 20.0) < 0.5
    p, y, r = fh.map_hand_to_wrist_pyr(rotated_obs("external", (0, 0, 1), 20.0), obs0, "external", mirror=True)
    assert abs(math.degrees(y) + 20.0) < 0.5
    p, y, r = fh.map_hand_to_wrist_pyr(rotated_obs("external", (-1, 0, 0), 20.0), obs0, "external", mirror=True)
    assert abs(math.degrees(r) + 20.0) < 0.5

    # Closed-loop simulation check: J4 pitch, J5 yaw, J6 roll actuate and return to level when toggled OFF
    a = make_args("external", anchor_mode="center", engage_s=0.5, move_s=1.0)
    ws = fh.Workspace([0.0] * 6)
    q_ready, _ = K.ik_level(ws.ready_tip, [0.0, 0.4, 0.4])
    f = fh.GestureFollower(ws, q_ready, 0.0, a)
    # Build tilted palm: +25° pitch, +30° yaw, -40° roll
    C = fh._cam_to_robot_mat("external")
    Ct = tuple(tuple(C[r][c] for r in range(3)) for c in range(3))
    R_r0 = fh._mat3_mul(C, obs0.palm_rot)
    R_rot = fh._mat3_mul(_rot_mat((0, -1, 0), math.radians(25.0)),
                         fh._mat3_mul(_rot_mat((0, 0, 1), math.radians(30.0)),
                                      _rot_mat((-1, 0, 0), math.radians(-40.0))))
    R_tilted = fh._mat3_mul(Ct, fh._mat3_mul(R_rot, R_r0))
    t = 0.0
    for k in range(350):
        t = k * fh.DT
        obs = fh.HandObs(t, 0.5, 0.5, 1.5, 0.5, 0.0, palm_rot=(obs0.palm_rot if t < 0.5 else R_tilted))
        q6, _, _, _ = f.step(obs, t, wrist_enabled=(t < 2.2))
        if abs(t - 2.1) < 0.006:
            q_tilted = list(q6)
    p_meas = math.degrees(q_tilted[3] - (q_tilted[1] - q_tilted[2]))
    y_meas = math.degrees(q_tilted[4])
    r_meas = math.degrees(q_tilted[5])
    assert abs(p_meas - 25.0) < 3.0 and abs(y_meas - 30.0) < 3.0 and abs(r_meas + 40.0) < 3.0, (p_meas, y_meas, r_meas)
    # After wrist_enabled=False (t=2.2..3.5), wrist must smoothly return to level (0, 0, 0)
    p_off = math.degrees(q6[3] - (q6[1] - q6[2]))
    assert abs(p_off) < 1.0 and abs(math.degrees(q6[4])) < 1.0 and abs(math.degrees(q6[5])) < 1.0, q6
    print(f"[PASS] 3-DOF wrist tracking: J4 pitch={p_meas:+.1f}°, J5 yaw={y_meas:+.1f}°, J6 roll={r_meas:+.1f}° "
          f"(returned to level on toggle OFF)")


def main():
    test_gesture_math()
    test_wrist_3dof()

    # Lift takes ~5.0 s (1 s ramp + 4 s lift). Hand starts visible at t=5.2 s, anchors by t=5.6 s.
    def scripted_hand(t):
        if t < 5.2:
            return None
        # Hold steady at anchor u=0.5, v=0.5, scale=1.5, closed palm
        if t < 6.0:
            return fh.HandObs(t, u=0.5, v=0.5, scale=1.5, openness=0.0, roll=0.0)
        # Move right (+du), up (-dv), smaller scale (further from cam), smoothly open palm 0 -> 1
        if t < 9.0:
            s = (t - 6.0) / 3.0
            return fh.HandObs(t, u=0.5 + 0.20 * s, v=0.5 - 0.15 * s, scale=1.5 - 0.35 * s,
                              openness=s, roll=0.0)
        # Hold open palm at destination
        if t < 10.5:
            return fh.HandObs(t, u=0.70, v=0.35, scale=1.15, openness=1.0, roll=0.0)
        # Hand disappears for 2.0 s (> clutch_timeout=1.5 s) -> arm holds steady & resets anchor
        if t < 12.5:
            return None
        # Hand reappears at a totally different spot (u=0.2, v=0.7) with half-open palm -> must NOT jump!
        if t < 15.0:
            return fh.HandObs(t, u=0.2, v=0.7, scale=1.8, openness=0.5, roll=0.0)
        return fh.HandObs(t, u=0.2, v=0.7, scale=1.8, openness=0.0, roll=0.0)

    # 1. POV full run (relative mode tests zero-drift clutching on re-entry)
    r_pov = run_scenario("pov", scripted_hand, quit_at=16.5, anchor_mode="relative", engage_s=0.5)
    assert r_pov["outcome"] == "completed", r_pov["outcome"]
    assert r_pov["enabled"] == [], f"motors still enabled: {r_pov['enabled']}"
    tip_at_6 = next(p for t, p, *_ in r_pov["trace"] if t >= 6.0)
    tip_at_10 = next(p for t, p, *_ in r_pov["trace"] if t >= 10.2)
    tip_at_12 = next(p for t, p, *_ in r_pov["trace"] if t >= 12.4)
    tip_at_14 = next(p for t, p, *_ in r_pov["trace"] if t >= 14.0)
    q7_open = next(q7 for t, _, q7, *_ in r_pov["trace"] if t >= 10.2)
    q7_half = next(q7 for t, _, q7, *_ in r_pov["trace"] if t >= 14.8)
    # POV: +du -> -Y, -dv -> +Z, smaller scale -> +X
    assert tip_at_10[0] > tip_at_6[0] + 0.04, f"POV +X failed: {tip_at_6} -> {tip_at_10}"
    assert tip_at_10[1] < tip_at_6[1] - 0.05, f"POV -Y failed: {tip_at_6} -> {tip_at_10}"
    assert tip_at_10[2] > tip_at_6[2] + 0.03, f"POV +Z failed: {tip_at_6} -> {tip_at_10}"
    # Clutch re-anchor at u=0.2, v=0.7 must NOT jump the tip!
    assert math.dist(tip_at_12, tip_at_14) < 0.01, f"clutch jumped: {tip_at_12} -> {tip_at_14}"
    # Gripper interpolation: open (~4.5 rad) and half (~2.25 rad)
    assert q7_open > 4.2, f"gripper didn't open: {q7_open}"
    assert 1.9 < q7_half < 2.6, f"gripper didn't interpolate to half: {q7_half}"
    print(f"[PASS] POV run: tip moved dx={tip_at_10[0]-tip_at_6[0]:+.3f} dy={tip_at_10[1]-tip_at_6[1]:+.3f} "
          f"dz={tip_at_10[2]-tip_at_6[2]:+.3f} m; J7 open={q7_open:.2f} half={q7_half:.2f} rad; "
          f"clutch drift={math.dist(tip_at_12, tip_at_14)*1000:.1f} mm; "
          f"worst J1-J6 err={[round(math.degrees(x), 2) for x in r_pov['worst']]} deg")

    # 2. External full run (same hand motion -> opposite X and Y!)
    r_ext = run_scenario("external", scripted_hand, quit_at=16.5, anchor_mode="relative", engage_s=0.5)
    assert r_ext["outcome"] == "completed", r_ext["outcome"]
    assert r_ext["enabled"] == []
    e_at_6 = next(p for t, p, *_ in r_ext["trace"] if t >= 6.0)
    e_at_10 = next(p for t, p, *_ in r_ext["trace"] if t >= 10.2)
    assert e_at_10[0] < e_at_6[0] - 0.04, f"external -X failed: {e_at_6} -> {e_at_10}"
    assert e_at_10[1] > e_at_6[1] + 0.05, f"external +Y failed: {e_at_6} -> {e_at_10}"
    assert e_at_10[2] > e_at_6[2] + 0.03, f"external +Z failed: {e_at_6} -> {e_at_10}"
    print(f"[PASS] external run: tip moved dx={e_at_10[0]-e_at_6[0]:+.3f} dy={e_at_10[1]-e_at_6[1]:+.3f} "
          f"dz={e_at_10[2]-e_at_6[2]:+.3f} m; worst J1-J6 err={[round(math.degrees(x), 2) for x in r_ext['worst']]} deg")

    # 3. Unified always-on sim + on-demand real robot ARM (gentle ramp) & DISARM
    test_unified_sim_and_real()

    # 4. Gripper grasping an object (J7 blocked at 2.2 rad while closing to 0) must NOT abort arm
    r_grasp = run_scenario("pov", scripted_hand, quit_at=16.5, anchor_mode="relative", engage_s=0.5, block_j7_at=11.0)
    assert r_grasp["outcome"] == "completed", f"grasp aborted unexpectedly: {r_grasp['outcome']}"
    assert r_grasp["enabled"] == []
    print("[PASS] gripper grasp: J7 held against object without falsely aborting J1-J6")

    # 5. Obstacle blocking J3 mid-follow -> must abort, recover back to rest, disable all 7 motors
    r_obs = run_scenario("pov", scripted_hand, quit_at=16.5, anchor_mode="relative", engage_s=0.5, block_j3_at=6.5)
    assert r_obs["outcome"].startswith("aborted (J3 tracking error"), r_obs["outcome"]
    assert r_obs["enabled"] == [], f"motors still enabled after abort: {r_obs['enabled']}"
    assert all(abs(r_obs["final"][i]) < math.radians(3.0) for i in range(6)), f"didn't return to rest: {r_obs['final']}"
    print(f"[PASS] J3 obstacle abort: {r_obs['outcome']}; returned to rest, all disabled")

    # 6. Unexpected motor reset announcement mid-run -> must abort & recover safely
    r_rst = run_scenario("pov", scripted_hand, quit_at=16.5, anchor_mode="relative", engage_s=0.5, reset_at=8.0)
    assert "unexpected motor reset announcement" in r_rst["outcome"], r_rst["outcome"]
    assert r_rst["enabled"] == []
    print(f"[PASS] motor reset detection: {r_rst['outcome']}; all disabled")

    print("\nALL TESTS PASSED")


if __name__ == "__main__":
    main()
