#!/usr/bin/env python3
"""Offline harness for trace-circle.py: runs its real run()/recover() against a simulated arm.
Sends nothing on any bus. Usage: python3 scripts/sim-trace-circle.py  (about 30 s)

The fake bus decodes the exact MIT bytes the script sends (motor-side scaling), integrates the MIT law
  tau = kp(p_des - p) + kd(v_des - v) + t_ff - gravity_true(q) - coulomb
per joint, and answers with type 2 status frames. Rough plant: guessed inertias, Coulomb friction from
Seeed's 0.2-0.5 N*m and the J1 deadband seen on 2026-12-19, J2/J3 lower hard stops at 0. Not a
prediction of exact numbers: a check of the code path and of the size of the effect.
"""
import argparse
import contextlib
import importlib.util
import io
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
spec = importlib.util.spec_from_file_location("tc", os.path.join(HERE, "trace-circle.py"))
tc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tc)
K = tc.K

INERTIA = [0.08, 0.15, 0.06, 0.01, 0.005, 0.002]   # kg*m^2, guessed (link + reflected rotor)
COULOMB = [0.42, 0.3, 0.3, 0.3, 0.2, 0.1]           # N*m
SUB = 10                                            # integration substeps per 10 ms tick


class Plant:
    def __init__(self, q0):
        self.q = list(q0)
        self.v = [0.0] * 6
        self.cmd = {m: None for m in tc.IDS}
        self.enabled = set()
        self.j4_support = q0[3]
        self.block_j3_above = None     # inject an obstacle: J3 cannot exceed this angle
        self.sent_v = {m: [] for m in tc.IDS}   # decoded v_des per motor, for the encoding check

    def step(self, dt):
        g = [x * k for x, k in zip(K.gravity(self.q), tc.FF_SCALE)]   # "true" gravity (Seeed's scale)
        h = dt / SUB
        for _ in range(SUB):
            for i in range(6):
                m = i + 1
                tau = -g[i]
                c = self.cmd[m]
                if m in self.enabled and c:
                    p, v, kp, kd, tff = c
                    tau += kp * (p - self.q[i]) + kd * (v - self.v[i]) + tff
                if abs(self.v[i]) < 1e-4 and abs(tau) <= COULOMB[i]:
                    self.v[i] = 0.0                                  # stuck (static friction)
                    continue
                tau -= math.copysign(COULOMB[i], self.v[i] if abs(self.v[i]) >= 1e-4 else tau)
                self.v[i] += tau / INERTIA[i] * h
                self.q[i] += self.v[i] * h
                if i in (1, 2) and self.q[i] < 0.0:                  # J2/J3 lower hard stops
                    self.q[i], self.v[i] = 0.0, max(0.0, self.v[i])
                # wrist rests on the arm's own links while folded (observed: J4 needs 0.05 N*m at rest)
                if i == 3 and self.q[1] < 0.02 and self.q[2] < 0.02 and self.q[i] < self.j4_support:
                    self.q[i], self.v[i] = self.j4_support, max(0.0, self.v[i])
                if i == 2 and self.block_j3_above is not None and self.q[i] > self.block_j3_above:
                    self.q[i], self.v[i] = self.block_j3_above, min(0.0, self.v[i])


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


class FakeBus(tc.Bus):
    def __init__(self, plant):
        self.enabled = []
        self.p = plant
        self.queue = []

    def status(self, m, mode):
        i = m - 1
        L = tc.LIM[i]
        ident = (0x02 << 24) | (mode << 22) | (m << 8) | tc.HOST
        data = struct.pack(">HHHH", tc.s16(self.p.q[i], L["p"]), tc.s16(self.p.v[i], L["v"]),
                           tc.s16(0.0, L["t"]), 200)
        self.queue.append((ident, data))

    def send(self, cid, data):
        typ, m = cid >> 24, cid & 0xFF
        if typ == 0x01:
            i = m - 1
            L = tc.LIM[i]
            p, v, kp, kd = struct.unpack(">HHHH", data)
            cmd = (decode_signed(p, L["p"]), decode_signed(v, L["v"]),
                   kp / 65535 * L["kp"], kd / 65535 * L["kd"], decode_signed((cid >> 8) & 0xFFFF, L["t"]))
            self.p.cmd[m] = cmd
            self.p.sent_v[m].append(cmd[1])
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
            m = (ident >> 8) & 0xFF
            if ident >> 24 == want_type and m in motors and m not in got:
                got[m] = (ident, data)
            else:
                rest.append((ident, data))
        self.queue = rest
        return got


def simulate(plane, vel_ff, block_at=None, q_rest=None):
    q_rest = q_rest or [math.radians(x) for x in (0.5, 0.3, 0.06, -0.1, -1.2, 0.1)]
    a = argparse.Namespace(plane=plane, diameter=0.1, rise=0.05, forward=0.05, move_s=5.0, circle_s=20.0,
                           to_start_only=False, max_err_deg=3.0, vel_ff=vel_ff)
    plant = Plant(q_rest)
    ft = FakeTime(plant)
    tc.time = ft
    tc.STATE["last_pos"].clear()
    bus = FakeBus(plant)
    traj, _ = tc.plan(q_rest, a)
    if block_at is not None:
        # obstacle appears at block_at seconds: J3 cannot go higher than where it is then
        ft.hooks.append(lambda t: setattr(plant, "block_j3_above", plant.q[2]) if (
            t >= block_at and plant.block_j3_above is None) else None)
    tip_err = []
    t0 = 0.01 + 1.0 + a.move_s + 1.0      # enable tick + gain ramp + approach + hold: circle starts here

    def record(t):
        if t0 + 0.1 < t < t0 + a.circle_s:
            qd = [plant.cmd[m][0] for m in tc.IDS]
            tip_err.append(math.dist(K.tip(plant.q), K.tip(qd)))
    ft.hooks.append(record)
    try:
        worst, by_phase = tc.run(bus, traj, q_rest, a)
        for m in reversed(bus.enabled):
            bus.disable(m)
        outcome = "completed"
    except tc.Abort as e:
        tc.recover(bus, q_rest, str(e))
        by_phase, outcome = {}, f"aborted ({e}) -> recovered"
    return dict(outcome=outcome, by_phase=by_phase, tip_err=tip_err, final=list(plant.q), enabled=sorted(plant.enabled),
                plant=plant, traj=traj, q_rest=q_rest)


def fmt(w):
    return "  ".join(f"J{i + 1} {math.degrees(v):4.2f}" for i, v in enumerate(w))


if __name__ == "__main__":
    # 1. encoding check: the v_des the motor decodes equals the planned velocity (sign and scale)
    with contextlib.redirect_stdout(io.StringIO()):
        r = simulate("front", 1.0)
    print("encoding run:", r["outcome"])
    vel = tc.velocities(r["traj"], r["q_rest"])
    planned = {m: [v[m - 1] for v in vel] for m in tc.IDS}
    for m in tc.IDS:
        sent = r["plant"].sent_v[m]
        n0 = 1 + 1 + 100   # pre-enable zero-gain frame, first tick, 1 s gain ramp; then the trajectory
        seg = sent[n0:n0 + len(planned[m])]
        err = max(abs(x - y) for x, y in zip(seg, planned[m]))
        lsb = tc.LIM[m - 1]["v"] / 32767
        print(f"J{m}: decoded v_des vs planned: max diff {err:.5f} rad/s (1 LSB = {lsb:.5f}); "
              f"peak {max(planned[m], key=abs):+.3f} rad/s; before/after trajectory all zero: "
              f"{all(v == 0.0 for v in sent[:n0] + sent[n0 + len(planned[m]):])}")
    # 2. with and without velocity feed-forward, both planes
    for plane in ("front", "side"):
        for vff in (0.0, 1.0):
            with contextlib.redirect_stdout(io.StringIO()):
                r = simulate(plane, vff)
            print(f"\n{plane} vel_ff={vff:g}: {r['outcome']}; final pose (deg) "
                  + ", ".join(f"{math.degrees(x):+.2f}" for x in r["final"]) + f"; still enabled {r['enabled']}")
            for ph in ("approach", "hold", "circle", "return"):
                if ph in r["by_phase"]:
                    print(f"   {ph:<9}{fmt(r['by_phase'][ph])}")
            e = r["tip_err"]
            print(f"   tip error on the circle: max {max(e) * 1000:.1f} mm, "
                  f"rms {math.sqrt(sum(x * x for x in e) / len(e)) * 1000:.1f} mm")
    # 3. abort path: an obstacle stops J3 mid-circle
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        r = simulate("side", 1.0, block_at=14.0)
    print("\nobstacle on J3 at t = 14 s:", r["outcome"])
    print("   " + buf.getvalue().strip().replace("\n", "\n   "))
    print("   final pose (deg) " + ", ".join(f"{math.degrees(x):+.2f}" for x in r["final"]) + f"; still enabled {r['enabled']}")
