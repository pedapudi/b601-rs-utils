"""Kinematics and static gravity for the Seeed reBot Arm B601-RS (standard library only).

Parameters are copied from Seeed's URDF:
  github.com/Seeed-Projects/reBotArm_control_py  urdf/RS/urdf/ReBot_Arm_RS.urdf
  (fetched 2026-12-19). That repo's gravity calibration (docs/gravity_calibration_rs_2026-07-17.md)
  states the motor/mechPos frame maps to this URDF with identity: q_urdf = q_motor,
  and motor zeros = URDF zeros (the folded rest pose).

Frames: base_link, z up, x = the direction the gripper points at rest. Units: m, rad, kg, N*m.
"""
import math

# (name, origin xyz, origin rpy, axis) for the chain base_link -> link6, then the fixed tool.
JOINTS = [
    ("joint1", (-0.00034283, -0.00098683, 0.075), (0.0, 0.0, 0.0), (0, 0, -1)),
    ("joint2", (0.020343, 0.027237, 0.07), (-1.5708, 0.0, 0.0), (0, 0, 1)),
    ("joint3", (-0.236, 0.0, 0.0), (0.0, 0.0, 0.0), (0, 0, -1)),
    ("joint4", (0.228, -0.072746, 0.0045), (0.0, 0.0, 0.0), (0, 0, -1)),
    ("joint5", (0.087, -0.048, -0.03075), (-1.5708, 0.0, 0.0), (0, 0, -1)),
    ("joint6", (0.0365, 0.0, 0.048), (0.0, 1.5708, 0.0), (0, 0, -1)),
]
TOOL = ((0.0, 0.0, 0.16621), (3.1416, -1.5708, 0.0))  # link6 -> gripper_end (Seeed's end-effector frame)
LIMITS = [(-2.8, 2.8), (0.0, 3.14), (0.0, 3.14), (-1.57, 1.57), (-1.57, 1.57), (-3.14, 3.14)]
EFFORT = [36.0, 36.0, 36.0, 14.0, 14.0, 14.0]

# mass and COM (in the link's own frame) of link1..link6; the gripper (incl. closed fingers) is in the tool frame.
LINK_MASS = [
    (0.4658, (0.00817652, 0.00122584, 0.03314197)),
    (1.9641, (-0.06463431, 0.02029164, -0.02715519)),
    (1.0273, (0.08652126, -0.03982869, -0.02710687)),
    (0.6781, (0.03795576, -0.03124515, -0.03141119)),
    (0.5341, (-0.00618756, -0.01164025, 0.03804875)),
    (0.1, (0.00001802, 0.00000002, 0.00434806)),
]
# gripper_end body, plus the two fingers at their closed position (finger frames are offset from gripper_end;
# their COMs are approximated at the finger joint origins, which shifts them by < 3 cm)
TOOL_MASS = [(0.4678, (-0.10755704, 0.00548443, 0.00734754)),
             (0.0559, (-0.041939, -0.0000734, 0.0)),
             (0.0559, (-0.041939, 0.0000734, 0.0))]
G = 9.81


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _axang(a, t):
    x, y, z = a
    c, s = math.cos(t), math.sin(t)
    C = 1 - c
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def _mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mv(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def _add(a, b):
    return [a[i] + b[i] for i in range(3)]


def _sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def fk(q):
    """Return dict with joint origins/axes (world), link COMs (world, mass), tip position and rotation."""
    R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    p = [0.0, 0.0, 0.0]
    origins, axes, coms = [], [], []
    for i, (_, xyz, rpy, ax) in enumerate(JOINTS):
        p = _add(p, _mv(R, xyz))
        R = _mm(R, _rpy(*rpy))
        origins.append(p[:])
        axes.append(_mv(R, ax))
        R = _mm(R, _axang(ax, q[i]))
        m, c = LINK_MASS[i]
        coms.append((m, _add(p, _mv(R, c))))
    p = _add(p, _mv(R, TOOL[0]))
    R = _mm(R, _rpy(*TOOL[1]))
    for m, c in TOOL_MASS:
        coms.append((m, _add(p, _mv(R, c))))
    return {"origins": origins, "axes": axes, "coms": coms, "tip": p, "R": R}


def tip(q):
    return fk(q)["tip"]


def gravity(q):
    """Static joint torques (N*m, about each URDF joint axis) needed to hold the arm at q."""
    f = fk(q)
    tau = []
    for i in range(6):
        o, z = f["origins"][i], f["axes"][i]
        # every COM downstream of joint i: link i..6 and the tool masses
        t = 0.0
        for m, c in f["coms"][i:]:
            t += m * G * _cross(z, _sub(c, o))[2]
        tau.append(t)
    return tau


def level_q(q1, q2, q3):
    """Joint vector with the wrist set so the gripper stays level (pitch = q2 - q3 - q4 = 0), J5 = J6 = 0."""
    return [q1, q2, q3, q2 - q3, 0.0, 0.0]


def pose_q(q1, q2, q3, pitch=0.0, yaw=0.0, roll=0.0):
    """Joint vector with gripper pitch offset (+pitch = nose up), yaw (+yaw = left), roll (+roll = CCW around +X)."""
    return [q1, q2, q3, q2 - q3 + pitch, yaw, roll]


def ik_pose(target, guess, pitch=0.0, yaw=0.0, roll=0.0, tol=1e-6, iters=50):
    """Solve q1..q3 so the tip reaches target with the given wrist (pitch, yaw, roll). Returns (q, error_m)."""
    x = list(guess[:3])
    for _ in range(iters):
        base = tip(pose_q(*x, pitch, yaw, roll))
        e = _sub(target, base)
        err = math.sqrt(sum(v * v for v in e))
        if err < tol:
            break
        h = 1e-6
        Jc = []
        for k in range(3):
            xk = x[:]
            xk[k] += h
            Jc.append([(a - b) / h for a, b in zip(tip(pose_q(*xk, pitch, yaw, roll)), base)])
        J = [[Jc[c][r] for c in range(3)] for r in range(3)]  # 3x3, rows = xyz
        # damped least squares: dx = J^T (J J^T + l^2 I)^-1 e
        lam = 1e-4
        A = [[sum(J[i][k] * J[j][k] for k in range(3)) + (lam if i == j else 0) for j in range(3)] for i in range(3)]
        y = _solve3(A, e)
        dx = [sum(J[r][c] * y[r] for r in range(3)) for c in range(3)]
        x = [x[k] + dx[k] for k in range(3)]
    q = pose_q(*x, pitch, yaw, roll)
    e = _sub(target, tip(q))
    return q, math.sqrt(sum(v * v for v in e))


def ik_level(target, guess, tol=1e-6, iters=50):
    """Solve q1..q3 so the tip reaches target with the gripper level. Returns (q, error_m)."""
    return ik_pose(target, guess, 0.0, 0.0, 0.0, tol=tol, iters=iters)


def _solve3(A, b):
    (a, b1, c), (d, e, f), (g, h, i) = A
    det = a * (e * i - f * h) - b1 * (d * i - f * g) + c * (d * h - e * g)
    inv = [[(e * i - f * h), -(b1 * i - c * h), (b1 * f - c * e)],
           [-(d * i - f * g), (a * i - c * g), -(a * f - c * d)],
           [(d * h - e * g), -(a * h - b1 * g), (a * e - b1 * d)]]
    return [sum(inv[r][k] * b[k] for k in range(3)) / det for r in range(3)]
