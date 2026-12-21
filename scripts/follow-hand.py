#!/usr/bin/env python3
"""Follow a human's hand gestures smoothly with the Seeed reBot Arm B601-RS using a webcam.

  .venv/bin/python scripts/follow-hand.py --mode external --dry-run --web-preview 8080
  .venv/bin/python scripts/follow-hand.py --mode external --preview
  .venv/bin/python scripts/follow-hand.py --mode pov

Modes (base_link frame: +X forward, +Y robot left, +Z up):
  pov       Camera is shoulder-mounted looking forward along the human's reach:
              hand right in image -> robot right (-Y)
              hand up in image    -> robot up (+Z)
              hand away from cam  -> robot forward (+X)
  external  Camera faces the human (e.g. desk/laptop webcam):
              hand to person's right (left in raw image) -> robot right (-Y; flip with --mirror)
              hand up in image                           -> robot up (+Z)
              hand toward camera                         -> robot forward (+X)

Gripper (J7): open palm opens the gripper, closed fist closes it, smoothly interpolated in
between using 3D finger extension + curl ratios (invariant to hand distance and orientation).

Control & safety:
  - Vision (OpenCV + MediaPipe HandLandmarker) runs in a background thread so capture/inference
    jitter never stalls the 100 Hz RobStride MIT control loop on the main thread.
  - Hand position and openness are filtered with a One-Euro filter, mapped relative to a neutral
    anchor captured after the arm lifts to its ready pose, clamped to a verified workspace box,
    and tracked through an acceleration- and speed-limited Cartesian smoother + level-gripper IK.
  - If the hand leaves the frame, the arm decelerates smoothly and holds in place; after
    --clutch-timeout seconds out of view, the next steady hand re-anchors smoothly with no jump.
  - Starts from rest (J1-J6 within 4 deg, run_mode 0). Any fault, reset announcement, missing
    reply, tracking error > --max-err-deg (J1-J6), temp > 70 C, or Ctrl-C / 'q' smoothly freezes,
    glides back to rest, fades torque on the stops, and disables. Never cuts torque in mid-air.
"""
import argparse
import dataclasses
import fcntl
import glob
import http.server
import json
import math
import os
import signal
import socket
import socketserver
import struct
import sys
import threading
import time
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import b601_kin as K  # noqa: E402

CAN_EFF_FLAG, CAN_ERR_FLAG, CAN_EFF_MASK = 0x80000000, 0x20000000, 0x1FFFFFFF
FRAME = struct.Struct("=IB3x8s")
HOST = 0xFD
ARM_IDS = [1, 2, 3, 4, 5, 6]
ALL_IDS = [1, 2, 3, 4, 5, 6, 7]
LIM = (
    [dict(p=4 * math.pi, v=50.0, t=36.0, kp=5000.0, kd=100.0)] * 3
    + [dict(p=4 * math.pi, v=33.0, t=14.0, kp=500.0, kd=5.0)] * 4
)
KP_ARM = [50.0, 150.0, 150.0, 50.0, 50.0, 50.0]   # Seeed rebotarm_rs.yaml
KD_ARM = [3.0, 10.0, 10.0, 5.0, 4.0, 4.0]
FF_SCALE = [1.0, 0.95, 0.95, 0.885, 1.0, 1.0]     # Seeed gravity calibration 2026-07-17
FAULTS = {
    16: "under-voltage",
    17: "over-current",
    18: "over-temperature",
    19: "encoder fault",
    20: "stall/overload",
    21: "uncalibrated",
}
RATE = 100.0
DT = 1.0 / RATE

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/"
    "hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task"
)
DEFAULT_MODEL = os.path.expanduser("~/.cache/b601-rs/hand_landmarker.task")

# MediaPipe 21-landmark hand skeleton edges (for preview overlay)
HAND_EDGES = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20), (0, 17),
)

STATE = {"last_pos": {}}  # most recent measured position per motor, for recovery


class Abort(Exception):
    pass


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def ease(s):
    return (1.0 - math.cos(math.pi * clamp(s, 0.0, 1.0))) / 2.0


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# ---------------------------------------------------------------- gesture math

@dataclasses.dataclass(frozen=True)
class HandObs:
    """One camera observation of a human hand (all fields normalized / scale-free)."""
    timestamp: float      # time.monotonic() when frame was captured
    u: float              # palm center x in image [0..1] (left -> right)
    v: float              # palm center y in image [0..1] (top -> bottom)
    scale: float          # pose-invariant apparent palm scale (> 0; larger = closer to camera)
    openness: float       # 0.0 = closed fist, 1.0 = open palm (continuous)
    roll: float           # palm roll angle in image plane (rad, 2D fallback)
    palm_rot: tuple = None  # 3x3 orthonormal palm basis in camera frame (from 3D world landmarks)
    handedness: str = ""
    score: float = 1.0


def _vnorm(v):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / n, v[1] / n, v[2] / n) if n > 1e-6 else None


def _vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _palm_rot_cam(world_landmarks, handedness=""):
    """Build canonical right-handed 3x3 anatomical hand frame (columns f, s, b) in MediaPipe cam frame.

    Uses only rigid metacarpal landmarks {0, 5, 9, 13, 17}, so opening/closing fingers does not
    perturb wrist orientation. Handedness-normalized so BOTH right and left hands produce the
    exact same frame in the neutral posture:
      f: wrist -> knuckles (along the forearm / toward fingers)
      s: across palm (+k pinky->index for right hand, -k index->pinky for left hand; points to
         human's left when palm faces camera upright or palm faces down in POV)
      b = f x s: always points OUT of the BACK of the hand (away from the palm)
    """
    if not world_landmarks or len(world_landmarks) < 21:
        return None
    w0 = world_landmarks[0]
    mcps = (world_landmarks[5], world_landmarks[9], world_landmarks[13], world_landmarks[17])
    fx = sum(p.x for p in mcps) / 4.0 - w0.x
    fy = sum(p.y for p in mcps) / 4.0 - w0.y
    fz = sum(p.z for p in mcps) / 4.0 - w0.z
    f = _vnorm((fx, fy, fz))
    if f is None:
        return None
    p5, p17 = world_landmarks[5], world_landmarks[17]
    k_raw = (p5.x - p17.x, p5.y - p17.y, p5.z - p17.z)
    proj = _vdot(k_raw, f)
    k = _vnorm((k_raw[0] - proj * f[0], k_raw[1] - proj * f[1], k_raw[2] - proj * f[2]))
    if k is None:
        return None
    s = (-k[0], -k[1], -k[2]) if (handedness or "").lower() == "left" else k
    b = _vcross(f, s)
    return (
        (f[0], s[0], b[0]),
        (f[1], s[1], b[1]),
        (f[2], s[2], b[2]),
    )


def _flip_palm_handedness(R):
    """Toggle handedness of an anatomical hand frame (f, s, b) -> (f, -s, -b)."""
    if R is None:
        return None
    return (
        (R[0][0], -R[0][1], -R[0][2]),
        (R[1][0], -R[1][1], -R[1][2]),
        (R[2][0], -R[2][1], -R[2][2]),
    )


def _log_so3(R):
    """Axis-angle rotation vector (wx, wy, wz) in rad from a 3x3 proper rotation matrix."""
    tr = clamp((R[0][0] + R[1][1] + R[2][2] - 1.0) * 0.5, -1.0, 1.0)
    theta = math.acos(tr)
    if theta < 1e-5:
        return (0.5 * (R[2][1] - R[1][2]), 0.5 * (R[0][2] - R[2][0]), 0.5 * (R[1][0] - R[0][1]))
    s = theta / (2.0 * math.sin(theta))
    return (s * (R[2][1] - R[1][2]), s * (R[0][2] - R[2][0]), s * (R[1][0] - R[0][1]))


def _cam_to_robot_mat(mode):
    """Proper (det=+1) 3x3 rotation M mapping the neutral hand frame H_neutral -> I (robot wrist).

    Maps MediaPipe camera frame (+x right, +y down, +z away) to the robot wrist frame (+X along
    forearm/gripper, +Y robot left / jaw axis, +Z up / back of wrist):
      pov:      neutral hand is horizontal, fingers away (+z_c), palm down / back up (-y_c).
      external: neutral hand is upright, fingers UP (-y_c), palm facing camera / back away (+z_c).
                Forearm-aligned: flex/extend -> J4 pitch, sideways tilt -> J5 yaw,
                forearm twist (pronation/supination) -> J6 roll.
    """
    if mode == "pov":
        return ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
    return ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))


def _mat3_mul(A, B):
    return tuple(
        tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _mat3_mul_T(A, B):
    """A @ B.T for 3x3 matrices."""
    return tuple(
        tuple(sum(A[i][k] * B[j][k] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def map_hand_to_wrist_pyr(obs, anchor, mode, mirror=False, scale=1.0, relative=False, zero_R=None):
    """Compute 3-DOF wrist (pitch_j4, yaw_j5, roll_j6) in rad from anatomical 3D palm orientation.

    In absolute mode (default for --anchor-mode center):
      R = M_mode @ H_cam (or (M_mode @ H_cam) @ zero_R.T if calibrated with Set Level Wrist),
      so holding the neutral (or calibrated) hand posture always produces (0, 0, 0) level wrist:
        - external: hand upright, palm facing camera, fingers UP -> level (0, 0, 0).
                    Nod fingers fwd/back -> J4 pitch (-/+), tilt fingers sideways -> J5 yaw,
                    twist forearm (pronation/supination) -> J6 roll.
        - pov:      hand horizontal, palm down, fingers forward -> level (0, 0, 0).
    In relative mode (--anchor-mode relative):
      R = (M_mode @ H_cam) @ (M_mode @ H_anchor).T, zeroed at the entry hand orientation.

    Extracts exact intrinsic Y(-p) -> Z(+y) -> X(-r) Euler angles matching B601-RS J4 -> J5 -> J6:
      +pitch_j4 -> J4 nose up  (rotation around -Y)
      +yaw_j5   -> J5 left     (rotation around +Z)
      +roll_j6  -> J6 CCW +X   (rotation around -X)
    Mirror reflection across Y=0 preserves pitch and flips yaw & roll.
    """
    if obs.palm_rot is not None:
        M = _cam_to_robot_mat(mode)
        R_curr = _mat3_mul(M, obs.palm_rot)
        if zero_R is not None:
            R = _mat3_mul_T(R_curr, zero_R)
        elif relative and anchor is not None and anchor.palm_rot is not None:
            R_anc = _mat3_mul(M, anchor.palm_rot)
            R = _mat3_mul_T(R_curr, R_anc)
        else:
            R = R_curr
        yaw = math.asin(clamp(R[1][0], -1.0, 1.0))
        if abs(R[1][0]) < 0.985:
            pitch = math.atan2(R[2][0], R[0][0])
            roll = math.atan2(R[1][2], R[1][1])
        else:
            wx, wy, _ = _log_so3(R)
            pitch, roll = -wy, -wx
        d_pitch = pitch * scale
        d_yaw = (-yaw if mirror else yaw) * scale
        d_roll = (-roll if mirror else roll) * scale
        return (d_pitch, d_yaw, d_roll)

    # 2D fallback when 3D world landmarks are unavailable
    ref_roll = anchor.roll if (relative and anchor is not None) else 0.0
    d_img = wrap_pi(obs.roll - ref_roll)
    if mode == "pov":
        return (0.0, 0.0, -d_img * scale)
    # In forearm-aligned upright external view, image-plane tilt maps to J5 yaw
    d_yaw = (-d_img if mirror else d_img) * scale
    return (0.0, d_yaw, 0.0)


def wrist_level_hints(wrist_deg, mode="external", mirror=True, tol=5.0):
    """Return plain-English per-axis leveling guidance strings for (J4 pitch, J5 yaw, J6 roll)."""
    p, y, r = wrist_deg
    ext = (mode == "external")
    if abs(p) <= tol:
        hp = f"{p:+5.1f} deg  (LEVEL)"
    elif p > 0:
        hp = f"{p:+5.1f} deg  ({'nod fingers forward' if ext else 'flex wrist down'} to level)"
    else:
        hp = f"{p:+5.1f} deg  ({'tilt fingers back' if ext else 'extend wrist up'} to level)"

    if abs(y) <= tol:
        hy = f"{y:+5.1f} deg  (LEVEL)"
    elif (y > 0) == (ext and mirror):
        hy = f"{y:+5.1f} deg  ({'tilt fingers left' if ext else 'sweep wrist left'} to level)"
    else:
        hy = f"{y:+5.1f} deg  ({'tilt fingers right' if ext else 'sweep wrist right'} to level)"

    if abs(r) <= tol:
        hr = f"{r:+5.1f} deg  (LEVEL)"
    elif (r > 0) == (ext and mirror):
        hr = f"{r:+5.1f} deg  ({'twist palm right' if ext else 'twist forearm CW'} to level)"
    else:
        hr = f"{r:+5.1f} deg  ({'twist palm left' if ext else 'twist forearm CCW'} to level)"
    return (hp, hy, hr)


def _dist2(a, b, ar):
    dx = (a.x - b.x) * ar
    dy = a.y - b.y
    return math.hypot(dx, dy)


def _dist3(a, b):
    return math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)


def extract_hand_obs(landmarks, world_landmarks, aspect_ratio, timestamp, handedness="", score=1.0):
    """Compute HandObs from MediaPipe 21 hand landmarks (and optional 3D world landmarks).

    Uses the rigid palm landmarks (0, 5, 9, 13, 17) for position and apparent scale so opening
    or closing the fingers does not shift the arm target. Uses 3D world landmarks (falling back
    to aspect-corrected 2D) for finger extension + curl openness so it is invariant to distance
    and viewing angle.
    """
    palm_idx = (0, 5, 9, 13, 17)
    u = sum(landmarks[i].x for i in palm_idx) / len(palm_idx)
    v = sum(landmarks[i].y for i in palm_idx) / len(palm_idx)

    # Pose-invariant apparent palm scale (~ focal_length / Z):
    # (0 -> 9) palm length and (5 -> 17) palm width are roughly orthogonal, so pitching or yawing
    # the hand foreshortens at most one of them.
    l2 = _dist2(landmarks[0], landmarks[9], aspect_ratio)
    w2 = _dist2(landmarks[5], landmarks[17], aspect_ratio)
    if world_landmarks and len(world_landmarks) == 21:
        l3 = max(_dist3(world_landmarks[0], world_landmarks[9]), 1e-3)
        w3 = max(_dist3(world_landmarks[5], world_landmarks[17]), 1e-3)
        scale = max(l2 / l3, w2 / w3, 1e-4)
        pts = world_landmarks
        dist = _dist3
        def vec(i, j):
            return (pts[j].x - pts[i].x, pts[j].y - pts[i].y, pts[j].z - pts[i].z)
    else:
        scale = max(l2, w2 * 1.15, 1e-4)
        pts = landmarks
        def dist(a, b):
            return _dist2(a, b, aspect_ratio)
        def vec(i, j):
            return ((pts[j].x - pts[i].x) * aspect_ratio, pts[j].y - pts[i].y, 0.0)

    # Finger openness: combine fingertip/MCP wrist-distance ratio with PIP straightness.
    finger_scores = []
    for mcp, pip, tip in ((5, 6, 8), (9, 10, 12), (13, 14, 16), (17, 18, 20)):
        r = dist(pts[0], pts[tip]) / max(dist(pts[0], pts[mcp]), 1e-4)
        ext = clamp((r - 1.08) / (1.82 - 1.08), 0.0, 1.0)
        v1 = vec(pip, mcp)
        v2 = vec(pip, tip)
        n1 = math.sqrt(v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2])
        n2 = math.sqrt(v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2])
        if n1 > 1e-5 and n2 > 1e-5:
            cos_pip = clamp((v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (n1 * n2), -1.0, 1.0)
            straight = clamp((-cos_pip - 0.10) / 0.85, 0.0, 1.0)
        else:
            straight = ext
        finger_scores.append(0.65 * ext + 0.35 * straight)

    palm_w = max(dist(pts[5], pts[17]), 1e-4)
    r_thumb = dist(pts[4], pts[17]) / palm_w
    thumb_open = clamp((r_thumb - 0.85) / (1.45 - 0.85), 0.0, 1.0)
    openness = clamp(0.85 * (sum(finger_scores) / 4.0) + 0.15 * thumb_open, 0.0, 1.0)

    # Palm roll in image plane (2D fallback) + full 3D anatomical palm rotation matrix
    roll = math.atan2(landmarks[5].y - landmarks[17].y, (landmarks[5].x - landmarks[17].x) * aspect_ratio)
    palm_rot = _palm_rot_cam(world_landmarks, handedness=handedness)
    return HandObs(timestamp=timestamp, u=u, v=v, scale=scale, openness=openness,
                   roll=roll, palm_rot=palm_rot, handedness=handedness, score=score)


def map_hand_to_delta(obs, anchor, mode, scale_x, scale_y, scale_z, mirror=False):
    """Map hand motion relative to anchor into base_link (dx, dy, dz) meters and d_roll (rad).

    base_link frame: +X forward, +Y robot left, +Z up.
      pov:      camera looks along +X (shoulder-mounted).
                  +du (right in image) -> -Y (robot right)
                  -dv (up in image)    -> +Z (robot up)
                  smaller scale (hand reaching away from shoulder) -> +X (robot forward)
      external: camera looks along -X (facing the human).
                  -du (person moves hand to their right) -> -Y (robot right; +Y if --mirror)
                  -dv (up in image)                      -> +Z (robot up)
                  larger scale (hand reaching toward camera) -> +X (robot forward)
    """
    du = obs.u - anchor.u
    dv = obs.v - anchor.v
    ratio = clamp(obs.scale / max(anchor.scale, 1e-5), 0.35, 2.8)
    d_roll_img = wrap_pi(obs.roll - anchor.roll)

    if mode == "pov":
        dx = scale_x * (-math.log(ratio))   # smaller apparent size = further forward (+X)
        dy = -scale_y * du                  # right in image (+du) -> robot right (-Y)
        dz = -scale_z * dv                  # up in image (-dv) -> robot up (+Z)
        # J6 axis is -X: clockwise roll in POV image (+d_roll_img) = -q6
        d_roll = -d_roll_img
    else:
        dx = scale_x * math.log(ratio)      # larger apparent size = toward camera (+X)
        dy = (-scale_y * du) if mirror else (scale_y * du)
        dz = -scale_z * dv
        # External camera faces the person along -X: clockwise in image (+d_roll_img) = +q6
        d_roll = -d_roll_img if mirror else d_roll_img
    return (dx, dy, dz), d_roll


# ---------------------------------------------------------------- smoothing & workspace

class OneEuro:
    """Adaptive low-pass filter (Casiez et al., 2012): steady at rest, responsive in motion."""
    def __init__(self, min_cutoff=1.2, beta=0.03, d_cutoff=1.0):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.x = None
        self.dx = 0.0

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2.0 * math.pi * max(cutoff, 1e-4))
        return 1.0 / (1.0 + tau / max(dt, 1e-5))

    def reset(self, x=None):
        self.x = x
        self.dx = 0.0

    def update(self, x, dt):
        if self.x is None:
            self.x = x
            self.dx = 0.0
            return x
        dt = max(dt, 1e-4)
        dx_raw = (x - self.x) / dt
        ad = self._alpha(self.d_cutoff, dt)
        self.dx = ad * dx_raw + (1.0 - ad) * self.dx
        cutoff = self.min_cutoff + self.beta * abs(self.dx)
        ax = self._alpha(cutoff, dt)
        self.x = ax * x + (1.0 - ax) * self.x
        return self.x


class Workspace:
    """Verified safe Cartesian box and joint-level guard for B601-RS."""
    def __init__(self, q_rest):
        f0 = K.fk([0.0] * 6)
        self.rest_tip = f0["tip"]
        self.rest_elbow_z = K.fk(q_rest)["origins"][2][2]
        # Ready hover pose: 8 cm forward, 12 cm up from rest (clear of stops & link contact)
        self.ready_tip = [self.rest_tip[0] + 0.08, 0.0, self.rest_tip[2] + 0.12]
        # Verified 100% reachable with < 0.1 mm IK error and <= 24% motor gravity torque
        self.bounds = (
            (self.rest_tip[0] + 0.02, self.rest_tip[0] + 0.24),
            (-0.22, 0.22),
            (self.rest_tip[2] + 0.03, self.rest_tip[2] + 0.28),
        )

    def clamp_tip(self, p):
        return [clamp(p[i], self.bounds[i][0], self.bounds[i][1]) for i in range(3)]

    def is_safe_q(self, q):
        for i in range(6):
            lo, hi = K.LIMITS[i]
            if i in (1, 2):
                if q[i] < lo or q[i] > hi - 0.05:
                    return False
            else:
                if q[i] < lo + 0.02 or q[i] > hi - 0.02:
                    return False
        fk = K.fk(q)
        if fk["origins"][2][2] < self.rest_elbow_z - 0.005:
            return False
        if fk["tip"][2] < 0.08:
            return False
        g = K.gravity(q)
        if any(abs(g[i]) > 0.55 * K.EFFORT[i] for i in range(6)):
            return False
        return True


class ArmControl:
    """Thread-safe bridge between browser UIs and the unified 100 Hz sim + real-robot loop.

    The simulation is always on (with optional Pause/Resume). ARM / DISARM specifically
    controls the physical B601-RS robot on CAN (connect, enable, lift, gently ramp to hand;
    disarm smoothly back to rest, disable, and release CAN).
    """
    def __init__(self, start_armed=False, wrist_enabled=True):
        self._lock = threading.Lock()
        self._arm = bool(start_armed)
        self._disarm = False
        self._reanchor = False
        self._zero_wrist = False
        self._reset_wrist_zero = False
        self._quit = False
        self.paused = False
        self.armed = False
        self.wrist_enabled = bool(wrist_enabled)

    def request_arm(self):
        with self._lock:
            if not self.armed:
                self._arm = True
                self._disarm = False

    def request_disarm(self):
        with self._lock:
            self._arm = False
            if self.armed:
                self._disarm = True

    def toggle_pause(self):
        with self._lock:
            self.paused = not self.paused
            return self.paused

    def toggle_wrist(self):
        with self._lock:
            self.wrist_enabled = not self.wrist_enabled
            return self.wrist_enabled

    def set_wrist(self, enabled):
        with self._lock:
            self.wrist_enabled = bool(enabled)

    def request_reanchor(self):
        with self._lock:
            self._reanchor = True

    def request_zero_wrist(self):
        with self._lock:
            self._zero_wrist = True
            self._reset_wrist_zero = False

    def request_reset_wrist_zero(self):
        with self._lock:
            self._reset_wrist_zero = True
            self._zero_wrist = False

    def request_quit(self):
        with self._lock:
            self._quit = True
            self._arm = False
            if self.armed:
                self._disarm = True

    def consume_arm(self):
        with self._lock:
            v = self._arm
            self._arm = False
            return v

    def should_disarm(self):
        with self._lock:
            return self._disarm or self._quit

    def clear_disarm(self):
        with self._lock:
            self._disarm = False

    def consume_reanchor(self):
        with self._lock:
            v = self._reanchor
            self._reanchor = False
            return v

    def consume_zero_wrist(self):
        with self._lock:
            v = self._zero_wrist
            self._zero_wrist = False
            return v

    def consume_reset_wrist_zero(self):
        with self._lock:
            v = self._reset_wrist_zero
            self._reset_wrist_zero = False
            return v

    def should_quit(self):
        with self._lock:
            return self._quit


class TutorialGuide:
    """Interactive live walkthrough for new users (runs safely in simulation, mode-aware).

    Guides the user step-by-step through neutral hand posture, 3D arm positioning, gripper
    open/close, 3-DOF wrist orientation (J4 pitch, J5 yaw, J6 roll), hand-loss clutching, and
    the physical real-robot arm/disarm safety workflow—auto-advancing as each gesture is detected.
    """
    def __init__(self, mode="external", mirror=True, use_gripper=True, use_wrist=True, active=False):
        self._lock = threading.Lock()
        self.mode = mode
        self.mirror = mirror
        self.use_gripper = use_gripper
        self.use_wrist = use_wrist
        self.steps = self._build_steps()
        self.active = bool(active)
        self.completed = False
        self.idx = 0
        self._reset_step_state()

    def _build_steps(self):
        ext = (self.mode == "external")
        steps = [
            (
                "neutral",
                "Show Your Hand (Neutral Pose)",
                (
                    "Hold your hand upright in the center of the webcam with your palm facing the camera and fingers pointing UP. "
                    "This is the neutral pose that makes the robot wrist level."
                    if ext else
                    "Hold your hand out horizontally in front of the shoulder camera, palm facing down and fingers pointing forward."
                ),
            ),
            (
                "move_yz",
                "Move Left, Right, Up & Down",
                (
                    "Slowly move your hand across the frame (left/right and up/down) and watch the 3D robot follow smoothly."
                    + (" Mirror mode is ON: moving right moves the robot right on screen." if (ext and self.mirror) else "")
                ),
            ),
            (
                "move_x",
                "Reach Forward & Pull Back (Depth)",
                (
                    "Move your hand closer to the camera to reach the robot forward, then pull back to retract."
                    if ext else
                    "Reach your hand further away from the camera to extend forward, then pull closer to retract."
                ),
            ),
        ]
        if self.use_gripper:
            steps.append((
                "gripper",
                "Open & Close the Gripper (J7)",
                "Spread all fingers wide into an open palm to open the jaws, then close into a fist to close them.",
            ))
        if self.use_wrist:
            steps.extend([
                (
                    "pitch",
                    "Pitch the Wrist Up & Down (J4)",
                    (
                        "From upright neutral, nod your fingers forward toward the camera (pitch nose down) and tilt them back (pitch nose up)."
                        if ext else
                        "Flex your wrist down and extend it up to pitch the gripper nose down and up."
                    ),
                ),
                (
                    "yaw",
                    "Yaw the Wrist Left & Right (J5)",
                    (
                        "Tilt your fingers sideways left and right (like a windshield wiper) to yaw the gripper left and right."
                        if ext else
                        "Sweep your wrist side-to-side to yaw the gripper left and right."
                    ),
                ),
                (
                    "roll",
                    "Roll / Twist the Gripper (J6)",
                    (
                        "Twist your forearm around your vertical wrist (like turning a doorknob) to spin the gripper jaws."
                        if ext else
                        "Twist your forearm (palm down to palm sideways/up) to roll the gripper jaws."
                    ),
                ),
            ])
        steps.append((
            "clutch_safety",
            "Clutch Hold & Arming Safety",
            "Drop your hand out of view for a second: notice the arm smoothly brakes and holds without jumping. "
            "When ready for hardware: clamp the base, clear 1 m, run ./scripts/can-up.sh, keep a hand on the 48 V switch, "
            "click ARM (gentle ramp to hand), and DISARM (smooth return to rest).",
        ))
        return steps

    def _reset_step_state(self):
        self._hold_s = 0.0
        self._advance_at = None
        self._min_xyz = None
        self._max_xyz = None
        self._saw_open = False
        self._saw_closed = False
        self._min_pyr = [None, None, None]
        self._max_pyr = [None, None, None]
        self._progress = 0.0
        self._hint = "Waiting for your hand..."

    def start(self):
        with self._lock:
            self.active = True
            self.completed = False
            self.idx = 0
            self._reset_step_state()

    def stop(self):
        with self._lock:
            self.active = False

    def next_step(self):
        with self._lock:
            if not self.active:
                self.active = True
                self.completed = False
                self.idx = 0
                self._reset_step_state()
                return
            if self.completed:
                self.active = False
                return
            if self.idx + 1 < len(self.steps):
                self.idx += 1
                self._reset_step_state()
            else:
                self.completed = True
                self._progress = 1.0
                self._hint = "All steps complete! Click Restart to practice again or Close to hide."

    def update(self, now, dt, sim_state, tip, openness, wrist_deg, wrist_enabled=True):
        with self._lock:
            if not self.active or self.completed:
                return
            if self._advance_at is not None:
                self._progress = 1.0
                if now >= self._advance_at:
                    if self.idx + 1 < len(self.steps):
                        self.idx += 1
                        self._reset_step_state()
                    else:
                        self.completed = True
                        self._progress = 1.0
                        self._hint = "All steps complete! Click Restart to practice again or Close to hide."
                return

            step_id = self.steps[self.idx][0]
            tracking = (sim_state == "tracking")
            active_hand = sim_state in ("ramping", "tracking")
            done = False

            if step_id == "neutral":
                if active_hand and (not wrist_enabled or max(abs(x) for x in wrist_deg) < 28.0):
                    self._hold_s += dt
                    self._progress = clamp(self._hold_s / 0.6, 0.0, 1.0)
                    self._hint = f"Nice! Hold steady in neutral pose... {int(self._progress * 100)}%"
                    if self._hold_s >= 0.6:
                        done = True
                elif active_hand:
                    self._hold_s = max(0.0, self._hold_s - dt)
                    self._progress = clamp(self._hold_s / 0.6, 0.0, 1.0)
                    self._hint = (
                        f"Hand seen! Straighten wrist toward neutral "
                        f"(P={wrist_deg[0]:+.0f}, Y={wrist_deg[1]:+.0f}, R={wrist_deg[2]:+.0f} deg)"
                    )
                else:
                    self._hold_s = 0.0
                    self._progress = 0.0
                    self._hint = "Show your hand in front of the webcam..."

            elif step_id == "move_yz":
                if tracking:
                    if self._min_xyz is None:
                        self._min_xyz = list(tip)
                        self._max_xyz = list(tip)
                    for i in range(3):
                        self._min_xyz[i] = min(self._min_xyz[i], tip[i])
                        self._max_xyz[i] = max(self._max_xyz[i], tip[i])
                    dy = self._max_xyz[1] - self._min_xyz[1]
                    dz = self._max_xyz[2] - self._min_xyz[2]
                    py = clamp(dy / 0.08, 0.0, 1.0)
                    pz = clamp(dz / 0.06, 0.0, 1.0)
                    self._progress = 0.5 * (py + pz)
                    self._hint = f"Left/Right: {dy*100:.0f}/8 cm  |  Up/Down: {dz*100:.0f}/6 cm"
                    if dy >= 0.08 and dz >= 0.06:
                        done = True
                else:
                    self._hint = "Keep your hand in view and move it left/right & up/down."

            elif step_id == "move_x":
                if tracking:
                    if self._min_xyz is None:
                        self._min_xyz = list(tip)
                        self._max_xyz = list(tip)
                    self._min_xyz[0] = min(self._min_xyz[0], tip[0])
                    self._max_xyz[0] = max(self._max_xyz[0], tip[0])
                    dx = self._max_xyz[0] - self._min_xyz[0]
                    self._progress = clamp(dx / 0.05, 0.0, 1.0)
                    self._hint = f"Forward/Back travel: {dx*100:.1f}/5.0 cm"
                    if dx >= 0.05:
                        done = True
                else:
                    self._hint = "Keep your hand in view and move it closer/further from the camera."

            elif step_id == "gripper":
                if tracking:
                    if openness >= 0.80:
                        self._saw_open = True
                    if openness <= 0.25:
                        self._saw_closed = True
                    p_open = 1.0 if self._saw_open else clamp(openness / 0.80, 0.0, 0.9)
                    p_close = 1.0 if self._saw_closed else clamp((1.0 - openness) / 0.75, 0.0, 0.9)
                    self._progress = 0.5 * (p_open + p_close)
                    self._hint = (
                        f"Open palm: {'DONE' if self._saw_open else f'{openness*100:.0f}% (spread wide)'}  |  "
                        f"Closed fist: {'DONE' if self._saw_closed else 'make a fist'}"
                    )
                    if self._saw_open and self._saw_closed:
                        done = True
                else:
                    self._hint = "Show your hand and try opening your palm wide, then closing into a fist."

            elif step_id in ("pitch", "yaw", "roll"):
                idx_a = {"pitch": 0, "yaw": 1, "roll": 2}[step_id]
                need = {"pitch": 30.0, "yaw": 22.0, "roll": 45.0}[step_id]
                if not wrist_enabled:
                    self._hint = "Wrist orientation is currently OFF — turn on Wrist Orientation to practice (or click Skip)."
                elif tracking:
                    val = wrist_deg[idx_a]
                    if self._min_pyr[idx_a] is None:
                        self._min_pyr[idx_a] = val
                        self._max_pyr[idx_a] = val
                    self._min_pyr[idx_a] = min(self._min_pyr[idx_a], val)
                    self._max_pyr[idx_a] = max(self._max_pyr[idx_a], val)
                    span = self._max_pyr[idx_a] - self._min_pyr[idx_a]
                    self._progress = clamp(span / need, 0.0, 1.0)
                    self._hint = f"Current {step_id}: {val:+.0f} deg  |  Range covered: {span:.0f}/{need:.0f} deg"
                    if span >= need:
                        done = True
                else:
                    self._hint = f"Keep your hand in view and try {step_id}ing your wrist."

            elif step_id == "clutch_safety":
                if sim_state in ("holding", "waiting"):
                    self._hold_s += dt
                    self._progress = clamp(self._hold_s / 0.6, 0.0, 1.0)
                    self._hint = f"Arm holding safely with no hand in view... {int(self._progress * 100)}%"
                    if self._hold_s >= 0.6:
                        done = True
                else:
                    self._hold_s = 0.0
                    self._progress = 0.0
                    self._hint = "Drop your hand out of camera view (or click Next/Skip to finish)."

            if done:
                self._progress = 1.0
                self._hint = "Great job! Advancing..."
                self._advance_at = now + 0.65

    def snapshot(self):
        with self._lock:
            total = len(self.steps)
            if self.completed:
                return {
                    "active": self.active,
                    "completed": True,
                    "step_num": total,
                    "total_steps": total,
                    "step_id": "done",
                    "title": "Tutorial Complete!",
                    "instruction": "You've practiced every gesture safely in simulation. Continue exploring here, or click ARM when your workspace is clear and ready.",
                    "hint": self._hint,
                    "progress": 1.0,
                }
            sid, title, inst = self.steps[self.idx]
            return {
                "active": self.active,
                "completed": False,
                "step_num": self.idx + 1,
                "total_steps": total,
                "step_id": sid,
                "title": title,
                "instruction": inst,
                "hint": self._hint,
                "progress": round(self._progress, 3),
            }


def preview_target(obs, ws, a, scale_ref=None):
    """Compute preview Cartesian target and openness for a detected hand (used while disarmed)."""
    ref_scale = scale_ref if scale_ref is not None else obs.scale
    anchor = HandObs(obs.timestamp, u=0.5, v=0.5, scale=ref_scale, openness=0.0, roll=0.0)
    (dx, dy, dz), _ = map_hand_to_delta(
        obs, anchor, a.mode, a.scale_x, a.scale_y, a.scale_z, mirror=a.mirror
    )
    p = ws.clamp_tip([ws.ready_tip[0] + dx, ws.ready_tip[1] + dy, ws.ready_tip[2] + dz])
    return p, clamp(obs.openness, 0.0, 1.0)


class GestureFollower:
    """Turns asynchronous HandObs into smooth 100 Hz joint targets (q[6], v[6], q7, v7).

    Tracks 3D arm position (J1-J3), full 3-DOF wrist orientation (J4 pitch, J5 yaw, J6 roll),
    and continuous palm-openness gripper interpolation (J7). Supports a gentle cosine-eased engage
    ramp (--engage-s) whenever arming or acquiring a hand.
    """
    WRIST_LIMITS = ((-0.95, 0.95), (-1.22, 1.22), (-1.92, 1.92))  # pitch ±54°, yaw ±70°, roll ±110°

    def __init__(self, ws, q_ready, q7_init, a):
        self.ws = ws
        self.a = a
        self.p_cmd = list(ws.ready_tip)
        self.v_cmd = [0.0, 0.0, 0.0]
        self.q_cmd = list(q_ready)
        self.pyr_cmd = [0.0, 0.0, 0.0]   # (pitch_j4_offset, yaw_j5, roll_j6)
        self.w_cmd = [0.0, 0.0, 0.0]     # 2nd-order angular velocity (rad/s) for smooth J4-J6
        self.q7_cmd = q7_init
        self.v7_cmd = 0.0

        self.anchor = None
        self.anchor_tip = list(ws.ready_tip)
        self.anchor_pyr = [0.0, 0.0, 0.0]
        self.anchor_handedness = ""
        self.wrist_zero_R = None         # optional calibrated neutral hand pose (3x3 in robot wrist frame)
        self.wrist_relative = (a.anchor_mode == "relative")
        self.force_relative_next = False
        self.seen_since = None
        self.last_seen_t = None
        self.last_obs_ts = None
        self.state = "waiting"   # waiting | acquiring | ramping | tracking | holding

        # Engage ramp state: smoothly interpolates from ramp_*0 -> live goal over engage_s
        self.ramp_t0 = None
        self.ramp_p0 = list(ws.ready_tip)
        self.ramp_pyr0 = [0.0, 0.0, 0.0]
        self.ramp_q7_0 = q7_init

        self.f_xyz = [OneEuro(a.filter_min_cutoff, a.filter_beta) for _ in range(3)]
        self.f_open = OneEuro(max(1.5, a.filter_min_cutoff), a.filter_beta * 2.0)
        # Calmer One-Euro filter for monocular 3D world_landmarks wrist angles (suppresses Z jitter)
        self.f_pyr = [OneEuro(0.60, 0.015, d_cutoff=1.0) for _ in range(3)]
        self.pyr_unwrapped = [None, None, None]
        self.p_goal = list(ws.ready_tip)
        self.tip_goal = list(ws.ready_tip)
        self.pyr_goal = [0.0, 0.0, 0.0]
        self.q7_goal = q7_init
        self.last_openness = clamp(
            (q7_init - a.gripper_closed_rad) / max(a.gripper_open_rad - a.gripper_closed_rad, 1e-4),
            0.0, 1.0,
        )

    def request_reanchor(self):
        self.anchor = None
        self.anchor_handedness = ""
        self.pyr_unwrapped = [None, None, None]
        self.seen_since = None
        self.force_relative_next = True
        self.state = "waiting"

    def zero_wrist_from_obs(self, obs):
        """Calibrate the current comfortable hand posture as exact level (0, 0, 0) wrist."""
        if obs is None or obs.palm_rot is None:
            return False
        obs = self._stabilize_obs_handedness(obs)
        M = _cam_to_robot_mat(self.a.mode)
        self.wrist_zero_R = _mat3_mul(M, obs.palm_rot)
        self.anchor_pyr = [0.0, 0.0, 0.0]
        self.pyr_unwrapped = [0.0, 0.0, 0.0]
        for i in range(3):
            self.f_pyr[i].reset(0.0)
        self.pyr_goal = [0.0, 0.0, 0.0]
        return True

    def reset_wrist_zero(self):
        """Clear custom wrist calibration and return to default upright/horizontal neutral."""
        self.wrist_zero_R = None
        self.pyr_unwrapped = [None, None, None]

    def start_engage_ramp(self, now):
        """Begin a smooth cosine-eased ramp from the current commanded pose to live goals."""
        self.ramp_t0 = now if self.a.engage_s > 0.0 else None
        self.ramp_p0 = list(self.p_cmd)
        self.ramp_pyr0 = list(self.pyr_cmd)
        self.ramp_q7_0 = self.q7_cmd
        self.state = "ramping" if self.ramp_t0 is not None else "tracking"

    def _compute_tip_goal(self, p_goal, pyr_goal, wrist_enabled):
        """Actual expected 3D gripper tip including J4/J5 wrist pitch/yaw (for target visualization)."""
        q_gl, err = K.ik_level(p_goal, self.q_cmd[:3])
        if err >= 1e-3:
            return list(p_goal)
        if not wrist_enabled:
            return K.tip(q_gl)
        q4 = clamp(q_gl[1] - q_gl[2] + pyr_goal[0], -1.48, 1.48)
        return K.tip([q_gl[0], q_gl[1], q_gl[2], q4, pyr_goal[1], pyr_goal[2]])

    def _stabilize_obs_handedness(self, obs):
        """Prevent transient MediaPipe Left/Right label flips during deep forearm twists."""
        if (
            self.anchor_handedness
            and obs.handedness
            and obs.handedness != self.anchor_handedness
            and obs.palm_rot is not None
        ):
            return dataclasses.replace(
                obs,
                palm_rot=_flip_palm_handedness(obs.palm_rot),
                handedness=self.anchor_handedness,
            )
        return obs

    def _update_goal_from_obs(self, obs, dt_obs):
        a = self.a
        obs = self._stabilize_obs_handedness(obs)
        (dx, dy, dz), _ = map_hand_to_delta(
            obs, self.anchor, a.mode, a.scale_x, a.scale_y, a.scale_z, mirror=a.mirror
        )
        fdx = self.f_xyz[0].update(dx, dt_obs)
        fdy = self.f_xyz[1].update(dy, dt_obs)
        fdz = self.f_xyz[2].update(dz, dt_obs)
        self.p_goal = self.ws.clamp_tip([
            self.anchor_tip[0] + fdx,
            self.anchor_tip[1] + fdy,
            self.anchor_tip[2] + fdz,
        ])
        self.last_openness = clamp(self.f_open.update(obs.openness, dt_obs), 0.0, 1.0)
        self.q7_goal = a.gripper_closed_rad + self.last_openness * (
            a.gripper_open_rad - a.gripper_closed_rad
        )
        dpyr = map_hand_to_wrist_pyr(
            obs, self.anchor, a.mode, mirror=a.mirror, scale=a.wrist_scale,
            relative=self.wrist_relative, zero_R=self.wrist_zero_R,
        )
        # Unwrap continuously relative to previous sample to prevent ±180° wrap-around whips
        pyr_new = []
        for i in range(3):
            raw = dpyr[i]
            prev = self.pyr_unwrapped[i]
            if prev is None:
                unwrapped = raw
            else:
                unwrapped = prev + wrap_pi(raw - prev)
            self.pyr_unwrapped[i] = unwrapped
            filt = self.f_pyr[i].update(unwrapped, dt_obs)
            pyr_new.append(clamp(self.anchor_pyr[i] + filt, *self.WRIST_LIMITS[i]))
        self.pyr_goal = pyr_new

    def step_to_goal(self, p_goal, pyr_goal, q7_goal, active, now, wrist_enabled=True, hold_state="holding"):
        """Advance one DT (10 ms) tick tracking an explicit (p_goal, pyr_goal, q7_goal)."""
        a = self.a
        self.p_goal = list(p_goal)
        self.pyr_goal = list(pyr_goal)
        self.q7_goal = q7_goal
        self.tip_goal = self._compute_tip_goal(self.p_goal, self.pyr_goal, wrist_enabled)

        if active:
            if self.ramp_t0 is not None and a.engage_s > 0.0 and (now - self.ramp_t0) < a.engage_s:
                self.state = "ramping"
            else:
                self.ramp_t0 = None
                self.state = "tracking"
        else:
            self.state = hold_state

        # Compute blended target during gentle engage ramp (cosine S-curve, 0 -> 1 over engage_s)
        target_pyr = self.pyr_goal if wrist_enabled else [0.0, 0.0, 0.0]
        if self.state == "ramping" and self.ramp_t0 is not None and a.engage_s > 0.0:
            s = ease((now - self.ramp_t0) / a.engage_s)
            p_eff = [self.ramp_p0[i] + s * (self.p_goal[i] - self.ramp_p0[i]) for i in range(3)]
            pyr_eff = [self.ramp_pyr0[i] + s * (target_pyr[i] - self.ramp_pyr0[i]) for i in range(3)]
            q7_eff = self.ramp_q7_0 + s * (self.q7_goal - self.ramp_q7_0)
            speed_scale = 0.35 + 0.65 * s
        else:
            p_eff = self.p_goal
            pyr_eff = target_pyr
            q7_eff = self.q7_goal
            speed_scale = 1.0

        # Smooth 2nd-order acceleration- and speed-limited Cartesian tracking (zero overshoot)
        max_v = a.max_tip_speed * speed_scale
        max_a = a.max_tip_accel * speed_scale
        if active:
            err = [p_eff[i] - self.p_cmd[i] for i in range(3)]
            dist = math.sqrt(err[0] * err[0] + err[1] * err[1] + err[2] * err[2])
            if dist > 1e-6:
                v_mag = min(max_v, math.sqrt(2.0 * max_a * dist), dist * 8.0)
                v_des = [err[i] / dist * v_mag for i in range(3)]
            else:
                v_des = [0.0, 0.0, 0.0]
        else:
            v_des = [0.0, 0.0, 0.0]

        dv = [v_des[i] - self.v_cmd[i] for i in range(3)]
        dv_norm = math.sqrt(dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2])
        max_dv = max_a * DT
        if dv_norm > max_dv:
            sc = max_dv / dv_norm
            self.v_cmd = [self.v_cmd[i] + dv[i] * sc for i in range(3)]
        else:
            self.v_cmd = v_des

        p_next = self.ws.clamp_tip([self.p_cmd[i] + self.v_cmd[i] * DT for i in range(3)])
        q_lvl, ik_err = K.ik_level(p_next, self.q_cmd[:3])

        # Smooth 2nd-order wrist tracking (continuous velocity w_cmd eliminates 30 Hz camera stutter!)
        max_w = a.max_wrist_speed * speed_scale
        max_wa = getattr(a, "max_wrist_accel", 5.0) * speed_scale
        pyr_next = [0.0, 0.0, 0.0]
        for i in range(3):
            if active or not wrist_enabled:
                e = pyr_eff[i] - self.pyr_cmd[i]
                # Small static deadband (~0.7 deg) suppresses monocular Z micro-chatter at rest
                if wrist_enabled and abs(e) < 0.012 and abs(self.w_cmd[i]) < 0.04:
                    w_des = 0.0
                else:
                    w_mag = min(max_w, math.sqrt(2.0 * max_wa * abs(e)), abs(e) * 6.0)
                    w_des = math.copysign(w_mag, e)
            else:
                w_des = 0.0
            dw = clamp(w_des - self.w_cmd[i], -max_wa * DT, max_wa * DT)
            self.w_cmd[i] += dw
            pyr_next[i] = clamp(self.pyr_cmd[i] + self.w_cmd[i] * DT, *self.WRIST_LIMITS[i])

        q4_target = clamp(q_lvl[1] - q_lvl[2] + pyr_next[0], -1.48, 1.48)
        q_cand = [q_lvl[0], q_lvl[1], q_lvl[2], q4_target, pyr_next[1], pyr_next[2]]

        # Joint-speed cap (J1-J3: max_joint_speed; J4 couples to J2-J3 + wrist pitch; J5-J6: max_wrist_speed)
        max_dq_arm = a.max_joint_speed * speed_scale * DT
        max_dw_tick = max_w * DT
        dq_caps = (max_dq_arm, max_dq_arm, max_dq_arm, max_dw_tick + 2.0 * max_dq_arm, max_dw_tick, max_dw_tick)
        q_next = [
            self.q_cmd[i] + clamp(q_cand[i] - self.q_cmd[i], -dq_caps[i], dq_caps[i])
            for i in range(6)
        ]
        # If wrist pitch near floor violates tip_z or joint limits, gracefully hold current wrist
        if ik_err < 1e-3 and not self.ws.is_safe_q(q_next):
            q4_safe = clamp(q_lvl[1] - q_lvl[2] + self.pyr_cmd[0], -1.48, 1.48)
            q_fb = [q_lvl[0], q_lvl[1], q_lvl[2], q4_safe, self.pyr_cmd[1], self.pyr_cmd[2]]
            q_next = [
                self.q_cmd[i] + clamp(q_fb[i] - self.q_cmd[i], -dq_caps[i], dq_caps[i])
                for i in range(6)
            ]
            self.w_cmd = [0.0, 0.0, 0.0]

        if ik_err < 1e-3 and self.ws.is_safe_q(q_next):
            v_q = [(q_next[i] - self.q_cmd[i]) / DT for i in range(6)]
            self.q_cmd = q_next
            self.pyr_cmd = [q_next[3] - (q_next[1] - q_next[2]), q_next[4], q_next[5]]
            # Track the level-reference tip so J4/J5 wrist tilts don't feed back into J1-J3
            self.p_cmd = K.tip(K.level_q(*q_next[:3]))
        else:
            v_q = [0.0] * 6
            self.v_cmd = [0.0, 0.0, 0.0]
            self.w_cmd = [0.0, 0.0, 0.0]

        # Smooth gripper (J7) tracking
        g_spd = a.gripper_speed * speed_scale
        if active:
            e7 = q7_eff - self.q7_cmd
            v7_des = clamp(e7 * 8.0, -g_spd, g_spd)
            if abs(e7) > 1e-5:
                v7_brake = math.sqrt(2.0 * (g_spd * 6.0) * abs(e7))
                v7_des = clamp(v7_des, -v7_brake, v7_brake)
        else:
            v7_des = 0.0
        dv7 = clamp(v7_des - self.v7_cmd, -g_spd * 6.0 * DT, g_spd * 6.0 * DT)
        self.v7_cmd += dv7
        q7_next = clamp(self.q7_cmd + self.v7_cmd * DT, a.gripper_closed_rad, a.gripper_open_rad)
        v7 = (q7_next - self.q7_cmd) / DT
        self.q7_cmd = q7_next

        return list(self.q_cmd), v_q, self.q7_cmd, v7

    def step(self, obs, now, wrist_enabled=True):
        """Advance one DT (10 ms) control tick from HandObs. Returns (q_des[6], v_des[6], q7_des, v7_des)."""
        a = self.a
        fresh_hand = obs is not None and (now - obs.timestamp) <= a.hand_stale_s
        hold_state = "waiting"

        if fresh_hand:
            self.last_seen_t = now
            if self.anchor is None:
                if self.seen_since is None:
                    self.seen_since = now
                    hold_state = "acquiring"
                elif (now - self.seen_since) >= a.anchor_hold:
                    use_relative = self.force_relative_next or (a.anchor_mode == "relative")
                    self.force_relative_next = False
                    self.anchor_handedness = obs.handedness or ""
                    if use_relative:
                        self.anchor = obs
                        self.anchor_tip = list(self.p_cmd)
                        self.anchor_pyr = list(self.pyr_cmd) if self.wrist_relative else [0.0, 0.0, 0.0]
                    else:
                        # Center mode: image center (0.5, 0.5) maps to ready_tip; depth anchors to
                        # hand on acquire; wrist orientation is absolute against neutral hand pose.
                        self.anchor = HandObs(
                            obs.timestamp, u=0.5, v=0.5, scale=obs.scale, openness=0.0,
                            roll=0.0, palm_rot=obs.palm_rot, handedness=self.anchor_handedness,
                        )
                        self.anchor_tip = list(self.ws.ready_tip)
                        self.anchor_pyr = [0.0, 0.0, 0.0]

                    (dx0, dy0, dz0), _ = map_hand_to_delta(
                        obs, self.anchor, a.mode, a.scale_x, a.scale_y, a.scale_z, mirror=a.mirror
                    )
                    dpyr0 = map_hand_to_wrist_pyr(
                        obs, self.anchor, a.mode, mirror=a.mirror, scale=a.wrist_scale,
                        relative=self.wrist_relative, zero_R=self.wrist_zero_R,
                    )
                    self.f_xyz[0].reset(dx0)
                    self.f_xyz[1].reset(dy0)
                    self.f_xyz[2].reset(dz0)
                    self.f_open.reset(obs.openness)
                    for i in range(3):
                        self.pyr_unwrapped[i] = dpyr0[i]
                        self.f_pyr[i].reset(dpyr0[i])
                    self.last_obs_ts = obs.timestamp
                    self._update_goal_from_obs(obs, 0.033)
                    self.start_engage_ramp(now)
                else:
                    hold_state = "acquiring"
            else:
                if self.last_obs_ts != obs.timestamp:
                    dt_obs = (obs.timestamp - self.last_obs_ts) if self.last_obs_ts is not None else 0.033
                    self.last_obs_ts = obs.timestamp
                    self._update_goal_from_obs(obs, dt_obs)
        else:
            self.seen_since = None
            if self.anchor is not None:
                if a.clutch_timeout > 0 and self.last_seen_t is not None and (now - self.last_seen_t) >= a.clutch_timeout:
                    self.anchor = None
                    self.anchor_handedness = ""
                    self.pyr_unwrapped = [None, None, None]
                    self.ramp_t0 = None
                    hold_state = "waiting"
                else:
                    hold_state = "holding"
            else:
                hold_state = "waiting"

        active = fresh_hand and (self.anchor is not None)
        return self.step_to_goal(
            self.p_goal, self.pyr_goal, self.q7_goal, active, now,
            wrist_enabled=wrist_enabled, hold_state=hold_state,
        )


# ---------------------------------------------------------------- vision & preview

def ensure_model(path):
    if os.path.exists(path):
        return path
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    print(f"downloading MediaPipe hand_landmarker.task to {path} ...")
    tmp = path + ".tmp"
    urllib.request.urlretrieve(MODEL_URL, tmp)
    os.replace(tmp, path)
    return path


# V4L2 ioctl constants for Linux camera & resolution probing (no external tools required)
_VIDIOC_QUERYCAP = 0x80685600
_VIDIOC_ENUM_FMT = 0xC0405602
_VIDIOC_ENUM_FRAMESIZES = 0xC02C564A
_VIDIOC_ENUM_FRAMEINTERVALS = 0xC034564B
_V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
_V4L2_CAP_VIDEO_CAPTURE = 0x00000001
_V4L2_CAP_DEVICE_CAPS = 0x80000000
_RES_PRESETS = {"480p": (640, 480), "720p": (1280, 720), "1080p": (1920, 1080), "4k": (3840, 2160)}


def probe_v4l2_cameras():
    """Return list of real V4L2 video-capture cameras with supported formats & (w, h, max_fps)."""
    cams = []
    for dev in sorted(glob.glob("/dev/video*")):
        try:
            fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
        except OSError as e:
            cams.append({"dev": dev, "name": "", "error": str(e), "formats": {}})
            continue
        try:
            cap = bytearray(104)
            fcntl.ioctl(fd, _VIDIOC_QUERYCAP, cap)
            card = cap[16:48].split(b"\0", 1)[0].decode(errors="replace")
            caps, dev_caps = struct.unpack_from("<II", cap, 84)
            eff = dev_caps if (caps & _V4L2_CAP_DEVICE_CAPS) else caps
            if not (eff & _V4L2_CAP_VIDEO_CAPTURE):
                continue  # skip metadata-only V4L2 nodes
            formats = {}
            idx = 0
            while True:
                fmt = bytearray(64)
                struct.pack_into("<II", fmt, 0, idx, _V4L2_BUF_TYPE_VIDEO_CAPTURE)
                try:
                    fcntl.ioctl(fd, _VIDIOC_ENUM_FMT, fmt)
                except OSError:
                    break
                fourcc = struct.unpack_from("<I", fmt, 44)[0]
                fcc = struct.pack("<I", fourcc).decode("ascii", errors="replace")
                sizes = []
                sidx = 0
                while True:
                    fs = bytearray(44)
                    struct.pack_into("<II", fs, 0, sidx, fourcc)
                    try:
                        fcntl.ioctl(fd, _VIDIOC_ENUM_FRAMESIZES, fs)
                    except OSError:
                        break
                    if struct.unpack_from("<I", fs, 8)[0] == 1:  # discrete
                        w, h = struct.unpack_from("<II", fs, 12)
                        fps_vals = []
                        fidx = 0
                        while True:
                            fi = bytearray(52)
                            struct.pack_into("<IIII", fi, 0, fidx, fourcc, w, h)
                            try:
                                fcntl.ioctl(fd, _VIDIOC_ENUM_FRAMEINTERVALS, fi)
                            except OSError:
                                break
                            if struct.unpack_from("<I", fi, 16)[0] == 1:
                                num, den = struct.unpack_from("<II", fi, 20)
                                if num:
                                    fps_vals.append(round(den / num))
                            fidx += 1
                        sizes.append((w, h, max(fps_vals) if fps_vals else 0))
                    sidx += 1
                if sizes:
                    sizes.sort(key=lambda t: (t[0] * t[1], t[2]), reverse=True)
                    formats[fcc] = sizes
                idx += 1
            cams.append({"dev": dev, "name": card, "error": None, "formats": formats})
        except OSError:
            pass
        finally:
            os.close(fd)
    return cams


def print_cameras():
    cams = probe_v4l2_cameras()
    if not cams:
        print("No /dev/video* cameras found.")
        return
    for cam in cams:
        if cam["error"]:
            print(f"{cam['dev']}: {cam['error']}")
            continue
        print(f"{cam['dev']}  {cam['name']}")
        for fcc, sizes in cam["formats"].items():
            modes = ", ".join(f"{w}x{h}@{fps}fps" for w, h, fps in sizes)
            print(f"  {fcc}: {modes}")


def parse_resolution(spec):
    """Parse '1280x720', '1080p', 'max', or 'auto'."""
    s = spec.strip().lower()
    if s in ("auto", "max"):
        return s
    if s in _RES_PRESETS:
        return _RES_PRESETS[s]
    if "x" in s:
        parts = s.split("x", 1)
        if len(parts) == 2 and parts[0].isdigit() and parts[1].isdigit():
            return (int(parts[0]), int(parts[1]))
    raise ValueError(f"invalid --resolution {spec!r}; use WxH (e.g. 1280x720, 1920x1080), 480p/720p/1080p, auto, or max")


def select_camera_mode(cam_arg, res_spec, width_arg, height_arg, target_fps):
    """Resolve (cam_src, is_file, cam_name, width, height, fourcc) using V4L2 capabilities."""
    if isinstance(cam_arg, str) and os.path.isfile(cam_arg):
        return cam_arg, True, os.path.basename(cam_arg), width_arg or 640, height_arg or 480, None

    cams = [c for c in probe_v4l2_cameras() if not c["error"]]
    cam_info = None
    if str(cam_arg).lower() == "auto":
        if cams:
            cam_info = cams[0]
            cam_src = cam_info["dev"]
        else:
            cam_src = 0
    elif str(cam_arg).isdigit():
        idx = int(cam_arg)
        dev = f"/dev/video{idx}"
        cam_info = next((c for c in cams if c["dev"] == dev), None)
        cam_src = dev if cam_info else idx
    else:
        cam_src = cam_arg
        cam_info = next((c for c in cams if c["dev"] == cam_arg), None)

    cam_name = cam_info["name"] if cam_info else str(cam_src)
    # Explicit --width/--height override --resolution if supplied
    if width_arg is not None or height_arg is not None:
        req = (width_arg or 1280, height_arg or 720)
    else:
        req = parse_resolution(res_spec)

    # Flatten available modes: prefer MJPG over YUYV at equal/higher fps
    avail = []
    if cam_info:
        for fcc, sizes in cam_info["formats"].items():
            for w, h, fps in sizes:
                avail.append((w, h, fps, fcc))

    if isinstance(req, tuple):
        rw, rh = req
        # Pick the format that gives the highest fps at the requested resolution
        exact = [m for m in avail if m[0] == rw and m[1] == rh]
        if exact:
            exact.sort(key=lambda m: (m[2], 1 if m[3] == "MJPG" else 0), reverse=True)
            w, h, _, fcc = exact[0]
            return cam_src, False, cam_name, w, h, fcc
        return cam_src, False, cam_name, rw, rh, "MJPG"

    # req is 'auto' (best <= 1280x720 at >= target_fps) or 'max' (highest resolution at >= target_fps)
    if avail:
        fast = [m for m in avail if m[2] >= target_fps]
        pool = fast if fast else avail
        if req == "auto":
            capped = [m for m in pool if m[0] <= 1280 and m[1] <= 720]
            if capped:
                pool = capped
        pool.sort(key=lambda m: (m[0] * m[1], m[2], 1 if m[3] == "MJPG" else 0), reverse=True)
        w, h, _, fcc = pool[0]
        return cam_src, False, cam_name, w, h, fcc

    return cam_src, False, cam_name, 1280 if req != "max" else 1920, 720 if req != "max" else 1080, "MJPG"


class WebPreviewServer:
    """Zero-dependency MJPEG HTTP preview + unified always-on Sim & Real-Robot Arm/Disarm UI."""
    _INDEX_HTML = b"""<!doctype html>
<html><head><meta charset="utf-8"><title>B601-RS Hand Follow</title>
<style>
  body{margin:0;background:#121418;color:#e6e8ec;font-family:system-ui,sans-serif;display:flex;flex-direction:column;align-items:center}
  .bar{width:100%;box-sizing:border-box;padding:10px 16px;background:#1b1f26;border-bottom:1px solid #2b313c;display:flex;flex-wrap:wrap;gap:10px;align-items:center;justify-content:center}
  .stat{display:inline-flex;align-items:center;gap:6px;font-family:ui-monospace,monospace;font-size:13px;color:#cbd5e1;padding:0 6px}
  .dot{width:8px;height:8px;border-radius:50%;display:inline-block;background:#64748b}
  .dot.sim{background:#38bdf8} .dot.armed{background:#4ade80} .dot.transition{background:#fbbf24}
  button{border:0;border-radius:6px;padding:7px 14px;font-weight:700;font-size:13px;cursor:pointer;color:#fff}
  button:disabled{opacity:.38;cursor:not-allowed}
  #btn-arm{background:#16a34a} #btn-disarm{background:#d97706}
  #btn-pause{background:#0284c7} #btn-wrist{background:#7c3aed} #btn-reanchor{background:#2563eb} #btn-tut{background:#0d9488} #btn-quit{background:#dc2626}
  .meta{font-family:monospace;font-size:13px;color:#94a3b8}
  .err{width:100%;box-sizing:border-box;padding:6px 16px;background:#7f1d1d;color:#fecaca;font-size:13px;text-align:center;display:none}
  .tut{width:100%;box-sizing:border-box;padding:10px 18px;background:#0f2937;border-bottom:1px solid #1e3a5f;display:none;flex-direction:column;gap:6px}
  .tut-top{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
  .tut-step{color:#2dd4bf;font-size:11px;font-weight:700;letter-spacing:.06em;text-transform:uppercase}
  .tut-title{font-weight:700;font-size:15px;color:#f8fafc}
  .tut-inst{font-size:13px;color:#cbd5e1;line-height:1.4}
  .tut-bar{width:100%;max-width:420px;height:6px;background:#1e293b;border-radius:4px;overflow:hidden}
  .tut-fill{height:100%;width:0%;background:#22c55e;transition:width .15s linear}
  .tut-hint{font-family:monospace;font-size:12px;color:#86efac}
  .tut-btn{padding:4px 10px;font-size:12px;background:#334155}
  img{max-width:100vw;max-height:calc(100vh - 110px);margin-top:8px;border-radius:4px}
</style></head><body>
<div class="bar">
  <span class="stat"><span id="sim-dot" class="dot sim"></span>Sim: <b id="sim-txt">starting</b></span>
  <span class="stat"><span id="hw-dot" class="dot"></span>can0: <b id="hw-txt">disarmed</b></span>
  <button id="btn-arm" onclick="cmd('arm')">ARM</button>
  <button id="btn-disarm" onclick="cmd('disarm')" style="display:none">DISARM (Return to Rest)</button>
  <button id="btn-pause" onclick="cmd('pause')">Pause Sim</button>
  <button id="btn-wrist" onclick="cmd('wrist')">Wrist: ON</button>
  <button id="btn-zero-wrist" style="background:#4f46e5" onclick="cmd('wrist/zero')">Set Level Wrist</button>
  <button id="btn-reanchor" onclick="cmd('reanchor')">Re-anchor</button>
  <button id="btn-tut" onclick="cmd('tutorial/start')">Tutorial</button>
  <button id="btn-quit" onclick="cmd('quit')">Quit</button>
  <span id="meta" class="meta"></span>
</div>
<div id="err" class="err"></div>
<div id="tut" class="tut">
  <div class="tut-top">
    <span id="tut-step" class="tut-step">STEP 1 OF 8</span>
    <span id="tut-title" class="tut-title"></span>
    <button class="tut-btn" onclick="cmd('tutorial/next')">Next / Skip</button>
    <button class="tut-btn" onclick="cmd('tutorial/start')">Restart</button>
    <button class="tut-btn" onclick="cmd('tutorial/stop')">Close</button>
  </div>
  <div id="tut-inst" class="tut-inst"></div>
  <div class="tut-bar"><div id="tut-fill" class="tut-fill"></div></div>
  <div class="tut-hint" id="tut-hint"></div>
</div>
<img src="/stream.mjpg"/>
<script>
async function cmd(action){ await fetch('/api/' + action, {method:'POST'}); poll(); }
async function poll(){
  try{
    const r = await fetch('/api/status'); const s = await r.json();
    const simSt = (s.sim_state || s.state || 'waiting').toLowerCase();
    const realSt = (s.real_state || 'disarmed').toLowerCase();
    document.getElementById('sim-txt').textContent = simSt;
    document.getElementById('sim-dot').className = 'dot ' + (simSt === 'paused' ? 'transition' : 'sim');
    const trans = ['connecting','stiffening','lifting','ramping','disarming','releasing'].includes(realSt);
    document.getElementById('hw-txt').textContent = realSt;
    document.getElementById('hw-dot').className = 'dot ' + (realSt === 'disarmed' ? '' : (trans ? 'transition' : 'armed'));
    const isDisarmed = (realSt === 'disarmed');
    document.getElementById('btn-arm').style.display = isDisarmed ? 'inline-block' : 'none';
    document.getElementById('btn-disarm').style.display = isDisarmed ? 'none' : 'inline-block';
    document.getElementById('btn-disarm').disabled = (realSt === 'disarming' || realSt === 'releasing');
    document.getElementById('btn-pause').textContent = s.paused ? 'Resume Sim' : 'Pause Sim';
    document.getElementById('btn-wrist').textContent = s.wrist_enabled ? 'Wrist: ON' : 'Wrist: OFF';
    const errEl = document.getElementById('err');
    if (s.real_error) { errEl.textContent = s.real_error; errEl.style.display = 'block'; }
    else { errEl.style.display = 'none'; }
    const tutEl = document.getElementById('tut');
    const t = s.tutorial;
    if (t && t.active) {
      tutEl.style.display = 'flex';
      document.getElementById('tut-step').textContent = t.completed ? 'COMPLETE' : `STEP ${t.step_num} OF ${t.total_steps}`;
      document.getElementById('tut-title').textContent = t.title || '';
      document.getElementById('tut-inst').textContent = t.instruction || '';
      document.getElementById('tut-fill').style.width = `${Math.round((t.progress || 0) * 100)}%`;
      document.getElementById('tut-hint').textContent = t.hint || '';
    } else {
      tutEl.style.display = 'none';
    }
    const p = s.tip || [0,0,0];
    const w = s.wrist_deg || [0,0,0];
    document.getElementById('meta').textContent =
      `tip=(${p[0].toFixed(3)}, ${p[1]>=0?'+':''}${p[1].toFixed(3)}, ${p[2].toFixed(3)}) m  wrist=(${w[0]>=0?'+':''}${w[0].toFixed(0)},${w[1]>=0?'+':''}${w[1].toFixed(0)},${w[2]>=0?'+':''}${w[2].toFixed(0)})deg  gripper=${Math.round((s.openness||0)*100)}%`;
  }catch(e){}
}
setInterval(poll, 250); poll();
</script></body></html>"""

    def __init__(self, port, ctrl=None, status_cb=None, tutorial=None):
        self.port = port
        self.ctrl = ctrl
        self.status_cb = status_cb
        self.tutorial = tutorial
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._jpeg = None
        self._seq = 0
        self._server = None
        self._thread = None
        self._stopped = threading.Event()

    def update(self, jpeg_bytes):
        with self._cond:
            self._jpeg = jpeg_bytes
            self._seq += 1
            self._cond.notify_all()

    def start(self):
        parent = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def _send_json(self, obj, code=200):
                body = json.dumps(obj).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                if parent.ctrl is None:
                    self._send_json({"ok": False}, 503)
                    return
                if self.path == "/api/arm":
                    parent.ctrl.request_arm()
                elif self.path == "/api/disarm":
                    parent.ctrl.request_disarm()
                elif self.path == "/api/pause":
                    parent.ctrl.toggle_pause()
                elif self.path == "/api/wrist":
                    parent.ctrl.toggle_wrist()
                elif self.path == "/api/wrist/zero":
                    parent.ctrl.request_zero_wrist()
                elif self.path == "/api/wrist/reset":
                    parent.ctrl.request_reset_wrist_zero()
                elif self.path == "/api/reanchor":
                    parent.ctrl.request_reanchor()
                elif self.path == "/api/tutorial/start" and parent.tutorial is not None:
                    parent.tutorial.start()
                elif self.path == "/api/tutorial/next" and parent.tutorial is not None:
                    parent.tutorial.next_step()
                elif self.path == "/api/tutorial/stop" and parent.tutorial is not None:
                    parent.tutorial.stop()
                elif self.path == "/api/quit":
                    parent.ctrl.request_quit()
                else:
                    self.send_error(404)
                    return
                self._send_json({"ok": True})

            def do_GET(self):
                if self.path == "/" or self.path == "/index.html":
                    body = parent._INDEX_HTML
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                if self.path == "/api/status":
                    info = parent.status_cb() if parent.status_cb else {}
                    self._send_json({
                        "state": info.get("state", "waiting"),
                        "sim_state": info.get("sim_state", info.get("state", "waiting")),
                        "real_state": info.get("real_state", "disarmed"),
                        "real_error": info.get("real_error", ""),
                        "paused": parent.ctrl.paused if parent.ctrl else False,
                        "wrist_enabled": parent.ctrl.wrist_enabled if parent.ctrl else True,
                        "wrist_deg": info.get("wrist_deg", [0.0, 0.0, 0.0]),
                        "tip": info.get("tip", [0.0, 0.0, 0.0]),
                        "openness": info.get("openness", 0.0),
                        "q7_deg": info.get("q7_deg", 0.0),
                        "tutorial": info.get("tutorial"),
                    })
                    return
                if self.path != "/stream.mjpg":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                last_seq = -1
                try:
                    while not parent._stopped.is_set():
                        with parent._cond:
                            parent._cond.wait_for(
                                lambda: parent._seq != last_seq or parent._stopped.is_set(),
                                timeout=1.0,
                            )
                            if parent._stopped.is_set():
                                break
                            if parent._jpeg is None or parent._seq == last_seq:
                                continue
                            jpg = parent._jpeg
                            last_seq = parent._seq
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode()
                            + b"\r\n\r\n"
                            + jpg
                            + b"\r\n"
                        )
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

        class ThreadingHTTP(socketserver.ThreadingMixIn, http.server.HTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        self._server = ThreadingHTTP(("0.0.0.0", self.port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def stop(self):
        self._stopped.set()
        with self._cond:
            self._cond.notify_all()
        if self._server:
            self._server.shutdown()
            self._server.server_close()


class VisionThread:
    """Background webcam + MediaPipe HandLandmarker producer."""
    def __init__(self, a, status_cb, web_server=None, frame_cb=None):
        self.a = a
        self.status_cb = status_cb
        self.web_server = web_server
        self.frame_cb = frame_cb
        self._lock = threading.Lock()
        self._obs = None
        self._error = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self.quit_requested = False
        self.reanchor_requested = False
        self._thread = None

    def latest(self):
        with self._lock:
            return self._obs, self._error

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self._ready.wait(timeout=10.0)
        _, err = self.latest()
        if err:
            raise Abort(err)

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def _select_hand(self, result, aspect_ratio):
        best = None
        best_metric = -1.0
        want = self.a.hand.lower()
        for idx, lms in enumerate(result.hand_landmarks):
            handed = ""
            score = 1.0
            if result.handedness and idx < len(result.handedness) and result.handedness[idx]:
                cat = result.handedness[idx][0]
                handed = (cat.category_name or "").lower()
                score = float(cat.score)
            if want != "any" and handed and handed != want:
                continue
            wlms = (
                result.hand_world_landmarks[idx]
                if result.hand_world_landmarks and idx < len(result.hand_world_landmarks)
                else None
            )
            obs = extract_hand_obs(lms, wlms, aspect_ratio, time.monotonic(), handed, score)
            # Prefer larger (closer) hand when multiple hands are in view
            if obs.scale > best_metric:
                best_metric = obs.scale
                best = (obs, lms)
        return best

    def _draw_overlay(self, cv2, frame, obs, lms):
        h, w = frame.shape[:2]
        if lms is not None:
            pts = [(int(p.x * w), int(p.y * h)) for p in lms]
            for i, j in HAND_EDGES:
                cv2.line(frame, pts[i], pts[j], (80, 220, 120), 2)
            for x, y in pts:
                cv2.circle(frame, (x, y), 3, (255, 255, 255), -1)
            cx, cy = int(obs.u * w), int(obs.v * h)
            cv2.circle(frame, (cx, cy), 8, (0, 200, 255), 2)

        # In mirror mode, flip the preview horizontally AFTER drawing landmarks (so text stays readable)
        if self.a.mirror:
            frame = cv2.flip(frame, 1)

        info = self.status_cb()
        tag = " [SIM]" if getattr(self.a, "sim", False) else (" [DRY RUN]" if self.a.dry_run else "")
        cv2.rectangle(frame, (8, 8), (w - 8, 96), (20, 20, 20), -1)
        cv2.putText(
            frame,
            f"mode={self.a.mode}{' (mirror)' if self.a.mirror else ''}  state={info['state']}{tag}",
            (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (230, 230, 230), 1, cv2.LINE_AA,
        )
        p = info["tip"]
        wd = info.get("wrist_deg", (0.0, 0.0, 0.0))
        cv2.putText(
            frame,
            f"tip=({p[0]:.2f},{p[1]:+.2f},{p[2]:.2f})m  wrist=({wd[0]:+.0f},{wd[1]:+.0f},{wd[2]:+.0f})deg  grip={info['openness']*100:3.0f}%",
            (16, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (120, 230, 255), 1, cv2.LINE_AA,
        )
        hint = "neutral: palm upright facing cam | [r] re-anchor  [q] quit" if self.a.mode == "external" else "neutral: palm down fwd | [r] re-anchor  [q] quit"
        cv2.putText(
            frame,
            hint,
            (16, 82), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (170, 170, 170), 1, cv2.LINE_AA,
        )
        # Openness gauge bar on the right edge
        bar_h = h - 130
        bx0, bx1, by0, by1 = w - 34, w - 16, 108, 108 + bar_h
        cv2.rectangle(frame, (bx0, by0), (bx1, by1), (90, 90, 90), 1)
        fill_y = int(by1 - bar_h * clamp(info["openness"], 0.0, 1.0))
        cv2.rectangle(frame, (bx0 + 2, fill_y), (bx1 - 2, by1 - 2), (60, 210, 120), -1)

        tut = info.get("tutorial")
        if tut and tut.get("active"):
            cv2.rectangle(frame, (8, h - 54), (w - 42, h - 8), (15, 41, 55), -1)
            lbl = "TUTORIAL COMPLETE" if tut.get("completed") else f"STEP {tut['step_num']}/{tut['total_steps']}: {tut['title']}"
            cv2.putText(frame, lbl, (16, h - 34), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (134, 239, 172), 1, cv2.LINE_AA)
            cv2.putText(frame, str(tut.get("hint", ""))[:78], (16, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (226, 232, 240), 1, cv2.LINE_AA)
        return frame

    @staticmethod
    def _render_arm_panel(cv2, np, h, info):
        """Render live Side (X-Z) and Top (Y-X) views of the B601-RS arm + optional ghost preview."""
        pw = 440
        panel = np.full((h, pw, 3), (24, 26, 30), dtype=np.uint8)
        q6 = info.get("q6", [0.0] * 6)
        q7_rad = math.radians(info.get("q7_deg", 0.0))
        pq6 = info.get("preview_q6")
        pq7 = info.get("preview_q7")
        p_goal = info.get("p_goal")
        bounds = info.get("bounds")
        half_h = h // 2

        # Top sub-panel: SIDE VIEW (horizontal = +X right, vertical = +Z up)
        xr, zr = (-0.30, 0.62), (-0.04, 0.56)
        sc_s = min((pw - 30) / (xr[1] - xr[0]), (half_h - 32) / (zr[1] - zr[0]))
        def ps(p):
            return (int(15 + (p[0] - xr[0]) * sc_s), int(half_h - 14 - (p[2] - zr[0]) * sc_s))

        # Bottom sub-panel: TOP VIEW (horizontal = -Y right so robot left is left, vertical = +X up)
        yr, xr2 = (-0.34, 0.34), (-0.28, 0.60)
        sc_t = min((pw - 30) / (yr[1] - yr[0]), (h - half_h - 32) / (xr2[1] - xr2[0]))
        def pt_top(p):
            return (int(pw / 2 - p[1] * sc_t), int(h - 14 - (p[0] - xr2[0]) * sc_t))

        def draw_arm(q_vec, q7_val, link_col, grip_col, jaw_col, thickness):
            fk = K.fk(q_vec)
            pts3 = [[0.0, 0.0, 0.0]] + fk["origins"] + [fk["tip"]]
            jaw_half = 0.008 + 0.036 * clamp(q7_val / 4.5, 0.0, 1.0)
            spts = [ps(p) for p in pts3]
            for i in range(len(spts) - 1):
                cv2.line(panel, spts[i], spts[i + 1], link_col if i < 6 else grip_col,
                         thickness if i < 4 else max(2, thickness - 1), cv2.LINE_AA)
            for pt in spts:
                cv2.circle(panel, pt, 3 if thickness <= 2 else 4, link_col, -1)
            tpts = [pt_top(p) for p in pts3]
            for i in range(len(tpts) - 1):
                cv2.line(panel, tpts[i], tpts[i + 1], link_col if i < 6 else grip_col,
                         thickness if i < 4 else max(2, thickness - 1), cv2.LINE_AA)
            for pt in tpts:
                cv2.circle(panel, pt, 3 if thickness <= 2 else 4, link_col, -1)
            yaw = -q_vec[0]
            fwd = (math.cos(yaw), math.sin(yaw))
            left = (-math.sin(yaw), math.cos(yaw))
            tip = fk["tip"]
            for sgn in (-1.0, 1.0):
                j_base = [tip[0] - 0.045 * fwd[0] + sgn * jaw_half * left[0],
                          tip[1] - 0.045 * fwd[1] + sgn * jaw_half * left[1], tip[2]]
                j_end = [tip[0] + 0.015 * fwd[0] + sgn * jaw_half * left[0],
                         tip[1] + 0.015 * fwd[1] + sgn * jaw_half * left[1], tip[2]]
                cv2.line(panel, pt_top(j_base), pt_top(j_end), jaw_col, max(2, thickness - 1), cv2.LINE_AA)

        title_side = "SIDE VIEW (X-Z)  cyan=preview  white=real" if pq6 is not None else "SIDE VIEW (X-Z, +X right)"
        cv2.putText(panel, title_side, (12, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (190, 195, 205), 1, cv2.LINE_AA)
        cv2.line(panel, ps([xr[0], 0, 0]), ps([xr[1], 0, 0]), (75, 80, 90), 1)
        if bounds:
            bx, by, bz = bounds
            cv2.rectangle(panel, ps([bx[0], 0, bz[1]]), ps([bx[1], 0, bz[0]]), (70, 110, 90), 1)
            cv2.rectangle(panel, pt_top([bx[1], by[1], 0]), pt_top([bx[0], by[0], 0]), (70, 110, 90), 1)
        cv2.line(panel, (0, half_h), (pw, half_h), (60, 64, 72), 1)
        cv2.putText(panel, "TOP VIEW (+X up, robot left = left, jaws animated)", (12, half_h + 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (190, 195, 205), 1, cv2.LINE_AA)
        if p_goal is not None:
            cv2.circle(panel, ps(p_goal), 5, (70, 90, 240), 2)
            cv2.circle(panel, pt_top(p_goal), 5, (70, 90, 240), 2)
        if pq6 is not None:
            draw_arm(pq6, pq7 if pq7 is not None else 0.0, (210, 190, 40), (235, 220, 60), (245, 230, 70), 2)
        draw_arm(q6, q7_rad, (200, 215, 225), (80, 220, 150), (60, 230, 130), 4)
        return panel

    def _run(self):
        try:
            import cv2
            import mediapipe as mp
            from mediapipe.tasks import python as mp_python
            from mediapipe.tasks.python import vision
        except ImportError as e:
            with self._lock:
                self._error = (
                    f"missing vision dependency ({e}). Run with the repo venv: "
                    f".venv/bin/python scripts/follow-hand.py ..."
                )
            self._ready.set()
            return

        model_path = ensure_model(self.a.model)
        try:
            cam_src, is_file, cam_name, req_w, req_h, req_fcc = select_camera_mode(
                self.a.camera, self.a.resolution, self.a.width, self.a.height, self.a.fps
            )
        except ValueError as e:
            with self._lock:
                self._error = str(e)
            self._ready.set()
            return

        cap = cv2.VideoCapture(cam_src, cv2.CAP_V4L2) if not is_file else cv2.VideoCapture(cam_src)
        if not cap.isOpened() and not is_file:
            cap = cv2.VideoCapture(cam_src)
        if not cap.isOpened():
            with self._lock:
                self._error = (
                    f"could not open webcam {cam_src!r} (no /dev/video* device attached or permission denied; "
                    f"try --list-cameras)"
                )
            self._ready.set()
            return
        if not is_file:
            if req_fcc and len(req_fcc) == 4:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*req_fcc))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, req_w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, req_h)
            cap.set(cv2.CAP_PROP_FPS, self.a.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            act_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            act_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            act_fps = cap.get(cv2.CAP_PROP_FPS)
            print(f"camera: {cam_name} ({cam_src}) {act_w}x{act_h} @ {act_fps:.0f} fps ({req_fcc or 'default'})")

        opts = vision.HandLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=model_path),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=2 if self.a.hand != "any" else 1,
            min_hand_detection_confidence=0.6,
            min_hand_presence_confidence=0.6,
            min_tracking_confidence=0.5,
        )

        last_ms = 0
        fail_count = 0
        try:
            with vision.HandLandmarker.create_from_options(opts) as landmarker:
                self._ready.set()
                while not self._stop.is_set():
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        if is_file:
                            self.quit_requested = True
                            break
                        fail_count += 1
                        if fail_count >= 30:
                            with self._lock:
                                self._error = "webcam stopped delivering frames"
                            break
                        time.sleep(0.02)
                        continue
                    fail_count = 0
                    h, w = frame.shape[:2]
                    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
                    ts_ms = max(last_ms + 1, int(time.monotonic() * 1000))
                    last_ms = ts_ms
                    res = landmarker.detect_for_video(mp_img, ts_ms)

                    picked = self._select_hand(res, w / max(h, 1))
                    if picked is not None:
                        obs, lms = picked
                        with self._lock:
                            self._obs = obs
                    else:
                        obs, lms = None, None

                    if self.a.preview or self.web_server or self.frame_cb:
                        import numpy as np
                        # Keep preview/HUD crisp and fast even when capturing at 1080p+
                        if frame.shape[0] > 720:
                            sc = 720.0 / frame.shape[0]
                            vis = cv2.resize(frame, (int(round(frame.shape[1] * sc)), 720))
                        else:
                            vis = frame.copy()
                        vis = self._draw_overlay(cv2, vis, obs, lms)
                        if self.frame_cb:
                            self.frame_cb(vis)
                        if self.web_server or self.a.preview:
                            panel = self._render_arm_panel(cv2, np, vis.shape[0], self.status_cb())
                            combined = np.hstack([vis, panel])
                            if self.web_server:
                                ok_enc, buf = cv2.imencode(".jpg", combined, [cv2.IMWRITE_JPEG_QUALITY, 75])
                                if ok_enc:
                                    self.web_server.update(buf.tobytes())
                            if self.a.preview:
                                cv2.imshow("B601-RS Hand Follow", combined)
                                key = cv2.waitKey(1) & 0xFF
                                if key in (ord("q"), 27):
                                    self.quit_requested = True
                                elif key == ord("r"):
                                    self.reanchor_requested = True
        except Exception as e:
            with self._lock:
                self._error = f"vision error: {e}"
            self._ready.set()
        finally:
            cap.release()
            if self.a.preview:
                try:
                    cv2.destroyAllWindows()
                except Exception:
                    pass


# ---------------------------------------------------------------- CAN / MIT

def s16(x, xmax):
    return int(round(clamp(x, -xmax, xmax) / xmax * 32767)) + 32767


def u16(x, xmax):
    return int(round(clamp(x, 0.0, xmax) / xmax * 65535))


class Bus:
    def __init__(self, iface, active_ids, kp_list, kd_list):
        self.active_ids = list(active_ids)
        self.kp = list(kp_list)
        self.kd = list(kd_list)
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
            ctype = ident >> 24
            m = (ident >> 8) & 0xFF
            if ctype == 0x00 and (ident & 0xFF) == 0xFE:
                raise Abort(f"unexpected motor reset announcement (ID 0x{m:02X})")
            if ctype == 0x15 and m in motors:
                fault, warn = struct.unpack("<II", data)
                raise Abort(f"J{m} fault report: fault 0x{fault:08X} warning 0x{warn:08X}")
            if ctype == want_type and m in motors:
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
        return dict(
            mode=(ident >> 22) & 3,
            pos=(p - 32767) / 32767 * L["p"],
            tau=(t - 32767) / 32767 * L["t"],
            temp=temp / 10.0,
        )

    def send_mit(self, m, q, kp_scale, ff, v=0.0):
        i = m - 1
        L = LIM[i]
        cid = (0x01 << 24) | (s16(ff, L["t"]) << 8) | m
        self.send(
            cid,
            struct.pack(
                ">HHHH",
                s16(q, L["p"]),
                s16(v, L["v"]),
                u16(self.kp[i] * kp_scale, L["kp"]),
                u16(self.kd[i] * kp_scale, L["kd"]),
            ),
        )

    def mit_all(self, q_des, kp_scale, ff, v_des=None, motors=None):
        """One control tick: command every motor, collect every status. Returns {m: status}."""
        motors = self.active_ids if motors is None else motors
        for m in motors:
            i = m - 1
            self.send_mit(m, q_des[i], kp_scale, ff[i], v_des[i] if v_des else 0.0)
        got = self.collect(0x02, motors, 0.012)
        missing = [m for m in motors if m not in got]
        if missing:
            raise Abort(f"no status reply from {', '.join(f'J{m}' for m in missing)}")
        return {m: self.decode(m, *got[m]) for m in motors}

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

    def close(self):
        if hasattr(self, "s") and self.s is not None:
            try:
                self.s.close()
            except OSError:
                pass
            self.s = None


def connect_real_bus(iface, active_ids, kp_list, kd_list, use_gripper):
    """Open SocketCAN on iface and verify rest pose & MIT run_mode before arming the real robot."""
    bus = None
    try:
        bus = Bus(iface, active_ids, kp_list, kd_list)
        q_rest = [bus.read_param(m, 0x7019, "f32") for m in active_ids]
        far = [m for m in ARM_IDS if abs(q_rest[m - 1]) > math.radians(4.0)]
        if far:
            raise Abort("real arm not at rest: " + ", ".join(
                f"J{m} {math.degrees(q_rest[m - 1]):+.1f} deg" for m in far
            ))
        if use_gripper and not (-0.15 <= q_rest[6] <= 5.0):
            raise Abort(f"J7 gripper mechPos {math.degrees(q_rest[6]):+.1f} deg out of range")
        modes = {m: bus.read_param(m, 0x7005, "u8") for m in active_ids}
        if any(modes.values()):
            raise Abort(f"run_mode must be 0 (MIT) on J1-J{len(active_ids)}, got {modes}")
        cto = [bus.read_param(m, 0x7028, "u32") for m in active_ids]
        print(f"REAL ARM connected on {iface} | start pose: "
              + ", ".join(f"J{i + 1} {math.degrees(v):+.2f}" for i, v in enumerate(q_rest))
              + f" | canTimeout={cto}")
        return bus, q_rest
    except (Abort, OSError) as e:
        if bus is not None:
            bus.close()
        raise Abort(f"{iface}: {e}") from e


class SimBus(Bus):
    """Lightweight real-time 7-motor MIT physics plant (exact CAN byte decode, no SocketCAN)."""
    INERTIA = [0.08, 0.15, 0.06, 0.01, 0.005, 0.002, 0.002]
    COULOMB = [0.46, 0.22, 0.17, 0.14, 0.12, 0.10, 0.05]   # Seeed identified + measured J1 deadband

    def __init__(self, active_ids, kp_list, kd_list, q0):
        self.active_ids = list(active_ids)
        self.kp = list(kp_list)
        self.kd = list(kd_list)
        self.enabled = []
        self.enabled_set = set()
        self.q = list(q0)
        self.v = [0.0] * len(q0)
        self.cmd = {m: None for m in active_ids}
        self.j4_support = q0[3]
        self.queue = []
        self._last_step = time.monotonic()

    def _advance(self):
        now = time.monotonic()
        dt = clamp(now - self._last_step, 0.0, 0.05)
        self._last_step = now
        if dt <= 0.0:
            return
        sub = max(1, int(math.ceil(dt / 0.001)))
        h = dt / sub
        g6 = [x * k for x, k in zip(K.gravity(self.q[:6]), FF_SCALE)]
        g = g6 + ([0.0] if len(self.q) > 6 else [])
        for _ in range(sub):
            for i in range(len(self.q)):
                m = i + 1
                tau = -g[i]
                c = self.cmd.get(m)
                if m in self.enabled_set and c:
                    p, v, kp, kd, tff = c
                    tau += kp * (p - self.q[i]) + kd * (v - self.v[i]) + tff
                if abs(self.v[i]) < 1e-4 and abs(tau) <= self.COULOMB[i]:
                    self.v[i] = 0.0
                    continue
                tau -= math.copysign(self.COULOMB[i], self.v[i] if abs(self.v[i]) >= 1e-4 else tau)
                self.v[i] += tau / self.INERTIA[i] * h
                self.q[i] += self.v[i] * h
                if i in (1, 2) and self.q[i] < 0.0:
                    self.q[i], self.v[i] = 0.0, max(0.0, self.v[i])
                if i == 3 and self.q[1] < 0.02 and self.q[2] < 0.02 and self.q[i] < self.j4_support:
                    self.q[i], self.v[i] = self.j4_support, max(0.0, self.v[i])
                if i == 6:
                    self.q[i] = clamp(self.q[i], 0.0, 4.8)

    def _push_status(self, m, mode):
        i = m - 1
        L = LIM[i]
        ident = (0x02 << 24) | (mode << 22) | (m << 8) | HOST
        data = struct.pack(">HHHH", s16(self.q[i], L["p"]), s16(self.v[i], L["v"]), s16(0.0, L["t"]), 220)
        self.queue.append((ident, data))

    def send(self, cid, data):
        self._advance()
        typ, m = cid >> 24, cid & 0xFF
        if typ == 0x01:
            i = m - 1
            L = LIM[i]
            p, v, kp, kd = struct.unpack(">HHHH", data)
            self.cmd[m] = (
                (p - 32767) / 32767 * L["p"],
                (v - 32767) / 32767 * L["v"],
                kp / 65535 * L["kp"],
                kd / 65535 * L["kd"],
                (((cid >> 8) & 0xFFFF) - 32767) / 32767 * L["t"],
            )
            self._push_status(m, 2 if m in self.enabled_set else 0)
        elif typ == 0x03:
            self.enabled_set.add(m)
            self._push_status(m, 2)
        elif typ == 0x04:
            self.enabled_set.discard(m)
            self._push_status(m, 0)

    def collect(self, want_type, motors, timeout):
        got, rest = {}, []
        for ident, data in self.queue:
            m = (ident >> 8) & 0xFF
            if (ident >> 24) == want_type and m in motors and m not in got:
                got[m] = (ident, data)
            else:
                rest.append((ident, data))
        self.queue = rest
        return got


def ff_for(q6, scale, n_motors):
    g = K.gravity(q6)
    out = [g[i] * FF_SCALE[i] * scale for i in range(6)]
    if n_motors > 6:
        out.append(0.0)
    return out


# ---------------------------------------------------------------- execution

def plan_line(q_from, p_from, p_to, dur, delta_from, delta_to, ff_in, q7_from, q7_to):
    """Smooth cosine-eased straight-line transition between rest and ready pose."""
    n = max(1, int(dur * RATE))
    guess = list(q_from[:3])
    pts = []
    for k in range(1, n + 1):
        s = ease(k / n)
        ffs = min(1.0, s / 0.1) if ff_in else min(1.0, (1.0 - s) / 0.1)
        p = [p_from[i] + (p_to[i] - p_from[i]) * s for i in range(3)]
        q, err = K.ik_level(p, guess)
        if err > 1e-4:
            raise Abort(f"IK failed during transition at {p} (err {err * 1000:.2f} mm)")
        guess = q[:3]
        d = [delta_from[i] + (delta_to[i] - delta_from[i]) * s for i in range(6)]
        q6 = [q[i] + d[i] for i in range(6)]
        q7 = q7_from + (q7_to - q7_from) * s
        pts.append((q6, q7, ffs))
    return pts


def run(bus, vision_source, q_rest, a, status_box=None, ctrl=None, start_armed=True, on_status=None):
    """Run live hand-following (sim-only OR hardware with live virtual preview + Arm/Disarm gate).

    - Sim-only (ctrl.is_hardware == False): simulated arm starts live immediately with Pause/Reset
      controls (no fake Arm gate).
    - Hardware (ctrl.is_hardware == True): starts with physical robot DISARMED while a live virtual
      preview follower runs continuously so the ghost preview arm follows your hand before the real
      robot ever energizes. Clicking ARM REAL ROBOT lifts and gently ramps (--engage-s) into the
      detected hand pose; DISARM REAL ROBOT glides safely back to rest and resumes live preview.
    """
    stop = {"flag": False}

    def on_sigint(*_):
        stop["flag"] = True
    try:
        signal.signal(signal.SIGINT, on_sigint)
    except ValueError:
        pass  # non-main thread (e.g. unit test)

    is_hw = (bus is not None and type(bus) is Bus)
    if ctrl is None:
        ctrl = ArmControl(start_armed=start_armed, wrist_enabled=not a.no_wrist)
    elif start_armed and is_hw:
        ctrl.request_arm()

    use_gripper = not a.no_gripper
    active_ids = ALL_IDS if use_gripper else ARM_IDS
    n_mot = len(active_ids)
    max_err = math.radians(a.max_err_deg)
    ws = Workspace(q_rest[:6])
    q_line0, _ = K.ik_level(ws.rest_tip, [0.0, 0.2, 0.2])
    delta_rest = [q_rest[i] - q_line0[i] for i in range(6)]
    q_ready_nom, err = K.ik_level(ws.ready_tip, [0.0, 0.4, 0.4])
    if err > 1e-4 or not ws.is_safe_q(q_ready_nom):
        raise Abort("ready pose failed kinematic safety check")

    t_next = time.monotonic()
    worst = [0.0] * 6

    def update_status(state_name, q6, q7, openness, p_goal=None,
                      preview_q6=None, preview_q7=None, preview_state=""):
        if status_box is not None:
            actual_q6 = (
                [STATE["last_pos"].get(m, q6[m - 1]) for m in ARM_IDS]
                if (bus is not None and (ctrl.armed or not is_hw))
                else list(q6)
            )
            actual_q7 = (
                STATE["last_pos"].get(7, q7)
                if (bus is not None and (ctrl.armed or not is_hw) and use_gripper)
                else q7
            )
            status_box["state"] = state_name
            status_box["preview_state"] = preview_state
            status_box["q6"] = actual_q6
            status_box["q7"] = actual_q7
            status_box["preview_q6"] = list(preview_q6) if preview_q6 is not None else None
            status_box["preview_q7"] = preview_q7
            status_box["tip"] = K.tip(actual_q6)
            status_box["p_goal"] = list(p_goal) if p_goal is not None else K.tip(q6)
            status_box["bounds"] = ws.bounds
            status_box["openness"] = openness
            status_box["q7_deg"] = math.degrees(actual_q7)
            if on_status is not None:
                on_status(status_box)

    def tick(q_des, kp_scale, ff_scale, v_des=None, check_err=True):
        nonlocal t_next
        if bus is not None:
            st = bus.mit_all(q_des, kp_scale, ff_for(q_des[:6], ff_scale, n_mot), v_des)
            for m, s in st.items():
                STATE["last_pos"][m] = s["pos"]
                if s["temp"] > 70.0:
                    raise Abort(f"J{m} temperature {s['temp']:.0f} C")
                if s["mode"] != 2:
                    raise Abort(f"J{m} left run mode (mode {s['mode']})")
                if m <= 6:
                    e = s["pos"] - q_des[m - 1]
                    worst[m - 1] = max(worst[m - 1], abs(e))
                    if check_err and abs(e) > max_err:
                        raise Abort(f"J{m} tracking error {math.degrees(e):+.2f} deg")
        t_next += DT
        now = time.monotonic()
        if now - t_next > 2 * DT:
            t_next = now
        time.sleep(max(0.0, t_next - now))

    def safe_disarm(q_cur, q7_cur, last_openness):
        """Return smoothly from q_cur to rest, fade gains on stops, and disable all enabled motors."""
        if bus is not None and bus.enabled:
            print("\n  returning smoothly to rest & disabling motors ...")
            for _ in range(int(0.3 * RATE)):
                q_des = q_cur + ([q7_cur] if use_gripper else [])
                update_status("disarming", q_cur, q7_cur, last_openness)
                tick(q_des, 1.0, 1.0, check_err=False)
            dist = max(abs(q_cur[i] - q_rest[i]) for i in range(6))
            n_ret = int(max(a.move_s, dist / 0.18) * RATE)
            for k in range(1, n_ret + 1):
                s = ease(k / n_ret)
                q6 = [q_cur[i] + (q_rest[i] - q_cur[i]) * s for i in range(6)]
                q7 = q7_cur + (a.gripper_closed_rad - q7_cur) * s
                ffs = min(1.0, (1.0 - s) / 0.1)
                q_des = q6 + ([q7] if use_gripper else [])
                update_status("disarming", q6, q7, 0.0)
                tick(q_des, 1.0, ffs, check_err=False)
            n_fade = int(1.0 * RATE)
            q_end = list(q_rest[:6]) + ([a.gripper_closed_rad] if use_gripper else [])
            for k in range(n_fade, -1, -1):
                update_status("releasing", q_rest[:6], a.gripper_closed_rad, 0.0)
                tick(q_end, k / n_fade, 0.0, check_err=False)
            for m in reversed(list(bus.enabled)):
                mode = bus.disable(m)
                if mode != 0:
                    print(f"  WARNING: J{m} did not confirm disable")
            bus.enabled.clear()
            print(f"  J1-J{n_mot} disabled at rest")
        ctrl.armed = False
        ctrl.clear_disarm()
        update_status("disarmed", q_rest[:6], a.gripper_closed_rad, 0.0)

    def enable_and_lift(q_start_vec, preview_follower=None):
        """Enable motors at zero gain, stiffen, and lift smoothly from rest to ready pose."""
        nonlocal t_next
        q7_s = q_start_vec[6] if use_gripper else a.gripper_closed_rad
        q_cur_arm = list(q_start_vec[:6])
        q7_cur_arm = q7_s
        cancelled = False
        if bus is None:
            t_next = time.monotonic()
            return list(q_ready_nom), a.gripper_closed_rad, False

        for m in active_ids:
            bus.send_mit(m, q_start_vec[m - 1], 0.0, 0.0)
            bus.collect(0x02, [m], 0.02)
            st = bus.enable(m)
            if abs(st["pos"] - q_start_vec[m - 1]) > math.radians(1.0):
                raise Abort(
                    f"J{m}: motor reports {math.degrees(st['pos']):+.2f} deg, "
                    f"mechPos was {math.degrees(q_start_vec[m - 1]):+.2f} deg"
                )
        t_next = time.monotonic()
        tick(q_start_vec[:n_mot], 0.0, 0.0)
        print(f"  enabled J1-J{n_mot} at zero gain")

        def step_preview():
            if preview_follower is None:
                return None, None, ""
            obs_p, _ = vision_source.latest()
            pq6, _, pq7, _ = preview_follower.step(obs_p, time.monotonic(), wrist_enabled=ctrl.wrist_enabled)
            return pq6, pq7, preview_follower.state

        n_ramp = int(1.0 * RATE)
        for k in range(1, n_ramp + 1):
            pq6, pq7, pst = step_preview()
            update_status("stiffening", q_start_vec[:6], q7_s, 0.0,
                          preview_q6=pq6, preview_q7=pq7, preview_state=pst)
            tick(q_start_vec[:n_mot], k / n_ramp, 0.0)
            if stop["flag"] or vision_source.quit_requested or ctrl.should_disarm():
                cancelled = True
                break

        if not cancelled:
            print("  lifting to ready pose ...")
            lift = plan_line(q_start_vec[:6], ws.rest_tip, ws.ready_tip, a.move_s,
                             delta_rest, [0.0] * 6, True, q7_s, a.gripper_closed_rad)
            prev_q = list(q_start_vec[:n_mot])
            for q6, q7, ffs in lift:
                pq6, pq7, pst = step_preview()
                q_des = q6 + ([q7] if use_gripper else [])
                v_des = [(q_des[i] - prev_q[i]) / DT * a.vel_ff for i in range(n_mot)]
                update_status("lifting", q6, q7, 0.0,
                              preview_q6=pq6, preview_q7=pq7, preview_state=pst)
                tick(q_des, 1.0, ffs, v_des)
                prev_q = q_des
                q_cur_arm, q7_cur_arm = q6, q7
                if stop["flag"] or vision_source.quit_requested or ctrl.should_disarm():
                    cancelled = True
                    break
        return list(q_cur_arm), q7_cur_arm, cancelled

    # -------------------------------------------------------- SIM-ONLY MODE (immediately live!)
    if not is_hw:
        q_ready, q7_init, cancelled = enable_and_lift(q_rest)
        if cancelled:
            safe_disarm(q_ready, q7_init, 0.0)
            return worst
        follower = GestureFollower(ws, q_ready, q7_init, a)
        print(f"  simulation live (mode={a.mode}, anchor={a.anchor_mode}, engage={a.engage_s:g}s). Show your hand!")
        prev_state = None
        last_log = 0.0
        while not stop["flag"] and not vision_source.quit_requested and not ctrl.should_quit():
            if vision_source.reanchor_requested or ctrl.consume_reanchor():
                vision_source.reanchor_requested = False
                follower.request_reanchor()
                print("  re-anchoring on next steady hand ...")
            obs, err = vision_source.latest()
            if err:
                raise Abort(err)
            now = time.monotonic()
            if ctrl.paused:
                q6, v6, q7, v7 = list(follower.q_cmd), [0.0] * 6, follower.q7_cmd, 0.0
                follower.v_cmd = [0.0, 0.0, 0.0]
                follower.v7_cmd = 0.0
                st_label = "paused"
            else:
                q6, v6, q7, v7 = follower.step(obs, now, wrist_enabled=ctrl.wrist_enabled)
                st_label = follower.state
            if st_label != prev_state:
                print(f"  [{st_label}]")
                prev_state = st_label
            q_des = q6 + ([q7] if use_gripper else [])
            v_des = [x * a.vel_ff for x in (v6 + ([v7] if use_gripper else []))]
            update_status(st_label, q6, q7, follower.last_openness, p_goal=follower.p_goal)
            tick(q_des, 1.0, 1.0, v_des)
            if now - last_log >= 0.5:
                last_log = now
                p = follower.p_cmd
                print(
                    f"  state={st_label:<9} tip=({p[0]:.3f}, {p[1]:+.3f}, {p[2]:.3f}) "
                    f"open={follower.last_openness*100:3.0f}% J7={math.degrees(q7):5.1f} deg"
                )
        safe_disarm(list(follower.q_cmd), follower.q7_cmd, follower.last_openness)
        return worst

    # -------------------------------------------------------- HARDWARE MODE (live ghost preview + Arm/Disarm)
    preview_follower = GestureFollower(ws, list(q_ready_nom), a.gripper_closed_rad, a)
    disarmed_printed = False

    while not stop["flag"] and not vision_source.quit_requested and not ctrl.should_quit():
        # --- REAL ARM DISARMED: real motors OFF at rest, virtual ghost preview arm LIVE ---
        if not ctrl.consume_arm():
            if vision_source.reanchor_requested or ctrl.consume_reanchor():
                vision_source.reanchor_requested = False
                preview_follower.request_reanchor()
            obs, err = vision_source.latest()
            if err:
                raise Abort(err)
            now = time.monotonic()
            pq6, _, pq7, _ = preview_follower.step(obs, now, wrist_enabled=ctrl.wrist_enabled)
            update_status(
                "disarmed",
                q_rest[:6],
                a.gripper_closed_rad,
                preview_follower.last_openness,
                p_goal=preview_follower.p_goal,
                preview_q6=pq6,
                preview_q7=pq7,
                preview_state=preview_follower.state,
            )
            if not disarmed_printed:
                print("  [REAL ARM DISARMED] virtual preview is LIVE — click ARM REAL ROBOT when ready (Ctrl-C to quit)")
                disarmed_printed = True
            time.sleep(DT)
            continue

        disarmed_printed = False
        ctrl.clear_disarm()

        # Re-verify physical rest pose & run_mode on CAN before energizing
        if bus is not None and type(bus) is Bus:
            q_check = [bus.read_param(m, 0x7019, "f32") for m in active_ids]
            far = [m for m in ARM_IDS if abs(q_check[m - 1]) > math.radians(4.0)]
            if far:
                print("  cannot arm (not at rest): " + ", ".join(f"J{m} {math.degrees(q_check[m - 1]):+.1f} deg" for m in far))
                continue
            modes = {m: bus.read_param(m, 0x7005, "u8") for m in active_ids}
            if any(modes.values()):
                print(f"  cannot arm (run_mode != 0): {modes}")
                continue
            q_rest = q_check

        # 1. Enable real motors at zero gain, stiffen, and lift to ready pose
        ctrl.armed = True
        q_ready, q7_init, cancelled = enable_and_lift(q_rest, preview_follower=preview_follower)
        if cancelled:
            safe_disarm(q_ready, q7_init, 0.0)
            continue

        # 2. Live physical tracking with gentle engage ramp (--engage-s) into detected hand position
        follower = GestureFollower(ws, q_ready, q7_init, a)
        print(f"  REAL ARM ARMED (mode={a.mode}, anchor={a.anchor_mode}, gentle ramp={a.engage_s:g}s)")
        prev_state = None
        last_log = 0.0
        while not stop["flag"] and not vision_source.quit_requested and not ctrl.should_disarm():
            if vision_source.reanchor_requested or ctrl.consume_reanchor():
                vision_source.reanchor_requested = False
                follower.request_reanchor()
                preview_follower.request_reanchor()
                print("  re-anchoring on next steady hand ...")
            obs, err = vision_source.latest()
            if err:
                raise Abort(err)
            now = time.monotonic()
            q6, v6, q7, v7 = follower.step(obs, now, wrist_enabled=ctrl.wrist_enabled)
            pq6, _, pq7, _ = preview_follower.step(obs, now, wrist_enabled=ctrl.wrist_enabled)
            if follower.state != prev_state:
                print(f"  [{follower.state}]")
                prev_state = follower.state
            q_des = q6 + ([q7] if use_gripper else [])
            v_des = [x * a.vel_ff for x in (v6 + ([v7] if use_gripper else []))]
            update_status(
                follower.state, q6, q7, follower.last_openness, p_goal=follower.p_goal,
                preview_q6=(pq6 if follower.state == "ramping" else None),
                preview_q7=(pq7 if follower.state == "ramping" else None),
                preview_state=preview_follower.state,
            )
            tick(q_des, 1.0, 1.0, v_des)
            if now - last_log >= 0.5:
                last_log = now
                p = follower.p_cmd
                print(
                    f"  state={follower.state:<9} tip=({p[0]:.3f}, {p[1]:+.3f}, {p[2]:.3f}) "
                    f"open={follower.last_openness*100:3.0f}% J7={math.degrees(q7):5.1f} deg"
                )

        # 3. Safe disarm back to rest (stays alive in live virtual preview if user clicked DISARM)
        safe_disarm(list(follower.q_cmd), follower.q7_cmd, follower.last_openness)

    return worst


def recover(bus, q_rest, a, reason):
    """Freeze where the arm is, glide back to rest, fade torque on stops, disable."""
    print(f"\nABORT: {reason}")
    try:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
    except ValueError:
        pass
    try:
        mot = list(bus.enabled)
        if not mot:
            return
        n_mot = len(bus.active_ids)
        q_now = [STATE["last_pos"].get(m, q_rest[m - 1]) for m in bus.active_ids]
        print("  freezing at " + ", ".join(f"J{i + 1} {math.degrees(v):+.1f}" for i, v in enumerate(q_now)))
        t = time.monotonic()
        for _ in range(int(0.5 * RATE)):
            try:
                bus.mit_all(q_now, 1.0, ff_for(q_now[:6], 1.0, n_mot), motors=mot)
            except Abort:
                pass
            t += DT
            time.sleep(max(0.0, t - time.monotonic()))
        q_target = list(q_rest[:6]) + ([a.gripper_closed_rad] if n_mot > 6 else [])
        dist = max(abs(q_now[i] - q_target[i]) for i in range(6))
        n = int(max(4.0, dist / 0.15) * RATE)
        print(f"  returning to rest over {n / RATE:.0f} s")
        for k in range(1, n + 1):
            s = ease(k / n)
            q = [q_now[i] + (q_target[i] - q_now[i]) * s for i in range(n_mot)]
            try:
                bus.mit_all(q, 1.0, ff_for(q[:6], 1.0 - s, n_mot), motors=mot)
            except Abort:
                pass
            t += DT
            time.sleep(max(0.0, t - time.monotonic()))
        for k in range(int(RATE), -1, -1):
            try:
                bus.mit_all(q_target, k / RATE, [0.0] * n_mot, motors=mot)
            except Abort:
                pass
            t += DT
            time.sleep(max(0.0, t - time.monotonic()))
    finally:
        for m in reversed(list(bus.enabled)):
            bus.disable(m)
        bus.enabled.clear()
        print("  disabled " + ", ".join(f"J{m}" for m in reversed(bus.active_ids)))


def run_unified(sim_bus, make_real_bus, vision_source, q_rest_sim, a,
                status_box=None, ctrl=None, on_status=None, tutorial=None):
    """Unified 100 Hz control loop: simulation is ALWAYS ON, real robot ARM/DISARM is on-demand.

    - sim_bus (MuJoCoBus or SimBus) lifts quickly to ready and follows the webcam hand continuously.
    - Clicking ARM REAL ROBOT calls make_real_bus() on demand (opens can0, checks rest pose & MIT
      run_mode), enables real J1-J7, lifts smoothly, and gently ramps (--engage-s) into the detected
      hand position. If CAN is unavailable or not at rest, reports the error cleanly in the UI while
      keeping the simulation running uninterrupted.
    - Clicking DISARM REAL ROBOT (or Quit / Ctrl-C while armed) smoothly glides the real arm back
      to rest closing J7, fades torque onto the hard stops, disables all real motors, and closes CAN,
      while the simulation continues running live.
    """
    stop = {"flag": False}

    def on_sigint(*_):
        stop["flag"] = True
    try:
        signal.signal(signal.SIGINT, on_sigint)
    except ValueError:
        pass

    if ctrl is None:
        ctrl = ArmControl(start_armed=a.auto_arm, wrist_enabled=not a.no_wrist)

    use_gripper = not a.no_gripper
    active_ids = ALL_IDS if use_gripper else ARM_IDS
    n_mot = len(active_ids)
    max_err = math.radians(a.max_err_deg)
    ws = Workspace(q_rest_sim[:6])
    q_line0, _ = K.ik_level(ws.rest_tip, [0.0, 0.2, 0.2])
    q_ready_nom, err = K.ik_level(ws.ready_tip, [0.0, 0.4, 0.4])
    if err > 1e-4 or not ws.is_safe_q(q_ready_nom):
        raise Abort("ready pose failed kinematic safety check")

    sim_last = {m: q_rest_sim[m - 1] for m in active_ids}
    real_last = {}
    sim_worst = [0.0] * 6
    real_worst = [0.0] * 6

    # --- 1. Start simulation immediately (enable + quick smooth lift to ready) ---
    sim_lift_s = min(1.5, a.move_s)
    if sim_bus is not None:
        for m in active_ids:
            sim_bus.send_mit(m, q_rest_sim[m - 1], 0.0, 0.0)
            sim_bus.collect(0x02, [m], 0.02)
            sim_bus.enable(m)
        sim_bus.mit_all(q_rest_sim[:n_mot], 0.0, ff_for(q_rest_sim[:6], 0.0, n_mot))
        n_sr = int(0.4 * RATE)
        t_next = time.monotonic()
        for k in range(1, n_sr + 1):
            st = sim_bus.mit_all(q_rest_sim[:n_mot], k / n_sr, ff_for(q_rest_sim[:6], 0.0, n_mot))
            for m, s in st.items():
                sim_last[m] = s["pos"]
            t_next += DT
            time.sleep(max(0.0, t_next - time.monotonic()))
        delta_sim = [q_rest_sim[i] - q_line0[i] for i in range(6)]
        lift_sim = plan_line(q_rest_sim[:6], ws.rest_tip, ws.ready_tip, sim_lift_s,
                             delta_sim, [0.0] * 6, True, q_rest_sim[6] if use_gripper else a.gripper_closed_rad,
                             a.gripper_closed_rad)
        prev_sq = list(q_rest_sim[:n_mot])
        for q6, q7, ffs in lift_sim:
            q_des = q6 + ([q7] if use_gripper else [])
            v_des = [(q_des[i] - prev_sq[i]) / DT * a.vel_ff for i in range(n_mot)]
            st = sim_bus.mit_all(q_des, 1.0, ff_for(q6, ffs, n_mot), v_des)
            for m, s in st.items():
                sim_last[m] = s["pos"]
            prev_sq = q_des
            t_next += DT
            time.sleep(max(0.0, t_next - time.monotonic()))
        q_ready_sim = list(lift_sim[-1][0])
    else:
        q_ready_sim = list(q_ready_nom)
        t_next = time.monotonic()

    sim_follower = GestureFollower(ws, q_ready_sim, a.gripper_closed_rad, a)
    print(f"  simulation LIVE (mode={a.mode}, anchor={a.anchor_mode}) | real robot DISARMED (click ARM REAL ROBOT when ready)")

    # --- 2. Real robot non-blocking state machine ---
    real_state = "disarmed"   # disarmed | stiffening | lifting | armed | disarming | releasing
    real_bus = None
    real_q_rest = None
    real_error = ""
    real_follower = None
    real_stiff_k = 0
    real_lift_pts = []
    real_lift_idx = 0
    real_lift_prev = None
    real_disarm_hold = 0
    real_disarm_k = 0
    real_disarm_n = 1
    real_disarm_from = None
    real_release_k = 0
    real_last_cmd = None
    prev_sim_label = None
    prev_real_label = None
    last_log = 0.0

    def start_real_disarm():
        nonlocal real_state, real_disarm_hold, real_disarm_k, real_disarm_n, real_disarm_from
        if real_bus is None or not real_bus.enabled:
            real_state = "disarmed"
            ctrl.armed = False
            ctrl.clear_disarm()
            return
        cur = [real_last.get(m, real_q_rest[m - 1]) for m in active_ids]
        real_disarm_from = list(cur)
        real_disarm_hold = int(0.3 * RATE)
        dist = max(abs(cur[i] - real_q_rest[i]) for i in range(6))
        real_disarm_n = max(1, int(max(a.move_s, dist / 0.18) * RATE))
        real_disarm_k = 0
        real_state = "disarming"
        print("  DISARMING real robot: returning smoothly to rest ...")

    def close_real_bus():
        nonlocal real_bus, real_follower, real_state
        if real_bus is not None:
            for m in reversed(list(real_bus.enabled)):
                try:
                    mode = real_bus.disable(m)
                    if mode != 0:
                        print(f"  WARNING: J{m} did not confirm disable")
                except (Abort, OSError):
                    pass
            real_bus.enabled.clear()
            real_bus.close()
            real_bus = None
        real_follower = None
        real_state = "disarmed"
        ctrl.armed = False
        ctrl.clear_disarm()
        print("  real robot DISARMED (motors disabled at rest, CAN released; simulation still live)")

    def fail_real(reason):
        nonlocal real_error, real_bus
        real_error = reason
        print(f"\nREAL ROBOT ABORT: {reason}")
        if real_bus is not None:
            try:
                recover(real_bus, real_q_rest, a, reason)
            finally:
                real_bus.close()
                real_bus = None
        close_real_bus()

    def step_real_mit(q_des, kp_scale, ff_scale, v_des=None, check_err=True):
        nonlocal real_last_cmd
        real_last_cmd = list(q_des)
        st = real_bus.mit_all(q_des, kp_scale, ff_for(q_des[:6], ff_scale, n_mot), v_des)
        for m, s in st.items():
            real_last[m] = s["pos"]
            STATE["last_pos"][m] = s["pos"]
            if s["temp"] > 70.0:
                raise Abort(f"J{m} temperature {s['temp']:.0f} C")
            if s["mode"] != 2:
                raise Abort(f"J{m} left run mode (mode {s['mode']})")
            if m <= 6:
                e = s["pos"] - q_des[m - 1]
                real_worst[m - 1] = max(real_worst[m - 1], abs(e))
                if check_err and abs(e) > max_err:
                    raise Abort(f"J{m} tracking error {math.degrees(e):+.2f} deg")

    def publish_status(sim_label, real_label):
        if status_box is None:
            return
        sq6 = [sim_last.get(m, sim_follower.q_cmd[m - 1]) for m in ARM_IDS]
        sq7 = sim_last.get(7, sim_follower.q7_cmd) if use_gripper else 0.0
        status_box["sim_state"] = sim_label
        status_box["sim_q6"] = sq6
        status_box["sim_q7"] = sq7
        status_box["sim_tip"] = K.tip(sq6)
        status_box["real_state"] = real_label
        status_box["real_error"] = real_error
        status_box["bounds"] = ws.bounds
        status_box["openness"] = sim_follower.last_openness
        status_box["p_goal"] = list(sim_follower.tip_goal)
        active_pyr = (real_follower.pyr_cmd if (real_state == "armed" and real_follower is not None)
                      else sim_follower.pyr_cmd)
        wdeg = [math.degrees(x) for x in active_pyr]
        status_box["wrist_deg"] = wdeg
        status_box["wrist_hints"] = wrist_level_hints(wdeg, mode=a.mode, mirror=a.mirror)
        status_box["wrist_zeroed"] = (sim_follower.wrist_zero_R is not None)
        if tutorial is not None:
            status_box["tutorial"] = tutorial.snapshot()

        if real_state != "disarmed" and real_last:
            rq6 = [real_last.get(m, 0.0) for m in ARM_IDS]
            rq7 = real_last.get(7, 0.0) if use_gripper else 0.0
            status_box["real_q6"] = rq6
            status_box["real_q7"] = rq7
            status_box["real_tip"] = K.tip(rq6)
            # In 2D panel: white/solid = real robot, cyan ghost = always-on simulation
            status_box["state"] = f"real:{real_label}"
            status_box["q6"] = rq6
            status_box["q7"] = rq7
            status_box["tip"] = K.tip(rq6)
            status_box["q7_deg"] = math.degrees(rq7)
            status_box["preview_q6"] = sq6
            status_box["preview_q7"] = sq7
        else:
            status_box["real_q6"] = None
            status_box["real_q7"] = None
            status_box["real_tip"] = None
            status_box["state"] = f"sim:{sim_label}"
            status_box["q6"] = sq6
            status_box["q7"] = sq7
            status_box["tip"] = K.tip(sq6)
            status_box["q7_deg"] = math.degrees(sq7)
            status_box["preview_q6"] = None
            status_box["preview_q7"] = None
        if on_status is not None:
            on_status(status_box)

    # --- 3. Main unified 100 Hz loop ---
    t_next = time.monotonic()
    while True:
        quitting = stop["flag"] or vision_source.quit_requested or ctrl.should_quit()
        if quitting and real_state == "disarmed":
            break

        if vision_source.reanchor_requested or ctrl.consume_reanchor():
            vision_source.reanchor_requested = False
            sim_follower.request_reanchor()
            if real_follower is not None:
                real_follower.request_reanchor()
            print("  re-anchoring on next steady hand ...")

        obs, vis_err = vision_source.latest()
        if vis_err:
            if real_bus is not None:
                fail_real(vis_err)
            raise Abort(vis_err)
        now = time.monotonic()

        if ctrl.consume_zero_wrist():
            if sim_follower.zero_wrist_from_obs(obs):
                print("  wrist zeroed: current hand posture calibrated as exact LEVEL (0, 0, 0)")
            else:
                print("  cannot zero wrist: hold hand clearly in camera view first")
        if ctrl.consume_reset_wrist_zero():
            sim_follower.reset_wrist_zero()
            print("  wrist calibration reset to default neutral pose")

        # (A) Always step the simulation
        if ctrl.paused:
            sq6_des, sv6_des, sq7_des, sv7_des = list(sim_follower.q_cmd), [0.0] * 6, sim_follower.q7_cmd, 0.0
            sim_follower.v_cmd = [0.0, 0.0, 0.0]
            sim_follower.w_cmd = [0.0, 0.0, 0.0]
            sim_follower.v7_cmd = 0.0
            sim_label = "paused"
        else:
            sq6_des, sv6_des, sq7_des, sv7_des = sim_follower.step(obs, now, wrist_enabled=ctrl.wrist_enabled)
            sim_label = sim_follower.state

        if sim_bus is not None:
            sq_des = sq6_des + ([sq7_des] if use_gripper else [])
            sv_des = [x * a.vel_ff for x in (sv6_des + ([sv7_des] if use_gripper else []))]
            st_sim = sim_bus.mit_all(sq_des, 1.0, ff_for(sq6_des, 1.0, n_mot), sv_des)
            for m, s in st_sim.items():
                sim_last[m] = s["pos"]
                if m <= 6:
                    sim_worst[m - 1] = max(sim_worst[m - 1], abs(s["pos"] - sq_des[m - 1]))
        else:
            for i in range(6):
                sim_last[i + 1] = sq6_des[i]
            if use_gripper:
                sim_last[7] = sq7_des

        # (B) Step the real physical robot state machine (on-demand CAN!)
        real_label = real_state
        try:
            if real_state == "disarmed":
                if not quitting and ctrl.consume_arm():
                    real_error = ""
                    print("  ARM REAL ROBOT requested: connecting CAN & checking rest pose ...")
                    try:
                        real_bus, real_q_rest = make_real_bus()
                        real_last = {m: real_q_rest[m - 1] for m in active_ids}
                        STATE["last_pos"].update(real_last)
                        for m in active_ids:
                            real_bus.send_mit(m, real_q_rest[m - 1], 0.0, 0.0)
                            real_bus.collect(0x02, [m], 0.02)
                            st = real_bus.enable(m)
                            if abs(st["pos"] - real_q_rest[m - 1]) > math.radians(1.0):
                                raise Abort(
                                    f"J{m}: motor reports {math.degrees(st['pos']):+.2f} deg, "
                                    f"mechPos was {math.degrees(real_q_rest[m - 1]):+.2f} deg"
                                )
                        step_real_mit(real_q_rest[:n_mot], 0.0, 0.0)
                        ctrl.armed = True
                        ctrl.clear_disarm()
                        real_stiff_k = 0
                        real_state = "stiffening"
                        real_label = "stiffening"
                        print(f"  real J1-J{n_mot} enabled at zero gain; stiffening ...")
                    except (Abort, OSError) as e:
                        real_error = str(e)
                        print(f"  cannot arm real robot: {real_error}")
                        if real_bus is not None:
                            for m in reversed(list(real_bus.enabled)):
                                try:
                                    real_bus.disable(m)
                                except (Abort, OSError):
                                    pass
                            real_bus.enabled.clear()
                            real_bus.close()
                            real_bus = None
                        ctrl.armed = False
                        real_state = "disarmed"
                        real_label = "disarmed"

            elif real_state == "stiffening":
                real_stiff_k += 1
                n_stiff = int(1.0 * RATE)
                step_real_mit(real_q_rest[:n_mot], real_stiff_k / n_stiff, 0.0)
                if quitting or ctrl.should_disarm():
                    real_release_k = real_stiff_k
                    real_state = "releasing"
                elif real_stiff_k >= n_stiff:
                    delta_r = [real_q_rest[i] - q_line0[i] for i in range(6)]
                    real_lift_pts = plan_line(
                        real_q_rest[:6], ws.rest_tip, ws.ready_tip, a.move_s,
                        delta_r, [0.0] * 6, True,
                        real_q_rest[6] if use_gripper else a.gripper_closed_rad,
                        a.gripper_closed_rad,
                    )
                    real_lift_idx = 0
                    real_lift_prev = list(real_q_rest[:n_mot])
                    real_state = "lifting"
                    print("  lifting real robot to ready pose ...")
                real_label = real_state

            elif real_state == "lifting":
                if quitting or ctrl.should_disarm():
                    start_real_disarm()
                else:
                    q6, q7, ffs = real_lift_pts[real_lift_idx]
                    q_des = q6 + ([q7] if use_gripper else [])
                    v_des = [(q_des[i] - real_lift_prev[i]) / DT * a.vel_ff for i in range(n_mot)]
                    step_real_mit(q_des, 1.0, ffs, v_des)
                    real_lift_prev = q_des
                    real_lift_idx += 1
                    if real_lift_idx >= len(real_lift_pts):
                        real_follower = GestureFollower(ws, list(q6), q7, a)
                        real_follower.start_engage_ramp(now)
                        real_state = "armed"
                        print(f"  REAL ROBOT ARMED — gently ramping ({a.engage_s:g}s) to live sim/hand target!")
                real_label = real_state

            elif real_state == "armed":
                if quitting or ctrl.should_disarm():
                    start_real_disarm()
                    real_label = real_state
                else:
                    # Track sim_follower's EXACT shared goal (anchor + filters) so solid real robot
                    # and cyan sim ghost never diverge in depth/position!
                    real_active = (sim_follower.state in ("ramping", "tracking")) and (not ctrl.paused)
                    rq6, rv6, rq7, rv7 = real_follower.step_to_goal(
                        sim_follower.p_goal, sim_follower.pyr_goal, sim_follower.q7_goal,
                        real_active, now, wrist_enabled=ctrl.wrist_enabled,
                        hold_state=("paused" if ctrl.paused else sim_follower.state),
                    )
                    real_follower.last_openness = sim_follower.last_openness
                    q_des = rq6 + ([rq7] if use_gripper else [])
                    v_des = [x * a.vel_ff for x in (rv6 + ([rv7] if use_gripper else []))]
                    step_real_mit(q_des, 1.0, 1.0, v_des)
                    real_label = real_follower.state

            elif real_state == "disarming":
                if real_disarm_hold > 0:
                    real_disarm_hold -= 1
                    step_real_mit(real_disarm_from[:n_mot], 1.0, 1.0, check_err=False)
                else:
                    real_disarm_k += 1
                    s = ease(real_disarm_k / real_disarm_n)
                    q6 = [real_disarm_from[i] + (real_q_rest[i] - real_disarm_from[i]) * s for i in range(6)]
                    q7_from = real_disarm_from[6] if use_gripper else a.gripper_closed_rad
                    q7 = q7_from + (a.gripper_closed_rad - q7_from) * s
                    ffs = min(1.0, (1.0 - s) / 0.1)
                    step_real_mit(q6 + ([q7] if use_gripper else []), 1.0, ffs, check_err=False)
                    if real_disarm_k >= real_disarm_n:
                        real_release_k = int(1.0 * RATE)
                        real_state = "releasing"
                real_label = real_state

            elif real_state == "releasing":
                q_end = list(real_q_rest[:6]) + ([a.gripper_closed_rad] if use_gripper else [])
                n_rel = int(1.0 * RATE)
                step_real_mit(q_end, max(0.0, real_release_k / n_rel), 0.0, check_err=False)
                real_release_k -= 1
                if real_release_k < 0:
                    close_real_bus()
                real_label = real_state
        except (Abort, OSError) as e:
            fail_real(str(e))
            real_label = "disarmed"

        if sim_label != prev_sim_label or real_label != prev_real_label:
            print(f"  [sim={sim_label} | real={real_label}]")
            prev_sim_label, prev_real_label = sim_label, real_label

        if tutorial is not None:
            sim_tip_now = K.tip([sim_last.get(m, sim_follower.q_cmd[m - 1]) for m in ARM_IDS])
            sim_wdeg = [math.degrees(x) for x in sim_follower.pyr_cmd]
            tutorial.update(now, DT, sim_label, sim_tip_now, sim_follower.last_openness, sim_wdeg,
                            wrist_enabled=ctrl.wrist_enabled)

        publish_status(sim_label, real_label)
        if now - last_log >= 0.5:
            last_log = now
            p = sim_follower.p_cmd
            print(
                f"  sim={sim_label:<9} real={real_label:<10} "
                f"tip=({p[0]:.3f}, {p[1]:+.3f}, {p[2]:.3f}) "
                f"open={sim_follower.last_openness*100:3.0f}%"
            )

        t_next += DT
        now_end = time.monotonic()
        if now_end - t_next > 2 * DT:
            t_next = now_end
        time.sleep(max(0.0, t_next - now_end))

    # Cleanly disable sim_bus on exit
    if sim_bus is not None:
        for m in reversed(list(sim_bus.enabled)):
            sim_bus.disable(m)
        sim_bus.enabled.clear()
    return real_worst if any(real_worst) else sim_worst


def resolve_args(a):
    """Apply mode-dependent CLI defaults (mirror ON by default in external view, OFF in pov)."""
    if getattr(a, "mirror", None) is None:
        a.mirror = (a.mode == "external")
    return a


def build_arg_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["pov", "external"], default=None,
                    help="camera placement: 'pov' (shoulder-mounted) or 'external' (facing the person)")
    ap.add_argument("--mirror", action="store_true", default=None,
                    help="flip left/right like a mirror (default ON in external mode, OFF in pov mode)")
    ap.add_argument("--no-mirror", action="store_false", dest="mirror",
                    help="disable left/right mirroring in external mode (use anatomical robot left/right)")
    ap.add_argument("--list-cameras", action="store_true",
                    help="list detected webcams and supported resolutions/FPS, then exit")
    ap.add_argument("--camera", default="auto",
                    help="camera selection: 'auto' (default), index (0), /dev/video0, or video file")
    ap.add_argument("--resolution", "--res", default="auto",
                    help="capture resolution: 'auto' (best <=720p @ --fps), 'max' (highest @ --fps), "
                         "480p/720p/1080p, or WxH (e.g. 1920x1080)")
    ap.add_argument("--width", type=int, default=None, help="override capture width (px)")
    ap.add_argument("--height", type=int, default=None, help="override capture height (px)")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--hand", choices=["any", "left", "right"], default="any",
                    help="restrict tracking to a specific hand (default: any)")
    ap.add_argument("--model", default=DEFAULT_MODEL, help="path to MediaPipe hand_landmarker.task")
    ap.add_argument("--preview", action="store_true", help="show local OpenCV preview window")
    ap.add_argument("--web-preview", type=int, default=0, metavar="PORT",
                    help="serve live MJPEG preview at http://0.0.0.0:PORT/ (works headless/over SSH)")

    ap.add_argument("--scale-x", type=float, default=0.30,
                    help="forward/back sensitivity (m per unit log-scale depth; 0 disables depth)")
    ap.add_argument("--scale-y", type=float, default=0.45, help="left/right sensitivity (m per image width)")
    ap.add_argument("--scale-z", type=float, default=0.40, help="up/down sensitivity (m per image height)")
    ap.add_argument("--no-wrist", action="store_true",
                    help="start with 3-DOF wrist tracking (J4 pitch, J5 yaw, J6 roll) OFF (level gripper)")
    ap.add_argument("--wrist-scale", type=float, default=1.0, help="wrist orientation gain (default 1.0)")
    ap.add_argument("--max-wrist-speed", type=float, default=1.2, help="max wrist joint speed J4-J6 (rad/s)")
    ap.add_argument("--max-wrist-accel", type=float, default=5.0, help="max wrist angular accel J4-J6 (rad/s^2)")
    ap.add_argument("--wrist-roll", action="store_true", help=argparse.SUPPRESS)

    ap.add_argument("--max-tip-speed", type=float, default=0.20, help="max gripper-tip speed (m/s)")
    ap.add_argument("--max-tip-accel", type=float, default=0.80, help="max gripper-tip acceleration (m/s^2)")
    ap.add_argument("--max-joint-speed", type=float, default=0.60, help="max joint speed (rad/s)")
    ap.add_argument("--filter-min-cutoff", type=float, default=1.2, help="One-Euro min cutoff Hz")
    ap.add_argument("--filter-beta", type=float, default=0.03, help="One-Euro speed responsiveness")
    ap.add_argument("--anchor-mode", choices=["center", "relative"], default="center",
                    help="'center' maps image center to ready pose and gently ramps to detected hand; "
                         "'relative' zeros at wherever the hand first appears")
    ap.add_argument("--engage-s", type=float, default=2.0,
                    help="seconds for the gentle cosine-eased ramp to the detected hand pose on arm/engage")
    ap.add_argument("--anchor-hold", type=float, default=0.35, help="seconds of steady hand to lock anchor")
    ap.add_argument("--clutch-timeout", type=float, default=1.5,
                    help="seconds hand out of view before re-engaging smoothly (0 = never reset)")
    ap.add_argument("--hand-stale-s", type=float, default=0.20, help="max age of hand observation (s)")
    ap.add_argument("--auto-arm", action="store_true",
                    help="arm immediately on startup instead of waiting for ARM in the browser UI")
    ap.add_argument("--tutorial", action="store_true",
                    help="open the interactive guided walkthrough for new users on startup")

    ap.add_argument("--no-gripper", action="store_true", help="arm only (J1-J6); do not enable J7 gripper")
    ap.add_argument("--gripper-closed-rad", type=float, default=0.0, help="J7 motor angle when closed (rad)")
    ap.add_argument("--gripper-open-rad", type=float, default=4.5, help="J7 motor angle when open (rad)")
    ap.add_argument("--gripper-kp", type=float, default=15.0, help="J7 MIT Kp (soft default prevents stall)")
    ap.add_argument("--gripper-kd", type=float, default=0.5, help="J7 MIT Kd")
    ap.add_argument("--gripper-speed", type=float, default=4.5, help="J7 max angular speed (rad/s)")

    ap.add_argument("--move-s", type=float, default=4.0, help="seconds for lift-to-ready and return-to-rest")
    ap.add_argument("--max-err-deg", type=float, default=4.0, help="tracking error abort threshold on J1-J6")
    ap.add_argument("--vel-ff", type=float, default=1.0, help="MIT velocity feed-forward scale (0..1)")
    ap.add_argument("--dry-run", action="store_true", help="kinematics-only test without CAN")
    ap.add_argument("--sim", action="store_true",
                    help="run full 7-motor MIT physics plant locally without CAN (best with --web-preview or --preview)")
    ap.add_argument("-i", "--iface", default="can0")
    return ap


def main():
    a = build_arg_parser().parse_args()
    if a.list_cameras:
        print_cameras()
        return
    if not a.mode:
        sys.exit("error: --mode {pov,external} is required (or pass --list-cameras)")
    resolve_args(a)
    if not 0.0 <= a.vel_ff <= 1.0:
        sys.exit("--vel-ff must be between 0 and 1")
    if a.gripper_open_rad <= a.gripper_closed_rad or a.gripper_open_rad > 4.8:
        sys.exit("--gripper-open-rad must be > --gripper-closed-rad and <= 4.8 rad")

    if a.preview and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        sys.exit("--preview requires a graphical display (DISPLAY/WAYLAND_DISPLAY unset); "
                 "use --web-preview 8080 for headless preview")
    use_gripper = not a.no_gripper
    active_ids = ALL_IDS if use_gripper else ARM_IDS
    kp_list = KP_ARM + ([a.gripper_kp] if use_gripper else [])
    kd_list = KD_ARM + ([a.gripper_kd] if use_gripper else [])

    # Browser UI mode (--web-preview): ONE unified experience — simulation is ALWAYS ON,
    # and clicking ARM REAL ROBOT connects to CAN (--iface) on demand.
    if a.web_preview and not a.dry_run:
        q_rest_sim = [0.0] * len(active_ids)
        sim_bus = SimBus(active_ids, kp_list, kd_list, q_rest_sim)
        status_box = {
            "state": "sim:starting", "sim_state": "starting", "real_state": "disarmed",
            "real_error": "", "tip": K.tip([0.0] * 6), "openness": 0.0, "q7_deg": 0.0,
        }
        ctrl = ArmControl(start_armed=a.auto_arm, wrist_enabled=not a.no_wrist)
        tutorial = TutorialGuide(
            mode=a.mode, mirror=a.mirror, use_gripper=use_gripper,
            use_wrist=not a.no_wrist, active=a.tutorial,
        )
        web_srv = WebPreviewServer(a.web_preview, ctrl=ctrl, status_cb=lambda: dict(status_box), tutorial=tutorial)
        web_srv.start()
        print(f"Unified Sim + Real-Robot Web UI listening at http://0.0.0.0:{a.web_preview}/")
        vis = VisionThread(a, lambda: dict(status_box), web_server=web_srv)
        try:
            vis.start()
            make_real = lambda: connect_real_bus(a.iface, active_ids, kp_list, kd_list, use_gripper)
            worst = run_unified(sim_bus, make_real, vis, q_rest_sim, a, status_box=status_box, ctrl=ctrl, tutorial=tutorial)
        except (Abort, OSError) as e:
            print(f"\nABORT: {e}")
            sys.exit(2)
        finally:
            vis.stop()
            web_srv.stop()
        print("done; worst tracking error J1-J6 (deg): " + "  ".join(
            f"J{i + 1} {math.degrees(v):5.2f}" for i, v in enumerate(worst)
        ))
        return

    # CLI / local-window mode (no --web-preview, or --dry-run)
    bus = None
    if a.sim:
        q_rest = [0.0] * len(active_ids)
        bus = SimBus(active_ids, kp_list, kd_list, q_rest)
        print("running local 7-motor MIT physics simulation (no CAN)")
    elif a.dry_run:
        q_rest = [0.0] * len(active_ids)
    else:
        bus, q_rest = connect_real_bus(a.iface, active_ids, kp_list, kd_list, use_gripper)

    status_box = {"state": "starting", "sim_state": "starting", "real_state": "disarmed",
                  "real_error": "", "tip": K.tip([0.0] * 6), "openness": 0.0, "q7_deg": 0.0}
    ctrl = ArmControl(start_armed=True, wrist_enabled=not a.no_wrist)
    web_srv = None
    if a.web_preview:
        web_srv = WebPreviewServer(a.web_preview, ctrl=ctrl, status_cb=lambda: dict(status_box))
        web_srv.start()
        print(f"Dry-run Web Preview listening at http://0.0.0.0:{a.web_preview}/")

    vis = VisionThread(a, lambda: dict(status_box), web_server=web_srv)
    try:
        vis.start()
        worst = run(bus, vis, q_rest, a, status_box=status_box, ctrl=ctrl, start_armed=True)
    except (Abort, OSError) as e:
        if bus is not None:
            recover(bus, q_rest, a, str(e))
        else:
            print(f"\nABORT: {e}")
        sys.exit(2)
    finally:
        vis.stop()
        if web_srv:
            web_srv.stop()
        if bus is not None:
            bus.close()

    if bus is not None:
        for m in reversed(list(bus.enabled)):
            mode = bus.disable(m)
            if mode != 0:
                print(f"  WARNING: J{m} did not confirm disable")
        print(f"done; back at rest, J1-J{len(active_ids)} disabled")
        print("  worst tracking error J1-J6 (deg): " + "  ".join(
            f"J{i + 1} {math.degrees(v):5.2f}" for i, v in enumerate(worst)
        ))


if __name__ == "__main__":
    main()
