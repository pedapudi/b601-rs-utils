#!/usr/bin/env python3
"""Unified 3D Viser + MuJoCo hand-following UI with on-demand REAL ROBOT Arm / Disarm.

ONE command runs everything:
  - The 3D MuJoCo rigid-body simulation is ALWAYS ON and follows your webcam hand immediately
    (even if no CAN adapter or robot is connected/powered).
  - Clicking 'ARM REAL ROBOT' in the browser UI connects to the real B601-RS on --iface (can0),
    verifies rest pose & MIT run_mode, enables J1-J7, lifts off the stops, and gently interpolates
    (--engage-s 2.0 s) into the detected hand position. While armed, the solid 3D arm shows the
    real robot's live measured pose and the translucent cyan arm shows the always-on simulation.
  - Clicking 'DISARM REAL ROBOT' smoothly glides the real arm back to rest closing the gripper,
    fades torque onto the stops, disables all motors, and releases CAN — while the simulation
    keeps running live.

Usage:
  .venv/bin/python scripts/sim-follow-hand-3d.py --mode external --res=1080p
  .venv/bin/python scripts/sim-follow-hand-3d.py --mode pov --res=1080p
  .venv/bin/python scripts/sim-follow-hand-3d.py --mode pov --scripted   # headless self-test
"""
import importlib.util
import math
import os
import struct
import subprocess
import sys
import threading
import time

import mujoco
import numpy as np
import viser
import yourdfpy
from viser.extras import ViserUrdf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
spec = importlib.util.spec_from_file_location("fh", os.path.join(HERE, "follow-hand.py"))
fh = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fh)
K = fh.K

URDF_CACHE = os.path.expanduser("~/.cache/b601-rs/reBotArm_control_py")
URDF_REL = "urdf/RS/urdf/ReBot_Arm_RS.urdf"
URDF_REPO = "https://github.com/Seeed-Projects/reBotArm_control_py.git"

# System-identified joint dynamics from Seeed's urdf/RS/identified/joint_dynamics.yaml
ARMATURE_6 = [0.00587, 0.01065, 0.00887, 0.00172, 0.00174, 0.00060]
FRICTION_6 = [0.46, 0.22, 0.17, 0.14, 0.12, 0.10]
DAMPING_6 = [0.02, 0.02, 0.02, 0.02, 0.01, 0.01]
JAW_MAX_M = 0.03575   # half of Seeed's 71.5 mm total parallel jaw travel


def ensure_urdf():
    urdf_path = os.path.join(URDF_CACHE, URDF_REL)
    if os.path.exists(urdf_path):
        return urdf_path
    os.makedirs(os.path.dirname(URDF_CACHE), exist_ok=True)
    print(f"fetching Seeed B601-RS URDF + meshes to {URDF_CACHE} ...")
    subprocess.run(
        ["git", "clone", "--depth", "1", "--filter=blob:none", "--sparse", URDF_REPO, URDF_CACHE],
        check=True,
    )
    subprocess.run(["git", "-C", URDF_CACHE, "sparse-checkout", "set", "urdf/RS"], check=True)
    return urdf_path


class MuJoCoBus(fh.Bus):
    """Coupled rigid-body MuJoCo 4.x simulator implementing follow-hand.py's exact MIT Bus."""
    def __init__(self, urdf_path, active_ids, kp_list, kd_list, gripper_open_rad=4.5,
                 realtime=True, on_step=None):
        self.active_ids = list(active_ids)
        self.kp = list(kp_list)
        self.kd = list(kd_list)
        self.gripper_open_rad = gripper_open_rad
        self.realtime = realtime
        self.on_step = on_step

        self.model = mujoco.MjModel.from_xml_path(urdf_path)
        self.data = mujoco.MjData(self.model)
        # Keep exact URDF joint limits (hard stops); disable raw SolidWorks convex-hull self-penetration
        self.model.geom_contype[:] = 0
        self.model.geom_conaffinity[:] = 0
        self.model.jnt_limited[:] = 1
        # 5 kHz physics substep keeps explicit MIT damping (kd=4 on J6's ~0.001 kg*m^2 inertia) stable
        self.model.opt.timestep = 0.0002

        for i in range(6):
            self.model.dof_armature[i] = ARMATURE_6[i]
            self.model.dof_frictionloss[i] = FRICTION_6[i]
            self.model.dof_damping[i] = DAMPING_6[i]
        for i in (6, 7):
            self.model.dof_armature[i] = 0.05
            self.model.dof_frictionloss[i] = 0.15
            self.model.dof_damping[i] = 6.0

        self.data.qpos[:] = 0.0
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

        self.enabled = []
        self.enabled_set = set()
        self.cmd = {m: None for m in active_ids}
        self.queue = []
        self._lock = threading.Lock()
        self._last_t = time.monotonic()

    def qpos_copy(self):
        with self._lock:
            return self.data.qpos.copy()

    def _q7_rad(self):
        jaw = 0.5 * (float(self.data.qpos[6]) + float(self.data.qpos[7]))
        return fh.clamp(jaw / JAW_MAX_M, 0.0, 1.15) * self.gripper_open_rad

    def _v7_rad(self):
        djaw = 0.5 * (float(self.data.qvel[6]) + float(self.data.qvel[7]))
        return (djaw / JAW_MAX_M) * self.gripper_open_rad

    def step_physics(self, dt):
        n_sub = max(1, int(round(dt / self.model.opt.timestep)))
        with self._lock:
            for _ in range(n_sub):
                self.data.qfrc_applied[:] = 0.0
                # Arm joints J1-J6: exact RobStride MIT law
                for i in range(6):
                    m = i + 1
                    c = self.cmd.get(m)
                    if m in self.enabled_set and c is not None:
                        p, v, kp, kd, tff = c
                        tmax = fh.LIM[i]["t"]
                        tau = kp * (p - self.data.qpos[i]) + kd * (v - self.data.qvel[i]) + tff
                        self.data.qfrc_applied[i] = fh.clamp(tau, -tmax, tmax)
                # Folded rest-pose link-on-link wrist support (matches hardware: J4 sits at ~0)
                if self.data.qpos[1] < 0.02 and self.data.qpos[2] < 0.02 and self.data.qpos[3] < 0.0:
                    self.data.qfrc_applied[3] += -400.0 * self.data.qpos[3] - 12.0 * self.data.qvel[3]

                # Gripper J7 -> symmetric prismatic fingers gripper_joint1 & gripper_joint2
                c7 = self.cmd.get(7)
                if 7 in self.enabled_set and c7 is not None:
                    p7, v7, kp7, kd7, _ = c7
                    jaw_des = fh.clamp(p7 / max(self.gripper_open_rad, 1e-4), 0.0, 1.0) * JAW_MAX_M
                    djaw_des = (v7 / max(self.gripper_open_rad, 1e-4)) * JAW_MAX_M
                    # Scale motor-angle gains to prismatic jaw force (N/m, N*s/m)
                    kp_jaw = kp7 * 35.0
                    kd_jaw = kd7 * 35.0
                    for j in (6, 7):
                        f = kp_jaw * (jaw_des - self.data.qpos[j]) + kd_jaw * (djaw_des - self.data.qvel[j])
                        self.data.qfrc_applied[j] = fh.clamp(f, -60.0, 60.0)
                mujoco.mj_step(self.model, self.data)
            qpos = self.data.qpos.copy()
        if self.on_step:
            self.on_step(qpos)

    def _push_status(self, m, mode):
        i = m - 1
        L = fh.LIM[i]
        if m <= 6:
            pos = float(self.data.qpos[i])
            vel = float(self.data.qvel[i])
            tau = float(self.data.qfrc_applied[i])
        else:
            pos = self._q7_rad()
            vel = self._v7_rad()
            tau = 0.0
        ident = (0x02 << 24) | (mode << 22) | (m << 8) | fh.HOST
        data = struct.pack(">HHHH", fh.s16(pos, L["p"]), fh.s16(vel, L["v"]), fh.s16(tau, L["t"]), 240)
        self.queue.append((ident, data))

    def send(self, cid, data):
        typ, m = cid >> 24, cid & 0xFF
        if typ == 0x01:
            i = m - 1
            L = fh.LIM[i]
            p, v, kp, kd = struct.unpack(">HHHH", data)
            self.cmd[m] = (
                (p - 32767) / 32767 * L["p"],
                (v - 32767) / 32767 * L["v"],
                kp / 65535 * L["kp"],
                kd / 65535 * L["kd"],
                (((cid >> 8) & 0xFFFF) - 32767) / 32767 * L["t"],
            )
            # Step MuJoCo once per full control tick (on the last active motor)
            if m == self.active_ids[-1]:
                if self.realtime:
                    now = time.monotonic()
                    dt = fh.clamp(now - self._last_t, 0.002, 0.03)
                    self._last_t = now
                else:
                    dt = fh.DT
                self.step_physics(dt)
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


def add_workspace_wireframe(server, bounds):
    (x0, x1), (y0, y1), (z0, z1) = bounds
    corners = [
        [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
        [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
    ]
    edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
             (0, 4), (1, 5), (2, 6), (3, 7)]
    segs = np.array([[corners[i], corners[j]] for i, j in edges], dtype=np.float32)
    server.scene.add_line_segments(
        "/workspace_box",
        points=segs,
        colors=(60, 210, 170),
        line_width=1.5,
    )


def q_to_urdf8(q6, q7_rad, gripper_open_rad):
    jaw = fh.clamp(q7_rad / max(gripper_open_rad, 1e-4), 0.0, 1.0) * JAW_MAX_M
    return np.array([q6[0], q6[1], q6[2], q6[3], q6[4], q6[5], jaw, jaw], dtype=np.float64)


class ViserScene:
    """Unified Viser 3D scene: always-on MuJoCo sim + on-demand REAL ROBOT Arm/Disarm controls."""
    def __init__(self, urdf_path, port, bounds, a, ctrl):
        self.a = a
        self.ctrl = ctrl
        self.server = viser.ViserServer(host="0.0.0.0", port=port, verbose=False)
        self.server.scene.set_up_direction("+z")
        self.server.scene.add_grid("/grid", width=1.4, height=1.4, cell_size=0.1, position=(0.15, 0.0, 0.0))
        urdf = yourdfpy.URDF.load(urdf_path)
        # Primary solid arm: shows live MuJoCo sim when real robot is disarmed, and REAL robot when armed
        self.solid_urdf = ViserUrdf(self.server, urdf, root_node_name="/b601")
        # Translucent cyan ghost arm: shows always-on live simulation alongside the real robot while armed
        self.ghost_urdf = ViserUrdf(
            self.server,
            urdf,
            root_node_name="/b601_sim_ghost",
            mesh_color_override=(0.15, 0.85, 0.95, 0.35),
        )
        self.ghost_urdf.update_cfg(np.zeros(8))
        self.ghost_urdf.show_visual = False

        add_workspace_wireframe(self.server, bounds)
        self.target_sphere = self.server.scene.add_icosphere(
            "/target_tip", radius=0.012, color=(235, 75, 75), position=(0.382, 0.0, 0.338)
        )
        self.trail = []
        self._last_vis_t = 0.0
        self._last_status_t = 0.0
        self._last_cam_t = 0.0
        self._last_sim_st = None
        self._last_real_st = None
        self._last_err = None

        with self.server.gui.add_folder("B601-RS Hand Follow (Sim + Real Robot)"):
            self.gui_mode = self.server.gui.add_text("Mode", initial_value=f"{a.mode}{' (mirror)' if a.mirror else ''}", disabled=True)
            self.gui_sim = self.server.gui.add_text("Simulation", initial_value="STARTING", disabled=True)
            self.gui_real = self.server.gui.add_text(f"Real Robot ({a.iface})", initial_value="DISARMED", disabled=True)
            self.gui_err = self.server.gui.add_text("CAN Status", initial_value="idle (not connected)", disabled=True)
            self.gui_tip = self.server.gui.add_text("Tip XYZ (m)", initial_value="0.302, 0.000, 0.218", disabled=True)
            self.gui_wrist = self.server.gui.add_text("Wrist P/Y/R (deg)", initial_value="+0, +0, +0", disabled=True)
            self.gui_grip = self.server.gui.add_text("Gripper", initial_value="0% (0.0 deg)", disabled=True)
            self.chk_wrist = self.server.gui.add_checkbox("Wrist Orientation (J4/J5/J6)", initial_value=ctrl.wrist_enabled)

            self.btn_arm = self.server.gui.add_button("ARM REAL ROBOT (Ramp to Hand)", color="green")
            self.btn_disarm = self.server.gui.add_button("DISARM REAL ROBOT (Return to Rest)", color="orange", disabled=True)
            self.btn_pause = self.server.gui.add_button("Pause Sim", color="blue")
            self.btn_reanchor = self.server.gui.add_button("Re-anchor Hand")
            self.btn_quit = self.server.gui.add_button("Quit", color="red")
            self.gui_cam = self.server.gui.add_image(
                np.zeros((240, 320, 3), dtype=np.uint8), label="Webcam (MediaPipe)"
            )

        @self.chk_wrist.on_update
        def _(_):
            ctrl.set_wrist(self.chk_wrist.value)

        @self.btn_arm.on_click
        def _(_):
            ctrl.request_arm()

        @self.btn_disarm.on_click
        def _(_):
            ctrl.request_disarm()

        @self.btn_pause.on_click
        def _(_):
            paused = ctrl.toggle_pause()
            self.btn_pause.name = "Resume Sim" if paused else "Pause Sim"

        @self.btn_reanchor.on_click
        def _(_):
            ctrl.request_reanchor()

        @self.btn_quit.on_click
        def _(_):
            ctrl.request_quit()

    def _update_trail(self, tip):
        self.trail.append([float(tip[0]), float(tip[1]), float(tip[2])])
        if len(self.trail) > 120:
            self.trail = self.trail[-120:]
        if len(self.trail) >= 2:
            pts = np.array(self.trail, dtype=np.float32)
            segs = np.stack([pts[:-1], pts[1:]], axis=1)
            self.server.scene.add_line_segments("/tip_trail", points=segs, colors=(80, 230, 130), line_width=2.0)

    def sync_status(self, status_box, force=False):
        now = time.monotonic()
        sim_st = str(status_box.get("sim_state", "waiting"))
        real_st = str(status_box.get("real_state", "disarmed"))
        real_err = str(status_box.get("real_error", ""))
        changed = (sim_st != self._last_sim_st or real_st != self._last_real_st or real_err != self._last_err)
        if not force and not changed and (now - self._last_status_t) < 1.0 / 35.0:
            return
        self._last_status_t = now

        if changed:
            self._last_sim_st, self._last_real_st, self._last_err = sim_st, real_st, real_err
            self.gui_sim.value = sim_st.upper()
            self.gui_real.value = real_st.upper()
            self.gui_err.value = real_err if real_err else ("connected & active" if real_st != "disarmed" else "idle (not connected)")
            self.btn_arm.disabled = (real_st != "disarmed")
            self.btn_disarm.disabled = real_st in ("disarmed", "disarming", "releasing")

        sq6 = status_box.get("sim_q6")
        sq7 = status_box.get("sim_q7", 0.0)
        rq6 = status_box.get("real_q6")
        rq7 = status_box.get("real_q7", 0.0)
        if rq6 is not None and real_st != "disarmed":
            # Real robot active: solid = real robot measured joints, translucent cyan = always-on sim
            self.solid_urdf.update_cfg(q_to_urdf8(rq6, rq7, self.a.gripper_open_rad))
            if sq6 is not None:
                self.ghost_urdf.show_visual = True
                self.ghost_urdf.update_cfg(q_to_urdf8(sq6, sq7, self.a.gripper_open_rad))
        else:
            # Real robot disarmed: solid = always-on live simulation, hide ghost
            self.ghost_urdf.show_visual = False
            if sq6 is not None:
                self.solid_urdf.update_cfg(q_to_urdf8(sq6, sq7, self.a.gripper_open_rad))

        p_goal = status_box.get("p_goal")
        if p_goal is not None:
            self.target_sphere.position = tuple(float(x) for x in p_goal)
        tip = status_box.get("tip")
        if tip is not None:
            self.gui_tip.value = f"{tip[0]:.3f}, {tip[1]:+.3f}, {tip[2]:.3f}"
            if sim_st not in ("paused", "starting"):
                self._update_trail(tip)
        wdeg = status_box.get("wrist_deg")
        if wdeg is not None:
            self.gui_wrist.value = f"{wdeg[0]:+5.1f}, {wdeg[1]:+5.1f}, {wdeg[2]:+5.1f}"
        self.gui_grip.value = f"{status_box.get('openness', 0.0)*100:3.0f}% ({status_box.get('q7_deg', 0.0):5.1f} deg)"

    def update_robot(self, qpos, status_box):
        """Called from MuJoCoBus during startup lift before main loop publishes status."""
        if status_box.get("real_state", "disarmed") != "disarmed":
            return
        now = time.monotonic()
        if now - self._last_vis_t < 1.0 / 35.0:
            return
        self._last_vis_t = now
        self.solid_urdf.update_cfg(qpos)

    def update_webcam_bgr(self, bgr):
        now = time.monotonic()
        if now - self._last_cam_t < 1.0 / 15.0:
            return
        self._last_cam_t = now
        import cv2
        h, w = bgr.shape[:2]
        tw = 320
        th = max(1, int(round(h * (tw / max(w, 1)))))
        small = cv2.resize(bgr, (tw, th))
        self.gui_cam.image = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)

    def stop(self):
        self.server.stop()


class ScriptedVisionSource:
    """Headless scripted hand trajectory for automated verification (--scripted)."""
    def __init__(self, duration=14.0):
        self.t0 = time.monotonic()
        self.duration = duration
        self.quit_requested = False
        self.reanchor_requested = False

    def latest(self):
        t = time.monotonic() - self.t0
        if t >= self.duration:
            self.quit_requested = True
        if t < 5.2:
            return None, None
        now = time.monotonic()
        if t < 6.0:
            return fh.HandObs(now, u=0.5, v=0.5, scale=1.5, openness=0.0, roll=0.0), None
        if t < 9.5:
            s = (t - 6.0) / 3.5
            return fh.HandObs(now, u=0.5 + 0.20 * s, v=0.5 - 0.15 * s, scale=1.5 - 0.35 * s,
                              openness=s, roll=0.0), None
        if t < 11.5:
            return fh.HandObs(now, u=0.70, v=0.35, scale=1.15, openness=1.0, roll=0.0), None
        return fh.HandObs(now, u=0.50, v=0.50, scale=1.50, openness=0.0, roll=0.0), None


def main():
    ap = fh.build_arg_parser()
    ap.description = __doc__
    ap.add_argument("--port", type=int, default=8080, help="Viser 3D web UI port (default 8080)")
    ap.add_argument("--scripted", action="store_true",
                    help="use a built-in scripted hand motion instead of the webcam (headless self-test)")
    ap.add_argument("--no-viser", action="store_true", help="run MuJoCo physics without starting Viser")
    a = ap.parse_args()
    if a.list_cameras:
        fh.print_cameras()
        return
    if not a.mode:
        sys.exit("error: --mode {pov,external} is required (or pass --list-cameras)")

    urdf_path = ensure_urdf()
    use_gripper = not a.no_gripper
    active_ids = fh.ALL_IDS if use_gripper else fh.ARM_IDS
    kp_list = fh.KP_ARM + ([a.gripper_kp] if use_gripper else [])
    kd_list = fh.KD_ARM + ([a.gripper_kd] if use_gripper else [])
    q_rest_sim = [0.0] * len(active_ids)

    ws = fh.Workspace(q_rest_sim[:6])
    status_box = {
        "state": "sim:starting",
        "sim_state": "starting",
        "real_state": "disarmed",
        "real_error": "",
        "sim_q6": [0.0] * 6,
        "sim_q7": 0.0,
        "real_q6": None,
        "real_q7": None,
        "q6": [0.0] * 6,
        "q7": 0.0,
        "tip": ws.rest_tip,
        "p_goal": ws.ready_tip,
        "bounds": ws.bounds,
        "openness": 0.0,
        "q7_deg": 0.0,
    }
    ctrl = fh.ArmControl(start_armed=a.auto_arm and not a.scripted, wrist_enabled=not a.no_wrist)
    scene = None
    if not a.no_viser:
        scene = ViserScene(urdf_path, a.port, ws.bounds, a, ctrl)
        print(f"Unified 3D Sim + Real-Robot UI open at http://0.0.0.0:{a.port}/")

    sim_bus = MuJoCoBus(
        urdf_path,
        active_ids,
        kp_list,
        kd_list,
        gripper_open_rad=a.gripper_open_rad,
        realtime=True,
        on_step=(lambda qpos: scene.update_robot(qpos, status_box)) if scene else None,
    )
    on_status = (lambda sb: scene.sync_status(sb)) if scene else None
    make_real = lambda: fh.connect_real_bus(a.iface, active_ids, kp_list, kd_list, use_gripper)

    if a.scripted:
        vis = ScriptedVisionSource(duration=14.0)
        try:
            worst = fh.run_unified(sim_bus, make_real, vis, q_rest_sim, a,
                                   status_box=status_box, ctrl=ctrl, on_status=on_status)
        finally:
            if scene:
                scene.stop()
    else:
        a.sim = True
        vis = fh.VisionThread(
            a,
            lambda: dict(status_box),
            frame_cb=(scene.update_webcam_bgr if scene else None),
        )
        try:
            vis.start()
            worst = fh.run_unified(sim_bus, make_real, vis, q_rest_sim, a,
                                   status_box=status_box, ctrl=ctrl, on_status=on_status)
        finally:
            vis.stop()
            if scene:
                scene.stop()

    print("done; worst tracking error J1-J6 (deg): " + "  ".join(
        f"J{i + 1} {math.degrees(v):5.2f}" for i, v in enumerate(worst)
    ))


if __name__ == "__main__":
    main()
