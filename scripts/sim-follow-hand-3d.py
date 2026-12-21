#!/usr/bin/env python3
"""Unified 3D Viser + MuJoCo hand-following UI with on-demand REAL ROBOT Arm / Disarm.

ONE command runs everything:
  - The 3D MuJoCo rigid-body simulation is ALWAYS ON and follows your webcam hand immediately
    (even if no CAN adapter or robot is connected/powered).
  - With --allow-hardware, clicking ARM in the browser UI connects to the B601-RS on --iface (can0),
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
import html as _html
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
    """Unified Viser 3D scene: floating webcam panel + streamlined tabbed B601-RS controls."""
    def __init__(self, urdf_path, port, bounds, a, ctrl, tutorial=None):
        self.a = a
        self.ctrl = ctrl
        self.tutorial = tutorial
        self.server = viser.ViserServer(host=fh.WEB_HOST, port=port, verbose=False)
        self.server.gui.configure_theme(
            control_layout="floating",
            control_width="medium",
            dark_mode=True,
            show_logo=False,
            show_share_button=False,
        )
        self.server.gui.set_panel_label("B601-RS")
        self.server.scene.set_up_direction("+z")
        # Default camera perspective matching the selected mode:
        # external -> front 3/4 view facing the robot (+Y left is viewer's right, matching mirror mode)
        # pov      -> rear 3/4 over-the-shoulder view looking along +X
        try:
            if a.mode == "external":
                self.server.initial_camera.position = (0.95, -0.35, 0.52)
                self.server.initial_camera.look_at = (0.24, 0.0, 0.24)
            else:
                self.server.initial_camera.position = (-0.55, -0.30, 0.60)
                self.server.initial_camera.look_at = (0.30, 0.0, 0.24)
        except Exception:
            pass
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
        self._last_html_t = 0.0
        self._last_cam_t = 0.0
        self._last_sim_st = None
        self._last_real_st = None
        self._last_err = None
        self._last_tut_key = None
        self._mode_caption = (
            f"{a.mode} · {'mirror' if a.mirror else 'anatomical'} · "
            f"{'upright palm' if a.mode == 'external' else 'horiz palm'} neutral"
        )

        # ---- 1. Standalone FLOATING, draggable webcam window (top-left, always visible!) ----
        self.cam_panel = self.server.gui.add_panel()
        with self.cam_panel.add_tab("Webcam", viser.Icon.CAMERA):
            self.gui_cam = self.server.gui.add_image(
                np.zeros((202, 360, 3), dtype=np.uint8), label=None
            )
            self.gui_cam_bar = self.server.gui.add_html(
                self._render_cam_bar("starting", "disarmed", 0.0)
            )
        self.cam_panel.float(x=16, y=16, width=384)

        # ---- 2. Streamlined right control panel: compact status + 1 primary CTA + 2 clean tabs ----
        self.gui_status_html = self.server.gui.add_html(
            self._render_status_card("starting", "disarmed", "")
        )
        if ctrl.allow_hardware:
            self.btn_arm = self.server.gui.add_button("ARM", color="green")
            self.btn_disarm = self.server.gui.add_button(
                "DISARM (Return to Rest)", color="orange", visible=False
            )

            @self.btn_arm.on_click
            def _(_):
                ctrl.request_arm()

            @self.btn_disarm.on_click
            def _(_):
                ctrl.request_disarm()

        tab_group = self.server.gui.add_tab_group()

        def _build_control_tab():
            with tab_group.add_tab("Control", viser.Icon.ADJUSTMENTS):
                self.chk_wrist = self.server.gui.add_checkbox(
                    "Wrist Orientation (J4 / J5 / J6)", initial_value=ctrl.wrist_enabled
                )
                self.gui_wrist_html = self.server.gui.add_html(
                    self._render_wrist_card((0.0, 0.0, 0.0), True, False)
                )
                self.bg_wrist = self.server.gui.add_button_group(
                    "Wrist", ("Set Level Here", "Reset Zero")
                )
                self.gui_telem_html = self.server.gui.add_html(
                    self._render_telem_card((0.302, 0.0, 0.218), 0.0, 0.0)
                )
                self.bg_session = self.server.gui.add_button_group(
                    "Session", ("Pause / Resume", "Re-anchor")
                )
                self.btn_quit = self.server.gui.add_button("Quit", color="red")

        def _build_tutorial_tab():
            with tab_group.add_tab("Tutorial", viser.Icon.BOOK):
                self.gui_tut_html = self.server.gui.add_html(self._render_tutorial_card(None))
                self.gui_tut_bar = self.server.gui.add_progress_bar(
                    0.0, color="green", visible=bool(getattr(a, "tutorial", False))
                )
                self.bg_tut = self.server.gui.add_button_group(
                    "Guide", ("Start / Restart", "Next / Skip", "Close")
                )
                with self.server.gui.add_folder("Gesture Cheat Sheet", expand_by_default=False):
                    if a.mode == "external":
                        cheat = (
                            "- **Neutral (`0,0,0`):** Hand upright, palm facing camera, fingers UP\n"
                            "- **Move X/Y/Z:** Move hand closer/back, left/right, up/down\n"
                            "- **Gripper (J7):** Open palm wide ↔ closed fist\n"
                            "- **Pitch (J4):** Nod fingers forward / tilt back\n"
                            "- **Yaw (J5):** Tilt fingers sideways left / right\n"
                            "- **Roll (J6):** Twist forearm around vertical wrist"
                        )
                    else:
                        cheat = (
                            "- **Neutral (`0,0,0`):** Hand horizontal, palm down, fingers forward\n"
                            "- **Move X/Y/Z:** Reach away/back, left/right, up/down\n"
                            "- **Gripper (J7):** Open palm wide ↔ closed fist\n"
                            "- **Pitch / Yaw / Roll:** Flex up/down, sweep left/right, twist forearm"
                        )
                    self.server.gui.add_markdown(cheat)

        # Open Tutorial tab first if --tutorial was passed, otherwise Control tab first
        if getattr(a, "tutorial", False):
            _build_tutorial_tab()
            _build_control_tab()
        else:
            _build_control_tab()
            _build_tutorial_tab()

        @self.chk_wrist.on_update
        def _(_):
            ctrl.set_wrist(self.chk_wrist.value)

        @self.bg_wrist.on_click
        def _(ev):
            if ev.target.value == "Set Level Here":
                ctrl.request_zero_wrist()
            elif ev.target.value == "Reset Zero":
                ctrl.request_reset_wrist_zero()

        @self.bg_session.on_click
        def _(ev):
            if ev.target.value == "Pause / Resume":
                ctrl.toggle_pause()
            elif ev.target.value == "Re-anchor":
                ctrl.request_reanchor()

        @self.btn_quit.on_click
        def _(_):
            ctrl.request_quit()

        @self.bg_tut.on_click
        def _(ev):
            if self.tutorial is None:
                return
            if ev.target.value == "Start / Restart":
                self.tutorial.start()
            elif ev.target.value == "Next / Skip":
                self.tutorial.next_step()
            elif ev.target.value == "Close":
                self.tutorial.stop()

    @staticmethod
    def _dot_color(state, is_hw=False):
        s = state.lower()
        if not is_hw:
            return "#fbbf24" if s == "paused" else "#38bdf8"
        if s == "disarmed":
            return "#64748b"
        if s == "faulted":
            return "#f87171"
        if s in ("connecting", "stiffening", "lifting", "ramping", "disarming", "releasing"):
            return "#fbbf24"
        return "#4ade80"

    @staticmethod
    def _dot(color):
        return f"<span style='display:inline-block;width:7px;height:7px;border-radius:50%;background:{color};margin-right:5px;vertical-align:middle;'></span>"

    def _render_cam_bar(self, sim_st, real_st, openness):
        sc = self._dot_color(sim_st, False)
        rc = self._dot_color(real_st, True)
        pct = int(round(fh.clamp(openness, 0.0, 1.0) * 100))
        return (
            "<div style='display:flex;align-items:center;justify-content:space-between;gap:8px;"
            "font-family:ui-monospace,monospace;font-size:11px;color:#cbd5e1;padding:4px 2px 0 2px;'>"
            f"<span>{self._dot(sc)}Sim: <b style='color:#f8fafc;'>{_html.escape(sim_st)}</b></span>"
            f"<span>{self._dot(rc)}{_html.escape(self.a.iface)}: <b style='color:#f8fafc;'>{_html.escape(real_st)}</b></span>"
            f"<span style='color:#94a3b8;'>Grip <b style='color:#e2e8f0;'>{pct}%</b></span>"
            "</div>"
        )

    def _render_status_card(self, sim_st, real_st, real_err):
        sc = self._dot_color(sim_st, False)
        rc = self._dot_color(real_st, True)
        err_html = ""
        if real_err:
            err_html = (
                "<div style='margin-top:6px;padding:5px 8px;border-radius:6px;"
                "background:#7f1d1d;color:#fecaca;font-size:11px;line-height:1.35;'>"
                f"<b>CAN:</b> {_html.escape(real_err)}</div>"
            )
        return (
            "<div style='padding:8px 10px;border-radius:8px;background:rgba(30,41,59,0.65);"
            "border:1px solid rgba(148,163,184,0.18);font-family:system-ui,sans-serif;font-size:12px;'>"
            "<div style='display:flex;justify-content:space-between;gap:10px;color:#cbd5e1;'>"
            f"<span>{self._dot(sc)}Sim <b style='color:#f8fafc;'>{_html.escape(sim_st)}</b></span>"
            f"<span>{self._dot(rc)}{_html.escape(self.a.iface)} <b style='color:#f8fafc;'>{_html.escape(real_st)}</b></span>"
            "</div>"
            f"<div style='margin-top:4px;font-size:11px;color:#94a3b8;'>{_html.escape(self._mode_caption)}</div>"
            f"{err_html}</div>"
        )

    def _render_wrist_card(self, wrist_deg, enabled, zeroed):
        if not enabled:
            return (
                "<div style='padding:7px 10px;border-radius:8px;background:rgba(30,41,59,0.45);"
                "border:1px solid rgba(148,163,184,0.15);font-size:12px;color:#86efac;'>"
                "Wrist locked <b>LEVEL (0°, 0°, 0°)</b></div>"
            )
        p, y, r = wrist_deg
        ext = (self.a.mode == "external")
        mir = bool(self.a.mirror)
        rows = [
            ("J4 Pitch", p,
             "LEVEL" if abs(p) <= 5 else (("nod fingers fwd" if ext else "flex down") if p > 0 else ("tilt fingers back" if ext else "extend up"))),
            ("J5 Yaw", y,
             "LEVEL" if abs(y) <= 5 else (("tilt left" if ext else "sweep left") if (y > 0) == (ext and mir) else ("tilt right" if ext else "sweep right"))),
            ("J6 Roll", r,
             "LEVEL" if abs(r) <= 5 else (("twist palm right" if ext else "twist CW") if (r > 0) == (ext and mir) else ("twist palm left" if ext else "twist CCW"))),
        ]
        tr_html = []
        for lbl, deg, cue in rows:
            is_lvl = (cue == "LEVEL")
            col = "#4ade80" if is_lvl else "#fbbf24"
            tr_html.append(
                "<div style='display:flex;align-items:center;justify-content:space-between;gap:6px;padding:2px 0;'>"
                f"<span style='color:#cbd5e1;font-weight:600;min-width:56px;'>{lbl}</span>"
                f"<span style='font-family:ui-monospace,monospace;color:#f8fafc;min-width:46px;text-align:right;'>{deg:+5.1f}&deg;</span>"
                f"<span style='color:{col};font-size:11px;flex:1;text-align:right;'>{cue}</span>"
                "</div>"
            )
        cal_badge = " <span style='color:#818cf8;font-size:10px;'>· custom zero</span>" if zeroed else ""
        return (
            "<div style='padding:7px 10px;border-radius:8px;background:rgba(30,41,59,0.55);"
            "border:1px solid rgba(148,163,184,0.16);font-size:12px;'>"
            + "".join(tr_html)
            + (f"<div style='margin-top:3px;text-align:right;'>{cal_badge}</div>" if cal_badge else "")
            + "</div>"
        )

    @staticmethod
    def _render_telem_card(tip, openness, q7_deg):
        pct = int(round(fh.clamp(openness, 0.0, 1.0) * 100))
        return (
            "<div style='padding:7px 10px;border-radius:8px;background:rgba(30,41,59,0.55);"
            "border:1px solid rgba(148,163,184,0.16);font-size:12px;'>"
            "<div style='display:flex;justify-content:space-between;margin-bottom:5px;'>"
            "<span style='color:#94a3b8;'>Tip XYZ</span>"
            f"<span style='font-family:ui-monospace,monospace;color:#f1f5f9;'>"
            f"{tip[0]:.3f}, {tip[1]:+.3f}, {tip[2]:.3f} m</span></div>"
            "<div style='display:flex;justify-content:space-between;margin-bottom:3px;'>"
            "<span style='color:#94a3b8;'>Gripper (J7)</span>"
            f"<span style='font-family:ui-monospace,monospace;color:#f1f5f9;'>{pct}% ({q7_deg:.0f}&deg;)</span></div>"
            "<div style='height:5px;border-radius:999px;background:#1e293b;overflow:hidden;'>"
            f"<div style='height:100%;width:{pct}%;background:#22c55e;'></div></div>"
            "</div>"
        )

    @staticmethod
    def _render_tutorial_card(tut):
        if not tut or not tut.get("active"):
            return (
                "<div style='padding:10px;border-radius:8px;background:rgba(30,41,59,0.55);"
                "border:1px solid rgba(148,163,184,0.16);font-size:12px;color:#cbd5e1;line-height:1.45;'>"
                "New to hand control? Click <b>Start / Restart</b> below for an interactive "
                "8-step walkthrough safely in simulation (no hardware needed).</div>"
            )
        done = bool(tut.get("completed"))
        eyebrow = "COMPLETE" if done else f"STEP {tut['step_num']} OF {tut['total_steps']}"
        ecol = "#4ade80" if done else "#2dd4bf"
        return (
            "<div style='padding:10px;border-radius:8px;background:rgba(15,41,55,0.85);"
            "border:1px solid rgba(45,212,191,0.25);font-size:12px;line-height:1.45;'>"
            f"<div style='color:{ecol};font-size:10px;font-weight:700;letter-spacing:0.06em;margin-bottom:3px;'>{eyebrow}</div>"
            f"<div style='font-weight:700;font-size:14px;color:#f8fafc;margin-bottom:4px;'>"
            f"{_html.escape(str(tut.get('title', '')))}</div>"
            f"<div style='color:#cbd5e1;margin-bottom:6px;'>{_html.escape(str(tut.get('instruction', '')))}</div>"
            f"<div style='font-family:ui-monospace,monospace;font-size:11px;color:#86efac;'>"
            f"{_html.escape(str(tut.get('hint', '')))}</div>"
            "</div>"
        )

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

        if changed or force:
            self._last_sim_st, self._last_real_st, self._last_err = sim_st, real_st, real_err
            self.gui_status_html.content = self._render_status_card(sim_st, real_st, real_err)
            if self.ctrl.allow_hardware or real_st == "faulted":
                is_disarmed = real_st == "disarmed"
                is_faulted = real_st == "faulted"
                self.btn_arm.visible = is_disarmed or is_faulted
                self.btn_arm.disabled = not is_disarmed
                self.btn_disarm.visible = not is_disarmed
                self.btn_disarm.disabled = is_disarmed or is_faulted or real_st in ("disarming", "releasing")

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
        if tip is not None and sim_st not in ("paused", "starting"):
            self._update_trail(tip)

        # Update compact HTML cards at ~12 Hz (smooth & lightweight for browser DOM)
        if force or changed or (now - self._last_html_t) >= 1.0 / 12.0:
            self._last_html_t = now
            openness = float(status_box.get("openness", 0.0))
            q7_deg = float(status_box.get("q7_deg", 0.0))
            self.gui_cam_bar.content = self._render_cam_bar(sim_st, real_st, openness)
            if tip is not None:
                self.gui_telem_html.content = self._render_telem_card(tip, openness, q7_deg)
            wdeg = status_box.get("wrist_deg")
            if wdeg is not None:
                self.gui_wrist_html.content = self._render_wrist_card(
                    wdeg, self.ctrl.wrist_enabled, bool(status_box.get("wrist_zeroed", False))
                )

        tut = status_box.get("tutorial")
        if tut is not None:
            tkey = (tut.get("active"), tut.get("completed"), tut.get("step_num"), tut.get("hint"), round(tut.get("progress", 0.0), 2))
            if force or tkey != self._last_tut_key:
                self._last_tut_key = tkey
                active = bool(tut.get("active"))
                self.gui_tut_bar.visible = active
                self.gui_tut_bar.value = float(round(tut.get("progress", 0.0) * 100.0, 1))
                self.gui_tut_html.content = self._render_tutorial_card(tut)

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
        tw = 360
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
    ap.add_argument("--port", type=int, default=8080, help=f"Viser 3D web UI port on {fh.WEB_HOST} (default 8080, use SSH port forwarding remotely)")
    ap.add_argument("--scripted", action="store_true",
                    help="use a built-in scripted hand motion instead of the webcam (headless self-test)")
    ap.add_argument("--no-viser", action="store_true", help="run MuJoCo physics without starting Viser")
    a = ap.parse_args()
    if a.list_cameras:
        fh.print_cameras()
        return
    if not a.mode:
        sys.exit("error: --mode {pov,external} is required (or pass --list-cameras)")
    fh.resolve_args(a)
    fh.validate_hardware_args(ap, a)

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
    ctrl = fh.ArmControl(start_armed=a.auto_arm, wrist_enabled=not a.no_wrist,
                         allow_hardware=a.allow_hardware)
    tutorial = fh.TutorialGuide(
        mode=a.mode, mirror=a.mirror, use_gripper=use_gripper,
        use_wrist=not a.no_wrist, active=bool(a.tutorial and not a.scripted),
    )
    scene = None
    if not a.no_viser:
        scene = ViserScene(urdf_path, a.port, ws.bounds, a, ctrl, tutorial=tutorial)
        print(f"3D Simulation UI open at http://{fh.WEB_HOST}:{a.port}/")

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
    make_real = None
    if a.allow_hardware:
        def make_real():
            return fh.connect_real_bus(a.iface, active_ids, kp_list, kd_list, use_gripper)

    if a.scripted:
        vis = ScriptedVisionSource(duration=14.0)
        try:
            worst = fh.run_unified(sim_bus, make_real, vis, q_rest_sim, a,
                                   status_box=status_box, ctrl=ctrl, on_status=on_status, tutorial=tutorial)
        finally:
            if scene:
                scene.stop()
    else:
        vis = fh.VisionThread(
            a,
            lambda: dict(status_box),
            frame_cb=(scene.update_webcam_bgr if scene else None),
        )
        try:
            vis.start()
            worst = fh.run_unified(sim_bus, make_real, vis, q_rest_sim, a,
                                   status_box=status_box, ctrl=ctrl, on_status=on_status, tutorial=tutorial)
        finally:
            vis.stop()
            if scene:
                scene.stop()

    print("done; worst tracking error J1-J6 (deg): " + "  ".join(
        f"J{i + 1} {math.degrees(v):5.2f}" for i, v in enumerate(worst)
    ))


if __name__ == "__main__":
    main()
