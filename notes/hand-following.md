# Webcam hand-gesture following (`scripts/follow-hand.py`)

Follows a human's hand in 3D using an attached USB webcam and MediaPipe `HandLandmarker`, smoothly driving J1–J6 (level gripper) and interpolating the J7 gripper between closed fist (`0%`) and open palm (`100%`).

## Setup

Run the idempotent setup script from the repo root (creates `.venv` via `uv`, installs dependencies, caches `hand_landmarker.task` and Seeed's `urdf/RS` meshes, and probes attached webcams + CAN):

```bash
./setup.sh                  # full install (hand-following + 3D MuJoCo/Viser sim)
./setup.sh --minimal        # hand-following only (no MuJoCo/Viser)
./setup.sh --fix-perms      # also add $USER to 'video' group + /dev/video* ACL (sudo)
```

## Camera & resolution selection

Both `follow-hand.py` and `sim-follow-hand-3d.py` probe V4L2 capabilities directly (no `v4l2-ctl` needed), skip metadata-only `/dev/video*` nodes, and select the highest-FPS fourcc (`MJPG` vs `YUYV`) for the chosen resolution:

```bash
.venv/bin/python scripts/follow-hand.py --list-cameras
```

- `--camera auto` (default) picks the first real capture device (or pass `0`, `/dev/video0`, or a video file path).
- `--res` / `--resolution`:
  - `auto` (default): highest resolution ≤ `1280×720` supporting `--fps` (30 fps).
  - `max`: highest available resolution supporting `--fps` (e.g. `1920×1080@30` MJPG on the Logitech C930e).
  - Presets `480p`, `720p`, `1080p`, `4k`, or explicit `WxH` (e.g. `--res 1600x896`), or `--width`/`--height`.

## Modes

The arm's `base_link` frame has `+X` forward, `+Y` robot left, and `+Z` up.

| Mode | Camera placement | Left/Right default | Neutral hand posture (`0, 0, 0` level wrist) |
|---|---|---|---|
| `--mode external` | Facing the human (desk/laptop webcam) | **Mirrored** (your right → screen right; pass `--no-mirror` for anatomical robot left/right) | **Hand upright, palm facing camera, fingers UP** (forearm vertical) |
| `--mode pov` | Shoulder-mounted, looking forward along human reach | Non-mirrored (camera right → robot right `-Y`) | **Hand horizontal, palm down, fingers forward** (forearm horizontal) |

- **Depth (`X`)** is estimated from a pose-invariant apparent palm scale built from the rigid metacarpal landmarks (`0, 5, 9, 13, 17`), so curling or opening fingers does not shift the arm target. Pass `--scale-x 0` to lock X for 2D-only testing.
- **3-DOF Wrist Orientation (`J4` pitch, `J5` yaw, `J6` roll):** enabled by default (`--no-wrist` starts level-only; toggleable live in both the Viser 3D checkbox and the 2D Web UI `Wrist: ON/OFF` button).
  - **Absolute neutral pose** (in default `--anchor-mode center`, handedness-normalized so both left and right hands behave identically; `--anchor-mode relative` anchors to entry pose instead):
    - In **`external` view** (forearm-aligned from upright palm-facing-camera neutral):
      - **Nod fingers forward / back** (wrist flex / extend) → **`J4` pitch** (nose down / up)
      - **Tilt fingers sideways** (radial / ulnar deviation) → **`J5` yaw** (left / right)
      - **Twist forearm** (pronation / supination — turning palm/wrist around forearm axis) → **`J6` roll** (spin gripper jaws ±110°)
    - In **`pov` view** (horizontal palm-down neutral): 1:1 anatomical pitch, yaw, and roll.
  - Filtered with One-Euro filters, protected against mid-twist handedness label flicker, smoothly interpolated during the `--engage-s` ramp, and safely clamped (`±54°` pitch, `±70°` yaw, `±110°` roll, plus a table-height floor guard).
- **Gripper (`J7`)** interpolates smoothly between `--gripper-closed-rad` (`0.0` rad) and `--gripper-open-rad` (`4.5` rad) using 3D finger extension + PIP straightness ratios. Soft default gains (`kp=15`, `kd=0.5`) avoid stalling when grasping objects; pass `--no-gripper` to run J1–J6 only.

## Usage

**One command** runs the always-on simulation AND provides browser **ARM REAL ROBOT / DISARM REAL ROBOT** controls for `can0`:

1. **Interactive 3D MuJoCo + Viser UI** *(recommended — open `http://127.0.0.1:8080/`)*:
   ```bash
   .venv/bin/python scripts/sim-follow-hand-3d.py --mode external --res=1080p
   # new user? launch straight into the interactive 8-step walkthrough:
   .venv/bin/python scripts/sim-follow-hand-3d.py --mode external --res=1080p --tutorial
   # or shoulder-mounted POV:
   .venv/bin/python scripts/sim-follow-hand-3d.py --mode pov --res=1080p
   ```
   - **Interactive Walkthrough / Tutorial:** Pass `--tutorial` or open the **`Tutorial`** tab → **`Start / Restart`** in the browser sidebar (or click **`Tutorial`** in the 2D Web UI) for a live 8-step guided practice in simulation—neutral pose, left/right/up/down, forward/back depth, gripper open/close, J4 pitch, J5 yaw, J6 roll, and clutch hold + arming safety—with automatic progress detection and Next/Skip controls.
   - **Floating Webcam & Wrist Leveling:** The live webcam stream floats in its own draggable top-left window. In the **`Control`** tab, color-coded `J4 Pitch` / `J5 Yaw` / `J6 Roll` leveling cues show which hand motion levels each axis, and **`Set Level Here`** calibrates your comfortable hand posture as exact `(0°, 0°, 0°)` level (persisting across clutches; **`Reset Zero`** clears it).
   - The 3D MuJoCo simulation starts **immediately live** following your webcam hand (works even with no CAN adapter or arm powered off).
   - When ready to engage the physical arm (base clamped, 1 m clear, arm at rest, `./scripts/can-up.sh` run, operator at 48 V switch), click **`ARM`**:
     - Connects to `can0`, checks `J1–J6` at rest (`< 4°`) and `run_mode == 0` (if CAN isn't ready, shows the error in the UI without stopping the simulation).
     - Enables `J1–J7`, lifts off the stops, and **gently ramps/interpolates** (`--engage-s 2.0 s`) the solid arm onto the exact live simulation target while showing the always-on simulation as a translucent cyan ghost.
   - Click **`DISARM (Return to Rest)`** anytime to smoothly glide back to rest closing the gripper, fade torque onto the stops, disable all motors, and release `can0` — while the 3D simulation keeps running live.

2. **Lightweight 2D side-by-side Web UI** *(same unified always-on sim + on-demand real ARM/DISARM toolbar)*:
   ```bash
   .venv/bin/python scripts/follow-hand.py --mode external --res=1080p --web-preview=8080
   ```

3. **Headless automated tests** (no webcam or CAN required):
   ```bash
   python3 scripts/sim-follow-hand.py
   .venv/bin/python scripts/sim-follow-hand-3d.py --mode pov --scripted --no-viser
   ```

## Control & safety notes

- **Unified always-on sim + controlled real Arm/Disarm:**
  - The simulation is **always on** and starts live immediately with **Pause/Resume Sim** and **Re-anchor Hand** controls.
  - **ARM REAL ROBOT** is a controlled physical action: opens `can0` on demand, verifies rest pose & `run_mode == 0`, enables J1–J7 at zero gain, ramps gains, lifts to ready, and runs a **gentle cosine-eased engage ramp** (`--engage-s 2.0`, `state=ramping`) to interpolate smoothly onto the detected hand position & palm openness.
  - **DISARM REAL ROBOT** is a controlled physical action: never cuts torque in mid-air—smoothly glides back to rest closing the gripper, fades torque onto the stops, disables all real motors, and releases `can0` while the simulation stays live. (`--auto-arm` arms immediately on startup.)
- **Decoupled threads:** OpenCV + MediaPipe runs in a background thread (~30 Hz even at 1080p) while the RobStride MIT loop runs independently at 100 Hz on the main thread (7 motors = 1400 frames/s ≈ 20% bus load).
- **Smoothing & clutching:** Raw hand observations pass through a One-Euro filter, are clamped to a verified workspace box (`x ∈ [+2, +24] cm`, `y ∈ [±22] cm`, `z ∈ [+3, +28] cm` relative to rest tip), and are tracked via a zero-overshoot acceleration/speed-limited smoother (`0.20 m/s`, `0.80 m/s²`). When the hand leaves the frame, the arm smoothly brakes and holds; after `--clutch-timeout` (1.5 s) out of view, the next steady hand re-engages with the gentle ramp.
- **Abort & recovery:** Any fault bit, type-21 fault report, unexpected mid-run type-0 reset announcement, missing reply, temp > 70 °C, or J1–J6 tracking error > `--max-err-deg` (`4.0°`) freezes the arm, glides back to rest closing J7, fades torque on the stops, and disables all motors. J7 tracking error does not trigger an arm abort so grasping objects works safely.
