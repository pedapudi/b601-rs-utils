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

| Mode | Camera placement | Image right (`+u`) | Image up (`-v`) | Hand moves closer (larger palm) |
|---|---|---|---|---|
| `--mode pov` | Shoulder-mounted, looking forward along human reach | `-Y` (robot right) | `+Z` (up) | `-X` (pull back; reaching away = `+X` forward) |
| `--mode external` | Facing the human (desk/laptop webcam) | `+Y` (person's left; add `--mirror` to flip) | `+Z` (up) | `+X` (reach forward toward camera) |

- **Depth (`X`)** is estimated from a pose-invariant apparent palm scale built from the rigid metacarpal landmarks (`0, 5, 9, 13, 17`), so curling or opening fingers does not shift the arm target. Pass `--scale-x 0` to lock X for 2D-only testing.
- **3-DOF Wrist Orientation (`J4` pitch, `J5` yaw, `J6` roll):** enabled by default (`--no-wrist` starts level-only; toggleable live in both the Viser 3D checkbox and the 2D Web UI `Wrist: ON/OFF` button). Computed from the relative 3D rotation matrix `R_curr @ R_anchor.T` of the rigid palm landmarks in `hand_world_landmarks` (gimbal-lock free for any neutral hand pose, invariant to finger open/close), filtered with One-Euro filters, smoothly interpolated during the `--engage-s` ramp, and safely clamped (`±54°` pitch, `±70°` yaw, `±110°` roll, plus a table-height floor guard).
- **Gripper (`J7`)** interpolates smoothly between `--gripper-closed-rad` (`0.0` rad) and `--gripper-open-rad` (`4.5` rad) using 3D finger extension + PIP straightness ratios. Soft default gains (`kp=15`, `kd=0.5`) avoid stalling when grasping objects; pass `--no-gripper` to run J1–J6 only.

## Usage

**One command** runs the always-on simulation AND provides browser **ARM REAL ROBOT / DISARM REAL ROBOT** controls for `can0`:

1. **Interactive 3D MuJoCo + Viser UI** *(recommended — open `http://127.0.0.1:8080/`)*:
   ```bash
   .venv/bin/python scripts/sim-follow-hand-3d.py --mode external --res=1080p
   # or shoulder-mounted POV:
   .venv/bin/python scripts/sim-follow-hand-3d.py --mode pov --res=1080p
   ```
   - The 3D MuJoCo simulation starts **immediately live** following your webcam hand (works even with no CAN adapter or arm powered off).
   - When ready to engage the physical arm (base clamped, 1 m clear, arm at rest, `./scripts/can-up.sh` run, operator at 48 V switch), click **`ARM REAL ROBOT (Ramp to Hand)`** in the Viser sidebar:
     - Connects to `can0`, checks `J1–J6` at rest (`< 4°`) and `run_mode == 0` (if CAN isn't ready, shows the error in the UI without stopping the simulation).
     - Enables `J1–J7`, lifts off the stops, and **gently ramps/interpolates** (`--engage-s 2.0 s`) the solid real arm straight onto the detected hand position while showing the always-on simulation as a translucent cyan ghost.
   - Click **`DISARM REAL ROBOT (Return to Rest)`** anytime to smoothly glide the real arm back to rest closing the gripper, fade torque onto the stops, disable all real motors, and release `can0` — while the 3D simulation keeps running live.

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
