# Webcam hand-gesture following (`scripts/follow-hand.py`)

The webcam controls a simulated arm by default. Both browser previews listen on `127.0.0.1`. Physical hand following requires `--allow-hardware`. See [Hardware controls](#hardware-controls) before using that flag.

## Gravity compensation

The camera supplies pose targets. The CLI, browser previews and recovery loop calculate stock-arm gravity torque from the previous validated batch of measured J1–J6 angles. The torque ramps down near folded rest where the mechanical supports take the load. J7 receives zero gravity torque. The circle experiment still evaluates the same stock model at its planned angles for comparison with earlier runs.

Physical feed-forward needs a complete, finite batch at most 100 ms old, measured from the start of the request. This additional check catches a stalled controller between batches. Each CAN batch still has a 10 ms exchange deadline. A rejected batch stops the stream and requires operator intervention. The stock model assumes the original unloaded gripper. Tool or payload changes require an updated mass model and independent verification.

Gesture following retains position stiffness. See [hand guiding](hand-guiding.md) for the separate push-and-release experiment. The measured-angle control loop has completed a physical lift, hold and return on Bragg. The full camera-driven demo with these changes has only simulation coverage.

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
- **Gripper (`J7`)** interpolates smoothly between `--gripper-closed-rad` (`0.0` rad) and `--gripper-open-rad` (`4.5` rad) using 3D finger extension + PIP straightness ratios. The default gains are `kp=15` and `kd=0.5`. Pass `--no-gripper` to run J1–J6 only.

## Run a preview

Start in `~/git/b601-rs-utils` on the host with the webcam. For an environment copied from an older path, see [renamed checkouts](../README.md#bragg-and-renamed-checkouts).

Run one preview at a time. Both examples use port 8080. Open [the preview](http://127.0.0.1:8080/) on that host. For a preview running on Bragg, run this tunnel on the viewing computer and open the same address there.

```bash
ssh -N -L 127.0.0.1:8080:127.0.0.1:8080 bragg.lan
```

1. **Interactive 3D preview**

   ```bash
   .venv/bin/python scripts/sim-follow-hand-3d.py --mode external --res=1080p --tutorial
   ```

   The eight-step tutorial covers translation, depth, the gripper, wrist rotation and the hand-loss hold. Open the Tutorial tab to restart or skip a step. In the Control tab, **Set Level Here** stores a comfortable wrist posture as zero. **Reset Zero** clears it.

2. **2D camera and arm preview**

   ```bash
   .venv/bin/python scripts/follow-hand.py --mode external --res=1080p --web-preview=8080
   ```

3. **Scripted tests without a webcam**

   ```bash
   python3 scripts/sim-follow-hand.py
   .venv/bin/python scripts/sim-follow-hand-3d.py --mode pov --scripted --no-viser
   ```

## Hardware controls

The examples above keep CAN closed. The launchers reject `--allow-hardware` together with `--sim`, `--dry-run` or the 3D script's `--scripted` option.

In a browser preview, `--allow-hardware` exposes ARM and DISARM. ARM opens the selected CAN interface, checks the rest pose and MIT mode, enables the joints at zero gain, then lifts the arm. The arm ramps toward the hand target over `--engage-s` seconds. While armed, the solid model shows measured angles and the cyan model shows the simulation. Both previews are local operator interfaces. Anyone with access to a hardware-enabled session can affect motion.

**Startup can cause motion.** In the browser, adding `--auto-arm` bypasses the ARM click. Running `follow-hand.py` with `--allow-hardware` and no `--web-preview` also requests arming immediately.

DISARM requests a return to rest while closing J7. The controller checks motor status throughout that motion and the gain fade. A confirmed release requires a reset-mode reply from every enabled motor.

## Tracking and faults

- If 3D landmarks disappear while 2D landmarks remain, the controller holds the last wrist and depth targets. Image-plane motion and gripper tracking continue. To detect a flipped hand label, it compares the new palm orientation with the last valid one. A large rotation across a gap can still be ambiguous.
- During hand tracking, `--max-wrist-speed` limits the final J4–J6 joint commands, including J4's contribution from leveling the arm. This is a setpoint limit. Actual speed depends on the drives.
- When the whole hand disappears, the controller decelerates and holds. After `--clutch-timeout` seconds, the next steady hand starts a new engagement.
- A J1–J6 tracking error above `--max-err-deg` (4° by default) can start a monitored return from a complete measured pose. J7 can lag while grasping an object. This exception provides no force measurement.
- A reset, drive fault, missing status, unexpected drive mode, temperature above 70 °C or failed return stops further trajectory commands. An unconfirmed release also leaves drive state unknown. The browser shows `faulted`, displays the error and blocks further hardware requests for the session. Torque may persist. A displayed pose can be the last received sample. See [the controller limits](../README.md#what-a-fault-means).
