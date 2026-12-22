# B601-RS hand guiding

Run `python3 scripts/hand-guide.py` for an offline push-and-release demonstration. It applies a 1 N·m push to the gravity-loaded elbow for half a second, then releases it. In the idealized plant the joint slows and stays near its new position. The model uses illustrative diagonal inertias and matching calibrated gravity on the plant and controller sides. It demonstrates the control law, without predicting contact forces, stiction or drift on a real arm.

The guide controller sends zero desired velocity, the calibrated URDF gravity torque at the latest measured J1–J6 pose and the existing motor damping gains. Over one second it fades position stiffness to zero on J1–J4 and J6. J5 retains its original wrist yaw target and position gain. The guide controller never commands J7. A real arm can drift under calibration error, link friction, cable loads or an unexpected payload. The earlier six-axis fade completed a [short hands-off test through zero stiffness, capture and return](gravity-trials-2026-12-21.md#ssh-guide-on-and-guide-off). No one pushed or repositioned the physical arm.

## Wrist yaw during guidance

Both SSH and local guidance keep J5 at the lift endpoint target with the stock position gain of 50 N·m/rad and damping of 4 N·m·s/rad. In an unloaded trial with all six springs removed, J5 moved about 0.33° as the wrist unloaded. At the elevated pose the yaw axis was nearly vertical. Removing its restoring torque shifted the modeled gripper point by about a millimetre. Keeping the target preserves this torque without assuming a constant external load. J5 resists rotation. Do not twist the wrist. Base motion can still rotate the tool in world coordinates.

Capture restores the other five springs around their measured angles. J5 retains its original target through early capture, link loss, the return check and the three-second rejoin. The subsequent descent follows the original path back to the measured folded angles and fades **all six** gains at rest. Feedback, gravity, drift and tracking checks still use the actual J5 reading. A guide tick with five axes at zero stiffness still has position control on J5.

## Holding torque and drift

Before the guide prompt, keep the stock arm completely unloaded and clear. During the last stationary second at ready the controller measures how much effort the position spring contributes. For joint i that estimate is `Kp[i] * (ready[i] - mean_angle[i])` in N·m, with angles in radians. Removing that support from a gravity-loaded joint can cause immediate drift. The controller transfers this effort into a fixed local torque bias for guiding and capture. It fades the bias out when rejoining ready. If ready never settles during the hold, the controller skips guiding.

The allowed magnitude is the difference between the stock calibrated and unscaled gravity models at the observed pose. This experimental limit restricts the transfer to the scale of the existing model adjustment. It gives zero on J1, J5 and J6 so the controller does not carry their static friction into the free motion. It is neither a measured force limit nor an uncertainty bound. The controller never updates the bias from a user's push. Stiction and a changing load can still bias it.

## Coupled simulation

The optional tests use the same 3D simulator as hand following and exercise the complete guide state machine against an existing URDF. With the 3D dependencies installed, run the following from the checkout. Set the path to the actual model if it lives elsewhere.

```bash
B601_TEST_URDF="$HOME/.cache/b601-rs/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf" \
  .venv/bin/python -B -m unittest discover -s tests -p test_guide_dynamics.py -v
```

In the coupled model, removing the spring without transferring support initially let the tip approach folded height after about two seconds with no external push. With the transfer in place, the earlier six-axis fade completed a 15 s guide interval. Results depend on how the simulation treats static friction.

| Model and input | Result |
|---|---|
| Sticking friction, no push | Largest change at capture was 0.016° over 15 s. Returned and disabled. |
| Sticking friction, 1 N·m elbow push for 0.5 s | J3 moved 2.43° by capture. Returned and disabled. |
| Default soft friction, no push | J4 drifted 0.47° by capture. After descent and gain fade, wrist roll drifted to +3.03° at zero gain. The controller reported a tracking fault and left disable unconfirmed. |

The [friction solver documentation](https://mujoco.readthedocs.io/en/stable/computation/index.html#noslip-friction-slip-suppression) explains slow slip under soft constraints and the optional NoSlip pass. Both cases retain the same controller checks. The default model's release fault is still a failure to complete the procedure. A passing fault-handling test means the software detected it. **Hand contact and loss of connectivity during a physical lift remain untested.** Before human contact, verify free drift, capture, release, independent support and stopping on the actual setup with no one in the workspace.

## Control over SSH

From the workstation checkout, try the command sequence over a real SSH connection with the lightweight simulated arm first. Bragg needs the checkout in `~/git/b601-rs-utils`, its Python environment and working noninteractive SSH authentication.

```bash
python3 scripts/hand-guide.py --ssh-control bragg.lan
```

The workstation runs the interactive client. SSH carries commands and feedback. Bragg runs an independent process that owns the CAN loop and handles link loss. The SSH mode does not read a keyboard device on Bragg. The local keyboard and gamepad mode remains available separately.

**Adding `--hardware` enables a physical session.** Keep a supervisor beside the independent cutoff, secure the base, arrange independent support for the unbraked links, use only the stock closed empty gripper, and clear the entire swept area and fall zone. Start folded with every drive disabled. Use a single CAN controller. For hands-off trials with automatic return, keep everyone clear throughout the entire session including after a disconnect.

### What startup detects

Run the same command each time. Bragg first checks for a controller belonging to your account in the selected mode. Simulation and hardware are separate. If a controller is waiting for an operator, the client attaches and shows the current phase, feedback and existing disconnect policy. A second operator gets a `busy` snapshot and exits without taking control or opening CAN. If the existing endpoint cannot be reached, startup stops. Only a new controller performs a fresh inspection.

On hardware the inspection checks for other CAN receivers, listens for traffic and reads 20 parameters. The seven angles in degrees and filtered currents in amperes are ordered J1–J7, with the gripper last. The six control modes cover J1–J6. The inspection closes the CAN socket between snapshots. The readings are sequential and can become stale. The receiver and traffic checks cannot guarantee exclusive use of a shared bus.

| Startup state | Meaning and next action |
|---|---|
| `idle` | J1–J6 are within 4° of folded zero and configured for MIT control. J7 is within 0.15 rad of closed. All seven filtered currents read zero. Independently verify the drives are disabled, the gripper is empty and the path is clear before typing `lift`. |
| `diagnostic` | An inspection failed, another receiver or traffic was detected, or the arm is outside those limits. Stay clear. Check the reported reason locally. No lift, automatic homing or takeover is available. |
| `closed` | Inspection ended without commanding motion. This leaves the last motion result file unchanged. |

**Drive enable can remain unknown.** The [motor manual](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS00/RS00User%20Manual251112.pdf) distinguishes the selected control law (`0x7005`) from drive mode in feedback bits 22–23. A drive can be enabled at zero current. A read-only startup sends only type 17 parameter requests. Even zero-gain MIT frames can change an enabled motor's command. Those frames are reserved for the explicitly authorized lift sequence. The controller checks for reset mode on all six arm joints before enabling any. During motion, `drive_mode_J1_J6` reports 0 for reset, 1 for calibration or 2 for running. See the [protocol notes](robstride-protocol.md) for reply details.

| Command | Effect |
|---|---|
| `status` | Refresh the inspection from idle or diagnostic. During motion report feedback from the active loop, including angles, drive modes, torque and temperature. |
| `quit` | Close an idle or diagnostic inspection. |
| `lift` | From idle, confirm local checks, repeat the arm checks, validate the path and lift 50 mm up and forward. SSH permission is checked before the first MIT command and again before enable. |
| `guide on` | From stationary ready, fade J1–J4 and J6 stiffness to zero over one second, retain damping and add the bounded holding bias. |
| `guide off` | During the fade or guiding, capture the five compliant joints and restore their stiffness over one second. |
| `return` | Once holding steady for a second and visually clear, check the rejoin path, descend, fade gains, check folded stability and confirm disable. From idle or diagnostic this only closes the inspection. |

Type commands one at a time after seeing the corresponding state. One guide interval is permitted per lift. An automatic end to guiding also captures the pose. A guide time limit, a boundary or a disconnect never authorizes a second guide interval. A new session starts from folded rest.

### What happens when SSH fails

**By default Bragg attempts a checked return to rest and disables the drives.** It continues controlling the motors locally after the SSH client disappears. No reconnect is needed for a normal return. Stay clear and verify that the current session ended with `disabled` before starting another session. To check the result from the workstation, read the file for the mode you ran.

```bash
ssh bragg.lan 'cat ~/.local/state/b601-rs-utils/last-guide-simulation.json'
ssh bragg.lan 'cat ~/.local/state/b601-rs-utils/last-guide-hardware.json'
```

- The **default** also accepts the explicit flag `--return-on-loss`. Authorizing the lift also authorizes the checked descent on disconnect. This mode assumes the operator keeps the whole work area clear. It has no sensor to verify human clearance. The guide interval lasts at most two seconds including the fade, bounding free motion to about one second for commissioning. An encoder change over 1° from the pre-guide position requests capture early. This limit detects departure from the short stationary test before reaching the 8° guide envelope. It cannot bound physical stopping distance.
- Choose **`--hold-on-loss`** before lifting if someone could be touching the arm. It allows a 15 s guide interval. A disconnect ends guiding and requests a local hold. Older workstation clients that implicitly requested hold keep that behavior. Update the workstation checkout to get the new default.
- Replies to single outstanding requests normally arrive at 10 Hz. EOF or an unanswered request for 0.5 s ends permission to guide. A lost connection before the final lift check cancels startup. After enable, an authorized lift completes locally. Return requires healthy feedback, a stable pose and an in-bounds rejoin. An already committed return continues without SSH. If the checks fail, the controller can remain holding or report a fault. Use independent support and the physical cutoff as needed.
- The function of the heartbeat is to detect a missing operator client. It cannot detect operator absence, a stalled motor process, loss of power, or loss of CAN. The software controls have no safety rating. Never treat Ctrl-C, a broken connection, or terminal silence as a confirmed stop.

### Recover a session that is still holding

Rerun the original command with the same host and simulation or hardware mode. The controller keeps its original policy even if the new command specifies another one. For example, reconnect to the simulator with

```bash
python3 scripts/hand-guide.py --ssh-control bragg.lan
```

For a physical session include `--hardware` as well. Enter `status`. When the arm is holding steady and the whole path is clear, enter `return`. If the worker is already returning, wait for the final result. Reconnecting never resumes guiding. To require an existing worker and skip fresh startup entirely, add `--attach`. If the worker has exited, check the final result and actual drive state. A missing worker alone cannot confirm disable.

The worker uses a same-user Linux abstract socket for reconnects and does not open a network port. It runs outside the SSH session's process group. The host must allow user processes to continue after logout. No permanent service is installed. After a session ends, check `~/.local/state/b601-rs-utils/last-guide-hardware.json` on Bragg for its result and completion timestamp. Simulations use `last-guide-simulation.json`. A prior result can still exist while a new session is running. Verify the timestamp and final drive state before approaching.

## Direct operation with a local input device

The experimental hardware entry point requires Linux, the correctly zeroed stock closed, empty gripper, the arm physically seated at folded rest, a local Linux gamepad or keyboard and a line-oriented interactive terminal. Arrange independent support for the unbraked shoulder and elbow and an independent means of stopping the machine. Keep people clear of the moving links and pinch points during automatic motion. A second operator can handle the controls. The selected button or key is a software enable, with no safety rating.

1. Select the local evdev input device and CAN interface. For gamepad A use `python3 scripts/hand-guide.py --hardware --iface can0 --deadman /dev/input/eventN`. For a keyboard add `--deadman-key space` and use that keyboard’s event device. Substitute the actual event number. The process needs permission to query that device. It checks the selected key's capability and polls its pressed bit without reading or logging evdev input events. An SSH terminal alone cannot supply physical Space consent.
2. With drives disabled, the selected control released and the lift path clear, type `LIFT`. The program rechecks folded position, drive mode, gripper position, zero filtered current and control release. It checks the disabled status of all six arm joints at zero gain before enabling the first one. The arm stiffens on the stops with zero gravity torque and follows the checked lift. Keep the arm unloaded until the ready prompt.
3. After the ready prompt release the control, then hold it within 15 seconds to guide. Releasing it, reaching 15 seconds of guiding, or crossing the local position or speed boundary ends guiding. The arm captures the five compliant angles and ramps their stiffness back in. J5 holds its target. A disconnected input device also withdraws consent.
4. Release the control, clear hands and the complete return path, then type `RETURN` after the holding prompt and one stationary second. If using Space in the same terminal, clear any auto-repeated spaces with Ctrl-U before typing. The controller rejoins the lift endpoint over three seconds and descends over five. At folded rest it fades gains to zero and observes the settling joints before requesting confirmed disable. A new invocation is needed for another session.

The stationary check observes 100 intervals at 100 Hz, allowing one tick of scheduling jitter in the total elapsed time. It requires each encoder to span less than 0.25° over the window. Between samples it permits motion at 0.08 rad/s plus one position increment for rounding. The signed mean of each drive's reported velocities must stay within ±0.08 rad/s. A missing interval longer than 40 ms, a nonmonotonic clock, an instantaneous speed above 0.5 rad/s or invalid feedback invalidates the window.

On Bragg, 400 disabled-drive samples showed a single encoder increment of movement or less while reported instantaneous velocities reached 0.275 rad/s. Requiring every speed to stay below 0.08 rad/s prevented every window from passing. The position and mean-velocity checks retain sensitivity to real motion and sustained velocity without treating an isolated speed reading as conclusive. In a separate 400-frame recording at rest the revised check accepted all 300 windows.

During the zero-gain settling period the arm must also remain inside the same ±4° folded envelope used at startup and within the existing 3° tracking tolerance of its measured starting pose. This permits the observed 1.05° change in the folded wrist angle. If stationary folded rest cannot be confirmed within three seconds, the script reports unconfirmed drives. Encoder checks alone cannot prove the arm is physically supported.

The local guide boundary is eight degrees per joint from ready, with 0.05 rad clearance from model limits, at least 20 mm tip height above folded height, and a joint speed limit of 0.5 rad/s. These commissioning thresholds limit travel near the tested lift endpoint. They cannot detect collisions or establish force limits. A boundary crossing requests capture of the current pose. Speeds above 0.8 rad/s or feedback older than 40 ms instead trigger a fault. If the held pose lies outside the return envelope, the script retains the hold and rejects the return. Use the independent support and recovery procedure. A stationary arm can still be held by someone. The operator must visually confirm clearance before authorizing return.

Lost feedback, a drive fault, excessive tracking error or an interrupt stops host commands. A zero drive communication timeout can leave the last command active, while a configured timeout can drop torque. Closing the terminal or pressing Ctrl-C does not guarantee a stop or a supported arm. Use the printed drive IDs to identify unconfirmed drives and establish support before intervention.
