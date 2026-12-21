# B601-RS hand guiding

Run `python3 scripts/hand-guide.py` for an offline push-and-release demonstration. It applies a 1 N·m push to the gravity-loaded elbow for half a second, then releases it. In the idealized plant the joint slows and stays near its new position. The model uses illustrative diagonal inertias and matching calibrated gravity on the plant and controller sides. It demonstrates the control law, without predicting contact forces, stiction or drift on a real arm.

The guide controller sends zero desired velocity, the calibrated URDF gravity torque at the latest measured J1–J6 pose and the existing motor damping gains. Over one second it fades position stiffness to zero. It never commands J7. A real arm can drift under calibration error, link friction, cable loads or an unexpected payload. Only the short 5 cm forward / 5 cm up stock lift and descent have prior hardware evidence. The physical arm completed a [hands-off test at full and half position stiffness](gravity-trials-2026-12-21.md). Free guiding, capture and the local return segment have only offline coverage.

## Holding torque and drift

Before the guide prompt, keep the stock arm completely unloaded and clear. During the last stationary second at ready the controller measures how much effort the position spring contributes. For joint i that estimate is `Kp[i] * (ready[i] - mean_angle[i])` in N·m, with angles in radians. Removing that support from a gravity-loaded joint can cause immediate drift. The controller transfers this effort into a fixed local torque bias for guiding and capture. It fades the bias out when rejoining ready. If ready never settles during the hold, the controller skips guiding.

The allowed magnitude is the difference between the stock calibrated and unscaled gravity models at the observed pose. This experimental limit restricts the transfer to the scale of the existing model adjustment. It gives zero on J1, J5 and J6 so the controller does not carry their static friction into the free motion. It is neither a measured force limit nor an uncertainty bound. The controller never updates the bias from a user's push. Stiction and a changing load can still bias it.

## Coupled simulation

The optional tests use the same 3D simulator as hand following and exercise the complete guide state machine against an existing URDF. With the 3D dependencies installed, run the following from the checkout. Set the path to the actual model if it lives elsewhere.

```bash
B601_TEST_URDF="$HOME/.cache/b601-rs/reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf" \
  .venv/bin/python -B -m unittest discover -s tests -p test_guide_dynamics.py -v
```

In the coupled model, removing the spring without transferring support initially let the tip approach folded height after about two seconds with no external push. With the transfer in place, the controller completed a 15 s guide interval. Results depend on how the simulation treats static friction.

| Model and input | Result |
|---|---|
| Sticking friction, no push | Largest change at capture was 0.016° over 15 s. Returned and disabled. |
| Sticking friction, 1 N·m elbow push for 0.5 s | J3 moved 2.43° by capture. Returned and disabled. |
| Default soft friction, no push | J4 drifted 0.47° by capture. After descent and gain fade, wrist roll drifted to +3.03° at zero gain. The controller reported a tracking fault and left disable unconfirmed. |

The [friction solver documentation](https://mujoco.readthedocs.io/en/stable/computation/index.html#noslip-friction-slip-suppression) explains slow slip under soft constraints and the optional NoSlip pass. Both cases retain the same controller checks. The default model's release fault is still a failure to complete the procedure. A passing fault-handling test means the software detected it. **The new mode has no physical hand-guiding validation.** Before human contact, verify free drift, capture, release, independent support and stopping on the actual setup with no one in the workspace.

## Hardware operation

The experimental hardware entry point requires Linux, the correctly zeroed stock closed, empty gripper, the arm physically seated at folded rest, a local Linux gamepad or keyboard and a line-oriented interactive terminal. Arrange independent support for the unbraked shoulder and elbow and an independent means of stopping the machine. Keep people clear of the moving links and pinch points during automatic motion. A second operator can handle the controls. The selected button or key is a software enable, with no safety rating.

1. Select the local evdev input device and CAN interface. For gamepad A use `python3 scripts/hand-guide.py --hardware --iface can0 --deadman /dev/input/eventN`. For a keyboard add `--deadman-key space` and use that keyboard’s event device. Substitute the actual event number. The process needs permission to query that device. It checks the selected key's capability and polls its pressed bit without reading or logging evdev input events. An SSH terminal alone cannot supply physical Space consent.
2. With drives disabled, the selected control released and the lift path clear, type `LIFT`. The program rechecks folded position, drive mode, gripper position, zero filtered current and control release. It checks the disabled status of all six arm joints at zero gain before enabling the first one. The arm stiffens on the stops with zero gravity torque and follows the checked lift. Keep the arm unloaded until the ready prompt.
3. After the ready prompt release the control, then hold it within 15 seconds to guide. Releasing it, reaching 15 seconds of guiding, or crossing the local position or speed boundary ends guiding. The arm captures its measured pose and ramps stiffness back in. A disconnected input device also withdraws consent.
4. Release the control, clear hands and the complete return path, then type `RETURN` after the holding prompt and one stationary second. If using Space in the same terminal, clear any auto-repeated spaces with Ctrl-U before typing. The controller rejoins the lift endpoint over three seconds and descends over five. At folded rest it fades gains to zero and observes the settling joints before requesting confirmed disable. A new invocation is needed for another session.

The stationary check observes 100 intervals at 100 Hz, allowing one tick of scheduling jitter in the total elapsed time. It requires each encoder to span less than 0.25° over the window. Between samples it permits motion at 0.08 rad/s plus one position increment for rounding. The signed mean of each drive's reported velocities must stay within ±0.08 rad/s. A missing interval longer than 40 ms, a nonmonotonic clock, an instantaneous speed above 0.5 rad/s or invalid feedback invalidates the window.

On Bragg, 400 disabled-drive samples showed a single encoder increment of movement or less while reported instantaneous velocities reached 0.275 rad/s. Requiring every speed to stay below 0.08 rad/s prevented every window from passing. The position and mean-velocity checks retain sensitivity to real motion and sustained velocity without treating an isolated speed reading as conclusive. In a separate 400-frame recording at rest the revised check accepted all 300 windows.

During the zero-gain settling period the arm must also remain inside the same ±4° folded envelope used at startup and within the existing 3° tracking tolerance of its measured starting pose. This permits the observed 1.05° change in the folded wrist angle. If stationary folded rest cannot be confirmed within three seconds, the script reports unconfirmed drives. Encoder checks alone cannot prove the arm is physically supported.

The local guide boundary is eight degrees per joint from ready, with 0.05 rad clearance from model limits, at least 20 mm tip height above folded height, and a joint speed limit of 0.5 rad/s. These commissioning thresholds limit travel near the tested lift endpoint. They cannot detect collisions or establish force limits. A boundary crossing requests capture of the current pose. Speeds above 0.8 rad/s or feedback older than 40 ms instead trigger a fault. If the held pose lies outside the return envelope, the script retains the hold and rejects the return. Use the independent support and recovery procedure. A stationary arm can still be held by someone. The operator must visually confirm clearance before authorizing return.

Lost feedback, a drive fault, excessive tracking error or an interrupt stops host commands. A zero drive communication timeout can leave the last command active, while a configured timeout can drop torque. Closing the terminal or pressing Ctrl-C does not guarantee a stop or a supported arm. Use the printed drive IDs to identify unconfirmed drives and establish support before intervention.
