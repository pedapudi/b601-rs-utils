# B601-RS motion trials, 2026-12-19: overview and analysis

This is what was done with the arm on host `bragg` on 2026-12-19, from a bare CAN link to tracing circles with the gripper tip. It gives the measured results and what they mean.

These results describe the scripts used during the trials. See [the current controls and fault behavior](../README.md#what-a-fault-means) before operating the arm.

Companion documents:
- `seeed-b601-rs-getting-started.md`: Seeed setup, hardware and protocol summary, measured bus facts (section 11).
- `robstride-protocol.md`: the full RobStride CAN protocol reference.

Evidence labels follow the other notes:
- **Observed:** measured on this arm.
- **Docs / Code:** from Seeed or RobStride sources.
- **Inference:** my own reasoning, not measured.

---

## 1. Overview

| Step | What was done | Outcome |
|---|---|---|
| Bus bring-up | `scripts/can-up.sh`: 1 Mbit/s, txqueuelen 1000, restart-ms 100 | can0 is ERROR-ACTIVE; no bus errors in any test |
| Loss test | `scripts/can-loss-test.py`: 16,107 type 0 pings at up to about 40% bus load | 0 lost; median round trip 0.60 ms |
| Zero check | `scripts/read-joints.py`: type 17 reads of mechPos, zero_sta, add_offset, VBUS | Stored zeros match the rest pose to within 1.5°. zero_sta = 1 on all 7 motors. No re-zeroing was needed. |
| Small moves | `scripts/move-joints.py`: J1, J4, J5, J6 to 0° (MIT mode) | Works. Holding errors 0.1–0.9°, explained by load and friction. |
| Circle trace | `scripts/trace-circle.py`: 10 cm circle with the gripper tip, two planes | Both planes completed and returned to rest with no aborts. Estimated tip error is 0.5–1 cm (5.1). |

Every motion used RobStride MIT mode (communication type 1) at 100 Hz, Seeed's gains, and the safeguards in section 3. Nothing was written to motor flash: no type 6, 18 or 22 frames were sent.

## 2. Kinematic model and how it was validated

### 2.1 Source

- **Docs:** joint origins, axes, limits and link masses come from Seeed's URDF:
  - `Seeed-Projects/reBotArm_control_py`, file `urdf/RS/urdf/ReBot_Arm_RS.urdf`, fetched 2026-12-19;
  - the numbers are copied into `scripts/b601_kin.py` with attribution;
  - the end-effector frame is `gripper_end`.
- **Docs:** the same repo's `docs/gravity_calibration_rs_2026-07-17.md` (rev. 2) says:
  - the motor / mechPos frame maps to this URDF with identity, so `q_urdf = q_motor`;
  - motor zeros are the URDF zeros, which is the folded rest pose;
  - the URDF gravity model is correct to 5–11% on load-bearing joints (model scale k = 0.948 on J2, 0.952 on J3, 0.885 on J4).
- **Docs (correction):** that document's first pass reported zero offsets of +0.28, +0.40 and +0.30 rad on J2, J3 and J4, plus a cable spring on J2. **Revision 2 retracts these as contact artifacts.** Earlier versions of our notes repeated the retracted numbers; they are now fixed.

### 2.2 Rest pose: all joints at 0

**Docs / Inference:** from forward kinematics of the URDF, in base_link with z up and x pointing where the gripper points:

| Point | Position (m) |
|---|---|
| Shoulder (J2) | (0.020, 0.026, 0.145) |
| Elbow (J3) | (−0.216, 0.026, 0.145). The upper arm lies horizontal, pointing backwards. |
| Wrist pitch (J4) | (0.012, 0.031, 0.218). The forearm folds forward over the upper arm. |
| J5 | (0.099, 0.000, 0.266). Its axis is vertical at rest. |
| Gripper tip (`gripper_end`) | (0.302, 0.000, 0.218). The gripper is level and points forward. |

J2 and J3 have limits of [0, 3.14] rad, so the rest pose sits on their lower hard stops. Gravity pushes both into those stops: 0.99 N·m on J2 and 7.0 N·m on J3 in the model.

**Observed:** the user's photo matches this pose:
- the J5 motor sits on top with a vertical axis;
- the roll motor (J6) is horizontal, pointing forward;
- the gripper is level, in the air, over the PSU;
- the silver links are folded back.

### 2.3 Contact at rest

**Observed:** at rest, the wrist does not hang on J4. Holding J4 at 0° needed 0.05 N·m, while the model says 1.91 N·m. **Inference:** in the folded pose the wrist rests on the arm's own links. Seeed's document notes that "in folded poses links touch each other".

J5 needed 0.77 N·m to hold, about an axis that is vertical at rest, so gravity can't cause it. **Inference:** this is cable stiffness or contact. In the circle runs it dropped to 0.17 N·m once the wrist was clear.

**Consequence:** gravity feed-forward must be about zero at rest and faded in only as the arm lifts off (see 3.2).

### 2.4 Checks the model passed (Observed)

- Three lifts with J2 up to 51.5° and J3 up to 39.6° tracked within 1–2° on every joint, and no abort tripped. A wrong joint sign or axis would have produced errors far larger than the 3° abort threshold.
- **Holding at the circle start:** J3 carried 7.3 N·m with only 0.07–0.13° tracking error. The residual is 0.18–0.34 N·m, which is 2.5–5% of the load. That confirms both the gravity-torque sign and Seeed's 0.95 scale.

## 3. Control design (`scripts/trace-circle.py`)

### 3.1 Path

- The tip moves in a straight line, with cosine easing, from its rest position to the circle's lowest point. That point is 5 cm forward and 5 cm up, at (0.352, 0, 0.268) m. The move takes 5 s.
- It holds for 1 s, traces one circle in 20 s with eased angular speed, holds for 1 s, then returns along the same line in 5 s.
- **IK:**
  - J1–J3 are solved numerically (damped least squares on forward kinematics), with error below 0.001 mm.
  - J4 = J2 − J3 keeps the gripper level.
  - J5 = J6 = 0.
  - The rest pose's small departures from the model (J5 about −1.2°, J1 about +0.5°) blend in and out over the approach and return.
- **Pre-run checks:**
  - joints stay within URDF limits;
  - joint speed stays at or below 0.5 rad/s (the actual peak was 0.19 rad/s);
  - gravity torque stays at or below 50% of the motor rating (the peak was 7.3 of 36 N·m on J3);
  - the tip never drops below its rest height, and the elbow never drops below its rest height.

### 3.2 Control

- **Mode and rate:** MIT on J1–J6 at 100 Hz. Each tick sends 6 commands and collects 6 status replies; a missing reply aborts. That is about 1200 frames/s, roughly 17% bus load. J7 (the gripper) is never used.
- **Gains (Seeed's `rebotarm_rs.yaml`):** kp = [50, 150, 150, 50, 50, 50], kd = [3, 10, 10, 5, 4, 4].
- **Gravity feed-forward:** `tau_ff = k_i · g_i(q_des)`, sent in the type 1 ID torque field.
  - k uses Seeed's measured scales [1, 0.95, 0.95, 0.885, 1, 1].
  - It fades in over the first 10% of the lift's path and out over the last 10% of the return, because at rest the stops and the link contact carry the load.
- **Velocity feed-forward (added after the trials, see 7.1):** v_des = dq_des/dt, a central difference of the planned path, sent in the MIT velocity field and scaled by `--vel-ff` (default 1).
  - **All runs in section 4 used v_des = 0** (`--vel-ff 0` reproduces them).
  - Recovery keeps v_des = 0 on purpose: the kd term then damps all motion, which is the conservative choice.
- **Enable sequence, per joint:**
  1. Send a zero-gain MIT setpoint at the current mechPos.
  2. Enable (type 3).
  3. Check that the motor's reported position matches mechPos within 1°.
  4. After all six are enabled, raise the gains from 0 to full over 1 s while holding in place.
- **Abort triggers:**
  - any fault bit;
  - a type 21 fault report;
  - a missing reply;
  - tracking error over 3°;
  - temperature over 70 °C;
  - leaving run mode;
  - Ctrl-C.
- **Recovery:**
  1. Freeze at the last measured positions, with feed-forward, for 0.5 s.
  2. Glide back to the starting pose over at least 4 s, fading the feed-forward out.
  3. Fade the gains to 0 on the stops.
  4. Disable.

  It never cuts torque in mid-air, because J2 and J3 have no brakes.
- **Observed:** canTimeout = 0 on J1–J6. If the host stopped talking, the motors would keep holding their last command rather than dropping.

## 4. Trials and results (all Observed)

### 4.1 Runs

| Run | Path | Duration | Result |
|---|---|---|---|
| Joint move | J1, J4, J5, J6 to 0° at rest (`move-joints.py`), then release | about 5 s | Held at J1 +0.44°, J4 −0.09°, J5 −0.90°, J6 +0.07°. After release, J5 drooped to −1.29°. |
| Stage 1 | Lift to the circle start, hold 2 s, return | 12 s | Completed. Gravity feed-forward faded over 40% of the path (first version). |
| Front circle | Vertical circle facing the arm, in the y–z plane; J1 ±8.1° | 32 s | Completed and returned to rest |
| Side circle | Vertical circle in the arm's plane, in the x–z plane; J1 fixed | 32 s | Completed and returned to rest |

### 4.2 Worst tracking error per phase (degrees)

For the circle runs, "rest" is the gain ramp and "release" is the gain fade.

| Run / phase | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| Stage 1, whole run (40% fade) | 0.46 | 0.94 | 1.39 | **2.19** | 0.40 | 0.08 |
| Front: approach | 0.46 | 0.91 | 0.68 | 1.90 | 0.43 | 0.07 |
| Front: hold at start | 0.48 | 0.04 | 0.13 | 0.62 | 0.18 | 0.07 |
| **Front: circle** | **1.06** | 0.25 | 0.76 | 1.12 | 0.18 | 0.07 |
| Front: return | 0.48 | 0.85 | 0.74 | 0.76 | 0.31 | 0.04 |
| Side: approach | 0.48 | 0.90 | 0.69 | 1.83 | 0.47 | 0.07 |
| Side: hold at start | 0.48 | 0.07 | 0.07 | 0.62 | 0.20 | 0.07 |
| **Side: circle** | 0.48 | 0.67 | 0.79 | **1.34** | 0.20 | 0.07 |
| Side: return | 0.46 | 0.85 | 0.76 | 0.75 | 0.32 | 0.05 |
| Gain ramp / fade at rest | ≤ 0.05 | ≤ 0.08 | ≤ 0.09 | ≤ 0.06 | ≤ 0.04 | ≤ 0.02 |

### 4.3 Rest pose before and after each run (mechPos, degrees)

| When | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---|---|---|---|---|---|---|
| After power-on (as found) | +1.25 | +0.08 | +0.06 | −0.06 | −1.53 | −1.39 | −0.22 |
| Before stage 1 | +0.51 | +0.30 | +0.06 | −0.10 | −1.29 | +0.10 | |
| Before front circle | +0.47 | +0.36 | +0.02 | +0.03 | −1.21 | +0.09 | |
| Before side circle | +0.51 | +0.40 | +0.01 | +0.06 | −1.17 | +0.08 | |
| After side circle | +0.50 | +0.42 | −0.00 | +0.07 | −1.16 | +0.07 | +0.23 |

The full readings are in `calibration/joint-readings.jsonl`.

### 4.4 Bus

- Every control tick got all six replies within 12 ms.
- can0 counters after all runs: rx errors 0, dropped 0, tx errors 0.
- The state stayed ERROR-ACTIVE throughout.

## 5. Analysis

### 5.1 Tip accuracy (Inference: estimated from joint errors, not measured at the tip)

The worst joint errors on the circle were mapped through the Jacobian at points along the circle:

| Plane | All worst errors aligned (upper bound) | Root-sum-square (more realistic) |
|---|---|---|
| Front | ≤ 21.5 mm | about 11 mm |
| Side | ≤ 23.1 mm | about 12 mm |

The worst per-joint errors happen at different moments, so the real deviation is probably at or below the root-sum-square figure. **So the circle was roughly 10 cm, with errors of about 1 cm.**

This has not been verified at the tip. A pen on paper, or video against a grid, would measure it.

**Simulation (added later, see 7.1):** the simulated arm reproduces the measured joint errors to within about 30%. It puts the actual tip error on these circles at 4–5 mm (max), lower than the estimate above: the worst joint errors don't coincide, and they partly cancel at the tip. Both figures are estimates; only a tip measurement settles it.

### 5.2 Error sources, largest first

1. **Velocity lag from sending v_des = 0.**
   - The MIT law is `tau = kp(p_des − p) + kd(v_des − v) + tau_ff`. With v_des = 0, the kd term brakes every motion, so the joint lags by about `kd·v/kp`.
   - At the circle's peak joint speeds this predicts:
     - front: J1 0.24°, J3 0.37°, J4 0.44°;
     - side: J2 0.48°, J3 0.38°, J4 0.69°.
   - That is roughly a third to a half of the circle-phase error.
   - **Fix:** send the trajectory's derivative as v_des. This is cheap and should help most.
2. **Coulomb friction / stiction, mostly J1 and J4.**
   - In every hold, J1 stayed at its rest offset (about +0.48° against a target of 0°). The 0.42 N·m kp × error never overcame J1's static friction. So **J1 has a deadband of about 0.5° at kp 50.**
   - The J4 residual of 0.54 N·m while holding matches Seeed's J4 Coulomb friction (0.30 N·m) plus the gravity-model uncertainty on J4 (k = 0.885 had the widest scatter).
   - Front-circle J1 error of 1.06° is about 0.5° stiction + 0.24° lag + the reversal at the circle's sides.
   - **Fix:** a friction feed-forward term (sign of v_des × Coulomb level), a small integral term, or a higher J1 kp. Seeed's Digital Twin uses kp 80 on J1.
3. **Contact release during the lift (J4 transient).**
   - J4's worst error, 1.8–2.2°, happens early in the approach. The wrist leaves its link-on-link support while the gravity feed-forward is still fading in. The peak, 2.19°, equals J4's full no-compensation sag (1.91 N·m / 50).
   - Tying the fade to path progress (10% of the path rather than 40% of the time) cut it only to 1.83–1.90°.
   - **Fix:** fade in J4's feed-forward per joint as J4 itself moves, raise J4 kp during the lift, or lift J4 slightly first.
4. **Gravity-model residual.** It is small: J2/J3 at 2.5–5% of load (0.1° on J3) once friction is excluded. No further model work is needed for this kind of motion.
5. **J5 load.** 0.77 N·m at rest, 0.17 N·m in the air. **Inference:** cable or contact, not gravity. It is minor.

### 5.3 Gravity compensation effect

Without feed-forward, the circle start pose would sag about 2.8° on J3 (7.3 N·m / 150) and 2.2° on J4. That is roughly 15–20 mm at the tip.

With feed-forward the holding errors were 0.07–0.13° on J3 and 0.62° on J4, where friction dominates. Gravity compensation removed most of the load-induced error, and it is what makes the 1 cm result possible with Seeed's moderate gains.

### 5.4 Repeatability of the rest pose

- Across four lift-and-land cycles, J3, J4 and J6 return to within 0.1°.
- J2 crept by +0.12° (0.30° → 0.42°). **Inference:** the arm seats slightly differently on its stop each time. It is harmless at this size.
- J5 relaxes towards −1.16° and J1 stays near +0.5° (friction).
- The rest pose is a good, repeatable reference for J2, J3 and J4, within about 0.1–0.2°.

### 5.5 Bus and timing

- About 1200 frames/s for 30 s per run, with no errors and no missed replies.
- That is consistent with the 0% loss in the ping test.
- There is headroom for 200–500 Hz control on 6 joints. At 500 Hz with command plus reply per joint, the bus would be about 85% loaded (Inference), so 200–250 Hz is the practical ceiling.

## 6. Lessons and gotchas

- Seeed's URDF needs no sign flips or offsets for this arm. The Isaac Sim URDF uses `q_urdf = −q_motor` (Docs) and must not be mixed up with it.
- At rest the arm sits on stops and on link-on-link contact. **Don't apply model gravity torques at rest**, and don't fit or tune anything there.
- Never cut torque on J2 or J3 in the air. All abort paths freeze, return and then release.
- Velocity readback (0x701B mechVel) is unreliable on this firmware (Docs: Seeed calibration notes). Use mechPos and type 2 position.
- J1 static friction is about 0.4–0.5 N·m. Small J1 corrections under 0.5° don't happen at kp 50.
- canTimeout is 0. A crashed host leaves the arm holding its last command, which is good for safety. But the arm then stays energised until someone disables it or cuts power.

## 7. Next steps

1. ~~Add **velocity feed-forward**~~: done in `trace-circle.py` (`--vel-ff`), **not yet run on the arm**. See 7.1.
2. Add a **friction feed-forward** for J1 and J4, or a small bounded integral term.
3. Fade in J4's gravity feed-forward per joint, to remove the lift-off transient.
4. **Measure the real tip path**, with a pen on paper or a camera, to replace the Jacobian estimate.
5. Optionally, raise the control rate to 200 Hz, after measuring bus load.
6. Move the shared CAN, MIT and gravity code into one module (`scripts/` currently duplicates the protocol helpers), or into the planned Rust driver.

### 7.1 Velocity feed-forward: offline verification (Simulation, not Observed)

The arm was powered off, so the change was checked against a simulated arm. The harness (`scripts/sim-trace-circle.py`; it sends nothing on the bus and takes about 30 s) runs the script's real `run()` and `recover()` against a fake bus:
- the fake bus decodes the exact MIT bytes sent, with motor-side scaling;
- it integrates `tau = kp(p_des − p) + kd(v_des − v) + t_ff − gravity − Coulomb` per joint;
- it replies with type 2 status frames.

The simulated plant:
- **Inertias:** guessed. They barely matter at these speeds.
- **Coulomb friction:** J1 0.42 N·m (the measured deadband), 0.1–0.3 N·m on the others.
- **Contacts:** J2/J3 hard stops at 0, and the wrist resting on the links while folded.
- **Gravity:** the URDF model × Seeed's k.

**Checks**
- **Encoding:** each motor's decoded v_des equals the planned velocity to within 1 LSB (0.0015 rad/s), with the correct sign. It is exactly 0 before and after the trajectory.
- **Abort path:** an obstacle blocking J3 mid-circle tripped the 3° abort. The script froze, glided back over 6 s, faded torque and disabled all six motors.

**Worst joint error on the circle (degrees)**

| Plane | Source | J1 | J2 | J3 | J4 |
|---|---|---|---|---|---|
| Front | Measured, v_des = 0 | 1.06 | 0.25 | 0.76 | 1.12 |
| Front | Simulated, v_des = 0 | 0.75 | 0.21 | 0.52 | 0.81 |
| Front | Simulated, with feed-forward | 0.51 | 0.14 | 0.15 | 0.38 |
| Side | Measured, v_des = 0 | 0.48 | 0.67 | 0.79 | 1.34 |
| Side | Simulated, v_des = 0 | 0.48 | 0.66 | 0.53 | 1.08 |
| Side | Simulated, with feed-forward | 0.48 | 0.16 | 0.15 | 0.39 |

**Other predictions**
- **Lift (approach):** J2 error 0.90° → 0.48°. J4 1.78° → 1.46°: the lift-off transient (5.2, item 3) is a separate effect and remains.
- **Return:** J2 0.90° → 0.26°.
- **Simulated tip error on the circle, max (rms):**
  - front: 4.7 mm (3.9) → 3.8 mm (3.2);
  - side: 5.3 mm (4.4) → 3.9 mm (3.4).
- **What remains:** mostly J1 stuck about 0.5° off target by static friction, about 3 mm at the tip. That is next step 2.

**To verify on the arm:** run the same plane with `--vel-ff 0` and `--vel-ff 1`, and compare the per-phase tables.

## 8. Reproducing

```bash
./scripts/can-up.sh                                    # after any replug or reboot
python3 scripts/read-joints.py --label "before"        # confirm rest pose (all joints within about 2 deg)
python3 scripts/trace-circle.py --plane front --dry-run --preview previews/circle-front.png
python3 scripts/trace-circle.py --plane front --to-start-only   # 12 s sanity lift
python3 scripts/trace-circle.py --plane front          # or --plane side
```

- **Options:** `--diameter`, `--rise`, `--forward`, `--circle-s`, `--move-s`, `--max-err-deg`, `--vel-ff` (0–1; 0 = the original runs).
- **Prerequisites:**
  - base clamped;
  - 1 m clear;
  - an operator at the 48 V switch. It is the only hard e-stop, and cutting power lets J2/J3 fall back onto their stops.
- **Files:**
  - `scripts/b601_kin.py`: model, forward kinematics, gravity, IK;
  - `scripts/trace-circle.py`: planner, previews, controller;
  - `previews/`: rendered plans;
  - `calibration/joint-readings.jsonl`: all joint snapshots.
