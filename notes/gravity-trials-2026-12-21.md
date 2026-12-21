# Supervised gravity tests on Bragg, December 21, 2026

The physical B601-RS held its unloaded stock gripper in free space while the controller computed gravity torque from measured joint angles. It then held the same target with half position stiffness and full damping for two seconds. The largest shift from the preceding full-stiffness mean during the transfer and restoration was 0.154° on J5. The test exercised a fixed target with no human contact. A later [SSH trial](#ssh-guide-on-and-guide-off) exercised a short zero-stiffness interval. The camera-driven interface, capture after a push and return after deliberate repositioning remain untested on hardware.

## Conditions and method

The base was secured, the gripper empty and closed, and an operator supervised each lift at the cutoff. J7 stayed disabled. A temporary test harness on Bragg called the checked `short_lift` path from `scripts/hand-guide.py` and the measured-angle `control_tick` from `scripts/follow-hand.py`. It did not run the interactive guide or request a camera target. The harness checked an idle bus, MIT configuration, zero filtered current, folded angles, a checked end pose and disabled replies before enabling J1–J6. Both a diagonal plant and a coupled rigid-body simulation exercised the planned motion before each hardware trial.

Each run used 100 Hz control with zero desired velocity, a one-second gain ramp at rest, five seconds moving to the level reference 50 mm forward and 50 mm above nominal folded height, and a two-second hold. Gravity feed-forward scaled in near lift-off. Each run ended with the checked five-second descent, fading support near the stops and fading gains to zero over a second. The host checked each disable reply, queried status at zero gain after 250 ms and independently read the filtered current registers. All six active drives reported disabled. All seven motors reported zero filtered current. CAN error and drop counters stayed unchanged.

| Run | Controller | Active batches | Longest batch | Peak absolute tracking error | Result |
|---|---|---:|---:|---:|---|
| 1 | 5e66664 | 1,402 | 3.1454 ms | J4, 1.947° | Full-stiffness lift, hold and return |
| 2 | 5e66664 | 1,902 | 3.2480 ms | J4, 1.869° | Stationary check prevented gain reduction. Held full stiffness and returned |
| 3 | 27c6c73 | 1,902 | 3.2545 ms | J4, 1.897° | Half-stiffness transfer, hold, restoration and return |

Run 1 checked the feed-forward vector on all 1,200 lift, hold and descent ticks. Each matched the gravity calculation at the preceding measured pose before CAN quantization. The maximum difference from evaluating gravity at the target instead was 0.0383 N·m on J2. At the elbow, the last second of the hold averaged 6.9405 N·m of feed-forward torque and 7.0384 N·m of reported torque. This establishes the feedback path at this pose. It cannot quantify improvement against a controller with gravity compensation disabled.

Run 2 kept full gains through the extra five seconds because the raw velocity gate never confirmed stationarity at the decision point. During the preceding second every encoder spanned just 0.022°. With drives disabled, status velocities reached 0.275 rad/s on J1. A second 400-frame stationary check accepted 300 of 300 overlapping windows with the [updated criteria](hand-guiding.md) and zero with the original check. These windows share samples.

## Run 3 results

The initial nominal J1–J6 target was (0.00003°, 33.31078°, 13.97211°, 19.33867°, 0°, 0°). Let b be the bounded stationary holding torque computed by `support_bias`. During the transfer the controller held this target fixed, set Kp to (1 − f) times its original value, kept Kd constant, and added f × b to the measured-angle gravity vector. The fraction f rose from zero to 0.5 along a one-second half-cosine, stayed at 0.5 for two seconds, then returned to zero over one second. Full stiffness was held for another second before descent. The calculated b in J1–J6 order was (0, +0.02004, −0.13979, +0.21968, 0, 0) N·m.

Values below are signed encoder errors in degrees relative to the unchanged target, averaged over the last second of each hold. The final column is the largest absolute displacement from the initial measured mean over the entire five-second transfer sequence, including restoration.

| Joint | Full | Half | Restored | Peak change |
|---|---:|---:|---:|---:|
| J1 | +0.55128 | +0.56512 | +0.55194 | 0.02000 |
| J2 | −0.02032 | −0.01262 | −0.01372 | 0.02110 |
| J3 | +0.05346 | +0.06687 | +0.06357 | 0.01538 |
| J4 | −0.38162 | −0.35723 | −0.35350 | 0.04988 |
| J5 | +0.19798 | +0.34410 | +0.29884 | 0.15359 |
| J6 | +0.04065 | +0.04373 | +0.03713 | 0.02527 |

Individual position codes are about 0.022° apart. Extra digits retain the averages for comparisons. J5 shifted by +0.146° between the first two means and remained +0.101° above its original mean after restoration. It receives no local holding bias. The recorded motor data cannot distinguish friction, cable load or other causes. J2–J4 shifted by at most 0.050° during the transfer. No independent instrument measured gripper position or contact force.

The test harness and per-tick records were transient. This note preserves the measured summaries and trajectory definition. The [guide demo](hand-guiding.md) requires a local hold-to-guide control and independent support for physical operation. The operator account on Bragg could not read the built-in keyboard event device at test time. No device permissions were changed.

## SSH guide on and guide off

Revision [1c78819](https://github.com/pedapudi/b601-rs-utils/commit/1c7881907b762a46a1e686897b1c489d4b0e52ba) ran on the workstation and Bragg with the stock closed empty gripper. A supervisor at the physical cutoff kept the workspace clear throughout. The workstation sent each command through the [SSH client](hand-guiding.md#control-over-ssh) only after the corresponding state appeared. This trial used the hands-off return-on-loss policy.

1. `lift` completed the checked 50 mm up and forward lift, then the controller confirmed a steady ready pose.
2. `guide on` faded position stiffness to zero over one second while retaining motor damping, gravity torque from measured angles and bounded support bias.
3. The workstation requested `guide off` after observing the guiding state. The worker recorded 45 zero-stiffness control ticks, approximately 0.45 s at 100 Hz. The peak recorded encoder change from just before the fade was 0.2417° during the guide interval. The largest visible shift was J5. The state transition samples below are individual frames, not hold averages.
4. `guide off` captured the measured pose and restored stiffness. The operator client then explicitly requested `return` after the stationary hold. Bragg checked the rejoin, descended, faded gains, verified folded stability and confirmed J1–J6 disabled. J7 received no motion command. The worker and a separate read-only query both found zero filtered current on all seven motors. The interface reported no errors or drops.

| State | J1 ° | J2 ° | J3 ° | J4 ° | J5 ° | J6 ° |
|---|---:|---:|---:|---:|---:|---:|
| Ready | 0.5493 | 33.3116 | 14.0190 | 18.9850 | 0.1978 | 0.0439 |
| Guiding | 0.5713 | 33.3116 | 14.0410 | 19.0069 | 0.4175 | 0.0439 |
| Capturing | 0.5713 | 33.2896 | 14.0410 | 19.0069 | 0.4395 | 0.0439 |
| Holding | 0.5713 | 33.2896 | 14.0190 | 19.0069 | 0.4614 | 0.0439 |

**Disconnect tests used an actual SSH connection to Bragg and a simulated arm.** Ending the operator session while guiding with `--return-on-loss` caused Bragg to capture locally, check the path, return and confirm simulated disable. With the hold policy (the default at that revision, now selected with `--hold-on-loss`) a second disconnected session held its captured position. A new client reattached with `--attach` and requested return successfully. A separate protocol test checked a silent heartbeat timeout. The physical session stayed connected. These results do not qualify automatic return around people, hand contact, loaded tools or the arm's response to a power or CAN failure.
