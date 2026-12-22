# Stock fingers and a tapered marker

The experiment isolates J7 while J1–J6 rest folded and disabled. It cannot move the arm to paper, detect nib pressure or prove the barrel stayed put. The empty-gripper hand guide does not accommodate a marker.

## Offline checks

Run from this repository. Each CSV must be a new file.

```bash
python3 -B scripts/marker-grip.py --record trial.csv
python3 -B scripts/marker-grip.py --empty-close --record empty.csv
python3 -B scripts/marker-grip.py --adaptive --empty-record empty.csv --sim-contact 0.85 --record adaptive.csv
python3 -B scripts/marker-grip.py --adaptive --sim-contact 0
python3 -B scripts/marker-grip.py --sim-breakaway 0.100 --record stuck.csv
python3 -B -m unittest discover -s tests -p test_marker_grip.py
```

The first example uses an idealized hard contact halfway through the simulated contact interval, no dry friction and an illustrative viscous shaft. It tests the close, dwell, release and shutdown sequence. The missing-object and stuck examples intentionally fail with exit status 2. A 0.040 N·m example command cannot overcome 0.100 N·m static friction. The latter value comes from a [different gripper's bench summary](https://github.com/Seeed-Projects/reBot-Isaacsim/blob/399a0293198baff67188acf9f67762198b27e4c5/usd/RS-rebot-dev-arm/evidence/breakaway.json). Neither value qualifies a motor command for the installed fingers.

## Adaptive grip without a diameter measurement

Use `--adaptive` for a wrapped or tapered barrel. The simulator can generate an empty reference internally. The simulated obstacle angle goes only to the plant. The detector gets encoder position and reported motor torque. No marker angle or diameter goes into the search. In fixed mode the original `--contact-min` and `--contact-max` still apply.

An `--empty-close` cycle approaches the guarded travel floor without an object, then releases and checks reset. For physical adaptive operation supply a separate `--empty-record` for each matching hardware reference. At least two independent cycles are needed to compare variation. Reproduce the starting pose, fixture, drive, temperature and approach direction. Keep the entire search clear of mechanical stops. The software checks the source, run IDs, motion settings, feedback timing, torque headroom and completed return. The operator must check the actual setup.

The detector takes the largest signed closing effort across all empty closes, including breakaway. It requires free movement before the load rises. When measured closing effort exceeds that envelope by `--torque-margin` (N·m), it freezes the target and commanded torque. The shaft must settle within one encoder count over at least three command periods and the time free motion would span four counts. The wrap can settle within `--hold-drift` (rad). The hold ends on excessive drift or if the excess drops below half the margin. No confirmed contact, a saturated approach or a feedback fault ends the attempt with a disable request. A failed attempt may leave the jaws closed.

Choose the torque margin above actual free-motion variation and the drift bound from permissible travel on the supported fixture. The minimum encoder and torque counts reject quantization ambiguity. They do not qualify the settings. No simulated threshold carries into hardware mode. A free-stroke jam can look like a marker, and the same motor effort can produce different jaw forces. Verify placement and load transfer independently. No result enables a drawing or measures nib load.

With `--record`, the controller prints a unique `run_id` before asking for confirmation. Use that ID for any independent fixture and camera recorder. Each CSV row includes the ID and a `source` of `simulation` or `hardware`. The command issue time (`monotonic_s`) and feedback receipt time (`reply_monotonic_s`) are seconds on the controller's monotonic clock. The motor can sample within this interval. Requested torque precedes quantization toward zero.

Rows remain in memory until after the disable attempt to avoid disk waits during motion. A completed cycle ends in a single `disabled` row with zero request, reset mode 0 and a measured position inside the release tolerance. A fault can leave a partial file even if cleanup sent a reset. A final `fade` row alone cannot confirm disable. Check the terminal result and the independent stop. Neither the CSV nor a reset reply establishes that the marker carried a load.

## Physical prerequisites

The parameter-only inspection is `python3 -B scripts/marker-grip.py --inspect` on the CAN host. Use only one CAN client. A zero filtered current and MIT run mode cannot confirm a disabled drive. Keep the arm supported, verify all drives disabled independently, and use a captive fixture that will catch the object on release or power loss. Keep hands clear and have the operator at the independent cutoff.

The controller sends bounded torque with both motor gains zero. After host failure it cannot issue a stop. The [RS00 manual, CAN communication failure protection](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS00/RS00User%20Manual251112.pdf#page=13) describes reset after missed commands. Zero disables this protection. This utility refuses powered operation when J7's timeout is off, no longer than the 10 ms command period, or longer than the verified fixture loss budget. The grip cycle never changes drive parameters. Independently qualify that J7 actually resets under lost commands with the installed firmware, bus traffic and a supported test fixture. Keep J1–J6 settings unchanged.

An explicit `python3 -B scripts/marker-grip.py --check-timeout` is the separate attended, powered, empty-jaw test. It requires a supported arm at rest, clear jaw travel and cutoff supervision. It reads the parked state, expects reset feedback at zero effort, sets the live J7 watchdog to 600 counts (30 ms, three 100 Hz command periods) only if off, and checks the readback. An existing different setting blocks the test. It never saves to flash. Recheck after power loss.

With zero gains and zero requested torque it briefly enables J7, verifies run mode, pauses commands and probes for reset before explicitly disabling. It records an upper bound on when reset was observed, including both transactions. A successful observation within four command periods does not establish exact expiry time, loaded stopping travel or operation amid other bus traffic. Keep the bus exclusive. See the [watchdog definition](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS00/RS00User%20Manual251112.pdf#page=13) and [live register table](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS00/RS00User%20Manual251112.pdf#page=25).

If a probe still shows running, use the separate attended `--observe-timeout` diagnostic on empty jaws. It has the same volatile setup, then requests [periodic J7 status](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS00/RS00User%20Manual251112.pdf#page=22) and sends nothing until a reset report, an error or the observation deadline. This allows up to 400 ms at zero requested effort to distinguish a late reset from no observed reset. The 40 ms acceptance deadline remains unchanged. Stop and reporting-off both return type 2. The observer checks the stop reply before requesting reporting-off. A report timestamp includes sampling and transport delay.

Before any actual grip cycle, the attended controller also checks expiry at zero effort without writing the watchdog. The observed upper bound must fit the fixture loss budget. A correct register value alone cannot allow motion.

**Installed drive result, December 21, 2026.** The zero-effort test on revision `bf698b4` saw 600 counts at `0x7028`. All 40 periodic status reports during the pause carried mode 2. In a follow-up comparison, a second SocketCAN listener saw reset mode 0.722 ms after the explicit stop. The old observer sent stop and reporting-off together and discarded their replies before checking a redundant stop. The ambiguity is now removed. An [independent test of firmware 0.0.3.22](https://dreamingofrobots.com/robstride-rs00#control-lessons) observed output loss while the motor continued to report running. Our measurements cannot establish whether the output stage had switched off during the pause.

**Controller loss.** During a grip cycle a separate process owns the J7 command stream. Two command periods (20 ms) without a fresh request trigger a stop and end that session. This leaves one more period to receive a reply before the nominal 30 ms drive timeout. The worker also stops on controller exit and stale commands. A stopped session rejects new commands. The host and CAN interface must remain functional.

The attended `--test-controller-loss` check uses the same physical setup as the timeout checks. It limits commanded torque to zero, briefly enables J7 and pauses the producer. In one supervised test, reset mode arrived 22.55 ms after the last producer request. The worker issued the stop. This does not test a disconnected cable or prove autonomous torque removal. Keep the separate drive timeout prerequisite for loaded operation.

The timeout diagnostics log host milliseconds, direction, CAN ID and payload after the stop attempt, excluding parameter reads. A missing acknowledgment triggers a separate stop check after an index-matched current read. The current reading separates transactions. Only a checked reset-mode reply establishes the later stop, and the original test still fails.

Use `--help` for input units. Hardware mode requires the following measured inputs in addition to an attended terminal confirmation.

| Inputs | Measurement needed |
|---|---|
| `--opened`, `--release-tol` | Staged, unloaded shaft angle and tolerance that guarantee clearance at the catch. |
| `--close` | Lowest permissible angle of the guarded search, clear of obstructions and end stops. |
| `--contact-min`, `--contact-max` | Fixed mode only. Acceptable loaded position interval at a given grip height. |
| `--torque-margin`, `--hold-drift`, `--empty-record` | Adaptive mode only. Calibrated torque separation, allowed shaft drift and matching free-travel logs. |
| `--effort`, `--yield-rad`, `--trip-effort` | Calibrated shaft torque cap, angular error at that cap, and measured over-torque trip. Use an instrumented compliant surrogate to characterize loading and release. |
| `--speed`, `--trip-speed` | Reference speed and measured shaft speed trip, including feedback resolution and breakaway. |
| `--max-loss-ms` | Longest drive timeout the supported fixture tolerates, including travel under the last torque command. |

The software ceiling of 0.14 N·m is 1% of the drive command range. The 0.2 rad/s reference ceiling corresponds to approximately 3 mm/s nominal gap change. These limit the scope of the experiment. They are not force or speed guarantees. Record the closing direction. Friction, pad compression and lost motion make the angle at contact ambiguous.

## Testing retention

Measure two visible barrel marks relative to rigid references on one jaw in a fixed side view. First verify the camera scale with a known displacement while the apparatus is unpowered. Then, for a future supervised grip, hold the marker supported through closure and the baseline. Use a fixture to transfer a known load and restore support before release. Document angle, load, dwell, axial slip, tilt, regrip variation and barrel damage. A supported marker can sit inside the loaded angle window without being gripped. The release and capture fixture must handle that outcome.
