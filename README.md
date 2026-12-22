# B601-RS utilities

This checkout contains joint diagnostics, a circle planner, webcam hand following and offline simulators for the B601-RS.

## Start offline

Run these from `~/git/b601-rs-utils` with Python 3.10 or newer on Linux. The commands use the standard library. One browser test also uses Node.js when available.

```bash
python3 -B -m unittest discover -s tests -v
python3 -B scripts/hand-guide.py
python3 -B scripts/marker-grip.py
python3 -B scripts/sim-follow-hand.py
python3 -B scripts/sim-trace-circle.py
python3 -B scripts/trace-circle.py --plane front --dry-run
python3 -B scripts/move-joints.py release --dry-run 1 4
```

The hand and circle harnesses use simulated joints. The 3D preview disables geometry contacts. These tests measure controller behavior, leaving physical clearance, contact force, tool accuracy and stop performance unverified.

## Two gravity demos

[Webcam following](notes/hand-following.md) uses the latest measured arm angles to compute gravity torque while the position controller tracks the gesture target. [Hand guiding](notes/hand-guiding.md) retains the J5 wrist yaw target while the other five arm joints soften under gravity compensation and damping. Physical guiding requires independent support and a supervisor at the cutoff. SSH defaults to a hands-off trial with checked return to rest on link loss. Keep the path clear throughout. Use `--hold-on-loss` when automatic return would be unsafe. The previous six-axis fade completed [supervised hands-off trials through zero stiffness, capture and return](notes/gravity-trials-2026-12-21.md#ssh-guide-on-and-guide-off). Physical hand contact remains untested.

## Which commands can reach the arm?

| Script | CAN behavior |
|---|---|
| `follow-hand.py` and `sim-follow-hand-3d.py` | Simulate by default. Physical control requires `--allow-hardware`. A non-browser run of `follow-hand.py` with that flag starts motion after its startup checks. |
| `hand-guide.py` | Simulates by default. Physical operation requires `--hardware` and either a local input device or the [SSH controller](notes/hand-guiding.md#control-over-ssh). Read the operating limits before lifting. |
| `marker-grip.py` | Simulates a supported J7 grip cycle by default. `--inspect` only reads parameters. The attended `--check-timeout` and `--observe-timeout` diagnostics can set the live watchdog and briefly enable J7 at zero requested torque. `--test-controller-loss` enables empty J7 at zero effort to check the separate worker's stop. See the [commissioning procedure](notes/marker-grip.md) before any powered use, including `--hardware`. |
| `trace-circle.py` | Commands six motors unless given `--dry-run`. |
| `move-joints.py` | Both move and release use CAN unless given `--dry-run`. They accept J1 and J4–J7. A successful move leaves those joints enabled and holding. |
| `read-joints.py` | Sends parameter requests and appends a joint snapshot to the calibration log. |
| `can-loss-test.py` | Sends discovery pings. The burst test can generate substantial bus traffic. |

Run one CAN client at a time. Discovery replies share a format with reset announcements. Interleaved command sources can also make a status reply ambiguous.

For [SSH hand guiding](notes/hand-guiding.md#control-over-ssh), run the same command to start or reconnect. Use `python3 scripts/hand-guide.py --ssh-control bragg.lan` for simulation. Add `--hardware` for the physical arm. A fresh physical session reads positions and currents before accepting commands. An existing controller retains its original disconnect policy. Use `status` to refresh and `quit` to end a pre-lift inspection.

## Bragg and renamed checkouts

Both hosts use `~/git/b601-rs-utils`. Use [the camera and preview guide](notes/hand-following.md) for dependency setup, SSH forwarding and hardware controls.

If the checkout moved, an older `.venv` can contain absolute paths to the previous directory. With the updated setup script installed, run `./setup.sh --rebuild-venv` from the new checkout in a fresh shell. Setup preserves the old environment in a unique `.venv-backup.*/.venv` directory and creates a relocatable replacement. It installs the declared dependencies, so keep the backup if you added other packages.

## What a fault means

J2 and J3 are unbraked. During a normal return, the circle and hand controllers check feedback through the gain fade. They require a reset-mode reply from each motor before reporting a confirmed release.

**A fault can leave the arm energized.** On loss of usable feedback the controllers stop sending trajectory commands. The browser blocks further arming for that session. A missing reply leaves drive state unknown. Closing a socket or quitting the program provides no proof of a physical stop. See the [recorded motion trials](notes/motion-trials-2026-12-19.md) for the measured timeout settings.

Before using this revision for motion, verify the status destination byte and timing against a trace from the actual installation. The controller expects `0xFD` and a complete exchange within one 10 ms tick. Earlier trials checked replies within 12 ms and left the low byte unverified. The [protocol notes](notes/robstride-protocol.md#124-reply-matching) explain what can be correlated.
