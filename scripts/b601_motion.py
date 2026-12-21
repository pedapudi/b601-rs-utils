"""Feedback checks and recovery for B601-RS controllers with unbraked J2/J3."""
import math

from b601_can import Abort, DT, FeedbackFault, RATE


def record_status(bus, statuses, q, max_err, *, returning=False, measured_at=None):
    """Keep one complete measured pose, including the tick that tripped tracking.

    When supplied, measured_at is the monotonic start time of the feedback request.
    """
    bus.last_pos_at = None
    if set(statuses) != set(bus.active_ids):
        raise FeedbackFault("incomplete motor status")
    for m, s in statuses.items():
        if not math.isfinite(s["pos"]) or not math.isfinite(s["temp"]):
            raise FeedbackFault(f"J{m} non-finite feedback")
        if s["temp"] > 70.0:
            raise FeedbackFault(f"J{m} temperature {s['temp']:.0f} C")
        if s["mode"] != 2:
            raise FeedbackFault(f"J{m} left run mode (mode {s['mode']})")
    bus.last_pos = {m: s["pos"] for m, s in statuses.items()}
    bus.last_pos_at = measured_at
    for m, pos in bus.last_pos.items():
        # The gripper may be holding an object. Its position can differ from demand.
        if m <= 6 and abs(pos - q[m - 1]) > max_err:
            error = FeedbackFault if returning else Abort
            raise error(f"J{m} tracking error {math.degrees(pos - q[m - 1]):+.2f} deg")


def disable_confirmed(bus):
    """Call only at rest. Retain unresolved joints even when other replies succeed."""
    failures = []
    for m in reversed(list(bus.enabled)):
        try:
            mode = bus.disable(m)
            if mode == 0:
                bus.enabled.remove(m)
            else:
                failures.append(f"J{m} " + ("no reply" if mode is None else f"mode {mode}"))
        except (Abort, OSError) as exc:
            failures.append(f"J{m} {exc}")
    if failures:
        raise FeedbackFault("disable unconfirmed: " + ", ".join(failures))


def recover_motion(bus, target, reason, max_err, feed_forward, clock):
    """Return only with usable feedback. Losing a reply is never proof of a stop."""
    print(f"\nABORT: {reason}")
    if not bus.enabled:
        return
    try:
        if isinstance(reason, (FeedbackFault, OSError)):
            raise reason
        if set(bus.enabled) != set(bus.active_ids) or not bus.last_pos:
            raise FeedbackFault("no complete measured pose")
        q_now = [bus.last_pos[m] for m in bus.active_ids]
        t = clock.monotonic()

        def tick(q, gain, ff):
            nonlocal t
            measured_at = clock.monotonic()
            statuses = bus.mit_all(q, gain, feed_forward(q, ff))
            record_status(bus, statuses, q, max_err, returning=True, measured_at=measured_at)
            t += DT
            now = clock.monotonic()
            t = max(t, now)
            clock.sleep(t - now)

        print("  freezing at " + ", ".join(f"J{i + 1} {math.degrees(v):+.1f}" for i, v in enumerate(q_now)))
        for _ in range(int(0.5 * RATE)):
            tick(q_now, 1.0, 1.0)
        dist = max(abs(q_now[i] - target[i]) for i in range(6))
        n = math.ceil(max(4.0, dist / 0.15) * RATE)
        print(f"  returning to rest over {n / RATE:.1f} s")
        for k in range(1, n + 1):
            s = (1 - math.cos(math.pi * k / n)) / 2
            q = [a + (b - a) * s for a, b in zip(q_now, target)]
            tick(q, 1.0, 1.0 - s)
        for k in range(int(RATE), -1, -1):
            tick(target, k / RATE, 0.0)
        disable_confirmed(bus)
        print("  confirmed disabled at rest")
    except (Abort, OSError) as exc:
        joints = ", ".join(f"J{m}" for m in bus.enabled)
        raise FeedbackFault(
            f"{exc}. Motor state unknown for {joints}. Torque may persist. "
            "No further commands. Operator intervention required."
        ) from exc
