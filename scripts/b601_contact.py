"""J7 contact evidence from a torque-limited close. No transport or force conversion."""

import csv
import math
from itertools import groupby

from b601_can import DT, LIM, FeedbackFault

POS_LSB = LIM[6]["p"] / 32767
TAU_LSB = LIM[6]["t"] / 32767
SETTINGS = ("opened", "close", "speed", "effort", "yield_rad", "release_tol",
            "trip_speed", "trip_effort")


def empty_peak(samples, a):
    """Conservative envelope including start-up friction, over the entire search."""
    closing = [r for r in samples if r[1] == "close"]
    if not closing or closing[0][2] < a.opened - a.yield_rad:
        raise ValueError("incomplete empty approach")
    if abs(closing[-1][2] - a.close) > POS_LSB or abs(closing[-1][4] - a.close) > a.yield_rad:
        raise ValueError("empty close never reached the end of the search")
    prev = None
    for t, _, target, request, q, tau, mode, temp, reply in closing:
        if (not all(math.isfinite(v) for v in (t, target, request, q, tau, temp, reply))
                or not 0 <= reply - t <= DT or mode != 2 or temp > 70
                or not a.close - POS_LSB <= q <= a.opened + a.release_tol
                or abs(request) >= a.effort or abs(tau) >= a.effort
                or abs(q - target) > a.yield_rad + POS_LSB):
            raise ValueError("empty motion invalid or effort saturated")
        if prev is not None and (not 0 < t - prev[0] < 4 * DT or t < prev[1] or target > prev[2]
                                 or abs(q - prev[3]) > a.trip_speed * (t - prev[0]) + POS_LSB):
            raise ValueError("empty motion timing or travel invalid")
        prev = t, reply, target, q
    peak = max(-r[5] for r in closing)
    if peak < TAU_LSB:
        raise ValueError("no measurable empty closing effort")
    return peak


def load_empty(paths, a, source):
    """Load separate, completed free-travel logs with matching search settings."""
    ids = set()
    peaks = []
    for path in paths:
        with open(path, newline="") as stream:
            rows = list(csv.DictReader(stream, strict=True))
        phases = [name for name, _ in groupby(rows, key=lambda r: r["phase"])]
        if phases != ["close", "release", "settle", "fade", "disabled"]:
            raise ValueError("need a completed empty-close record")
        key = rows[0]["run_id"]
        if not key or key in ids:
            raise ValueError("empty runs must be distinct")
        ids.add(key)
        for row in rows:
            if (row["source"] != source or row["grip_mode"] != "empty" or row["run_id"] != key
                    or any(float(row["setup_" + field]) != getattr(a, field) for field in SETTINGS)):
                raise ValueError("empty record source or setup mismatch")
        if (len([r for r in rows if r["phase"] == "disabled"]) != 1 or rows[-1]["drive_mode"] != "0"
                or not abs(float(rows[-1]["measured_rad"]) - a.opened) <= a.release_tol
                or float(rows[-1]["requested_Nm"]) != 0):
            raise ValueError("empty close lacks confirmed release")
        samples = [(float(r["monotonic_s"]), r["phase"], float(r["target_rad"]),
                    float(r["requested_Nm"]), float(r["measured_rad"]), float(r["reported_Nm"]),
                    int(r["drive_mode"]), float(r["temperature_C"]), float(r["reply_monotonic_s"]))
                   for r in rows]
        peaks.append(empty_peak(samples, a))
    if not peaks or (source == "hardware" and len(peaks) < 2):
        raise ValueError("repeat empty closes to check free-travel variation")
    return max(peaks)


class Contact:
    """Freeze the closing reference on excess effort. Confirm only after a stall."""

    def __init__(self, a, free_peak, margin, drift):
        if not (math.isfinite(free_peak) and free_peak >= TAU_LSB and math.isfinite(margin)
                and margin >= 2 * TAU_LSB and free_peak + margin < a.effort - TAU_LSB):
            raise ValueError("empty torque and detection margin leave insufficient effort headroom")
        if not (math.isfinite(drift) and POS_LSB <= drift <= a.yield_rad):
            raise ValueError("hold drift must span one encoder count and fit the compliance travel")
        self.a, self.free_peak, self.margin, self.drift = a, free_peak, margin, drift
        # A freely moving shaft would cover at least four encoder counts during
        # this window. Require three observed intervals too, so a delayed
        # reply cannot substitute for sustained load.
        self.window = max(3 * DT, 4 * POS_LSB / a.speed)
        self.target = self.angle = self.torque = None
        self.first = self.last = self.moving = self.settling = None
        self.quiet_intervals = 0

    def close(self, now, target, command, q, tau):
        a = self.a
        if q <= a.close + a.yield_rad or target <= a.close + POS_LSB:
            raise FeedbackFault("no confirmed contact before travel guard")
        if abs(command) >= a.effort or abs(tau) >= a.effort:
            raise FeedbackFault("closing effort saturated before confirmation")
        if self.target is None:
            if self.last is None:
                self.last = now, q
            if now - self.last[0] >= self.window:
                if self.last[1] - q >= 2 * POS_LSB:
                    self.moving = now
                self.last = now, q
            if -tau < self.free_peak + self.margin:
                return False
            if (self.moving is None or now - self.moving > 2 * self.window
                    or a.opened - q <= a.yield_rad or command >= 0):
                raise FeedbackFault("closing load without established free motion")
            # No more travel requests, including during confirmation. Preserve
            # the bounded closing effort instead of ramping to the motor cap.
            self.first = self.settling = now, q
            self.target, self.torque = target, command
            return False
        if -tau < self.free_peak + self.margin or abs(q - self.first[1]) > self.drift:
            raise FeedbackFault("transient load or continued motion during confirmation")
        # A compliant wrap may settle under the frozen command. Require a
        # fresh quiet interval without allowing travel beyond the drift limit.
        if abs(q - self.settling[1]) > POS_LSB:
            self.settling = now, q
            self.quiet_intervals = 0
        else:
            self.quiet_intervals += 1
        if self.quiet_intervals < 3 or now - self.settling[0] < self.window:
            return False
        if q + self.drift >= a.opened - a.release_tol:
            raise FeedbackFault("contact too close to release to distinguish")
        self.angle = q
        return True

    def hold(self, q, tau):
        # Half of the detection margin supplies hysteresis. Never chase a
        # creeping barrel by increasing commanded effort.
        if (self.angle is None or abs(q - self.angle) > self.drift
                or -tau < self.free_peak + self.margin / 2 or -tau >= self.a.effort):
            raise FeedbackFault("contact evidence lost during hold")
