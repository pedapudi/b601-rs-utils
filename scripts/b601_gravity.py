"""Calibrated static gravity torques for the B601-RS."""
import math

import b601_kin
from b601_can import FeedbackFault

# Seeed gravity calibration 2026-07-17 (model scale k).
FF_SCALE = (1.0, 0.95, 0.95, 0.885, 1.0, 1.0)


def gravity_torques(q6, scale=1.0, *, n_motors=6):
    """Compute gravity torque in N*m for the supplied J1-J6 pose."""
    if len(q6) != 6 or n_motors not in (6, 7) or not 0.0 <= scale <= 1.0:
        raise FeedbackFault("expected six arm angles, six or seven motors and a gravity fraction in [0, 1]")
    if not all(math.isfinite(angle) for angle in q6):
        raise FeedbackFault("non-finite arm angle")
    torques = [scale * k * torque for k, torque in zip(FF_SCALE, b601_kin.gravity(q6))]
    return torques + [0.0] * (n_motors - 6)


def measured_gravity_torques(positions, scale, n_motors, *, measured_at, now, max_age):
    """Use one validated full feedback batch. J7 participates in validation only."""
    if n_motors not in (6, 7):
        raise FeedbackFault("gravity compensation needs all six arm joints")
    if scale == 0.0:
        return [0.0] * n_motors
    ids = range(1, n_motors + 1)
    if positions is None or set(positions) != set(ids):
        raise FeedbackFault("gravity compensation needs complete motor feedback")
    if not all(math.isfinite(positions[m]) for m in ids):
        raise FeedbackFault("gravity compensation received non-finite motor feedback")
    age = math.inf if measured_at is None else now - measured_at
    if not math.isfinite(age) or not 0.0 <= age <= max_age:
        raise FeedbackFault("gravity compensation needs fresh motor feedback")
    return gravity_torques([positions[m] for m in range(1, 7)], scale, n_motors=n_motors)
