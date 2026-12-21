"""Time integration for the lightweight diagonal MIT simulation plants."""
import math


def step_joint(position, velocity, command, gravity, inertia, friction, dt):
    """Advance a joint over one substep with gravity and the MIT command held."""
    drive = -gravity
    damping = 0.0
    if command is not None:
        goal, goal_velocity, stiffness, damping, feed_forward = command
        drive += stiffness * (goal - position) + damping * goal_velocity + feed_forward

    # Backward Euler for viscous damping gives (I + dt*Kd) * v_next on the left.
    # Dry friction removes up to its impulse from the free momentum on the right.
    # A joint sticks when that impulse can cancel the momentum completely.
    momentum = inertia * velocity + dt * drive
    sliding = max(0.0, abs(momentum) - dt * friction)
    velocity = math.copysign(sliding, momentum) / (inertia + dt * damping)
    return position + dt * velocity, velocity
