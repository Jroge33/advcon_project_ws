"""Torque laws for straight-line tracking with equal drive-wheel torques."""


SMC_BOUNDARY_LAYER = 0.01  # m/s


def clip(value, limit):
    return max(-limit, min(limit, value))


def smc_control(
    plant, state, desired_speed, desired_acceleration, acceleration_bound=0.0,
    *, switching_gain=None, boundary_layer=SMC_BOUNDARY_LAYER,
):
    """Return per-wheel sliding-mode torque and saturation status."""
    _, speed, pitch, pitch_rate = state
    speed_drift, speed_gain, _, _ = plant.acceleration_terms(pitch, pitch_rate, speed=speed)
    error = speed - desired_speed
    # The standalone default exceeds the assumed disturbance bound by 0.12 m/s².
    # Gazebo experiments can supply an independently tuned switching gain.
    eta = acceleration_bound + 0.12 if switching_gain is None else switching_gain  # m/s^2
    reaching = -3.0 * error - eta * clip(error / boundary_layer, 1.0)
    # Solve the forward-acceleration equation for total torque, then split it evenly.
    total_torque = (desired_acceleration - speed_drift + reaching) / speed_gain
    requested = total_torque / 2
    applied = clip(requested, plant.wheel_torque_limit)
    return applied, applied != requested


def pi_control(plant, speed, desired, acceleration, integral, period, *, kp, ki):
    """Return per-wheel PI torque, saturation status, and the next integral."""
    error = desired - speed
    # PI uses a constant feedforward gain evaluated at settled pitch and zero pitch rate.
    _, gain, _, _ = plant.acceleration_terms(0.0, 0.0)
    proposed_integral = integral + period * error
    requested = acceleration / (2 * gain) + kp * error + ki * proposed_integral
    applied = clip(requested, plant.wheel_torque_limit)
    limited = applied != requested
    if limited and error * requested > 0:
        # Hold the integral while its increment would push further into the limit.
        return applied, limited, integral
    return applied, limited, proposed_integral
