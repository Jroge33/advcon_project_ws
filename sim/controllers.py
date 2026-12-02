"""Torque laws for straight-line tracking with equal drive-wheel torques.

Both controllers return the torque for one wheel. The total torque u is twice
that value, because the left and right wheels receive the same command.
"""


SMC_BOUNDARY_LAYER = 0.01  # m/s, epsilon in sat(s / epsilon)
SMC_SURFACE_GAIN = 3.0  # 1/s, K in the reaching law


def clip(value, limit):
    """Saturate value to [-limit, limit]."""
    return max(-limit, min(limit, value))


def smc_control(
    plant, state, desired_speed, desired_acceleration, acceleration_bound=0.0,
    *, switching_gain=None, boundary_layer=SMC_BOUNDARY_LAYER,
):
    """Return per-wheel sliding-mode torque and saturation status.

    The sliding variable is the speed error s = v - v_r. The law solves
    v_dot = f_v + g_v u for the torque that gives

        s_dot = -K s - eta sat(s / epsilon)

    when the model is exact. With an unmodeled acceleration w where |w| <= eta,
    V = s^2 / 2 decreases outside the boundary layer |s| <= epsilon.

    state is (x, v, phi, q). Passing phi = q = 0 gives the fixed-model SMC,
    and passing the measured pitch gives the pitch-aware SMC.
    """
    _, speed, pitch, pitch_rate = state
    speed_drift, speed_gain, _, _ = plant.acceleration_terms(pitch, pitch_rate, speed=speed)
    error = speed - desired_speed
    # The standalone default exceeds the assumed disturbance bound by 0.12 m/s².
    # Gazebo experiments can supply an independently tuned switching gain.
    eta = acceleration_bound + 0.12 if switching_gain is None else switching_gain  # m/s^2
    reaching = -SMC_SURFACE_GAIN * error - eta * clip(error / boundary_layer, 1.0)
    # Solve the forward-acceleration equation for total torque, then split it evenly.
    total_torque = (desired_acceleration - speed_drift + reaching) / speed_gain
    requested = total_torque / 2
    applied = clip(requested, plant.wheel_torque_limit)
    return applied, applied != requested


def pi_control(plant, speed, desired, acceleration, integral, period, *, kp, ki):
    """Return per-wheel PI torque, saturation status, and the next integral.

    tau = v_dot_r / (2 g_v(0)) + kp e + ki integral(e), with e = v_r - v. The
    feedforward uses the model gain at zero pitch, so PI has no pitch feedback.
    Anti-windup uses conditional integration: the integral is frozen whenever
    the command is clipped and the error would push it further into the limit.
    """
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
