"""Nonlinear torque-input forward/pitch simulation with sampled SMC."""

import argparse
import csv
import math
from pathlib import Path

if __package__:
    from .controllers import smc_control
    from .model import Plant
else:
    from controllers import smc_control
    from model import Plant


RAMP_TIME = 3.0  # s
HOLD_TIME = 4.0  # s
TOP_SPEED = 0.18  # m/s
DT = 0.002  # s, controller and integration time step


def reference(time, *, ramp_time=RAMP_TIME):
    """Return desired speed and acceleration for a cosine ramp, hold, and stop."""
    hold_end = ramp_time + HOLD_TIME
    if time < ramp_time:
        phase, initial_speed, change = time / ramp_time, 0.0, TOP_SPEED
    elif time < hold_end:
        return TOP_SPEED, 0.0
    elif time < hold_end + ramp_time:
        phase, initial_speed, change = (time - hold_end) / ramp_time, TOP_SPEED, -TOP_SPEED
    else:
        return 0.0, 0.0
    angle = math.pi * phase
    return (
        initial_speed + 0.5 * change * (1 - math.cos(angle)),
        0.5 * change * math.pi / ramp_time * math.sin(angle),
    )


def step(plant, state, wheel_torque, acceleration_disturbance, *, dt=DT):
    def derivative(current):
        _, speed, pitch, pitch_rate = current
        fv, gv, fq, gq = plant.acceleration_terms(pitch, pitch_rate, speed=speed)
        total_torque = 2 * wheel_torque
        return speed, fv + gv * total_torque + acceleration_disturbance, pitch_rate, fq + gq * total_torque

    def shifted(slope, interval):
        return tuple(value + interval * rate for value, rate in zip(state, slope))

    first = derivative(state)
    second = derivative(shifted(first, dt / 2))
    third = derivative(shifted(second, dt / 2))
    fourth = derivative(shifted(third, dt))
    # The sampled wheel command is held constant across all four RK4 evaluations.
    return tuple(
        value + dt * (a + 2 * b + 2 * c + d) / 6
        for value, a, b, c, d in zip(state, first, second, third, fourth)
    )


def simulate(plant, initial_pitch, disturbance_bound, initial_speed=0.0, *,
             torque_law=None, control_steps: int = 1):
    """Integrate the plant with a wheel torque held for control_steps RK4 steps."""
    if control_steps < 1:
        raise ValueError("control_steps must be positive")
    if torque_law is None:
        def torque_law(state, desired_speed, desired_acceleration, _period):
            return smc_control(plant, state, desired_speed, desired_acceleration, disturbance_bound)

    state = (0.0, initial_speed, initial_pitch, 0.0)
    rows = []
    for index in range(round((2 * RAMP_TIME + HOLD_TIME + 3) / DT) + 1):
        time = index * DT
        desired_speed, desired_acceleration = reference(time)
        if index % control_steps == 0:
            period = control_steps * DT if index else 0.0
            wheel_torque, limited = torque_law(state, desired_speed, desired_acceleration, period)
        position, speed, pitch, pitch_rate = state
        disturbance = disturbance_bound * math.sin(2 * math.pi * time)
        rows.append({
            "time_s": time, "position_m": position, "reference_m_s": desired_speed,
            "speed_m_s": speed, "speed_error_m_s": speed - desired_speed,
            "pitch_deg": math.degrees(pitch), "pitch_rate_rad_s": pitch_rate,
            "wheel_torque_Nm": wheel_torque, "torque_limited": int(limited),
            "acceleration_disturbance_m_s2": disturbance,
        })
        state = step(plant, state, wheel_torque, disturbance)
    return rows


def report(plant, rows, directory):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    directory.mkdir(parents=True, exist_ok=True)
    with (directory / "straight_line.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)

    time = [row["time_s"] for row in rows]
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(8, 7), layout="constrained")
    axes[0].plot(time, [row["reference_m_s"] for row in rows], "--", label="Reference")
    axes[0].plot(time, [row["speed_m_s"] for row in rows], label="Actual")
    axes[1].plot(time, [row["pitch_deg"] for row in rows], label="Chassis pitch")
    axes[2].plot(time, [row["wheel_torque_Nm"] for row in rows], label="Torque per wheel")
    for axis, label in zip(axes, ("Speed (m/s)", "Pitch (deg)", "Torque (N·m)")):
        axis.axvspan(RAMP_TIME, RAMP_TIME + HOLD_TIME, alpha=0.12, color="grey")
        axis.set_ylabel(label)
        axis.legend(loc="best")
        axis.grid(alpha=0.25)
    axes[2].set_xlabel("Time (s)")
    fig.suptitle("Straight-line torque SMC (shaded region: constant-speed hold)")
    fig.savefig(directory / "straight_line.png", dpi=170)
    plt.close(fig)

    hold = [rows[round(time / DT)] for time in (RAMP_TIME, RAMP_TIME + HOLD_TIME)]
    rms = math.sqrt(sum(row["speed_error_m_s"] ** 2 for row in rows) / len(rows))
    print(f"RMS speed error: {rms:.3g} m/s")
    print(f"Peak absolute pitch: {max(abs(row['pitch_deg']) for row in rows):.3f} deg")
    print(f"Pitch at hold start/end: {hold[0]['pitch_deg']:.3f} / {hold[1]['pitch_deg']:.3f} deg")
    print(f"Peak torque per wheel: {max(abs(row['wheel_torque_Nm']) for row in rows):.4f} N m "
          f"(limit {plant.wheel_torque_limit:.2f}, {sum(row['torque_limited'] for row in rows)} limited samples)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("results/straight_line"))
    parser.add_argument("--initial-pitch-deg", type=float, default=4.0)
    parser.add_argument("--initial-speed", type=float, default=0.0, help="initial speed in m/s")
    parser.add_argument("--acceleration-disturbance", type=float, default=0.0,
                        help="Amplitude of the added speed-acceleration residual, in m/s^2")
    args = parser.parse_args()
    if not math.isfinite(args.initial_pitch_deg):
        parser.error("initial pitch must be finite")
    if not math.isfinite(args.initial_speed):
        parser.error("initial speed must be finite")
    if not math.isfinite(args.acceleration_disturbance) or args.acceleration_disturbance < 0:
        parser.error("acceleration disturbance must be finite and nonnegative")
    plant = Plant()
    rows = simulate(plant, math.radians(args.initial_pitch_deg), args.acceleration_disturbance,
                    args.initial_speed)
    report(plant, rows, args.output)


if __name__ == "__main__":
    main()
