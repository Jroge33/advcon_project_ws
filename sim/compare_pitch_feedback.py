"""Compare PI and two SMC models on the same nonlinear pitch transient.

All three controllers drive the same plant from 4 degrees of initial pitch,
zero speed, and zero pitch rate, using the gains, torque limit, and 100 Hz
update rate of the Gazebo comparison. There is no rolling resistance or brake.

- PI: speed feedback and a zero-pitch feedforward only.
- Fixed-model SMC: the SMC law evaluated at phi = q = 0.
- Pitch-aware SMC: the same law, fed the true pitch and pitch rate.

The two SMC runs differ only in the pitch used inside the controller, so their
gap isolates the effect of pitch feedback. The plant matches the pitch-aware
model exactly, so treat the result as a best case.

Example:
    python3 sim/compare_pitch_feedback.py --output results/pitch_feedback
"""

import argparse
import csv
import math
from pathlib import Path

from controllers import pi_control, smc_control
from model import Plant
from straight_line import DT, simulate


INITIAL_PITCH_DEG = 4.0
CONTROL_PERIOD = 0.01  # s, as in the Gazebo comparison
TRANSIENT_END = 1.0  # s
SWITCHING_GAIN = 0.45  # m/s², original matched comparison
PI_KP = 0.90  # N m per (m/s), per wheel
PI_KI = 2.50  # N m per m, per wheel


def run_comparison(plant):
    """Simulate all three controllers and return {name: rows}."""
    integral = 0.0  # PI integrator state, carried between controller samples

    def pi(state, desired_speed, desired_acceleration, period):
        nonlocal integral
        torque, limited, integral = pi_control(
            plant, state[1], desired_speed, desired_acceleration, integral, period,
            kp=PI_KP, ki=PI_KI,
        )
        return torque, limited

    def pitch_aware_smc(state, desired_speed, desired_acceleration, _period):
        return smc_control(plant, state, desired_speed, desired_acceleration,
                           switching_gain=SWITCHING_GAIN)

    def fixed_model_smc(state, desired_speed, desired_acceleration, period):
        # Freeze the model inputs at trim while retaining actual speed feedback.
        position, speed, _, _ = state
        return pitch_aware_smc((position, speed, 0.0, 0.0), desired_speed,
                               desired_acceleration, period)

    return {
        name: simulate(
            plant, math.radians(INITIAL_PITCH_DEG), 0.0,
            torque_law=law, control_steps=round(CONTROL_PERIOD / DT),
        )
        for name, law in (
            ("pi", pi), ("fixed_model_smc", fixed_model_smc), ("pitch_aware_smc", pitch_aware_smc)
        )
    }


def metrics(rows):
    """Summarize the first second (the pitch transient) and the full run."""
    transient = [row for row in rows if row["time_s"] <= TRANSIENT_END]
    errors = [row["speed_error_m_s"] for row in transient]
    return {
        "peak_speed_error_first_second_m_s": max(map(abs, errors)),
        "rms_speed_error_first_second_m_s": math.sqrt(sum(error**2 for error in errors) / len(errors)),
        "peak_torque_first_second_Nm_per_wheel": max(abs(row["wheel_torque_Nm"]) for row in transient),
        "rms_speed_error_full_run_m_s": math.sqrt(
            sum(row["speed_error_m_s"] ** 2 for row in rows) / len(rows)
        ),
        "any_torque_saturation": int(any(row["torque_limited"] for row in rows)),
    }


def write_csv(path, rows):
    """Write a list of dicts with the keys of the first row as the header."""
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def plot(runs, output):
    """Plot speed error, pitch, and torque during the first second."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(8, 7), layout="constrained")
    for rows, label, color, linestyle in zip(
        runs.values(), ("PI", "Fixed-model SMC", "Pitch-aware SMC"),
        ("#a85524", "#47558d", "#08796d"), ("-", "--", "-"),
    ):
        transient = [row for row in rows if row["time_s"] <= TRANSIENT_END]
        time = [row["time_s"] for row in transient]
        for axis, field in zip(axes, ("speed_error_m_s", "pitch_deg", "wheel_torque_Nm")):
            axis.plot(time, [row[field] for row in transient],
                      color=color, linestyle=linestyle, label=label)
    for axis, label in zip(axes, ("Speed error (m/s)", "Chassis pitch (°)", "Torque per wheel (N·m)")):
        axis.set_ylabel(label)
        axis.grid(alpha=0.25)
    axes[0].legend(loc="best")
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle("Same nonlinear plant and 4° initial pitch")
    fig.savefig(output, dpi=170)
    plt.close(fig)


def main():
    """Run the comparison and write per-controller CSVs, metrics.csv, and the figure."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--output", type=Path, default=Path("results/pitch_feedback"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    runs = run_comparison(Plant())
    summary = []
    for name, rows in runs.items():
        write_csv(args.output / f"{name}.csv", rows)
        summary.append({"controller": name, **metrics(rows)})
    write_csv(args.output / "metrics.csv", summary)
    plot(runs, args.output / "comparison.png")


if __name__ == "__main__":
    main()
