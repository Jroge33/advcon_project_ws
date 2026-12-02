"""Summarize the matched Gazebo SMC runs with and without resistance compensation.

Expects four run folders written by check_caster_contact.py --smc:
original_nominal, original_disturbed, compensated_nominal, and
compensated_disturbed. The compensated runs add --smc-rolling-resistance.
Writes metrics.csv and comparison.png into the same directory.

Example:
    python3 sim/compare_rolling_resistance.py results/smc_rolling_resistance
"""

import argparse
import csv
from pathlib import Path
from statistics import mean

from compare_controllers import EVALUATION_END, HOLD_END, analyze, read_csv


MODELS = (("original", "#244972"), ("compensated", "#08796d"))  # (run prefix, plot color)
CASES = ("nominal", "disturbed")


def plot(runs, output):
    """Plot speed and torque during the hold for the original and compensated SMC."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(10, 6.5), sharex="col", layout="constrained")
    for column, (case, title) in enumerate(zip(CASES, ("Nominal speed hold", "Speed hold with braking pulse"))):
        speed, torque = axes[:, column]
        speed.set_title(title, loc="left")
        original = runs["original", case]
        window = [row for row in original if 3.5 <= row["time_s"] < HOLD_END]
        speed.plot([r["time_s"] for r in window], [r["reference_m_s"] for r in window],
                   linestyle="--", linewidth=1, color="0.3", label="Reference")
        for model, color in MODELS:
            rows = [row for row in runs[model, case] if 3.5 <= row["time_s"] < HOLD_END]
            time = [r["time_s"] for r in rows]
            speed.plot(time, [r["speed_m_s"] for r in rows], color=color,
                       label=f"{model.capitalize()} SMC")
            torque.plot(time, [r["torque_per_wheel_Nm"] for r in rows], color=color)
        if case == "disturbed":
            pulse = [i for i, row in enumerate(original) if row["disturbance_per_wheel_Nm"]]
            start = original[pulse[0]]["time_s"]
            end = original[pulse[-1] + 1]["time_s"]
            for axis in (speed, torque):
                axis.axvspan(start, end, color="0.45", alpha=0.15)
        else:
            # Keep the nominal scale readable when both torque traces overlap.
            torque.margins(y=0.1)
            torque.autoscale_view()
            low, high = torque.get_ylim()
            torque.set_ylim(min(low, 0.0145), max(high, 0.0185))
        speed.legend(loc="best", fontsize=8)
        torque.set_xlabel("Time from ramp start (s)")
        for axis in (speed, torque):
            axis.set_xlim(3.5, HOLD_END)
            axis.grid(alpha=0.25)
    axes[0, 0].set_ylabel("Forward speed (m/s)")
    axes[1, 0].set_ylabel("Commanded torque per wheel (N·m)")
    fig.suptitle("Rolling-resistance compensation with matched SMC gains")
    fig.savefig(output, dpi=180)
    plt.close(fig)


def main():
    """Analyze the four runs and write metrics.csv and comparison.png."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    runs = {}
    summary = []
    for model, _ in MODELS:
        for case in CASES:
            path = args.directory / f"{model}_{case}"
            tracking = [row for row in read_csv(path / "tracking.csv")
                        if row["time_s"] <= EVALUATION_END + 1e-9]
            # Steady hold before the brake starts at 5.0 s (ramp end 3.0 s + 2.0 s delay).
            # The mean error here is the steady-state offset caused by rolling resistance.
            hold = [row for row in tracking if 4.0 <= row["time_s"] < 4.9]
            summary.append({
                "model": model,
                "case": case,
                "pre_pulse_hold_speed_m_s": mean(row["speed_m_s"] for row in hold),
                "pre_pulse_hold_speed_error_m_s": mean(
                    row["speed_m_s"] - row["reference_m_s"] for row in hold
                ),
                "pre_pulse_hold_torque_per_wheel_Nm": mean(row["torque_per_wheel_Nm"] for row in hold),
                **analyze(tracking, read_csv(path / "contacts.csv"), read_csv(path / "clearance.csv")),
            })
            runs[model, case] = tracking
    with (args.directory / "metrics.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=summary[0].keys())
        writer.writeheader()
        writer.writerows(summary)
    plot(runs, args.directory / "comparison.png")


if __name__ == "__main__":
    main()
