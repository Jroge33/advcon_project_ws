"""Summarize and plot the matched Gazebo speed-controller runs.

Expects four run folders written by check_caster_contact.py:
smc_nominal, smc_disturbed, pi_nominal, pi_disturbed. Each folder contains
tracking.csv, contacts.csv, and clearance.csv. Writes metrics.csv and
comparison.png into the same directory.

Example:
    python3 sim/compare_controllers.py results/controller_comparison
"""

import argparse
import csv
import math
from pathlib import Path

from straight_line import HOLD_TIME, RAMP_TIME


RECOVERY_BAND = 0.01  # m/s around reference speed
RECOVERY_DWELL = 0.25  # s continuously inside the band
HOLD_END = RAMP_TIME + HOLD_TIME  # s, when the stopping ramp begins
EVALUATION_END = 2 * RAMP_TIME + HOLD_TIME + 3.0


def read_csv(path):
    """Read a numeric CSV into a list of {column: float} rows."""
    with path.open(newline="") as stream:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]


def analyze(tracking, contacts, clearance):
    """Compute the tracking, recovery, torque, and caster-contact metrics for one run.

    Recovery time is measured from the end of the braking pulse until the
    speed error stays within RECOVERY_BAND for RECOVERY_DWELL. It is None if
    that never happens before the hold ends, or if the run had no pulse.
    """
    times = [row["time_s"] for row in tracking]
    errors = [abs(row["speed_m_s"] - row["reference_m_s"]) for row in tracking]
    disturbed = [i for i, row in enumerate(tracking) if row["disturbance_per_wheel_Nm"]]
    peak_during_recovery = None
    recovery = None
    if disturbed:
        first = disturbed[0]
        end = disturbed[-1] + 1
        # Peak error from pulse start until the stopping ramp begins.
        peak_during_recovery = max(error for t, error in zip(times[first:], errors[first:]) if t < HOLD_END)
        inside_since = None  # start of the current stretch inside the band
        for time, error in zip(times[end:], errors[end:]):
            if time >= HOLD_END:
                break
            if error > RECOVERY_BAND:
                inside_since = None
            elif inside_since is None:
                inside_since = time
            elif time - inside_since + 1e-9 >= RECOVERY_DWELL:
                recovery = inside_since - times[end]
                break
    # Contact data cover the 13 s evaluation window. The controller log has
    # a short trailing guard interval while callbacks finish processing.
    contact_times = [0.0, *(row["time_s"] for row in contacts), EVALUATION_END]
    return {
        "rms_speed_error_m_s": math.sqrt(sum(e**2 for e in errors) / len(errors)),
        "peak_hold_disturbance_error_m_s": peak_during_recovery,
        "recovery_s": recovery,
        "peak_control_torque_per_wheel_Nm": max(abs(row["torque_per_wheel_Nm"]) for row in tracking),
        "limited_samples": sum(int(row["torque_limited"]) for row in tracking),
        "contact_samples": len(contacts),
        "longest_contact_gap_s": max(b - a for a, b in zip(contact_times, contact_times[1:])),
        "peak_clearance_mm": 1000 * max(row["clearance_m"] for row in clearance),
        "peak_pitch_deg": max(abs(row["pitch_deg"]) for row in tracking),
    }


def plot(runs, output):
    """Plot speed and torque for both controllers, nominal and disturbed."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(10, 6), sharex="col", layout="constrained")
    for col, case in enumerate(("nominal", "disturbed")):
        speed, effort = axes[:, col]
        pi = runs["pi", case]
        speed.plot([r["time_s"] for r in pi], [r["reference_m_s"] for r in pi],
                   color="0.25", linestyle="--", label="Reference")
        for controller, color in (("smc", "tab:blue"), ("pi", "tab:orange")):
            rows = runs[controller, case]
            times = [r["time_s"] for r in rows]
            speed.plot(times, [r["speed_m_s"] for r in rows], color=color, label=controller.upper())
            effort.plot(times, [r["torque_per_wheel_Nm"] for r in rows],
                        color=color, label=controller.upper())
        if case == "disturbed":
            disturbed = [i for i, row in enumerate(pi) if row["disturbance_per_wheel_Nm"]]
            start, end = (pi[i]["time_s"] for i in (disturbed[0], disturbed[-1] + 1))
            for axis in (speed, effort):
                axis.axvspan(start, end, color="0.4", alpha=0.16, label="Braking pulse")
                axis.set_xlim(4.4, HOLD_END)
        else:
            effort.set_xlim(0, EVALUATION_END)
        speed.set_title("Nominal speed profile" if col == 0 else "Constant-speed hold with disturbance")
        speed.set_ylabel("Speed (m/s)")
        effort.set_ylabel("Control torque per wheel (N·m)")
        effort.set_xlabel("Time (s)")
        for axis in (speed, effort):
            axis.grid(alpha=0.25)
            axis.legend(loc="best")
    fig.savefig(output, dpi=170)
    plt.close(fig)


def main():
    """Analyze the four runs and write metrics.csv and comparison.png."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    runs = {}
    metrics = []
    for controller in ("smc", "pi"):
        for case in ("nominal", "disturbed"):
            run = args.directory / f"{controller}_{case}"
            tracking = [row for row in read_csv(run / "tracking.csv")
                        if row["time_s"] <= EVALUATION_END + 1e-9]
            runs[controller, case] = tracking
            metrics.append({"controller": controller, "case": case, **analyze(
                tracking, read_csv(run / "contacts.csv"), read_csv(run / "clearance.csv"))})
    with (args.directory / "metrics.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=metrics[0].keys())
        writer.writeheader()
        writer.writerows(metrics)
    plot(runs, args.directory / "comparison.png")


if __name__ == "__main__":
    main()
