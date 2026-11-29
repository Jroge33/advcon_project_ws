"""Replay Gazebo wheel torque in the reduced compliant-caster model."""

import argparse
import csv
import math
from pathlib import Path

from compare_controllers import read_csv
from model import CompliantCasterPlant
from straight_line import DT, step


def replay(plant, tracking):
    """Apply the logged per-wheel torque until the next command arrives."""
    state = (0.0, 0.0, 0.0, 0.0)
    step_limit = min(DT, plant.contact_step)
    rows = []

    def record(time):
        _, speed, pitch, pitch_rate = state
        clearance, normal_force, _ = plant.caster_contact(pitch, pitch_rate)
        rows.append({
            "time_s": time,
            "speed_m_s": speed,
            "pitch_deg": math.degrees(pitch),
            "clearance_m": clearance,
            "normal_force_N": normal_force,
        })

    record(tracking[0]["time_s"])
    for command, following in zip(tracking, tracking[1:]):
        start = command["time_s"]
        interval = following["time_s"] - start
        if not math.isfinite(interval) or interval <= 0:
            raise ValueError("Torque timestamps must be finite and strictly increasing")
        torque = command["net_torque_per_wheel_Nm"]
        if not math.isfinite(torque):
            raise ValueError("Logged wheel torques must be finite")
        # Sample the replay at the reporting interval, with finer steps for stiff caster contact.
        samples = math.ceil(interval / DT)
        sample_time = interval / samples
        steps = math.ceil(sample_time / step_limit)
        for sample in range(1, samples + 1):
            for _ in range(steps):
                state = step(plant, state, torque, 0.0, dt=sample_time / steps)
            record(start + sample * sample_time)
    return rows


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def plot(output, traces):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(len(traces), 3, figsize=(12, 2.5 * len(traces)),
                             squeeze=False, layout="constrained")
    for (name, tracking, clearance, replayed), (speed, pitch, caster) in zip(traces, axes):
        speed.set_ylabel(name.replace("_", " ") + "\nForward speed (m/s)")
        pitch.set_ylabel("Pitch (deg)")
        caster.set_ylabel("Caster clearance (mm)")
        for axis, gazebo_rows, field, scale in (
            (speed, tracking, "speed_m_s", 1),
            (pitch, tracking, "pitch_deg", 1),
            (caster, clearance, "clearance_m", 1000),
        ):
            axis.plot([row["time_s"] for row in gazebo_rows],
                      [scale * row[field] for row in gazebo_rows], label="Gazebo")
            axis.plot([row["time_s"] for row in replayed],
                      [scale * row[field] for row in replayed], "--", label="Reduced model")
            axis.set_xlabel("Time from ramp start (s)")
            axis.set_xlim(left=0)
            axis.grid(alpha=0.25)
    axes[0, 0].legend(loc="best")
    fig.suptitle("Compliant caster model replaying Gazebo wheel torques")
    fig.savefig(output / "comparison.png", dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="Gazebo controller run directories")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if len({run.name for run in args.runs}) != len(args.runs):
        parser.error("Run directories must have distinct names")

    plant = CompliantCasterPlant()
    args.output.mkdir(parents=True, exist_ok=True)
    summary = []
    traces = []
    for run in args.runs:
        clearance = read_csv(run / "clearance.csv")
        if not clearance:
            parser.error(f"{run}: clearance log is empty")
        # Restrict the comparison to the shared log window before the trailing controller samples.
        end = clearance[-1]["time_s"]
        tracking = [row for row in read_csv(run / "tracking.csv") if row["time_s"] <= end + 1e-9]
        if len(tracking) < 2:
            parser.error(f"{run}: at least two wheel torque samples are required")
        replayed = replay(plant, tracking)
        end = tracking[-1]["time_s"]
        clearance = [row for row in clearance if row["time_s"] <= end + 1e-9]
        write_csv(args.output / f"{run.name}_replay.csv", replayed)
        metrics = {"case": run.name}
        for label, pitch_rows, gap_rows in (
            ("gazebo", tracking, clearance), ("model", replayed, replayed),
        ):
            metrics[f"{label}_peak_pitch_deg"] = max(abs(row["pitch_deg"]) for row in pitch_rows)
            metrics[f"{label}_peak_clearance_mm"] = 1000 * max(row["clearance_m"] for row in gap_rows)
        summary.append(metrics)
        traces.append((run.name, tracking, clearance, replayed))
        print(f"{run.name}: peak pitch {metrics['model_peak_pitch_deg']:.4g} vs "
              f"{metrics['gazebo_peak_pitch_deg']:.4g} deg in Gazebo, clearance "
              f"{metrics['model_peak_clearance_mm']:.4g} vs {metrics['gazebo_peak_clearance_mm']:.4g} mm")
    write_csv(args.output / "metrics.csv", summary)
    plot(args.output, traces)


if __name__ == "__main__":
    main()
