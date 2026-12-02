"""Reproduce the baseline and ranked gain replays with paper-style figures."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from sweep_assembled_gains import AssembledTracking, BASELINE_GAINS, JOINTS, ROOT, RUNS, archive_ticks
from oslbench.apps.assembled_tracking import save_csv, summarize


CONDITIONS = (
    ("Slow walk", "Slow walking"),
    ("Fast walk", "Fast walking"),
    ("Ramp ascent", "Ramp ascent"),
    ("Ramp descent", "Ramp descent"),
    ("Stairs up", "Stairs ascent"),
    ("Stairs down", "Stairs descent"),
)


def plot(out, pairs_by_condition, label):
    fig, axes = plt.subplots(4, 3, figsize=(11, 7.7), layout="constrained")
    for joint_idx, joint in enumerate(JOINTS):
        for idx, (condition, title) in enumerate(CONDITIONS):
            row, col = divmod(idx, 3)
            axis = axes[2 * joint_idx + row, col]
            rows = [r for r in pairs_by_condition[condition] if r["joint"] == joint]
            origin = rows[0]["reference_time_s"]
            for y, t, name, color, style in (
                ("target_deg", "reference_time_s", "Reference", "#555555", "-"),
                ("hardware_angle_deg", "source_time_s", "Hardware", "#12649c", "-"),
                ("sim_angle_deg", "source_time_s", "MuJoCo", "#c34b15", "--"),
            ):
                axis.plot([r[t] - origin for r in rows], [r[y] for r in rows],
                          label=name, color=color, linestyle=style, linewidth=1.1)
            axis.set(title=f"{joint.capitalize()} · {title}", xlabel="Elapsed time (s)",
                     ylim=(-10, 100) if joint == "knee" else (-34, 34))
            if col == 0:
                axis.set_ylabel("Angle (deg)")
            axis.grid(alpha=.2)
    handles, names = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, names, loc="outside lower center", ncols=3, frameon=False)
    fig.suptitle(f"Assembled-leg gait replay · {label}", fontsize=14)
    fig.savefig(out.with_suffix(".png"), dpi=200)
    fig.savefig(out.with_suffix(".svg"))
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sweep", required=True, type=Path)
    parser.add_argument("--ranking", required=True, type=Path)
    parser.add_argument("--outdir", required=True, type=Path)
    parser.add_argument("--archive", type=Path,
                        default=Path.home() / "Downloads" / "Tracking Results & Codes & Dataset.zip")
    args = parser.parse_args()
    protocol = json.loads((args.sweep / "Protocol.json").read_text(encoding="utf-8"))
    ranking = json.loads(args.ranking.read_text(encoding="utf-8"))
    for path, key in ((args.archive, "source_sha256"), (ROOT / "models/osl_v2_bench.xml", "model_sha256")):
        if hashlib.sha256(path.read_bytes()).hexdigest() != protocol[key]:
            raise ValueError(f"{path} differs from the original sweep input")
    configs = {
        "hardware_gains": ("Hardware gains", BASELINE_GAINS, ranking["baseline"]),
        "tuned_gains": ("Tuned ankle gains", ranking["ranking"][0]["gains"], ranking["winner_results"]),
    }
    args.outdir.mkdir(parents=True, exist_ok=False)
    (args.outdir / "Protocol.json").write_text(json.dumps({
        "source_sha256": protocol["source_sha256"],
        "model_sha256": protocol["model_sha256"],
        "physics_dt_s": protocol["physics_dt_s"],
        "controller_dt_s": protocol["controller_dt_s"],
        "feedback": protocol["feedback"],
        "runtime_ankle_range_deg": protocol["runtime_ankle_range_deg"],
        "gains": {name: config[1] for name, config in configs.items()},
        "trials": RUNS,
    }, indent=2) + "\n", encoding="utf-8")
    table = []
    for name, (label, gains, expected) in configs.items():
        pairs_by_condition = {}
        for condition, _ in CONDITIONS:
            ticks = list(archive_ticks(args.archive, RUNS[condition]))
            steps = []
            sim = AssembledTracking(ticks[0], feedback="actuator-difference", ankle_range="hardware",
                                    physics_dt=protocol["physics_dt_s"], joint_gains=gains,
                                    on_step=steps.append)
            pairs = [row for tick in ticks for row in sim.accept(tick)]
            metrics = summarize(pairs, steps)
            for joint, stat in metrics.items():
                prior = expected[condition]["joints"][joint]
                for actual, recorded in (
                    ("rms_difference_deg", "hardware_difference_rmse_deg"),
                    ("simulation_target_rms_deg", "target_rmse_deg"),
                    ("clipped_steps", "clipped_steps"),
                    ("belt_fit_exceeded_steps", "belt_fit_exceeded_steps"),
                    ("pairs", "n"),
                ):
                    if not math.isclose(stat[actual], prior[recorded], rel_tol=0, abs_tol=1e-10):
                        raise ValueError(f"Replay differs for {name}, {condition}, {joint}, {actual}")
                table.append(dict(config=name, condition=condition, joint=joint, **stat))
            pairs_by_condition[condition] = pairs
            save_csv(args.outdir / f"{name}_{RUNS[condition]}.csv", pairs)
            print(f"Verified {name}, {condition}", flush=True)
        plot(args.outdir / name, pairs_by_condition, label)
    save_csv(args.outdir / "RMS_summary.csv", table)


if __name__ == "__main__":
    main()
