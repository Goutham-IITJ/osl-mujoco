"""Evaluate current-domain PID gains on the frozen assembled bench model."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from datetime import datetime
import hashlib
from itertools import product
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from oslbench.apps.assembled_tracking import archive_ticks
from oslbench.sim.assembled_tracking import AssembledTracking, BASELINE_GAINS, JOINTS

RUNS = {
    "Fast walk": "knee_ankle_normal_walk_1.2ms",
    "Ramp ascent": "knee_ankle_ramp_ascent_1ms",
    "Slow walk": "knee_ankle_normal_walk_0.6ms",
    "Ramp descent": "knee_ankle_ramp_descent_1ms",
    "Stairs down": "knee_ankle_stairs_down_0.35ms",
    "Stairs up": "knee_ankle_stairs_up_0.31ms",
}
DEVELOPMENT = tuple(RUNS)[:2]
EVALUATION = tuple(RUNS)[2:]
TRIALS = {}


def init_worker(archive):
    for label, member in RUNS.items():
        TRIALS[label] = list(archive_ticks(archive, member))


def run_trial(job):
    name, gains, label, dt = job
    ticks = TRIALS[label]
    metrics = {joint: dict(n=0, target_sq=0., hardware_sq=0., peak_error=0.,
                           physics_steps=0, clipped_steps=0, belt_fit_exceeded_steps=0,
                           peak_requested_A=0., applied_current_sq=0.,
                           peak_belt_deflection_rad=0.) for joint in JOINTS}

    def sample_step(row):
        stat = metrics[row["joint"]]
        stat["physics_steps"] += 1
        stat["clipped_steps"] += row["current_clipped"]
        stat["belt_fit_exceeded_steps"] += row["belt_fit_exceeded"]
        stat["peak_requested_A"] = max(stat["peak_requested_A"], abs(row["current_requested_A"]))
        stat["applied_current_sq"] += row["current_applied_A"] ** 2
        stat["peak_belt_deflection_rad"] = max(
            stat["peak_belt_deflection_rad"], abs(row["belt_deflection_rad"]))

    sim = AssembledTracking(ticks[0], feedback="actuator-difference", ankle_range="hardware",
                            physics_dt=dt, joint_gains=gains, on_step=sample_step)
    status = "COMPLETE"
    try:
        for tick in ticks:
            for row in sim.accept(tick):
                stat = metrics[row["joint"]]
                stat["n"] += 1
                error = row["sim_tracking_error_deg"]
                stat["target_sq"] += error ** 2
                stat["peak_error"] = max(stat["peak_error"], abs(error))
                stat["hardware_sq"] += row["difference_deg"] ** 2
    except (ValueError, ArithmeticError) as error:
        status = str(error)
    for stat in metrics.values():
        n, steps = stat["n"], stat["physics_steps"]
        stat["target_rmse_deg"] = math.sqrt(stat.pop("target_sq") / n) if n else None
        stat["hardware_difference_rmse_deg"] = math.sqrt(stat.pop("hardware_sq") / n) if n else None
        stat["applied_current_rms_A"] = math.sqrt(stat.pop("applied_current_sq") / steps) if steps else None
    admissible = status == "COMPLETE" and all(
        stat["n"] == len(ticks) and not stat["clipped_steps"] and not stat["belt_fit_exceeded_steps"]
        and math.isfinite(stat["target_rmse_deg"]) and math.isfinite(stat["peak_requested_A"])
        for stat in metrics.values()
    )
    return dict(candidate=name, trial=label, physics_dt_s=dt, status=status,
                admissible=admissible, joints=metrics)


def candidates():
    grids = {"hardware_baseline": dict(BASELINE_GAINS)}
    for joint, (kp, ki, kd) in BASELINE_GAINS.items():
        for p, i, d in product((kp * .5, kp, kp * 1.5), (0., .15, .30), (kd * .5, kd, kd * 1.5)):
            if (p, i, d) != (kp, ki, kd):
                grids[f"{joint}_p{p:g}_i{i:g}_d{d:g}"] = {**BASELINE_GAINS, joint: (p, i, d)}
    return grids


def evaluate(pool, gains, trials, dt, log):
    jobs = ((name, value, trial, dt) for name, value in gains.items() for trial in trials)
    results = {}
    for row in pool.map(run_trial, jobs, chunksize=1):
        log.write(json.dumps(row, allow_nan=False) + "\n")
        log.flush()
        results.setdefault(row["candidate"], {})[row["trial"]] = row
        if len(results[row["candidate"]]) == len(trials):
            print(f"{row['candidate']} at dt={dt:g}: {len(results)}/{len(gains)}", flush=True)
    return results


def score(rows, baseline):
    if not all(row["admissible"] for row in rows.values()):
        return None
    return sum(
        row["joints"][joint]["target_rmse_deg"] /
        baseline[trial]["joints"][joint]["target_rmse_deg"]
        for trial, row in rows.items() for joint in JOINTS
    ) / (len(rows) * len(JOINTS))


def render(out, all_gains, scores, grid_winners, winner, evaluation):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    fig, axes = plt.subplots(1, 2, figsize=(10, 4.3), layout="constrained")
    for axis, joint in zip(axes, JOINTS):
        kp, _, kd = BASELINE_GAINS[joint]
        selected_ki = all_gains[grid_winners[joint]][joint][1]
        p_values, d_values = [kp * x for x in (.5, 1, 1.5)], [kd * x for x in (.5, 1, 1.5)]
        cells = np.full((3, 3), np.nan)
        for name, gains in all_gains.items():
            p, i, d = gains[joint]
            if (name.startswith(joint + "_") or name == "hardware_baseline") and i == selected_ki:
                value = scores[name]
                if value is not None:
                    cells[d_values.index(d), p_values.index(p)] = value
        im = axis.imshow(cells, origin="lower", cmap="viridis_r")
        for i, j in product(range(3), repeat=2):
            value = cells[i, j]
            label = "Rejected" if np.isnan(value) else f"{value:.3f}"
            axis.text(j, i, label, ha="center", va="center", color="white",
                      bbox=dict(facecolor="black", alpha=.45, edgecolor="none", pad=2))
        axis.set(xticks=range(3), xticklabels=[f"{x:g}" for x in p_values],
                 yticks=range(3), yticklabels=[f"{x:g}" for x in d_values],
                 xlabel="Kp (A/deg)", ylabel="Kd (A·s/deg)",
                 title=f"{joint.capitalize()}, Ki = {selected_ki:g} A/(deg·s)")
        fig.colorbar(im, ax=axis, label="Development score (baseline = 1)")
    fig.suptitle("Gain grid slices with the other joint at hardware baseline gains")
    fig.savefig(out / "Gain_Grid.png", dpi=200)
    fig.savefig(out / "Gain_Grid.svg")
    plt.close(fig)

    fig, axes = plt.subplots(3, 2, figsize=(11, 9), layout="constrained")
    for col, joint in enumerate(JOINTS):
        for row, field, unit in [(0, "target_rmse_deg", "Target tracking RMSE (deg)"),
                                  (1, "applied_current_rms_A", "Applied RMS current (A)"),
                                  (2, "peak_requested_A", "Peak requested current (A)")]:
            axis = axes[row, col]
            x = np.arange(len(EVALUATION))
            for offset, name, label, color in [
                (-.18, "hardware_baseline", "Hardware gains", "#386fa4"),
                (.18, winner, "Development winner", "#de762b"),
            ]:
                vals = [evaluation[name][trial]["joints"][joint][field] if evaluation[name][trial]["status"] == "COMPLETE"
                        else np.nan for trial in EVALUATION]
                bars = axis.bar(x + offset, vals, width=.34, color=color, label=label)
                for trial, pos, value, bar in zip(EVALUATION, x + offset, vals, bars):
                    if np.isnan(value):
                        axis.text(pos, .02, "Incomplete", rotation=90, ha="center", va="bottom",
                                  transform=axis.get_xaxis_transform(), fontsize=8)
                    elif not evaluation[name][trial]["admissible"]:
                        bar.set_hatch("//")
                        bar.set_edgecolor("#54341e")
            axis.set(xticks=x, xticklabels=EVALUATION, ylabel=unit)
            if row == 0:
                axis.set_title(joint.capitalize())
            if field == "peak_requested_A":
                axis.axhline(60, color="#8d2727", linestyle="--", linewidth=1, label="60 A clip")
                if col == 0:
                    axis.legend(loc="upper left", labels=["60 A clip"])
            axis.tick_params(axis="x", labelrotation=15)
            axis.grid(axis="y", alpha=.25)
    axes[0, 0].legend()
    fig.suptitle("Simulation evaluation trajectories\nHatched bars mark trials rejected by the admissibility rule")
    fig.savefig(out / "Evaluation_Tracking_and_Current.png", dpi=200)
    fig.savefig(out / "Evaluation_Tracking_and_Current.svg")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=Path.home() / "Downloads" / "Tracking Results & Codes & Dataset.zip")
    parser.add_argument("--outdir", type=Path, default=ROOT / "build" / f"assembled_gain_sweep_{datetime.now():%Y%m%d_%H%M%S}")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    out = args.outdir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    grid = candidates()
    protocol = dict(
        source_sha256=hashlib.sha256(args.archive.read_bytes()).hexdigest(),
        model_sha256=hashlib.sha256((ROOT / "models/osl_v2_bench.xml").read_bytes()).hexdigest(),
        development=DEVELOPMENT, evaluation=EVALUATION, archive_members=RUNS,
        gains=grid, gain_units=["A/deg", "A/(deg*s)", "A*s/deg"],
        objective="Mean target RMSE ratio to hardware-gain baseline across both joints and development runs",
        admissibility="All samples completed, zero current clipping and zero belt-fit exceedances in both joints",
        selection="One joint varied at a time. Test the combination of the two grid winners on development. Select by development score only.",
        feedback="Configuration C", controller_dt_s=.005, physics_dt_s=.0005,
        timing_check_dt_s=.00025, runtime_ankle_range_deg=[-31, 31],
        torque_constant_Nm_per_A=.5701, near_best_fraction=.05,
        scope="Existing fixed-base archived data. Evaluation trajectories previously inspected in project, excluded only from gain selection here.",
    )
    (out / "Protocol.json").write_text(json.dumps(protocol, indent=2) + "\n", encoding="utf-8")
    with (out / "Trials.jsonl").open("x", encoding="utf-8") as log, ProcessPoolExecutor(
        max_workers=args.workers, initializer=init_worker, initargs=(args.archive,)
    ) as pool:
        development = evaluate(pool, grid, DEVELOPMENT, .0005, log)
        base = development["hardware_baseline"]
        if not all(row["admissible"] for row in base.values()):
            raise RuntimeError("Baseline failed on development trajectories")
        scores = {name: score(rows, base) for name, rows in development.items()}
        grid_winners = {}
        for joint in JOINTS:
            choices = [name for name in scores if (name.startswith(joint + "_") or name == "hardware_baseline")
                       and scores[name] is not None]
            grid_winners[joint] = min(choices, key=scores.get)
        combined = {j: grid[grid_winners[j]][j] for j in JOINTS}
        if combined not in grid.values():
            grid["combined_grid_winners"] = combined
            result = evaluate(pool, {"combined_grid_winners": combined}, DEVELOPMENT, .0005, log)
            development.update(result)
            scores["combined_grid_winners"] = score(result["combined_grid_winners"], base)
        ranked = sorted((name for name, value in scores.items() if value is not None), key=scores.get)
        winner = ranked[0]
        selected = {name: grid[name] for name in ("hardware_baseline", winner)}
        (out / "Selection.json").write_text(json.dumps(dict(winner=winner, gains=grid[winner],
            baseline_rank=ranked.index("hardware_baseline") + 1, scores=scores,
            near_best=[name for name in ranked if scores[name] <= 1.05 * scores[winner]],
            grid_winners=grid_winners), indent=2) + "\n", encoding="utf-8")
        evaluation = evaluate(pool, selected, EVALUATION, .0005, log)
        timing = evaluate(pool, selected, EVALUATION, .00025, log)
    summary = dict(selected=winner, gains=grid[winner], baseline_rank=ranked.index("hardware_baseline") + 1,
                   candidate_count=len(grid), admissible_count=len(ranked), scores=scores,
                   evaluation=evaluation, timing_check=timing)
    (out / "Summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    table = [dict(candidate=name, score=scores[name], **{
        f"{joint}_{gain}": value for joint in JOINTS
        for gain, value in zip(("kp", "ki", "kd"), gains[joint])
    }) for name, gains in grid.items()]
    with (out / "Gain_Candidates.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=table[0].keys())
        writer.writeheader()
        writer.writerows(table)
    render(out, grid, scores, grid_winners, winner, evaluation)
    print("Selected", winner, grid[winner], "output", out, flush=True)


if __name__ == "__main__":
    main()
