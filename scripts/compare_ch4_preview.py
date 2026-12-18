"""Compare matched LANE-reference CBF runs, including the source of the applied control."""

import argparse
import json
import math
from pathlib import Path

from assess_ch4_kernel import assess
from run_ch4_kernel_validation import SOURCES, read_csv, write_csv


def cases(root, method):
    found = {}
    for path in sorted(root.rglob("metrics_ch4kernel_bicycle.csv")):
        for metric in read_csv(path):
            if metric["method"] != method:
                continue
            key = (metric["scenario"], int(metric["run_id"]))
            if key in found:
                raise ValueError(f"Duplicate {method} case {key} under {root}")
            found[key] = (path.parent, metric)
    if not found:
        raise ValueError(f"No {method} cases under {root}")
    return found


def first_time(rows, predicate):
    return next((float(row["t"]) for row in rows if predicate(row)), None)


def load_case(entry):
    folder, metric = entry
    key, score = assess(folder, metric)
    name = metric["name"]
    config = json.loads((folder / (name + ".scenario.json")).read_text(encoding="utf-8"))
    rows = read_csv(folder / "traj" / (name + ".csv"))
    return key, config, score, rows


def first_control_difference(base, preview):
    first = None
    wheels = ("T_fl", "T_fr", "T_rl", "T_rr")
    for a, b in zip(base[:-1], preview[:-1]):
        if a["t"] != b["t"]:
            raise ValueError("Time bases differ between paired trajectories")
        steer_diff = abs(math.degrees(float(a["delta_rad"]) - float(b["delta_rad"])))
        torque_diff = max(abs(float(a[w]) - float(b[w])) for w in wheels)
        if first is None and (steer_diff >= 0.1 or torque_diff >= 25):
            first = (float(a["t"]), SOURCES[int(a["control_source"])], SOURCES[int(b["control_source"])])
    return first or (None, None, None)


def summarize(score, rows, difference, parallel_control):
    fields = ("scenario", "run_id", "method", "seed", "min_gap_m", "collision_obb", "stopped_early",
              "first_min_gap_s", "min_gap_actor_slot", "first_obb_contact_s",
              "v_min_kmh", "v_min_before_contact_kmh", "first_speed_drop_10kmh_s",
              "max_abs_delta_y_m", "first_brake_command_s", "first_brake_source",
              "first_supervised_s", "first_supervised_source", "solver_nonzero", "fault_stop_frames",
              "mpc_ms_max", "A1_pass", "A2_pass", "A3_pass", "A4_pass")
    result = {k: score.get(k) for k in fields}
    if parallel_control:
        y0 = float(rows[0]["a1_y"])
        if any(r["a1_valid"] != "1" or abs(float(r["a1_y"]) - y0) > 1.e-4
               or abs(float(r["a1_vy"])) > 1.e-4 for r in rows):
            raise ValueError(f"{score['name']}: expected the side vehicle to stay in its lane")
        result["A3_pass"] = None
        result["A1_pass"] = int(score["max_abs_delta_y_m"] <= 0.1 and score["v_min_kmh"] >= 59)
    applied = rows[:-1]
    solved = [r for r in applied if r["barrier_valid"] == "1"]
    binding = lambda r: float(r["barrier_max_binding_dual"]) > 1.e-4
    # Using the maximum slack across all rows gives a lower bound even when
    # the largest slack and the most negative residual belong to different rows.
    deficit = [(max(0.0, -float(r["barrier_min_residual"]) - float(r["barrier_max_lower_slack"])),
                float(r["t"])) for r in solved]
    worst, when = max(deficit, key=lambda item: item[0], default=(None, None))
    result.update(
        barrier_valid_frames=len(solved),
        first_binding_s=first_time(solved, binding),
        first_binding_pure_mpc_s=first_time(solved, lambda r: r["control_source"] == "0" and binding(r)),
        first_soft_violation_s=first_time(solved, lambda r: float(r["barrier_max_lower_slack"]) > 1.e-4),
        max_lower_slack=max((float(r["barrier_max_lower_slack"]) for r in solved), default=None),
        nonlinear_deficit_lower_bound=worst,
        worst_deficit_time_s=when if worst and worst > 1.e-4 else None,
        first_fault_stop_s=first_time(applied, lambda r: r["control_source"] == "4"),
        first_independent_brake_s=first_time(applied, lambda r: r["control_source"] in ("2", "3")),
        first_actuator_difference_s=difference[0],
        base_source_at_difference=difference[1], preview_source_at_difference=difference[2],
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("preview", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--parallel-control", action="store_true",
                        help="Verify the side vehicle stays in lane and score interference instead of cut-in braking.")
    args = parser.parse_args()
    baseline = cases(args.baseline, "full_k2")
    preview = cases(args.preview, "full_preview")
    if baseline.keys() != preview.keys():
        raise ValueError(f"Unmatched cases: {sorted(baseline.keys() ^ preview.keys())}")
    output = []
    fixed = ("planner_mode", "controller_mask", "prediction_mode", "road_half_width_m",
             "road_comfort_half_width_m", "road_comfort_weight", "obstacle_risk_objective",
             "time_tau_s", "mcts_iterations")
    for case in sorted(baseline):
        ka, ca, sa, ra = load_case(baseline[case])
        kb, cb, sb, rb = load_case(preview[case])
        if ka != kb or any(ca[k] != cb[k] for k in fixed):
            raise ValueError(f"Inputs or fixed settings differ for {case}")
        difference = first_control_difference(ra, rb)
        output.extend((summarize(sa, ra, difference, args.parallel_control),
                       summarize(sb, rb, difference, args.parallel_control)))
    write_csv(args.out, output, list(output[0]))
    print(f"{len(output) // 2} matched cases written to {args.out}")


if __name__ == "__main__":
    main()
