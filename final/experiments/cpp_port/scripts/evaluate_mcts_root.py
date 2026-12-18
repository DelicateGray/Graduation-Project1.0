"""Verify the issued UCT trajectory against an offline exact oracle.

The evaluator runs the production policy in closed loop. At selected instants
it replays the issued sequence and evaluates the same observations with a
width-50 beam and exact DFS. Only the online UCT decision drives the vehicle.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import statistics
import subprocess
from pathlib import Path


EXPERIMENTS = Path(__file__).resolve().parents[2]
CASES = {
    "CH5_S1-dense_joint_run1": (8.5, 13, 21, 22.5),
    "CH5_CI-6_joint_run1": (3, 3.5, 4, 4.5, 5, 5.5, 6, 6.5, 7, 8, 10, 12),
    "CH5_CI-7_joint_run1": (3, 3.5, 4, 4.5, 5, 5.5, 6, 6.5, 7, 8, 10, 12),
}

def parse_trace(path: Path, case: str) -> list[dict]:
    rows = []
    uct, issued = {}, {}
    legacy = {}
    bounds = {}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith(("[UCT] ", "[MCTS] ")):
            entry = dict(item.split("=", 1) for item in line.split()[1:] if "=" in item)
            if "t" in entry:
                (uct if line.startswith("[UCT] ") else issued)[float(entry["t"])] = entry
        if line.startswith("[BOUNDS] "):
            entry = dict(item.split("=", 1) for item in line.split()[1:])
            bounds[float(entry["t"])] = entry
        if line.startswith("[OFFLINE_ROOT] "):
            row = dict(item.split("=", 1) for item in line.split()[1:])
            if row.get("version") not in ("2", "3", "4"):
                raise ValueError(f"{path}: unsupported trace version; rerun the current evaluator")
            row["case"] = case
            rows.append(row)
        match = re.match(r"\[LEGACY\] t=([\d.]+) chosen=(-?\d+) y_end=([-\d.]+)", line)
        if match:
            legacy[float(match[1])] = (match[2], match[3])
    for row in rows:
        has_sample = int(row["sample_n"]) > 0
        exact, selected, replay = (float(row[name]) for name in ("exact_J", "sample_J", "replay_J"))
        has_optimum = int(row["exact_action"]) >= 0
        proven = row["proven_infeasible"] == "1"
        errors = []
        if any(math.isnan(v) for v in (exact, selected, replay)):
            errors.append("NaN return")
        if has_optimum != math.isfinite(exact) or (not has_optimum and exact != -math.inf):
            errors.append("invalid exact reference")
        tol = 1e-8 * max(1.0, abs(exact) if has_optimum else 0.0)
        if has_sample:
            if (not has_optimum or row["replay_ok"] != "1"
                    or int(row["sample_action"]) < 0 or selected > exact + tol
                    or int(row["sample_n"]) != int(row["H"])
                    or not math.isfinite(selected)
                    or not math.isclose(selected, replay, rel_tol=1e-9, abs_tol=1e-9)):
                errors.append("decision did not replay to its reported return")
        elif selected != -math.inf or int(row["sample_action"]) >= 0 or row["replay_ok"] != "0":
            errors.append("decision without a complete path")
        if proven and has_optimum:
            errors.append("incorrect infeasibility report")
        if row["version"] == "4":
            t = float(row["t"])
            online = uct.get(t, {})
            if (online.get("decision") != row["sample_action"]
                    or online.get("decision_J") != row["sample_J"]
                    or online.get("status") != ("feasible" if has_sample else "infeasible" if proven else "budget")):
                errors.append("online UCT trace disagrees with sampled decision")
            for key in ("status", "iterations", "budget", "successful", "frozen", "nodes"):
                row[key] = online.get(key, "")
            if has_sample != (t in issued) or (has_sample and issued.get(t, {}).get("chosen") != row["sample_action"]):
                errors.append("issued action disagrees with UCT decision")
        else:
            check_archived_certificate(row, bounds[float(row["t"])], legacy[float(row["t"])], errors)
        beam = float(row["beam_J"])
        if math.isnan(beam) or beam > exact + tol or ((int(row["beam_action"]) >= 0) != math.isfinite(beam)):
            errors.append("invalid feasible beam baseline")
        row["regret"] = exact - selected if has_sample and has_optimum else None
        row["exact_action_match"] = (int(row["sample_action"]) == int(row["exact_action"])
                                     if has_sample and has_optimum else None)
        row["missed_feasible_path"] = has_optimum and not has_sample
        row["verification_errors"] = " | ".join(errors)
    return rows


def check_archived_certificate(row, evidence, legacy, errors):
    """Validate the extra planner certificate recorded only in archived v2/v3 traces."""
    for key in ("status", "budget", "iterations", "nodes", "frozen", "discovery_depth"):
        row[key] = evidence[key]
    row["legacy_action"], row["legacy_y_end"] = legacy
    has_sample = int(row["sample_n"]) > 0
    if row["version"] == "2":
        row.update(witness_action=row["sample_action"], witness_n=row["sample_n"],
                   lower=row["sample_J"], witness_replay_J=row["replay_J"],
                   decision_source="bounded" if has_sample else "none",
                   decision_matches_witness=str(int(has_sample)),
                   decision_first_action_proven=str(int(row["status"] in ("first_action_proven", "sequence_proven"))),
                   decision_sequence_proven=str(int(row["status"] == "sequence_proven")))
    else:
        for key in ("decision_source", "decision_matches_witness", "decision_first_action_proven",
                    "decision_sequence_proven"):
            row[key] = evidence[key]
    exact, selected, lower, upper, witness_replay = (float(row[name]) for name in
            ("exact_J", "sample_J", "lower", "upper", "witness_replay_J"))
    has_witness = int(row["witness_n"]) > 0
    has_optimum = int(row["exact_action"]) >= 0
    tol = 1e-8 * max(1.0, abs(exact) if has_optimum else 0.0)
    if any(math.isnan(v) for v in (lower, upper, witness_replay)):
        errors.append("NaN certificate return or bound")
    if has_witness:
        if (not has_optimum or int(row["witness_n"]) != int(row["H"]) or not math.isfinite(lower)
                or not math.isclose(lower, witness_replay, rel_tol=1e-9, abs_tol=1e-9)):
            errors.append("missing complete replayable witness for lower bound")
    elif lower != -math.inf or int(row["witness_action"]) >= 0:
        errors.append("finite lower bound without a certificate witness")
    if has_sample and (not has_witness or selected > lower + tol):
        errors.append("decision exceeds the best feasible witness")
    if row["decision_sequence_proven"] == "1" and (not has_sample or abs(selected - exact) > tol):
        errors.append("certified decision differs from exact optimum")
    if row["proven_infeasible"] == "1" and upper != -math.inf:
        errors.append("invalid infeasibility proof")
    if not (lower <= exact + tol and exact <= upper + tol):
        errors.append("exact value outside certified bounds")
    row["witness_regret"] = exact - lower if has_witness and has_optimum else None


def compare_baseline_trajectory(baseline: Path, offline: Path) -> dict:
    if not baseline.exists():
        return {"available": False}
    columns = ("t", "ego_x", "ego_y", "ego_yaw", "ego_vx", "ego_vy", "ego_r",
               "delta_rad", "T_fl", "T_fr", "T_rl", "T_rr", "solver_status", "plan_a0")
    with baseline.open(newline="", encoding="utf-8-sig") as first:
        baseline_rows = list(csv.DictReader(first))
    with offline.open(newline="", encoding="utf-8-sig") as second:
        offline_rows = list(csv.DictReader(second))
    mismatches = 0
    maximum = 0.0
    for before, after in zip(baseline_rows, offline_rows):
        for column in columns:
            difference = abs(float(before[column]) - float(after[column]))
            maximum = max(maximum, difference)
            mismatches += difference > 1e-9
    return {
        "available": True,
        "baseline_rows": len(baseline_rows),
        "offline_rows": len(offline_rows),
        "mismatched_values": mismatches,
        "max_absolute_difference": maximum,
        "identical": len(baseline_rows) == len(offline_rows) and mismatches == 0,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, default=EXPERIMENTS / "out/build/vscode/evaluate_mcts_root.exe")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--baseline-dir", type=Path, help="Check physical trajectory parity with this dataset")
    parser.add_argument("--budget", type=int, help="UCT iterations per cycle; zero evaluates each constant-action "
                                                   "baseline (default: planner setting)")
    parser.add_argument("--reuse-existing", action="store_true", help="Verify previously recorded search logs")
    args = parser.parse_args()
    if args.budget is not None and args.budget < 0:
        parser.error("--budget must be nonnegative")
    if args.out is None:
        suffix = "default" if args.budget is None else str(args.budget)
        archive = EXPERIMENTS / "results_cpp/root_eval"
        args.out = archive / f"uct_frozen_edges_{suffix}"
        if args.reuse_existing and not args.out.is_dir():
            previous = archive / f"uct_offline_{suffix}"
            args.out = previous if previous.is_dir() else archive / f"bounded_offline_{suffix}"
    args.out.mkdir(parents=True, exist_ok=True)
    rows = []
    parity = {}
    for case, times in CASES.items():
        case_dir = args.out / case
        case_dir.mkdir(parents=True, exist_ok=True)
        if not args.reuse_existing:
            env = os.environ.copy()
            env["RP_MCTS_TRACE"] = "1"
            env["RP_MCTS_OFFLINE_TIMES"] = ",".join(str(t) for t in times)
            if args.budget is None:
                env.pop("RP_MCTS_OFFLINE_BUDGET", None)
            else:
                env["RP_MCTS_OFFLINE_BUDGET"] = str(args.budget)
            with (case_dir / "stdout.log").open("w", encoding="utf-8") as stdout:
                with (case_dir / "trace.log").open("w", encoding="utf-8") as stderr:
                    subprocess.run(
                        [str(args.exe.resolve()), "--suite", "ch5", "--case", case,
                         "--plant", "bicycle", "--out", str(case_dir.resolve()), "--save-traj"],
                        env=env, stdout=stdout, stderr=stderr, check=True,
                    )
        case_rows = parse_trace(case_dir / "trace.log", case)
        if sorted(float(row["t"]) for row in case_rows) != sorted(times):
            raise RuntimeError(f"{case}: missing, duplicate or unexpected snapshot")
        rows.extend(case_rows)
        baseline_dir = args.baseline_dir
        if baseline_dir is None and case_rows[0]["version"] != "4":
            archive = EXPERIMENTS / "results_cpp/root_eval"
            baseline_dir = (archive / "proof_baseline_20261202" if case_rows[0]["version"] == "3"
                            else archive / "baseline_ch5")
        if baseline_dir is not None:
            trajectory = Path("traj") / f"{case}.csv"
            baseline = baseline_dir / trajectory
            if not baseline.is_file():
                baseline = baseline_dir / case / trajectory
            parity[case] = compare_baseline_trajectory(baseline, case_dir / trajectory)
        print(f"{case}: {len(case_rows)} comparison frames", flush=True)

    with (args.out / "root_comparison.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)
    regrets = [row["regret"] for row in rows if row["regret"] is not None]
    errors = [[r["case"], r["t"], r["verification_errors"]] for r in rows if r["verification_errors"]]
    summary = {
        "frames": len(rows),
        "reference": "feasible width-50 beam and exact DFS with nonpositive remaining-return bound",
        "verified_optimal_samples": sum(
            r["regret"] is not None and abs(r["regret"]) <= 1e-8 * max(1, abs(float(r["exact_J"])))
            for r in rows
        ),
        "first_action_matches": sum(r["exact_action_match"] is True for r in rows),
        "missed_feasible_paths": sum(r["missed_feasible_path"] for r in rows),
        "frames_proven_infeasible": sum(r["proven_infeasible"] == "1" for r in rows),
        "regret_median": statistics.median(regrets) if regrets else None,
        "regret_max": max(regrets) if regrets else None,
        "verification_errors": errors,
    }
    archived = [r for r in rows if r["version"] != "4"]
    if archived:
        summary.update(
            online_sequence_certificates=sum(r["decision_sequence_proven"] == "1" for r in archived),
            online_first_action_only_certificates=sum(r["decision_first_action_proven"] == "1"
                                                     and r["decision_sequence_proven"] == "0" for r in archived),
            witness_sequence_certificates=sum(r["status"] == "sequence_proven" for r in archived),
            decisions_matching_best_witness=sum(r["decision_matches_witness"] == "1" for r in archived),
            decisions_from_proof_fallback=sum(r["decision_source"] == "proof" for r in archived),
            winner_discovered_after_root=sum(int(r["discovery_depth"]) > 1 for r in archived))
    if parity:
        summary["legacy_trajectory_parity" if len(archived) == len(rows) else "trajectory_parity"] = parity
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if not errors and all(p.get("identical") for p in parity.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
