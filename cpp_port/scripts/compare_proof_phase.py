"""Compare proof-phase budgets, runs and physical trajectory hashes from local artifacts."""
import argparse
import csv
import hashlib
import json
import re
import statistics
from collections import defaultdict
from pathlib import Path


TIMINGS = {"wall_s", "mpc_ms_mean", "mpc_ms_max", "mpc_ms_p95",
           "plan_ms_mean", "plan_ms_max", "pred_ms_mean"}


def records(path):
    with path.open(encoding="utf-8-sig", newline="") as file:
        return list(csv.DictReader(file))


def trajectory(path):
    raw = hashlib.sha256(path.read_bytes()).hexdigest()
    digest = hashlib.sha256()
    with path.open(encoding="utf-8-sig", newline="") as file:
        table = csv.DictReader(file)
        fields = [key for key in table.fieldnames if key != "solve_ms"]
        digest.update((",".join(fields) + "\n").encode())
        count = 0
        for row in table:
            count += 1
            digest.update((",".join(row[k] for k in fields) + "\n").encode())
    return dict(rows=count, raw_sha256=raw, physical_sha256=digest.hexdigest())


def search_diagnostics(path):
    # The CarSim runner merges buffered stdout and stderr into one file.
    # Remove its separate stdout summary, which can interrupt a planner trace line.
    log = path.read_text(encoding="utf-8", errors="replace")
    log = re.sub(r"\[safety\] stage=\d+\n|=== rp_sim_runner [^\n]*? ===\n|"
                 r"\[1/1\] [^\n]*?wall=[\d.]+s\n|=== Summary: [^\n]*? ===\n", "", log)
    def tagged(tag):
        return [dict(part.split("=", 1) for part in line.split()[1:])
                for line in log.splitlines() if line.startswith(tag + " ")]

    proofs = tagged("[PROOF]")
    all_bounds = tagged("[BOUNDS]")
    bounds = {row["t"]: row for row in all_bounds if int(row.get("proof_edges", 0)) > 0}
    if len(bounds) != len(proofs):
        raise ValueError(f"Unmatched proof and bounds records: {path}")
    for row in proofs:
        bound = bounds[row["t"]]
        if any(row[k] != bound["proof_" + k] for k in ("edges", "complete", "improved")):
            raise ValueError(f"Proof diagnostic does not match root bounds: {path}, t={row['t']}")
    return proofs, all_bounds


def defined_mean(values):
    return statistics.mean(values) if values else None


def pair(old_case, new_case):
    old, new = [records(next(d.glob("metrics_*.csv")))[0] for d in (old_case, new_case)]
    if old["name"] != new["name"]:
        raise ValueError(f"Unpaired cases: {old_case}, {new_case}")
    name = old["name"]
    old_trace, new_trace = [trajectory(d/"traj"/(name+".csv")) for d in (old_case, new_case)]
    differences = {k: [old[k], new[k]] for k in old if k not in TIMINGS and old[k] != new[k]}
    return {
        "case": name, "off": old, "on": new, "metrics_differences_excluding_timing": differences,
        "off_trace": old_trace, "on_trace": new_trace,
        "equal_except_solve_ms": old_trace["physical_sha256"] == new_trace["physical_sha256"],
    }


def save(path, result):
    path.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True, help="root_eval directory")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--carsim-on", type=Path)
    parser.add_argument("--carsim-off", type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    base = args.root/"proof_baseline_20261202"
    original = records(base/"root_comparison.csv")
    snapshot_results = {}
    for budget in (0, 400, 600, 720, 1000):
        directory = args.root/f"proof_on_{budget}_20261203"
        if not (directory/"summary.json").is_file():
            continue
        summary = json.loads((directory/"summary.json").read_text(encoding="utf-8"))
        comparison = records(directory/"root_comparison.csv")
        if [(r["case"], r["t"]) for r in comparison] != [(r["case"], r["t"]) for r in original]:
            raise ValueError(f"Snapshot set changed: {directory}")
        differences = []
        for old, new in zip(original, comparison):
            columns = {k: [old[k], new[k]] for k in old if k not in {"dfs_ms", "beam_ms"} and old[k] != new[k]}
            if columns:
                differences.append(dict(case=old["case"], t=old["t"], columns=columns))
        proofs = [dict(case=path.parent.name, **record) for path in sorted(directory.glob("*/trace.log"))
                  for record in search_diagnostics(path)[0]]
        used = [row for row in proofs if int(row["edges"]) > 0]
        trajectories = []
        for case in sorted({r["case"] for r in comparison}):
            before, after = [trajectory(d/case/"traj"/(case+".csv")) for d in (base, directory)]
            trajectories.append(dict(case=case, off=before, on=after,
                                     equal_except_solve_ms=before["physical_sha256"] == after["physical_sha256"]))
        snapshot_results[budget] = {
            "summary": summary, "differences_excluding_timing": differences,
            "proofs": used, "trigger_ms_mean": defined_mean([float(r["ms"]) for r in used]),
            "trajectories": trajectories,
        }
    save(args.out/"snapshot_comparison.json", snapshot_results)
    closed = args.root/"proof_closed_loop_20261202"
    closed_results = []
    for path in sorted((closed/"off").iterdir()):
        new = closed/"on720"/path.name
        metrics = list(new.glob("metrics_*.csv"))
        if not metrics or not records(metrics[0]):
            continue
        case = pair(path, new)
        case["proofs"], _ = search_diagnostics(new/"console.log")
        closed_results.append(case)
    save(args.out/"closed_loop_comparison.json", closed_results)
    if args.carsim_on and args.carsim_off:
        carsim = []
        frames = []
        for stamp in sorted((args.carsim_on/"runs").glob("*/*/execution.json")):
            state = json.loads(stamp.read_text(encoding="utf-8"))
            if not state["verified"]:
                continue
            path = stamp.parent
            result = pair(args.carsim_off/path.relative_to(args.carsim_on), path)
            result["suite"] = state["suite"]
            proofs, bounds = search_diagnostics(path/"runner.log")
            proofs_by_time = {p["t"]: p for p in proofs}
            for row in bounds:
                proof = proofs_by_time.get(row["t"], {})
                frames.append(dict(
                    suite=state["suite"], case=result["case"], scenario=result["on"]["scenario"],
                    method=result["on"]["method"], run_id=result["on"]["run_id"], t=row["t"],
                    phase_a_sequence_proven=int(row["status"] == "sequence_proven" and not proof),
                    final_status=row["status"], phase_a_lower=proof.get("phase0_lower", row["lower"]),
                    phase_a_upper=proof.get("phase0_upper", row["upper"]), final_lower=row["lower"],
                    final_upper=row["upper"], proof_edges=row["proof_edges"],
                    proof_complete=row["proof_complete"], proof_improved=row["proof_improved"],
                    proof_ms=proof.get("ms", ""),
                ))
            result["mcts_searches"] = len(bounds)
            result["phase_a_sequence_proven"] = sum(
                r["status"] == "sequence_proven" and r["proof_edges"] == "0" for r in bounds)
            result["sequence_proven"] = sum(r["status"] == "sequence_proven" for r in bounds)
            result["infeasible"] = sum(r["status"] == "infeasible" for r in bounds)
            result["proof_invocations"] = len(proofs)
            result["proof_completed"] = sum(r["complete"] == "1" for r in proofs)
            result["strict_updates"] = [r for r in proofs if r["improved"] == "1"]
            carsim.append(result)
        save(args.out/"carsim_comparison.json", carsim)
        if frames:
            with (args.out/"carsim_search_frames.csv").open("w", newline="", encoding="utf-8-sig") as file:
                writer = csv.DictWriter(file, fieldnames=list(frames[0]))
                writer.writeheader()
                writer.writerows(frames)
        groups = defaultdict(list)
        for case in carsim:
            groups[case["suite"]].append(case)
        aggregate = {}
        for suite, cases in groups.items():
            observed = [r for r in frames if r["suite"] == suite]
            times = [float(r["proof_ms"]) for r in observed if r["proof_ms"]]
            aggregate[suite] = dict(
                verified_runs=len(cases), mcts_closed_loops=sum(c["mcts_searches"] > 0 for c in cases),
                changed_physical_trajectories=sum(not c["equal_except_solve_ms"] for c in cases),
                replans_with_mcts=len(observed),
                phase_a_sequence_proven=sum(r["phase_a_sequence_proven"] for r in observed),
                final_sequence_proven=sum(r["final_status"] == "sequence_proven" for r in observed),
                proof_calls=len(times), proof_complete=sum(int(r["proof_complete"]) for r in observed),
                proof_improved=sum(int(r["proof_improved"]) for r in observed),
                proof_ms_mean=defined_mean(times), proof_ms_max=max(times) if times else None,
            )
        save(args.out/"carsim_summary.json", aggregate)


if __name__ == "__main__":
    main()
