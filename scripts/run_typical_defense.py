"""Run the engineering-defined chapter 3, 4, 5 and baseline CarSim experiments."""
import argparse
import csv
import hashlib
import json
import math
import msvcrt
import os
import re
import shutil
import statistics
import subprocess
import tempfile
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import run_scenario_v2 as batch


TRAFFIC = ("CI-01", "CO-01", "LC-01", "DN-01", "BS-01", "CH-01")
EMERGENCY = {
    "CI-7": ("full", "ellipse", "tracking", "risk_cost_only", "cbf_only"),
    "BR-02": ("full", "cbf_only", "tracking"),
    "BS-01": ("full", "cbf_only"),
}
SUITES = {
    "v2ch3": {s: ("MCTS", "DP") for s in TRAFFIC},
    "v2ch4": EMERGENCY,
    "v2ch5": {s: ("joint", "joint_cbf", "ch3only", "ch4only") for s in TRAFFIC},
    "v2base": {s: ("mcts", "dp", "idm_mobil", "frenet") for s in TRAFFIC},
}
TRACES = ("CH4_BR-02_full_run2", "CH5_CO-01_joint_run2", "CH5_DN-01_joint_run2",
          "CH3_CO-01_MCTS_run3", "CH3_CO-01_DP_run3", "CH4_CI-7_full_run2")
FIELDS = ("min_gap_m", "min_ttc_s", "dx_m", "v_mean_kmh", "jerk_rms", "plan_ms_mean",
          "mpc_ms_mean", "infeasible_ratio", "risk_exposure", "max_abs_y", "min_thw_s")


def write_csv(path, rows):
    temp = path.with_suffix(".writing")
    with temp.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    temp.replace(path)


def check_events(row):
    scenario = row["scenario"]
    actors = row["actors"].split("|")
    geometry = [actor.split("@")[0].split(":") for actor in actors]
    if scenario in ("BS-01", "CH-01"):
        rear, front = geometry[:2]
        target_lane = all(actor[7] == "1" and float(actor[13]) == 0 for actor in (rear, front))
        same_side = float(rear[3]) == float(front[3])
        interval = float(rear[8]) - float(front[8])
        valid = target_lane and same_side == (scenario == "CH-01") and math.isclose(
            interval, 2.5 if scenario == "CH-01" else 0.0, abs_tol=1e-8)
    elif scenario == "BR-02":
        speed_event = actors[0].split("@")[1].split(":")
        valid = float(speed_event[2]) == 5.0
    elif scenario == "CI-7":
        actor = geometry[0]
        valid = actor[7] == "2" and float(actor[9]) == 20.0 and float(actor[14]) == 0.5
    else:
        return
    if not valid:
        raise ValueError(f"Unexpected engineering event in {row['name']}")


def cases_for_run(root, exe):
    folder = root / "manifests"
    folder.mkdir(parents=True, exist_ok=True)
    cases = []
    paired = {}
    for suite, matrix in SUITES.items():
        path = folder / (suite + ".csv")
        subprocess.run([exe, "--typical", "--suite", suite, "--plant", "carsim",
                        "--manifest", path], check=True)
        rows = batch.records(path)
        repeats = range(1, 6 if suite == "v2base" else 4)
        expected = {(s, m, r) for s, methods in matrix.items() for m in methods for r in repeats}
        actual = {(r["scenario"], r["method"], int(r["run_id"])) for r in rows}
        if actual != expected or len(rows) != len(expected):
            raise ValueError(f"Unexpected case matrix in {suite}")
        for row in rows:
            check_events(row)
            key = (row["scenario"], row["run_id"])
            inputs = tuple(row[k] for k in ("planner_seed", "actors", "route", "ego_x_m", "ego_y_m",
                                             "ego_v_mps", "mu", "parameter_source"))
            if (paired.setdefault(key, inputs) != inputs or
                    "engineering" not in row["parameter_source"]):
                raise ValueError(f"Engineering scenario input or pairing mismatch in {row['name']}")
            cases.append((suite, row))
    return cases


def metrics_row(root, suite, case):
    rows = batch.records(root / "runs" / suite / case["name"] / f"metrics_{suite}_carsim.csv")
    if len(rows) != 1 or rows[0]["name"] != case["name"]:
        raise ValueError(f"Metrics missing: {case['name']}")
    return {"suite": suite, **rows[0]}


def publish(root, results):
    rows = sorted(results, key=lambda r: (r["suite"], r["scenario"], r["method"], int(r["run_id"])))
    if not rows:
        return
    write_csv(root / "metrics.csv", rows)
    groups = defaultdict(list)
    for row in rows:
        groups[(row["suite"], row["scenario"], row["method"])].append(row)
    summary = []
    for (suite, scenario, method), group in groups.items():
        item = dict(suite=suite, scenario=scenario, method=method, runs=len(group))
        for key in ("success", "collision", "offroad"):
            item[key] = sum(int(r[key]) for r in group)
        for key in FIELDS:
            values = [float(r[key]) for r in group if math.isfinite(float(r[key]))]
            item[key + "_mean"] = statistics.mean(values) if values else ""
        summary.append(item)
    write_csv(root / "summary.csv", summary)


def proof_settings(env):
    """Capture the effective Phase B setting used by the engineering batch."""
    enabled = str(env.get("RP_MCTS_PROOF", "")) == "1"
    if not enabled:
        return {"enabled": False}
    # C++ uses strtoll, rejects trailing characters and selects 4*iterations
    # for an absent, negative or out-of-range budget.
    raw = str(env.get("RP_MCTS_PROOF_EDGES", ""))
    value = raw.lstrip(" \t\n\r\v\f")
    budget = "auto"
    if re.fullmatch(r"[+-]?[0-9]+", value):
        digits = value.lstrip("+-").lstrip("0") or "0"
        if len(digits) <= 19 and (not value.startswith("-") or digits == "0"):
            parsed = int(digits)
            if parsed < 2**63:
                budget = parsed
    return {"enabled": True, "edge_budget": budget}


def run_batch(args, root):
    exe = args.exe.resolve()
    inputs = [exe, batch.TEMPLATE / "simfile.sim", batch.TEMPLATE / "carsim_input/Run_all.par",
              batch.TEMPLATE / "c_generated_code_5obs_footprint/acados_solver_cbf_mpc_model.h"]
    evidence = {str(path): batch.sha(path) for path in inputs}
    signature = hashlib.sha256(json.dumps([evidence, "engineering_typical", 3],
                                          sort_keys=True).encode()).hexdigest()
    model = root / "model.json"
    proof = proof_settings(os.environ)
    if model.exists():
        previous = json.loads(model.read_text(encoding="utf8"))
        if previous["signature"] != signature:
            raise ValueError("The model or executable changed; select a new output directory.")
        archived = previous.get("mcts_proof")
        if archived is None:
            # The first Phase B evaluation recorded its settings in a sidecar.
            sidecar = root / "proof-settings.json"
            archived = proof_settings(json.loads(sidecar.read_text(encoding="utf-8-sig")) if sidecar.exists() else {})
        if archived != proof:
            raise ValueError("MCTS proof settings differ from the saved batch; select a new output directory.")
    cases = cases_for_run(root, exe)
    counts = dict(Counter(suite for suite, _ in cases))
    batch.write_json(model, dict(signature=signature, sha256=evidence, plant="CarSim 2020.0",
        assembly="dongfeng", dynamics_step_s=0.001, controller_step_s=0.025, safety_stage=3,
        scenario_scope="engineering_typical", suite_counts=counts, max_parallel_cases=args.workers,
        mcts_proof=proof,
        parameter_source="Manually specified engineering constants (rp_sim_runner --typical)",
        paired_scene_seed=True, independent_of_dataset=True))
    print(f"Scheduled {counts}, {len(cases)} CarSim runs.", flush=True)
    # Complete the figures and Chapter 3/4 comparisons early; remaining groups are independent.
    order = {name: index for index, name in enumerate(TRACES)}
    cases.sort(key=lambda item: (order.get(item[1]["name"], len(order)), list(SUITES).index(item[0]),
                                 int(item[1]["run_id"]), item[1]["scenario"], item[1]["method"]))
    manager = batch.license_manager()
    try:
        with tempfile.TemporaryDirectory(prefix="rp_typical_carsim_") as tmp:
            staged = Path(tmp) / exe.name
            shutil.copy2(exe, staged)
            def run(job):
                return batch.execute(job, root, staged, signature, stage=3, engineering_typical=True)
            first = run(cases[0])
            if not first["verified"]:
                raise RuntimeError(first["reason"])
            results = [metrics_row(root, *cases[0])]
            publish(root, results)
            print(f"Preflight verified {first['name']}.", flush=True)
            failures = []
            with ThreadPoolExecutor(max_workers=args.workers) as pool:
                jobs = {pool.submit(run, job): job for job in cases[1:]}
                for future in as_completed(jobs):
                    job = jobs[future]
                    out = future.result()
                    if out["verified"]:
                        results.append(metrics_row(root, *job))
                        if len(results) <= 8 or len(results) % 6 == 0:
                            publish(root, results)
                            print(f"{len(results)}/{len(cases)} verified", flush=True)
                    else:
                        failures.append(job)
                        print(f"Retry queued: {out['name']}: {out['reason']}", flush=True)
            for job in failures:
                out = run(job)
                if not out["verified"]:
                    raise RuntimeError(f"{out['name']}: {out['reason']}")
                results.append(metrics_row(root, *job))
            publish(root, results)
            batch.audit_vehicle(root)
            print(f"Verified {len(results)}/{len(cases)}.", flush=True)
    finally:
        if manager and manager.poll() is None:
            manager.terminate()
            manager.wait(timeout=15)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8, choices=range(1, 9))
    parser.add_argument("--output", type=Path, help="Batch directory for runs or archived results to audit")
    parser.add_argument("--exe", type=Path, help="Path to the compiled simulation runner")
    parser.add_argument("--audit-only", action="store_true",
                        help="Verify the saved CarSim model, parameter deck and signature for each case")
    args = parser.parse_args()
    if args.exe is None:
        args.exe = batch.EXP / "out/build/typical20_release/rp_sim_runner.exe"
    if args.output is None:
        directory = "typical_defense" if args.audit_only else "typical_defense_20s"
        args.output = batch.EXP / "results_cpp" / directory
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=True)
    # The OS releases this byte-range lock if a run exits or is interrupted.
    with (root / ".batch.lock").open("a+b") as lock:
        lock.seek(0)
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError as exc:
            raise SystemExit(f"Another batch is writing to {root}") from exc
        if args.audit_only:
            model = json.loads((root / "model.json").read_text(encoding="utf8"))
            if model.get("scenario_scope") != "engineering_typical":
                raise ValueError("Expected an engineering-typical result directory")
            batch.audit_vehicle(root)
        else:
            run_batch(args, root)


if __name__ == "__main__":
    main()
