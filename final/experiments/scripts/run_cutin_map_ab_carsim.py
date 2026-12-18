"""Run a matched 20 s CarSim batch using a frozen current or early planning-map binary."""
import argparse
import csv
import hashlib
import json
import msvcrt
import os
import shutil
import subprocess
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import run_scenario_v2 as batch
import run_typical_defense as official


ROOT = batch.EXP / "results_cpp/cutin_map_ab_20s/carsim"
BUILDS = {"current": "typical20_release", "early": "cutin_early_map_ab"}
SCENES = ("CI-01", "BS-01", "CH-01")
SUITES = {
    "v2ch3": (SCENES, 18),
    "v2ch5": (SCENES, 36),
    "v2base": (SCENES, 60),
    "v2ch4": (("CI-7", "BS-01"), 21),
    "ch5": (("S5-mixed", "CI-6", "CI-7"), 36),
}
PROOF = dict(RP_MCTS_PROOF="1", RP_MCTS_PROOF_EDGES="720", RP_MCTS_TRACE="1", RP_SAFETY_STAGE="3")


def prepare(root, family):
    source = batch.EXP / "out/build" / BUILDS[family] / "rp_sim_runner.exe"
    (root / "bin").mkdir(exist_ok=True)
    frozen = root / "bin/rp_sim_runner.exe"
    if not frozen.is_file():
        shutil.copy2(source, frozen)
    if batch.sha(source) != batch.sha(frozen):
        raise RuntimeError("Existing archive contains a different executable")
    records = []
    (root / "manifests").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root) as temp:
        for suite, (scenes, count) in SUITES.items():
            path = Path(temp) / (suite + ".csv")
            subprocess.run([frozen, "--typical", "--suite", suite, "--manifest", path], check=True)
            cases = [r for r in batch.records(path) if r["scenario"] in scenes]
            if len(cases) != count or len({r["name"] for r in cases}) != count:
                raise ValueError(f"{suite}: unexpected case selection")
            if any(float(r["stop_time_s"]) != 20 for r in cases):
                raise ValueError(f"{suite}: expected 20 s")
            official.write_csv(root / "manifests" / (suite + ".csv"), cases)
            peers = ROOT / ("early" if family == "current" else "current") / "manifests" / (suite + ".csv")
            if peers.is_file() and cases != batch.records(peers):
                raise ValueError(f"{suite}: map variants received different traffic inputs")
            records.extend((suite, row) for row in cases)
    evidence = {str(p): batch.sha(p) for p in (source, batch.TEMPLATE/"simfile.sim",
                batch.TEMPLATE/"carsim_input/Run_all.par",
                batch.TEMPLATE/"c_generated_code_5obs_footprint/acados_solver_cbf_mpc_model.h")}
    digest = hashlib.sha256(json.dumps([evidence, records, PROOF], sort_keys=True).encode()).hexdigest()
    metadata = dict(signature=digest, sha256=evidence, map_family=family, scenario_scope="engineering_typical",
                    suite_counts={s:n for s,(_,n) in SUITES.items()}, primary_environment=PROOF,
                    supplement_environment="process defaults: proof disabled, safety stage 3",
                    dynamics_step_s=.001, controller_step_s=.025, stop_time_s=20,
                    plant="CarSim 2020.0", assembly="dongfeng")
    path = root / "model.json"
    if path.is_file() and json.loads(path.read_text(encoding="utf-8"))["signature"] != digest:
        raise ValueError("Existing runs belong to a different binary or inputs")
    batch.write_json(path, metadata)
    return frozen, records, digest


def driver(exe, suite, row, root, signature):
    name = row["name"]
    work = root / "runs" / suite / name
    work.mkdir(parents=True, exist_ok=True)
    stamp = work / "execution.json"
    if stamp.exists():
        prior = json.loads(stamp.read_text(encoding="utf-8"))
        if prior["signature"] != signature:
            raise ValueError(f"Conflicting case {name}")
        if prior["verified"] and prior.get("samples") == 801:
            return official.metrics_row(root, suite, row)
    env = {k:v for k,v in os.environ.items() if k not in PROOF}
    if suite != "ch5":
        env.update(PROOF)
    cmd = [exe, "--suite", suite, "--case", name, "--plant", "carsim", "--typical",
           "--sim-template", batch.TEMPLATE, "--out", work, "--keep-erd", "--viewer"]
    with (work/"runner.log").open("wb") as stdout, (work/"search.log").open("wb") as stderr:
        try:
            result = subprocess.run(cmd, stdout=stdout, stderr=stderr, env=env, timeout=600)
            rc = result.returncode
        except subprocess.TimeoutExpired:
            rc = 124
    verified = batch.verify_run(work, suite, name, signature, rc, 3)
    if verified["verified"]:
        try:
            trace = batch.records(work / "traj" / (name+".csv"))
            if len(trace)!=801 or any(abs(float(r["t"])-k*.025)>1e-5 for k,r in enumerate(trace)):
                raise ValueError("Expected 801 exact 25 ms vehicle samples on [0,20]")
            with (work / (name+".jsonl")).open(encoding="utf-8") as f:
                times=[json.loads(line)["t"] for line in f if line.strip()]
            if len(times)!=201 or any(abs(t-k*.1)>1e-5 for k,t in enumerate(times)):
                raise ValueError("Expected 201 exact 100 ms visualization frames on [0,20]")
            verified.update(samples=len(trace), replay_frames=len(times), plant="carsim", provenance="fresh_closed_loop")
        except (ValueError, OSError, KeyError) as exc:
            verified.update(verified=False, reason=str(exc))
    batch.write_json(stamp, verified)
    if not verified["verified"]:
        raise RuntimeError(f"{name}: {verified['reason']}")
    return official.metrics_row(root, suite, row)


def run_case(exe, job, root, signature):
    suite, row = job
    for attempt in range(2):
        try:
            return driver(exe, suite, row, root, signature)
        except RuntimeError as exc:
            if attempt:
                raise
            print(f"Retry {row['name']}: {exc}", flush=True)
            time.sleep(1)


def priority(job):
    suite, r = job
    # Start with all six types of cut-in and the risk-sensitive planners.
    method = r["method"].lower()
    priority_method = method in ("mcts", "joint", "full")
    return (int(r["run_id"]) != 1, not priority_method, suite == "v2base",
            int(r["run_id"]), list(SUITES).index(suite), r["scenario"], method)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("family", choices=BUILDS)
    cli.add_argument("--workers",type=int,default=4,choices=range(1,9))
    args=cli.parse_args()
    root = ROOT / args.family
    root.mkdir(parents=True, exist_ok=True)
    with (root/".batch.lock").open("a+b") as lock:
        lock.seek(0)
        msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        binary, cases, signature = prepare(root, args.family)
        manager = batch.license_manager()
        passed=[]; failures=[]
        with tempfile.TemporaryDirectory(prefix="cutin_ab_"+args.family+"_") as temp:
            staged=Path(temp)/binary.name
            shutil.copy2(binary,staged)
            with ThreadPoolExecutor(max_workers=args.workers) as pool:
                futures = {pool.submit(run_case,staged,job,root,signature):job for job in sorted(cases,key=priority)}
                for f in as_completed(futures):
                    suite,row=futures[f]
                    try:
                        passed.append(f.result())
                    except Exception as exc:
                        failures.append(str(exc))
                        print(f"Failed {row['name']}: {exc}", flush=True)
                        continue
                    official.publish(root, passed)
                    print(f"{len(passed)}/{len(cases)} complete {suite} {row['name']}", flush=True)
        if failures:
            raise RuntimeError("\n".join(failures))
        batch.audit_vehicle(root)
        print(f"{len(passed)} parameter decks, complete trajectories and visualization records verified",flush=True)
        # A license manager newly started for this pair is shared with the other arm.
        # Leave the shared manager alive, as in the interactive CarSim workflow.


if __name__ == "__main__":
    main()
