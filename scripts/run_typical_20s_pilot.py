"""Run and audit the 18 paired Chapter 3 CarSim pilot cases on the 20 s engineering timeline."""
import argparse
import hashlib
import json
import msvcrt
import os
import shutil
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import run_scenario_v2 as batch
import run_typical_defense as typical


SCENES = ("CI-01", "LC-01", "DN-01")
METHODS = ("MCTS", "DP")
SETTINGS = {"RP_MCTS_TRACE": "1", "RP_SAFETY_STAGE": "3"}


def manifest(root, exe):
    folder = root / "manifests"
    folder.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=folder) as temp:
        exported = Path(temp) / "v2ch3.csv"
        subprocess.run([exe, "--typical", "--suite", "v2ch3", "--plant", "carsim",
                        "--manifest", exported], check=True)
        cases = [r for r in batch.records(exported) if r["scenario"] in SCENES]
    expected = {(s, m, str(r)) for s in SCENES for m in METHODS for r in range(1, 4)}
    if len(cases) != 18 or {(r["scenario"], r["method"], r["run_id"]) for r in cases} != expected:
        raise ValueError("Expected exactly three scenarios, two methods and three seeds")
    pairs = {}
    for row in cases:
        if float(row["stop_time_s"]) != 20 or "engineering" not in row["parameter_source"]:
            raise ValueError(f"Incorrect timeline or parameter source: {row['name']}")
        inputs = {k: v for k, v in row.items() if k not in ("name", "method", "planner_mode")}
        if pairs.setdefault((row["scenario"], row["run_id"]), inputs) != inputs:
            raise ValueError(f"Unpaired method inputs: {row['name']}")
    typical.write_csv(folder / "v2ch3.csv", cases)
    return sorted(cases, key=lambda r: (METHODS.index(r["method"]), int(r["run_id"]),
                                        SCENES.index(r["scenario"])))


def simulate(exe, case, root, signature, settings):
    name = case["name"]
    work = root / "runs" / "v2ch3" / name
    work.mkdir(parents=True, exist_ok=True)
    stamp = work / "execution.json"
    if stamp.exists():
        prior = json.loads(stamp.read_text(encoding="utf-8"))
        if prior["signature"] != signature:
            raise ValueError(f"Conflicting run metadata: {name}")
        if prior["verified"]:
            return typical.metrics_row(root, "v2ch3", case)
    cmd = [exe, "--plant", "carsim", "--suite", "v2ch3", "--case", name, "--out", work,
           "--sim-template", batch.TEMPLATE, "--typical", "--save-traj", "--keep-erd", "--viewer"]
    with (work / "runner.log").open("wb") as stdout, (work / "search.log").open("wb") as stderr:
        result = subprocess.run(cmd, env={**os.environ, **settings}, stdout=stdout, stderr=stderr)
    verified = batch.verify_run(work, "v2ch3", name, signature, result.returncode, 3)
    if verified["verified"]:
        try:
            trajectory = batch.records(work / "traj" / (name + ".csv"))
            if len(trajectory) != 801 or any(abs(float(r["t"]) - k * .025) > 1e-5
                                             for k, r in enumerate(trajectory)):
                raise ValueError("Expected 801 control samples at 25 ms on [0,20] s")
            with (work / (name + ".jsonl")).open(encoding="utf-8") as recording:
                frames = [json.loads(line) for line in recording if line.strip()]
            if len(frames) != 201 or frames[-1]["t"] != 20:
                raise ValueError("Expected 201 viewer frames including the endpoint")
            search = (work / "search.log").read_text(encoding="utf-8", errors="replace")
            trace_tag = "[BOUNDS] t=" if settings.get("RP_MCTS_PROOF") == "1" else "[UCT] t="
            if case["method"] == "MCTS" and trace_tag not in search:
                raise ValueError("Missing MCTS diagnostics")
        except (OSError, ValueError, KeyError) as failure:
            verified.update(verified=False, reason=str(failure))
            batch.write_json(stamp, verified)
    if not verified["verified"]:
        raise RuntimeError(f"{name}: {verified['reason']}")
    return typical.metrics_row(root, "v2ch3", case)


def run(root, source):
    inputs = [source, batch.TEMPLATE / "simfile.sim", batch.TEMPLATE / "carsim_input/Run_all.par",
              batch.TEMPLATE / "c_generated_code_5obs_footprint/acados_solver_cbf_mpc_model.h"]
    evidence = {str(p): batch.sha(p) for p in inputs}
    model = root / "model.json"
    previous = json.loads(model.read_text(encoding="utf-8")) if model.exists() else None
    # Resume historical proof pilots only with their archived binary and signed settings.
    settings = (previous["environment"] if previous and previous.get("mcts_proof", {}).get("enabled")
                else SETTINGS)
    signature = hashlib.sha256(json.dumps([evidence, settings, SCENES, METHODS],
                                          sort_keys=True).encode()).hexdigest()
    if previous and previous["signature"] != signature:
        raise ValueError("Binary or pilot settings changed; select a new round directory")
    binary_dir = root / "bin"
    binary_dir.mkdir(exist_ok=True)
    frozen = binary_dir / source.name
    if not frozen.exists():
        shutil.copy2(source, frozen)
    if batch.sha(frozen) != evidence[str(source)]:
        raise ValueError("Archived binary does not match the requested pilot executable")
    cases = manifest(root, frozen)
    if previous is None:
        batch.write_json(model, dict(signature=signature, sha256=evidence, scenario_scope="engineering_typical",
            suite_counts={"v2ch3": 18}, parameter_scope=list(SCENES), plant="CarSim 2020.0", assembly="dongfeng",
            dynamics_step_s=.001, controller_step_s=.025, stop_time_s=20, safety_stage=3, max_parallel_cases=8,
            mcts_search="UCT with failed-edge freezing", environment=settings, viewer_decimation=4))
    manager = batch.license_manager()
    verified = []
    failures = []
    try:
        with tempfile.TemporaryDirectory(prefix="rp_pilot20_") as temp:
            staged = Path(temp) / source.name
            shutil.copy2(frozen, staged)
            with ThreadPoolExecutor(max_workers=8) as pool:
                jobs = {pool.submit(simulate, staged, case, root, signature, settings): case for case in cases}
                for future in as_completed(jobs):
                    try:
                        row = future.result()
                    except Exception as failure:
                        failures.append(str(failure))
                        print(f"Failed: {failure}", flush=True)
                        continue
                    verified.append(row)
                    typical.publish(root, verified)
                    print(f"{len(verified)}/18 verified: {row['name']}", flush=True)
    finally:
        if manager and manager.poll() is None:
            manager.terminate()
            manager.wait(timeout=15)
    if failures:
        raise RuntimeError("\n".join(failures))
    batch.audit_vehicle(root)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=True)
    with (root / ".batch.lock").open("a+b") as lock:
        lock.seek(0)
        msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        run(root, args.exe.resolve())


if __name__ == "__main__":
    main()
