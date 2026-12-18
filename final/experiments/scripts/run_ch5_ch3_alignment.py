"""Check Chapter 3 trajectory parity before comparing the two joint controllers."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[1]
SCENES = ("CO-01", "CI-01", "LC-01", "DN-01", "BS-01", "CH-01")
TIMING = {"solve_ms", "t_ctrl_ms"}


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as src:
        return list(csv.DictReader(src))


def write_csv(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def describe(exe, suite, case, plant, env):
    result = subprocess.run([str(exe), "--suite", suite, "--typical", "--case", case,
                             "--plant", plant, "--describe-case"],
                            capture_output=True, text=True, encoding="utf-8", check=True, env=env)
    return json.loads(result.stdout)


def compare_inputs(third, fifth):
    ignored = {"suite", "case", "method", "kernel_orientation", "input_profile"}
    a = {k: v for k, v in third.items() if k not in ignored}
    b = {k: v for k, v in fifth.items() if k not in ignored}
    if a != b:
        raise ValueError("Chapter 3 and ch3only effective inputs differ")


def trajectory_difference(left, right):
    if len(left) != len(right):
        raise ValueError("Different trajectory sample counts")
    fields = set(left[0]) & set(right[0]) - TIMING
    largest = 0.0
    for a, b in zip(left, right):
        for key in fields:
            x, y = float(a[key]), float(b[key])
            if x == y or (math.isnan(x) and math.isnan(y)):
                continue
            if not math.isfinite(x) or not math.isfinite(y):
                raise ValueError("Different nonfinite values in " + key)
            largest = max(largest, abs(x - y))
    return largest


def run_case(exe, suite, case, plant, dest, env, signature, expected):
    folder = dest / "runs" / suite / case
    folder.mkdir(parents=True, exist_ok=True)
    trace = folder / "traj" / (case + ".csv")
    metric = folder / ("metrics_" + suite + "_" + plant + ".csv")
    stamp = folder / "execution.json"
    config = folder / "configuration.json"
    if config.exists() and json.loads(config.read_text(encoding="utf-8")) != expected:
        raise ValueError("Different effective inputs in " + str(folder))
    config.write_text(json.dumps(expected, indent=2), encoding="utf-8")
    cached = json.loads(stamp.read_text(encoding="utf-8")) if stamp.exists() else {}
    if not cached.get("verified") or cached.get("signature") != signature:
        native = [str(exe), "--suite", suite, "--typical", "--case", case,
                  "--plant", plant, "--out", str(folder), "--save-traj", "--viewer"]
        if plant == "carsim":
            command = ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                       str(ROOT / "cpp_port/scripts/run_carsim.ps1"), "-ExePath", str(exe),
                       "-Suite", suite, "-Typical", "-Case", case, "-OutDir", str(folder),
                       "-SaveTraj", "-Viewer"]
        else:
            command = native
        print("Running " + case, flush=True)
        with (folder / "runner.log").open("wb") as log:
            result = subprocess.run(command, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT)
        if result.returncode:
            raise RuntimeError("Simulation failed, see " + str(folder / "runner.log"))
    rows, metrics = read_csv(trace), read_csv(metric)
    if len(metrics) != 1 or metrics[0]["name"] != case or metrics[0]["metrics_valid"] != "1":
        raise ValueError("Invalid metrics in " + str(folder))
    if len(rows) != 1201 or float(rows[-1]["t"]) != 30 or float(metrics[0]["t_end"]) != 30:
        raise ValueError("Incomplete 30 s trajectory in " + str(folder))
    recording = folder / (case + ".jsonl")
    with recording.open(encoding="utf-8") as src:
        frames = sum(1 for line in src if line.strip())
    if frames != 301:
        raise ValueError("Incomplete viewer recording in " + str(folder))
    stamp.write_text(json.dumps({"verified": True, "signature": signature, "name": case,
                                 "suite": suite, "plant": plant, "samples": len(rows),
                                 "replay_frames": frames}), encoding="utf-8")
    return rows, metrics[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plant", choices=("bicycle", "carsim"), required=True)
    parser.add_argument("--out", type=Path, default=ROOT / "results_cpp/ch5_ch3_aligned_20261208")
    parser.add_argument("--scenes", nargs="+", choices=SCENES, default=SCENES)
    parser.add_argument("--runs", nargs="+", type=int, choices=(1, 2, 3), default=[1])
    parser.add_argument("--co-runs", nargs="*", type=int, choices=(1, 2, 3), default=[2, 3])
    args = parser.parse_args()
    ordinary = ROOT / "out/build/typical20_release/rp_sim_runner.exe"
    rotated = ROOT / "out/build/ch4_rotated_release/rp_sim_runner.exe"
    env = dict(os.environ, RP_SAFETY_STAGE="3", RP_MCTS_TRACE="1")
    if args.plant == "carsim" and "MSCLIC_LICENSE_FILE" not in env:
        import winreg
        try:
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER, r"Software\FLEXlm License Manager") as key:
                env["MSCLIC_LICENSE_FILE"] = winreg.QueryValueEx(key, "MSCLIC_LICENSE_FILE")[0]
        except OSError:
            pass
    inputs = {"input_profile": "ch3_external", "scenario_scope": "engineering_typical", "plant": args.plant,
              "duration_s": 30, "scenes": list(args.scenes), "runs": args.runs, "co_runs": args.co_runs,
              "sha256": {str(exe): hashlib.sha256(exe.read_bytes()).hexdigest() for exe in (ordinary, rotated)}}
    signature = hashlib.sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest()
    inputs["signature"] = signature
    dest = args.out.resolve() / args.plant
    dest.mkdir(parents=True, exist_ok=True)
    model = dest / "model.json"
    if model.exists() and json.loads(model.read_text(encoding="utf-8")) != inputs:
        raise ValueError("Different build or batch, select another output directory")
    model.write_text(json.dumps(inputs, indent=2), encoding="utf-8")
    (dest / "manifests").mkdir(exist_ok=True)
    for suite, exe in (("v2ch3", ordinary), ("v2ch5", rotated)):
        subprocess.run([str(exe), "--suite", suite, "--typical", "--manifest",
                        str(dest / "manifests" / (suite + ".csv"))], check=True, cwd=ROOT, env=env)
    summaries, comparisons = [], []
    for scene in args.scenes:
        seeds = sorted(set(args.runs) | (set(args.co_runs) if scene == "CO-01" else set()))
        for seed in seeds:
            third_name = "CH3_" + scene + "_MCTS_run" + str(seed)
            fifth_name = "CH5_" + scene + "_ch3only_run" + str(seed)
            third_cfg = describe(ordinary, "v2ch3", third_name, args.plant, env)
            fifth_cfg = describe(ordinary, "v2ch5", fifth_name, args.plant, env)
            compare_inputs(third_cfg, fifth_cfg)
            third_rows, metric = run_case(ordinary, "v2ch3", third_name, args.plant, dest, env, signature, third_cfg)
            summaries.append(metric)
            fifth_rows, metric = run_case(ordinary, "v2ch5", fifth_name, args.plant, dest, env, signature, fifth_cfg)
            summaries.append(metric)
            difference = trajectory_difference(third_rows, fifth_rows)
            third_replay = dest / "runs/v2ch3" / third_name / (third_name + ".jsonl")
            fifth_replay = dest / "runs/v2ch5" / fifth_name / (fifth_name + ".jsonl")
            replay_identical = third_replay.read_bytes() == fifth_replay.read_bytes()
            comparisons.append({"scene": scene, "run": seed, "samples": len(third_rows),
                                "max_abs_difference_excluding_timing": difference,
                                "viewer_snapshots_identical": replay_identical})
            write_csv(dest / "baseline_parity.csv", comparisons)
            if difference > 1e-8 or not replay_identical:
                raise ValueError("Chapter 3 parity failed in " + scene + " run " + str(seed))
            print(scene + " run " + str(seed) + " parity max difference " + str(difference), flush=True)
            for method in ("joint", "joint_rotated"):
                case = "CH5_" + scene + "_" + method + "_run" + str(seed)
                cfg = describe(rotated, "v2ch5", case, args.plant, env)
                comparable = dict(cfg, controller_mask=fifth_cfg["controller_mask"])
                compare_inputs(third_cfg, comparable)
                _, metric = run_case(rotated, "v2ch5", case, args.plant, dest, env, signature, cfg)
                summaries.append(metric)
            write_csv(dest / "run_summary.csv", summaries)
    print(str(len(summaries)) + " completed runs in " + str(dest), flush=True)


if __name__ == "__main__":
    main()
