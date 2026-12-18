"""Replay the two uninstrumented hybrid CarSim cases and compare their recorded roots."""
import csv
import hashlib
import json
import re
import shutil
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


DIAG = Path(__file__).resolve().parents[1]
EXP = DIAG.parents[1]
sys.path.insert(0, str(EXP / "scripts"))
import run_cutin_map_ab_carsim as matched
import run_scenario_v2 as batch
import run_typical_defense as official


SOURCE = EXP / "out/build/cutin_mcts_early_dp_current/rp_sim_runner.exe"
ROOT = DIAG / "hybrid_carsim"
REFERENCE = matched.ROOT / "early"
SUITE = "v2ch3"
NAMES = {f"CH3_BS-01_MCTS_run{i}" for i in (1, 2)}


def verify_pair(name):
    fresh = ROOT / "runs" / SUITE / name
    old = REFERENCE / "runs" / SUITE / name
    p = Path("traj") / (name + ".csv")
    a, b = batch.records(fresh / p), batch.records(old / p)
    if len(a) != 801 or len(a) != len(b) or set(a[0]) != set(b[0]):
        raise ValueError("Trajectory schema or sample count mismatch for " + name)
    fields = [k for k in a[0] if k != "solve_ms"]
    mismatches = {k: sum(x[k] != y[k] for x,y in zip(a,b)) for k in fields}
    def search_decisions(folder):
        log = (folder/"search.log").read_text(encoding="utf-8")
        return re.sub(r" ms=[\d.]+(?=\n|$)", "", log)
    same_search = search_decisions(fresh) == search_decisions(old)
    viewer = name + ".jsonl"
    same_viewer = (fresh/viewer).read_bytes() == (old/viewer).read_bytes()
    if any(mismatches.values()) or not (same_search and same_viewer):
        raise ValueError(f"Mismatched traces for {name}: {mismatches}, {same_search}, {same_viewer}")
    return dict(case=name, reproduced_time_steps=len(a), matched_columns=fields,
                identical_search_decisions_bounds_visits=True, identical_201_replay_frames=True)


def write_snapshots(names):
    roots = []
    candidates = []
    actions = ("AK","CK","DK","AL","CL","DL","AR","CR","DR")
    for name in names:
        folder = ROOT / "runs" / SUITE / name
        frames = [json.loads(s) for s in (folder/(name+".jsonl")).read_text(encoding="utf8").splitlines()]
        track = batch.records(folder/"traj"/(name+".csv"))
        for line in (folder/"search.log").read_text(encoding="utf8").splitlines():
            r = dict(re.findall(r"(\w+)=([^ ]+)", line))
            if line.startswith("[BOUNDS]"):
                t = float(r["t"])
                frame = frames[round(10*t)]
                row = track[round(40*t)]
                plan = frame["plan"]
                mpc = frame["mpc"]
                if frame["t"] != t or float(row["t"]) != t:
                    raise ValueError(f"Misaligned time {name} {t}")
                root = dict(case=name, t_s=t, status=r["status"], chosen=actions[int(r["best"])],
                            proof_complete=r["proof_complete"], proof_edges=r["proof_edges"],
                            ego_y_m=frame["ego"][1], ego_vx_mps=row["ego_vx"],
                            selected_plan_half_s_y_m=plan[10][1], selected_plan_3s_y_m=plan[-1][1],
                            mpc_half_s_y_m=mpc[20][1], actual_control_source=row["control_source"])
                for k,actor in enumerate(frame["agents"],1):
                    root[f"agent{k}_center_dx_m"]=actor["pose"][0]-frame["ego"][0]
                    root[f"agent{k}_y_m"]=actor["pose"][1]
                    root[f"agent{k}_vx_mps"]=row[f"a{k}_vx"]
                roots.append(root)
            elif line.lstrip().startswith("a="):
                candidates.append(dict(case=name, t_s=t,
                                       action=actions[int(r["a"])], phaseA_visits=r["visits"],
                                       post_proof_best_feasible_J=-float(r["lower"]),
                                       post_proof_optimistic_J=-float(r["upper"]),
                                       num_failed_rollouts=r["failures"]))
    for filename,data in (("traffic_and_references.csv",roots),("logged_candidate_bounds.csv",candidates)):
        official.write_csv(ROOT/filename,data)


def summarize():
    batch.audit_vehicle(ROOT)
    names = sorted(NAMES)
    batch.write_json(ROOT/"paired_replay_checks.json", [verify_pair(n) for n in names])
    write_snapshots(names)


def main():
    ROOT.mkdir(exist_ok=True, parents=True)
    rows = [r for r in batch.records(REFERENCE/"manifests"/(SUITE+".csv")) if r["name"] in NAMES]
    if len(rows) != len(NAMES):
        raise RuntimeError("Case selection mismatch")
    (ROOT/"manifests").mkdir(exist_ok=True)
    official.write_csv(ROOT/"manifests"/(SUITE+".csv"), rows)
    signature = hashlib.sha256(json.dumps([batch.sha(SOURCE), rows, matched.PROOF],
                                          sort_keys=True).encode()).hexdigest()
    batch.write_json(ROOT/"model.json", dict(signature=signature, scenario_scope="engineering_typical",
                    suite_counts={SUITE:len(rows)}, hybrid_sha256=batch.sha(SOURCE),
                    proof_environment=matched.PROOF))
    batch.license_manager()
    with tempfile.TemporaryDirectory(prefix="mcts_hybrid_") as temp:
        staged = Path(temp)/SOURCE.name
        shutil.copy2(SOURCE, staged)
        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = [pool.submit(matched.run_case, staged, (SUITE,row), ROOT, signature) for row in rows]
            for future in futures:
                result = future.result()
                print("Verified", result["name"], flush=True)
    summarize()


if __name__ == "__main__":
    main()
