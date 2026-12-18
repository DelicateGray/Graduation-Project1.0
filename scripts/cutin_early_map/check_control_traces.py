"""Compare all planning-grid-independent controls in the 20 s paired cut-in matrix."""
import argparse
import csv
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2] / "results_cpp/cutin_map_ab_20s"
STATES = ("ego_x", "ego_y", "ego_yaw", "ego_vx", "ego_vy", "ego_r")
COMMANDS = ("delta_rad", "T_fl", "T_fr", "T_rl", "T_rr")
MODES = {"0": "MCTS", "1": "DP", "2": "Lane", "3": "IDM-MOBIL", "4": "Frenet"}
SENSITIVE = {"0", "1"}


def records(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def dump(path, rows):
    pending = path.with_suffix(".tmp")
    with pending.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    pending.replace(path)


def verified(folder):
    marker = folder / "execution.json"
    return marker.is_file() and json.loads(marker.read_text(encoding="utf8"))["verified"]


def compare_trajectory(folders, suite, name, plant):
    first, second = (records(d / "traj" / (name + ".csv")) for d in folders)
    if len(first) != 801 or len(second) != 801:
        raise ValueError(f"Incomplete 20 s trajectory for {plant}/{suite}/{name}")
    maxima = dict.fromkeys(STATES + COMMANDS, 0.0)
    first_difference = ""
    for i, (a, b) in enumerate(zip(first, second)):
        t = float(a["t"])
        if not math.isclose(t, .025*i, rel_tol=0, abs_tol=1e-8) or float(b["t"]) != t:
            raise ValueError(f"Unsynchronized at {i} for {plant}/{suite}/{name}")
        for field in maxima:
            delta = abs(float(a[field]) - float(b[field]))
            if not math.isfinite(delta):
                raise ValueError(f"Invalid {field} at {t} for {plant}/{suite}/{name}")
            maxima[field] = max(maxima[field], delta)
            if delta > 0 and first_difference == "":
                first_difference = t
    metric = [records(d / f"metrics_{suite}_{plant}.csv")[0] for d in folders]
    return {"status": "identical" if first_difference == "" else "different",
            "samples": len(first), "first_difference_s": first_difference,
            **{"max_abs_diff_" + k: v for k, v in maxima.items()},
            "current_plan_risk_mean": metric[0]["plan_risk_mean"],
            "early_plan_risk_mean": metric[1]["plan_risk_mean"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--require-complete", action="store_true")
    args = parser.parse_args()
    detail, groups = [], {}
    for plant in ("bicycle", "carsim"):
        roots = [ROOT / plant / version for version in ("current", "early")]
        for manifest in sorted((roots[0] / "manifests").glob("*.csv")):
            suite = manifest.stem
            current = records(manifest)
            early = records(roots[1] / "manifests" / manifest.name)
            if current != early:
                raise ValueError(f"Paired config differs for {plant}/{suite}")
            for case in current:
                name, method, mode = case["name"], case["method"], case["planner_mode"]
                key = (plant, suite, method)
                if key not in groups:
                    groups[key] = dict(plant=plant, suite=suite, method=method,
                                       upper_planner=MODES[mode], controller_mask=case["controller_mask"],
                                       uses_grid_for_decision=int(mode in SENSITIVE),
                                       pairs=0, checked=0, identical=0, different=0, pending=0)
                group = groups[key]
                group["pairs"] += 1
                if mode in SENSITIVE:
                    continue
                folders = [r / "runs" / suite / name for r in roots]
                measurements = dict(status="pending", samples="", first_difference_s="",
                                    **{"max_abs_diff_" + k: "" for k in STATES + COMMANDS},
                                    current_plan_risk_mean="", early_plan_risk_mean="")
                if all(verified(d) for d in folders):
                    measurements = compare_trajectory(folders, suite, name, plant)
                    group["checked"] += 1
                group[measurements["status"]] += 1
                detail.append(dict(plant=plant, suite=suite, scenario=case["scenario"],
                                   method=method, name=name, run_id=case["run_id"], **measurements))
    out = ROOT / "analysis"
    out.mkdir(exist_ok=True)
    dump(out / "control_checks.csv", detail)
    dump(out / "control_groups.csv", list(groups.values()))
    for plant in ("bicycle", "carsim"):
        controls = [r for r in detail if r["plant"] == plant]
        if len(controls) != 69:
            raise ValueError(f"Wrong control matrix for {plant}: {len(controls)}")
        matched = sum(r["status"] == "identical" for r in controls)
        pending = sum(r["status"] == "pending" for r in controls)
        print(f"{plant}: {matched}/69 identical, {69-matched-pending} different, {pending} pending")
    if any(r["status"] == "different" for r in detail):
        raise SystemExit(1)
    if args.require_complete and any(r["status"] == "pending" for r in detail):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
