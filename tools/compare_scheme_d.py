"""Check the 120 paired CarSim records for the chapter 3/5 planner experiment."""
import argparse
import csv
import hashlib
import io
import json
import math
import statistics
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ARMS = ("ch3only", "joint_k2")
FOCUS = ("CI-7", "BR-02", "S1-dense", "S5-mixed")
TOTAL = ("success", "collision", "offroad", "fault", "stopped_early", "solver_nonzero",
         "lane_changes", "plan_switches", "lead_brake_frames", "plan_brake_frames",
         "fault_stop_frames", "tet_s", "h_neg_s")
MEAN = ("min_gap_m", "min_ttc_s", "min_thw_s", "v_mean_kmh", "jerk_rms", "ay_max",
        "ax_max", "delta_max_deg", "dx_m", "risk_exposure", "plan_risk_exposure")
EGO = ("ego_x", "ego_y", "ego_yaw", "ego_vx", "ego_vy", "ego_r")
CONTROL = ("delta_rad", "T_fl", "T_fr", "T_rl", "T_rr", "control_source")


def check(condition, context):
    if not condition:
        raise ValueError(context)


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for part in iter(lambda: f.read(1 << 20), b""):
            h.update(part)
    return h.hexdigest()


def obj(p):
    return json.loads(p.read_text(encoding="utf-8-sig"))


def table(binary):
    return list(csv.DictReader(io.StringIO(binary.decode("utf-8-sig"))))


def write(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        for row in rows:
            w.writerow({k: (None if isinstance(v, float) and not math.isfinite(v) else v)
                        for k, v in row.items()})


def measured(read, q, cfg, head, runner=None):
    name = q["case"]
    v = json.loads(read("verified.json"))
    check(v["case"] == name and v["seed"] == cfg["seed"] == q["seed"], name)
    check(v["checkpoint"] == head["model"] and v["modes"][2] == 0, name)
    check(all(v[k] == head[k] for k in ("adapter", "service", "policy", "projection")), name)
    if runner is not None:
        check(v["runner"] == runner and v["intervention"] == "lateral_only", name)
    check(v["control_steps"] == 1 + round(cfg["duration_s"] * 40), name)

    def checked(key):
        b = read(key)
        check(hashlib.sha256(b).hexdigest() == v["files"][key], name + "/" + key)
        return b

    check(json.loads(checked("scenario.json")) == cfg, name)
    m, = table(checked("metrics_ch5kernel_carsim.csv"))
    check(m["name"] == name and m["method"] == q["arm"] and m["plant"] == "carsim", name)
    check(m["error"] == "0" and m["metrics_valid"] == "1", name)
    check(float(m["t_end"]) == cfg["duration_s"] and int(m["stopped_early"]) == 0, name)
    m["fault"] = int(int(m["fault_stop_frames"]) > 0)
    attempts = int(m["solver_attempts"])
    success = int(not any(int(m[k]) for k in ("collision", "offroad", "fault"))
                  and attempts > 0 and int(m["solver_nonzero"]) / attempts < 0.05)
    check(success == int(m["success"]) == v["success"] and float(m["min_gap_m"]) == v["gap_m"], name)
    vals = {k: float(m[k]) for k in TOTAL + MEAN}
    trace = table(checked("traj/" + name + ".csv"))
    check(len(trace) == v["control_steps"], name)
    check(all(abs(float(r["t"]) - i / 40) < 1e-6 for i, r in enumerate(trace)), name)
    if runner is not None:
        check(b"[PENALTY_D]" in checked("run.log"), "Missing scheme D log: " + name)
    return vals, trace


def summarize(rows, arm, group):
    group_rows = {"method": arm, "group": group, "n": len(rows)}
    for k in ("ego_same", "control_same", "new_failure", "recovered"):
        group_rows[k] = sum(x[k] for x in rows)
    for k in TOTAL + MEAN:
        func = sum if k in TOTAL else statistics.mean
        valid = [x for x in rows if all(math.isfinite(x[t + "_" + k]) for t in ("base", "d"))]
        if k == "min_thw_s":
            group_rows["min_thw_n"] = len(valid)
        else:
            check(len(valid) == len(rows), "Non-finite metric: " + k)
        for tag in ("base", "d"):
            group_rows[tag + "_" + k] = func(x[tag + "_" + k] for x in valid) if valid else None
    return group_rows


def run(args):
    base = args.reference
    data = base / "final/experiments/results_cpp/chapters_qp_1218"
    idx = [q for q in obj(data / "index.json") if q["arm"] in ARMS]
    head, cases = obj(data / "manifest.json"), obj(data / "cases.json")
    check(len(idx) == len({(q["scene"], q["arm"], q["seed"]) for q in idx}) == 120, "Expected 120 cases")
    check(sha(data / "index.json") == head["index"] and sha(data / "cases.json") == head["cases"], "Configuration")
    source = base / "evidence/CarSim180.zip"
    check(sha(source) == obj(base / "MANIFEST.json")["files"]["evidence/CarSim180.zip"]["sha256"], "Archive")
    exe = sha(args.runner)
    out = []
    with zipfile.ZipFile(source) as z:
        for q in idx:
            name = q["case"]
            dirs = [r / name for r in args.runs if (r / name / "verified.json").is_file()]
            check(len(dirs) == 1, "Expected one verified result for " + name)
            folder, = dirs
            b, left = measured(lambda k: z.read(name + "/" + k), q, cases[name], head)
            d, right = measured(lambda k: (folder / k).read_bytes(), q, cases[name], head, exe)
            def equal(keys):
                return int(all(all(x[k] == y[k] for k in keys) for x, y in zip(left, right)))
            row = {key: q[key] for key in ("scene", "arm", "run_id", "seed")}
            row.update(ego_same=equal(EGO), control_same=equal(CONTROL),
                       new_failure=int(b["success"] > d["success"]),
                       recovered=int(b["success"] < d["success"]))
            for k in TOTAL + MEAN:
                row["base_" + k] = b[k]
                row["d_" + k] = d[k]
            out.append(row)
    summary = []
    for arm, baseline in zip(ARMS, (43, 60)):
        rows = [r for r in out if r["arm"] == arm]
        check(len(rows) == 60 and sum(x["base_success"] for x in rows) == baseline, arm)
        groups = [("all", rows), ("regular", [r for r in rows if r["scene"] not in FOCUS]),
                  ("focus", [r for r in rows if r["scene"] in FOCUS]),
                  ("both_pass", [r for r in rows if r["base_success"] and r["d_success"]])]
        groups.extend((s, [r for r in rows if r["scene"] == s]) for s in head["scenes"])
        for label, subset in groups:
            if subset:
                summary.append(summarize(subset, arm, label))
        print(arm, "success", baseline, "->", sum(int(x["d_success"]) for x in rows),
              "new failures", sum(x["new_failure"] for x in rows))
    args.out.mkdir(exist_ok=False, parents=True)
    write(args.out / "paired.csv", out)
    write(args.out / "summary.csv", summary)
    print("Runner SHA-256", exe, "output", args.out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="Directories containing verified case folders")
    parser.add_argument("--reference", type=Path, default=ROOT, help="Original release with CarSim180.zip")
    parser.add_argument("--runner", type=Path, default=ROOT / "work/build/rp_sim_runner.exe")
    parser.add_argument("--out", required=True, type=Path, help="New directory for paired.csv and summary.csv")
    run(parser.parse_args())
