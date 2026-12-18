"""Score saved ch4kernel trajectories against Chapter 4 A1–A6, one row per case.

Pass runner output directories (including ellipse runs for a matched A5 comparison)
and --out FILE.csv. Generate the trajectories with rp_sim_runner --save-traj.
Times are observation times. Each logged command drives the following interval.
"""

import argparse
import json
import math
from pathlib import Path

from analyze_ch5_kinematics import Box, EGO_DIMENSIONS, obb_separation
from run_ch4_kernel_validation import MIN_BRAKE_TORQUE, SOURCES, read_csv, write_csv


def assess(folder, metric):
    name = metric["name"]
    if metric["metrics_valid"] != "1":
        raise ValueError(f"{name}: invalid runner metrics: {metric['error_message']}")
    settings = json.loads((folder / f"{name}.scenario.json").read_text(encoding="utf-8"))
    if (settings["case"], settings["plant"], settings["suite"]) != (name, metric["plant"], "ch4kernel"):
        raise ValueError(f"{folder}: scenario and metrics identify different cases")
    rows = read_csv(folder / "traj" / f"{name}.csv")
    times = [float(r["t"]) for r in rows]
    if (len(times) < 2 or times[0] != 0 or any(b <= a for a, b in zip(times, times[1:]))
            or not math.isclose(times[-1], float(metric["t_end"]), abs_tol=1e-4)):
        raise ValueError(f"{name}: incomplete or unordered trajectory")
    speeds = [3.6 * float(r["ego_vx"]) for r in rows]
    y0 = float(rows[0]["ego_y"])
    offsets = [abs(float(r["ego_y"]) - y0) for r in rows]
    if not all(math.isfinite(x) for x in speeds + offsets + times):
        raise ValueError(f"{name}: nonfinite trajectory")

    # Same active/parked test and vehicle dimensions as compute_run_metrics().
    actors = [(i, a) for i, a in enumerate(settings["actors"], 1)
              if not (a["v0"] == 0 and a["y0"] < -10)]
    closest = math.inf
    closest_time = contact = None
    closest_slot = contact_slot = None
    first_actor_gap = math.inf
    for t, r in zip(times, rows):
        ego = Box(float(r["ego_x"]), float(r["ego_y"]), float(r["ego_yaw"]), *EGO_DIMENSIONS)
        for i, a in actors:
            if not int(r[f"a{i}_valid"]):
                continue
            box = Box(float(r[f"a{i}_x"]), float(r[f"a{i}_y"]), float(r[f"a{i}_yaw"]),
                      a["length"], a["width"])
            overlap, gap = obb_separation(ego, box)
            if i == 1:
                first_actor_gap = min(first_actor_gap, gap)
            if gap < closest:
                closest, closest_time, closest_slot = gap, t, i
            if overlap and contact is None:
                contact, contact_slot = t, i
    official_gap = float(metric["min_gap_m"])
    # CSV positions are rounded to 0.1 mm, unlike the native metric.
    if (math.isfinite(closest) != math.isfinite(official_gap) or
            (math.isfinite(closest) and not math.isclose(closest, official_gap, abs_tol=0.0003))):
        raise ValueError(f"{name}: reconstructed gap {closest} disagrees with C++ {official_gap}")
    if (contact is not None) != bool(int(metric["collision_obb"])):
        raise ValueError(f"{name}: rounded trajectory and native contact disagree")

    lateral_i = next((i for i, dy in enumerate(offsets) if dy >= 1.5), None)
    brake_i = next((i for i, v in enumerate(speeds) if speeds[0] - v >= 10), None)
    avoid_i = min((i for i in (lateral_i, brake_i) if i is not None), default=None)
    avoid_time = times[avoid_i] if avoid_i is not None else None
    lead = closest_time - avoid_time if closest_time is not None and avoid_time is not None else None
    # A command on the threshold frame has not yet affected its measured state.
    source_ids = [int(r["control_source"]) for r in rows[:-1]]
    if any(i < 0 or i >= len(SOURCES) for i in source_ids):
        raise ValueError(f"{name}: unknown control source")
    sources = [SOURCES[i] for i in source_ids]
    prior_sources = sources[:avoid_i] if avoid_i is not None else []
    brake_cmd = next((i for i, r in enumerate(rows[:-1]) if
                      sum(float(r[f"T_{w}"]) for w in ("fl", "fr", "rl", "rr")) / 4 <= -MIN_BRAKE_TORQUE), None)
    supervisor = next((i for i, src in enumerate(sources) if src != "mpc"), None)

    v_min = min(speeds)
    before_contact = [v for t, v in zip(times, speeds) if contact is None or t < contact]
    result = {k: metric[k] for k in ("name", "scenario", "method", "run_id", "plant", "min_gap_m",
              "collision", "collision_obb", "stopped_early", "ax_max", "rnorm_max", "mpc_ms_max",
              "solver_attempts", "solver_nonzero", "fault_stop_frames")}
    result.update(folder=str(folder), seed=settings["seed"], lane_half_m=settings.get("lane_half_m"),
                  max_abs_delta_y_m=max(offsets), v_min_kmh=v_min, max_speed_drop_kmh=speeds[0]-v_min,
                  first_lateral_1p5m_s=times[lateral_i] if lateral_i is not None else None,
                  first_speed_drop_10kmh_s=times[brake_i] if brake_i is not None else None,
                  first_avoid_s=avoid_time, first_min_gap_s=closest_time,
                  min_gap_actor_slot=closest_slot, first_contact_actor_slot=contact_slot,
                  actor1_min_gap_m=first_actor_gap if math.isfinite(first_actor_gap) else None,
                  avoid_lead_s=round(lead, 6) if lead is not None else None,
                  first_obb_contact_s=contact, v_min_before_contact_kmh=min(before_contact, default=None),
                  avoid_at_or_after_contact=int(avoid_time >= contact) if None not in (avoid_time, contact) else None,
                  first_brake_command_s=times[brake_cmd] if brake_cmd is not None else None,
                  first_brake_source=sources[brake_cmd] if brake_cmd is not None else None,
                  first_supervised_s=times[supervisor] if supervisor is not None else None,
                  first_supervised_source=sources[supervisor] if supervisor is not None else None,
                  sources_before_avoid="|".join(dict.fromkeys(prior_sources)),
                  previous_command_at_avoid=prior_sources[-1] if prior_sources else None)
    scene = metric["scenario"]
    if scene in ("CI-4", "CI-5", "SIDE-01"):
        result["A1_pass"] = int(max(offsets) <= 0.1 and v_min >= 59)
    if scene == "CI-6":
        result["A2_pass"] = int(lead is not None and lead >= 0.5 - 1e-9)
        result["CI6_1m_gap_pass"] = int(official_gap >= 1.0)
    if scene == "CI-7":
        result["A3_pass"] = int(v_min <= 45)
        t45 = next((t for t, v in zip(times, speeds) if v <= 45), None)
        result["first_v_le45_s"] = t45
        result["v_le45_at_or_after_contact"] = int(t45 >= contact) if None not in (t45, contact) else None
    if scene == "BR-02":
        result["A4_pass"] = int(v_min <= 25 and official_gap >= 1.5)
    result["A6_pass"] = int(int(metric["solver_attempts"]) > 0 and int(metric["solver_nonzero"]) == 0
                            and float(metric["mpc_ms_max"]) <= 22)
    matching = ("seed", "mu", "safety_stage", "duration_s", "ego_v0_mps", "desired_speed_mps",
                "ego_x0_m", "ego_y0_m", "scheduled_oracle", "actors")
    key = (scene, metric["run_id"], metric["plant"], json.dumps([settings.get(k) for k in matching], sort_keys=True))
    return key, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path, help="runner output directories")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    cases = []
    for folder in args.directories:
        paths = sorted(folder.glob("metrics_ch4kernel_*.csv"))
        if not paths:
            parser.error(f"No ch4kernel metrics in {folder}")
        for path in paths:
            for metric in read_csv(path):
                cases.append(assess(folder, metric))
    if not cases:
        parser.error("No completed case rows in the input directories")
    ellipses = {}
    for key, case in cases:
        if case["method"] == "ellipse":
            if key in ellipses:
                parser.error(f"Multiple matching ellipse runs for {case['name']}")
            ellipses[key] = case
    for key, case in cases:
        baseline = ellipses.get(key)
        if baseline and case["method"] != "ellipse":
            case["ellipse_gap_m"] = baseline["min_gap_m"]
            case["ellipse_ax_max"] = baseline["ax_max"]
            case["A5_pass"] = int(float(case["min_gap_m"]) >= float(baseline["min_gap_m"]) and
                                  float(case["ax_max"]) <= float(baseline["ax_max"]))
    results = [case for _, case in cases]
    fields = list(dict.fromkeys(key for row in results for key in row))
    for field in ("A1_pass", "A2_pass", "A3_pass", "A4_pass", "A5_pass", "A6_pass"):
        if field not in fields:
            fields.append(field)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    write_csv(args.out, results, fields)


if __name__ == "__main__":
    main()
