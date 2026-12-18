"""Run matched CBF kernel experiments sequentially and summarize the saved control trajectories."""
import argparse
import csv
import hashlib
import json
import math
import os
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "out/build/typical20_release/rp_sim_runner.exe"
WRAPPER = ROOT / "cpp_port/scripts/run_carsim.ps1"
SCENES = ("CI-5", "CI-6", "CI-7", "BR-02", "BS-01", "FOLLOW-01", "SIDE-01")
ROTATED_RUNNER = ROOT / "out/build/ch4_rotated_release/rp_sim_runner.exe"
SOURCES = ("mpc", "speed_cap", "lead_brake", "plan_brake", "fault_stop", "release")
MIN_BRAKE_TORQUE = 25.0  # mean wheel torque, N m; brake commands have negative sign
LANE_WIDTH_M = 3.5  # straight three-lane ch4kernel scenarios
EXCURSION_M = 0.30
OCCUPANCY_FIELDS = ("t_s", "event", "ego_y_m", "from_lane", "target_lane", "target_lane_y_m",
                    "control_source", "occupying_slots", "signed_dx_m_by_slot", "nearest_ahead_slot",
                    "nearest_ahead_dx_m", "nearest_behind_slot", "nearest_behind_dx_m")
RUN_FIELDS = ("collision_obb", "stopped_early", "min_gap_m", "offroad", "max_abs_y", "delta_max_deg",
              "jerk_rms", "slack_max", "rnorm_max", "mpc_ms_mean", "mpc_ms_max", "ctrl_ms_mean",
              "ctrl_ms_p95", "ctrl_ms_max", "ctrl_over_25ms_frames", "solver_nonzero", "success",
              "collision", "solver_attempts", "fault_stop_frames", "lead_brake_frames", "plan_brake_frames",
              "holding_frames")
EVENT_FIELDS = ("first_visible_cutin_s", "first_actor_lateral_s", "first_ego_lateral_s", "first_conflict_s",
                "first_brake_command_s", "first_speed_cap_s", "first_takeover_s")
WINDOW_FIELDS = ("duration_s", "max_abs_delta_y_m", "max_speed_drop_mps", "peak_conflict",
                 *(f"{source}_s" for source in SOURCES))


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as src:
        return list(csv.DictReader(src))


def write_csv(path, rows, fields):
    temp = path.with_suffix(".tmp")
    with temp.open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    temp.replace(path)


def option_list(args, duration, wrapper=False):
    names = [("ctl-a-base", "CtlABase", args.a_base), ("ctl-sigma-min", "CtlSigmaMin", args.sigma_min)]
    if args.variant == "full_conflict":
        names.extend((("cbf-amp-gain", "CbfAmpGain", args.gain), ("cbf-ttc-ref", "CbfTtcRef", args.ttc_ref),
                      ("cbf-d-enter", "CbfDEnter", args.d_enter)))
    names.append(("ci-tlc", "CiTlc", duration))
    return [part for native, win, value in names if value is not None
            for part in (("-" + win if wrapper else "--" + native), str(value))]


def run_case(args, dest, scene, seed, method, duration, environment, fingerprint):
    case = f"CH4_{scene}_{method}_run{seed}"
    folder = dest / "runs" / (f"tlc_{duration:g}" if duration is not None else "default") / case
    if not args.refresh:
        folder.mkdir(parents=True, exist_ok=True)
    identity = {"name": case, "runner_sha256": fingerprint, "plant": args.plant, "safety_stage": 3,
                "options": option_list(args, duration)}
    stamp = folder / "configuration.json"
    if stamp.exists() and json.loads(stamp.read_text(encoding="utf-8")) != identity:
        raise ValueError(f"Different runner or options in {folder}; select a new --out directory")
    if args.refresh and not stamp.is_file():
        raise ValueError(f"Missing cached run identity: {folder}")
    if not args.refresh:
        stamp.write_text(json.dumps(identity, indent=2), encoding="utf-8")
    manifest = folder / "manifest.csv"
    native = [str(args.exe), "--suite", "ch4kernel", "--case", case, "--plant", args.plant,
              *option_list(args, duration)]
    trace_path = folder / "traj" / (case + ".csv")
    metric_path = folder / f"metrics_ch4kernel_{args.plant}.csv"
    done = folder / "complete.json"
    if not (done.is_file() and manifest.is_file() and trace_path.is_file() and metric_path.is_file()):
        if args.refresh:
            raise ValueError(f"Incomplete cached run: {folder}")
        subprocess.run([*native, "--manifest", str(manifest)], cwd=ROOT, env=environment, check=True)
        if args.plant == "carsim":
            cmd = ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(WRAPPER),
                   "-ExePath", str(args.exe), "-Suite", "ch4kernel", "-Case", case, "-OutDir", str(folder),
                   "-SaveTraj", *option_list(args, duration, wrapper=True)]
        else:
            cmd = [*native, "--out", str(folder), "--save-traj"]
        print(f"Running {case} (CI duration={duration or 'default'})", flush=True)
        with (folder / "runner.log").open("wb") as log:
            result = subprocess.run(cmd, cwd=ROOT, env=environment, stdout=log, stderr=subprocess.STDOUT)
        if result.returncode:
            raise RuntimeError(f"Runner failed ({result.returncode}); see {folder / 'runner.log'}")
    manifest_rows, metrics = read_csv(manifest), read_csv(metric_path)
    if len(manifest_rows) != 1 or len(metrics) != 1 or manifest_rows[0]["name"] != case or metrics[0]["name"] != case:
        raise ValueError(f"Expected one matching case in {folder}")
    if metrics[0]["metrics_valid"] != "1":
        raise ValueError(f"Invalid run {case}: {metrics[0]['error_message']}")
    rows = read_csv(trace_path)
    if len(rows) < 2 or not math.isclose(float(rows[-1]["t"]), float(metrics[0]["t_end"]), abs_tol=1e-4):
        raise ValueError(f"Incomplete trajectory in {folder}")
    if duration is not None and not math.isclose(duration, float(manifest_rows[0]["ci_tlc_s"]), abs_tol=1e-8):
        raise ValueError(f"Unexpected CI duration in {manifest}")
    summary, windows = analyze(rows, metrics[0], manifest_rows[0])
    if args.variant == "full_rotated":
        summary.update(check_orientations(rows, method))
    scenario = json.loads((folder / "scenario.json").read_text(encoding="utf-8"))
    if scenario["case"] != case:
        raise ValueError(f"Unexpected scenario geometry in {folder}")
    if args.variant == "full_rotated":
        expected = "front_rotated" if method == "full_rotated" else "world_axis_aligned"
        if scenario["amplitude_mode"] != "patent" or scenario["kernel_orientation"] != expected:
            raise ValueError(f"Unexpected kernel mode in {folder}")
    occupancy, summary["lateral_reversals_0p30m"] = lateral_events(rows, scenario["actors"])
    if not args.refresh:
        done.write_text(json.dumps({"samples": len(rows), "t_end": metrics[0]["t_end"]}), encoding="utf-8")
    return manifest_rows[0], summary, windows, occupancy


def target_occupancy(row, actors, event, current, target):
    target_y = target * LANE_WIDTH_M
    offsets = {}
    for slot, actor in enumerate(actors, 1):
        if not int(row[f"a{slot}_valid"]):
            continue
        yaw = float(row[f"a{slot}_yaw"])
        half_extent = 0.5 * (actor["length"] * abs(math.sin(yaw)) + actor["width"] * abs(math.cos(yaw)))
        if abs(float(row[f"a{slot}_y"]) - target_y) <= 0.5 * LANE_WIDTH_M + half_extent:
            offsets[slot] = float(row[f"a{slot}_x"]) - float(row["ego_x"])
    ahead = min((slot for slot in offsets if offsets[slot] >= 0), key=offsets.get, default=None)
    behind = max((slot for slot in offsets if offsets[slot] < 0), key=offsets.get, default=None)
    return {"t_s": float(row["t"]), "event": event, "ego_y_m": float(row["ego_y"]),
            "from_lane": current, "target_lane": target, "target_lane_y_m": target_y,
            "control_source": SOURCES[int(row["control_source"])],
            "occupying_slots": "|".join(map(str, offsets)),
            "signed_dx_m_by_slot": "|".join(f"{slot}:{dx:+.4f}" for slot, dx in offsets.items()),
            "nearest_ahead_slot": ahead, "nearest_ahead_dx_m": offsets.get(ahead),
            "nearest_behind_slot": behind, "nearest_behind_dx_m": offsets.get(behind)}


def lateral_events(rows, actors):
    y0 = extreme = float(rows[0]["ego_y"])
    previous_lane = math.floor(y0 / LANE_WIDTH_M + 0.5)
    initial_center = previous_lane * LANE_WIDTH_M
    events, direction, reversals = [], 0, 0
    for row in rows:
        y = float(row["ego_y"])
        lane = math.floor(y / LANE_WIDTH_M + 0.5)
        if not events and abs(y - initial_center) >= EXCURSION_M:
            target = previous_lane + (1 if y > initial_center else -1)
            events.append(target_occupancy(row, actors, "first_excursion", previous_lane, target))
        if lane != previous_lane:
            step = 1 if lane > previous_lane else -1
            for target in range(previous_lane + step, lane + step, step):
                events.append(target_occupancy(row, actors, "center_crossing", target - step, target))
            previous_lane = lane
        if not direction:
            if abs(y - y0) + 1e-9 >= EXCURSION_M:
                direction = 1 if y > y0 else -1
                extreme = y
        elif direction * (y - extreme) >= 0:
            extreme = y
        elif direction * (extreme - y) + 1e-9 >= EXCURSION_M:
            direction = -direction
            extreme = y
            reversals += 1
    return events, reversals


def measured(value):
    if value is None or value == "":
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def check_orientations(rows, method):
    counts = {"front_rotated_slot_samples": 0, "rear_unrotated_slot_samples": 0, "max_kernel_yaw_deg": 0.0}
    for row in rows:
        ego_x, ego_y, yaw = (float(row[k]) for k in ("ego_x", "ego_y", "ego_yaw"))
        for slot in range(1, 6):
            prefix = f"a{slot}_"
            angle = measured(row[prefix + "kernel_yaw_rad"])
            if angle is None:
                continue
            if not int(row[prefix + "valid"]):
                raise ValueError(f"Orientation assigned to invalid slot {slot} at {row['t']}")
            ahead = ((float(row[prefix + "x"]) - ego_x) * math.cos(yaw)
                     + (float(row[prefix + "y"]) - ego_y) * math.sin(yaw))
            # CSV positions and headings are rounded, so ignore millimetre-scale sign ambiguity.
            if (method == "full" or ahead < -0.001) and abs(angle) > 1e-9:
                raise ValueError(f"Unexpected kernel rotation for {method}, slot {slot} at {row['t']}")
            if method == "full_rotated" and ahead > 0.001:
                if abs(angle - float(row[prefix + "yaw"])) > 1e-5:
                    raise ValueError(f"Front kernel disagrees with observed yaw for slot {slot} at {row['t']}")
            if ahead < -0.001:
                counts["rear_unrotated_slot_samples"] += 1
            if ahead > 0.001 and abs(angle) > 1e-6:
                counts["front_rotated_slot_samples"] += 1
            counts["max_kernel_yaw_deg"] = max(counts["max_kernel_yaw_deg"], abs(math.degrees(angle)))
    return counts


def analyze(rows, metrics, manifest):
    summary = {key: measured(metrics[key]) for key in RUN_FIELDS}
    summary.update({key: None for key in EVENT_FIELDS})
    summary.update(first_brake_source=None, first_conflict_actor=None, diagnostic_frames=0,
                   first_takeover_source=None, peak_conflict=None, cutin_t_s=measured(metrics["cutin_t"]))
    if summary["cutin_t_s"] is not None and summary["cutin_t_s"] < 0:
        summary["cutin_t_s"] = None
    scene = manifest["scenario"]
    cutin_slots = (1,) if scene.startswith("CI-") else (1, 2) if scene == "BS-01" else ()
    summary.update(first_visible_actor=None, first_moving_actor=None, p2_cutin_observations=0,
                   ci_scheduled_motion_s=None)
    if manifest.get("ci_delay_s") and summary["cutin_t_s"] is not None:
        summary["ci_scheduled_motion_s"] = summary["cutin_t_s"] + float(manifest["ci_delay_s"])
    y0, v0 = float(rows[0]["ego_y"]), float(rows[0]["ego_vx"])
    actor_history = {}
    # Onsets of observed motion and visibility include the final observation.
    for row in rows:
        t = float(row["t"])
        if summary["first_ego_lateral_s"] is None and abs(float(row["ego_y"]) - y0) > 0.01:
            summary["first_ego_lateral_s"] = t
        for slot in cutin_slots:
            if int(row[f"a{slot}_valid"]) == 0:
                continue
            y = float(row[f"a{slot}_y"])
            vy = measured(row.get(f"a{slot}_vy"))
            if vy is None and slot in actor_history:
                previous_t, previous_y = actor_history[slot]
                if t > previous_t:
                    vy = (y - previous_y) / (t - previous_t)
            actor_history[slot] = (t, y)
            if vy is not None and summary["first_actor_lateral_s"] is None and abs(vy) > 0.001:
                summary["first_actor_lateral_s"] = t
                summary["first_moving_actor"] = slot
            max_dy = measured(row.get(f"a{slot}_p2_max_abs_dy_m"))
            if max_dy is not None:
                summary["p2_cutin_observations"] += 1
                if summary["first_visible_cutin_s"] is None and max_dy > 0.001:
                    summary["first_visible_cutin_s"] = t
                    summary["first_visible_actor"] = slot
    windows = {}
    for row, following in zip(rows, rows[1:]):
        t, next_t = float(row["t"]), float(following["t"])
        if next_t <= t:
            raise ValueError("Non-increasing trajectory times")
        source_id = int(row["control_source"])
        if not 0 <= source_id < len(SOURCES):
            raise ValueError(f"Unknown control source {source_id}")
        source = SOURCES[source_id]
        conflicts = [(slot, float(row[f"a{slot}_conflict"])) for slot in range(1, 6)
                     if int(row[f"a{slot}_kernel_valid"])]
        if any(not math.isfinite(weight) or not 0 <= weight <= 1 for _, weight in conflicts):
            raise ValueError("Invalid actor conflict diagnostics")
        peak = max((value for _, value in conflicts), default=None)
        if peak is not None:
            summary["diagnostic_frames"] += 1
            summary["peak_conflict"] = max(summary["peak_conflict"] or 0.0, peak)
            if peak > 0 and summary["first_conflict_s"] is None:
                summary["first_conflict_s"] = t
                summary["first_conflict_actor"] = next(slot for slot, value in conflicts if value == peak)
        mean_torque = sum(float(row[f"T_{wheel}"]) for wheel in ("fl", "fr", "rl", "rr")) / 4
        if mean_torque <= -MIN_BRAKE_TORQUE and summary["first_brake_command_s"] is None:
            summary["first_brake_command_s"] = t
            summary["first_brake_source"] = source
        if source == "speed_cap" and summary["first_speed_cap_s"] is None:
            summary["first_speed_cap_s"] = t
        if source in ("lead_brake", "plan_brake", "fault_stop") and summary["first_takeover_s"] is None:
            summary["first_takeover_s"] = t
            summary["first_takeover_source"] = source
        spans = {"first_3s": (0, 3.0), "after_3s": (3.0, math.inf)}
        trigger = summary["cutin_t_s"]
        if trigger is not None:
            spans.update(before_trigger=(0, trigger), after_trigger=(trigger, math.inf))
        for label, (start, end) in spans.items():
            dt = min(next_t, end) - max(t, start)
            if dt <= 0:
                continue
            w = windows.setdefault(label, dict.fromkeys(WINDOW_FIELDS, 0.0))
            w.setdefault("diagnostic_frames", 0)
            w["duration_s"] += dt
            w[source + "_s"] += dt
            w["max_abs_delta_y_m"] = max(w["max_abs_delta_y_m"], abs(float(row["ego_y"]) - y0))
            w["max_speed_drop_mps"] = max(w["max_speed_drop_mps"], v0 - float(row["ego_vx"]))
            if peak is not None:
                w["peak_conflict"] = max(w["peak_conflict"], peak)
                w["diagnostic_frames"] += 1
    for w in windows.values():
        if w["diagnostic_frames"] == 0:
            w["peak_conflict"] = None
    summary["conflict_status"] = ("unobserved" if not summary["diagnostic_frames"] else
                                  "detected" if summary["first_conflict_s"] is not None else "observed_zero")
    return summary, windows


def differences(key, label, left, right, fields, variant):
    for field in fields:
        a, b = left.get(field), right.get(field)
        yield {**key, "window": label, "metric": field, "full": a, variant: b,
               variant.split("_", 1)[1] + "_minus_full": None if a is None or b is None else b - a}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path)
    parser.add_argument("--variant", choices=("full_rotated", "full_conflict"), default="full_rotated",
                        help="Compare this method to full in the same executable")
    parser.add_argument("--plant", choices=("bicycle", "carsim"), default="bicycle")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--refresh", action="store_true",
                        help="Recompute CSVs from completed runs using the saved validation.json settings; never run the simulator")
    parser.add_argument("--cases", nargs="+", choices=SCENES, default=SCENES)
    parser.add_argument("--runs", nargs="+", type=int, choices=(1, 2, 3), default=[1])
    parser.add_argument("--a-base", type=float, default=0.05)
    parser.add_argument("--sigma-min", type=float, default=1.5)
    parser.add_argument("--gain", type=float, default=1.5)
    parser.add_argument("--ttc-ref", type=float, default=4.0)
    parser.add_argument("--d-enter", type=float, default=1.75)
    args = parser.parse_args()
    args.exe = (args.exe or (ROTATED_RUNNER if args.variant == "full_rotated" else RUNNER)).resolve()
    env = dict(os.environ, RP_SAFETY_STAGE="3")
    default_out = "ch4_rotation_validation" if args.variant == "full_rotated" else "ch4_kernel_validation"
    dest = (args.out or (ROOT / "results_cpp" / default_out)).resolve() / args.plant
    if args.refresh:
        saved = json.loads((dest / "validation.json").read_text(encoding="utf-8"))
        if saved["plant"] != args.plant or saved["suite"] != "ch4kernel":
            raise ValueError(f"Unexpected saved batch in {dest}")
        args.exe = Path(saved["exe"])
        args.variant = saved.get("variant", "full_conflict")
        args.cases, args.runs = saved["scenarios"], saved["run_ids"]
        opts = dict(zip(saved["options"][::2], saved["options"][1::2]))
        args.a_base, args.sigma_min = float(opts["--ctl-a-base"]), float(opts["--ctl-sigma-min"])
        if args.variant == "full_conflict":
            args.gain, args.ttc_ref = float(opts["--cbf-amp-gain"]), float(opts["--cbf-ttc-ref"])
            args.d_enter = float(opts["--cbf-d-enter"])
        fingerprint = saved["sha256"]
    else:
        dest.mkdir(exist_ok=True, parents=True)
        fingerprint = hashlib.sha256(args.exe.read_bytes()).hexdigest()
    summaries, periods, paired, interactions, occupancy = [], [], [], [], []
    for scene in dict.fromkeys(args.cases):
        for seed in dict.fromkeys(args.runs):
            duration_effects = {}
            for duration in ((7.0, 4.5) if scene == "CI-7" else (None,)):
                key = {"plant": args.plant, "scene": scene, "run": seed, "ci_tlc_s": duration}
                pair, times, inputs = {}, {}, []
                for method in ("full", args.variant):
                    manifest, run, windows, events = run_case(args, dest, scene, seed, method, duration, env, fingerprint)
                    inputs.append(tuple(manifest[k] for k in (
                        "planner_seed", "actors", "mu", "route", "ego_x_m", "ego_y_m", "ego_v_mps", "stop_time_s",
                        "planner_mode", "controller_mask", "prediction_mode", "ci_d0_m", "ci_dv_kmh", "ci_tlc_s",
                        "ci_delay_s")))
                    key["ci_tlc_s"] = manifest.get("ci_tlc_s") or None
                    summaries.append({**key, "method": method, **run})
                    occupancy.extend({**key, "method": method, **event} for event in events)
                    periods.extend({**key, "method": method, "window": label, **w} for label, w in windows.items())
                    pair[method], times[method] = run, windows
                if inputs[0] != inputs[1]:
                    raise ValueError(f"Unmatched paired inputs: {key}")
                diff = list(differences(key, "all", pair["full"], pair[args.variant],
                                        (*RUN_FIELDS, *EVENT_FIELDS, "peak_conflict", "lateral_reversals_0p30m"), args.variant))
                paired.extend(diff)
                for label in dict.fromkeys([*times["full"], *times[args.variant]]):
                    paired.extend(differences(key, label, times["full"].get(label, {}),
                                              times[args.variant].get(label, {}), WINDOW_FIELDS, args.variant))
                delta_field = args.variant.split("_", 1)[1] + "_minus_full"
                duration_effects[duration] = {d["metric"]: d[delta_field] for d in diff}
                print(f"{scene} seed={seed} t_lc={key['ci_tlc_s']}: "
                      f"OBB collision {pair['full']['collision_obb']:g} -> {pair[args.variant]['collision_obb']:g}; "
                      f"min gap {pair['full']['min_gap_m']} -> {pair[args.variant]['min_gap_m']} m", flush=True)
            if scene == "CI-7":
                for metric, old in duration_effects[7.0].items():
                    new = duration_effects[4.5][metric]
                    interactions.append({"plant": args.plant, "scene": scene, "run": seed, "metric": metric,
                                         "effect_7s": old, "effect_4p5s": new,
                                         "difference_of_differences": None if old is None or new is None else new - old})
    for name, rows in (("run_summary", summaries), ("response_windows", periods), ("pair_differences", paired)):
        write_csv(dest / (name + ".csv"), rows, list(rows[0]))
    write_csv(dest / "ci7_interaction.csv", interactions,
              ("plant", "scene", "run", "metric", "effect_7s", "effect_4p5s", "difference_of_differences"))
    write_csv(dest / "lane_occupancy.csv", occupancy,
              ("plant", "scene", "run", "ci_tlc_s", "method", *OCCUPANCY_FIELDS))
    (dest / "validation.json").write_text(json.dumps({
        "exe": str(args.exe), "sha256": fingerprint, "suite": "ch4kernel", "plant": args.plant,
        "scenarios": args.cases, "run_ids": args.runs, "options": option_list(args, None), "variant": args.variant,
        "safety_stage": 3, "ci7_duration_s": [7.0, 4.5],
        "first_brake_command": f"mean applied wheel torque <= -{MIN_BRAKE_TORQUE} N m",
        "first_takeover": ["lead_brake", "plan_brake", "fault_stop"],
        "first_conflict": "first positive conflict of a valid actor on an applied control interval",
        "first_visible_cutin_s": "first archived P2 snapshot with a valid cut-in actor's predicted "
                                 "world y differing from its measured y by > 0.001 m; "
                                 "CI actor 1, BS-01 actors 1 and 2; blank when unobserved",
        "first_actor_lateral_s": "first measured abs(world vy) > 0.001 m/s for these cut-in actors; "
                                 "if a velocity column is missing, use consecutive measured y positions",
        "ci_scheduled_motion_s": "CI only: archived gap/time trigger plus this actor's configured delay",
        "first_ego_lateral_s": "first measured abs(ego world y minus initial ego y) > 0.01 m",
        "lane_occupancy": "Straight lanes centered at y = 3.5 m times signed lane index. "
                          "At the first sampled displacement >=0.30 m from the starting lane center, "
                          "the target is the adjacent lane in the displacement direction. Later crossings "
                          "use the lane entered by the ego center. An actor occupies a target lane when "
                          "its yaw-rotated footprint's lateral projection touches or overlaps that lane. "
                          "All valid overlapping actor slots are included. Signed distances are actor minus ego "
                          "world x center distances. Zero counts as ahead. Empty lists mean no observed occupant.",
        "lateral_reversals_0p30m": "Initialize direction after the first >=0.30 m excursion from initial ego y. "
                                   "Count a reversal each time y recedes >=0.30 m from its latest directional "
                                   "extreme, then flip direction. Zero indicates no confirmed reversal.",
        "conflict_status": {"unobserved": "no valid actor diagnostics on applied intervals",
                            "observed_zero": "valid diagnostics, no positive score",
                            "detected": "positive actor score"},
        "response_windows": "half-open applied control intervals; speed drop and lateral displacement "
                            "are measured from the initial ego state",
        "collision_obb": "recorded vehicle footprint overlap; early stops are reported separately",
        "pair_difference": f"{args.variant} minus full, missing events leave a blank difference",
        "timing": "ctrl_ms includes the controller step; mpc_ms records attempted acados solves",
    }, indent=2), encoding="utf-8")
    print(f"{len(summaries)} runs; results in {dest}")


if __name__ == "__main__":
    main()
