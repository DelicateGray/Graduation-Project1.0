"""Audit CarSim brake probe traces, compare the torque sweep, and verify final holds."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

EXP = Path(__file__).resolve().parents[1]


def summarize(folder, speed, mode, cap, template):
    # Audit the deck archived by the solver, not just the copy supplied to it.
    log = (folder / "plant/out/LastRun_log.txt").read_text(encoding="latin1")
    if "Run made by CarSim 2020.0" not in log or "Vehicle: Assembly; { GPH } dongfeng" not in log:
        raise ValueError(f"CarSim vehicle identification failed: {folder}")
    loaded = (folder / "plant/out/LastRun_all.par").read_bytes()
    original, actual = template.splitlines(), loaded.splitlines()
    if len(original) != len(actual):
        raise ValueError(f"Parameter deck length changed: {folder}")
    settings = {b"TSTOP": 50., b"SPEED_TARGET_CONSTANT": speed, b"MU_ROAD_CONSTANT": .85}
    seen = set()
    for before, after in zip(original, actual):
        key = before.partition(b" ")[0]
        if key in settings:
            label, _, val = after.partition(b" ")
            if label != key or not math.isclose(float(val), settings[key]):
                raise ValueError(f"Unexpected archived {key}: {after}")
            seen.add(key)
        elif before != after:
            raise ValueError(f"Changed vehicle model: {before!r} vs {after!r}")
    if seen != settings.keys():
        raise ValueError(f"Missing runtime fields in {folder}")
    with (folder / "trace.csv").open(newline="") as f:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]
    a = [-(b["vx_mps"] - p["vx_mps"]) / (b["t_s"] - p["t_s"]) for p, b in zip(rows, rows[1:])]
    after = [r for r in rows if r["t_s"] >= 1.]
    start = after[0]
    first_decel = next((r for r, acc in zip(rows[1:], a) if r["t_s"] > 1. and acc >= .5), None)
    stop = next((r for r in after if r["vx_mps"] <= .10), None)
    samples = [acc for r, acc in zip(rows[1:], a) if r["t_s"] > 1.2 and r["vx_mps"] > 4.]
    hold = [r for r in rows if r["holding"]]
    result = dict(run=folder.name, mode=mode, nominal_speed_kmh=speed, torque_limit_per_wheel_Nm=cap,
                  input_v_mps=start["vx_mps"], response_delay_upper_s=None, rolling_decel_mps2=None,
                  first_below_0p1_s=None, distance_to_0p1_m=None, min_speed_after_input_mps=None,
                  hold_duration_s=None, hold_position_span_m=None, hold_max_rollback_m=None,
                  hold_min_vx_mps=None, hold_max_abs_vx_mps=None, final_hold_pass=None,
                  archived_deck_sha256=hashlib.sha256(loaded).hexdigest())
    if first_decel:
        result["response_delay_upper_s"] = first_decel["t_s"] - 1.
    if samples:
        result["rolling_decel_mps2"] = sum(samples) / len(samples)
    if stop:
        result["first_below_0p1_s"] = stop["t_s"] - 1.
        result["distance_to_0p1_m"] = stop["x_m"] - start["x_m"]
    result["min_speed_after_input_mps"] = min(r["vx_mps"] for r in after)
    if hold:
        peak = hold[0]["x_m"]
        rollback = 0.
        for r in hold:
            peak = max(peak, r["x_m"])
            rollback = max(rollback, peak - r["x_m"])
        result.update(hold_duration_s=hold[-1]["t_s"] - hold[0]["t_s"],
                      hold_position_span_m=max(r["x_m"] for r in hold) - min(r["x_m"] for r in hold),
                      hold_max_rollback_m=rollback, hold_min_vx_mps=min(r["vx_mps"] for r in hold),
                      hold_max_abs_vx_mps=max(abs(r["vx_mps"]) for r in hold))
    if mode in ("taper_sweep", "final"):
        result["final_hold_pass"] = bool(hold and result["hold_duration_s"] >= 5.
            and result["hold_position_span_m"] <= .02 and result["hold_min_vx_mps"] >= -.02
            and result["hold_max_abs_vx_mps"] <= .10)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", type=Path, default=EXP / "results_cpp/scenario_v2/brake_calibration")
    args = parser.parse_args()
    template = (EXP / "MCTS_risk-based-CBF_exp/carsim_input/Run_all.par").read_bytes()
    rows = []
    for cap in [0, 305, 650, 800, 1200, 1800, 2200, 2600]:
        rows.append(summarize(args.raw / f"step_{cap}", 60, "constant_torque", cap, template))
    for cap in [450, 550, 650, 800, 1200, 1800]:
        rows.append(summarize(args.raw / f"closed_taper_{cap}", 60, "taper_sweep", cap, template))
    for speed in [30, 60, 80]:
        rows.append(summarize(args.raw / f"hold_final_{speed}", speed, "final", 650, template))
    with (args.raw / "calibration_summary.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    passed = all(r["final_hold_pass"] for r in rows if r["mode"] == "final")
    (args.raw / "vehicle_validation.json").write_text(json.dumps(dict(loaded_decks_checked=len(rows),
        source_template_sha256=hashlib.sha256(template).hexdigest(), all_final_hold_tests_passed=passed,
        stop_speed_mps=.10, hold_verified_after_stop_s=5., max_span_m=.02, min_reverse_speed_mps=-.02,
        actuator="four additive wheel/driveline torque imports", road_mu=.85), indent=2))
    if not passed:
        raise SystemExit("Final parking hold failed")
    print(f"{len(rows)} archived CarSim decks matched. Physical brake-and-hold validation passed for 30, 60, 80 km/h.")


if __name__ == "__main__":
    main()
