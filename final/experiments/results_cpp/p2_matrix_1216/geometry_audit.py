"""Audit saved P2 traces, without launching the runner or modifying its outputs.

Run with python -B geometry_audit.py after all 90 simulations finish.
Distances and times use m and s. Blanks mean unavailable or inapplicable.
All differences are joint_k2 minus the named base. Percentages use the base
as denominator. The runner's unrounded state underlies its metrics, so paired
metric deltas use the metrics CSV. Geometry and crossing times are recomputed
from the rounded, 25 ms trajectories. Only sampled contacts can be detected.
"""

import csv
import hashlib
import json
from itertools import combinations
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parent
REGULAR = ("CI-01", "CO-01", "LC-01", "DN-01", "BS-01", "CH-01")
SCENES = ("CI-7", "BR-02", "S1-dense", "S5-mixed") + REGULAR
ARMS = ("ch3only", "ch4only", "joint_k2")
SOURCES = ("mpc", "lead_speed_cap", "lead_brake", "plan_brake", "fault_stop", "brake_release")
EGO = (4.69, 1.85)
LANE_M = 3.5
DT = 0.025


def dump(name, rows):
    with (ROOT / name).open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)


def read_trace(d):
    path, = d.glob("traj/*.csv")
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        keys = next(reader)
        data = np.asarray(list(reader), dtype=float).T
    return dict(zip(keys, data))


def history_hashes(trace):
    """Hash headers + row-major little-endian float64s at saved CSV precision.

    Include time. Normalize signed zeros and mask invalid actor states to
    zero while keeping each validity flag. Do not include timing diagnostics.
    """
    def digest(fields):
        values = np.column_stack(tuple(fields.values())).astype("<f8", copy=False)
        values[values == 0.] = 0.
        h = hashlib.sha256((",".join(fields) + "\n").encode("ascii"))
        h.update(values.tobytes(order="C"))
        return h.hexdigest()

    motion = {k: trace[k] for k in ("t", "ego_x", "ego_y", "ego_yaw", "ego_vx",
              "ego_vy", "ego_r", "delta_rad", "T_fl", "T_fr", "T_rl", "T_rr", "control_source")}
    actors = {"t": trace["t"]}
    for i in range(1, 6):
        prefix = f"a{i}_"
        valid = trace[prefix + "valid"]
        actors[prefix + "valid"] = valid
        for name in ("x", "y", "yaw", "vx", "vy"):
            actors[prefix + name] = np.where(valid, trace[prefix + name], 0.)
    return digest(motion), digest(actors)


class Vehicle:
    """Time series of oriented rectangles. Axes u and v follow the body."""
    def __init__(self, trace, prefix, length, width):
        self.hx, self.hy = length / 2, width / 2
        self.x, self.y, self.yaw = (trace[prefix + k] for k in ("x", "y", "yaw"))
        self.c, self.s = np.cos(self.yaw), np.sin(self.yaw)
        self.ext_x = self.hx * abs(self.c) + self.hy * abs(self.s)
        self.ext_y = self.hy * abs(self.c) + self.hx * abs(self.s)
        self.corners = [(self.x + a*self.hx*self.c - b*self.hy*self.s,
                         self.y + a*self.hx*self.s + b*self.hy*self.c)
                        for a in (-1, 1) for b in (-1, 1)]

    def overlaps_axes(self, other):
        dx, dy = other.x - self.x, other.y - self.y
        parallel = abs(self.c*other.c + self.s*other.s)
        cross = abs(self.c*other.s - self.s*other.c)
        return ((abs(dx*self.c + dy*self.s) <= self.hx + other.hx*parallel + other.hy*cross) &
                (abs(dy*self.c - dx*self.s) <= self.hy + other.hy*parallel + other.hx*cross))

    def corner_distances(self, other):
        for x, y in other.corners:
            dx, dy = x - self.x, y - self.y
            du = np.maximum(abs(dx*self.c + dy*self.s) - self.hx, 0.)
            dv = np.maximum(abs(dy*self.c - dx*self.s) - self.hy, 0.)
            yield np.hypot(du, dv)

    def gap(self, other):
        # SAT first, then minimum point-to-box distance in both directions.
        hit = self.overlaps_axes(other) & other.overlaps_axes(self)
        nearest = np.minimum.reduce([*self.corner_distances(other), *other.corner_distances(self)])
        return np.where(hit, 0., nearest)


def first(times, mask):
    ids = np.flatnonzero(mask)
    return times[ids[0]] if len(ids) else None


def lanes(t, y):
    # Match metrics.cpp llround(y/lane_width) and the >0.5 s debounce.
    lane = (np.sign(y) * np.floor(abs(y) / LANE_M + 0.5)).astype(int)
    edges = np.flatnonzero(np.diff(lane)) + 1
    steps = [int(lane[0])]
    times = []
    for i in edges:
        if not times or t[i] - times[-1] > .5:
            steps.append(int(lane[i]))
            times.append(t[i])
    return times, "→".join({0: "中", -1: "右", 1: "左"}.get(k, str(k)) for k in steps)


def times_text(times):
    return " | ".join(f"{t:.3f}" for t in times)


def control_events(key, t, trace):
    source = trace["control_source"].astype(int)
    assert np.all((source >= 0) & (source < len(SOURCES)))
    starts = [0, *(np.flatnonzero(np.diff(source)) + 1)]
    for i, j in zip(starts, starts[1:] + [len(t)]):
        if source[i] == 0:
            continue
        yield dict(**key, source=int(source[i]), kind=SOURCES[source[i]],
                   start_s=t[i], last_sample_s=t[j-1], frames=j-i,
                   duration_s=round(t[min(j, len(t)-1)] - t[i], 3),
                   initial_speed_kmh=3.6*trace["ego_vx"][i],
                   initial_solver_status=int(trace["solver_status"][i]))


def br_phases(row, cfg, trace, ego, actors, gaps):
    """Slot 1 brakes, slot 2 is the left neighbour. Use the historical 0–8 s window."""
    t = trace["t"]
    lead = actors[1]
    dx, dy = lead.x - ego.x, lead.y - ego.y
    half_sum = ego.ext_x + lead.ext_x
    alongside = abs(dx) <= half_sum
    ahead = (dx > 0) & (abs(dy) < ego.hy + lead.hy + .3)
    closing = trace["ego_vx"]*ego.c - trace["ego_vy"]*ego.s - trace["a1_vx"]*lead.c
    # Same simplified longitudinal TTC convention as metrics.cpp.
    ttc = np.full(len(t), np.inf)
    np.divide(np.maximum(dx - ego.hx - lead.hx, 0.), closing, out=ttc,
              where=ahead & (closing > .01))
    tt = int(ttc.argmin())
    early = t <= 8.0
    assert t[-1] >= 8 and np.isfinite(ttc[tt])
    i = int(gaps[1].argmin())
    return dict(**{k: row[k] for k in ("scene", "run", "arm", "seed", "success",
                "closest_slot", "closest_s", "obb_gap_m", "first_fault_s", "lead_brake_episodes",
                "lane_times_s", "lane_route", "min_ttc_s", "tet_s", "v_mean_kmh", "jerk_rms")},
                scripted_brake_s=cfg["actors"][0]["speed_events"][0][0],
                left_gap_m=gaps[2].min(), left_gap_s=t[gaps[2].argmin()],
                lead_gap_m=gaps[1][i], lead_gap_s=t[i],
                lead_gap_0_8_m=gaps[1][early].min(), left_gap_0_8_m=gaps[2][early].min(),
                lead_front_gap_m=gaps[1][ahead].min(),
                lead_front_ttc_s=ttc[tt], lead_front_ttc_time_s=t[tt],
                lead_front_tet_2_s=round(np.sum(np.diff(t)[ttc[:-1] < 2.0]), 3),
                lead_front_tet_2p5_s=round(np.sum(np.diff(t)[ttc[:-1] < 2.5]), 3),
                lead_parallel_start_s=first(t, alongside),
                lead_parallel_gap_m=gaps[1][alongside].min() if alongside.any() else None,
                lead_pass_complete_s=first(t, dx < -half_sum),
                lead_gap_parallel=int(alongside[i]),
                lead_gap_dx_m=dx[i], lead_gap_dy_m=dy[i], lead_gap_ego_y_m=ego.y[i],
                lead_gap_ego_yaw_deg=np.degrees(ego.yaw[i]))


def inspect(d, scene, run, arm):
    cfg = json.loads((d / "scenario.json").read_text(encoding="utf-8-sig"))
    path, = d.glob("metrics*_carsim.csv")
    with path.open(encoding="utf-8-sig", newline="") as stream:
        m, = csv.DictReader(stream)
    assert (m["plant"], m["scenario"], m["method"], int(m["run_id"])) == ("carsim", scene, arm, run), d
    assert cfg["method"] == arm and cfg["mpc_sample_time_s"] == DT
    assert m["error"] == "0" and m["metrics_valid"] == "1", d
    key = dict(scene=scene, run=run, arm=arm, seed=cfg["seed"])
    trace = read_trace(d)
    t = trace["t"]
    assert np.allclose(t, np.arange(len(t))*DT, rtol=0., atol=1e-8)
    assert abs(t[-1] - float(m["t_end"])) < 1e-7
    ego = Vehicle(trace, "ego_", *EGO)
    actors = {a["slot"]: Vehicle(trace, f'a{a["slot"]}_', a["length"], a["width"])
              for a in cfg["actors"] if a["active"]}
    # Every active actor in this matrix is valid over its entire trajectory.
    for i in range(1, 6):
        assert np.all(trace[f"a{i}_valid"] == int(i in actors)), (d, i)
    gaps = {i: ego.gap(a) for i, a in actors.items()}
    slot = min(gaps, key=lambda s: gaps[s].min())
    idx = int(gaps[slot].argmin())
    gap, closest = gaps[slot][idx], actors[slot]
    edge = cfg["road_half_width_m"] - abs(ego.y) - ego.ext_y
    error_mm = abs(gap - float(m["min_gap_m"])) * 1000
    assert error_mm < .30 and int(gap == 0) == int(m["collision_obb"]), (d, gap, error_mm)
    assert int(edge.min() < 0) == int(m["offroad"]), d
    background = []
    for a, b in combinations(actors, 2):
        pair_gap = actors[a].gap(actors[b])
        j = int(pair_gap.argmin())
        background.append(dict(**key, slot_a=a, slot_b=b, bg_min_m=pair_gap[j],
                               closest_s=t[j], hit_frames=int(np.sum(pair_gap == 0)),
                               first_hit_s=first(t, pair_gap == 0)))
    near_bg = min(background, key=lambda z: z["bg_min_m"], default={})
    times, route = lanes(t, ego.y)
    assert len(times) == int(m["lane_changes"]), (d, times, m["lane_changes"])
    events = list(control_events(key, t, trace))
    r = dict(**key, success=int(m["success"]), samples=len(t), duration_s=t[-1],
             collision=int(m["collision"]), collision_obb=int(m["collision_obb"]),
             offroad=int(m["offroad"]), first_collision_s=first(t, np.minimum.reduce(list(gaps.values())) == 0),
             closest_slot=slot, closest_s=t[idx], closest_length_m=2*closest.hx, closest_width_m=2*closest.hy,
             closest_dx_m=closest.x[idx]-ego.x[idx], closest_dy_m=closest.y[idx]-ego.y[idx],
             closest_ego_y_m=ego.y[idx], closest_ego_yaw_deg=np.degrees(ego.yaw[idx]),
             closest_ego_kmh=3.6*trace["ego_vx"][idx], obb_gap_m=gap, obb_error_mm=error_mm,
             bg_pairs=len(background), bg_min_m=near_bg.get("bg_min_m"),
             bg_slot_a=near_bg.get("slot_a"), bg_slot_b=near_bg.get("slot_b"),
             bg_hit=int(any(x["hit_frames"] for x in background)),
             bg_first_hit_s=min((z["first_hit_s"] for z in background if z["hit_frames"]), default=None),
             minimum_edge_m=edge.min(), peak_kmh=3.6*trace["ego_vx"].max(),
             end_y_m=ego.y[-1], lane_changes=len(times), lane_times_s=times_text(times),
             lane_route=route, plan_switches=int(m["plan_switches"]),
             first_fault_s=first(t, trace["control_source"] == 4),
             skipped_solver_frames=int(np.sum(trace["solver_status"] == -100)))
    for k in ("min_gap_m", "min_ttc_s", "tet_s", "dx_m", "v_mean_kmh", "t_goal_s",
              "jerk_rms", "delta_max_deg", "max_abs_y"):
        value = float(m[k])
        r[k] = value if np.isfinite(value) else None
    for i, name in enumerate(SOURCES[1:], start=1):
        r[name + "_episodes"] = sum(e["source"] == i for e in events)
        r[name + "_frames"] = int(np.sum(trace["control_source"] == i))
        if name + "_frames" in m:
            assert r[name + "_frames"] == int(m[name + "_frames"]), d
    for i, g in gaps.items():
        r[f"slot{i}_gap_m"] = g.min()
    r["motion_sha256"], r["actor_history_sha256"] = history_hashes(trace)
    br = br_phases(r, cfg, trace, ego, actors, gaps) if scene == "BR-02" else None
    return r, times, ego.y, background, events, br


def compare(a, b):
    base, ta, ya = a[:3]
    joint, tb, yb = b[:3]
    assert all(base[k] == joint[k] for k in ("scene", "run", "seed"))
    n = min(len(ya), len(yb))
    same_route = base["lane_route"] == joint["lane_route"]
    dlc = [round(y-x, 3) for x, y in zip(ta, tb)] if same_route else []
    dt = max(map(abs, dlc)) if dlc else None
    result = dict(scene=base["scene"], run=base["run"], seed=base["seed"], base=base["arm"],
                  base_success=base["success"], joint_success=joint["success"],
                  common_samples=n, equal_duration=int(len(ya) == len(yb)),
                  y_rms_m=np.sqrt(np.mean((yb[:n] - ya[:n])**2)),
                  y_max_diff_m=np.max(abs(yb[:n] - ya[:n])),
                  base_lane_changes=len(ta), joint_lane_changes=len(tb),
                  base_route=base["lane_route"], joint_route=joint["lane_route"],
                  base_lane_s=times_text(ta), joint_lane_s=times_text(tb),
                  same_route=int(same_route), lc_dt_s=times_text(dlc), lc_dt_max_s=dt,
                  switches_diff=joint["plan_switches"]-base["plan_switches"],
                  collision_diff=joint["collision"]-base["collision"])
    for name, k, unit in (("gap", "min_gap_m", "m"), ("ttc", "min_ttc_s", "s"),
                          ("tet", "tet_s", "s"), ("speed", "v_mean_kmh", "kmh"),
                          ("jerk", "jerk_rms", "mps3"), ("steer", "delta_max_deg", "deg"),
                          ("goal", "t_goal_s", "s"), ("dx", "dx_m", "m"), ("edge", "minimum_edge_m", "m")):
        x, y = base[k], joint[k]
        diff = None if x is None or y is None else y - x
        result["base_" + k], result["joint_" + k] = x, y
        result[name + "_diff_" + unit] = diff
        result[name + "_pct"] = 100*diff/x if diff is not None and x else None

    def check(label, criteria):
        failed = [k for k, ok in criteria.items() if not ok]
        result[label + "_pass"] = int(not failed)
        result[label + "_failed"] = " | ".join(failed)

    # Historical checks in docs/HANDOFF_CH4_T0_TASKS.md §6 and
    # docs/HANDOFF_CH4_CBF_KERNEL.md §0.2, reported separately.
    if base["scene"] in REGULAR and base["arm"] == "ch3only":
        assert result["equal_duration"]
        t0 = dict(y_rms=result["y_rms_m"] <= .2, lane_changes=len(ta) == len(tb),
                  speed=abs(result["speed_pct"]) <= 1, jerk=result["jerk_pct"] <= 5,
                  plan_switches=abs(result["switches_diff"]) <= 1)
        check("t0_2", t0)
        check("g5_2", dict(**t0, lane_time=same_route and (dt is None or dt <= .5),
                           goal=result["goal_pct"] is not None and abs(result["goal_pct"]) <= 2,
                           dx=abs(result["dx_pct"]) <= 1, steer=result["steer_pct"] <= 5,
                           gap=result["gap_diff_m"] >= 0, collision=result["collision_diff"] <= 0))
    if base["scene"] in ("CI-7", "BR-02") and base["arm"] == "ch4only":
        check("g5_1", dict(collision=result["collision_diff"] <= 0,
                           gap=result["gap_diff_m"] >= -.3, ttc=result["ttc_diff_s"] >= -.2))
        check("t0_3", dict(gap=result["gap_diff_m"] >= 0, ttc=result["ttc_diff_s"] >= 0))
    return result


def main():
    geometry, pairs, background, events, br = [], [], [], [], []
    for scene in SCENES:
        for i in range(1, 4):
            rows = []
            for arm in ARMS:
                d = ROOT / "runs" / scene / str(i) / arm
                data = inspect(d, scene, i, arm)
                rows.append(data)
                geometry.append(data[0])
                background.extend(data[3])
                events.extend(data[4])
                if data[5] is not None:
                    br.append(data[5])
            pairs.extend(compare(base, rows[2]) for base in rows[:2])
    for name, records in (("geometry", geometry), ("pairs", pairs), ("vehicle_pairs", background),
                          ("control_events", events), ("br_phases", br)):
        dump(name + ".csv", records)
        print(name, len(records))
    print("Max OBB error (mm)", max(r["obb_error_mm"] for r in geometry))
    print("Runs with background overlap", sum(r["bg_hit"] for r in geometry))
    for k in ("t0_2", "g5_2", "g5_1", "t0_3"):
        rows = [r for r in pairs if k + "_pass" in r]
        print(k, sum(r[k + "_pass"] for r in rows), "/", len(rows),
              [(r["scene"], r["run"], r[k + "_failed"]) for r in rows if not r[k + "_pass"]])


if __name__ == "__main__":
    main()
