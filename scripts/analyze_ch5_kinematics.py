"""Derive Chapter 5 lane-return and vehicle separation metrics from saved trajectories."""

from __future__ import annotations

import argparse
import csv
import math
import re
import statistics
from dataclasses import dataclass
from pathlib import Path


SCENARIOS = ("S1-dense", "CI-6", "CI-7", "S5-mixed")
METHODS = ("ch3only", "ch4only", "joint", "joint_cbf")
EGO_DIMENSIONS = (4.69, 1.85)
ACTOR_DIMENSIONS = ((5.27, 1.95), (5.09, 1.88), (4.69, 1.90))
PROXY_HALF_LENGTH = 4.98
PROXY_HALF_WIDTH = 1.90
RETURN_BAND = 0.30
RETURN_HOLD_S = 1.0
NEAR_GAP_M = 0.10
POSITION_RESOLUTION_M = 0.0001
CASE_PATTERN = re.compile(r"CH\d+_(?P<scenario>[^_]+)_(?P<method>.+)_run(?P<run>\d+)")


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    yaw: float
    length: float
    width: float

    @property
    def axes(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (c, s), (-s, c)

    @property
    def half_extents(self):
        return self.length / 2, self.width / 2


@dataclass(frozen=True)
class PairSample:
    t: float
    slot: int
    dx: float
    dy: float
    speed: float
    gap: float


@dataclass(frozen=True)
class Excursion:
    depart: int
    peak: int
    entry: int | None


def dot(ax, ay, direction):
    return ax * direction[0] + ay * direction[1]


def corners(box, axes):
    (ux, uy), (vx, vy) = axes
    h, w = box.half_extents
    return [
        (box.x + i * h * ux + j * w * vx, box.y + i * h * uy + j * w * vy)
        for i, j in ((1, 1), (1, -1), (-1, -1), (-1, 1))
    ]


def point_box_distance(point, box, axes):
    dx, dy = point[0] - box.x, point[1] - box.y
    h, w = box.half_extents
    return math.hypot(
        max(0.0, abs(dot(dx, dy, axes[0])) - h),
        max(0.0, abs(dot(dx, dy, axes[1])) - w),
    )


def obb_separation(ego, actor):
    """Return (SAT overlap, Euclidean clearance) between two oriented rectangles."""
    a_axes, b_axes = ego.axes, actor.axes
    a_h, a_w = ego.half_extents
    b_h, b_w = actor.half_extents
    dx, dy = actor.x - ego.x, actor.y - ego.y
    for axis in a_axes + b_axes:
        a_radius = a_h * abs(dot(*a_axes[0], axis)) + a_w * abs(dot(*a_axes[1], axis))
        b_radius = b_h * abs(dot(*b_axes[0], axis)) + b_w * abs(dot(*b_axes[1], axis))
        if abs(dot(dx, dy, axis)) > a_radius + b_radius:
            a_dist = min(point_box_distance(p, actor, b_axes) for p in corners(ego, a_axes))
            b_dist = min(point_box_distance(p, ego, a_axes) for p in corners(actor, b_axes))
            return False, min(a_dist, b_dist)
    return True, 0.0


def lane_excursions(times, ego_y):
    """A departure precedes any return, even when a trace starts in the band."""
    offsets = [abs(y) for y in ego_y]
    excursions = []
    inward = set()
    i = 0
    while i < len(times):
        if offsets[i] < RETURN_BAND:
            i += 1
            continue
        departure = i
        entry = None
        i += 1
        while i < len(times):
            if offsets[i] >= RETURN_BAND:
                i += 1
                continue
            candidate = i
            while i < len(times) and offsets[i] < RETURN_BAND:
                i += 1
            if times[i - 1] - times[candidate] >= RETURN_HOLD_S - 1e-9:
                entry = candidate
                break
        last = entry if entry is not None else len(times) - 1
        peak = max(range(departure, last + 1), key=offsets.__getitem__)
        excursions.append(Excursion(departure, peak, entry))
        for k in range(peak + 1, last + 1):
            if offsets[k - 1] - offsets[k] >= POSITION_RESOLUTION_M / 2:
                inward.add(k)
    return excursions, inward


def trajectory_rows(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        required = {"t", "ego_x", "ego_y", "ego_yaw", "ego_vx", "ego_vy"}
        required.update(f"a{s}_{f}" for s in range(1, 4) for f in ("x", "y", "vx"))
        missing = required.difference(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{path}: missing columns {', '.join(sorted(missing))}")
        optional = {f"a{s}_{f}" for s in range(1, 4) for f in ("valid", "yaw", "vy")}
        fields = sorted(required | (optional & set(reader.fieldnames)))
        rows = [{key: float(row[key]) for key in fields} for row in reader]
    if len(rows) < 2 or any(a["t"] >= b["t"] for a, b in zip(rows, rows[1:])):
        raise ValueError(f"{path}: trajectory needs at least two increasing timestamps")
    if any(not math.isfinite(row[key]) for row in rows for key in required if not key.startswith("a")):
        raise ValueError(f"{path}: ego state or timestamp is not finite")
    return rows


def actor_samples(rows, slot):
    prefix = f"a{slot}_"
    x_key, y_key, vx_key = (prefix + field for field in ("x", "y", "vx"))
    valid_key, yaw_key, vy_key = (prefix + field for field in ("valid", "yaw", "vy"))
    first = rows[0]
    parked = first[vx_key] == 0.0 and first[y_key] < -10.0
    zero_slot = all(row[x_key] == row[y_key] == row[vx_key] == 0.0 for row in rows)
    length, width = ACTOR_DIMENSIONS[slot - 1]
    if yaw_key in first:
        heading_source = "logged_yaw"
    elif vy_key in first:
        heading_source = "logged_vy"
    else:
        heading_source = "y_finite_difference"

    samples = []
    for i, row in enumerate(rows):
        x, y, vx = row[x_key], row[y_key], row[vx_key]
        present = row[valid_key] == 1.0 if valid_key in row else not (parked or zero_slot)
        if not present:
            samples.append(None)
            continue
        if heading_source == "logged_yaw":
            yaw = row[yaw_key]
        else:
            if heading_source == "logged_vy":
                vy = row[vy_key]
            else:
                left, right = rows[max(0, i - 1)], rows[min(len(rows) - 1, i + 1)]
                vy = (right[y_key] - left[y_key]) / (right["t"] - left["t"])
            yaw = math.atan2(vy, max(vx, 0.1))
        if not all(math.isfinite(value) for value in (x, y, vx, yaw)):
            raise ValueError(f"invalid actor a{slot} state at t={row['t']}")
        samples.append(Box(x, y, yaw, length, width))
    return samples, heading_source


def ranges_text(times, indices):
    if not indices:
        return ""
    runs = []
    first = last = indices[0]
    for i in indices[1:]:
        if i != last + 1:
            runs.append(f"{times[first]:.3f}–{times[last]:.3f}")
            first = i
        last = i
    runs.append(f"{times[first]:.3f}–{times[last]:.3f}")
    return ", ".join(runs)


def interval_text(times, by_actor):
    return " / ".join(f"a{slot} {ranges_text(times, ids)}" for slot, ids in by_actor.items() if ids)


def sample_columns(prefix, sample):
    return {
        f"{prefix}_slot": sample.slot if sample else None,
        f"{prefix}_t_s": sample.t if sample else None,
        f"{prefix}_abs_dx_m": sample.dx if sample else None,
        f"{prefix}_abs_dy_m": sample.dy if sample else None,
        f"{prefix}_v_ego_mps": sample.speed if sample else None,
    }


def derive(path, cpp_metrics=None):
    name = CASE_PATTERN.fullmatch(path.stem)
    if name is None:
        raise ValueError(f"unexpected trajectory filename: {path.name}")
    rows = trajectory_rows(path)
    times = [row["t"] for row in rows]
    excursions, inward = lane_excursions(times, [row["ego_y"] for row in rows])
    entries = {episode.entry for episode in excursions if episode.entry is not None}
    actors = {slot: actor_samples(rows, slot) for slot in range(1, 4)}
    proxies = {slot: [] for slot in actors}
    overlaps = {slot: [] for slot in actors}
    near_gaps = {slot: [] for slot in actors}
    first_proxy = first_obb = min_gap = inward_min_gap = None

    for i, row in enumerate(rows):
        ego = Box(row["ego_x"], row["ego_y"], row["ego_yaw"], *EGO_DIMENSIONS)
        speed = math.hypot(row["ego_vx"], row["ego_vy"])
        for slot, (samples, _) in actors.items():
            actor = samples[i]
            if actor is None:
                continue
            dx, dy = abs(actor.x - ego.x), abs(actor.y - ego.y)
            hit, gap = obb_separation(ego, actor)
            sample = PairSample(times[i], slot, dx, dy, speed, gap)
            if min_gap is None or gap < min_gap.gap - 1e-12:
                min_gap = sample
            if i in inward and (inward_min_gap is None or gap < inward_min_gap.gap - 1e-12):
                inward_min_gap = sample
            if round(dx, 4) < PROXY_HALF_LENGTH and round(dy, 4) < PROXY_HALF_WIDTH:
                proxies[slot].append(i)
                if first_proxy is None:
                    first_proxy = sample
            if hit:
                overlaps[slot].append(i)
                if first_obb is None:
                    first_obb = sample
            if 0.0 < gap <= NEAR_GAP_M:
                near_gaps[slot].append(i)

    def restricted(indices, frames):
        return interval_text(times, {slot: [i for i in ids if i in frames] for slot, ids in indices.items()})

    def episode_text(episode):
        entry_text = f"{times[episode.entry]:.3f}" if episode.entry is not None else "未确认"
        return f"{times[episode.depart]:.3f}→{times[episode.peak]:.3f}→{entry_text}"

    active = [slot for slot, (samples, _) in actors.items() if any(sample is not None for sample in samples)]
    result = {
        "name": path.stem,
        "scenario": name["scenario"],
        "method": name["method"],
        "run_id": int(name["run"]),
        "frames": len(rows),
        "active_slots": " ".join(f"a{slot}" for slot in active),
        "obb_heading_sources": " ".join(f"a{slot}={actors[slot][1]}" for slot in active),
        "final_y_m": rows[-1]["ego_y"],
        "first_departure_s": times[excursions[0].depart] if excursions else None,
        "return_to_lane_s": times[min(entries)] if entries else None,
        "return_episode_count": len(entries),
        "lane_depart_peak_return_s": " / ".join(episode_text(episode) for episode in excursions),
        "inward_motion_intervals_s": ranges_text(times, sorted(inward)),
        "proxy_overlap_intervals_s": interval_text(times, proxies),
        "rotated_obb_overlap_intervals_s": interval_text(times, overlaps),
        "rotated_obb_near_gap_intervals_s": interval_text(times, near_gaps),
        "inward_proxy_overlap_intervals_s": restricted(proxies, inward),
        "inward_obb_overlap_intervals_s": restricted(overlaps, inward),
        "inward_obb_near_gap_intervals_s": restricted(near_gaps, inward),
        "lane_entry_obb_overlap_s": restricted(overlaps, entries),
        "lane_entry_obb_near_gap_s": restricted(near_gaps, entries),
        "min_gap_m": min_gap.gap if min_gap else None,
        "inward_min_gap_m": inward_min_gap.gap if inward_min_gap else None,
        "cpp_min_gap_delta_m": None,
        "cpp_obb_matches": None,
    }
    result.update(sample_columns("first_proxy_overlap", first_proxy))
    result.update(sample_columns("first_obb_overlap", first_obb))
    result.update(sample_columns("min_gap", min_gap))
    result.update(sample_columns("inward_min_gap", inward_min_gap))
    if cpp_metrics is not None and cpp_metrics.get("metrics_valid") == "1":
        cpp_gap = float(cpp_metrics["min_gap_m"])
        if min_gap and math.isfinite(cpp_gap):
            result["cpp_min_gap_delta_m"] = min_gap.gap - cpp_gap
        result["cpp_obb_matches"] = int(bool(first_obb) == (cpp_metrics["collision_obb"] == "1"))
    return result


def mean_sd(values, precision=3):
    if not values:
        return "—"
    mean = f"{statistics.mean(values):.{precision}f}"
    if len(values) < 2:
        return mean
    return f"{mean} ± {statistics.stdev(values):.{precision}f}"


def values(rows, key):
    return [row[key] for row in rows if row[key] is not None]


def value_text(value, precision=3):
    return "—" if value is None else f"{value:.{precision}f}"


def markdown(rows):
    all_routes = sorted({(r["scenario"], r["method"]) for r in rows})
    ordered = [(scenario, method) for scenario in SCENARIOS for method in METHODS if (scenario, method) in all_routes]
    ordered += [route for route in all_routes if route not in ordered]
    lines = [
        "## 表 D　逐帧派生指标",
        "",
        "数值为组内均值 ± 样本标准差。首次回正统计只纳入达到保持条件的运行，单次有效运行仅显示原值。逐运行的分车区间、首重叠帧和最近帧数据见 `table_d_ch5.csv`。",
        "",
        "| 场景 | 方法 | n | 末端 y（m） | 回正数 | 首次回正（s） | §6.2 代理重叠数 | 旋转 OBB 重叠数 | 最近帧 \u0394y 绝对值（m） | 最近帧自车速（m/s） |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for scenario, method in ordered:
        group = [r for r in rows if (r["scenario"], r["method"]) == (scenario, method)]
        count = len(group)
        returns = values(group, "return_to_lane_s")
        proxy_count = sum(bool(r["proxy_overlap_intervals_s"]) for r in group)
        obb_count = sum(bool(r["rotated_obb_overlap_intervals_s"]) for r in group)
        lines.append(
            f"| {scenario} | `{method}` | {count} | {mean_sd(values(group, 'final_y_m'))} | "
            f"{len(returns)}/{count} | {mean_sd(returns)} | {proxy_count}/{count} | {obb_count}/{count} | "
            f"{mean_sd(values(group, 'min_gap_abs_dy_m'))} | {mean_sd(values(group, 'min_gap_v_ego_mps'))} |"
        )

    lines.extend([
        "",
        "回正取离开 `|y| < 0.30 m` 后首次进入该带并持续至少 1 s 的帧。对每次离带后的最大 `|y|` 至回正起点（未确认时至末帧），只在 `|y|` 较上一帧下降的采样点统计回正运动。初始处于带内无需计一次回正。",
        "",
        "§6.2 代理按坐标日志精度使用严格的轴对齐判据 `|Δx| < 4.98 m 且 |Δy| < 1.90 m`。旋转 OBB 使用逐帧航向与各车实际模型长宽，以分离轴法判定接触与重叠。极小间距定义为 `0 < 间距 ≤ 0.10 m`。每段起止为连续满足条件的首末帧，按障碍车槽位分别报告。",
        "",
        "全程最小间距基于两个旋转矩形的欧氏净距，接触或重叠记 0 m。同距时取最早帧，同一帧先取编号较小的车。车速为自车纵横向速度分量的合速度。",
    ])
    if any("finite_difference" in r["obb_heading_sources"] or "logged_vy" in r["obb_heading_sources"] for r in rows):
        lines.extend([
            "",
            "缺少航向列的旧轨迹按场景车运行时公式从纵横向速度重建航向，缺少横向速度时使用横向坐标差分。缺少有效位时过滤初始停放车和全零空槽。",
        ])
    p3 = [r for r in rows if r["scenario"] == "CI-7" and r["method"] == "ch4only"]
    if p3:
        lines.extend([
            "",
            "### P3　CI-7 `ch4only` 回正与贴车的同时性",
            "",
            "| run | 离带→峰值→回正（s） | 回正起点同时贴车（s） | 全程 §6.2 代理重叠（s） | 全程旋转 OBB 重叠（s） | 回正运动且旋转 OBB 重叠（s） | 回正运动且极小净距（s） | 回正期最近帧 t / 净距 / Δy 绝对值 / 车速（s / m / m / m/s） |",
            "|---:|---|---|---|---|---|---|---|",
        ])
        for row in p3:
            entry_overlap = " / ".join(filter(None, (row["lane_entry_obb_overlap_s"], row["lane_entry_obb_near_gap_s"])))
            nearest = " / ".join(value_text(row["inward_min_gap_" + key]) for key in ("t_s", "m", "abs_dy_m", "v_ego_mps"))
            cells = (
                row["run_id"], row["lane_depart_peak_return_s"], entry_overlap, row["proxy_overlap_intervals_s"],
                row["rotated_obb_overlap_intervals_s"], row["inward_obb_overlap_intervals_s"],
                row["inward_obb_near_gap_intervals_s"], nearest if row["inward_min_gap_m"] is not None else "—",
            )
            lines.append("| " + " | ".join(str(cell) if cell else "—" for cell in cells) + " |")
        simultaneous = sum(bool(r["inward_obb_overlap_intervals_s"] or r["inward_obb_near_gap_intervals_s"]) for r in p3)
        simultaneous_entry = sum(bool(r["lane_entry_obb_overlap_s"] or r["lane_entry_obb_near_gap_s"]) for r in p3)
        lines.extend([
            "",
            f"{simultaneous_entry}/{len(p3)} 次在符合持续条件的回正起点同时贴车。"
            f"{simultaneous}/{len(p3)} 次运行在向参考车道回正的采样点发生旋转车体重叠或极小净距。",
        ])
    checked = values(rows, "cpp_obb_matches")
    deltas = values(rows, "cpp_min_gap_delta_m")
    if checked:
        lines.extend([
            "",
            f"旋转 OBB 重叠标志与主指标 CSV 一致 {sum(checked)}/{len(checked)} 条。"
            f"最小净距绝对差最大值为 {max(map(abs, deltas)):.6f} m。" if deltas
            else f"旋转 OBB 重叠标志与主指标 CSV 一致 {sum(checked)}/{len(checked)} 条。",
        ])
    return "\n".join(lines) + "\n"


def read_metrics(path):
    if path is None:
        return {}
    with path.open(newline="", encoding="utf-8-sig") as stream:
        metrics = {}
        for row in csv.DictReader(stream):
            if row.get("metrics_valid") != "1":
                continue
            name = row["name"]
            if name in metrics:
                raise ValueError(f"{path}: duplicate valid metrics row for {name}")
            metrics[name] = row
        return metrics


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow({key: f"{value:.9f}" if isinstance(value, float) else value for key, value in row.items()})


def main():
    experiment_dir = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, default=experiment_dir / "results_cpp" / "ch5")
    parser.add_argument("--output-dir", type=Path, help="defaults to the analysis folder under --run-dir")
    parser.add_argument("--metrics", type=Path, help="metrics CSV to cross-check against the trajectory calculation")
    parser.add_argument("--match", default="CH5_*_run*.csv", help="filename glob in --run-dir/traj")
    parser.add_argument("--allow-incomplete", action="store_true", help="allow a subset for smoke or legacy data")
    args = parser.parse_args()
    trajectories = sorted((args.run_dir / "traj").glob(args.match))
    if not trajectories:
        parser.error(f"no {args.match} files under {args.run_dir / 'traj'}")

    expected = {f"CH5_{scenario}_{method}_run{run}" for scenario in SCENARIOS for method in METHODS for run in range(1, 4)}
    observed = {path.stem for path in trajectories}
    if not args.allow_incomplete and observed != expected:
        parser.error(f"expected the 48-case matrix. Missing={sorted(expected - observed)} Extra={sorted(observed - expected)}")

    metrics_path = args.metrics or args.run_dir / "metrics_ch5_bicycle.csv"
    metrics = read_metrics(metrics_path if args.metrics or metrics_path.is_file() else None)
    if metrics_path.is_file() and not args.allow_incomplete and not expected.issubset(metrics):
        parser.error(f"missing valid metrics rows for {sorted(expected - metrics.keys())}")
    rows = [derive(path, metrics.get(path.stem)) for path in trajectories]
    output = args.output_dir or args.run_dir / "analysis"
    output.mkdir(parents=True, exist_ok=True)
    table_csv = output / "table_d_ch5.csv"
    table_markdown = output / "table_d_ch5.md"
    write_csv(table_csv, rows)
    table_markdown.write_text(markdown(rows), encoding="utf-8")
    print(f"Analyzed {len(rows)} trajectories: {table_csv} and {table_markdown}")


if __name__ == "__main__":
    main()
