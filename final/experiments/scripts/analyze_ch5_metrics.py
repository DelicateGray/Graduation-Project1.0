"""Summarize paired Chapter 5 Bicycle runs and plot the saved trajectories.

The two PNG figures require a working matplotlib installation.
"""

import argparse
import csv
import math
import statistics
from pathlib import Path


SCENARIOS = ("S1-dense", "CI-6", "CI-7", "S5-mixed")
METHODS = ("ch3only", "ch4only", "joint", "joint_cbf")
RUNS = (1, 2, 3)
EXPECTED = {(s, m, r) for s in SCENARIOS for m in METHODS for r in RUNS}
FIELDS = {
    "success": "成功",
    "collision": "碰撞",
    "min_gap_m": "最小间距 (m)",
    "min_ttc_s": "最小 TTC (s)",
    "h_min": "最小 h",
    "dx_m": "进度 (m)",
    "t_goal_s": "到达 250 m (s)",
    "lane_changes": "换道次数",
    "jerk_rms": "jerk RMS (m/s³)",
    "max_abs_y": "最大 |y| (m)",
    "mpc_ms_mean": "平均 MPC (ms)",
}
DEFAULT_INPUT = Path(__file__).resolve().parents[1] / "results_cpp" / "ch5"
TABLE_NOTE = (
    "每组 3 次重复。连续量报告均值 ± 样本标准差（`ddof=1`），成功和碰撞以次数/3 表示。"
    "到达时间只统计有限值并附达到 250 m 的次数。报 `—` 表示没有可用观测。"
)


def case_name(key):
    scenario, method, run = key
    return f"CH5_{scenario}_{method}_run{run}"


def read_metrics(path):
    cases = {}
    invalid = set()
    with path.open(encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            key = row["scenario"], row["method"], int(row["run_id"])
            name = case_name(key)
            if key not in EXPECTED or row["name"] != name or row["chapter"] != "CH5":
                raise ValueError(f"意外工况 {row['name']}")
            if row["plant"] != "bicycle":
                raise ValueError(f"{name} 的仿真后端为 {row['plant']}，输入须为 Bicycle")
            if row["error"] != "0" or row["metrics_valid"] != "1":
                invalid.add(key)
                continue
            if key in cases:
                raise ValueError(f"{name} 有重复的有效记录")
            cases[key] = {field: float(row[field]) for field in FIELDS}
            cases[key].update({field: float(row[field]) for field in ("t_end", "v0_kmh", "mu")})
            for field in ("success", "collision"):
                if cases[key][field] not in (0, 1):
                    raise ValueError(f"{name} 的 {field} 须为 0 或 1")
    missed = EXPECTED - cases.keys()
    if missed:
        names = ", ".join(case_name(key) for key in sorted(missed))
        bad = len(missed & invalid)
        raise ValueError(f"有效工况 {len(cases)}/48，缺少 {len(missed)} 个（其中 {bad} 个有异常记录）。{names}")
    for scenario in SCENARIOS:
        settings = {(cases[scenario, m, r]["v0_kmh"], cases[scenario, m, r]["mu"])
                    for m in METHODS for r in RUNS}
        if len(settings) != 1 or not all(map(math.isfinite, next(iter(settings)))):
            raise ValueError(f"{scenario} 的 v0 或 mu 在对照工况间不一致")
    return cases


def summarize(values):
    valid = [v for v in values if math.isfinite(v)]
    count = len(valid)
    mean = statistics.mean(valid) if count else math.nan
    std = statistics.stdev(valid) if count > 1 else math.nan
    return mean, std, count


def number_text(value):
    if not math.isfinite(value):
        return "—"
    return f"{value:.3g}" if 0 < abs(value) < 0.001 else f"{value:.3f}"


def stats_text(stats):
    mean, std, n = stats
    if not n:
        return "—"
    if n == 1:
        return number_text(mean)
    return f"{number_text(mean)} ± {number_text(std)}"


def table(headers, rows):
    lines = [headers, ["---"] * len(headers), *rows]
    return "\n".join("| " + " | ".join(str(cell).replace("|", "\\|") for cell in line) + " |" for line in lines)


def write_group_tables(out, summary):
    definitions = (
        ("A　拥挤场景", ("S1-dense",)),
        ("B　紧急切入场景", ("CI-6", "CI-7")),
        ("C　混合场景", ("S5-mixed",)),
    )
    sections = ["# 第五章分场景汇总", TABLE_NOTE]
    for title, scenarios in definitions:
        rows = []
        for scenario in scenarios:
            for method in METHODS:
                cells = [scenario, method]
                for field in FIELDS:
                    stats = summary[scenario, method, field]
                    mean, _, n = stats
                    if field in ("success", "collision"):
                        cells.append(f"{round(mean * n)}/{n}")
                    elif field == "t_goal_s":
                        cells.append(f"{stats_text(stats)} ({n}/3)")
                    else:
                        cells.append(stats_text(stats))
                rows.append(cells)
        sections.extend([f"## 表 {title}", table(["场景", "方法", *FIELDS.values()], rows)])
    (out / "表A-C.md").write_text("\n\n".join(sections) + "\n", encoding="utf-8")
    with (out / "group_summary.csv").open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow(("scenario", "method", "metric", "mean", "sample_std", "n_finite", "n_runs"))
        for (scenario, method, field), stats in summary.items():
            writer.writerow((scenario, method, field, *stats, len(RUNS)))


def percentage(value):
    return f"{value * 100:.1f}%" if math.isfinite(value) else "—"


def ratio(numerator, denominator):
    return numerator / denominator if math.isfinite(denominator) and denominator > 0 else math.nan


def write_comparisons(out, cases, summary):
    def mean(scenario, method, field):
        return summary[scenario, method, field][0]

    def paired(scenario, method, baseline, field):
        return summarize(cases[scenario, method, r][field] - cases[scenario, baseline, r][field]
                         for r in RUNS)

    def label(condition):
        return "达到" if condition else "未达到"

    scenario = "S1-dense"
    dx3 = mean(scenario, "ch3only", "dx_m")
    dx4 = mean(scenario, "ch4only", "dx_m")
    dx_ratio = ratio(dx3, dx4)
    delta_dx = paired(scenario, "ch3only", "ch4only", "dx_m")
    goal_pairs = [(cases[scenario, "ch3only", r]["t_goal_s"], cases[scenario, "ch4only", r]["t_goal_s"])
                  for r in RUNS]
    both_reached = [(a, b) for a, b in goal_pairs if math.isfinite(a) and math.isfinite(b)]
    speedup, _, n_goal = summarize(1 - ratio(a, b) for a, b in both_reached)
    delta_goal = paired(scenario, "ch3only", "ch4only", "t_goal_s")
    no_collision = mean(scenario, "ch3only", "collision") == 0
    p1 = no_collision and (dx_ratio >= 1.3 or speedup >= 0.3)

    sections = [
        "# 第五章命题与联合消融",
        "同场景、同 `run_id` 配对。差值按方法减对照计算，`±` 为样本标准差。百分比按实际有效工况计算。",
        "## P1　拥挤场景的长时域规划",
        f"`ch3only` 平均进度 {dx3:.3f} m，`ch4only` 为 {dx4:.3f} m，比例 {percentage(dx_ratio)}，"
        f"配对差值 {stats_text(delta_dx)} m。双方均达到 250 m 的可用配对有 {n_goal}/3，"
        f"时间差 {stats_text(delta_goal)} s，`ch3only` 平均节省 {percentage(speedup)}。"
        f"`ch3only` 零碰撞要求{label(no_collision)}。P1 判据{label(p1)}。",
        "## P2　紧急切入的短时域控制",
    ]
    safety_fields = ("collision", "min_gap_m", "min_ttc_s", "h_min")
    p2_rows = []
    for scenario in ("CI-6", "CI-7"):
        gains = 0
        for field in safety_fields:
            short = mean(scenario, "ch4only", field)
            long = mean(scenario, "ch3only", field)
            gap = paired(scenario, "ch4only", "ch3only", field)
            direction = -1 if field == "collision" else 1
            if gap[2] != len(RUNS):
                verdict = "配对不足"
            elif direction * gap[0] > 0:
                gains += 1
                verdict = "占优"
            elif direction * gap[0] < 0:
                verdict = "落后"
            else:
                verdict = "持平"
            format_mean = percentage if field == "collision" else number_text
            p2_rows.append([scenario, "碰撞率" if field == "collision" else FIELDS[field],
                            format_mean(short), format_mean(long), stats_text(gap), verdict])
        p2_rows.append([scenario, "至少 2 项占优", "—", "—", f"{gains}/4", label(gains >= 2)])
    sections.append(table(["场景", "指标", "ch4only", "ch3only", "ch4only − ch3only", "判定"], p2_rows))
    sections.append("碰撞率差值按 0–1 比例表示。TTC 上限为 10 s，`h_min` 是控制域诊断量。")

    p4_rows = []
    counterexamples = []
    for scenario in SCENARIOS:
        s3 = mean(scenario, "ch3only", "success")
        s4 = mean(scenario, "ch4only", "success")
        joint = mean(scenario, "joint", "success")
        noninferior = joint >= max(s3, s4)
        if not noninferior:
            counterexamples.append(f"{scenario} 成功率")
        p4_rows.append([scenario, percentage(joint), percentage(s3), percentage(s4), label(noninferior)])
    sections.extend([
        "## P4　联合表现",
        table(["场景", "joint 成功率", "ch3only 成功率", "ch4only 成功率", "joint 不低于两者"], p4_rows),
    ])
    threshold_rows = []
    for scenario, field, baseline, fraction in (
        ("S1-dense", "dx_m", "ch3only", 0.95),
        ("CI-6", "min_gap_m", "ch4only", 0.9),
        ("CI-7", "min_gap_m", "ch4only", 0.9),
    ):
        joint = mean(scenario, "joint", field)
        reference = mean(scenario, baseline, field)
        threshold = fraction * reference
        gap = paired(scenario, "joint", baseline, field)
        passes = gap[2] == len(RUNS) and joint >= threshold
        if gap[2] == len(RUNS) and not passes:
            counterexamples.append(f"{scenario} {FIELDS[field]}")
        verdict = label(passes) if gap[2] == len(RUNS) else "配对不足"
        threshold_rows.append([scenario, FIELDS[field], number_text(joint), f"{baseline} {number_text(reference)}",
                               number_text(threshold), stats_text(gap), verdict])
    p4_verdict = f"已定义门槛的反例为{'、'.join(counterexamples)}。" if counterexamples else "已定义门槛未观察到反例。"
    sections.extend([
        table(["场景", "指标", "joint", "基线", "阈值", "joint − 基线", "判定"], threshold_rows),
        p4_verdict + "“显著优于两者”暂未定义，保留为未判定。"
        "当间距基线为零时，阈值也为零，需结合碰撞次数解读。",
        "### 与两个单模块的配对差值",
        "各数据为 `joint − 基线`。成功率和碰撞率差值按 0–1 比例表示。"
        "全部指标及逐对差值可查 [paired_deltas.csv](paired_deltas.csv)。",
    ])
    core_fields = ("success", "collision", "min_gap_m", "min_ttc_s", "h_min", "dx_m", "jerk_rms")
    core_rows = []
    for scenario in SCENARIOS:
        for baseline in ("ch3only", "ch4only"):
            deltas = [paired(scenario, "joint", baseline, field) for field in core_fields]
            core_rows.append([scenario, baseline, *(f"{stats_text(stats)} ({stats[2]}/3)" for stats in deltas)])
    sections.extend([
        table(["场景", "基线", "成功率差", "碰撞率差", *(FIELDS[field] for field in core_fields[2:])], core_rows),
        "### 联合去风险代价消融",
        "`joint` 与 `joint_cbf` 均保留 MCTS 和 CBF，差别为控制域风险代价。表中为 `joint − joint_cbf`。"
        "成功率和碰撞率差值同样按 0–1 比例表示，到达时间仅使用双方均到达的配对。",
    ])
    ablation_rows = []
    for scenario in SCENARIOS:
        values = [paired(scenario, "joint", "joint_cbf", field) for field in FIELDS]
        cells = [f"{stats_text(stats)} ({stats[2]}/3)" for stats in values]
        ablation_rows.append([scenario, *cells])
    sections.append(table(["场景", "成功率差", "碰撞率差", *list(FIELDS.values())[2:]], ablation_rows))
    (out / "P1_P2_P4.md").write_text("\n\n".join(sections) + "\n", encoding="utf-8")

    with (out / "paired_deltas.csv").open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow(("scenario", "method", "baseline", "metric", "mean_delta", "sample_std",
                         "n_finite_pairs", "n_runs", "run1_delta", "run2_delta", "run3_delta"))
        for scenario in SCENARIOS:
            for method, baseline in (("ch3only", "ch4only"), ("ch4only", "ch3only"), ("joint", "ch3only"),
                                     ("joint", "ch4only"), ("joint", "joint_cbf")):
                for field in FIELDS:
                    values = [cases[scenario, method, r][field] - cases[scenario, baseline, r][field] for r in RUNS]
                    writer.writerow((scenario, method, baseline, field, *summarize(values), len(RUNS), *values))


def read_trace(path, t_end):
    times, positions, speeds = [], [], []
    with path.open(encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            t, y, vx = (float(row[column]) for column in ("t", "ego_y", "ego_vx"))
            if not all(map(math.isfinite, (t, y, vx))) or (times and t <= times[-1]):
                raise ValueError(f"轨迹 {path.name} 包含无效数值或时间戳")
            times.append(t)
            positions.append(y)
            speeds.append(vx * 3.6)
    if not times or not math.isclose(times[-1], t_end, abs_tol=0.0001):
        raise ValueError(f"轨迹 {path.name} 终止时间和指标 CSV 不一致")
    return times, positions, speeds


def plot_trajectories(out, tracks):
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except (ImportError, AttributeError) as exc:
        raise ValueError(f"绘图需要兼容的 matplotlib、NumPy 和 Pillow 环境（{exc}）") from exc

    colors = ("#0072B2", "#D55E00", "#009E73", "#CC79A7")
    styles = ("-", "--", "-.", ":")
    for scenario, scenario_tracks in tracks.items():
        fig, (lat, speed) = plt.subplots(2, 1, figsize=(9.0, 5.8), sharex=True)
        for lane in (-3.5, 0.0, 3.5):
            lat.axhline(lane, color="0.71", ls=":", lw=0.8)
        handles = []
        for method, color, style in zip(METHODS, colors, styles):
            for run in RUNS:
                times, positions, speeds = scenario_tracks[method, run]
                line, = lat.plot(times, positions, color=color, ls=style, lw=1.3, alpha=0.75)
                speed.plot(times, speeds, color=color, ls=style, lw=1.3, alpha=0.75)
                if run == 1:
                    handles.append(line)
        lat.set_ylabel("Lateral position y (m)")
        speed.set_ylabel("Longitudinal speed (km/h)")
        speed.set_xlabel("Time (s)")
        for ax in (lat, speed):
            ax.grid(axis="x", color="0.88", lw=0.7)
            ax.set_xlim(left=0)
        fig.suptitle(f"{scenario} | Bicycle, all 3 runs per method")
        fig.legend(handles, METHODS, loc="upper center", bbox_to_anchor=(0.5, 0.94), ncol=4, frameon=False)
        fig.tight_layout(rect=(0, 0, 1, 0.89))
        fig.savefig(out / f"{scenario}_y_v.png", dpi=200)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=DEFAULT_INPUT, help="Bicycle metrics and traj directory")
    parser.add_argument("--output", type=Path, help="analysis output directory (default: INPUT/analysis)")
    args = parser.parse_args()
    out = args.output or args.input / "analysis"
    try:
        cases = read_metrics(args.input / "metrics_ch5_bicycle.csv")
        summary = {(s, m, field): summarize(cases[s, m, r][field] for r in RUNS)
                   for s in SCENARIOS for m in METHODS for field in FIELDS}
        tracks = {s: {(m, r): read_trace(args.input / "traj" / (case_name((s, m, r)) + ".csv"),
                                       cases[s, m, r]["t_end"])
                      for m in METHODS for r in RUNS}
                  for s in ("S1-dense", "CI-7")}
        out.mkdir(parents=True, exist_ok=True)
        plot_trajectories(out, tracks)
        write_group_tables(out, summary)
        write_comparisons(out, cases, summary)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(2, f"分析失败　{exc}\n")
    print(f"已分析 {len(cases)} 条工况，报告与图已输出至 {out}")


if __name__ == "__main__":
    main()
