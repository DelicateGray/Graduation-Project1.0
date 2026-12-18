"""Audit the 20 s paired cut-in trajectories for the current and original maps."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from collections import defaultdict, deque
from pathlib import Path

from analyze_pilot20_trajectories import (ACTIONS, DT, LINES, W, actor_parameters,
                                         crossings, formatted_events, longest,
                                         read_csv, settled_lanes, spans)

ROOT = Path(__file__).resolve().parents[1] / "results_cpp/cutin_map_ab_20s"
SCENES = {"CI-01", "BS-01", "CH-01", "CI-7", "CI-6", "S5-mixed"}
COUNTS = {"v2ch3": 18, "v2ch4": 21, "v2ch5": 36, "v2base": 60, "ch5": 36}
MODES = {"0": "MCTS", "1": "DP", "2": "车道保持参考", "3": "IDM-MOBIL", "4": "Frenet"}
TS = [round(i * DT, 3) for i in range(801)]


def save(path, rows):
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def write_csv_even_if_empty(path, rows, fields):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fields)
        w.writeheader()
        w.writerows(rows)


def line_dwell(y, half_width, vx):
    """Measure time on one physical divider; bridge only small, short threshold excursions."""
    body_s = near_s = filtered_s = still_s = 0.0
    near_info = body_info = still_info = ""
    for m in LINES:
        dist = [abs(v - m) for v in y]
        body = [d <= z for d, z in zip(dist, half_width)]
        strict = [d <= .25 and v > 5 for d, v in zip(dist, vx)]
        filtered = strict.copy()
        for a, b in spans([not s for s in strict]):
            if a and b + 1 < len(y) and (b-a+1)*DT <= .101 and all(
                    vx[i] > 5.0 and dist[i] <= .30 for i in range(a, b+1)):
                filtered[a:b+1] = [True] * (b-a+1)
        duration, i, j = longest(TS, body)
        if duration > body_s:
            body_s, body_info = duration, f"{TS[i]:.3f}–{TS[j]:.3f}@{m:+.2f}"
        duration, _, _ = longest(TS, strict)
        near_s = max(near_s, duration)
        duration, i, j = longest(TS, filtered)
        if duration > filtered_s:
            filtered_s, near_info = duration, f"{TS[i]:.3f}–{TS[j]:.3f}@{m:+.2f}"
        # A vehicle can cover the stripe with its side for seconds even when
        # its center stays >0.25 m from the stripe. Bound lateral excursion
        # over the entire dwell, including intermediate extrema.
        low, high = deque(), deque()
        left = 0
        for i, p in enumerate(y):
            if not body[i] or vx[i] <= 5:
                low.clear()
                high.clear()
                left = i+1
                continue
            while low and y[low[-1]] >= p:
                low.pop()
            while high and y[high[-1]] <= p:
                high.pop()
            low.append(i)
            high.append(i)
            while y[high[0]] - y[low[0]] > .25:
                if low[0] == left:
                    low.popleft()
                if high[0] == left:
                    high.popleft()
                left += 1
            duration = round(TS[i]-TS[left], 3)
            if duration > still_s:
                still_s, still_info = duration, f"{TS[left]:.3f}–{TS[i]:.3f}@{m:+.2f}"
    return dict(body_s=body_s, body_period=body_info, center_near_s=near_s,
                center_near_debounced_s=filtered_s, center_near_period=near_info,
                body_stalled_s=still_s, body_stalled_period=still_info)


def reversal_counts(events, stable):
    reverse = []
    aborted = []
    for m in LINES:
        on_line = [e for e in events if e[1] == m]
        for first, second in zip(on_line, on_line[1:]):
            assert first[2] != second[2]
            reverse.append(second)
            dest = round((m + first[2]*W/2)/W)
            if not any(first[0] <= a and a+.50 <= second[0]+1e-8 and lane == dest
                       for a, _, lane in stable):
                aborted.append(second)
    return sorted(reverse), sorted(aborted)


def reversal_depths(events, aborted, y):
    result = []
    previous = {}
    for t, marker, direction in events:
        if (t, marker, direction) in aborted:
            start = previous[marker]
            section = y[round(start / DT):round(t / DT) + 1]
            depth = max((p-marker) * -direction for p in section)
            result.append(f"{start:.3f}–{t:.3f}@{marker:+.2f}:{depth:.3f}m")
        previous[marker] = t
    return "|".join(result)


def observed_cutins(meta, rows):
    result = []
    for slot, (info, _) in actor_parameters(meta).items():
        if not int(info[7]):
            continue
        origin, target = info[3], info[13]
        if abs(target-origin) < .1:
            continue
        y = [float(r[f"a{slot}_y"]) for r in rows]
        direction = math.copysign(1, target-origin)
        onset = next((t for t, v in zip(TS,y) if (v-origin)*direction >= .01),None)
        cross = next((t for t, v in zip(TS,y) if (v-(origin+target)/2)*direction >= 0),None)
        reached = next((t for t, v in zip(TS,y) if abs(v-target) <= .1),None)
        result.append(dict(actor=slot, origin_y=origin, target_y=target,
                           onset_s=onset, divider_s=cross, reached_target_s=reached))
    return result


def plan_opening(path):
    result = dict(first_plan_min_y=None, first_plan_max_y=None, first_plan_end_y=None,
                  first_plan_both_outer_lanes=None)
    if not path.is_file():
        return result
    with path.open(encoding="utf-8-sig") as f:
        frame = json.loads(f.readline())
    if frame["t"] != 0:
        raise ValueError(f"missing first viewer frame at {path}")
    points = frame["plan"]
    if len(points) == 61:
        y = [p[1] for p in points]
        result.update(first_plan_min_y=min(y), first_plan_max_y=max(y), first_plan_end_y=y[-1],
                      first_plan_both_outer_lanes=int(min(y)<LINES[0] and max(y)>LINES[1]))
    return result


def audit(folder, plant, version, suite, meta):
    name = meta["name"]
    metric, = read_csv(folder / f"metrics_{suite}_{plant}.csv")
    rows = read_csv(folder / "traj" / (name + ".csv"))
    if (metric["name"] != name or metric["metrics_valid"] != "1" or metric["error"] != "0"
            or abs(float(metric["t_end"])-20) > .001 or len(rows) != len(TS)
            or any(abs(float(r["t"])-t)>1e-6 for r, t in zip(rows, TS))):
        raise ValueError(f"incomplete case: {folder}")
    y = [float(r["ego_y"]) for r in rows]
    vx = [float(r["ego_vx"]) for r in rows]
    yaw = [float(r["ego_yaw"]) for r in rows]
    half_width = [(4.69*abs(math.sin(a)) + 1.85*abs(math.cos(a)))/2 for a in yaw]
    warm = round(2.5 / DT) + 1
    maxdev = max(abs(p) for p in y[:warm])
    whole_car = all(abs(p)+w < W/2 for p,w in zip(y[:warm],half_width[:warm]))
    warm_pass = maxdev <= .35 and whole_car
    stable = settled_lanes(y,TS)
    raw = sorted(e for m in LINES for e in crossings(y,TS,m))
    robust = sorted(e for m in LINES for e in crossings(y,TS,m,.12,.25))
    reversals, aborted = reversal_counts(robust,stable)
    raw_reversals,_ = reversal_counts(raw,stable)
    dwell = line_dwell(y,half_width,vx)
    events = observed_cutins(meta,rows)
    assert events, name
    actual_cutins = sum(e["reached_target_s"] is not None for e in events)
    c,off,fault = (int(metric[k]) for k in ("collision_obb","offroad","fault_stop_frames"))
    reasons = []
    if not warm_pass:
        reasons.append("起步偏移")
    if aborted:
        reasons.append("未稳入即折返")
    if dwell["center_near_debounced_s"] > 2:
        reasons.append("持续近线")
    if c:
        reasons.append("车身接触")
    if off:
        reasons.append("车身越界")
    if fault:
        reasons.append("故障停车")
    extended_reasons = list(reasons)
    if dwell["body_stalled_s"] > 2:
        extended_reasons.append("车身压线停滞")
    if actual_cutins < len(events):
        extended_reasons.append("周车切入未完成")
    digest = hashlib.sha256()
    for r in rows:
        digest.update((",".join(r[k] for k in ("ego_x","ego_y","ego_yaw","ego_vx","ego_vy","ego_r"))+"\n").encode("ascii"))
    first = int(rows[0]["plan_a0"])
    identifiers = dict(plant=plant, version=version, suite=suite, case=name,
                       scene=meta["scenario"], method=meta["method"],
                       planner=MODES[meta["planner_mode"]], seed=int(meta["run_id"]),
                       planner_seed=int(meta["planner_seed"]), controller_mask=meta["controller_mask"],
                       prediction_mode=meta["prediction_mode"])
    entry = dict(**identifiers, sample_count=len(TS), early_peak_m=maxdev, early_body_inside=int(whole_car),
                 early_pass=int(warm_pass), first_action=ACTIONS[first] if meta["planner_mode"]=="0" and 0<=first<len(ACTIONS) else "",
                 raw_cross_n=len(raw), raw_cross_events=formatted_events(raw),
                 confirmed_cross_n=len(robust), confirmed_cross_events=formatted_events(robust),
                 raw_reverse_n=len(raw_reversals), confirmed_reverse_n=len(reversals),
                 before_settled_n=len(aborted), before_settled_events=formatted_events(aborted),
                 aborted_excursions=reversal_depths(robust,aborted,y),
                 stable_lanes="|".join(f"{a:.3f}–{b:.3f}:{l:+d}" for a,b,l in stable),
                 **dwell, cutins_expected=len(events), cutins_complete=actual_cutins,
                 collision=c, offroad=off, fault_frames=fault, min_gap_m=metric["min_gap_m"],
                 min_road_margin_m=min(5.25-abs(p)-w for p,w in zip(y,half_width)),
                 observed_behavior_pass=int(not reasons), reasons="、".join(reasons),
                 interaction_and_behavior_pass=int(not reasons and actual_cutins==len(events)),
                 including_body_stall_pass=int(not extended_reasons), all_reasons="、".join(extended_reasons),
                 **plan_opening(folder/(name+".jsonl")), pose_fingerprint=digest.hexdigest())
    return entry, [dict(**identifiers, **e) for e in events]


def inventory(root, partial):
    sets = {}
    for plant in ("carsim","bicycle"):
        for version in ("current","early"):
            base = root/plant/version
            case_set = {}
            for suite, expected_count in COUNTS.items():
                manifest = base/"manifests"/(suite+".csv")
                if not manifest.exists() and partial:
                    continue
                selected = [r for r in read_csv(manifest) if r["scenario"] in SCENES]
                if len(selected) != expected_count:
                    raise ValueError(f"{manifest}: expected {expected_count}, got {len(selected)}")
                for r in selected:
                    if float(r["stop_time_s"])!=20 or float(r["ego_y_m"])!=0:
                        raise ValueError(f"unexpected run settings {r['name']}")
                    case_set[suite,r["name"]] = r
            sets[plant,version] = case_set
    for plant, version in sets:
        other = sets[plant,"current"]
        for key,r in sets[plant,version].items():
            if key in other and r != other[key]:
                raise ValueError(f"unpaired manifest {plant} {key}")
    return sets


def group(rows, fields):
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r[k] for k in fields)].append(r)
    return groups


def summarize(rows, dimensions):
    result=[]
    for key,rs in sorted(group(rows, dimensions).items()):
        result.append(dict(zip(dimensions,key), n=len(rs), early_pass=sum(r["early_pass"] for r in rs),
                max_early_y_m=max(r["early_peak_m"] for r in rs),
                has_reverse=sum(r["confirmed_reverse_n"]>0 for r in rs),
                unsettled_reversal=sum(r["before_settled_n"]>0 for r in rs),
                continuous_near_line=sum(r["center_near_debounced_s"]>2 for r in rs),
                footprint_stall=sum(r["body_stalled_s"]>2 for r in rs),
                max_near_s=max(r["center_near_debounced_s"] for r in rs),
                max_body_s=max(r["body_s"] for r in rs), contact=sum(r["collision"] for r in rs),
                offroad=sum(r["offroad"] for r in rs),
                fault=sum(r["fault_frames"]>0 for r in rs),
                interactions_completed=sum(r["cutins_complete"]==r["cutins_expected"] for r in rs),
                behavior_pass=sum(r["observed_behavior_pass"] for r in rs),
                interaction_and_behavior_pass=sum(r["interaction_and_behavior_pass"] for r in rs),
                including_body_stall_pass=sum(r["including_body_stall_pass"] for r in rs),
                opening_ref_available=sum(r["first_plan_both_outer_lanes"] is not None for r in rs),
                opening_ref_both_sides=sum((r["first_plan_both_outer_lanes"] or 0) for r in rs)))
    return result


def compare(rows):
    out=[]
    fields=["early_peak_m","early_pass","first_action","raw_cross_n","confirmed_reverse_n","before_settled_n",
            "center_near_debounced_s","body_s","body_stalled_s","cutins_complete","collision","offroad",
            "interaction_and_behavior_pass","including_body_stall_pass","reasons"]
    for (plant,suite,name),rs in sorted(group(rows,("plant","suite","case")).items()):
        if len(rs)!=2:
            continue
        versions={r["version"]:r for r in rs}
        a,b=versions["current"],versions["early"]
        item={k:b[k] for k in ("plant","suite","case","scene","method","planner","seed","planner_seed",
                               "controller_mask","prediction_mode")}
        for k in fields:
            item["current_"+k]=a[k]
            item["early_"+k]=b[k]
        for label, old_bad, new_bad in paired_failures(a,b):
            item[label+"_change"] = transition(old_bad,new_bad)
        item["same_rounded_ego_track"]=int(a["pose_fingerprint"]==b["pose_fingerprint"])
        item["introduced_contact"]=int(not a["collision"] and b["collision"])
        item["introduced_offroad"]=int(not a["offroad"] and b["offroad"])
        item["introduced_unsettled_reversal"]=int(not a["before_settled_n"] and b["before_settled_n"]>0)
        out.append(item)
    return out


def paired_failures(a,b):
    checks = {
        "opening": lambda r: not r["early_pass"],
        "unsettled": lambda r: r["before_settled_n"] > 0,
        "near_line": lambda r: r["center_near_debounced_s"] > 2,
        "body_stall": lambda r: r["body_stalled_s"] > 2,
        "contact": lambda r: r["collision"] > 0,
        "offroad": lambda r: r["offroad"] > 0,
        "incomplete_interaction": lambda r: r["cutins_complete"] < r["cutins_expected"],
        "overall": lambda r: not r["including_body_stall_pass"],
    }
    return [(name, criterion(a), criterion(b)) for name,criterion in checks.items()]


def transition(old_bad, new_bad):
    if old_bad:
        return "遗留" if new_bad else "改善"
    return "新增" if new_bad else "两版均通过"


def tally_changes(pairs, dimensions):
    result = []
    for key, cases in sorted(group(pairs,dimensions).items()):
        for column in cases[0]:
            if not column.endswith("_change"):
                continue
            outcomes = [r[column] for r in cases]
            result.append(dict(zip(dimensions,key), criterion=column[:-7], n=len(outcomes),
                               resolved=outcomes.count("改善"), remained=outcomes.count("遗留"),
                               introduced=outcomes.count("新增"), clean_both=outcomes.count("两版均通过")))
    return result


def report(path, runs, pairs):
    result=["# 切入工况 20 s 风险图配对验证","",
            f"核验 {len(runs)} 条闭环仿真轨迹，构成 {len(pairs)} 组同车模、同工况、同方法、同种子的配对。每条 801 帧，步长 25 ms。","",
            "起步取 0–2.5 s，车心距中道中心始终不超过 0.35 m 且完整有向车身留在中道。确认越线要求车心越过分道线 0.12 m 且持续 0.25 s；稳定入道要求进入目标车道中心 ±0.30 m 持续 0.50 s。未稳入就反穿同一条线计为回摆。合法换道后稳定巡航、再返回原车道单列为确认反穿。","",
            "中道中心为 y=0，两条分道线位于 y=±1.75 m。持续近线要求车速大于 5 m/s，车心距同一条分道线不超过 0.25 m 超过 2 s。按前次验证口径桥接不超过 0.10 s 且未超出 0.30 m 的短暂偏离。车身按长 4.69 m、宽 1.85 m 和每帧实际航向计算横向投影。车身压线停滞要求车速大于 5 m/s，车身持续覆盖同一条分道线超过 2 s，且这段时间车心横向全幅不超过 0.25 m。","",
            "综合通过要求自然居中起步、无未稳入即反穿、无持续近线、无车身接触与越界、无故障停车，并且脚本中的切入车辆都实际达到目标道中心 ±0.10 m。“含车身压线停滞的通过数”进一步要求通过横移停滞筛查。间距触发的周车若始终未到触发条件，单列到事件清单。首帧参考曲线和自车实走轨迹各自统计。","",
            "| 车模 | 规划方法 | 风险图 | 条数 | 起步通过 | 回摆 | 持续近线 | 压线停滞 | 接触 | 越界 | 交互完成 | 综合通过 | 含车身压线停滞的通过数 |",
            "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    early_mcts=[r for r in runs if r["version"]=="early" and r["planner"]=="MCTS"]
    current_mcts=[r for r in runs if r["version"]=="current" and r["planner"]=="MCTS"]
    if early_mcts and current_mcts:
        n=len(early_mcts)
        success=sum(r["including_body_stall_pass"] for r in early_mcts)
        opening=sum(r["early_pass"] for r in early_mcts)
        keep=sum(r["first_action"]=="CK" for r in early_mcts)
        peak=max(r["early_peak_m"] for r in early_mcts)
        prev=sum(r["early_pass"] for r in current_mcts)
        result[4:4]=[
            f"早期图在两种车模合计 {opening}/{n} 条 MCTS 与联合规划运行中通过起步检查，实验图为 {prev}/{len(current_mcts)} 条。早期版首动作有 {keep}/{n} 条为保速保持车道（CK），0–2.5 s 实际车心横向峰值最大为 {peak:.4f} m。",
            "",
            f"按包含车身压线停滞的全程判据，早期图综合通过 {success}/{n} 条。其余 {n-success} 条的原因和发生时刻见下表及逐轨迹明细。",
            ""]
    for r in summarize(runs,("plant","planner","version")):
        result.append("| {plant} | {planner} | {version} | {n} | {early_pass} | {unsettled_reversal} | {continuous_near_line} | {footprint_stall} | {contact} | {offroad} | {interactions_completed} | {interaction_and_behavior_pass} | {including_body_stall_pass} |".format(**r))
    result.extend(["","## 第三章 MCTS 与第五章联合规划的分场景结果","",
        "正式套件每个工况与方法含三组重复运行，表内同列两个数值按实验版→早期版排列。明细中 seed 对应场景 run_id，planner_seed 是实际搜索随机种子。异常列按出现该行为的运行条数计，同一条轨迹可能触发多个判据。","",
        "| 车模 | 套件 | 工况 | 方法 | 起步通过 | 回摆 | 车身压线停滞 | 接触 | 越界 | 周车完成切入 | 含车身压线停滞的通过数 |",
        "|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|"])
    selected = [r for r in runs if (r["suite"]=="v2ch3" and r["method"]=="MCTS")
                or (r["suite"] in ("v2ch5","ch5") and r["method"]=="joint")]
    dims = ("plant","suite","scene","method")
    grouped = group(summarize(selected,(*dims,"version")),dims)
    for key, group_rows in sorted(grouped.items()):
        by_version = {r["version"]:r for r in group_rows}
        if "current" in by_version and "early" in by_version:
            measures = ("early_pass","unsettled_reversal","footprint_stall","contact","offroad",
                        "interactions_completed","including_body_stall_pass")
            a,b = by_version["current"],by_version["early"]
            result.append("| "+" | ".join((*key,*(f'{a[k]}→{b[k]}' for k in measures)))+" |")
    result.extend(["","## MCTS 配对变化","",
        "改善表示原有异常在早期版消失，遗留表示两版都有该异常，新增表示仅早期版出现该异常。每条比较均使用同一车模、工况、规划/控制配置与随机种子。","",
        "| 车模 | 指标 | 配对数 | 改善 | 遗留 | 新增 | 两版均通过 |","|---|---|---:|---:|---:|---:|---:|"])
    labels=dict(opening="起步偏移",unsettled="未稳入折返",near_line="车心持续近线",body_stall="车身压线停滞",
                contact="车身接触",offroad="越界",incomplete_interaction="周车切入未完成",overall="综合（含压线停滞）")
    mcts_pairs = [p for p in pairs if p["planner"]=="MCTS"]
    for row in tally_changes(mcts_pairs,("plant",)):
        row["label"]=labels[row["criterion"]]
        result.append("| {plant} | {label} | {n} | {resolved} | {remained} | {introduced} | {clean_both} |".format(**row))
    result.extend(["","## 轨迹核查示例","",
        "下表优先列第三章 MCTS 和第五章联合控制，同一问题在每种车模各选一个条目。未稳入即折返的深度是车心越过该分道线后、返回前达到的最大距离。","",
        "| 车模 | 早期版运行 | 现象 | 实测量 |","|---|---|---|---|"])
    case_rank = {"v2ch3":0,"v2ch5":1,"ch5":2,"v2base":3}
    selected = sorted((r for r in runs if r["version"]=="early" and r["planner"]=="MCTS"),
                      key=lambda r:(case_rank.get(r["suite"],9),r["method"] not in ("MCTS","joint"),
                                    r["seed"],r["case"]))
    for plant in ("carsim","bicycle"):
        local=[r for r in selected if r["plant"]==plant]
        criteria = [
            ("起步偏移", lambda r:not r["early_pass"],
             lambda r:f'0–2.5 s 最大横向偏移 {r["early_peak_m"]:.3f} m'),
            ("未稳入即折返", lambda r:r["before_settled_n"],
             lambda r:r["aborted_excursions"].replace("|"," / ")),
            ("车身压线停滞", lambda r:r["body_stalled_s"]>2,
             lambda r:f'{r["body_stalled_period"]}，持续 {r["body_stalled_s"]:.3f} s'),
            ("车心持续近线", lambda r:r["center_near_debounced_s"]>2,
             lambda r:f'{r["center_near_period"]}，持续 {r["center_near_debounced_s"]:.3f} s'),
            ("车身接触", lambda r:r["collision"],
             lambda r:f'最小车身净距 {float(r["min_gap_m"]):.3f} m，仿真 OBB 接触'),
            ("越界", lambda r:r["offroad"],
             lambda r:f'车身与道路边界最小净距 {r["min_road_margin_m"]:.4f} m'),
            ("周车切入未完成", lambda r:r["cutins_complete"]<r["cutins_expected"],
             lambda r:f'实际完成 {r["cutins_complete"]}/{r["cutins_expected"]} 个切入'),
        ]
        for label, condition, describe in criteria:
            example=next((r for r in local if condition(r)),None)
            if example:
                result.append(f'| {plant} | {example["case"]} | {label} | {describe(example)} |')
    result.extend(["","## 首帧参考线与对照","",
        "参考曲线采自查看器第 0 帧的 61 个点。两侧越线指同一条首帧曲线同时覆盖 y<−1.75 m 与 y>+1.75 m。该指标可发现第一步虽保持车道、远端参考已来回改变横向目标的情况。",""])
    for row in summarize([r for r in runs if r["planner"]=="MCTS"],("plant","version")):
        result.append(f'- {row["plant"]} {row["version"]}，首帧参考线覆盖两侧车道 {row["opening_ref_both_sides"]}/{row["opening_ref_available"]} 条。')
    if pairs:
        result.append("")
        for (plant,),controls in sorted(group([p for p in pairs if p["planner"] not in ("MCTS","DP")],("plant",)).items()):
            result.append(f'- {plant} 的固定车道、IDM-MOBIL、Frenet 对照中，实验版和早期版的六维自车采样轨迹逐行一致 {sum(r["same_rounded_ego_track"] for r in controls)}/{len(controls)} 条。')
    result.extend(["","current 为实验版风险图，early 为早期 MATLAB 风险图。第三章、第五章与基线对照套件中的 MCTS 运行涉及相同工况和部分相同配置。各行合计为配置运行条数。","",
        "[逐工况与方法汇总](scenario_method.csv) · [每条运行、首动作与越线时刻](runs.csv) · [逐对变化](pairs.csv) · [各工况改善、遗留与新增](paired_changes.csv) · [早期版未通过条目](exceptions_early.csv) · [切入周车实测事件](actor_events.csv)",""])
    path.write_text("\n".join(result),encoding="utf8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,default=ROOT)
    parser.add_argument("--out",type=Path)
    parser.add_argument("--partial",action="store_true",help="Only inspect verified cases already written")
    args=parser.parse_args()
    root=args.root.resolve()
    out=args.out or root/("progress_analysis" if args.partial else "analysis")
    runs=[]; events=[]
    cache_path=root/"progress_analysis"/"audit_cache.json"
    code_versions = [p.stat().st_mtime_ns for p in (Path(__file__),Path(__file__).with_name("analyze_pilot20_trajectories.py"))]
    stored = json.loads(cache_path.read_text(encoding="utf8")) if cache_path.exists() else {}
    cache = stored.get("cases",{}) if stored.get("analyzer")==code_versions else {}
    for (plant,version),cases in inventory(root,args.partial).items():
        for (suite,name),meta in sorted(cases.items()):
            folder=root/plant/version/"runs"/suite/name
            stamp=folder/"execution.json"
            if args.partial and not stamp.exists():
                continue
            if json.loads(stamp.read_text("utf-8-sig")).get("verified") is not True:
                if args.partial:
                    continue
                raise ValueError(f"unverified case {folder}")
            identifier = "/".join((plant,version,suite,name))
            files=[stamp,folder/"traj"/(name+".csv"),folder/f"metrics_{suite}_{plant}.csv",folder/(name+".jsonl")]
            state = [p.stat().st_mtime_ns if p.exists() else None for p in files]
            state.append(hashlib.sha256(json.dumps(meta,sort_keys=True).encode()).hexdigest())
            cached = cache.get(identifier)
            if cached and cached[0]==state:
                _,r,e = cached
            else:
                r,e=audit(folder,plant,version,suite,meta)
                cache[identifier]=[state,r,e]
            runs.append(r)
            events.extend(e)
    pairs=compare(runs)
    if not args.partial and (len(runs)!=684 or len(pairs)!=342):
        raise ValueError(f"Incomplete experiment: {len(runs)} trajectories, {len(pairs)} pairs")
    print(f"Verified {len(runs)} trajectories / {len(pairs)} complete pairs",flush=True)
    if not runs:
        return
    cache_path.parent.mkdir(exist_ok=True,parents=True)
    pending=cache_path.with_suffix(".tmp")
    pending.write_text(json.dumps(dict(analyzer=code_versions,cases=cache), ensure_ascii=False),encoding="utf8")
    pending.replace(cache_path)
    out.mkdir(exist_ok=True,parents=True)
    save(out/"runs.csv",runs)
    save(out/"pairs.csv",pairs)
    save(out/"actor_events.csv",events)
    save(out/"scenario_method.csv",summarize(runs,("plant","suite","scene","method","planner","version")))
    save(out/"planner_groups.csv",summarize(runs,("plant","planner","version")))
    save(out/"paired_changes.csv",tally_changes(pairs,("plant","suite","scene","method","planner")))
    write_csv_even_if_empty(out/"exceptions_early.csv",[r for r in runs if r["version"]=="early" and not r["including_body_stall_pass"]],list(runs[0]))
    report(out/"report.md",runs,pairs)


if __name__=="__main__":
    main()
