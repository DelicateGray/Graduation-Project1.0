"""Create Chinese highway-only paper tables from the signed v2 CarSim batch."""

import argparse
import csv
from itertools import product
import json
import math
from pathlib import Path
import re
import statistics as st
import subprocess
import tempfile


EXP = Path(__file__).resolve().parents[1]
SUITES = {"v2ch3": "第三章", "v2ch4": "第四章", "v2ch5": "第五章", "v2base": "外部基线"}
FAMILIES = {"CI": "前车切入", "CO": "前车切出", "LC": "相邻快车", "DN": "密集跟驰",
            "BS": "双侧切入", "CH": "连续切入", "BR": "前车急刹"}
SOURCES = {"CI": "highD 普通切入", "CO": "highD 切出", "LC": "highD 相邻快车",
           "DN": "highD 三车跟驰", "BR": "highD 初始时距，工程制动强度",
           "BS": "highD 切入参数，工程双侧组合", "CH": "highD 切入参数，工程时序组合"}
STATS = {"min_gap_m": ("最小净距", "m"), "v_mean_kmh": ("平均纵向速度", "km/h"),
         "jerk_rms": ("纵向加加速度 RMS", "m/s³"), "plan_ms_mean": ("规划耗时", "ms"),
         "mpc_ms_mean": ("MPC 耗时", "ms")}
SUITE_STATS = {"v2ch3": ("min_gap_m", "v_mean_kmh", "plan_ms_mean"),
               "v2ch4": ("min_gap_m", "jerk_rms", "mpc_ms_mean"),
               "v2ch5": ("min_gap_m", "v_mean_kmh", "jerk_rms"),
               "v2base": ("min_gap_m", "v_mean_kmh", "plan_ms_mean")}
CASE_ID = ("suite", "scenario", "run_id")
PAIR_INPUTS = ("ego_x_m", "ego_y_m", "ego_v_mps", "mu", "n_actors", "route",
               "actors", "stop_time_s", "prediction_mode", "planner_seed")
PAPER_NOTE = ("碰撞只统计有效轨迹的观测时段，早停后的安全状态未知。连续指标以同工况、同种子、全部参比方法"
              "均足时的运行配对，报告均值±样本标准差。净距取自车相对所有周车在全程的最小包围盒欧氏距离。")


def csv_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def as_number(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (ValueError, TypeError):
        return None


def case_key(row):
    return tuple(row[k] for k in CASE_ID)


def check_control_metrics(raw, samples):
    """Recount solver calls and protection commands directly from the trajectory."""
    if "solver_attempts" not in raw:
        return
    statuses = [int(s["solver_status"]) for s in samples]
    sources = [int(s["control_source"]) for s in samples]
    attempts = sum(s != -100 for s in statuses)
    failures = sum(s not in (-100, 0) for s in statuses)
    counted = {"solver_attempts": attempts, "solver_nonzero": failures,
               "lead_brake_frames": sources.count(2), "plan_brake_frames": sources.count(3),
               "fault_stop_frames": sources.count(4),
               "holding_frames": sum(int(s["parking_hold"]) for s in samples)}
    if any(int(raw[k]) != v for k,v in counted.items()):
        raise ValueError("轨迹中的求解调用或安全指令次数与指标不符")
    fraction = as_number(raw["infeasible_ratio"])
    if (attempts and (fraction is None or not math.isclose(fraction, failures/attempts, rel_tol=1e-5))
            or (not attempts and fraction is not None)):
        raise ValueError("求解异常率与实际调用数不符")
    passed = (raw["collision"] == "0" and raw["offroad"] == "0" and counted["fault_stop_frames"] == 0
              and attempts > 0 and failures/attempts < .05)
    if int(raw["success"]) != int(passed):
        raise ValueError("综合成功标志与碰撞、越界或控制状态不符")


def inspect_run(batch, row, model):
    suite, name = row["suite"], row["name"]
    folder = batch / "runs" / suite / name
    stamp = folder / "execution.json"
    out = dict(status="未核验", reason="", paired=False, observed=False, full=False)
    if not stamp.exists():
        out["reason"] = "无完成记录"
        return out
    try:
        execution = json.loads(stamp.read_text(encoding="utf-8"))
        if not (execution["name"] == name and execution["suite"] == suite and
                execution["signature"] == model["signature"] and execution["returncode"] == 0
                and execution["verified"] is True):
            raise ValueError(execution.get("reason") or "执行记录身份、签名或退出码不符")
        records = csv_rows(folder / f"metrics_{suite}_carsim.csv")
        if len(records) != 1:
            raise ValueError("指标行数不为 1")
        raw = records[0]
        if (any(raw[k] != row[k] for k in ("name", "scenario", "method", "run_id", "chapter"))
                or raw["plant"] != "carsim" or raw["metrics_valid"] != "1" or raw["error"] != "0"):
            raise ValueError("模型、工况、策略或指标标志不符")
        dt = float(model["controller_step_s"])
        trace = folder / "traj" / (name + ".csv")
        samples = csv_rows(trace)
        if len(samples) < 2:
            raise ValueError("轨迹不足两帧")
        for i, sample in enumerate(samples):
            if (as_number(sample["t"]) is None or abs(float(sample["t"]) - i*dt) > .00011
                    or any(as_number(sample[k]) is None for k in ("ego_x","ego_y","ego_yaw","ego_vx"))):
                raise ValueError("轨迹时间轴中断或自车状态非有限")
        end, expected = float(samples[-1]["t"]), float(row["stop_time_s"])
        if (as_number(raw["t_end"]) is None or abs(float(raw["t_end"]) - end) > .00011
                or end > expected + .00011):
            raise ValueError("轨迹与指标结束时刻不符")
        if any(raw[k] not in ("0","1") for k in ("collision_obb", "offroad","stopped_early")):
            raise ValueError("安全标志缺失")
        check_control_metrics(raw, samples)
        full = abs(end - expected) < .00011
        obb, offroad = int(raw["collision_obb"]), int(raw["offroad"])
        values = {key: as_number(raw[key]) for key in STATS}
        if values["min_gap_m"] is None or values["v_mean_kmh"] is None:
            raise ValueError("关键安全或效率指标缺失")
        return dict(status="足时" if full else "早停", observed=True, full=full, paired=False,
                    reason="" if full else "轨迹早于计划时域结束", t_end=end, obb=obb,
                    offroad=offroad, emergency=int(any(x.get("plan_status") in ("6","7")
                                                      for x in samples)),
                    raw_metrics=raw, **values)
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
        out.update(status="核验失败", reason=str(exc))
        return out


def group(rows, keys):
    groups = {}
    for row in rows:
        key = tuple(row[k] for k in keys)
        groups.setdefault(key, []).append(row)
    return groups


def load_cases(batch):
    model = json.loads((batch/"model.json").read_text(encoding="utf-8"))
    rows = []
    for suite in SUITES:
        for row in csv_rows(batch/"manifests"/(suite+".csv")):
            row.update(suite=suite, family=row["scenario"].split("-")[0])
            if row["family"] == "MG":
                continue
            if row["family"] not in FAMILIES or not re.fullmatch(r"[\w.-]+", row["name"]):
                raise ValueError("未知工况编号 " + row["name"])
            if row["route"] != "straight":
                raise ValueError("高速工况路线与场景族不符 " + row["name"])
            row.update(inspect_run(batch, row, model))
            rows.append(row)
    if len({(r["suite"],r["name"]) for r in rows}) != len(rows):
        raise ValueError("重复工况名")
    for (suite, family), subjects in group(rows, ("suite","family")).items():
        methods = {r["method"] for r in subjects}
        for key, pair in group(subjects, CASE_ID).items():
            if (len(pair) != len(methods) or {r["method"] for r in pair} != methods
                    or len({tuple(r[k] for k in PAIR_INPUTS) for r in pair}) != 1):
                raise ValueError(f"不匹配的运行组 {key}")
            for r in pair:
                r["paired"] = all(s["full"] for s in pair)
    return rows, model


def mean_sd(values):
    vals = [v for v in values if v is not None]
    return (st.mean(vals) if vals else None, st.stdev(vals) if len(vals) > 1 else None)


def rounded(x):
    return "—" if x is None else f"{x:.2f}"


def plusminus(mean, sd):
    return rounded(mean) if sd is None else f"{mean:.2f} ± {sd:.2f}"


def ratio(hit, total):
    return f"{hit}/{total}" if total else "—"


def frame(name, title, note, columns, rows, **extra):
    return dict(name=name, title=title, note=note, headers=columns, rows=rows, **extra)


def fault_stops(cases):
    return sum(int(r["raw_metrics"]["fault_stop_frames"]) > 0 for r in cases if r["observed"])


def coverage(rows, model=None):
    header = ["批次","独立工况","方法数","计划","有效","足时","早停","核验失败","未核验","OBB 碰撞","道路越界"]
    revised = (model or {}).get("safety_stage",0) == 3
    if revised:
        header.append("故障停车")
    values = []
    for (suite,), cases in group(rows, ("suite",)).items():
        values.append([SUITES[suite],len({r["scenario"] for r in cases}),len({r["method"] for r in cases}),
                       len(cases),sum(r["observed"] for r in cases),sum(r["full"] for r in cases),
                       sum(r["status"]=="早停" for r in cases),sum(r["status"]=="核验失败" for r in cases),
                       sum(r["status"]=="未核验" for r in cases),sum(r.get("obb",0) for r in cases),
                       sum(r.get("offroad",0) for r in cases)])
        if revised:
            values[-1].append(fault_stops(cases))
    braking = ("各参比方法共用前车制动保护和相同的应急执行限幅。闭环制动与驻停性能另用三个直道工况验证。"
               if (model or {}).get("safety_stage",0)>=2 else
               "本批次反映该控制组合下的响应，未单独测量最大制动能力。")
    if revised:
        braking += "足时按仿真时长判定。故障停车指一次运行中至少出现一次求解故障停车指令，碰撞与越界按物理轨迹单独统计。"
    return frame("运行覆盖","CarSim 高速闭环实验覆盖",
                 f"从正式清单筛得 {len(rows)} 次高速直道运行，各表按该范围计算。自车使用 CarSim 2020.0 东风整车模型，周车按工况脚本运动。沿用第四章 OPT_SC=3 目标速度控制和四轮附加转矩。"+braking+"有效数含足时及早停。",header,values)


def chapter(suite, rows, revised=False):
    sub = [r for r in rows if r["suite"] == suite]
    metrics = SUITE_STATS[suite]
    by_family = suite != "v2ch5"
    keys = ("family","method") if by_family else ("method",)
    common = ["场景族","方法","计划","有效","足时","早停","核验失败","未核验","OBB 碰撞","道路越界","越界/有效","配对足时"]
    headers = common + [f"{STATS[m][0]} {k} ({STATS[m][1]})" for m in metrics for k in ("均值","SD")]
    paper_h = ["场景族","方法","有效/计划","碰撞/有效","越界/有效","配对 n"] + [f"{STATS[m][0]} ({STATS[m][1]})" for m in metrics]
    # A supervised run can reach its horizon without invoking the MPC solver.
    # Keep its physical measurements; exclude that scenario/seed from timing for all peers.
    metric_keys = {}
    complete_groups = group([r for r in sub if r["paired"]], CASE_ID)
    for metric in metrics:
        if any(r["paired"] and r.get(metric) is None for r in sub):
            metric_keys[metric] = {key for key, peers in complete_groups.items()
                                   if all(r.get(metric) is not None for r in peers)}
            headers.append(STATS[metric][0] + " 配对 n")
    if revised:
        headers.append("故障停车")
        paper_h.append("故障停车/有效")
    values, paper = [], []
    for k, cases in group(sub,keys).items():
        label, method = FAMILIES[k[0]] if by_family else "六类高速场景", k[-1]
        observed = sum(r["observed"] for r in cases)
        obb = sum(r.get("obb",0) for r in cases)
        departures = sum(r.get("offroad",0) for r in cases)
        pool = [r for r in cases if r["paired"]]
        samples = {m:[r[m] for r in pool if m not in metric_keys or case_key(r) in metric_keys[m]]
                   for m in metrics}
        stats = [mean_sd(samples[m]) for m in metrics]
        full = sum(r["full"] for r in cases)
        values.append([label,method,len(cases),observed,full,observed-full,
                       sum(r["status"]=="核验失败" for r in cases),sum(r["status"]=="未核验" for r in cases),
                       obb,departures,departures/observed if observed else None,len(pool)] + [v for pair in stats for v in pair])
        values[-1].extend(len(samples[m]) for m in metric_keys)
        paper.append([label,method,ratio(observed,len(cases)),ratio(obb,observed),ratio(departures,observed),len(pool)] +
                     [plusminus(*pair) + (f" (n={len(samples[m])})" if m in metric_keys else "")
                      for m,pair in zip(metrics,stats)])
        if revised:
            fault_count = fault_stops(cases)
            values[-1].append(fault_count)
            paper[-1].append(ratio(fault_count,observed))
    title = {"v2ch3":"长时域规划的分场景对比","v2ch4":"控制器的分场景消融",
             "v2ch5":"联合规划控制与单模块对比","v2base":"相同工况下的规划基线对比"}[suite]
    note = PAPER_NOTE + "越界按车身外轮廓超出道路边界判定。车速取全时段车身纵向速度的样点算术均值，保留负值、失控及几何相交后的样点。"
    if revised:
        note += "故障停车统计曾触发相应保护指令的运行，同一运行也可发生碰撞或越界。"
    if suite == "v2ch5":
        note += "每族选一工况，每次足时配对运行等权。预测采用项目内置 LSTM 权重，第二章最终网络尚未接入。"
        diagnostics = []
        for method in ("joint","joint_cbf"):
            observed = [r for r in sub if r["method"] == method and r["observed"]]
            negative = sum(r["v_mean_kmh"] < 0 for r in observed)
            ratios = [as_number(r["raw_metrics"]["infeasible_ratio"]) for r in observed]
            ratios = [v for v in ratios if v is not None]
            mpc_failed = sum(v >= .05 for v in ratios)
            diagnostics.append((mpc_failed,negative,len(observed),len(ratios)))
        rate_label = "MPC 非零状态步数占比" if not revised else "MPC 非零返回次数占实际求解调用比例"
        if diagnostics[0] == diagnostics[1]:
            mpc_failed,negative,n,with_ratio = diagnostics[0]
            note += (f"joint 与 joint_cbf 各有 {mpc_failed}/{with_ratio} 次运行的{rate_label}≥5%，"
                     f"各有 {negative}/{n} 次运行的全程平均纵向速度为负，均保留。")
        else:
            for method,(failed,negative,n,with_ratio) in zip(("joint","joint_cbf"),diagnostics):
                note += f"{method} 有 {failed}/{with_ratio} 次的{rate_label}≥5%，有 {negative}/{n} 次平均纵向速度为负。"
        if revised:
            note += "未调用 MPC 的采样点排除在异常率分母之外。"
    else:
        note += "耗时是该机并发批次的观测值，单车实时性能需另行测量。"
    if suite == "v2ch4":
        note += "原切入网格的活动周车为一辆。各场景族分别比较其共同参试方法。"
    if metric_keys:
        note += "缺测的连续指标只统计该指标在各参比方法均有观测的配对，单元格另列该指标的样本数。"
    return frame(SUITES[suite],title,note,headers,values,
                 paper_headers=paper_h,paper_rows=paper,percent_cols=[10])


def exact_signed_rank(differences):
    ds = [v for v in differences if abs(v) > 1e-9]
    if not ds:
        return 1.0 if differences else None
    # Round at a finer precision than the exported gap before ranking absolute ties.
    magnitudes = [round(abs(v),9) for v in ds]
    ranks = [sum(1 for a in magnitudes if a < x) + (magnitudes.count(x)+1)/2 for x in magnitudes]
    observed = abs(sum(r if d > 0 else -r for r,d in zip(ranks,ds)))
    exceed = sum(abs(sum(s*r for s,r in zip(signs,ranks))) >= observed-1e-9
                 for signs in product((-1,1), repeat=len(ds)))
    return exceed/(2**len(ds))


def baseline_test(rows):
    base = [r for r in rows if r["suite"] == "v2base" and r["paired"]]
    answers = []
    for other in ("dp","idm_mobil","frenet"):
        diffs = []
        for (scenario,), cases in group(base,("scenario",)).items():
            pairs = group(cases,("run_id",))
            if len(pairs) != 5:
                continue
            ds = []
            for subjects in pairs.values():
                vals = {r["method"]: r["min_gap_m"] for r in subjects}
                ds.append(vals["mcts"]-vals[other])
            diffs.append(st.median(ds))
        answers.append([other,len(diffs),sum(abs(v)>1e-9 for v in diffs),
                        st.median(diffs) if diffs else None,exact_signed_rank(diffs),None])
    valid = sorted((x for x in answers if x[4] is not None), key=lambda v:v[4])
    adjusted = 0
    for i, line in enumerate(valid):
        adjusted = max(adjusted, (len(answers)-i)*line[4])
        line[5] = min(1,adjusted)
    return frame("基线配对","最小净距的基线配对检验",
                 "每个工况取五个种子的 MCTS 减参比方法之差的中位数，再跨工况做双侧精确符号秩检验，零差剔除，三项比较按 Holm 校正。工况为预设模板，推断仅供探索。",
                 ["参比方法","齐全工况数","非零差工况数","净距差中位数 (m)","双侧 p","Holm 校正 p"],answers)


def parameter_table(params):
    fields = [("cut_in_following","gap_m","普通切入","保险杠间距 (m)"),
              ("cut_in_following","closing_speed_mps","普通切入","后车闭合速度 (m/s)"),
              ("cut_in_following","lateral_speed_mps","普通切入","横向速度幅值 (m/s)"),
              ("cut_out","exposed_gap_m","切出","暴露间距 (m)"),
              ("hard_brake","decel_mps2","急刹","峰值减速度幅值 (m/s²)"),
              ("hard_brake","initial_thw_s","急刹","初始跟车时距 (s)"),
              ("fast_rear","gap_m","相邻快后车","保险杠间距 (m)"),
              ("fast_rear","closing_speed_mps","相邻快后车","闭合速度 (m/s)"),
              ("dense_following","min_gap_m","密集跟驰","相邻对最小间距 (m)")]
    vals = []
    for family, metric, name, var in fields:
        q = params["families"][family]["metrics"][metric]
        vals.append([name,var,q["n"],q["p10"],q["p50"],q["p90"]])
    strict = params["families"]["cut_in"]["events"]
    recordings = params["recordings"]
    tracks = sum(r["tracks"] for r in recordings)
    locations = len({r["location"] for r in recordings})
    return frame("数据参数","highD 事件的参数分布",
                 f"highD 共 {len(recordings)} 段录制、{locations} 处地点、{tracks:,} 条车辆轨迹。普通切入要求目标后车将切入车识别为直接前车。其 3 s 内观测到纵向投影重叠的子集仅 {strict} 例。每事件等权。",
                 ["事件","参数","有效事件数","P10","P50","P90"],vals,
                 paper_rows=[r[:3] + [rounded(v) for v in r[3:]] for r in vals])


def braking_calibration(batch):
    folder = batch.parent.parent / "brake_calibration"
    validation = json.loads((folder/"vehicle_validation.json").read_text(encoding="utf-8"))
    audit = json.loads((batch/"vehicle_audit.json").read_text(encoding="utf-8"))
    if validation["source_template_sha256"] != audit["template_sha256"]:
        raise ValueError("制动验证与正式运行的 CarSim 模板不同")
    cases = [r for r in csv_rows(folder/"calibration_summary.csv") if r["mode"]=="final"]
    cases.sort(key=lambda r: float(r["nominal_speed_kmh"]))
    if ([float(r["nominal_speed_kmh"]) for r in cases] != [30,60,80]
            or not all(r["final_hold_pass"] == "True" and int(r["torque_limit_per_wheel_Nm"]) == 650
                       for r in cases) or not validation["all_final_hold_tests_passed"]):
        raise ValueError("三个闭环制动工况校验失败")
    values = [[int(r["nominal_speed_kmh"]), float(r["input_v_mps"]), float(r["first_below_0p1_s"]),
               float(r["distance_to_0p1_m"]), float(r["hold_duration_s"]),
               1000*float(r["hold_max_rollback_m"])] for r in cases]
    return frame("制动与驻停","独立制动与驻停验证",
                 "第四章 CarSim 东风整车，直路附着系数 0.85。行驶 1 s 后施加应急制动，每轮附加转矩幅值上限 650 N·m。自制动施加时刻起，记录绝对纵向速度首次降至 0.10 m/s 的时间与距离。三个试验均满足至少 5 s 驻停要求，独立于高速交通工况。",
                 ["标称初速 (km/h)","制动初速 (m/s)","制停时间 (s)","制停距离 (m)",
                  "驻停时长 (s)","最大回退 (mm)"], values,
                 paper_rows=[[r[0]] + [rounded(x) for x in r[1:]] for r in values])


def scenarios(rows):
    overview, detail = [], []
    for (suite,scenario), cases in group(rows,("suite","scenario")).items():
        r=cases[0]
        n=int(r["n_actors"])
        family=r["family"]
        source = "原第四章切入网格" if suite=="v2ch4" and family=="CI" else SOURCES[family]
        variant=int(scenario.split("-")[-1])
        behavior={"CI":"切入目标车道","CO":"前车切出，显露前车减速",
                  "LC":"快后车减速让行" if variant==2 else "相邻后车快速接近",
                  "DN":"同车道三车跟驰，两侧有车","BR":"前车纵向制动",
                  "BS":"双侧同步切入" if variant==1 else "双侧错时切入",
                  "CH":"前车先行，后车随后切入"}
        detail.append([SUITES[suite], scenario,FAMILIES[family],behavior[family],n,len({s["method"] for s in cases}),
                       len({s["run_id"] for s in cases}),float(r["stop_time_s"]),source,
                       (r["parameter_source"] or source).replace(" | ","\n")])
    for (suite,family), cases in group(rows,("suite","family")).items():
        r=cases[0]
        nums=sorted({int(s["n_actors"]) for s in cases})
        source = "原第四章切入网格" if suite=="v2ch4" and family=="CI" else SOURCES[family]
        overview.append([SUITES[suite],FAMILIES[family],len({s["scenario"] for s in cases}),
                        str(nums[0]) if len(nums)==1 else f"{nums[0]}–{nums[-1]}",
                        len(cases),source])
    note="周车数按有效交通参与者计，不含自车。来源栏标明自然驾驶参数、原有工况网格及工程合成的交互时序。"
    return (frame("场景覆盖","场景库与参数来源",note,["批次","场景族","工况数","周车数","计划运行","参数来源"],overview),
            frame("工况清单","逐工况配置",note,["批次","工况","场景族","交通行为","周车数","方法数","种子数",
                  "时域 (s)","来源","配置采用的参数与限幅"],detail,detail=True))


def ledger(rows, revised=False):
    values = []
    fields = ["solver_attempts","solver_nonzero","lead_brake_frames","plan_brake_frames",
              "fault_stop_frames","holding_frames"]
    for r in rows:
        values.append([SUITES[r["suite"]],r["name"],r["scenario"],r["method"],int(r["run_id"]),
                       int(r["planner_seed"]),r["status"],r["reason"],int(r["paired"]),
                       r.get("t_end"),r.get("obb"),r.get("offroad"),r.get("emergency")] + [r.get(k) for k in STATS])
        if revised:
            values[-1].extend(int(r["raw_metrics"][k]) if r["observed"] else None for k in fields)
    titles = ["实际求解次数","非零返回次数","前车制动帧数","规划应急制动帧数",
              "故障停车指令帧数","驻停保持帧数"] if revised else []
    return frame("运行明细","逐次 CarSim 闭环运行",
                 "配对值为 1 表示同工况同种子的全部参比方法均完成时域。触发应急列记录规划状态 6 或 7。"
                 + ("实际求解次数剔除跳过调用的控制帧（状态 −100）。" if revised else ""),
                 ["批次","运行标识","工况","方法","种子编号","规划种子","记录状态","缺失或早停原因",
                  "足时配对","末时刻 (s)","OBB 碰撞","越界","触发应急"] +
                 [f"{v} ({u})" for v,u in STATS.values()] + titles,values,detail=True)


def text_value(value):
    if isinstance(value,float):
        return f"{value:.4f}".rstrip("0").rstrip(".")
    return "—" if value is None else str(value)


def tex_escape(x):
    s = text_value(x)
    chars = {"&": r"\&","%": r"\%","_":r"\_","#":r"\#","$":r"\$",
             "±":r"$\pm$","≥":r"$\geq$","≤":r"$\leq$","³":r"$^{3}$","²":r"$^{2}$","–":"--"}
    return "".join(chars.get(c,c) for c in s)


def export_text(sheets, output):
    md, tex = [], ["% UTF-8; use XeLaTeX + ctex + booktabs + graphicx.\n"]
    for i,t in enumerate(s for s in sheets if not s.get("detail")):
        header = t.get("paper_headers",t["headers"])
        rows = t.get("paper_rows",t["rows"])
        md.extend(["## "+t["title"],"",t["note"],"",
                   "| "+" | ".join(header)+" |","| "+" | ".join(["---"]*len(header))+" |"])
        md.extend("| "+" | ".join(text_value(v) for v in row)+" |" for row in rows)
        md.append("")
        # Split long result tables across independent floats at family boundaries.
        groups = []
        for row in rows:
            if not groups or (len(groups[-1]) >= 16 and groups[-1][-1][0] != row[0]):
                groups.append([])
            groups[-1].append(row)
        for part,data in enumerate(groups):
            title = t["title"] + (f"（{part+1}/{len(groups)}）" if len(groups)>1 else "")
            tex.extend([r"\begin{table}[htbp]",r"\centering\small",
                        r"\caption{"+title+"}",r"\label{tab:scenario-v2-"+f"{i+1}-{part+1}"+"}",
                        r"\resizebox{\ifdim\width>\linewidth\linewidth\else\width\fi}{!}{%",
                        r"\begin{tabular}{ll"+"r"*(len(header)-2)+"}",
                        r"\toprule", " & ".join(tex_escape(x) for x in header)+r" \\",r"\midrule"])
            tex.extend(" & ".join(tex_escape(v) for v in row)+r" \\" for row in data)
            tex.extend([r"\bottomrule",r"\end{tabular}}",r"\par\smallskip",
                        r"\begin{minipage}{\linewidth}\footnotesize "+tex_escape(t["note"])+r"\end{minipage}",
                        r"\end{table}",""])
    (output/"论文三线表.tex").write_text("\n".join(tex),encoding="utf-8")
    (output/"论文表格.md").write_text("\n".join(md),encoding="utf-8")


def export_run_csv(rows, model, output):
    raw_fields = list(dict.fromkeys(k for row in rows for k in row.get("raw_metrics",{})))
    if not raw_fields:
        raw_fields = ["name","chapter","scenario","method","plant","run_id"]
    extra = ["suite","verification_status","verification_reason","observed","full_horizon","paired",
             "batch_signature","metrics_path","trajectory_path","execution_path","ever_emergency"]
    signature = model["signature"]
    with (output/"CarSim逐次指标.csv").open("w",encoding="utf-8-sig",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=extra+raw_fields)
        writer.writeheader()
        for row in rows:
            suite,name=row["suite"],row["name"]
            folder=Path("runs")/suite/name
            record={k: row.get(k) for k in ("name","chapter","scenario","method","run_id")}
            record.update(row.get("raw_metrics",{}))
            record.update(suite=suite,verification_status=row["status"],verification_reason=row["reason"],
                          observed=int(row["observed"]),full_horizon=int(row["full"]),paired=int(row["paired"]),
                          batch_signature=signature,metrics_path=(folder/f"metrics_{suite}_carsim.csv").as_posix(),
                          trajectory_path=(folder/"traj"/(name+".csv")).as_posix(),
                          execution_path=(folder/"execution.json").as_posix(),ever_emergency=row.get("emergency"))
            writer.writerow(record)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--batch",type=Path)
    p.add_argument("--params",type=Path, default=EXP/"scenarios/scenario_params.json")
    p.add_argument("--out",type=Path)
    p.add_argument("--preview-dir",type=Path)
    p.add_argument("--compare-revisions",action="store_true",help="Include original and staged same-seed reruns from the revision experiment")
    p.add_argument("--node",type=Path, default=Path.home()/".cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin/node.exe")
    args=p.parse_args()
    if args.batch is None:
        leaf = "revision/full" if args.compare_revisions else "batch"
        args.batch = EXP/"results_cpp/scenario_v2"/leaf
    if args.out is None:
        args.out = EXP/"outputs/scenario_v2"
        if args.compare_revisions:
            args.out = args.out/"修订后"
    rows,model=load_cases(args.batch)
    library, detail=scenarios(rows)
    revised = model.get("safety_stage",0) == 3
    sheets=[coverage(rows,model)] + [chapter(s,rows,revised) for s in SUITES] + [
            baseline_test(rows),library,parameter_table(json.loads(args.params.read_text(encoding="utf-8"))),
            detail,ledger(rows,revised)]
    if args.compare_revisions:
        if model.get("safety_stage")!=3 or model.get("regression_only"):
            raise ValueError("Final-stage, full highway batch required for revision comparison")
        from compare_safety_revisions import paired_sheets
        comparison,stages,paired = paired_sheets(args.batch)
        comparison["note"] += "修订版对各参比方法使用相同的制动保护与故障停车策略。该表衡量整套修订的作用。"
        sheets[1:1]=[comparison,stages,braking_calibration(args.batch)]
        sheets.append(paired)
    if any(r["status"] == "未核验" for r in rows):
        completed = sum(r["status"] != "未核验" for r in rows)
        for sheet in sheets:
            sheet["note"] = f"中期快照（已核验 {completed}/{len(rows)} 项）。" + sheet["note"]
    args.out.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="scenario-paper-") as temp:
        tmp=Path(temp)
        payload=tmp/"data.json"
        payload.write_text(json.dumps({"sheets":sheets},allow_nan=False,ensure_ascii=False),encoding="utf-8")
        builder=Path(__file__).with_name("render_scenario_v2_workbook.mjs")
        cmd=[args.node,builder,payload,args.out/"论文结果.xlsx"]
        if args.preview_dir:
            cmd.append(args.preview_dir)
        subprocess.run(cmd,check=True)
    export_text(sheets,args.out)
    export_run_csv(rows,model,args.out)
    print(f"{len(rows)} planned, {sum(r['observed'] for r in rows)} observed, "
          f"{sum(r['full'] for r in rows)} full, {sum(r['paired'] for r in rows)} paired.")


if __name__=="__main__":
    main()
