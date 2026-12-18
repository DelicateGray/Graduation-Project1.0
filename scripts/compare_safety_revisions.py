"""Pair highway results by the complete archived scenario and method manifests."""
import statistics
import json

import summarize_scenario_v2 as report
from run_scenario_v2 import regression_case


def load_metrics(batch, selected_only=False):
    model = json.loads((batch / "model.json").read_text(encoding="utf-8"))
    audit = json.loads((batch / "vehicle_audit.json").read_text(encoding="utf-8"))
    if audit["batch_signature"] != model["signature"]:
        raise ValueError(f"Batch and audited vehicle differ in {batch}")
    records = {}
    for suite in report.SUITES:
        for case in report.csv_rows(batch / "manifests" / (suite + ".csv")):
            if case["scenario"].startswith("MG-") or (selected_only and not regression_case(suite, case)):
                continue
            work = batch / "runs" / suite / case["name"]
            stamp = json.loads((work / "execution.json").read_text(encoding="utf-8"))
            if not stamp["verified"] or stamp["signature"] != model["signature"]:
                raise ValueError(f"Unverified case in {work}")
            raw, = report.csv_rows(work / f"metrics_{suite}_carsim.csv")
            if raw["name"] != case["name"] or raw["plant"] != "carsim":
                raise ValueError(f"Wrong run in {work}")
            records[suite, case["name"]] = (case, raw)
    if len(records) != (33 if selected_only else 477):
        raise ValueError(f"Unexpected sample size {len(records)} in {batch}")
    return records


def same_design(first, second):
    if first.keys() != second.keys():
        raise ValueError("Different sets of paired case IDs")
    for key, (manifest, _) in first.items():
        if manifest != second[key][0]:
            raise ValueError(f"Inputs changed for {key}")


def paired_sheets(batch):
    root = batch.parent
    base = load_metrics(report.EXP / "results_cpp/scenario_v2/batch")
    final = load_metrics(batch)
    same_design(base, final)
    groups = [("第三章 MCTS", "v2ch3", "MCTS"), ("第三章 DP", "v2ch3", "DP"),
              ("第四章完整控制", "v2ch4", "full"), ("第四章纯跟踪", "v2ch4", "tracking"),
              ("第四章仅风险代价", "v2ch4", "risk_cost_only"), ("第四章仅 CBF", "v2ch4", "cbf_only"),
              ("第四章椭圆", "v2ch4", "ellipse"),
              ("第五章联合", "v2ch5", "joint"), ("第五章仅规划", "v2ch5", "ch3only"),
              ("第五章仅控制", "v2ch5", "ch4only"), ("第五章联合仅 CBF", "v2ch5", "joint_cbf"),
              ("外部基线 MCTS", "v2base", "mcts"), ("外部基线 DP", "v2base", "dp"),
              ("外部基线 IDM–MOBIL", "v2base", "idm_mobil"), ("外部基线 Frenet", "v2base", "frenet")]
    keys = list(base)
    def count(data, members, field):
        return sum(int(data[key][1][field]) for key in members)
    def average(data, members, field):
        return statistics.mean(float(data[key][1][field]) for key in members)
    result = []
    for label, suite, method in groups:
        members = [key for key in keys if key[0] == suite and base[key][0]["method"] == method]
        complete = [key for key in members if all(
            abs(float(data[key][1]["t_end"]) - float(data[key][0]["stop_time_s"])) < .00011
            for data in (base, final))]
        line = [label, len(members)]
        for field in ("collision_obb", "offroad"):
            line.extend(count(data,members,field) for data in (base,final))
        line.extend([len(complete)] + [average(data,complete,"v_mean_kmh") if complete else None
                                      for data in (base,final)])
        result.append(line)
    def unsafe(data):
        return {key for key,(_,run) in data.items() if run["collision_obb"]=="1" or run["offroad"]=="1"}
    old_unsafe,new_unsafe = unsafe(base),unsafe(final)
    union_note = (f"在全部 {len(keys)} 对运行中，碰撞或越界至少一项的运行由 {len(old_unsafe)} 次变为 {len(new_unsafe)} 次，"
                  f"其中 {len(old_unsafe-new_unsafe)} 对消除全部上述事件，{len(new_unsafe-old_unsafe)} 对新发。")
    overall = report.frame("修改前后","相同高速工况与种子下的修改前后对比",
                           union_note+"车速仅纳入两版均完成 15 s 的配对。各方法使用相同整车和相同周车脚本。",
                           ["方法","次数","原碰撞","新碰撞","原越界","新越界","足时配对","原均速 (km/h)","新均速 (km/h)"],result)
    subsets = [load_metrics(root/f"stage{n}_regression",True) for n in range(4)]
    focus = {k:v for k,v in base.items() if regression_case(k[0],v[0])}
    for subset in subsets:
        same_design(focus,subset)
    deterministic = ("collision_obb","offroad","min_gap_m","v_mean_kmh","v_end_kmh","jerk_rms")
    for key in focus:
        for data,reference in ((subsets[0],base),(subsets[3],final)):
            for f in deterministic:
                if data[key][1][f] != reference[key][1][f]:
                    raise ValueError(f"Same-stage focused/full replay mismatch: {key} {f}")
    families = [("相邻快车","v2ch3","LC"),("前车切出","v2ch3","CO"),("切入 CI-7","v2ch4","CI"),
                ("前车急刹","v2ch4","BR"),("联合切出","v2ch5","CO"),("联合密集跟驰","v2ch5","DN")]
    stage_rows = []
    for label,suite,family in families:
        members = [k for k,v in focus.items() if k[0]==suite and v[0]["scenario"].split("-")[0]==family]
        line = [label,len(members)]
        for subset in subsets:
            line.extend(count(subset,members,field) for field in ("collision_obb","offroad"))
        stage_rows.append(line)
    stages = report.frame("逐项复跑","相同种子下逐项增加安全措施的结果",
                          "每一阶段独立复跑全部 33 次。依次为原版、车身几何、叠加提前制动、再叠加求解失败停车。两列分别为碰撞与越界运行数。",
                          ["工况","次数","原碰撞","原越界","几何碰撞","几何越界","制动碰撞","制动越界","最终碰撞","最终越界"],stage_rows)
    details=[]
    for key in keys:
        case,old=base[key]
        _,new=final[key]
        line=[key[1],report.SUITES[key[0]],case["scenario"],case["method"],int(case["run_id"]),int(case["planner_seed"])]
        for field in ("collision_obb","offroad","min_gap_m","v_mean_kmh","t_end"):
            line.extend(float(r[field]) for r in (old,new))
        details.append(line)
    ledger=report.frame("逐次配对","新旧版 477 次逐工况配对",
                        "每行使用相同的种子、交通轨迹、算法配置和第四章 CarSim 自车。仿真结束时刻用于识别早停。",
                        ["标识","批次","工况","方法","重复","规划种子","原碰撞","新碰撞","原越界","新越界",
                         "原净距 (m)","新净距 (m)","原均速 (km/h)","新均速 (km/h)","原时长 (s)","新时长 (s)"],details,detail=True)
    return overall,stages,ledger
