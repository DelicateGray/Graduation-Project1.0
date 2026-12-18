"""Build editable thesis tables from the same verified runs used for the workbook."""
import argparse
import json
from pathlib import Path
from collections import Counter

from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

import summarize_scenario_v2 as report


METHODS = {
    "MCTS": "MCTS", "mcts": "MCTS", "DP": "DP", "dp": "DP",
    "full": "完整控制器", "ellipse": "椭圆屏障", "tracking": "纯跟踪",
    "risk_cost_only": "仅风险代价", "cbf_only": "仅风险屏障",
    "joint": "联合规划与控制", "ch3only": "仅长时域规划",
    "ch4only": "仅短时域避障控制", "joint_cbf": "规划与屏障控制",
    "idm_mobil": "IDM + MOBIL", "frenet": "Frenet 采样",
}


def fonts(run, size, bold=False):
    run.font.name = "Times New Roman"
    run.font.size = Pt(size)
    run.font.bold = bold
    run._element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"), "宋体")


def para(parent, text, size=10, before=0, after=0, bold=False, align=None, page=False):
    p = parent.add_paragraph()
    p.paragraph_format.space_before = Pt(before)
    p.paragraph_format.space_after = Pt(after)
    p.paragraph_format.line_spacing = 1.12
    if page:
        p.paragraph_format.page_break_before = True
    if align is not None:
        p.alignment = align
    fonts(p.add_run(text), size, bold)
    return p


def rule(parent, side, size):
    tag = OxmlElement("w:"+side)
    tag.set(qn("w:val"), "single" if size else "nil")
    if size:
        tag.set(qn("w:sz"), str(size))
        tag.set(qn("w:color"), "1C1C1C")
    parent.append(tag)


def paper_table(doc, title, headers, rows, widths, notes, first_group=False, page=False):
    caption = para(doc, title, 11.5, before=9, after=4, bold=True,
                   align=WD_ALIGN_PARAGRAPH.CENTER, page=page)
    caption.paragraph_format.keep_with_next = True
    t = doc.add_table(rows=1+len(rows), cols=len(headers))
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    t.autofit = False
    borders = OxmlElement("w:tblBorders")
    for side in ("top","left","bottom","right","insideH","insideV"):
        rule(borders, side, 10 if side in ("top","bottom") else 0)
    t._tbl.tblPr.append(borders)
    margins = OxmlElement("w:tblCellMar")
    for side, twips in (("top",14), ("bottom",13), ("left",50), ("right",50)):
        val = OxmlElement("w:"+side)
        val.set(qn("w:w"),str(twips))
        val.set(qn("w:type"),"dxa")
        margins.append(val)
    t._tbl.tblPr.append(margins)
    for col, cm in zip(t.columns, widths):
        col.width = Cm(cm)
    for i, values in enumerate([headers]+rows):
        row = t.rows[i]
        row._tr.get_or_add_trPr().append(OxmlElement("w:cantSplit"))
        for j, (cell, text) in enumerate(zip(row.cells, values)):
            cell.width = Cm(widths[j])
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            if i == 0:
                b = OxmlElement("w:tcBorders")
                rule(b,"bottom",5)
                cell._tc.get_or_add_tcPr().append(b)
            p = cell.paragraphs[0]
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p.paragraph_format.space_after = Pt(0)
            p.paragraph_format.line_spacing = Pt(15)
            fonts(p.add_run(str(text)), 10.5, bold=i==0)
    t.rows[0]._tr.get_or_add_trPr().append(OxmlElement("w:tblHeader"))
    if first_group:
        start = 0
        while start < len(rows):
            end = start+1
            while end < len(rows) and rows[start][0]==rows[end][0]:
                end += 1
            if end > start+1:
                for i in range(start+2, end+1):
                    t.cell(i,0).text = ""
                cell = t.cell(start+1,0).merge(t.cell(end,0))
                # Word retains paragraphs from empty merged cells.
                for extra in cell.paragraphs[1:]:
                    cell._tc.remove(extra._p)
            start = end
    p = para(doc, "注　"+notes, 9, before=3, after=1)
    p.paragraph_format.keep_together = True
    return t


def chapter_table(doc, suite, rows, title, last_header, notes, page=False, revised=False):
    sheet = report.chapter(suite, rows, revised=revised)
    source = [dict(zip(sheet["paper_headers"], row)) for row in sheet["paper_rows"]]
    last_key = "平均纵向速度 (km/h)" if suite=="v2ch3" else "纵向加加速度 RMS (m/s³)"
    formatted = [[r["场景族"],METHODS[r["方法"]],r["碰撞/有效"],r["越界/有效"],r["配对 n"],
                  r["最小净距 (m)"],r[last_key]] for r in source]
    headers = ["场景","方法","碰撞/有效","越界/有效","配对 n","最小净距 / m",last_header]
    widths = [1.9,2.3,1.95,1.95,1.3,3.05,4.05]
    if revised:
        headers.insert(4,"故障停车\n/有效")
        for values,s in zip(formatted,source):
            values.insert(4,s["故障停车/有效"])
        widths = [1.75,2.25,1.8,1.8,1.7,1.2,2.75,3.45]
    return paper_table(doc,title,headers,formatted,widths,notes,first_group=True,page=page)


def revision_tables(doc, batch, rows):
    from compare_safety_revisions import load_metrics, paired_sheets

    overall, stages, ledger = paired_sheets(batch)
    previous = [dict(zip(overall["headers"], line)) for line in overall["rows"]]
    focus_methods = {"第三章 MCTS":("v2ch3","MCTS"), "第三章 DP":("v2ch3","DP"),
                     "第四章完整控制":("v2ch4","full"), "第四章纯跟踪":("v2ch4","tracking"),
                     "第五章联合":("v2ch5","joint"), "第五章仅控制":("v2ch5","ch4only")}
    def before_after(left,right):
        return f"{left} → {right}"

    def speed_format(x):
        return "—" if x is None else f"{x:.1f}"

    data = []
    for row in previous:
        label = row["方法"]
        if label not in focus_methods:
            continue
        suite, method = focus_methods[label]
        members = [r for r in rows if r["suite"]==suite and r["method"]==method]
        if len(members)!=row["次数"]:
            raise ValueError(f"修订前后分组不符 {label}")
        faults = sum(int(r["raw_metrics"]["fault_stop_frames"])>0 for r in members)
        data.append([report.SUITES[suite], METHODS[method], row["次数"],
                     before_after(row["原碰撞"],row["新碰撞"]),before_after(row["原越界"],row["新越界"]),
                     faults,before_after(speed_format(row["原均速 (km/h)"]),speed_format(row["新均速 (km/h)"]))])
    if len(data)!=len(focus_methods):
        raise ValueError("主方法与参比方法的配对数据不完整")
    paper_table(doc,"表 6　主要方法修订前后的配对结果",
                ["批次","方法","配对数","碰撞次数\n原版 → 修订","越界次数\n原版 → 修订","修订版故障\n停车次数","平均纵速 / (km/h)\n原版 → 修订"],
                data,[1.7,3.25,1.45,2.5,2.5,2.2,2.85],
                "两版自车、交通参数、方法配置和种子逐项一致。修订版各参比共用前车制动保护和应急转矩限幅。速度取两版均足时运行的有符号平均纵向速度。"
                "因求解异常切入并锁定的停车记为故障，每次运行至多记一次。",first_group=True,page=True)
    paired = [dict(zip(ledger["headers"], line)) for line in ledger["rows"]]
    if len(paired)!=len(rows):
        raise ValueError("修订前后逐次配对数量不符")
    transitions = []
    for title,old,new in (("碰撞","原碰撞","新碰撞"),("越界","原越界","新越界")):
        removed = sum(s[old]==1 and s[new]==0 for s in paired)
        introduced = sum(s[old]==0 and s[new]==1 for s in paired)
        transitions.append(f"{title}减少 {removed} 次、新增 {introduced} 次")
    total_fault = sum(int(r["raw_metrics"]["fault_stop_frames"])>0 for r in rows)
    fault_clean = sum(int(r["raw_metrics"]["fault_stop_frames"])>0 and not (r["obb"] or r["offroad"]) for r in rows)
    old_unsafe = sum(bool(s["原碰撞"] or s["原越界"]) for s in paired)
    new_unsafe = sum(bool(s["新碰撞"] or s["新越界"]) for s in paired)
    new_offroad_old_collision = sum(s["原越界"] == 0 and s["新越界"] == 1 and s["原碰撞"] == 1 for s in paired)
    para(doc,f"全部 {len(paired)} 对运行中，发生碰撞或越界的运行由 {old_unsafe} 次变为 {new_unsafe} 次，每次运行只计一次。"
             +"，".join(transitions)+f"。新增越界中有 {new_offroad_old_collision} 次在原版已碰撞。修订版 {total_fault} 次触发故障停车，"
             f"其中 {fault_clean} 次全程无碰撞、无越界，控制任务仍计为失败。",10,before=4)
    stage_final = load_metrics(batch.parent/"stage3_regression",True)
    stage_sets = [("v2ch3","LC"),("v2ch3","CO"),("v2ch4","CI"),("v2ch4","BR"),("v2ch5","CO"),("v2ch5","DN")]
    stage_results = []
    stage_counts = {}
    for r,(suite,family) in zip(stages["rows"],stage_sets):
        selected = [raw for (s,_),(case,raw) in stage_final.items() if s==suite and case["scenario"].split("-")[0]==family]
        if len(selected)!=r[1] or sum(int(x["collision_obb"]) for x in selected)!=r[8] or sum(int(x["offroad"]) for x in selected)!=r[9]:
            raise ValueError(f"重点工况的阶段计数不一致 {r[0]}")
        faults = sum(int(raw["fault_stop_frames"])>0 for raw in selected)
        stage_results.append([r[0],r[1]]+[f"{r[j]} / {r[j+1]}" for j in (2,4,6,8)]+[faults])
        stage_counts[suite,family] = r
    paper_table(doc,"表 7　重点工况逐项加入安全措施的配对复跑",
                ["工况","运行数","原版","车身几何","加提前制动","再加故障停车","最终故障\n停车次数"],stage_results,
                [2.7,1.55,1.9,2.4,2.65,2.95,2.35],
                "按原版失效选取 33 项，每阶段复跑同一组工况和种子。阶段列为碰撞次数 / 越界次数。第三至五章分别取 MCTS、完整控制器、联合方法。"
                "依次纳入车身外廓与道路边界、根据前车动态限速或制动、求解异常后锁定停车。阶段差异反映前序措施已启用时再加入下一项的变化。")
    br, ci = stage_counts["v2ch4","BR"], stage_counts["v2ch4","CI"]
    co, dn = stage_counts["v2ch5","CO"], stage_counts["v2ch5","DN"]
    para(doc,f"前车急刹由几何阶段的 {br[4]}/{br[1]} 次碰撞变为提前制动阶段的 {br[6]}/{br[1]} 次。"
             f"最终阶段 CI-7 仍有 {ci[8]}/{ci[1]} 次碰撞，第五章切出与密集跟驰合计有 {co[9]+dn[9]}/{co[1]+dn[1]} 次越界。",10,before=3)
    cal = batch.parents[1]/"brake_calibration"
    audit = json.loads((cal/"vehicle_validation.json").read_text(encoding="utf-8"))
    brake = sorted([r for r in report.csv_rows(cal/"calibration_summary.csv") if r["mode"]=="final"],
                   key=lambda r:float(r["nominal_speed_kmh"]))
    if not audit["all_final_hold_tests_passed"] or [int(r["nominal_speed_kmh"]) for r in brake]!=[30,60,80]:
        raise ValueError("独立制动或驻停记录不完整")
    measures = [[r["nominal_speed_kmh"],f"{float(r['rolling_decel_mps2']):.2f}",
                f"{float(r['distance_to_0p1_m']):.2f}",f"{float(r['first_below_0p1_s']):.2f}",
                f"{float(r['hold_duration_s']):.2f}",f"{100*float(r['hold_position_span_m']):.2f}"] for r in brake]
    paper_table(doc,"表 8　同一 CarSim 整车的制动与驻停独立测量",
                ["标称初速\n/ (km/h)","行驶段平均\n减速度 / (m/s²)","近停距离\n/ m","近停时间\n/ s","驻停观测\n时间 / s","驻停位置\n极差 / cm"],measures,
                [2.6,3.5,2.55,2.25,2.75,2.85],
                "标定道路为直路，附着系数 0.85。四轮附加转矩在行驶段每轮限幅 650 N·m。"
                "近停阈值为 0.10 m/s，时间和距离由施加制动时算起。驻停位置极差取保持段最大位置减最小位置。")
    para(doc,"三个速度点的首个 25 ms 采样区间均观察到减速度超过 0.5 m/s²。"
             "提前制动使用 4.0 m/s² 应急减速度、0.15 s 反应余量和 2 m 净距。"
             "行驶段平均减速度取施加制动 0.2 s 后、车速高于 4 m/s 的样点。低速段用双向附加转矩反馈维持停车。",10,before=4)


def generate(batch, path, preview=False, revised=False):
    rows, model = report.load_cases(batch)
    rows = [r for r in rows if r["family"] != "MG"]
    verified = sum(r["observed"] for r in rows)
    highway_counts = {"v2ch3":96,"v2ch4":189,"v2ch5":72,"v2base":120}
    if (revised or not preview) and (Counter(r["suite"] for r in rows)!=highway_counts or verified!=len(rows)):
        raise SystemExit(f"高速论文表的分组运行数或核验未通过，当前 {verified}/{len(rows)}")
    if revised and (model.get("safety_stage")!=3 or model.get("regression_only") or preview):
        raise SystemExit("修订版只能从第三阶段已核验的高速全量批次生成")
    doc = Document()
    doc.core_properties.title = "高速公路场景 CarSim 闭环仿真结果" + ("与安全措施验证" if revised else "")
    doc.core_properties.subject = "高速公路规划控制比较与联合方法失效分布"
    doc.core_properties.author = ""
    sec = doc.sections[0]
    sec.page_height,sec.page_width = Cm(29.7),Cm(21)
    sec.top_margin,sec.bottom_margin = Cm(1.9),Cm(1.9)
    sec.left_margin,sec.right_margin = Cm(2.2),Cm(2.2)
    normal = doc.styles["Normal"]
    normal.font.name = "Times New Roman"
    normal.font.size = Pt(10)
    normal.font.color.rgb = RGBColor.from_string("171717")
    normal.element.get_or_add_rPr().rFonts.set(qn("w:eastAsia"),"宋体")
    title = doc.core_properties.title + ("（排版样张）" if preview else "")
    title_style = doc.styles["Title"]
    for border in title_style.element.xpath("./w:pPr/w:pBdr"):
        border.getparent().remove(border)
    title_para = para(doc,title,16,after=5,bold=True,align=WD_ALIGN_PARAGRAPH.CENTER)
    title_para.style = title_style
    title_para.runs[0].font.color.rgb = RGBColor.from_string("171717")
    intro = ("自车采用第四章 CarSim 2020.0 的 dongfeng 整车模型，积分步长 1 ms，控制周期 25 ms。"
             "保留 CarSim 目标速度控制，MPC 四轮转矩采用叠加输入。")
    if revised:
        full_count = sum(r["full"] for r in rows)
        intro += ("高速工况按 highD 交通参数构造，急刹强度及双侧、连续切入的组合由实验设定。"
                  f"共核验 {verified} 次闭环运行，其中 {full_count} 次完成 15 s。")
    else:
        intro += f"每次闭环计划运行 15 s，共 {len(rows)} 次，已核验 {verified} 次。"
    para(doc,intro,10,after=1)
    chapter_table(doc,"v2ch3",rows,"表 1　六类高速场景下的长时域规划比较","平均纵向速度\n/ (km/h)",
        "两种规划器共享周车预测和跟踪控制器。碰撞、越界均按至少发生一次的运行数计，分母为有效运行数。"
        "车身有向包围盒接触后继续仿真。"
        "连续指标按完整配对的运行报告均值 ± 样本标准差。",revised=revised)
    chapter_table(doc,"v2ch4",rows,"表 2　三类高速场景下的第四章控制器消融","纵向加加速度 RMS\n/ (m/s³)",
        "各场景族内的控制方法采用相同交通工况。完整控制器同时启用跟踪、风险代价和风险屏障。"
        "最小净距取自车与各周车外廓间距的全程最小值，发生接触时为 0。",revised=revised)
    sheet = report.chapter("v2ch5",rows,revised=revised)
    source = [dict(zip(sheet["paper_headers"], row)) for row in sheet["paper_rows"]]
    joint = [[METHODS[r["方法"]],r["碰撞/有效"],r["越界/有效"],r["配对 n"],r["最小净距 (m)"],
              r["平均纵向速度 (km/h)"],r["纵向加加速度 RMS (m/s³)"]] for r in source]
    h5=["方法","碰撞/有效","越界/有效","配对 n","最小净距\n/ m","平均纵向速度\n/ (km/h)","纵向加加速度\nRMS / (m/s³)"]
    widths5=[3.45,1.95,1.95,1.3,2.45,2.75,2.65]
    if revised:
        h5.insert(3,"故障停车\n/有效")
        widths5=[2.85,1.8,1.8,1.7,1.15,2.1,2.55,2.55]
        for values,s in zip(joint,source):
            values.insert(3,s["故障停车/有效"])
            if s["方法"] == "ch4only":
                values[0] = "仅短时域\n避障控制"
    paper_table(doc,"表 3　六类高速场景下的第五章联合规划与控制",h5,
        joint,widths5,
        "各方法共享工程内置的 LSTM 预测器。仅长时域规划组使用跟踪 MPC，"
        "仅短时域避障控制组跟踪车道参考。每族取一个代表工况、三个种子。"
        "平均纵向速度为车身纵向有符号速度的全时域均值，保留越界、倒行和接触后样点。",page=True)
    joint_runs = [r for r in rows if r["suite"]=="v2ch5" and r["method"]=="joint" and r["observed"]]
    breakdown = []
    family_headers=["场景","有效次数","碰撞","越界","全程平均\n纵向速度为负","MPC 非零求解状态\n步数占比 ≥ 5%"]
    family_widths=[2.8,2.2,1.7,1.7,3.65,4.45]
    if revised:
        family_headers.insert(4,"故障停车")
        family_headers[-1] = "MPC 非零求解状态\n调用占比 ≥ 5%"
        family_widths=[2.55,2.0,1.3,1.3,1.98,3.3,4.07]
    for (family,), runs in report.group(joint_runs,("family",)).items():
        negative = sum(r["v_mean_kmh"]<0 for r in runs)
        unstable = sum(float(r["raw_metrics"]["infeasible_ratio"])>=0.05 for r in runs)
        breakdown.append([report.FAMILIES[family],len(runs),sum(r["obb"] for r in runs),
                          sum(r["offroad"] for r in runs),negative,unstable])
        if revised:
            breakdown[-1].insert(4, report.fault_stops(runs))
    paper_table(doc,"表 4　完整联合方法的分场景闭环表现",
        family_headers,breakdown,family_widths,
        "数值为满足列条件的运行次数。同一次运行可计入多列。"+
        ("MPC 非零比例的分母为实际求解调用数。一次求解故障即可触发停车，接管后跳过的控制步单独计数。" if revised else "MPC 求解异常按单次运行全部控制步统计。"))
    base = report.baseline_test(rows)["rows"]
    base_rows = [[METHODS[r[0]],r[1],r[2],report.rounded(r[3]),
                  "—" if r[5] is None else f"{r[5]:.3f}"] for r in base]
    paper_table(doc,"表 5　MCTS 与规划基线的最小净距配对比较",
        ["参比方法","配对工况数","非零差工况数","净距差中位数 / m","校正 p 值"],base_rows,[3.1,2.65,3.15,4.0,3.6],
        "正值表示 MCTS 的净距较大。每个工况取五个配对种子净距差的中位数，跨工况进行双侧精确符号秩检验，"
        "三项比较采用 Holm 校正。各规划器共享跟踪 MPC。")
    if revised:
        revision_tables(doc,batch,rows)
    path.parent.mkdir(parents=True,exist_ok=True)
    doc.save(path)
    print(f"{path}: {verified}/{len(rows)} runs, {len(doc.tables)} editable tables")


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--batch",type=Path)
    parser.add_argument("--out",type=Path)
    parser.add_argument("--revision",action="store_true")
    parser.add_argument("--preview",action="store_true")
    opts=parser.parse_args()
    default_batch = "revision/full" if opts.revision else "batch"
    default_doc = "修订后/高速论文主表.docx" if opts.revision else "高速论文主表.docx"
    generate(opts.batch or report.EXP/"results_cpp/scenario_v2"/default_batch,
             opts.out or report.EXP/"outputs/scenario_v2"/default_doc,opts.preview,opts.revision)
