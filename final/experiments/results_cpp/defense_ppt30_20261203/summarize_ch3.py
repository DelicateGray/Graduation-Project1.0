"""Derive Chapter 3 defense table values and chart data from the 30 s closed loops."""
import argparse
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path
from statistics import mean, stdev

import numpy as np

ROOT = Path(__file__).resolve().parent
OLD = ROOT.parent / "defense_ppt15_frozen_uct_20261203"
sys.path.insert(0, str(OLD))
from summarize import LABEL, SCENES, markdown, read_csv, save, signed_distance
sys.path.insert(0, str(ROOT.parent / "defense_ppt15_speed5_20261203" / "fixed28"))
from summarize_online import records


SUITES = {"v2ch3": (("MCTS", "DP"), 3), "v2base": (("mcts", "dp", "idm_mobil", "frenet"), 5)}
TABLES = ROOT / "tables"
FIGURES = ROOT / "figures"
DT = 0.025


def json_out(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def load_case(suite, meta, signature):
    name = meta["name"]
    case = ROOT / "runs" / suite / name
    stamp = json.loads((case / "execution.json").read_text(encoding="utf-8-sig"))
    assert stamp["verified"] and stamp["signature"] == signature and stamp["name"] == name, name
    row, = read_csv(case / f"metrics_{suite}_carsim.csv")
    assert row["name"] == name and row["metrics_valid"] == "1" and row["error"] == "0", name
    assert float(meta["stop_time_s"]) == 30 and float(row["t_end"]) == 30, name
    trace = read_csv(case / "traj" / (name + ".csv"))
    def column(key):
        return np.fromiter((float(point[key]) for point in trace), float, len(trace))
    t, x, y, yaw = map(column, ("t", "ego_x", "ego_y", "ego_yaw"))
    assert len(t) == 1201 and np.allclose(t, np.arange(1201) * DT, rtol=0, atol=1e-8), name
    assert abs(x[-1] - x[0] - float(row["dx_m"])) < .002, name
    assert abs(3.6 * np.mean(column("ego_vx")) - float(row["v_mean_kmh"])) < .002, name
    road = 5.25 - abs(y) - 2.345 * abs(np.sin(yaw)) - .925 * abs(np.cos(yaw))
    nearest = np.full_like(t, np.inf)
    deepest = np.full_like(t, -np.inf)
    for actor in meta["actors"].split("|"):
        fields = actor.split("@")[0].split(":")
        slot = "a" + fields[0] + "_"
        length, width = float(fields[5]), float(fields[6])
        ox, oy, angle, valid = (column(slot + k) for k in ("x", "y", "yaw", "valid"))
        distance = signed_distance(x, y, yaw, ox, oy, angle, length, width)
        nearest = np.minimum(nearest, np.where(valid == 1, distance, np.inf))
        # Independent four-axis projection checks the signed (penetrating) part.
        overlaps = []
        for axis in (yaw, yaw + np.pi/2, angle, angle + np.pi/2):
            radii = (4.69 * abs(np.cos(axis-yaw)) + 1.85 * abs(np.sin(axis-yaw)) +
                     length * abs(np.cos(axis-angle)) + width * abs(np.sin(axis-angle))) / 2
            separation = abs((ox-x) * np.cos(axis) + (oy-y) * np.sin(axis))
            overlaps.append(radii - separation)
        deepest = np.maximum(deepest, np.where(valid == 1, np.min(overlaps, axis=0), -np.inf))
    raw_gap = float(row["min_gap_m"])
    assert np.isfinite(nearest).all() and abs(max(0., nearest.min()) - raw_gap) < .001, name
    signed = float(nearest.min()) if nearest.min() < 0 else raw_gap
    assert abs(signed - (-deepest.max() if deepest.max() > 0 else raw_gap)) < 1e-6, name
    result = dict(row, suite=suite, planner_seed=meta["planner_seed"], frames=len(t),
                  signed_min_body_gap_m=signed, delta_min_road_m=float(road.min()),
                  body_contact_duration_s=float(np.count_nonzero(nearest < 0) * DT))
    details = None
    if suite == "v2ch3" and meta["scenario"] == "CO-01" and int(meta["run_id"]) == 3:
        details = dict(t=t, net_gap=np.maximum(0., nearest), trace=trace)
    return result, details


def table_rows(suite, rows):
    by = {(row["scenario"], row["method"], int(row["run_id"])):row for row in rows}
    methods, repeats = SUITES[suite]
    def selection(method, scene=None):
        return [by[s, method, seed] for s in ([scene] if scene else SCENES)
                for seed in range(1, repeats + 1)]
    def values(rs, key):
        return [float(r[key]) for r in rs]
    cells, data = [], []
    if suite == "v2ch3":
        fields = (("signed_min_body_gap_m","有符号余量 m"),("v_mean_kmh","均速 km/h"),("jerk_rms","加加速度 RMS m/s³"))
        for scene in (*SCENES, None):
            record = {"工况":scene or "总体"}
            for m in methods:
                for key, label in fields:
                    record[m + " " + label] = mean(values(selection(m,scene), key))
            cells.append([f"{record[m+' '+label]:.2f}" for _, label in fields for m in methods])
            data.append(record)
        return 27, "p27_ch3", data, cells
    for m in methods:
        rs = selection(m)
        gaps = values(rs, "min_gap_m")
        field_pairs = (("v_mean_kmh","均速 km/h"), ("jerk_rms","加加速度 RMS m/s³"),
                       ("dx_m","前进距离 m"), ("plan_ms_mean","建图与规划 ms/次"))
        record = {"方法":LABEL[m],"次数":len(rs), "最小净距 m（均值 ± SD）":f"{mean(gaps):.3f} ± {stdev(gaps):.3f}"}
        for key, label in field_pairs:
            record[label] = mean(values(rs,key))
        cells.append([f"{mean(gaps):.2f} ± {stdev(gaps):.2f}"] + [f"{record[label]:.2f}" for _,label in field_pairs])
        data.append(record)
    return 28, "p28_external", data, cells


def chapter_facts(rows, table):
    events = []
    for method in SUITES["v2ch3"][0]:
        subset = [r for r in rows if r["method"] == method]
        events.append(dict(method=method,runs=len(subset),
            body_contact_runs=sum(int(r["collision_obb"]) for r in subset),
            offroad_runs=sum(int(r["offroad"]) for r in subset),
            fault_stop_runs=sum(int(r["fault_stop_frames"])>0 for r in subset)))
    total = table[-1]
    json_out(FIGURES/"ppt27_facts.json",dict(
        mcts_larger_margin_scenes=[r["工况"] for r in table[:-1] if r["MCTS 有符号余量 m"]>r["DP 有符号余量 m"]],
        mcts_mean_jerk=total["MCTS 加加速度 RMS m/s³"],dp_mean_jerk=total["DP 加加速度 RMS m/s³"],
        mcts_jerk_reduction_pct=100*(1-total["MCTS 加加速度 RMS m/s³"]/total["DP 加加速度 RMS m/s³"]),
        events=events))
    save(TABLES/"p45_ch3_events.csv",events)


def initial_vehicles(manifest):
    data = []
    for meta in manifest:
        if meta["method"] != "MCTS" or int(meta["run_id"]) != 1:
            continue
        name = meta["name"]
        folder = ROOT/"runs/v2ch3"/name
        with (folder/"traj"/(name+".csv")).open(encoding="utf-8-sig",newline="") as file:
            fr = next(csv.DictReader(file))
        with (folder/(name+".jsonl")).open(encoding="utf-8-sig") as file:
            snapshot = json.loads(file.readline())
        assert float(fr["t"]) == snapshot["t"] == 0
        vehicles = [("ego",float(meta["ego_x_m"]),float(meta["ego_y_m"]),float(meta["ego_v_mps"]),
                     4.69,1.85,snapshot["ego"])]
        for spec, recorded in zip(meta["actors"].split("|"),snapshot["agents"]):
            fields = spec.split("@")[0].split(":")
            vehicles.append(("a"+fields[0],float(fields[2]),float(fields[3]),float(fields[4]),
                             float(fields[5]),float(fields[6]),recorded["pose"]))
        assert len(vehicles) == 1 + int(meta["n_actors"]) == 1 + len(snapshot["agents"])
        ego_center = float(fr["ego_x"])
        ego_length,ego_width = vehicles[0][4:6]
        ego_yaw = float(fr["ego_yaw"])
        ego_half_x = (ego_length*abs(math.cos(ego_yaw)) + ego_width*abs(math.sin(ego_yaw))) / 2
        for actor, mx, my, speed, length, width, pose in vehicles:
            x,y,yaw,vx = (float(fr[actor+"_"+k]) for k in ("x","y","yaw","vx"))
            assert max(abs(x-mx),abs(y-my),abs(vx-speed)) < .0001, (name,actor)
            assert max(abs(a-b) for a,b in zip((x,y,yaw,length,width),pose)) < .001, (name,actor)
            dx = x - ego_center
            half_x = (length*abs(math.cos(yaw)) + width*abs(math.sin(yaw))) / 2
            magnitude = max(0.0,abs(dx)-ego_half_x-half_x)
            gap = math.copysign(magnitude,dx) if magnitude else 0.
            data.append(dict(scene=meta["scenario"],case=name,run_id=1,t_s=0,actor=actor,
                             x_m=x,y_m=y,yaw_rad=yaw,length_m=length,width_m=width,
                             center_dx_m=dx,signed_longitudinal_body_gap_m=round(gap,8),
                             vx_mps=vx,vx_kmh=round(vx*3.6,8),
                             longitudinal_relation="reference" if actor=="ego" else
                             ("front" if gap>0 else "rear" if gap<0 else "overlapping_x_projections")))
    save(FIGURES/"ppt25_initial_vehicles.csv",data)


def stage_stats(rows):
    cases = [row for row in rows if row["method"] == "MCTS"]
    timing, all_frames = [], []
    for row in cases:
        case = ROOT / "runs/v2ch3" / row["name"]
        log = case / "search.log" if (case / "search.log").exists() else case / "runner.log"
        stages, proofs = records(log, "[UCT] "), records(log, "[BOUNDS] ")
        assert stages and set(stages).issubset({i / 2 for i in range(61)})
        assert {t for t, s in stages.items() if s["status"] == "feasible"} == proofs.keys(), row["name"]
        for t, stage in stages.items():
            assert int(stage["budget"]) == 150
            proof = proofs.get(t)
            final = witness = edges = None
            improved = False
            if proof:
                assert proof["status"] == "sequence_proven"
                final, witness, edges = float(proof["lower"]), float(proof["witness_J"]), int(proof["proof_edges"])
                assert final == float(stage["decision_J"]) == float(proof["upper"]) and final >= witness
                improved = not math.isclose(final, witness, rel_tol=1e-10, abs_tol=1e-10)
            all_frames.append(dict(case=row["name"], t=t, status=stage["status"], certified=int(bool(proof)),
                prior_witness_J=witness, final_J=final, proof_edges_including_cache=edges, improved=int(improved)))
        timing.append((len(stages),float(row["plan_ms_mean"]),float(row["plan_ms_max"])))
    count = sum(f["certified"] for f in all_frames)
    gains = sum(f["improved"] for f in all_frames)
    checked = [f["proof_edges_including_cache"] for f in all_frames if f["certified"]]
    out = ROOT / "fixed28"
    out.mkdir(exist_ok=True)
    save(out/"online_frames.csv", all_frames)
    json_out(out/"online.json",dict(cases=len(cases),uct_iterations=150,replans=len(all_frames),
        feasible_certified=count,not_certified=len(all_frames)-count,improved=gains,witness_already_optimal=count-gains,
        checked_edges_mean=mean(checked),checked_edges_max=max(checked),
        proof_attempts_with_checked_edges=sum(k>0 for k in checked),
        full_plan_mean_ms=sum(n*v for n,v,_ in timing)/sum(n for n,_,_ in timing),
        full_plan_max_ms=max(mx for _,_,mx in timing)))


def figure_data(rows, cutout):
    facts, snaps = [], []
    t = cutout["MCTS"]["t"]
    assert np.array_equal(t, cutout["DP"]["t"])
    save(FIGURES/"ppt30_co_gap.csv", [dict(t_s=time,mcts_m=m,dp_m=d) for time,m,d in
        zip(t,cutout["MCTS"]["net_gap"],cutout["DP"]["net_gap"])])
    for method in ("MCTS", "DP"):
        name = f"CH3_CO-01_{method}_run3"
        row, = [r for r in rows if r["name"] == name]
        gap = cutout[method]["net_gap"]
        facts.append(dict(method=method,min_gap_m=float(gap.min()),min_t_s=float(t[np.argmin(gap)]),
                          mean_kmh=float(row["v_mean_kmh"])))
    json_out(FIGURES/"ppt30_facts.json",facts)
    for sec in (0,8):
        frame = cutout["MCTS"]["trace"][round(sec / DT)]
        for actor in ("ego","a1","a2","a3"):
            snaps.append(dict(t_s=sec,actor=actor,x_m=float(frame[actor+"_x"])-float(frame["ego_x"]),
                              y_m=float(frame[actor+"_y"]),yaw_rad=float(frame[actor+"_yaw"])))
    save(FIGURES/"ppt26_relative_poses.csv",snaps)
    index = {r["name"]:r for r in rows}
    pairs = []
    for seed in (1,2,3):
        vs = [index[f"CH3_DN-01_{method}_run{seed}"]["signed_min_body_gap_m"] for method in ("MCTS","DP")]
        pairs.append(dict(run=seed,mcts_m=vs[0],dp_m=vs[1],difference_m=vs[0]-vs[1]))
    save(TABLES/"p29_dn_pairs.csv",pairs)
    save(FIGURES/"ppt29_dn_pairs.csv", [{k:r[k] for k in ("run","mcts_m","dp_m")} for r in pairs])
    render_pairs(pairs)


def render_pairs(pairs):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.ticker import MaxNLocator
    plt.rcParams.update({"font.family":"Microsoft YaHei","font.size":11,"axes.unicode_minus":False,
        "svg.fonttype":"path","axes.spines.right":False,"axes.spines.top":False})
    fig, ax = plt.subplots(figsize=(6,3))
    fig.subplots_adjust(left=.145,right=.97,bottom=.245,top=.80)
    vs = [r[key] for r in pairs for key in ("mcts_m","dp_m")]
    pad = max(.05, (max(vs)-min(vs))*.2)
    ax.set_xlim(min(vs)-pad,max(vs)+pad)
    if min(vs)-pad <= 0 <= max(vs)+pad:
        ax.axvline(0,color="#737c85",lw=.85,ls="--",zorder=0)
    for j,r in enumerate(pairs):
        ax.plot((r["mcts_m"],r["dp_m"]),(j,j),color="#b5bdc5",lw=1.6,zorder=1)
        for key,label,color,marker,dy in (("mcts_m","MCTS","#245384","o",8),("dp_m","DP","#b75a38","s",-13)):
            x = r[key]
            ax.scatter([x],[j],color=color,marker=marker,s=42,zorder=2,label=label if j==0 else None)
            ax.annotate(f"{x:.3f}".replace("-","−"),(x,j),xytext=(0,dy),textcoords="offset points",
                        color=color,ha="center",va="center",fontsize=10)
    ax.set(ylim=(2.6,-.6),yticks=[0,1,2],yticklabels=["第 1 次","第 2 次","第 3 次"],
           xlabel="最小有符号车身净距（m）")
    ax.xaxis.set_major_locator(MaxNLocator(nbins=6))
    ax.legend(loc="lower center",bbox_to_anchor=(.5,1.0),ncol=2,frameon=False,fontsize=10)
    for ext in ("svg","png"):
        fig.savefig(FIGURES/f"academic_dn_pairs.{ext}",dpi=224,facecolor="white")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--suite", choices=SUITES)
    args = parser.parse_args()
    TABLES.mkdir(exist_ok=True)
    FIGURES.mkdir(exist_ok=True)
    signature = json.loads((ROOT / "model.json").read_text(encoding="utf-8-sig"))["signature"]
    for suite in ([args.suite] if args.suite else SUITES):
        methods,repeats = SUITES[suite]
        manifest = read_csv(ROOT/"manifests"/(suite+".csv"))
        assert len({r["name"] for r in manifest}) == len(manifest)
        counts = Counter((r["scenario"],r["method"]) for r in manifest)
        assert counts == {(s,m):repeats for s in SCENES for m in methods}
        paired_fields = ("actors","mu","ego_x_m","ego_y_m","ego_v_mps","route","stop_time_s","planner_seed")
        for scene in SCENES:
            for seed in range(1,repeats+1):
                group = [r for r in manifest if r["scenario"] == scene and int(r["run_id"]) == seed]
                assert len(group) == len(methods) and len({tuple(r[k] for k in paired_fields) for r in group}) == 1
        rows, cutout = [], {}
        for meta in manifest:
            row, chart = load_case(suite,meta,signature)
            rows.append(row)
            if chart is not None:
                cutout[row["method"]] = chart
        save(TABLES/(suite+"_case_values.csv"),rows)
        page,name,table,cells = table_rows(suite,rows)
        save(TABLES/(name+".csv"),table)
        json_out(TABLES/f"p{page}_cells.json",cells)
        if suite == "v2ch3":
            initial_vehicles(manifest)
            chapter_facts(rows,table)
            figure_data(rows,cutout)
            stage_stats(rows)
        print(suite,len(rows),sum(r["frames"] for r in rows),"verified frames",flush=True)
    pages = {str(p):json.loads((TABLES/f"p{p}_cells.json").read_text(encoding="utf-8"))
             for p in (27,28) if (TABLES/f"p{p}_cells.json").exists()}
    json_out(ROOT/"audited_ppt_cells.json",pages)
    if len(pages) == 2:
        table3 = [dict(zip(("工况","MCTS 余量 m","DP 余量 m","MCTS 均速 km/h","DP 均速 km/h",
                            "MCTS 加加速度 RMS m/s³","DP 加加速度 RMS m/s³"),(scene,*cells)))
                  for scene,cells in zip((*SCENES,"总体均值"),pages["27"])]
        baselines = [dict(zip(("方法","最小净距 m","平均车速 km/h","加加速度 RMS m/s³","前进距离 m","建图与规划 ms/次"),
                              (LABEL[m],*cells))) for m,cells in zip(SUITES["v2base"][0],pages["28"])]
        report = ["# 第三章 30 s CarSim 闭环结果","",
                  "每次运行从 0 到 30 s，25 ms 采样，共 1201 帧。","",
                  "## 表 3-1　六个工况的配对结果","","每种方法在每个工况运行 3 次。",
                  "",markdown(table3),"",
                  "## 表 3-2　四种规划方法","","每种方法在六个工况各运行 5 次。最小净距列为 30 次运行的均值 ± 样本标准差。",
                  "",markdown(baselines),""]
        for row in read_csv(TABLES/"v2base_case_values.csv"):
            findings = [label for key,label in (("collision_obb","车身接触"),("offroad","越出道路"),
                        ("fault_stop_frames","触发故障停车")) if int(row[key]) > 0]
            if findings:
                report.append(f"{LABEL[row['method']]} 在 {row['scenario']} 第 {row['run_id']} 次运行中发生{'、'.join(findings)}，已计入统计。")
        (ROOT/"第三章30秒实验数据表.md").write_text("\n".join(report),encoding="utf-8")


if __name__=="__main__":
    main()
