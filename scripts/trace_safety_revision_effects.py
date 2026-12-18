"""Reconstruct collision, exterior lane departure and controller intervention in verified CarSim traces."""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

from diagnose_highway_results import collision, read_rows, read_trace
from run_scenario_v2 import regression_case


EXP = Path(__file__).resolve().parents[1]
ROOT = EXP / "results_cpp/scenario_v2"
REVISIONS = ROOT / "revision"
SUITES = ("v2ch3", "v2ch4", "v2ch5", "v2base")
STAGES = {f"S{i}": REVISIONS / f"stage{i}_regression" for i in range(4)}
STAGES.update({"原版": ROOT / "batch", "修订版": REVISIONS / "full"})


def read_batch(label, source, strict):
    archived = {}
    for suite in SUITES:
        for case in read_rows(ROOT/"batch/manifests"/(suite+".csv")):
            archived[suite,case["name"]] = case
    model = json.loads((source/"model.json").read_text(encoding="utf-8"))
    rows = []
    for suite in SUITES:
        for c in read_rows(source/"manifests"/(suite+".csv")):
            if c["scenario"].startswith("MG-") or (label in ("S0","S1","S2","S3") and not regression_case(suite,c)):
                continue
            name=c["name"]
            if c != archived[suite,name]:
                raise ValueError(f"Input mismatch: {name}")
            run=source/"runs"/suite/name
            stamp=run/"execution.json"
            if not strict and not stamp.exists():
                continue
            audit=json.loads(stamp.read_text(encoding="utf-8"))
            if not audit["verified"] or audit["signature"] != model["signature"]:
                raise ValueError(f"Wrong configuration or unverified run: {run}")
            m,=read_rows(run/f"metrics_{suite}_carsim.csv")
            if m["plant"]!="carsim" or m["name"]!=name or m["metrics_valid"]!="1":
                raise ValueError(f"Invalid metrics: {run}")
            t=read_trace(run/"traj"/f"{name}.csv")
            if t["t"][0] != 0 or abs(t["t"][-1]-float(m["t_end"]))>.0001:
                raise ValueError(f"Incomplete trace: {run}")
            hit,slot=collision(t,c["actors"])
            edge=np.abs(t["ego_y"])+(4.69*np.abs(np.sin(t["ego_yaw"]))+1.85*np.abs(np.cos(t["ego_yaw"])))/2
            exit_idx=np.flatnonzero(edge>5.25)
            if bool(int(m["offroad"])) != bool(exit_idx.size) or bool(int(m["collision_obb"])) != (hit is not None):
                raise ValueError(f"Rounded trace and certified safety metrics differ in {name}, {label}")
            def first(mask):
                idx=np.flatnonzero(mask)
                return t["t"][idx[0]] if idx.size else None
            has_supervisor = "control_source" in t
            src=t.get("control_source", np.zeros_like(t["t"]))
            hold=t.get("parking_hold", np.zeros_like(t["t"]))
            status=t["solver_status"]
            # A velocity below -0.5 m/s distinguishes rollback from trace noise near standstill.
            r=dict(版本=label,批次=suite,用例=name,模板=c["scenario"],方法=c["method"],种子=c["run_id"],
                   碰撞=int(m["collision_obb"]),越界=int(m["offroad"]),碰撞时刻_s=t["t"][hit] if hit is not None else None,
                   接触周车=slot,接触本车纵速_mps=t["ego_vx"][hit] if hit is not None else None,
                   接触周车纵速_mps=t[f"a{slot}_vx"][hit] if hit is not None else None,
                   接触中心纵差_m=t[f"a{slot}_x"][hit]-t["ego_x"][hit] if hit is not None else None,
                   接触中心横差_m=t[f"a{slot}_y"][hit]-t["ego_y"][hit] if hit is not None else None,
                   接触控制来源=int(src[hit]) if has_supervisor and hit is not None else None,
                   越界时刻_s=t["t"][exit_idx[0]] if exit_idx.size else None,
                   越界控制来源=int(src[exit_idx[0]]) if has_supervisor and exit_idx.size else None,
                   最大车身越界_m=max(0, max(edge)-5.25),前进距离_m=float(m["dx_m"]),净距_m=float(m["min_gap_m"]),
                   均速_kmh=float(m["v_mean_kmh"]),终速_kmh=float(m["v_end_kmh"]),最小纵速_mps=min(t["ego_vx"]),
                   舒适度jerkRMS_mps3=float(m["jerk_rms"]),首次倒行低于负零点五_mps_s=first(t["ego_vx"]<-.5),
                   首次规划应急_s=first(np.isin(t["plan_status"],[6,7])),
                   首次求解异常_s=first((status!=0)&(status!=-100)),实际求解次数=int(np.sum(status!=-100)),
                   实际求解异常次数=int(np.sum((status!=0)&(status!=-100))),跳过求解次数=int(np.sum(status==-100)),
                   结束时刻_s=float(m["t_end"]),最低速样点时刻_s=t["t"][np.argmin(t["ego_vx"])])
            for code,field in ((1,"前车限速"),(2,"前车制动"),(3,"规划应急制动"),(4,"故障停车"),(5,"制动释放")):
                r[field+"首次_s"]=first(src==code) if has_supervisor else None
                r[field+"帧数"]=int(np.sum(src==code)) if has_supervisor else None
            r["进入驻停_s"]=first(hold>0) if has_supervisor else None
            r["末帧驻停"]=int(hold[-1]) if has_supervisor else None
            r["末帧故障码"]=int(t["control_fault"][-1]) if has_supervisor else None
            r["源轨迹"]=str((run/"traj"/f"{name}.csv").relative_to(EXP)).replace("\\","/")
            rows.append(r)
    expected=477 if label in ("原版","修订版") else 33
    if strict and len(rows)!=expected:
        raise ValueError(f"{label}: {len(rows)} instead of {expected} verified cases")
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stages",nargs="+",choices=STAGES,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--partial",action="store_true",help="Preview available rows in an ongoing run")
    parser.add_argument("--figure",type=Path,help="Plot the measured BR, CO and LC target-regression traces")
    parser.add_argument("--paired-events",type=Path,help="Export changed safety outcomes, fault stops and safe pairs losing 20 m or more")
    args=parser.parse_args()
    rows=[]
    for label in args.stages:
        rows.extend(read_batch(label,STAGES[label],not args.partial))
    if not rows: raise ValueError("No verified traces")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader()
        for r in rows:
            w.writerow({key:round(v,6) if isinstance(v,(float,np.floating)) else v for key,v in r.items()})
    print(Counter(r["版本"] for r in rows))
    if args.figure:
        plot_targeted_cases(args.figure)
    if args.paired_events:
        write_changed_pairs(args.paired_events,rows)


def write_changed_pairs(dest,rows):
    old={r["用例"]:r for r in rows if r["版本"]=="原版"}
    final={r["用例"]:r for r in rows if r["版本"]=="修订版"}
    if len(old)!=477 or old.keys()!=final.keys():
        raise ValueError("Need both completed 477-case highway batches for paired events")
    out=[]
    for name,b in final.items():
        a=old[name]
        dx=b["前进距离_m"]-a["前进距离_m"]
        changed=(a["碰撞"],a["越界"])!=(b["碰撞"],b["越界"])
        safe_pair=not any([a["碰撞"],a["越界"],b["碰撞"],b["越界"]])
        if not (changed or b["故障停车帧数"] or (safe_pair and dx<=-20)):
            continue
        fields={k:b[k] for k in ("用例","批次","模板","方法","种子")}
        for key in ("碰撞","碰撞时刻_s","接触周车","越界","越界时刻_s","最大车身越界_m","净距_m","前进距离_m","终速_kmh"):
            fields["原版"+key]=a[key]
            fields["修订版"+key]=b[key]
        fields.update({k:b[k] for k in ("接触控制来源","越界控制来源","前车制动首次_s","规划应急制动首次_s","故障停车首次_s",
                                              "实际求解次数","实际求解异常次数","跳过求解次数","末帧驻停","末帧故障码","源轨迹")})
        fields["前进距离变化_m"]=dx
        out.append(fields)
    with dest.open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=out[0].keys());w.writeheader()
        for r in out:
            w.writerow({k:round(v,6) if isinstance(v,(float,np.floating)) else v for k,v in r.items()})


def plot_targeted_cases(dest):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def trace(stage, name):
        suite = "v2" + name.split("_")[0].lower()
        return read_trace(STAGES[stage]/"runs"/suite/name/"traj"/(name+".csv"))

    plt.rcParams.update({"font.family":["Microsoft YaHei","DejaVu Sans"],"font.size":9,"axes.unicode_minus":False,
                         "axes.spines.top":False,"axes.spines.right":False})
    fig,axs=plt.subplots(1,3,figsize=(12.0,3.5),constrained_layout=True)
    old_color, new_color, alt_color = "#595D61","#176798","#AC512F"
    ax=axs[0]
    name="CH4_BR-02_full_run2"
    old=trace("S1",name);new=trace("S2",name)
    idx=next(i for i,t in enumerate(old["t"]) if t>=5.05)
    ax.plot(old["t"][:idx+1],3.6*old["ego_vx"][:idx+1],color=old_color,ls="--",label="S1 自车，至首次接触")
    ax.plot(new["t"],3.6*new["ego_vx"],color=new_color,label="S2 自车")
    ax.plot(new["t"],3.6*new["a1_vx"],color=alt_color,ls=":",label="急刹前车")
    ax.plot(old["t"][idx],3.6*old["ego_vx"][idx],marker="o",color=old_color,ms=4.5)
    ax.set(xlim=(0,15),ylim=(0,69),ylabel="纵向速度 (km/h)")
    ax.set_title("(a) 急刹    BR-02，第 2 次",loc="left",fontsize=10)
    ax.legend(frameon=False,fontsize=8,loc="upper right")
    ax=axs[1]
    name="CH5_CO-01_joint_run2"
    for stage,color,style,label in [("S0",old_color,"--","S0 联合控制"),("S3",new_color,"-","S3 联合控制")]:
        z=trace(stage,name)
        ax.plot(z["t"],3.6*z["ego_vx"],color=color,ls=style,label=label)
    j=np.flatnonzero(z["control_source"]==4)[0]
    ax.plot(z["t"][j],3.6*z["ego_vx"][j],marker="x",color=alt_color,ms=6,label="接管故障帧")
    ax.axhline(0,color="#929292",ls=":",lw=.8)
    ax.set(xlim=(0,15),ylabel="车体纵向速度 (km/h)")
    ax.set_title("(b) 切出    CO-01，第 2 次",loc="left",fontsize=10)
    ax.legend(frameon=False,fontsize=8,loc="lower left")
    ax=axs[2]
    name="CH3_LC-03_MCTS_run2"
    for stage,color,style in [("S2",old_color,"--"),("S3",new_color,"-")]:
        z=trace(stage,name)
        ext=np.abs(z["ego_y"])+(4.69*np.abs(np.sin(z["ego_yaw"]))+1.85*np.abs(np.cos(z["ego_yaw"])))/2
        ax.plot(z["t"],ext,color=color,ls=style,label=stage+" 车身外缘")
    ax.axhline(5.25,color=alt_color,lw=1,ls=":",label="道路半宽 5.25 m")
    j=np.flatnonzero(z["control_source"]==4)[0]
    ax.plot(z["t"][j],ext[j],marker="x",color=alt_color,ms=6)
    ax.set(xlim=(9.5,15),ylabel="车身最外侧到道路中线的距离 (m)")
    ax.set_title("(c) 相邻快车    LC-03，第 2 次",loc="left",fontsize=10)
    ax.legend(frameon=False,fontsize=8,loc="lower right")
    for a in axs:
        a.set_xlabel("时间 (s)")
        a.grid(axis="y",alpha=.2)
        a.set_axisbelow(True)
    fig.savefig(dest,dpi=230,facecolor="white")
    plt.close(fig)


if __name__=="__main__": main()
