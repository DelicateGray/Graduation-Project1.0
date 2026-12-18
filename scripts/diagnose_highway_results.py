"""Reconstruct the first safety event in each failed core-method highway run."""
import argparse
import csv
import math
from pathlib import Path

import numpy as np

EXP = Path(__file__).resolve().parents[1]
CORE = {"v2ch3": "MCTS", "v2ch4": "full", "v2ch5": "joint"}
EGO_LENGTH, EGO_WIDTH = 4.69, 1.85


def read_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def read_trace(path):
    rows = read_rows(path)
    return {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}


def first(mask):
    indexes = np.flatnonzero(mask)
    return int(indexes[0]) if indexes.size else None


def collision(trace, actors):
    """Use both axes of each recorded oriented box, in the same coordinate system as metrics.cpp."""
    eyaw = trace["ego_yaw"]
    earliest = None
    other = None
    for actor in actors.split("|"):
        attr = actor.split("@")[0].split(":")
        slot, active = int(attr[0]), int(attr[1])
        if not active:
            continue
        length, width = float(attr[5]), float(attr[6])
        prefix = f"a{slot}_"
        dx = trace[prefix+"x"] - trace["ego_x"]
        dy = trace[prefix+"y"] - trace["ego_y"]
        yaw = trace[prefix+"yaw"]
        overlap = trace[prefix+"valid"] == 1
        for axis in (eyaw, eyaw+math.pi/2, yaw, yaw+math.pi/2):
            radii = (EGO_LENGTH*np.abs(np.cos(eyaw-axis)) + EGO_WIDTH*np.abs(np.sin(eyaw-axis))
                     + length*np.abs(np.cos(yaw-axis)) + width*np.abs(np.sin(yaw-axis))) / 2
            overlap &= np.abs(dx*np.cos(axis) + dy*np.sin(axis)) <= radii
        index = first(overlap)
        if index is not None and (earliest is None or index < earliest):
            earliest, other = index, slot
    return earliest, other


def analyze(case, raw, trace):
    t = trace["t"]
    hit, slot = collision(trace, case["actors"])
    edge = (EGO_WIDTH*np.abs(np.cos(trace["ego_yaw"])) +
            EGO_LENGTH*np.abs(np.sin(trace["ego_yaw"]))) / 2
    depart = first(np.abs(trace["ego_y"]) + edge > 5.25)
    if (hit is not None) != bool(int(raw["collision_obb"])) or (depart is not None) != bool(int(raw["offroad"])):
        raise ValueError("Recomputed safety events differ from full-precision metrics: "+case["name"])
    fault = first((trace["solver_status"] != 0) & (trace["solver_status"] != -100))
    emergency = first(np.isin(trace["plan_status"], [6, 7]))
    reverse = first(trace["ego_vx"] < 0)
    def when(index):
        return None if index is None else t[index]
    data = dict(name=case["name"], scenario=case["scenario"], method=case["method"],
                first_contact_s=when(hit), actor_slot=slot, first_offroad_s=when(depart),
                first_mpc_nonzero_s=when(fault), first_plan_emergency_s=when(emergency),
                first_negative_vx_s=when(reverse), mpc_nonzero_ratio=float(raw["infeasible_ratio"]),
                contact_dx_m=None, contact_dy_m=None, contact_ego_vx_mps=None, contact_actor_vx_mps=None,
                contact_ellipse_level=None, contact_h0=None, contact_slack_max=None,
                contact_plan_status=None, prior_plan_status=None, prior_first_action=None)
    if hit is not None:
        dx = trace[f"a{slot}_x"][hit]-trace["ego_x"][hit]
        dy = trace[f"a{slot}_y"][hit]-trace["ego_y"][hit]
        replans = np.flatnonzero((trace["replanned"] != 0) & (t <= t[hit]))
        idx = replans[-1]
        data.update(contact_dx_m=dx, contact_dy_m=dy,
                    contact_ego_vx_mps=trace["ego_vx"][hit], contact_actor_vx_mps=trace[f"a{slot}_vx"][hit],
                    contact_ellipse_level=(dx/5)**2+(dy/2)**2, contact_h0=trace["h_min"][hit],
                    contact_slack_max=trace["slack"][hit], contact_plan_status=int(trace["plan_status"][hit]),
                    prior_plan_status=int(trace["plan_status"][idx]), prior_first_action=int(trace["plan_a0"][idx]))
    return {k:round(v, 7) if isinstance(v,(float,np.floating)) else v for k,v in data.items()}


def plot_examples(batch, dest):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Ellipse, Polygon
    plt.rcParams.update({"font.family":["Microsoft YaHei","DejaVu Sans"],"font.size":9,
                         "axes.spines.right":False,"axes.spines.top":False,"axes.unicode_minus":False})
    def read(suite, name):
        return read_trace(batch/"runs"/suite/name/"traj"/(name+".csv"))
    def vehicle(ax, x, y, yaw, length, width, color, label):
        corners=np.array([[-1,-1],[-1,1],[1,1],[1,-1]])*[length/2,width/2]
        c,s=np.cos(yaw),np.sin(yaw)
        corners=corners@np.array([[c,s],[-s,c]])+[x,y]
        ax.add_patch(Polygon(corners,facecolor=color,alpha=.25,edgecolor=color,lw=2))
        ax.plot(x,y,"o",color=color,ms=4,label=label)
    blue,red="#24658c","#aa4933"
    fig,(ax,bx,cx)=plt.subplots(1,3,figsize=(12.1,3.55),constrained_layout=True)
    name="CH3_CO-02_MCTS_run3"
    a=read("v2ch3",name)
    case=next(c for c in read_rows(batch/"manifests/v2ch3.csv") if c["name"]==name)
    j,slot=collision(a,case["actors"])
    attr=case["actors"].split("|")[slot-1].split("@")[0].split(":")
    dx=a[f"a{slot}_x"][j]-a["ego_x"][j]
    dy=a[f"a{slot}_y"][j]-a["ego_y"][j]
    ax.add_patch(Ellipse((0,0),10,4,facecolor="none",edgecolor="0.35",ls="--",lw=1.2,label="规划碰撞边界"))
    vehicle(ax,0,0,a["ego_yaw"][j],EGO_LENGTH,EGO_WIDTH,blue,"自车")
    vehicle(ax,dx,dy,a[f"a{slot}_yaw"][j],float(attr[5]),float(attr[6]),red,"慢速前车")
    ax.set(xlim=(-5.5,8),ylim=(-3.7,4.8),aspect="equal",xlabel="相对纵向位置 (m)",ylabel="相对横向位置 (m)")
    ax.set_title(f"(a) 切出后首次车身接触  {a['t'][j]:.2f} s",loc="left",fontsize=10)
    ax.legend(loc="lower left",ncol=2,frameon=False,fontsize=7)
    name="CH4_BR-03_full_run1"
    a=read("v2ch4",name)
    case=next(c for c in read_rows(batch/"manifests/v2ch4.csv") if c["name"]==name)
    j,slot=collision(a,case["actors"])
    end=slice(0,j+1)
    bx.plot(a["t"][end],a["ego_vx"][end]*3.6,color=blue,label="自车")
    bx.plot(a["t"][end],a[f"a{slot}_vx"][end]*3.6,color=red,label="前车")
    bx.scatter([a["t"][j]]*2,[a["ego_vx"][j]*3.6,a[f"a{slot}_vx"][j]*3.6],s=16,c=[blue,red])
    bx.set(xlim=(0,5.2),ylim=(0,66),xlabel="时间 (s)",ylabel="纵向速度 (km/h)")
    bx.set_title("(b) 急刹工况从开始至首次接触",loc="left",fontsize=10)
    bx.legend(frameon=False,loc="lower left")
    for method,color,label in [("joint",red,"联合方法"),("ch3only",blue,"仅长时域规划"),
                               ("ch4only","#59835c","仅短时域避障")]:
        a=read("v2ch5","CH5_CO-01_"+method+"_run2")
        footprint=np.abs(a["ego_y"])+(EGO_LENGTH*np.abs(np.sin(a["ego_yaw"]))+
                                     EGO_WIDTH*np.abs(np.cos(a["ego_yaw"])))/2
        mask=a["t"]<=2.25
        cx.plot(a["t"][mask],footprint[mask],color=color,label=label)
        if method=="joint":
            for idx,m in [(first(a["solver_status"]!=0),"x"),(first(footprint>5.25),"o")]:
                cx.plot(a["t"][idx],footprint[idx],m,color=red,ms=6)
    cx.axhline(5.25,color="0.35",ls="--",lw=1,label="道路半宽")
    cx.set(xlim=(0,2.25),xlabel="时间 (s)",ylabel="车身最外侧到道路中线的距离 (m)")
    cx.set_title("(c) 切出工况的配对控制响应",loc="left",fontsize=10)
    cx.legend(loc="upper left",frameon=False,fontsize=7.5)
    for axes in (ax,bx,cx):
        axes.grid(axis="y",color="0.9",lw=.5)
        axes.set_axisbelow(True)
    fig.savefig(dest,dpi=220,bbox_inches="tight",facecolor="white")
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--batch",type=Path,default=EXP/"results_cpp/scenario_v2/batch")
    parser.add_argument("--out",type=Path,default=EXP/"outputs/scenario_v2/高速核心方法失效明细.csv")
    parser.add_argument("--figure",type=Path,help="Write the three diagnostic example panels to a PNG")
    args=parser.parse_args()
    failures=[]
    fieldnames=None
    for suite,method in CORE.items():
        cases=read_rows(args.batch/"manifests"/(suite+".csv"))
        for case in cases:
            if case["method"]!=method or case["scenario"].startswith("MG-"):
                continue
            folder=args.batch/"runs"/suite/case["name"]
            raw,=read_rows(folder/f"metrics_{suite}_carsim.csv")
            if raw["plant"]!="carsim" or raw["metrics_valid"]!="1" or raw["error"]!="0":
                raise ValueError("Invalid source: "+case["name"])
            trace=read_trace(folder/"traj"/(case["name"]+".csv"))
            row=analyze(case,raw,trace)
            fieldnames=row.keys()
            if row["first_contact_s"] is not None or row["first_offroad_s"] is not None or row["mpc_nonzero_ratio"]>=0.05:
                failures.append(row)
    if fieldnames is None:
        raise ValueError("No matching core-method runs in batch")
    with args.out.open("w", encoding="utf-8-sig", newline="") as stream:
        writer=csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(failures)
    print(f"Recomputed all highway core-method safety flags; exported {len(failures)} failure traces.")
    if args.figure:
        plot_examples(args.batch,args.figure)


if __name__=="__main__":
    main()
