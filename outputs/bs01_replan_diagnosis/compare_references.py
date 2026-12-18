"""Compare issued references on the actual time axis of the two CarSim runs."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt


OUT = Path(__file__).resolve().parent


def load_case(root, run):
    name = f"CH3_BS-01_MCTS_run{run}"
    matches = list(root.rglob(name + ".jsonl"))
    if len(matches) != 1:
        raise ValueError(f"Expected one recording under {root}, found {matches}")
    with matches[0].open(encoding="utf8") as f:
        frames = [json.loads(line) for line in f]
    with (matches[0].parent / "traj" / (name + ".csv")).open(newline="", encoding="utf-8-sig") as f:
        states = list(csv.DictReader(f))
    if len(states) != 801 or len(frames) != 201:
        raise ValueError(f"Incomplete recording for {name}")
    for i, r in enumerate(states):
        if abs(float(r["t"]) - i * .025) > 1.e-6:
            raise ValueError(f"Physical trajectory timebase changed at sample {i}")
    roots = [f for f in frames if abs(f["t"] * 2 - round(f["t"] * 2)) < 1.e-8]
    return states, roots


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", type=Path, help="Parent directory of the two hybrid CarSim recordings")
    args = ap.parse_args()
    fm.fontManager.addfont("C:/Windows/Fonts/msyh.ttc")
    plt.rcParams.update({"font.family": fm.FontProperties(fname="C:/Windows/Fonts/msyh.ttc").get_name(),
                         "axes.spines.top": False, "axes.spines.right": False, "axes.unicode_minus": False,
                         "font.size": 11})
    fig, axes = plt.subplots(2, 1, figsize=(9.4, 8.2))
    fig.subplots_adjust(left=.105, right=.97, top=.785, bottom=.12, hspace=.75)
    fig.text(.105,.94,"双侧切入的两次重规划",fontsize=20,color="#233943")
    fig.text(.105,.902,"CarSim 实走轨迹与 MCTS 在各时刻下发的三秒参考轨迹",fontsize=12,color="#455963")
    schedules = [
        [(8, "#a85735", "--", "8.0 s 参考"), (8.5, "#11718c", "-.", "8.5 s 参考")],
        [(12, "#628b71", "--", "12.0 s 参考"), (15, "#11718c", "-.", "15.0 s 参考"),
         (18, "#8b67a3", ":", "18.0 s 参考"), (19, "#a85735", "--", "19.0 s 参考")],
    ]
    table = []
    for run, ax in enumerate(axes, 1):
        states, roots = load_case(args.runs, run)
        t = [float(r["t"]) for r in states]
        y = [float(r["ego_y"]) for r in states]
        ax.plot(t, y, lw=2.7, color="#233943", label="实走车心", zorder=4)
        by_time = {float(f["t"]): f for f in roots}
        for time, color, style, label in schedules[run-1]:
            plan = by_time[time]["plan"]
            ax.plot([time + .05*k for k in range(len(plan))], [pt[1] for pt in plan],
                    lw=2.2, color=color, ls=style, label=label)
            ax.scatter([time], [plan[0][1]], s=26, color=color, zorder=5)
        for time, f in by_time.items():
            k = round(time/.025)
            p = f["plan"]
            m = f["mpc"]
            if len(p) != 61 or len(m) != 51:
                raise ValueError(f"Unexpected preview length at {run}, {time}")
            old = by_time.get(time-.5)
            table.append(dict(run=run, t_s=time, actual_y_m=y[k], actual_vx_mps=states[k]["ego_vx"],
                              ref_at_half_s_m=p[10][1], ref_at_one_s_m=p[20][1], ref_at_3s_m=p[60][1],
                              mpc_at_half_s_m=m[20][1], mpc_at_1p25s_m=m[50][1],
                              observed_half_s_later_m=y[k+20] if k+20<len(y) else "",
                              previous_ref_at_same_half_s_m=old["plan"][20][1] if old else "",
                              actual_control_source=states[k]["control_source"]))
        ax.set_ylabel("车心横向位置（m）")
        ax.set_xlabel("仿真时刻（s）")
        for line in (-1.75,1.75):
            ax.axhline(line, color="#837c73", ls="--", lw=.9, zorder=0)
        ax.set_axisbelow(True)
        ax.legend(loc="lower left", bbox_to_anchor=(-.012,1.025), ncol=len(schedules[run-1])+1,
                  frameon=False, fontsize=9, handlelength=2.7)
    axes[0].set_title("第 1 次　换道途中反向",loc="left",pad=36)
    axes[0].set(xlim=(7.5,12.2), ylim=(-3.85,4.05), yticks=[-3.5,-1.75,0,1.75,3.5])
    axes[1].set_title("第 2 次　每一轮都把完成入道排在后面",loc="left",pad=36)
    axes[1].axvspan(11.95,19.475,color="#eaf0f3", alpha=.85, zorder=-2)
    axes[1].set(xlim=(11.4,20), ylim=(1.25,3.8), yticks=[1.5,1.75,2.35,3,3.5])
    fig.text(.105,.043,"圆点表示下发时刻，灰色虚线为分道线。下图阴影为实测车身持续压线且横移停滞的时段。",fontsize=10,color="#455963")
    fig.savefig(OUT / "replan_references.png", dpi=210, facecolor="white")
    plt.close(fig)
    with (OUT / "reference_samples.csv").open("w",encoding="utf-8-sig",newline="") as f:
        w = csv.DictWriter(f,fieldnames=table[0].keys())
        w.writeheader()
        w.writerows(table)


if __name__ == "__main__":
    main()
