"""Rescore archived candidate paths with a distance-to-nearest-lane term, on frozen roots."""
import csv
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parent
LAT = (0, 0, 0, 1, 1, 1, -1, -1, -1)
LON = (1, 0, -1, 1, 0, -1, 1, 0, -1)
CENTERS = (-3.5, 0., 3.5)


def replay(row):
    y, yaw, v = (float(row[k]) for k in ("root_y", "root_yaw", "root_v"))
    lane = int(row["root_lane"])
    j_current = j_nearest = 0.
    for i, a in enumerate(map(int, row["sequence"].split())):
        d_target = (lane + LAT[a]) * 3.5
        v_target = min(33., max(0., v + LON[a]*5.))
        for _ in range(10):
            dy = d_target-y
            alpha = math.atan2(dy, math.sqrt(max(15.**2 - dy**2, 1.))) - yaw
            delta = max(-.5, min(.5, math.atan2(2.*2.66*math.sin(alpha),15.)))
            beta = math.atan((1.61/2.66)*math.tan(delta))
            v = max(0., v + .05*min(3.,max(-4.,.4*(v_target-v))))
            y += .05*v*math.sin(yaw+beta)
            yaw += .05*v/1.61*math.sin(beta)
            j_current += .7**i*.5*y*y
            j_nearest += .7**i*.5*min((y-c)**2 for c in CENTERS)
        k = ("y_05","y_10","y_15","y_20","y_25","y_30")[i]
        if abs(y-float(row[k])) > 1.e-8:
            raise ValueError(f"Stage endpoint mismatch: {y} != {row[k]}")
    if abs(j_current-float(row["Jlane"])) > 1.e-7:
        raise ValueError("Original centerline cost differs from solver")
    return j_nearest


def main():
    all_rows = []
    for run in (1,2):
        f = ROOT / "probe" / f"CH3_BS-01_MCTS_run{run}" / "roots.csv"
        with f.open(encoding="utf-8-sig", newline="") as stream:
            for r in csv.DictReader(stream):
                if r["status"] != "feasible":
                    continue
                new_lane = replay(r)
                all_rows.append(dict(run=run, t_s=r["t_s"], kind=r["kind"], first=r["first"],
                                     group=r["target_lane_group"], sequence=r["sequence"],
                                     Jtotal=r["Jtotal"], Jlane=r["Jlane"], Jrisk=r["Jrisk"],
                                     Jlane_nearest=new_lane,
                                     Jtotal_nearest=float(r["Jtotal"])-float(r["Jlane"])+new_lane))
    with (ROOT/"frozen_candidate_rescoring.csv").open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=all_rows[0].keys())
        w.writeheader()
        w.writerows(all_rows)


if __name__ == "__main__":
    main()
