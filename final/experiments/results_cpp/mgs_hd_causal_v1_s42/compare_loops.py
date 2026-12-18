"""Compare the six-feature causal MGS joint_k2 with matched frozen P2 joint runs.

Run with python -B compare_loops.py [--check] [--complete]. No simulation, rebuild, or model load.
Only verified cases available at discovery time are paired. Percent changes are
ratios of means in loop_summary.csv and within-pair changes in loop_pairs.csv.
Latency is pooled over actual logged frames, not averaged from case percentiles.
"""
import argparse
from collections import Counter
import csv
import hashlib
import json
from math import ceil, isfinite
from pathlib import Path
from statistics import mean, stdev
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
BASE = HERE.parent / "p2_matrix_1216"
sys.path.insert(0, str(BASE))
sys.dont_write_bytecode = True
import geometry_audit as geo

ARM = "joint_k2"
SOURCES = ("inactive", "mgs", "cv_history", "cv_invalid", "cv_control", "cv_other")
COUNTS = "success collision_obb offroad stopped_early fault_stop_frames bg_hit tire_warning".split()
CONTINUOUS = """min_gap_m min_ttc_s tet_s min_thw_s v_mean_kmh v_end_kmh peak_kmh dx_m t_goal_s
                max_abs_y minimum_edge_m lane_changes plan_switches delta_max_deg jerk_rms ax_max ay_max
                h_min h_neg_s cbf_res_min slack_max risk_exposure plan_risk_exposure
                lead_brake_episodes lead_speed_cap_episodes plan_brake_episodes brake_release_episodes
                lead_brake_frames plan_brake_frames lead_speed_cap_frames brake_release_frames
                solver_nonzero infeasible_ratio mpc_ms_mean ctrl_ms_mean ctrl_ms_p95 ctrl_ms_max""".split()


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def rows(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))


def write(name, records):
    with (HERE / ("loop_" + name + ".csv")).open("w", encoding="utf-8-sig", newline="") as f:
        fields = list(dict.fromkeys(k for r in records for k in r))
        writer = csv.DictWriter(f, fields or ["scene","run","source"])
        writer.writeheader()
        writer.writerows(records)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def number(x):
    try:
        f = float(x)
        return int(f) if f.is_integer() else f if isfinite(f) else None
    except ValueError:
        return x or None


def ratio(y, x):
    return 100*(y/x-1) if x and y is not None else None


def avg(group, key):
    v = [r[key] for r in group if r.get(key) is not None]
    return mean(v) if v else None


def timing(group, phase, seq):
    r = dict(scope=group, phase=phase, frames=len(seq))
    for key in ("e2e_ms", "rp_step_ms", "pipe_ms", "prepare_ms", "inference_ms", "service_ms"):
        v = sorted(s[key] for s in seq if key in s and (key != "pipe_ms" or s["refresh"]))
        if not v:
            continue
        r[key+"_n"] = len(v)
        r[key+"_mean"] = mean(v)
        for p in (50,95,99,100):
            r[key+("_max" if p == 100 else "_p"+str(p))] = v[ceil(len(v)*p/100)-1]
        r[key+"_over25"] = sum(x>25 for x in v)
        r[key+"_over50"] = sum(x>50 for x in v)
    return r


def timings(label, steps):
    phases = {"all":lambda s: True, "refresh":lambda s:s["refresh"],
              "mgs_refresh":lambda s:s["refresh"] and s["mgs_slots"],
              "cv_only_refresh":lambda s:s["refresh"] and not s["mgs_slots"],
              "reuse":lambda s:not s["refresh"], "replan":lambda s:s["replanned"],
              "mgs_replan":lambda s:s["replanned"] and s["mgs_slots"]}
    return [timing(label,p,[s for s in steps if keep(s)]) for p,keep in phases.items()]


def audit_steps(d, tr, record):
    raw = rows(d/"mgs_steps.csv")
    assert len(raw) == len(tr["t"])
    steps, wanted = [], {}
    for k, row in enumerate(raw):
        s = {a:number(v) for a,v in row.items()}
        seq = k//2
        assert s["k"]==k and s["seq"]==seq and s["refresh"]==int(k%2==0)
        assert abs(s["t"]-tr["t"][k])<1e-8 and abs(s["snapshot_t"]-.05*seq)<1e-8
        assert s["replanned"] == tr["replanned"][k] and s["status"] == tr["step_status"][k]
        assert s["pipe_ms"]>=0 and s["rp_step_ms"]>=0 and s["e2e_ms"]+1e-6>=s["pipe_ms"]+s["rp_step_ms"]
        assert 0<=s["p1_max_error_m"]<1e-7 and 0<=s["p2_max_error_m"]<1e-7
        if not s["refresh"]:
            assert s["pipe_ms"]==0
        codes = [s["code"+str(i)] for i in range(1,6)]
        for i,code in enumerate(codes,1):
            assert code in range(6) and (code>0)==bool(tr[f"a{i}_valid"][k])
            if not s["refresh"]:
                assert code == steps[-1]["code"+str(i)]
            elif code:
                wanted[seq,i]=code
        s["mgs_slots"]=codes.count(1)
        steps.append(s)
    counts = Counter(wanted.values())
    if (d/"service.csv").is_file():
        service = rows(d/"service.csv")
        assert len(service) == len(steps[::2])
        for s, r in zip(steps[::2], service):
            assert s["seq"] == int(r["seq"]) and abs(s["t"]-float(r["t"]))<1e-8
            assert s["mgs_slots"] <= int(r["batch"]) <= 5
            for key in ("prepare_ms", "inference_ms", "service_ms"):
                value = float(r[key])
                assert isfinite(value) and value>=0
                if key!="inference_ms" or int(r["batch"])>0:
                    s[key] = value
            s["batch"]=int(r["batch"])
    max_obs, max_cv, max_interpolation = 0.,0.,0.
    with (d/"mgs_p2.csv").open(encoding="utf-8-sig",newline="") as f:
        for z in csv.DictReader(f):
            seq, i, code = int(z["seq"]), int(z["slot"]), int(z["code"])
            assert code == wanted.pop((seq,i)) and z["source"] == SOURCES[code]
            assert abs(float(z["t"])-seq*.05)<1e-8 and 0<=float(z["max_error_m"])<1e-7
            k=2*seq
            obs = np.array([float(z["obs_x"]),float(z["obs_y"])])
            recorded = np.array([tr[f"a{i}_x"][k],tr[f"a{i}_y"][k]])
            max_obs=max(max_obs,float(np.max(abs(obs-recorded))))
            curve=np.array([[float(z[f"x{j}"]),float(z[f"y{j}"])] for j in range(1,62)])
            assert np.isfinite(curve).all()
            if code != 1:
                vel=np.array([tr[f"a{i}_vx"][k],tr[f"a{i}_vy"][k]])
                max_cv=max(max_cv,float(np.max(abs(curve-obs-.05*np.arange(1,62)[:,None]*vel))))
            else:
                # Each complete 200 ms segment contains four equal 50 ms substeps.
                # The 61st sample also depends on the +3.2 s forecast point.
                dx=np.diff(np.vstack((obs,curve[:60])),axis=0).reshape(15,4,2)
                max_interpolation=max(max_interpolation,float(np.max(abs(dx-dx[:,:1]))))
    assert not wanted and max_obs<.000051 and max_cv<.000154 and max_interpolation<1e-7
    record.update(refreshes=(len(steps)+1)//2, active_packets=sum(counts.values()),
                  mgs_refreshes=sum(int(s["refresh"] and s["mgs_slots"]>0) for s in steps),
                  first_mgs_s=next((s["t"] for s in steps if s["mgs_slots"]),None),
                  max_obs_csv_diff_m=max_obs,max_cv_csv_diff_m=max_cv,max_substep_diff_m=max_interpolation)
    for key in ("p1_max_error_m","p2_max_error_m"):
        record[key]=max(s[key] for s in steps)
    for code in range(1,6):
        record[SOURCES[code]+"_packets"]=counts[code]
    record["mgs_pct"]=100*counts[1]/sum(counts.values())
    record.update({k:v for k,v in timing("","",steps).items() if k not in ("scope","phase","frames")})
    return steps


def inspect(d, scene, run, online):
    q = load(d/"scenario.json")
    stamp=load(d/"verified.json")
    for path,expected in stamp["files" if online else "hashes"].items():
        assert sha(d/path)==expected,(d,path)
    source = "MGS" if online else "P2"
    geometry = geo.inspect(d,scene,run,ARM)
    g = geometry[0]
    m, = rows(d/"metrics_ch5kernel_carsim.csv")
    rec=dict(scene=scene, run=run, seed=q["seed"], source=source, prediction_mode=q["prediction_mode"],
             scheduled_oracle=int(q["scheduled_oracle"]))
    rec.update({k:number(v) for k,v in m.items()})
    rec.update({k:v for k,v in g.items() if k not in rec})
    assert rec["seed"]==g["seed"] and rec["success"]==g["success"]
    assert rec["samples"]==stamp["control_steps" if online else "samples"]
    assert q["seed"]==stamp["seed"] and q["case"]==stamp["case"] and stamp["success"]==rec["success"]
    assert rec["min_gap_m"]==stamp["gap_m" if online else "gap"]
    tr=geo.read_trace(d)
    status=tr["solver_status"]
    assert int(np.sum(status!=-100))==rec["solver_attempts"]
    assert int(np.sum((status!=-100)&(status!=0)))==rec["solver_nonzero"]
    assert rec["success"]==int(not (rec["collision"] or rec["offroad"] or rec["fault_stop_frames"]) and
                                rec["solver_attempts"]>0 and rec["solver_nonzero"]/rec["solver_attempts"]<.05)
    rec["replans"]=int(np.sum(tr["replanned"]))
    failed=np.flatnonzero((status!=-100)&(status!=0))
    if len(failed):
        k=int(failed[0])
        rec.update(first_nonzero_s=tr["t"][k],first_nonzero_status=int(status[k]),
                   preceding_control=geo.SOURCES[int(tr["control_source"][k-1])] if k else None,
                   first_nonzero_control=geo.SOURCES[int(tr["control_source"][k])])
    if rec["first_collision_s"] is not None:
        k=round(rec["first_collision_s"]/.025)
        rec["first_collision_control"]=geo.SOURCES[int(tr["control_source"][k])]
    qp=[line.split() for line in (d/"run.log").read_text(errors="replace").splitlines() if line.startswith("[RP_QP]")]
    assert len(qp)>=rec["solver_attempts"]
    rec.update(qp_calls=len(qp),qp_nonzero=sum(int(z[4])!=0 for z in qp),
               qp_retries=sum(int(z[2])>1 for z in qp),qp_max_iter=max((int(z[5]) for z in qp),default=None))
    log=d/"carsim_tmp"/q["case"]/"out/LastRun_log.txt"
    if log.is_file():
        rec["tire_warning"]=int(any("_TIRE_" in x and "extrapolated" in x
                                    for x in log.read_text(errors="replace").splitlines()))
    rec["run_dir"]=str(d.relative_to(HERE.parent))
    steps=audit_steps(d,tr,rec) if online else []
    if online:
        manifest=load(HERE/"manifest.json")
        assert stamp["case"] in manifest["seed_pairs"]
        assert manifest["runner"] == load(HERE.parent/"mgs_online_1216/manifest.json")["runner"]
        assert (stamp["runner"],stamp["checkpoint"],stamp["service"])==(manifest["runner"],manifest["model"],manifest["runtime"])
        assert (stamp["network_packets"],stamp["history_cv"],stamp["invalid_cv"])==(
            rec["mgs_packets"],rec["cv_history_packets"],rec["cv_invalid_packets"])
        rec["service_vs_p2_max_m"]=stamp["p2_error_m"]
        assert rec["service_vs_p2_max_m"]<1e-7
    return q,geometry,rec,steps


def pair(ref,new):
    q,g,b,_=ref
    q1,h,z,_=new
    wanted = dict(q,input_profile="mgs_pipe_v1",oracle_fill=False,prediction_mode=0,scheduled_oracle=False)
    assert q1==wanted, (q["case"],[k for k in set(q1)|set(wanted) if q1.get(k)!=wanted.get(k)])
    cmp=geo.compare(g,h)
    row={k:v for k,v in cmp.items() if k not in ("base","joint_success","base_success") and
         not k.startswith(("base_","joint_"))}
    row.update(same_motion=int(b["motion_sha256"]==z["motion_sha256"]),
               same_actors=int(b["actor_history_sha256"]==z["actor_history_sha256"]),
               config_paired=1)
    for key in ("success","closest_slot","closest_s","lane_route","lane_times_s","first_fault_s",
                "first_collision_s","cutin_t","fault_stop_frames","collision_obb","bg_hit",*CONTINUOUS):
        row["p2_"+key]=b.get(key)
        row["mgs_"+key]=z.get(key)
    return row


def summary(label, ref, new, pairs):
    assert len(ref)==len(new)==len(pairs)
    row=dict(scene=label,n=len(ref),same_motion=sum(p["same_motion"] for p in pairs),
             same_actors=sum(p["same_actors"] for p in pairs),
             same_route=sum(p["same_route"] for p in pairs),y_rms_m=avg(pairs,"y_rms_m"),
             worst_y_rms_m=max(p["y_rms_m"] for p in pairs),
             worst_lc_dt_s=max((p["lc_dt_max_s"] for p in pairs if p["lc_dt_max_s"] is not None),default=None))
    for key in COUNTS:
        for prefix,group in (("p2",ref),("mgs",new)):
            row[prefix+"_"+key+"_runs"]=sum(bool(r[key]) for r in group) if all(key in r for r in group) else None
    for key in CONTINUOUS:
        a,b=avg(ref,key),avg(new,key)
        row["p2_"+key]=a
        row["mgs_"+key]=b
        row["diff_"+key]=b-a if a is not None and b is not None else None
        if key in ("min_gap_m","v_mean_kmh","jerk_rms","delta_max_deg"):
            row["pct_"+key]=ratio(b,a)
    for prefix,group in (("p2",ref),("mgs",new)):
        gaps=[r["min_gap_m"] for r in group]
        row[prefix+"_gap_sd_m"]=stdev(gaps) if len(gaps)>1 else None
        row[prefix+"_worst_gap_m"]=min(gaps)
        row[prefix+"_worst_ttc_s"]=min(r["min_ttc_s"] for r in group)
        row[prefix+"_distinct_motions"]=len(set(r["motion_sha256"] for r in group))
        row[prefix+"_reached_250m"]=sum(r["t_goal_s"] is not None for r in group)
    for k in ["active_packets","refreshes","mgs_refreshes"]+[s+"_packets" for s in SOURCES[1:]]:
        row[k]=sum(r[k] for r in new)
    row["mgs_pct"]=100*row["mgs_packets"]/row["active_packets"]
    return row


def main(check=False, complete=False):
    assert __debug__
    expected=[(s,i) for s in geo.SCENES for i in (1,2,3)]
    available=[(s,i) for s,i in expected if (HERE/"runs"/s/str(i)/ARM/"verified.json").is_file()]
    missing=[key for key in expected if key not in available]
    if complete and missing:
        raise RuntimeError(("Incomplete verified matrix",missing))
    if not available:
        print("No verified online cases yet. Nothing written.")
        return
    records,pairs,events,br=[],[],[],[]
    allsteps=[]
    for s,i in available:
        rel=Path("runs")/s/str(i)/ARM
        p=inspect(BASE/rel,s,i,False)
        m=inspect(HERE/rel,s,i,True)
        pairs.append(pair(p,m))
        for _,g,rec,steps in (p,m):
            records.append(rec)
            events.extend(dict(e,variant=rec["source"]) for e in g[4])
            if g[5]: br.append(dict(g[5],variant=rec["source"]))
            allsteps.extend((s,z) for z in steps)
    scopes=[(s,(s,)) for s in geo.SCENES]+[("focus",geo.SCENES[:4]),("regular",geo.REGULAR),("all",geo.SCENES)]
    tables,clocks=[],[]
    for label,scenes in scopes:
        paired=[p for p in pairs if p["scene"] in scenes]
        if not paired:
            continue
        groups=[[r for r in records if r["scene"] in scenes and r["source"]==kind] for kind in ("P2","MGS")]
        tables.append(summary(label,*groups,paired))
        clocks.extend(timings(label,[r for s,r in allsteps if s in scenes]))
    online=[r for r in records if r["source"]=="MGS"]
    audit=dict(verified_pairs=len(available), complete=not missing, expected=len(expected),
               missing=missing, manifest_sha256=sha(HERE/"manifest.json"),
               samples=len(allsteps), max_obb_error_mm=max(r["obb_error_mm"] for r in records),
               p1_max_error_m=max(r["p1_max_error_m"] for r in online),
               p2_max_error_m=max(r["p2_max_error_m"] for r in online),
               service_vs_p2_max_m=max(r["service_vs_p2_max_m"] for r in online),
               total=next(r for r in tables if r["scene"]=="all"),
               pooled_timing=[r for r in clocks if r["scope"]=="all"],
               notes=["Only matching verified joint_k2 pairs; all outcomes, including failures.",
                      "P2 uses the original prediction mode of each scene. MGS includes any CV warm-up and fallback.",
                      "Each aggregate is case-weighted. Percentage changes use ratios of means. Blank indicates inapplicable.",
                      "Timestamps refer to simulation time. Percentiles use nearest rank over frames. pipe_ms and service_ms use refreshes only. inference_ms excludes empty batches.",
                      "mgs_refresh requires at least one MGS slot. P1/P2 are C++ readback errors. CV and observations are checked at CSV precision."])
    if not check:
        for name,data in (("runs",records),("pairs",pairs),("summary",tables),("timing",clocks),("events",events),("br",br)):
            write(name,data)
        (HERE/"loop_audit.json").write_text(json.dumps(audit,ensure_ascii=False,allow_nan=False,indent=2,
            default=lambda v:v.item()),encoding="utf8")
    print(len(available),"verified pairs;",len(allsteps),"online frames")
    for r in tables:
        print(r["scene"], r["n"], "success",r["p2_success_runs"],r["mgs_success_runs"],
              "gap",round(r["p2_min_gap_m"],5),round(r["mgs_min_gap_m"],5),
              "TTC",round(r["p2_min_ttc_s"],4),round(r["mgs_min_ttc_s"],4))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true",help="Run read-only, without output files")
    parser.add_argument("--complete",action="store_true",help="Require the full verified matrix")
    args = parser.parse_args()
    main(args.check,args.complete)
