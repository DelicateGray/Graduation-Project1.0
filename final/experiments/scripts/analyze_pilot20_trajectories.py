# -*- coding: utf-8 -*-
"""Paired trajectory audit of the three CH3 20 s CarSim pilot scenarios."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean

from analyze_ch5_kinematics import Box, EGO_DIMENSIONS, obb_separation


ROOT = Path(__file__).resolve().parents[1]
SCENES = ("CI-01", "LC-01", "DN-01")
METHODS = ("MCTS", "DP")
LINES = (-1.75, 1.75)
W = 3.5
DT = .025
LEAD = 2.5
ACTIONS = ("AK", "CK", "DK", "AL", "CL", "DL", "AR", "CR", "DR")


def read_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def save(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def spans(mask):
    """Inclusive endpoints of uninterrupted true samples, in time order."""
    start = None
    for i, inside in enumerate(mask):
        if inside and start is None:
            start = i
        if start is not None and (not inside or i == len(mask)-1):
            yield start, i if inside else i-1
            start = None


def longest(ts, mask):
    return max(((round(ts[b]-ts[a], 6),a,b) for a,b in spans(mask)), default=(0.,None,None))


def sides(y, threshold):
    return 1 if y > threshold else -1 if y < -threshold else 0


def crossings(y, ts, marker, deadband=0., hold=0.):
    """Return the first physical crossing frame for confirmed transitions."""
    positions = [sides(v-marker, deadband) for v in y]
    last, candidate, begin, result = 0, 0, 0, []
    for i, side in enumerate(positions):
        if not side:
            candidate = 0
            continue
        if side != candidate:
            candidate, begin = side, i
        if ts[i]-ts[begin]+1e-9 < hold or side == last:
            continue
        if last:
            k = begin
            while k > 0 and side*(y[k-1]-marker) > 0:
                k -= 1
            result.append((ts[k],marker,side))
        last = side
    return result


def settled_lanes(y, ts):
    events = []
    for lane in (-1,0,1):
        stable = [abs(v-lane*W) <= .30 for v in y]
        for a,b in spans(stable):
            if ts[b]-ts[a]+1e-8 >= .50:
                events.append((ts[a], ts[b], lane))
    return sorted(events)


def signed_gap(ego, other):
    overlap, distance = obb_separation(ego, other)
    if not overlap:
        return distance
    dx,dy = other.x-ego.x, other.y-ego.y
    def radius(box, axis):
        return sum(h*abs(v[0]*axis[0]+v[1]*axis[1]) for h,v in zip(box.half_extents,box.axes))
    return -min(radius(ego,axis)+radius(other,axis)-abs(dx*axis[0]+dy*axis[1])
                for axis in ego.axes+other.axes)


def actor_parameters(manifest):
    actors = {}
    for spec in manifest["actors"].split("|"):
        base,*speed = spec.split("@")
        terms = [float(n) for n in base.split(":")]
        if terms[1]:
            actors[int(terms[0])] = (terms,speed)
    return actors


def extents(vehicle):
    c,s = abs(math.cos(vehicle.yaw)),abs(math.sin(vehicle.yaw))
    return ((c*vehicle.length+s*vehicle.width)/2,(s*vehicle.length+c*vehicle.width)/2)


def load_run(batch, version, meta, expected_end):
    name=meta["name"]
    folder=batch/"runs"/"v2ch3"/name
    raw,=read_csv(folder/"metrics_v2ch3_carsim.csv")
    if raw["name"]!=name or raw["metrics_valid"]!="1" or raw["error"]!="0":
        raise ValueError(f"invalid run {folder}")
    rows=read_csv(folder/"traj"/(name+".csv"))
    ts=[float(r["t"]) for r in rows]
    if len(ts)!=round(expected_end/DT)+1 or any(abs(t-i*DT)>1e-6 for i,t in enumerate(ts)):
        raise ValueError(f"incomplete sampling {folder}")
    if float(meta["stop_time_s"])!=expected_end or abs(float(raw["t_end"])-expected_end)>.001:
        raise ValueError(f"stop time disagreement {folder}")
    actors=actor_parameters(meta)
    y=[float(r["ego_y"]) for r in rows]
    vx=[float(r["ego_vx"]) for r in rows]
    hx=[]; hy=[]; gaps=[]; pair=[]
    for i,r in enumerate(rows):
        ego=Box(float(r["ego_x"]), y[i], float(r["ego_yaw"]), *EGO_DIMENSIONS)
        ex,ey=extents(ego)
        hx.append(ex); hy.append(ey)
        egovx=vx[i]*math.cos(ego.yaw)-float(r["ego_vy"])*math.sin(ego.yaw)
        frame={}
        for slot,(p,_) in actors.items():
            prefix=f"a{slot}_"
            if int(r[prefix+"valid"])!=1:
                continue
            other=Box(*(float(r[prefix+k]) for k in ("x","y","yaw")),p[5],p[6])
            ox,oy=extents(other)
            dx=other.x-ego.x; dy=other.y-ego.y
            frame[slot]=(dx,dy,abs(dx)-ex-ox,abs(dy)-ey-oy,egovx-float(r[prefix+"vx"]),
                         signed_gap(ego,other),other.y)
        pair.append(frame)
        gaps.append(min(a[5] for a in frame.values()))
    # Match the C++ longitudinal acceleration and jerk definition, using the rounded CSV.
    ax=[]
    for i,r in enumerate(rows):
        lo,hi=max(0,i-1),min(len(ts)-1,i+1)
        ax.append((vx[hi]-vx[lo])/(ts[hi]-ts[lo])-float(r["ego_vy"])*float(r["ego_r"]))
    filtered=[mean(ax[max(0,i-1):i+2]) for i in range(len(ax))]
    jerk=[(v-u)/DT for u,v in zip(filtered,filtered[1:])]
    raw_cross=sorted(e for m in LINES for e in crossings(y,ts,m))
    filtered_cross=sorted(e for m in LINES for e in crossings(y,ts,m,.12,.25))
    stable=settled_lanes(y,ts)
    return dict(version=version,name=name,scenario=raw["scenario"],method=raw["method"],seed=raw["run_id"],
                raw=raw,meta=meta,rows=rows,ts=ts,y=y,vx=vx,hy=hy,pair=pair,gaps=gaps,jerk=jerk,
                crossings=raw_cross,robust=filtered_cross,stable=stable,actors=actors,folder=folder)


def series_events(d):
    scene,rows=d["scenario"],d["rows"]
    slot=2 if scene=="LC-01" else 1
    pairs=[r[slot] for r in d["pair"]]
    old_y=float(rows[0]["a1_y"]);initial_v=float(rows[0]["a1_vx"])
    if scene=="CI-01":
        trigger=next((i for i,r in enumerate(rows) if abs(float(r["a1_y"])-old_y)>=.01),None)
        critical=next((i for i,r in enumerate(rows) if abs(float(r["a1_y"]))<=1.75),None)
        event="切入车中心到达原中道分界线"
    elif scene=="LC-01":
        trigger=next((i for i,p in enumerate(pairs) if p[2]<=0),None)
        critical=next((i for i,p in enumerate(pairs) if p[0]>=0),None)
        event="左后快车与实际自车纵向中心齐平"
    else:
        # A fresh template can include an approach ramp. Anchor at the physical
        # lead response to the designated first-speed event, recording its delay.
        scheduled=float(d["actors"][1][1][0].split(":")[0])
        start=max(0,int(scheduled/DT))
        ref=float(rows[start]["a1_vx"])
        critical=next((i for i in range(start,len(rows)) if float(rows[i]["a1_vx"])<=ref-.01),None)
        trigger=next((i for i,r in enumerate(rows) if float(r["a1_vx"])<=initial_v-.01),None)
        event="中道前车首个调速指令后实测降速 0.01 m/s"
    return slot,trigger,critical,event


def formatted_events(ev):
    return "|".join(f"{t:.3f}@{m:+.2f}{'↑' if side>0 else '↓'}" for t,m,side in ev)


def aggregate_window(d,start,end):
    ts,y,hy,vx=d["ts"],d["y"],d["hy"],d["vx"]
    a,b=round(start/DT),round(end/DT)
    assert 0<=a<=b<len(ts)
    ix=range(a,b+1);times=ts[a:b+1]
    raw=[e for e in d["crossings"] if start<=e[0]<=end]
    robust=[e for e in d["robust"] if start<=e[0]<=end]
    def reversals_in_window(events):
        pairs=[]
        for m in LINES:
            history=[e for e in events if e[1]==m]
            pairs.extend((first,second) for first,second in zip(history,history[1:])
                         if first[2]!=second[2] and start<=second[0]<=end)
        return pairs
    reverse=reversals_in_window(d["robust"])
    raw_reverse=reversals_in_window(d["crossings"])
    uncompleted=0
    for first,second in reverse:
        dest=round((first[1]+first[2]*W/2)/W)
        if not any(first[0]<=t and t+.50<=second[0]+1e-8 and l==dest for t,_,l in d["stable"]):
            uncompleted+=1
    def episode(kind):
        winner=None
        for m in LINES:
            if kind=="body":
                flags=[abs(y[i]-m)<=hy[i] for i in ix]
            else:
                flags=[abs(y[i]-m)<=.25 and vx[i]>5 for i in ix]
                if kind=="debounced":
                    for lo,hi in list(spans([not f for f in flags])):
                        if lo==0 or hi==len(flags)-1 or (hi-lo+1)*DT>.101:continue
                        if all(vx[a+j]>5 and abs(y[a+j]-m)<=.30 for j in range(lo,hi+1)):
                            flags[lo:hi+1]=[True]*(hi-lo+1)
            duration,lo,hi=longest(times,flags)
            if lo is not None and (winner is None or duration>winner[0]):
                winner=duration,m,lo+a,hi+a
        return winner or (0.,None,None,None)
    body=episode("body");near=episode("near");filtered=episode("debounced")
    seq=[v for t,_,v in d["stable"] if start<=t<=end]
    entered=[]
    established=next((v for t,_,v in reversed(d["stable"]) if t<=start),None)
    for v in seq:
        if established is not None and v!=established: entered.append(v)
        established=v
    maxdev=max(abs(y[i]) for i in ix)
    first_body=next((ts[i] for i in ix if any(abs(y[i]-m)<=hy[i] for m in LINES)),None)
    changes=[(ts[i],int(d["rows"][i]["plan_a0"])) for i in ix if d["rows"][i]["replanned"]=="1"]
    named=[(t,ACTIONS[v]) for t,v in changes if 0<=v<len(ACTIONS)]
    lateral=next(((t,v) for t,v in named if v[-1] in "LR"),(None,""))
    info={"start_s":start,"end_s":end,"max_abs_ego_y_m":maxdev,"center_in_035_all":int(maxdev<=.35),
          "body_inside_middle_all":int(all(abs(y[i])+hy[i]<W/2 for i in ix)),
          "body_touch_first_s":first_body,"center_crossing_count":len(raw),"center_crossings":formatted_events(raw),
          "robust_crossing_count":len(robust),"robust_crossings":formatted_events(robust),
          "unconfirmed_crossings":len(raw)-len(robust),"raw_same_line_reversals":len(raw_reverse),
          "same_line_reversals":len(reverse),"same_line_reversal_times":formatted_events(sorted(b for _,b in reverse)),
          "reversals_before_target_settled":uncompleted,"settled_lane_changes":len(entered),
          "first_replan_a0":named[0][1] if named else "NA","first_lateral_a0":lateral[1] or "NA",
          "first_lateral_a0_s":lateral[0],"replanned_actions":"|".join(f"{t:.3f}:{s}" for t,s in named),
          "max_body_straddle_s":body[0],"body_marker_m":body[1],
          "max_center_near_s":near[0],"max_center_near_debounced_s":filtered[0],
          "near_marker_m":near[1],"near_begin_s":None,"near_end_s":None,"target_lane_candidate":None,
          "near_target_distance_at_entry_m":None,"near_target_distance_at_exit_m":None,
          "target_settled_after_near_s":None,"body_begin_s":None,"body_end_s":None,
          "signed_min_body_gap_m":min(d["gaps"][a:b+1]),"min_road_margin_m":min(5.25-abs(y[i])-hy[i] for i in ix),
          "vx_mean_kmh":3.6*mean(vx[a:b+1]),
          "jerk_rms_trace":math.sqrt(mean(j*j for j in d["jerk"][a:b])) if a<b else None}
    if body[2] is not None:
        info["body_begin_s"],info["body_end_s"]=ts[body[2]],ts[body[3]]
    if near[2] is not None:
        _,m,lo,hi=near
        info["near_begin_s"],info["near_end_s"]=ts[lo],ts[hi]
        previous=next((v for t,_,v in reversed(d["stable"]) if t<=ts[lo]),None)
        adjacent=(round((m-W/2)/W),round((m+W/2)/W))
        if previous in adjacent:
            dest=next(v for v in adjacent if v!=previous)
            info["target_lane_candidate"]=dest
            info["near_target_distance_at_entry_m"]=abs(y[lo]-dest*W)
            info["near_target_distance_at_exit_m"]=abs(y[hi]-dest*W)
            info["target_settled_after_near_s"]=next((t for t,_,v in d["stable"] if ts[lo]<=t<=end and v==dest and t+.50<=end+1e-8),None)
    return info


def plan_previews(d):
    file=d["folder"]/(d["name"]+".jsonl")
    result={"first_plan_dy_0p5_m":None,"first_plan_dy_1p25_m":None,"first_plan_dy_3_m":None,"first_mpc_end_dy_m":None,
            "first_lateral_preview_s":None}
    if not file.exists():
        return result
    with file.open(encoding="utf8") as f:
        for line in f:
            frame=json.loads(line)
            t=frame.get("t")
            if t is None or d["rows"][round(t/DT)]["replanned"]!="1":
                continue
            pts=frame.get("plan",[])
            if len(pts)<61:
                continue
            offsets=[pts[i][1]-pts[0][1] for i in (10,25,60)]
            if t==0:
                for key,delta in zip(list(result)[:3],offsets):result[key]=delta
                if frame.get("mpc"):
                    result["first_mpc_end_dy_m"]=frame["mpc"][-1][1]-frame["ego"][1]
            if abs(offsets[1])>.35:
                result["first_lateral_preview_s"]=t
                break
    return result


def bracket_exposure(d):
    strict=wide=0
    for i,actors in enumerate(d["pair"]):
        y=d["y"][i]
        marks=[m for m in LINES if abs(y-m)<=d["hy"][i]]
        if not marks:continue
        aligned=[p for p in actors.values() if p[2]<=0]
        if any(any(m-W<=p[6]<m for p in aligned) and any(m<p[6]<=m+W for p in aligned) for m in marks):
            strict+=1
        if any(p[1]<0 for p in aligned) and any(p[1]>0 for p in aligned):wide+=1
    return {"sample_count":len(d["ts"]),"two_adjacent_lanes_bracketing_body_frames":strict,
            "either_lane_bracketing_body_frames":wide}


def plan_checkpoints(d):
    path=d["folder"]/(d["name"]+".jsonl")
    if not path.exists():return []
    checkpoints=[]
    with path.open(encoding="utf8") as f:
        for line in f:
            r=json.loads(line);t=r.get("t")
            if t not in (10.,11.):continue
            if len(r["plan"])<61 or len(r["mpc"])<21:continue
            checkpoints.append((t,r["plan"][10][1],r["plan"][60][1],
                                r["mpc"][20][1],d["y"][round((t+.5)/DT)]))
    return checkpoints


def read_batch(batch,version,end):
    result={}
    entries=read_csv(batch/"manifests/v2ch3.csv")
    for scene in SCENES:
        for seed in (1,2,3):
            same={}
            for method in METHODS:
                name=f"CH3_{scene}_{method}_run{seed}"
                meta,=(r for r in entries if r["name"]==name)
                same[method]=[meta[k] for k in ("actors","ego_x_m","ego_y_m","ego_v_mps","planner_seed","mu","route")]
                stamp=batch/"runs"/"v2ch3"/name/"execution.json"
                if json.loads(stamp.read_text("utf-8-sig"))["verified"] is not True:
                    raise ValueError(f"unverified recording {name}")
                result[name]=load_run(batch,version,meta,end)
            assert same["MCTS"]==same["DP"],(version,scene,seed)
    return result


def id_fields(d):
    return {k:d[k] for k in ("version","name","scenario","method","seed")}


def event_row(d,idx,label,slot):
    result={**id_fields(d),"event":label,"actor_slot":slot,"t_s":None,"relative_x_m":None,
            "relative_y_m":None,"longitudinal_projection_gap_m":None,"lateral_projection_gap_m":None,
            "ego_minus_actor_vx_mps":None,"actor_signed_obb_gap_m":None,"ego_y_m":None,"ego_vx_kmh":None}
    if idx is None:return result
    p=d["pair"][idx][slot]
    for k,v in zip(("relative_x_m","relative_y_m","longitudinal_projection_gap_m","lateral_projection_gap_m",
                    "ego_minus_actor_vx_mps","actor_signed_obb_gap_m"),p[:6]):result[k]=v
    result.update(t_s=d["ts"][idx],ego_y_m=d["y"][idx],ego_vx_kmh=3.6*d["vx"][idx])
    return result


def analyze(old,new):
    windows=[];interactions=[];runs=[];post={};critical={}
    for batch in (old,new):
        for name,d in batch.items():
            slot,trigger,key,what=series_events(d)
            critical[d["version"],name]=key
            tags=["首个可测事件","关键交互","起点","2.5 s","关注周车最小有向净距"]
            pts=[trigger,key,0,round(LEAD/DT),min(range(len(d["ts"])),key=lambda i:d["pair"][i][slot][5])]
            for idx,tag in zip(pts,tags):interactions.append(event_row(d,idx,tag,slot))
            # Calibrated environmental input against the common constant-speed ego,
            # distinct from the interaction geometry chosen by the actual planner.
            if d["scenario"]=="LC-01":
                anchor=0 if d["version"]=="old15" else round(LEAD/DT)
            else: anchor=key
            calibrated=event_row(d,anchor,"场景锚点（实际自车）",slot)
            interactions.append(calibrated)
            nominal_dx=None
            if anchor is not None:
                nominal_x=float(d["meta"]["ego_x_m"])+float(d["meta"]["ego_v_mps"])*d["ts"][anchor]
                nominal_dx=float(d["rows"][anchor][f"a{slot}_x"])-nominal_x
            common={"warmup":(0.,LEAD),"post_2p5_full":(LEAD,d["ts"][-1]),
                    "post_2p5_common15":(LEAD,15.),"full":(0.,d["ts"][-1])}
            bywindow={}
            for tag,(a,b) in common.items():
                metrics=aggregate_window(d,a,b);bywindow[tag]=metrics
                windows.append({**id_fields(d),"window":tag,**metrics})
            pre,full,late=(bywindow[q] for q in ("warmup","full","post_2p5_full"))
            keyrow=event_row(d,key,what,slot); ktime=keyrow["t_s"]
            early=int(pre["max_abs_ego_y_m"]<=.35 and pre["body_inside_middle_all"])
            first_lat=full["first_lateral_a0_s"]
            observed=next((d["ts"][i] for i,y in enumerate(d["y"]) if abs(y-d["y"][0])>.35),None)
            rr=d["raw"]
            stable="|".join(f"{a:.3f}–{b:.3f}:{k:+d}" for a,b,k in d["stable"])
            target="NA" if late["target_lane_candidate"] is None else str(late["target_lane_candidate"])
            runs.append({**id_fields(d),**bracket_exposure(d),"early_both":early,"early_max_abs_y_m":pre["max_abs_ego_y_m"],
                "early_body_inside":pre["body_inside_middle_all"],"early_body_touch_s":pre["body_touch_first_s"],
                "early_center_cross_n":pre["center_crossing_count"],"early_a0":pre["first_replan_a0"],
                "first_lateral_a0_s":first_lat,"first_ego_offset_gt035_s":observed,**plan_previews(d),
                "interaction_type":what,"interaction_t_s":ktime,"interaction_dx_m":keyrow["relative_x_m"],
                "interaction_ego_minus_actor_vx_mps":keyrow["ego_minus_actor_vx_mps"],
                "interaction_obb_m":keyrow["actor_signed_obb_gap_m"],
                "input_anchor_t_s":calibrated["t_s"],"input_nominal_dx_m":nominal_dx,
                "input_actual_dx_m":calibrated["relative_x_m"],"input_actual_relative_vx_mps":calibrated["ego_minus_actor_vx_mps"],
                "first_lateral_a0_minus_event_s":None if first_lat is None or ktime is None else first_lat-ktime,
                "actual_offset_minus_event_s":None if observed is None or ktime is None else observed-ktime,
                "logged_lane_changes":int(rr["lane_changes"]),"raw_center_cross_n":full["center_crossing_count"],
                "robust_center_cross_n":full["robust_crossing_count"],"settled_changes":full["settled_lane_changes"],
                "settled_center_intervals":stable,"post_same_line_reverse_n":late["same_line_reversals"],
                "post_before_settle_reverse_n":late["reversals_before_target_settled"],
                "post_longest_body_s":late["max_body_straddle_s"],"post_longest_near_s":late["max_center_near_s"],
                "post_longest_near_debounced_s":late["max_center_near_debounced_s"],
                "post_near_target_candidate":target,"post_near_target_entry_m":late["near_target_distance_at_entry_m"],
                "post_near_target_exit_m":late["near_target_distance_at_exit_m"],
                "post_near_target_settled_s":late["target_settled_after_near_s"],
                "min_signed_gap_m":full["signed_min_body_gap_m"],"min_road_margin_m":full["min_road_margin_m"],
                "collision_obb":int(rr["collision_obb"]),"offroad":int(rr["offroad"]),
                "full_min_gap_cpp_m":float(rr["min_gap_m"]),"full_jerk_cpp":float(rr["jerk_rms"]),
                "full_speed_cpp_kmh":float(rr["v_mean_kmh"]),"full_min_ttc_cpp_s":float(rr["min_ttc_s"])})
            if (full["signed_min_body_gap_m"] < -.002)!=bool(int(rr["collision_obb"])):
                if abs(full["signed_min_body_gap_m"])>.002:
                    raise ValueError(f"rounded trace and unrounded C++ disagree on contact {name}")
            if (full["min_road_margin_m"] < -.002)!=bool(int(rr["offroad"])):
                raise ValueError(f"rounded trace and unrounded C++ disagree on road departure {name}")
    # Every comparable window uses the shortest available time in its four-way block.
    # If one method did not reach the physical anchor, don't silently align it at an invented time.
    for sc in SCENES:
        for seed in (1,2,3):
            block=[batch[f"CH3_{sc}_{method}_run{seed}"] for batch in (old,new) for method in METHODS]
            starts=[critical[d["version"],d["name"]] for d in block]
            if None in starts:continue
            length=min(len(d["ts"])-1-i for d,i in zip(block,starts))
            for d,i in zip(block,starts):
                q=aggregate_window(d,d["ts"][i],d["ts"][i+length])
                windows.append({**id_fields(d),"window":"event_equal4",**q})
                post[d["version"],d["name"]]=q
    return runs,windows,interactions,post


def number(x,n=2):
    return "—" if x is None else f"{x:.{n}f}"


def report(runs,post,base,new,checkpoints):
    old={r["name"]:r for r in runs if r["version"]=="old15"}
    latest={r["name"]:r for r in runs if r["version"]=="pilot20"}
    names=list(latest)
    def two(name,k,n=2):
        return number(old[name][k],n)+" → "+number(latest[name][k],n)
    def idtext(r):
        return f"{r['scenario']} / {r['method']} / {r['seed']}"
    def count(group,k):
        return sum(r[k] for r in group)
    ok=count(latest.values(),"early_both"); before=count(old.values(),"early_both")
    new_contact=[n for n in names if latest[n]["collision_obb"]>old[n]["collision_obb"]]
    new_road=[n for n in names if latest[n]["offroad"]>old[n]["offroad"]]
    flagged=[n for n in names if latest[n]["post_longest_near_debounced_s"]>2]
    post_swing=[n for n in names if latest[n]["post_before_settle_reverse_n"]>0]
    result=["# 三个代表工况的 20 s 配对轨迹核验","",
        f"旧版与本轮各含 18 条独立运行记录，分别为 601、801 帧；场景为前车切入 CI-01、相邻快车 LC-01、密集跟驰 DN-01，各含 MCTS、DP 和三个相同种子。旧场景与新场景的周车摆放或调度有调整。方法间在各版本内严格配对。",
        "",f"0–2.5 s 内同时满足车心始终位于 ±0.35 m 且完整车身留在中道的运行由 {before}/18 变为 {ok}/18。本轮 2.5 s 后有 {len(flagged)}/18 条出现同一标线附近持续超过 2 s 的移动骑线，另有 {len(post_swing)}/18 条在目的车道居中稳定前折回同一条标线。相对于对应旧种子，新增几何接触 {len(new_contact)} 条，新增道路越界 {len(new_road)} 条。",
        "",("**建议暂缓扩批。** 当前起步和交互期行为尚未达到本轮筛查目标。优先复核下列有名有时刻的运行，再决定下一轮场景设置。" if ok<18 or flagged or post_swing or new_contact or new_road else "**可进入下一轮扩展验证。** 本轮三个工况达到了上述行为筛查条件，其余工况仍需要单独验证。"),
        "","| 方法 | 起步通过，旧→新 | 新版 CI-01 | 新版 LC-01 | 新版 DN-01 |","|---|---:|---:|---:|---:|"]
    for method in METHODS:
        selected=[n for n in names if latest[n]['method']==method]
        s=[sum(latest[n]['early_both'] for n in selected if latest[n]['scenario']==scene) for scene in SCENES]
        result.append(f"| {method} | {sum(old[n]['early_both'] for n in selected)}/9 → {sum(latest[n]['early_both'] for n in selected)}/9 | {s[0]}/3 | {s[1]}/3 | {s[2]}/3 |")
    result.extend(["","**全程安全对照。** MCTS 和 DP 各 9 个配对种子。表中“最差”取本方法所有运行的最小值。","",
        "| 方法 | 车身接触次数，旧→新 | 道路越界次数，旧→新 | 最差车身有符号净距 m，旧→新 | 最差道路余量 m，旧→新 |","|---|---:|---:|---:|---:|"])
    for method in METHODS:
        ns=[n for n in names if latest[n]['method']==method]
        def safety_pair(k,func,places):
            return " → ".join(number(func(batch[n][k] for n in ns),places) for batch in (old,latest))
        result.append(f"| {method} | {safety_pair('collision_obb',sum,0)} | {safety_pair('offroad',sum,0)} | {safety_pair('min_signed_gap_m',min,3)} | {safety_pair('min_road_margin_m',min,3)} |")
    result.extend(["","**首帧参考已经包含横向运动。** 三个场景选相同的第 1 个种子，表中为相对起点的横向位移，向左为正。参考来自本次运行 0 s 的原始 JSONL，MPC 列为该帧 1.25 s 预瞄末端。参考内已出现的横移或反向，不能仅归因于 CarSim 跟踪误差。搜索与整形各自的贡献需要另行分离。",
        "","| 工况 / MCTS种子1 | 0.5 s 上层参考 m | 1.25 s 上层参考 m | 3 s 上层终端 m | MPC 预瞄末端 m |","|---|---:|---:|---:|---:|"])
    for scene in SCENES:
        r=latest[f'CH3_{scene}_MCTS_run1']
        result.append("| "+scene+" | "+" | ".join(number(r[k],4) for k in
                      ("first_plan_dy_0p5_m","first_plan_dy_1p25_m","first_plan_dy_3_m","first_mpc_end_dy_m"))+" |")
    if checkpoints:
        result.extend(["","DN-01 / MCTS / 种子 3 的参考与执行如下。3 s 终点在相邻两次展示的重规划之间转回中道，首个 0.5 s 的参考、MPC 预瞄和随后实车均位于右侧分界线附近。各列为道路横向坐标 y。",
            "","| 重规划 t，s | 上层 +0.5 s，m | 上层 +3 s，m | MPC +0.5 s，m | 随后实际 +0.5 s，m |","|---:|---:|---:|---:|---:|"])
        for row in checkpoints:result.append("| "+" | ".join(number(v,3) for v in row)+" |")
    strict=sum(r["two_adjacent_lanes_bracketing_body_frames"] for r in latest.values())
    wider=[r for r in latest.values() if r["either_lane_bracketing_body_frames"]]
    result.extend(["",f"新版 {sum(r['sample_count'] for r in latest.values()):,} 帧的双车夹持筛查：自车车身压线，且分界线两侧紧邻车道各有一辆周车与自车纵向投影重叠的帧数为 {strict}。放宽至任意车道、自车左右各一辆纵向投影重叠的周车时，命中 "
        +("、".join(f"{idtext(r)} 的 {r['either_lane_bracketing_body_frames']} 帧" for r in wider) if wider else "0 帧")
        +"。车身持续压线与穿过两车之间的窄缝是两个不同的观测。"])
    result.extend([
        "","## 起步与全程换道","",
        "下表每一行是同一场景、方法、种子下的旧值 → 新值。完整居中判据只用于描述，自第一帧起的预判动作按原样记录。DP 的规划接口没有九动作编码，首动列留空。",
        "","| 工况 / 方法 / 种子 | 0–2.5 s 最大车心偏移 m | 车身首次压线 s（起步窗内） | 起步窗车心越线次数 | t=0 首动 旧/新 | 首次横向首动 s | 全程原始越线 / 确认越线 / 稳定换道（新） |",
        "|---|---:|---:|---:|---|---:|---:|"])
    for name,r in latest.items():
        result.append(f"| {idtext(r)} | {two(name,'early_max_abs_y_m')} | {two(name,'early_body_touch_s',3)} | {two(name,'early_center_cross_n',0)} | {old[name]['early_a0']} / {r['early_a0']} | {two(name,'first_lateral_a0_s',3)} | {r['raw_center_cross_n']} / {r['robust_center_cross_n']} / {r['settled_changes']} |")
    result.extend(["","## 真实交互与同长度观察","",
        "CI 取切入车中心实际进入原中道的首帧；LC 取左后快车纵向中心与实际自车齐平的首帧；DN 取中道前车收到首个调速指令后，速度较指令时实降至少 0.01 m/s 的首帧。横纵相对量均按该次运行的实际自车计算。按场景和种子对齐旧/新 × MCTS/DP 的四条轨迹，采用四条均可观测的最短事件后时长。某条未到达齐平等几何锚点时保留缺失。",
        "","| 工况 / 方法 / 种子 | 实际交互 t，s | 周车相对纵距 m | 自车减周车纵速 m/s | 等长窗 s | 窗内最小有符号车身净距 m | 窗内加加速度 RMS m/s³ |",
        "|---|---:|---:|---:|---:|---:|---:|"])
    for name,r in latest.items():
        a,b=post.get(("old15",name)),post.get(("pilot20",name))
        def paired(k):
            return number(a[k])+" → "+number(b[k]) if a and b else "—"
        result.append(f"| {idtext(r)} | {two(name,'interaction_t_s',3)} | {two(name,'interaction_dx_m')} | {two(name,'interaction_ego_minus_actor_vx_mps')} | {number(b['end_s']-b['start_s']) if b else '—'} | {paired('signed_min_body_gap_m')} | {paired('jerk_rms_trace')} |")
    result.extend(["","**场景输入强度复核。** CI 在周车中心到线时比对，DN 在前车首次实测降速时比对。LC 在旧版 0 s、新版 2.5 s 比对上游布置的入口位置；实际快车齐平时刻见上表。下表为三个种子的算术平均，名义自车持续按初始 60 km/h 在中道前进。实际相对纵距和速度差可随自车决策变化。","",
        "| 工况 / 方法 | 名义入口纵距（旧→新），m | 实际入口纵距（旧→新），m | 实际入口纵速差（旧→新），m/s |","|---|---:|---:|---:|"])
    for scene in SCENES:
        for method in METHODS:
            ns=[n for n,r in latest.items() if r["scenario"]==scene and r["method"]==method]
            def avg_pair(k):
                valid=[n for n in ns if old[n][k] is not None and latest[n][k] is not None]
                if not valid:return "—"
                pair=" → ".join(number(mean(batch[n][k] for n in valid)) for batch in (old,latest))
                return pair if len(valid)==len(ns) else pair+f"（{len(valid)}/{len(ns)}）"
            result.append(f"| {scene} / {method} | {avg_pair('input_nominal_dx_m')} | {avg_pair('input_actual_dx_m')} | {avg_pair('input_actual_relative_vx_mps')} |")
    result.extend(["","## 交互期压线与安全","",
        "本表的起点均为 2.5 s，终点分别是 15 s 与 20 s，最长持续时间会受观察窗影响。另提供两版共同的 [2.5,15] s 和上述事件后等长窗，详见 windows.csv。负车身净距表示最小分离轴上的嵌入深度，负道路余量表示车身外缘超出道路。",
        "","| 工况 / 方法 / 种子 | 同线反向再穿次数 | 最长车身压线 s | 最长车心近线 s（消抖） | 近线候选目标入口→出口距离 m（新） | 全程最小有符号车身净距 m | 全程最差道路余量 m |",
        "|---|---:|---:|---:|---:|---:|---:|"])
    for name,r in latest.items():
        progress=number(r['post_near_target_entry_m'])+" → "+number(r['post_near_target_exit_m'])
        result.append(f"| {idtext(r)} | {two(name,'post_same_line_reverse_n',0)} | {two(name,'post_longest_body_s')} | {two(name,'post_longest_near_debounced_s')} | {progress} | {two(name,'min_signed_gap_m')} | {two(name,'min_road_margin_m')} |")
    lc=[latest[f'CH3_LC-01_MCTS_run{s}'] for s in (1,2,3)]
    dn=[latest[f'CH3_DN-01_MCTS_run{s}'] for s in (1,2,3)]
    for title,group in [('相邻快车 LC-01',lc),('密集跟驰 DN-01',dn)]:
        body=' / '.join(number(r['post_longest_body_s'],3) for r in group)
        near=' / '.join(number(r['post_longest_near_debounced_s'],3) for r in group)
        result.extend(["",f"新版 MCTS 在{title}的三个种子中，车身最长持续压线分别为 {body} s，车心近线且仍在行驶的最长持续时间分别为 {near} s。"])
    result.extend(["","## 指标与复核","",
        "- 车道宽 3.5 m，内侧两条分界线为 y=±1.75 m。车身几何按当帧航向投影 4.69×1.85 m 有向矩形。车心达到 ±0.35 m 只作为起步偏移观察。车身压线与车心跨线各自计量。",
        "- 原始越线使用车心换侧。确认越线要求车心在标线另一侧超过 0.12 m 并连续停留至少 0.25 s。进入某车道中心 ±0.30 m 并持续至少 0.50 s 才记为稳定到达。原始与确认数量之差指未通过筛查的短促换侧，不能据此判断是传感器误报。MCTS 首动作取 replan 时的 plan_a0；DP 的 NA 表示该算法没有此语义量。",
        "- 先用全程历史在同一条标线上配对相邻的反向穿越，再按后一次穿越的时刻归入当前窗口。即使首次穿越在 2.5 s 之前，其后的返回仍计入交互期。windows.csv 同时给出原始与确认反穿次数。最长车心近线要求车速 >5 m/s、车心距同一条线 ≤0.25 m。去阈值抖动版本允许桥接不超过 0.10 s 且不超出 0.30 m 的短暂偏离。车身压线统计含全部车速。持续时间取首末命中采样帧时间之差，分辨率 25 ms。",
        "- 最长车心近线段的候选目标按最后一次稳定车道推断为该标线另一侧车道。入口与出口距目标中心的变化反映实际侧移进展；它不是算法承诺状态。真实首动作、目标中心稳定区间、严格未消抖时长分别见 runs.csv 与 windows.csv。",
        "- 加加速度由车体纵速中心差分、横速×横摆角速度修正、三点移动平均后再差分，采用实际 25 ms 采样及窗口内时间加权 RMS。等长窗指标从存档 CSV 重建；全程原运行器精度指标另存 runs.csv。",
        "- interactions.csv 同时列实际交互、首次可测动作、起点、2.5 s、关注周车最小有符号净距的时刻与相对几何。relative_x 为周车相对自车的有符号中心纵距；longitudinal_projection_gap 为两个有向矩形沿道路纵轴的投影间距，负值为投影重叠。强度与安全依照这些数值及等长观察窗判断。",
        "",f"旧数据目录：{base.as_posix()}",f"新数据目录：{new.as_posix()}", ""])
    if (new/"MCTS_trajectory_comparison.png").is_file():
        result.extend(["[三个工况的配对轨迹图](../MCTS_trajectory_comparison.png)",""])
    return "\n".join(result)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--pilot",type=Path,required=True)
    cli.add_argument("--baseline",type=Path,default=ROOT/"results_cpp/typical_defense_proof720_20261203")
    cli.add_argument("--out",type=Path)
    args=cli.parse_args(); out=args.out or args.pilot/"trajectory_diagnostics"
    old=read_batch(args.baseline,"old15",15.);new=read_batch(args.pilot,"pilot20",20.)
    for name in old:
        assert old[name]["meta"]["planner_seed"]==new[name]["meta"]["planner_seed"]
    runs,windows,events,post=analyze(old,new)
    out.mkdir(exist_ok=True,parents=True)
    save(out/"runs.csv",runs); save(out/"windows.csv",windows); save(out/"interactions.csv",events)
    checkpoints=plan_checkpoints(new["CH3_DN-01_MCTS_run3"])
    (out/"report.md").write_text(report(runs,post,args.baseline.resolve(),args.pilot.resolve(),checkpoints),encoding="utf8")
    print(f"Verified {len(runs)} runs, {len(windows)} windows, {len(events)} observed/scheduled interaction records. {out}")


if __name__=="__main__":
    main()
