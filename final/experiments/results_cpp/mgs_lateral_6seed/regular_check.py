"""Read-only audit of six regular scenes, archived lateral-only CarSim experiment.
python -B -X utf8 regular_check.py             # require 108 chapter runs + 36 raw controls
python -B -X utf8 regular_check.py --check     # read-only partial verification
python -B -X utf8 regular_check.py --raw-check # diagnose prediction comparison only
The script never loads the model or calls the simulator.
"""
from pathlib import Path
from statistics import mean
from functools import lru_cache
import csv,json,hashlib,os,sys,argparse
sys.dont_write_bytecode=True
for var in ("OMP_NUM_THREADS","MKL_NUM_THREADS","OPENBLAS_NUM_THREADS","NUMEXPR_NUM_THREADS"):os.environ[var]="1"
import numpy as np
D=Path(__file__).resolve().parent
N=D.parent/"mgs_newseed_s42"
O=D.parent/"mgs_hd_causal_v1_s42"
A=D.parent/"mgs_adaptive_s42"
P=D.parent/"p2_matrix_1216"
sys.path[:0]=[str(N),str(P)]
from regular import Canvas,INK,SUB,TEAL,WARN,FAINT,MINT,PEACH,GRAY,RULE
import geometry_audit as geo
C3,C4,JOINT,RAW="ch3only","ch4only","joint_k2","raw"
BASES=(C3,C4,RAW)
LABEL={C3:"第三章",C4:"第四章",JOINT:"第五章联合",RAW:"原始六维MGS联合"}
SHORT={C3:"第三章",C4:"第四章",JOINT:"联合",RAW:"原六维"}
SCENES=("CI-01","CO-01","LC-01","DN-01","BS-01","CH-01")
IDS=(1,2,3,70689,54101,23332)
RULES=("等时长","横向RMS","换道次数","均速","加加速度","规划切换","路线或换道时刻","到250米时间","行程","转角","净距","碰撞")
FIELDS={"min_gap_m":"净距_m","min_ttc_s":"最低TTC_s","tet_s":"TET_s","min_thw_s":"最小THW_s","v_mean_kmh":"均速_kmh",
        "dx_m":"行程_m","t_goal_s":"到250米_s","delta_max_deg":"前轮转角峰值_deg","jerk_rms":"纵向加加速度RMS_mps3",
        "ay_max":"横向加速度峰值_mps2","lane_changes":"换道次数","plan_switches":"规划切换次数","lead_brake_frames":"前车应急帧",
        "plan_brake_frames":"规划应急帧","solver_nonzero":"外层非零次数","solver_attempts":"外层求解次数"}
FLAGS={"success":"成功","collision_obb":"车体碰撞","offroad":"越界","fault_stop_frames":"故障停车帧","stopped_early":"提前结束"}
CONTROLS="delta_rad T_fl T_fr T_rl T_rr control_source".split()
POSE="ego_x ego_y ego_yaw ego_vx ego_vy ego_r".split()
ACTORS=[f"a{j}_{k}" for j in range(1,6) for k in ("valid","x","y","vx","vy","yaw")]
GEOM_KEYS="seed mu duration_s ego_v0_mps desired_speed_mps ego_x0_m ego_y0_m mpc_sample_time_s mpc_intervals mpc_horizon_s actors".split()
COHORTS=("原种子","新种子","全部")
def check(ok,reason):
    if not ok:raise ValueError(reason)
def read(p):return json.loads(p.read_text("utf-8-sig"))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save_csv(name,data):
    with (D/("常规"+name+".csv")).open("w",encoding="utf-8-sig",newline="") as f:
        wr=csv.DictWriter(f,list(dict.fromkeys(k for r in data for k in r)))
        wr.writeheader();wr.writerows(data)
def read_csv(p):
    with p.open(encoding="utf-8-sig",newline="") as f:return list(csv.DictReader(f))
def num(x):
    v=float(x)
    return v if np.isfinite(v) else None
def fmt(v,d=4,sign=False):
    if v is None:return "—"
    if sign:
        if abs(v)<1e-12:return "0"
        return f"{v:+.{d}f}" if abs(v)>=.5*10**-d else f"{v:+.2g}"
    return f"{v:.{d}f}"
def runs(mask):
    d=np.diff(np.r_[0,np.asarray(mask,int),0])
    return zip(np.flatnonzero(d==1),np.flatnonzero(d==-1)-1)
def first(t,b):return geo.first(t,b)
def seq(t,b):return "、".join(f"{t[i]:.3f}–{t[j]:.3f}" for i,j in runs(b))
def matrix(tr,keys):return np.column_stack([tr[k] for k in keys])
def different(x,y):
    check(x.shape==y.shape,"Aligned shape")
    return ~((x==y)|(np.isnan(x)&np.isnan(y))).reshape(len(x),-1).all(axis=1)
def batch(run):return COHORTS[int(run>3)]
def ident(scene,run,seed):return dict(场景=scene,批次=batch(run),序号=IDS.index(run)%3+1,运行编号=run,实际种子=seed)
def label(r):return f"{r['场景']} {r['批次'][0]}{r['序号']}"
def group(data,b=None,s=None,batch_name=None):
    return [r for r in data if (not b or r["基准代码"]==b) and (not s or s=="全部" or r["场景"]==s) and
            (not batch_name or batch_name=="全部" or r["批次"]==batch_name)]
def raw_folder(scene,run):
    if run<=3:return O/"runs"/scene/str(run)/"joint_k2"
    return N/"controls"/scene/str(IDS.index(run)-2)/"raw"

@lru_cache(None)
def context():
    h=read(D/"manifest.json")
    check(h["index"]==sha(D/"index.json") and h["cases"]==sha(D/"cases.json"),"Matrix files")
    check(h["source"]==sha(N/"manifest.json") and h["launcher"]==sha(D/"run_six.py"),"Launcher")
    check(h["runner"]==sha(N/"runner/rp_sim_runner.exe") and h["original_runner"]==sha(O/"runner/rp_sim_runner.exe"),"Runner")
    check(h["policy"]==sha(A/"policy.py") and h["adapter"]==sha(A/"ablate.py") and h["projection"]==sha(A/"projection.py"),"Policy")
    check(h["intervention"]=="lateral_only" and h["ids"]==list(IDS) and h["arms"]==[C3,C4,JOINT],"Methods")
    index=read(D/"index.json");cases=read(D/"cases.json")
    lookup={(r["scene"],r["run_id"],r["arm"]):r for r in index}
    check(len(index)==len(cases)==len(lookup)==180 and len(set(r["path"] for r in index))==180,"180 unique cases")
    for s in SCENES:
        seeds=[]
        for run in IDS:
            triple=[lookup[s,run,j] for j in (C3,C4,JOINT)]
            check(len(set(r["seed"] for r in triple))==1,(s,run))
            seeds.append(triple[0]["seed"])
            for r in triple:
                check(r["i"]==IDS.index(run)+1 and r["case"] in cases and r["reuse"]==(r["arm"]==JOINT),r)
        check(len(set(seeds))==6,(s,"Distinct seeds"))
    return h,lookup,cases

def audit_packet(d,q,method):
    # Trace only frozen, numeric arrays. Recompute the lateral gate for every MGS packet:
    # this also establishes equivalence of the older history_3s branch on these inputs.
    with np.load(d/"raw5s.npz",allow_pickle=False) as r:
        obs,code,post,ts,ids=[r[k] for k in ("state","code","xy","times","ids")]
        check(np.allclose(r["future_s"],np.arange(1,26)*.2,rtol=0,atol=1e-8),d)
    u=code==1
    check(len(ts)==q["n_obs"] and np.allclose(ts,np.arange(len(ts))*.05,rtol=0,atol=1e-8),d)
    check(u.sum()==q["network_packets"] and q["invalid_cv"]==0 and max(q["p1_error_m"],q["p2_error_m"])<1e-7,d)
    check(np.array_equal(code,np.where(obs[:,1:,0]>0,np.where(ts[:,None]<3.,2,1),0)),d)
    check(np.isfinite(post[u]).all() and np.isnan(post[~u]).all(),d)
    mode=np.zeros_like(code)
    pre=post
    if method!=RAW:
        names=["mode.npy","neural_xy.npy","accel.npy"]
        check(all(sha(d/key)==q["files"][key] for key in names),(d,"Mode hashes"))
        mode,pre,acc=[np.load(d/n,allow_pickle=False) for n in names]
        active=mode>0
        check(np.isin(mode,[0,1]).all() and not (active&~u).any(),d)
        check(q["modes"]==[int(u.sum()-active.sum()),int(active.sum()),0] and q["replaced_knots"]==active.sum()*25,d)
        check(np.array_equal(post[u][:,:,1],pre[u][:,:,1]) and np.array_equal(post[~active&u],pre[~active&u]),d)
        check(np.isnan(acc[~active]).all(),d)
        k,j=np.nonzero(u)
        veh=obs[k[:,None]-np.arange(8,-1,-1),j[:,None]+1,:]
        x,y,v=veh[:,-1,1:4].T
        p=pre[u]
        vx=np.diff(np.column_stack([x,p[:,:15,0]]),axis=1)/.2
        mid=.2*(np.arange(15)+.5)
        excess=np.maximum(0,np.maximum((np.maximum(0,v[:,None]-5*mid)-vx).max(1),
                                          (vx-v[:,None]-3*mid).max(1)))
        score=np.maximum((vx.min(1)<-.05).astype(float),np.maximum(abs(vx[:,0]-v)*.2/.35,
                          excess/np.maximum(2.,.25*v)))
        vy=abs(veh[:,:,4]).max(1)
        dy=abs(p[:,:10,1]-y[:,None]).max(1)
        lat=(vy>=.2)|((vy>=.05)&(dy>=.5))
        expect=lat&(score>=np.where(mode[k-1,j]==1,.5,1.))
        check(np.array_equal(expect,active[u]),("Replay lateral rule",d))
        if active.any():
            a=acc[active];v0=obs[:,1:,3][active][:,None];x0=obs[:,1:,1][active][:,None]
            vpred=v0+.2*np.cumsum(a,axis=1)
            recon=x0+.2*np.cumsum(vpred-.1*a,axis=1)
            check(abs(recon-post[active][:,:,0]).max()<1e-7 and vpred.min()>=-1e-7 and
                  a.min()>=-5-1e-7 and a.max()<=3+1e-7,("Integration",d))
    return dict(observed=obs,pre=pre,post=post,mode=mode,ids=ids,ts=ts,code=code)


def ttc_audit(tr,cfg,r):
    ego=geo.Vehicle(tr,"ego_",*geo.EGO)
    ve=tr["ego_vx"]*ego.c-tr["ego_vy"]*ego.s
    t=tr["t"]
    ttcs=[];labels=[];details=[]
    for c in cfg["actors"]:
        if not c["active"]:continue
        k=c["slot"];lab=f"a{k}_"
        dx=tr[lab+"x"]-ego.x;dy=tr[lab+"y"]-ego.y
        dv=ve-tr[lab+"vx"]*np.cos(tr[lab+"yaw"])
        gap=dx-.5*(geo.EGO[0]+c["length"])
        active=(dx>0)&(abs(dy)<.5*(geo.EGO[1]+c["width"])+.3)&(tr[lab+"valid"]==1)
        times=np.divide(np.maximum(gap,0),dv,out=np.full_like(t,np.inf),where=active&(dv>.01))
        ttcs.append(times);labels.append(k);details.append((gap,dv,dy))
    ttc=np.asarray(ttcs);k,i=np.unravel_index(np.argmin(ttc),ttc.shape)
    low=ttc.min(0)<2.
    tval=min(10.,ttc[k,i]);hit=tval<10
    tet=np.diff(t)[low[:-1]].sum()
    check(abs(tval-r["min_ttc_s"])<.0015 and abs(tet-r["tet_s"])<.0001,
          ("TTC or TET",cfg["case"],tval,r["min_ttc_s"],tet,r["tet_s"]))
    info=dict(最低TTC时刻_s=t[i] if hit else None,最低TTC目标=labels[k] if hit else None,
              最低TTC时纵距_m=round(details[k][0][i],5) if hit else None,
              最低TTC时闭合速度_mps=round(details[k][1][i],6) if hit else None,
              最低TTC时横向差_m=round(details[k][2][i],5) if hit else None,
              复算最低TTC误差_s=abs(tval-r["min_ttc_s"]),低TTC采样区间_s=seq(t,low))
    return info,low

def inspect(s,run,method):
    h,index,cases=context()
    src=index[s,run,JOINT if method==RAW else method]
    d=raw_folder(s,run) if method==RAW else Path(src["path"])
    cfg=read(d/"scenario.json");q=read(d/"verified.json")
    check(cfg==cases[src["case"]] and q["case"]==cfg["case"] and src["seed"]==cfg["seed"]==q["seed"],d)
    check(q["checkpoint"]==h["model"] and q["service"]==h["service"],("Model",d))
    check(q["runner"]==h["original_runner" if method in (RAW,JOINT) and run<=3 else "runner"],("Runner",d))
    check((cfg["planner_mode"],cfg["controller_mask"])=={C3:(0,1),C4:(2,5),JOINT:(0,5),RAW:(0,5)}[method],d)
    check(cfg["input_profile"]=="mgs_pipe_v1" and not cfg["scheduled_oracle"] and not cfg["oracle_fill"],d)
    if method==RAW:
        check(not q.get("intervention") and (run<=3 or q.get("role")=="raw"),d)
    else:
        check(q["intervention"]==("history_3s" if src["source"]=="equivalent" else "lateral_only") and
              all(q[key]==h[key] for key in ("policy","projection","adapter")),d)
        if src["reuse"]:check(src["archive_sha256"]==sha(d/"verified.json"),d)
        else:check(q["launcher"]==h["launcher"],d)
    for fn in ("scenario.json","metrics_ch5kernel_carsim.csv","run.log","raw5s.npz","mgs_p2.csv","traj/"+src["case"]+".csv"):
        check(q["files"][fn]==sha(d/fn),("Source hash",d,fn))
    packets=audit_packet(d,q,method)
    met,=read_csv(d/"metrics_ch5kernel_carsim.csv")
    m={k:num(met[k]) for k in list(FIELDS)+list(FLAGS)}
    check(m["success"]==q["success"] and m["min_gap_m"]==q["gap_m"] and m["min_ttc_s"]==q["ttc_s"],d)
    gdata=geo.inspect(d,s,run,src["arm"])
    g,lane,_,bg,events,_=gdata
    tr=geo.read_trace(d);t=tr["t"]
    check(len(t)==q["control_steps"] and np.allclose(t[::2],packets["ts"],atol=1.e-8,rtol=0),d)
    extra,low=ttc_audit(tr,cfg,m)
    log=(d/"run.log").read_text(errors="ignore").splitlines()
    qp=[line.split() for line in log if line.startswith("[RP_QP] ")]
    first_calls=sum(int(z[2])==1 for z in qp)
    inner=sum(int(z[4])!=0 for z in qp)
    if qp:check(first_calls==m["solver_attempts"],("QP attempts",d,first_calls,m["solver_attempts"]))
    plans={}
    for line in log:
        if line.startswith("[MCTS] "):
            fields=dict(x.split("=",1) for x in line.split()[1:])
            plans[float(fields["t"])]=(fields["actions"],float(fields["y_end"]))
    stamp=ident(s,run,src["seed"])
    line=dict(**stamp,方案=LABEL[method],方法代码=method,记录来源=src["source"] if method!=RAW else "raw",
         原归档规则=q.get("intervention","raw"),控制帧=len(t),终点_s=t[-1],网络轨迹条数=q["network_packets"],
         横向触发条数=int((packets["mode"]==1).sum()),规划次=len(plans),内层QP记录数=len(qp),内层QP状态非零数=inner,
         内层QP非零首时刻_s=next((float(z[1]) for z in qp if int(z[4])),None),
         实驶路线=g["lane_route"],越线时刻_s=g["lane_times_s"],最近对象=g["closest_slot"],最近时刻_s=g["closest_s"],
         车体复算净距_m=g["obb_gap_m"],车体复算差_mm=g["obb_error_mm"],最小道路余量_m=g["minimum_edge_m"],
         首碰_s=g["first_collision_s"],首次故障停车_s=g["first_fault_s"],背景车相交=g["bg_hit"],
         前车应急采样区间_s=seq(t,tr["control_source"]==2),规划应急采样区间_s=seq(t,tr["control_source"]==3),
         自车状态控制SHA256=g["motion_sha256"],周车状态SHA256=g["actor_history_sha256"],核验记录SHA256=sha(d/"verified.json"),
         路径=d.relative_to(D.parent).as_posix())
    line.update({v:m[k] for k,v in {**FIELDS,**FLAGS}.items()})
    line.update(extra)
    ev=[]
    def append(kind,start,finish,n=None,note=""):
        ev.append(dict(**stamp,方法代码=method,方案=LABEL[method],事件=kind,开始_s=start,末采样_s=finish,帧数=n,说明=note))
    for k,e in enumerate(lane):
        tags=g["lane_route"].split("→")
        append("自车越线",e,e,1,tags[k]+"→"+tags[k+1])
    for e in events:
        append(("常规控制","前车限速","前车应急制动","规划应急制动","故障停车","制动释放")[e["source"]],
               e["start_s"],e["last_sample_s"],e["frames"])
    for i,j in runs(low):append("TTC < 2 s",t[i],t[j],j-i+1)
    if extra["最低TTC时刻_s"] is not None:
        v=extra["最低TTC时刻_s"];append("最低TTC",v,v,1,f"A{extra['最低TTC目标']} · {m['min_ttc_s']:.5f} s")
    v=g["closest_s"];append("最小净距",v,v,1,f"A{g['closest_slot']} · {m['min_gap_m']:.5f} m")
    if g["first_collision_s"] is not None:
        v=g["first_collision_s"];append("车体首碰",v,v,1)
    return dict(path=d,g=gdata,tr=tr,t=t,m=m,line=line,plans=plans,events=sorted(ev,key=lambda x:x["开始_s"]),
                cfg=cfg,packets=packets,method=method)

def tolerance(c):
    # HANDOFF_CH4_T0_TASKS section 6, HANDOFF_CH4_CBF_KERNEL section 0.2.
    inside=lambda val,limit:val is not None and abs(val)<=limit
    vals=[bool(c["equal_duration"]),c["y_rms_m"]<=.2,c["base_lane_changes"]==c["joint_lane_changes"],
          inside(c["speed_pct"],1.),c["jerk_diff_mps3"]<=.05*c["base_jerk_rms"],abs(c["switches_diff"])<=1,
          bool(c["same_route"] and (c["lc_dt_max_s"] is None or c["lc_dt_max_s"]<=.5)),
          inside(c["goal_pct"],2.),inside(c["dx_pct"],1.),c["steer_diff_deg"]<=.05*c["base_delta_max_deg"],
          c["gap_diff_m"]>=0,c["collision_diff"]<=0]
    bad=[name for name,passed in zip(RULES,vals) if not passed]
    t0=[name for name in bad if name in RULES[:6]]
    if "t0_2_pass" in c:
        check(c["t0_2_pass"]==int(not t0) and c["g5_2_pass"]==int(not bad),"Threshold convention")
    return {"T0-2通过":int(not t0),"T0-2未达项":"、".join(t0),"G5-2通过":int(not bad),"G5-2未达项":"、".join(bad)}
def compare(a,b):
    # a = same-seed reference, b = chapter 5. Preserve an early ending as a failed duration check.
    method=a["method"];x=a["g"][0];y=b["g"][0]
    check(all(a["cfg"][k]==b["cfg"][k] for k in GEOM_KEYS),(a["path"],b["path"]))
    ga=a["g"]
    if len(a["t"])!=len(b["t"]) and method==C3:ga=(dict(x,arm="short"),*ga[1:])
    c=geo.compare(ga,b["g"])
    t=a["t"][:c["common_samples"]];n=len(t)
    check(np.array_equal(t,b["t"][:n]),"Frame clock")
    out=dict(**ident(x["scene"],x["run"],x["seed"]),基准=LABEL[method],基准代码=method,
        判据用途="验收" if method==C3 else "参考",基准成功=x["success"],联合成功=y["success"],
        新增失败=int(x["success"] and not y["success"]),恢复成功=int(y["success"] and not x["success"]),
        共同时刻帧数=n,等时长=c["equal_duration"],横向RMS差_m=c["y_rms_m"],横向最大绝对差_m=c["y_max_diff_m"],
        车道顺序相同=c["same_route"],基准路线=x["lane_route"],联合路线=y["lane_route"],
        基准越线时刻_s=c["base_lane_s"],联合越线时刻_s=c["joint_lane_s"],最大越线时差_s=c["lc_dt_max_s"],
        换道次数差=c["joint_lane_changes"]-c["base_lane_changes"],规划切换次数差=c["switches_diff"],
        碰撞差=c["collision_diff"],净距差_m=c["gap_diff_m"],最低TTC差_s=c["ttc_diff_s"],TET差_s=c["tet_diff_s"],
        均速差_kmh=c["speed_diff_kmh"],均速变化_pct=c["speed_pct"],行程变化_pct=c["dx_pct"],到250米用时变化_pct=c["goal_pct"],
        纵向加加速度差_mps3=c["jerk_diff_mps3"],纵向加加速度变化_pct=c["jerk_pct"],
        转角差_deg=c["steer_diff_deg"],转角变化_pct=c["steer_pct"],横向加速度峰值差_mps2=b["m"]["ay_max"]-a["m"]["ay_max"],
        基准净距目标=x["closest_slot"],联合净距目标=y["closest_slot"],基准净距时刻_s=x["closest_s"],联合净距时刻_s=y["closest_s"],
        基准TTC目标=a["line"]["最低TTC目标"],联合TTC目标=b["line"]["最低TTC目标"],
        基准TTC时刻_s=a["line"]["最低TTC时刻_s"],联合TTC时刻_s=b["line"]["最低TTC时刻_s"],
        基准前车应急帧=x["lead_brake_frames"],联合前车应急帧=y["lead_brake_frames"],
        基准修正条数=a["line"]["横向触发条数"],联合修正条数=b["line"]["横向触发条数"],
        基准规划应急帧=x["plan_brake_frames"],联合规划应急帧=y["plan_brake_frames"])
    out.update(tolerance(c))
    for tag,keys in [("周车",ACTORS),("自车状态",POSE),("自车控制",CONTROLS)]:
        mask=different(matrix(a["tr"],keys)[:n],matrix(b["tr"],keys)[:n])
        out[tag+"差异帧数"]=int(mask.sum())
        out[tag+"首异_s"]=first(t,mask)
    out["自车状态控制逐帧同"]=int(x["motion_sha256"]==y["motion_sha256"])
    out["周车逐帧同"]=int(x["actor_history_sha256"]==y["actor_history_sha256"])
    out["周车共同段相同"]=int(out["周车差异帧数"]==0)
    out["暖机自车一致"]=int(all(out[k+"首异_s"] is None or out[k+"首异_s"]>=3. for k in ("自车状态","自车控制")))
    a1,b1=a["packets"],b["packets"];ts=a1["ts"][:min(len(a1["ts"]),len(b1["ts"]))]
    for k,tag in [("observed","观测"),("ids","邻居"),("pre","原始预测"),("mode","修正标记"),("post","最终预测")]:
        mask=different(a1[k][:len(ts)],b1[k][:len(ts)])
        out[tag+"差异批数"]=int(mask.sum());out[tag+"首异_s"]=first(ts,mask)
    out["规划动作序列首异_s"]=next((k for k in sorted(set(a["plans"])&set(b["plans"]))
        if a["plans"][k][0]!=b["plans"][k][0]),None)
    if out["自车控制首异_s"] is not None:
        t0=out["自车控制首异_s"]
        out["首次控制分歧前及当拍预测相同"]=int(out["最终预测首异_s"] is None or out["最终预测首异_s"]>t0)
        for tag,d in (("基准",a),("联合",b)):
            out[tag+"控制分歧前修正条数"]=int(np.sum(d["packets"]["mode"][d["packets"]["ts"]<=t0]>0))
    for tag,d in (("基准",a),("联合",b)):
        out.update({tag+v:d["m"][k] for k,v in FIELDS.items()})
    return out


def collect(partial=False,raw_only=False):
    _,idx,_=context()
    rows=[];pairs=[];events=[];focus=[]
    for s in SCENES:
        for run in IDS:
            if not raw_only and partial and not all((Path(idx[s,run,m]["path"])/"verified.json").is_file() for m in (C3,C4)):
                continue
            j=inspect(s,run,JOINT)
            rows.append(j["line"]);events+=j["events"]
            for m in ([RAW] if raw_only else BASES):
                a=inspect(s,run,m)
                pair=compare(a,j)
                rows.append(a["line"]);events+=a["events"];pairs.append(pair)
                check(pair["周车共同段相同"],("Traffic changes",s,run,m))
                if m==RAW and not pair["自车状态控制逐帧同"]:
                    stamp=pair["自车控制首异_s"]
                    snap=round(stamp*20) if stamp is not None else None
                    if snap is not None and snap<len(j["packets"]["ts"]):
                        now=j["packets"]["ts"][snap]
                        peak=np.abs(j["packets"]["post"][snap,:,:,0]-a["packets"]["post"][snap,:,:,0])
                        slots=np.flatnonzero(j["packets"]["mode"][snap])+1
                        info={"预测观测时刻_s":now,"此前观测一致":int(pair["观测首异_s"] is None or pair["观测首异_s"]>now),
                          "当拍修正目标":"、".join(f"A{k}" for k in slots) or "无",
                          "纵向修正峰值_m":round(float(np.nanmax(peak)),6)}
                    else:info={}
                    if stamp in j["plans"] and stamp in a["plans"]:
                        for t,obj in (("原始",a),("修正",j)):
                            seqs,end=obj["plans"][stamp]
                            info[t+"动作序列"]=seqs;info[t+"终点y_m"]=end
                    focus.append({**pair,**info,"t":j["t"],"joint_y":j["tr"]["ego_y"],"raw_y":a["tr"]["ego_y"]})
    if not partial:
        check(len(rows)==(72 if raw_only else 144) and len(pairs)==(36 if raw_only else 108),"Missing cases")
    return rows,pairs,events,focus

def aggregate(pairs):
    ret=[]
    for b in BASES:
        for s in (*SCENES,"全部"):
            for cat in COHORTS:
                rs=group(pairs,b,s,cat)
                if not rs:continue
                row={"基准":LABEL[b],"场景":s,"批次":cat,"组数":len(rs),"规则用途":"验收" if b==C3 else "参考"}
                for k in ["基准成功","联合成功","新增失败","恢复成功","自车状态控制逐帧同","周车逐帧同","车道顺序相同",
                          "暖机自车一致","T0-2通过","G5-2通过"]:
                    row[k+"组数"]=sum(r[k] for r in rs)
                for desc,k,v in [("净距","净距差_m",1),("最低TTC","最低TTC差_s",1),("TET","TET差_s",-1),
                                 ("均速","均速差_kmh",1),("纵向加加速度","纵向加加速度差_mps3",-1),
                                 ("横向加速度峰值","横向加速度峰值差_mps2",-1)]:
                    row[desc+"有利组数"]=sum(r[k]*v>0 for r in rs)
                    row[desc+"相等组数"]=sum(r[k]*v==0 for r in rs)
                    row[desc+"不利组数"]=sum(r[k]*v<0 for r in rs)
                    row["最不利"+k]=min((r[k] for r in rs),key=lambda x:v*x)
                row.update(最大横向RMS差_m=max(x["横向RMS差_m"] for x in rs),
                           最大横向差_m=max(x["横向最大绝对差_m"] for x in rs),
                           最终预测发生变化组数=sum(x["最终预测差异批数"]>0 for x in rs))
                for k in ["净距_m","最低TTC_s","TET_s","均速_kmh","纵向加加速度RMS_mps3","横向加速度峰值_mps2","前车应急帧","规划应急帧"]:
                    for name in ("基准","联合"):
                        row[name+"平均"+k]=mean(r[name+k] for r in rs)
                    row["平均变化_"+k]=row["联合平均"+k]-row["基准平均"+k]
                ret.append(row)
    return ret

def status(pairs):
    for b in BASES:
        rows=group(pairs,b)
        if not rows:continue
        print(LABEL[b],"n",len(rows),"equal motion",sum(x["自车状态控制逐帧同"] for x in rows),
              "T0-2",sum(x["T0-2通过"] for x in rows),"G5-2",sum(x["G5-2通过"] for x in rows),
              "gap down",sum(x["净距差_m"]<0 for x in rows),"TTC down",sum(x["最低TTC差_s"]<0 for x in rows),
              "TET up",sum(x["TET差_s"]>0 for x in rows))
        if b!=C4:
            for r in rows:
                if not r["G5-2通过"]:print("  ",label(r),r["实际种子"],r["G5-2未达项"])

def grid(pairs):
    lookup={(x["场景"],x["运行编号"],x["基准代码"]):x for x in pairs}
    keys=[(s,i) for s in SCENES for i in IDS if (s,i,C3) in lookup]
    n=len(keys)
    if not n:return
    fields=[("净距 m","净距差_m",5,1),("TTC s","最低TTC差_s",5,1),("TET s","TET差_s",3,-1),
            ("均速 km/h","均速差_kmh",4,1),("纵向 jerk","纵向加加速度差_mps3",6,-1)]
    columns=[("场景",125),("批次",96),("实际种子",159),("RMS m",135),("T0-2",107),("G5-2",107)]
    rw=154;init=sum(w for _,w in columns);W=2*48+init+rw*len(fields)*3+30
    h=49;top=296
    count=sum(any(a==s for a,_ in keys) for s in SCENES)
    end=top+h*n+count*10
    art=Canvas(W,end+180)
    art.left(48,63,"常规六场景    |    第五章联合控制的逐种子差异",44,INK,True)
    c3=group(pairs,C3)
    art.text(W-48,63,f"第三章一致性验收     T0-2   {sum(x['T0-2通过'] for x in c3)} / {n}       G5-2   {sum(x['G5-2通过'] for x in c3)} / {n}",28,INK,True,align="right")
    art.left(48,125,"数值均为联合减对应基准。左侧 RMS、T0-2 和 G5-2 只对照第三章。原六维对照共用第五章控制器，比较是否修正预测纵向位置 x。",26,SUB)
    for i,(s,c) in enumerate([("有利",TEAL),("不利",WARN),("相同",GRAY)]):
        x=W-558+i*170;art.box(x,114,23,23,c);art.left(x+35,125,s,24,INK,True)
    x=48
    for title,w in columns:
        art.box(x,183,w-2,107,INK)
        art.text(x+w/2-1,236,title,23,"white",True,w=w-8);x+=w
    for title in ["联合 − 第三章单独","联合 − 第四章单独","联合 − 原始六维 MGS 联合"]:
        x+=10;art.box(x,183,rw*len(fields)-2,56,"#225966" if "第三" in title else INK)
        art.text(x+rw*len(fields)/2,211,title,26,"white",True)
        for text,*_ in fields:
            art.box(x,239,rw-2,51,"#E1EBF0");art.text(x+rw/2,265,text,21,INK,True,w=rw-9);x+=rw
    y=top
    for scene in SCENES:
        subset=[k for k in keys if k[0]==scene]
        if not subset:continue
        art.box(48,y,columns[0][1]-2,h*len(subset)-2,FAINT)
        art.text(48+columns[0][1]/2,y+h*len(subset)/2,scene,28,INK,True,True)
        for _,run in subset:
            x=48+columns[0][1]
            r=lookup[scene,run,C3];neutral="#F6F9FB" if run<=3 else "#EDF3F6"
            first=[r["批次"][0]+str(r["序号"]),r["实际种子"],fmt(r["横向RMS差_m"],4),
                   "通过" if r["T0-2通过"] else "未达","通过" if r["G5-2通过"] else "未达"]
            for j,(v,(_,w)) in enumerate(zip(first,columns[1:])):
                ink=TEAL if j>=3 else INK;bg=neutral
                if v=="未达" or (j==2 and r["横向RMS差_m"]>.20):bg,ink=PEACH,WARN
                art.box(x,y,w-2,h-1,bg)
                art.text(x+w/2,y+h/2,v,22,ink,j>=3,j in (1,2),w=w-8)
                x+=w
            for b in BASES:
                x+=10;row=lookup[scene,run,b]
                for _,key,precision,direction in fields:
                    v=row[key];sense=v*direction
                    ink=TEAL if sense>0 else WARN if sense<0 else GRAY
                    bg=MINT if sense>0 else PEACH if sense<0 else neutral
                    art.box(x,y,rw-2,h-1,bg)
                    if sense:
                        art.text(x+rw/2,y+h/2,fmt(v,precision,True),22,ink,True,True,w=rw-8)
                    else:art.box(x+rw/2-3,y+h/2-3,6,6,"#9AAEB8")
                    x+=rw
            y+=h
        y+=10
    art.line(48,end,W-48,end,RULE)
    for i,(tag,note) in enumerate([
      ("配对","原 1–3 和新 1–3 分别对应两批各 3 个运行编号。每行只计算相同场景、实际种子和周车设置下的差值。各次闭环使用各自的实时观测。"),
      ("指标","净距和 TTC 均为全程最小值，TTC 封顶 10 s。TET 为 TTC 低于 2 s 的累计时间。纵向 jerk 为加加速度 RMS，单位 m/s³。横向轨迹 RMS 取车身中心 y 的等时刻差值。"),
      ("判读","颜色仅标示数值方向。净距与 TTC 增加、TET 与加加速度减小视为有利，均速只表示效率。灰点为归档值相同。通过判据不代表每一项安全指标都改善。")]):
        art.left(48,end+38+i*52,tag,24,INK,True);art.left(151,end+38+i*52,note,24,SUB)
    return art.finish()


def focus_plot(focus,pairs):
    raw=group(pairs,RAW)
    if not focus:return None
    W=2380;H=322+len(focus)*478+136;art=Canvas(W,H)
    art.left(49,62,"固定第五章控制器    |    哪些种子的实驶轨迹受纵向修正影响",43,INK,True)
    art.left(49,123,"同种子独立闭环。两版都用同一六维 MGS 权重，修正版只在周车横向活动且纵向预测异常时约束预测纵向位置 x。",26,SUB)
    n=len(raw)
    metrics=[("预测点变化",sum(r["最终预测差异批数"]>0 for r in raw)),("自车运动和控制变化",len(focus)),
             ("最小净距下降",sum(r["净距差_m"]<0 for r in raw)),("最低 TTC 下降",sum(r["最低TTC差_s"]<0 for r in raw))]
    for i,(tag,num) in enumerate(metrics):
        w=(W-96)/4;x=48+w*i
        art.box(x,164,w-2,75,FAINT);art.left(x+20,202,tag,24,INK,True)
        art.text(x+w-30,202,f"{num} / {n}",33,TEAL,True,align="right")
    for x,c,txt in [(55,GRAY,"原始六维 MGS"),(431,TEAL,"仅横向活动触发修正")]:
        art.line(x,280,x+65,280,c,6);art.left(x+80,280,txt,24,c,True)
    art.left(910,280,"纵轴为自车中心 y，单位 m。横轴为仿真时间，单位 s。横向虚线为车道分界线。",23,SUB)
    for i,r in enumerate(focus):
        top=322+478*i
        art.box(48,top,W-96,66,"#E8F0F3")
        art.left(67,top+33,f"{r['场景']}    {r['批次']}第 {r['序号']} 组      ·      种子 {r['实际种子']}",28,INK,True)
        art.text(W-65,top+33,f"路线    {r['联合路线']}      |      横向 RMS 差   {r['横向RMS差_m']:.4f} m      |      最大越线时差   {fmt(r['最大越线时差_s'],3)} s",24,INK,True,align="right")
        t=r["t"];lo,hi=(-.35,3.85) if np.mean(r["joint_y"])>0 else (-3.85,.35)
        xa,xb=146,1468;yt=top+113;yb=top+376
        def X(x):return xa+(xb-xa)*x/t[-1]
        def Y(y):return yt+(yb-yt)*(hi-y)/(hi-lo)
        art.box(xa,yt,xb-xa,yb-yt,"#F7FAFB")
        for val in (0,5,10,15,20,25,30):
            art.line(X(val),yt,X(val),yb,RULE,1)
            art.text(X(val),yb+28,str(val),21,SUB,False,True)
        for val in ([0,1.75,3.5] if hi>1 else [0,-1.75,-3.5]):
            if abs(val)==1.75:
                for xx in range(xa,xb,20):art.line(xx,Y(val),min(xb,xx+10),Y(val),"#BE754D",2)
            else:art.line(xa,Y(val),xb,Y(val),RULE,1)
            art.text(xa-15,Y(val),str(val),22,SUB,False,True,align="right")
        for curve,c,width in [(r["raw_y"],GRAY,7),(r["joint_y"],TEAL,4)]:
            art.p.line([(round(2*X(x)),round(2*Y(y))) for x,y in zip(t,curve)],fill=c,width=2*width,joint="curve")
        branch=r["自车控制首异_s"]
        for yy in range(yt,yb,17):art.line(X(branch),yy,X(branch),min(yb,yy+9),WARN,2)
        art.text(X(branch)-14,yt+112,f"{branch:.2f} s",22,WARN,True,True,align="right")
        art.dot(X(branch),Y(r["joint_y"][round(40*branch)]),WARN,8)
        ends=[round(r[k+'终点y_m'],3) or 0. for k in ('原始','修正')]
        notes=[("控制首次不同",f"{branch:.3f} s，修正目标 {r.get('当拍修正目标','—')}"),
               ("规划终点 y",f"{ends[0]:.3f} m  →  {ends[1]:.3f} m"),
               ("原版越线",r["基准越线时刻_s"].replace(" | ","、")+" s"),
               ("修正版越线",r["联合越线时刻_s"].replace(" | ","、")+" s"),
               ("最低 TTC",f"{r['基准最低TTC_s']:.5f} s  →  {r['联合最低TTC_s']:.5f} s"),
               ("最小净距差",f"{1000*r['净距差_m']:+.2f} mm")]
        for j,(tag,v) in enumerate(notes):
            y=top+114+j*55
            art.left(1536,y,tag,24,SUB,True)
            art.left(1734,y,v,26,TEAL if j>=4 else INK,True,w=555)
    end=H-136
    art.line(48,end,W-48,end,RULE)
    art.left(50,end+41,"本图只列自车运动或控制发生变化的组。竖向虚线标出首次控制分歧。分歧后自车状态可能改变，随后两版的预测输入也可能不同。",23,SUB)
    art.left(50,end+88,"净距、TTC 与纵向加加速度的变化需分别判断。此处比较预测修正的影响，第三章与第五章的一致性验收另表列出。",23,SUB)
    return art.finish()

def top_summary(rows,pairs):
    out=[]
    for m in (C3,C4,JOINT,RAW):
        rr=[r for r in rows if r["方法代码"]==m]
        if not rr:continue
        out.append("| "+LABEL[m]+" | "+" | ".join(str(sum(int(bool(r[k])) for r in rr)) for k in
                    ["成功","车体碰撞","越界","故障停车帧","外层非零次数","前车应急帧","规划应急帧"])+
                   f" | {sum(r['内层QP状态非零数'] for r in rr):,} / {sum(r['内层QP记录数'] for r in rr):,} |")
    return out
def clean_time(r,k):
    return "—" if not r[k] else r[k].replace(" | ","、")
def counts(s):
    return f"{sum(r['T0-2通过'] for r in s)}/{len(s)}、{sum(r['G5-2通过'] for r in s)}/{len(s)}"
def describe(rows,pairs,focus):
    c3,c4,raw=[group(pairs,m) for m in BASES]
    n=len(c3)
    def worse(arr,k):return sum(r[k]<0 for r in arr)
    out=["# 常规六场景的同种子闭环比较","",
         f"本次核对 {n} 组交通条件。**第五章联合相对第三章单独，T0-2、G5-2 分别通过 {counts(c3)} 组。** "
         f"联合与第三章的自车状态及控制逐帧一致 {sum(r['自车状态控制逐帧同'] for r in c3)}/{n} 组。"
         f"最小车体净距降低 {worse(c3,'净距差_m')} 组，最低 TTC 降低 {worse(c3,'最低TTC差_s')} 组。","",
         "第三、四、五章均接入同一六维 MGS 及相同的周车预测修正规则。"
         "只有周车正在横向运动且纵向预测异常时才修正其纵向位置 x，横向位置 y 保留本次网络原值。"
         "另设原始六维 MGS 对照，保持第五章联合控制，仅关闭上述预测修正。","",
         "![常规六场景逐组差异](常规三章逐种子差异.png)","",
         "## 安全事件和求解状态","",
         "前七个数值列统计发生对应事件的试验组数，最后一列按内层 QP 调用累计，包含重试。","",
         "| 方案 | 成功 | 车体碰撞 | 越界 | 故障停车 | 外层非零 | 前车应急 | 规划应急 | 内层 QP 非零 / 日志条数 |",
         "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]+top_summary(rows,pairs)
    a=[r for r in rows if r["方法代码"]==C3];j=[r for r in rows if r["方法代码"]==JOINT]
    if any(r["内层QP状态非零数"] for r in a):
        out+=["",f"第三章有 {sum(r['内层QP状态非零数']>0 for r in a)}/{len(a)} 组出现内层 QP 非零状态。"
              "成功沿用指标文件的外层判定。内层状态来自 run.log 的 RP_QP 记录，验收规则与内部求解状态分别报告。"]
    hi=max((r["车体复算差_mm"] for r in rows),default=0.)
    out+=["",f"按 25 ms 轨迹复算有向车体净距，与指标文件的最大绝对差为 {hi:.4f} mm。"
          f"联合控制中 {sum(r['TET_s']>0 for r in j)} 组出现 TTC 低于 2 s 的记录，{sum(r['背景车相交'] for r in j)} 组存在周车互相接触。"
          "TTC 取满足前向、横向和接近速度门限的目标，封顶 10 s。TET 按低于 2 s 的帧累计。"
          "各极值可以来自不同车辆或时刻。","",
          "## 联合相对第三、第四章的变化","",
          "下表给出各组差值的算术平均。净距和 TTC 先在每次闭环内取最小值，单位依次为 m、s、s、km/h 和 m/s³。"
          "最后一列为净距下降、TTC 下降、TET 上升的组数。","",
          "| 对照 | 场景 | 组数 | 净距差 | TTC 差 | TET 差 | 均速差 | 纵向加加速度 RMS 差 | 安全指标不利组数 |",
          "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for ref in (C3,C4):
        for scene in (*SCENES,"全部"):
            rs=group(pairs,ref,scene)
            if not rs:continue
            out.append(f"| {SHORT[ref]} | {scene} | {len(rs)} | "+" | ".join(
                fmt(mean(r[k] for r in rs),p,True) for k,p in [("净距差_m",5),("最低TTC差_s",5),("TET差_s",4),
                ("均速差_kmh",4),("纵向加加速度差_mps3",6)])+
                f" | {worse(rs,'净距差_m')} / {worse(rs,'最低TTC差_s')} / {sum(r['TET差_s']>0 for r in rs)} |")
    if c4:
        out+=["",f"相对第四章，联合控制改变了 {sum(not r['车道顺序相同'] for r in c4)}/{len(c4)} 组实驶车道顺序。"
           f"{sum(r['基准净距目标']!=r['联合净距目标'] for r in c4)} 组最小净距对应的车辆改变。"
           "比较安全指标时需同时看路线、最近对象和制动事件。"]
    for ref in (C3,C4):
        rs=group(pairs,ref)
        if not rs:continue
        gap=min(rs,key=lambda r:r["净距差_m"]);ttc=min(rs,key=lambda r:r["最低TTC差_s"])
        if gap["净距差_m"]<0:
            out+=["",f"相对{SHORT[ref]}，最小净距下降幅度最大的是 {label(gap)}，"
               f"{gap['基准净距_m']:.5f} → {gap['联合净距_m']:.5f} m。最近对象为 A{gap['基准净距目标']} → A{gap['联合净距目标']}，"
               f"出现时刻为 {gap['基准净距时刻_s']:.3f} → {gap['联合净距时刻_s']:.3f} s。"
               f"实驶路线分别为 {gap['基准路线']} 和 {gap['联合路线']}。"]
        if ttc["最低TTC差_s"]<0:
            out+=["",f"相对{SHORT[ref]}，最低 TTC 下降幅度最大的是 {label(ttc)}，"
                  f"{ttc['基准最低TTC_s']:.5f} → {ttc['联合最低TTC_s']:.5f} s，"
                  f"TET 为 {ttc['基准TET_s']:.3f} → {ttc['联合TET_s']:.3f} s。"]
    out+=["","## 分种子批次核对行为一致性","",
         "仅第三章作为正式基准。相对第四章及原始六维 MGS 的两列通过率为同一阈值下的参考结果。","",
         "| 基准 | 批次 | 组数 | 自车运动与控制逐帧同 | 周车全程逐帧同 | T0-2 通过 | G5-2 通过 | 横向 RMS 差最大值 m |",
         "|---|---|---:|---:|---:|---:|---:|---:|"]
    for b in BASES:
        for cat in COHORTS:
            rs=group(pairs,b,batch_name=cat)
            if not rs:continue
            out.append(f"| {SHORT[b]} | {cat} | {len(rs)} | "+" | ".join(str(sum(r[k] for r in rs)) for k in
              ["自车状态控制逐帧同","周车逐帧同","T0-2通过","G5-2通过"])+f" | {max(r['横向RMS差_m'] for r in rs):.5f} |")
    bad=[r for r in c3 if not r["G5-2通过"]]
    if bad:
        out+=["","**相对第三章未达项**","",
              "| 试验 | 实际种子 | 横向 RMS 差 m | T0-2 未达项 | G5-2 未达项 | 净距差 mm | TTC 差 s |",
              "|---|---:|---:|---|---|---:|---:|"]
        for r in bad:
            out.append(f"| {label(r)} | {r['实际种子']} | {r['横向RMS差_m']:.5f} | {r['T0-2未达项'] or '—'} | {r['G5-2未达项']} | "
                       f"{fmt(1000*r['净距差_m'],2,True)} | {fmt(r['最低TTC差_s'],5,True)} |")
        raw_lut={(r["场景"],r["实际种子"]):r for r in raw}
        unchanged=[r for r in bad if raw_lut[r["场景"],r["实际种子"]]["自车状态控制逐帧同"]]
        no_gate=[r for r in bad if r["基准修正条数"]==r["联合修正条数"]==0]
        out+=["","下表逐组核查控制首次出现差异的时间。修正条数按全程目标预测计，依次为第三章和第五章。"
              "百分比以第三章单独为分母。均速和行程的验收限制为双向，增加超过阈值也会未达。","",
              "| 试验 | 控制首次不同 s | 预测首次不同 s | 修正条数 | 均速变化 % | 行程变化 % | 纵向加加速度变化 % | 转角变化 % | 第三章 → 联合峰值转角 ° |",
              "|---|---:|---:|---:|---:|---:|---:|---:|---|"]
        for r in bad:
            out.append(f"| {label(r)} | {fmt(r['自车控制首异_s'],3)} | {fmt(r['最终预测首异_s'],3)} | "
                   f"{r['基准修正条数']} / {r['联合修正条数']} | "+" | ".join(fmt(r[k],3,True) for k in
                   ["均速变化_pct","行程变化_pct","纵向加加速度变化_pct","转角变化_pct"])+
                   f" | {r['基准前轮转角峰值_deg']:.5f} → {r['联合前轮转角峰值_deg']:.5f} |")
        out+=["",f"以上 {len(bad)} 组中，{len(no_gate)} 组的第三章及第五章均未触发预测修正。"
              f"{len(unchanged)} 组的联合控制与同种子原始六维 MGS 联合控制逐帧相同。"
              "对后者，关闭预测修正后仍存在同样的第三章与第五章差异。控制先于预测出现差异时，后续预测变化不能解释首次控制分歧。"]
    out+=["","## 仅改变预测修正时的结果","",
          f"对照固定为原始六维 MGS 和第五章控制。{sum(r['最终预测差异批数']>0 for r in raw)}/{len(raw)} 组的最终预测点序列改变，"
          f"{len(focus)}/{len(raw)} 组的自车状态或控制改变。净距下降 {worse(raw,'净距差_m')} 组，"
          f"最低 TTC 下降 {worse(raw,'最低TTC差_s')} 组，TET 上升 {sum(r['TET差_s']>0 for r in raw)} 组。"]
    if focus:
        out+=["","![原六维MGS同种子比较](常规原六维轨迹变化.png)","","[首次分歧时刻与规划动作](常规原六维分歧时刻.csv)",""]
        for r in focus:
            out+=[f"- {label(r)}，种子 {r['实际种子']}。首次控制分歧 {r['自车控制首异_s']:.3f} s，"
                 f"此前及当拍观测{'一致' if r.get('此前观测一致') else '不同'}，当拍修正 {r.get('当拍修正目标','—')}。"
                 f"规划序列从 `{r.get('原始动作序列','—')}` 变为 `{r.get('修正动作序列','—')}`。"
                 f"原版越线时刻 {clean_time(r,'基准越线时刻_s')} s，修正版 {clean_time(r,'联合越线时刻_s')} s。"
                 f"净距变化 {1000*r['净距差_m']:+.2f} mm，最低 TTC 变化 {r['最低TTC差_s']:+.5f} s，"
                 f"均速变化 {r['均速差_kmh']:+.4f} km/h，纵向加加速度 RMS 变化 {r['纵向加加速度差_mps3']:+.6f} m/s³，"
                 f"横向加速度峰值变化 {r['横向加速度峰值差_mps2']:+.5f} m/s²。"
                 +("参考 G5-2 未达项为"+r["G5-2未达项"]+"。" if not r["G5-2通过"] else "通过参考 G5-2。")]
    out+=["","## 范围与判据","",
       "- 每场景原批运行编号 1、2、3，新批编号 70689、54101、23332。每个差值沿用相同场景与实际种子。"
       "新旧编号之间没有配对关系。每个方案单独闭环，观测可能随控制分歧改变。原始六维 MGS 对照取原批 mgs_hd_causal_v1_s42/runs 和新批 mgs_newseed_s42/controls 的 raw 记录。",
       "- 原批联合取 mgs_adaptive_s42/confirm_3s 的独立闭环。已核对低速触发为零，并用仅横向分支逐条核验触发决定、未修正轨迹、横向坐标和纵向积分。新批联合直接使用 mgs_newseed_s42/runs 下的 lateral_only。"
       "原批联合和原始六维使用原启动程序，其余使用扩展种子入口。核对记录、权重、周车脚本、初态与轨迹时间轴，计时字段不参与一致性判定。",
       "- T0-2 取 HANDOFF_CH4_T0_TASKS.md 第 6 节。要求等时长，横向轨迹 RMS 差 ≤ 0.20 m，换道次数相同，均速相对差绝对值 ≤ 1%，纵向加加速度 RMS 增幅 ≤ 5%，规划切换次数差绝对值 ≤ 1。",
       "- G5-2 取 HANDOFF_CH4_CBF_KERNEL.md 第 0.2 节和项目既有脚本。另要求同路线，最大跨线时差 ≤ 0.50 s，"
       "到 250 m 用时相对差绝对值 ≤ 2%，行程相对差绝对值 ≤ 1%，峰值转角增幅 ≤ 5%，净距不降且碰撞不增。"
       "按当前常规六场景集合纳入 CI-01。未到达目标里程时用时比较留空，按不满足处理。TTC 与 TET 单独列示。",
       "- 轨迹 RMS 按共同的 25 ms 时刻比较自车中心 y。车体净距由 25 ms 有向矩形复核，统计与判据使用原指标文件的数值。"
       "低 TTC 区间为首末采样时刻，严格小于 2 s 的帧计入累计时长。原始回放存在舍入，细小差值需结合精度解读。","",
       "[逐次指标与核验摘要](常规逐次复核.csv) · [同种子差值与未达项](常规配对差值.csv) · [场景与批次汇总](常规分批汇总.csv) · [逐次事件](常规事件复核.csv)",""]
    return "\n".join(out)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true",help="verify completed scene/seed triples without saving")
    parser.add_argument("--raw-check",action="store_true",help="verify only the 36 original MGS controls and 36 paired joint runs without saving")
    args=parser.parse_args()
    rows,pairs,events,focus=collect(args.check,args.raw_check)
    if not pairs:
        print("No complete regular triples")
        return
    status(pairs)
    stats=aggregate(pairs)
    if args.raw_check:return
    a=grid(pairs);b=focus_plot(focus,pairs)
    text=describe(rows,pairs,focus)
    print("Cases",len(rows),"pair rows",len(pairs),"aggregations",len(stats),"events",len(events))
    if args.check:return
    save_csv("逐次复核",rows)
    save_csv("配对差值",pairs)
    save_csv("分批汇总",stats)
    save_csv("事件复核",events)
    a.save(D/"常规三章逐种子差异.png",dpi=(180,180))
    if b is not None:
        b.save(D/"常规原六维轨迹变化.png",dpi=(180,180))
        save_csv("原六维分歧时刻",[{k:v for k,v in x.items() if k not in ("t","joint_y","raw_y")} for x in focus])
    (D/"常规六场景退化分析.md").write_text(text,encoding="utf8")
if __name__=="__main__":main()

