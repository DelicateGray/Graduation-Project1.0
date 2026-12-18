"""New-seed paired joint_k2 runs. Read-only inputs, no model load or simulation.
Run python -B -X utf8 compare_new.py [--partial] [--check]. Missing arms are
never counted as failures. Completed failures are retained in every table.
"""
import argparse
import csv
import re
import sys
from pathlib import Path
from statistics import stdev

sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
PRE=HERE.parent/"mgs_adaptive_s42"
sys.path.insert(0,str(PRE))
import compare_adaptive as initial
from compare_adaptive import (ARM,EXTRA,MEASURES,JOBS,prior,geo,load,number,ratio,rows,sha,
                              differences,pair,special,intervals)
import numpy as np

LAT,HIST=ARMS=("lateral_only","history_3s")
TITLE={LAT:"仅横向运动触发",HIST:"横向运动或低速稳定3秒触发"}


def folder(src,s,i):
    return HERE/"runs"/s/str(i)/src


def write(name, data):
    assert name.startswith("配对") and data
    with (HERE/name).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for row in data for k in row)))
        w.writeheader()
        w.writerows(data)


def verify_modes(d,state,original,actual,mode,logged,arm):
    """Use only current/past observations, prior mode and this packet's raw forecast."""
    manifest=load(PRE/"manifest.json")
    c=manifest["thresholds"]
    names=manifest["signal_names"]
    assert names==["severity","reverse","first_residual_m","excess_mps","lateral_peak_mps",
                   "dy2_m","speed_span_mps","current_acc_mps2","lateral","steady","factor"]
    signals=np.load(d/"signals.npy",allow_pickle=False)
    assert signals.shape==mode.shape+(len(names),)
    assert np.isfinite(signals[actual]).all() and np.isnan(signals[~actual]).all()
    t,i=np.where(actual)
    assert np.all(t>=c["stable_samples"]-1)
    hist=state[t[:,None]-np.arange(c["stable_samples"]-1,-1,-1),i[:,None]]
    assert np.all(hist[:,:,0]>0)
    x,y,v=hist[:,-1,1:4].T
    pred=original[actual]
    mid=(np.arange(c["window"])+.5)*.2
    u=np.diff(np.column_stack((x,pred[:,:c["window"],0])),axis=1)/.2
    excess=np.maximum(0,np.maximum((np.maximum(0,v[:,None]-5*mid)-u).max(axis=1),
                                   (u-v[:,None]-3*mid).max(axis=1)))
    first=np.abs(u[:,0]-v)*.2
    rev=u.min(axis=1)<-c["reverse_mps"]
    score=np.maximum(rev,np.maximum(first/c["first_m"],excess/np.maximum(c["envelope_floor_mps"],v*c["envelope_frac"])))
    vy=np.abs(hist[:,-c["lateral_samples"]:,4]).max(axis=1)
    dy=np.abs(pred[:,:10,1]-y[:,None]).max(axis=1)
    lat=(vy>=c["vy_mps"])|((vy>=c["incipient_vy_mps"])&(dy>=c["dy_m"]))
    span=np.ptp(hist[:,:,3],axis=1)
    acc=(v-hist[:,-5,3])/.2
    steady=(v<=c["low_mps"])&(span<=c["span_mps"])&(np.abs(acc)<=c["steady_acc"])
    family=np.where(lat,1,np.where(steady,2,0))
    trigger=np.where((family>0)&(mode[t-1,i]==family),c["stay"],c["enter"])
    expected=np.where(score>=trigger,family,0)
    # The revised low-speed rule adds a 3 s range test without changing the lateral branch.
    assert (t>=60).all()
    history=state[t[:,None]-np.arange(60,-1,-1),i[:,None]]
    assert np.all(history[:,:,0]>0)
    span3=np.ptp(history[:,:,3],axis=1)
    expected[(expected==2)&((arm==LAT)|(span3>c["span_mps"]))]=0
    assert np.array_equal(mode[actual],expected)
    evidence=np.column_stack((score,rev,first,excess,vy,dy,span,acc,lat,steady))
    assert np.allclose(evidence,signals[actual,:-1],rtol=0,atol=1.e-8)
    f=signals[actual,-1]
    assert np.all(f[expected!=2]==1.) and np.all((f>0.)&(f<=1.))
    if np.any(mode==2):
        speed_band=np.maximum(c["drift_min_mps"],c["drift_frac"]*state[mode==2,3])
        drift=np.abs(.2*np.cumsum(logged[mode==2],axis=1)).max(axis=1)
        assert np.all(drift<=speed_band+1.e-7)
        scaled=f[expected==2]<1.
        assert np.allclose(drift[scaled],speed_band[scaled],rtol=0,atol=1.e-7)
    return signals


def kinetics(d,r,codes,tr):
    """Recover 200 ms interval accelerations from emitted positions and measured velocity."""
    with np.load(d/"raw5s.npz",allow_pickle=False) as data:
        assert np.array_equal(data["code"],codes)
        assert np.allclose(data["times"],tr["t"][::2],rtol=0,atol=1.e-8)
        assert np.allclose(data["future_s"],np.arange(1,26)*.2,rtol=0,atol=1.e-8)
        state=data["state"][:,1:,:]
        post=data["xy"]
    original=np.load(d/"neural_xy.npy",allow_pickle=False)
    logged=np.load(d/"accel.npy",allow_pickle=False)
    assert original.shape==post.shape==codes.shape+(25,2)
    assert logged.shape==codes.shape+(25,)
    actual=codes==1
    assert np.all(np.isfinite(original[actual])) and np.all(np.isfinite(post[actual]))
    assert np.isnan(original[~actual]).all() and np.isnan(post[~actual]).all()
    assert np.array_equal(state[:,:,0]>0,codes>0)
    assert np.array_equal(post[actual,:,1],original[actual,:,1])
    mode=np.load(d/"mode.npy",allow_pickle=False)
    assert mode.shape==codes.shape and np.isfinite(mode).all()
    assert np.all((mode>=0)&(mode==np.floor(mode)))
    applied=mode>0
    assert not (applied&~actual).any()
    assert np.isfinite(logged[applied]).all() and np.isnan(logged[~applied]).all()
    keep=actual&~applied
    assert np.array_equal(original[keep],post[keep])
    r["applied"]=int(applied.sum())
    r["unchanged"]=int(keep.sum())
    assert r["applied"]+r["unchanged"]==r["net"]
    assert 25*r["applied"]==r["replaced_knots"]
    r["first_correction"]=geo.first(tr["t"][::2],applied.any(axis=1))
    r["share"]=100*r['applied']/r['net'] if r['net'] else None
    r["corrected_refreshes"]=int(applied.any(axis=1).sum())
    r["before_closest"]=int(applied[tr["t"][::2]<=r["closest_s"]].sum())
    signals=verify_modes(d,state,original,actual,mode,logged,r["source"])
    r["lat_mode"]=int((mode==1).sum())
    r["low_mode"]=int((mode==2).sum())
    r["scaled"]=int((signals[:,:,-1]<1.).sum())
    r["first_low"]=geo.first(tr["t"][::2],(mode==2).any(axis=1))
    assert r["source"]!=LAT or r["low_mode"]==0
    data=[]
    for i in range(5):
        valid=codes[:,i]>0
        if not valid.any():
            continue
        supplied=actual[:,i]
        use=applied[:,i]
        x0=state[use,i,1]
        vel=state[use,i,3]
        assert np.all(np.abs(state[valid,i,1]-tr[f"a{i+1}_x"][::2][valid])<.000051)
        assert np.all(np.abs(state[valid,i,3]-tr[f"a{i+1}_vx"][::2][valid])<.000051)
        raw_all=np.diff(np.column_stack((state[supplied,i,1],original[supplied,i,:,0])),axis=1)
        out_all=np.diff(np.column_stack((state[supplied,i,1],post[supplied,i,:,0])),axis=1)
        row={"场景":r["scene"],"序号":r["run"],"实际run_id":r["actual_id"],"种子":r["seed"],"预测来源":r["source"],"周车槽":i+1,
             "有效刷新数":int(valid.sum()),"历史不足包":int((codes[:,i]==2).sum()),
             "其他回退包":int((codes[:,i]>=3).sum()),"模型包数":int(supplied.sum()),
             "修正包数":int(use.sum()),"原样保留包数":int(keep[:,i].sum()),
             "修正占模型包_pct":100*use.sum()/supplied.sum() if supplied.any() else None,
             "全部模型原始倒退区间数":int((raw_all< -1.e-6).sum()),"全部模型输出倒退区间数":int((out_all< -1.e-6).sum()),
             "末次修正_s":tr["t"][::2][use][-1] if use.any() else None,
             "纵向约束点数":25*int(use.sum()),"首次修正_s":tr["t"][::2][use][0] if use.any() else None}
        row.update({"横向运动修正包数":int((mode[:,i]==1).sum()),
                    "低速稳定修正包数":int((mode[:,i]==2).sum()),
                    "低速缩放包数":int((signals[:,i,-1]<1.).sum()),
                    "横向运动修正首末采样_s":intervals(mode[:,i]==1),
                    "低速稳定修正首末采样_s":intervals(mode[:,i]==2)})
        if use.any():
            x=post[use,i,:,0]
            raw=original[use,i,:,0]
            dx=np.diff(np.column_stack([x0,x]),axis=1)
            raw_dx=np.diff(np.column_stack([x0,raw]),axis=1)
            acc=np.empty_like(dx)
            lower=vel.min()
            for j in range(25):
                # dx = v*dt + a*dt**2/2. Only longitudinal velocity is constrained.
                acc[:,j]=2.*(dx[:,j]-vel*.2)/.04
                vel=vel+acc[:,j]*.2
                lower=min(lower,vel.min())
            assert acc.min()>=-5.-1.e-6 and acc.max()<=3.+1.e-6 and lower>=-1.e-6 and dx.min()>=-1.e-6
            err=np.max(np.abs(acc-logged[use,i]))
            assert err<1.e-6
            row.update({"所选包修正前纵向倒退区间数":int((raw_dx< -1.e-6).sum()),
                        "所选包修正后纵向倒退区间数":int((dx< -1.e-6).sum()),
                        "反算最小纵速_mps":lower,"反算最小加速度_mps2":acc.min(),"反算最大加速度_mps2":acc.max(),
                        "反算与日志最大加速度差_mps2":err,
                        "纵向平均绝对调整_m":np.mean(abs(x-raw)),"纵向最大绝对调整_m":np.max(abs(x-raw)),
                        "横向最大绝对调整_m":np.max(abs(post[use,i,:,1]-original[use,i,:,1]))})
        data.append(row)
    assert sum(t["纵向约束点数"] for t in data)==r["replaced_knots"]
    return data


def collect(src,scene,i):
    d = folder(src, scene, i)
    stamp = load(d/"verified.json")
    hashes = stamp["files"]
    for path, expected in hashes.items():
        assert sha(d/path) == expected, (d, path)
    q = load(d/"scenario.json")
    case=q["case"]
    match=re.fullmatch(rf"CH5_{re.escape(scene)}_{ARM}_run([0-9]+)",case)
    assert match,(scene,i,case)
    run_id=int(match.group(1))
    assert q["seed"] == stamp["seed"] and q["case"] == stamp["case"] == case
    assert run_id==stamp["run_id"] and q==load(HERE/"cases.json")[case]
    command=load(d/"command.json")
    assert command["seed"]==q["seed"] and command["run_id"]==run_id and command["intervention"]==src
    assert Path(command["runner"])==HERE/"runner/rp_sim_runner.exe" and command["env"]["RP_MGS_PIPE"]=="1"
    assert command["launcher"]==stamp["launcher"]==sha(HERE/"run_new.py")
    assert command["adapter"]==stamp["adapter"] and stamp["build"]==sha(HERE/"runner/build.json")
    assert q["plant"] == "carsim" and q["method"] == ARM
    assert q["prediction_mode"]==0 and not q["scheduled_oracle"] and not q["oracle_fill"]
    assert q["input_profile"]=="mgs_pipe_v1"
    assert {"scenario.json","metrics_ch5kernel_carsim.csv",f"traj/{case}.csv"} <= set(hashes)
    g = geo.inspect(d, scene, run_id, ARM)
    m, = rows(d/"metrics_ch5kernel_carsim.csv")
    r = {k:number(v) for k,v in m.items()}
    assert r["name"] == case
    r.update(g[0])
    r.update(g[5] or {})
    assert r["success"] == stamp["success"] == int(
        not (r["collision"] or r["offroad"] or r["fault_stop_frames"])
        and r["solver_attempts"] > 0 and r["solver_nonzero"]/r["solver_attempts"] < .05)
    assert r["min_gap_m"] == stamp["gap_m"]
    assert r["samples"] == stamp["control_steps"]
    assert r["run_id"]==run_id==r["run"]
    r.update(run=i,actual_id=run_id,source=src, origin=str(d.relative_to(HERE.parent)), checkpoint=stamp.get("checkpoint"),
             runner=stamp.get("runner",stamp.get("exe")), service=stamp.get("service"),
             adapter=stamp.get("adapter"),projection=stamp.get("projection"),policy=stamp.get("policy"),
             replaced_knots=stamp.get("replaced_knots"),
             trigger=r["cutin_t"] if r["cutin_t"] >= 0 else None)
    tr = geo.read_trace(d)
    status = tr["solver_status"]
    assert np.sum(status != -100) == r["solver_attempts"]
    assert np.sum((status != -100) & (status != 0)) == r["solver_nonzero"]
    r["cold"] = geo.history_hashes({k:v[tr["t"]<3.] for k,v in tr.items()})[0]
    r["first_lead"]=geo.first(tr["t"],tr["control_source"]==2)
    r["first_plan"]=geo.first(tr["t"],tr["control_source"]==3)
    r["first_error"]=geo.first(tr["t"],(status!=-100)&(status!=0))
    r["first_six"]=geo.first(tr["t"],tr["plan_status"]==6)
    r["s5"]=special(r,tr,q) if scene=="S5-mixed" else []
    r["background"]=background_rows(g[3],r)
    for z in r["s5"]:
        z["实际run_id"]=run_id
    r["p1_error"]=stamp["p1_error_m"]
    r["p2_error"]=stamp["p2_error_m"]
    assert max(stamp["p1_error_m"],stamp["p2_error_m"]) < 1e-7
    steps = rows(d/"mgs_steps.csv")
    assert len(steps) == r["samples"] and "mgs_steps.csv" in hashes
    for k,step in enumerate(steps):
        assert int(step["k"])==k and int(step["seq"])==k//2 and int(step["refresh"])==int(k%2==0)
        assert abs(float(step["t"])-tr["t"][k])<1.e-8 and abs(float(step["snapshot_t"])-.05*(k//2))<1.e-8
    e2e=np.array([float(step["e2e_ms"]) for step in steps])
    p95=lambda arr:sorted(arr)[int(np.ceil(.95*len(arr)))-1]
    assert np.isfinite(e2e).all()
    r.update(e2e_p95=p95(e2e),e2e_mean=e2e.mean(),e2e_over25=int((e2e>25).sum()),
             pipe_p95=p95([float(step["pipe_ms"]) for step in steps[::2]]))
    codes = np.array([[int(s[f"code{j}"]) for j in range(1,6)] for s in steps[::2]])
    active = np.column_stack([tr[f"a{j}_valid"][::2] != 0 for j in range(1,6)])
    assert np.array_equal(codes > 0, active) and np.all((codes>=0) & (codes<=5))
    for j,k in enumerate(("net","history","invalid","cv","other"),1):
        r[k] = int((codes==j).sum())
    assert (r["net"],r["history"],r["invalid"]) == (
        stamp["network_packets"],stamp["history_cv"],stamp["invalid_cv"])
    assert stamp["intervention"]==src and r["adapter"]==sha(PRE/"ablate.py")
    assert r["projection"]==sha(PRE/"projection.py") and r["policy"]==sha(PRE/"policy.py")
    assert {"mode.npy","signals.npy","neural_xy.npy","raw5s.npz","accel.npy","mgs_p2.csv"}<=set(hashes)
    assert load(d/"finished.json")["returncode"]==0
    r["kinetics"]=kinetics(d,r,codes,tr)
    assert stamp["modes"]==[r["unchanged"],r["lat_mode"],r["low_mode"]]
    assert len(tr["t"][::2])==stamp["n_obs"]
    r["files"]=hashes
    return q,r,g


def summary(label,src,group):
    z=initial.summary(label,initial.ADAPT,group)
    z["预测来源"]=src
    z["触发条件"]=TITLE[src]
    z["有低速分支运行数"]=sum(t["low_mode"]>0 for t in group)
    z["实际种子清单"]="、".join(str(t["seed"]) for t in group)
    return z


def id_key(r):
    return {"场景":r["scene"],"序号":r["run"],"实际run_id":r["actual_id"],"种子":r["seed"]}


def pose_table(r):
    z={**id_key(r),"预测来源":r["source"],"场景标识":r["name"],
       "采样数":r["samples"],"最近周车槽":r["closest_slot"],"最近时刻_s":r["closest_s"],
       "最近时周车长_m":r["closest_length_m"],"最近时周车宽_m":r["closest_width_m"],
       "最近时中心纵差_m":r["closest_dx_m"],"最近时中心横差_m":r["closest_dy_m"],
       "最近时自车Y_m":r["closest_ego_y_m"],"最近时自车航向_deg":r["closest_ego_yaw_deg"],
       "最近时自车速度_kmh":r["closest_ego_kmh"],"报告净距_m":r["min_gap_m"],
       "复算净距_m":r["obb_gap_m"],"净距误差_mm":r["obb_error_mm"],"首次碰撞_s":r["first_collision_s"],
       "车体碰撞":r["collision_obb"],"越界":r["offroad"],"最小道路余量_m":r["minimum_edge_m"],
       "周车对数":r["bg_pairs"],"周车最小净距_m":r["bg_min_m"],"周车首次相交_s":r["bg_first_hit_s"],
       "最近周车对A":r["bg_slot_a"],"最近周车对B":r["bg_slot_b"],"实驶路线":r["lane_route"],
       "越线时刻_s":r["lane_times_s"],"周车轨迹SHA256":r["actor_history_sha256"],"自车运动SHA256":r["motion_sha256"]}
    for j in range(1,6):
        z[f"槽{j}全程最小净距_m"]=r.get(f"slot{j}_gap_m")
    return z


def detail(r):
    return {**id_key(r),"场景标识":r["name"],"触发条件":TITLE[r["source"]],
            **{k:v for k,v in prior.detail(r).items() if k!="匀速对照包"},
            **{k:r.get(v) for k,v in EXTRA.items()},
            "服务SHA256":r["service"],"适配脚本SHA256":r["adapter"],"约束脚本SHA256":r["projection"],
            "策略脚本SHA256":r["policy"],"修正包数":r["applied"],"原样保留包数":r["unchanged"],
            "横向运动修正包数":r["lat_mode"],"低速稳定修正包数":r["low_mode"],"低速缩放包数":r["scaled"],
            "修正占模型包_pct":r["share"],"有修正的刷新数":r["corrected_refreshes"],
            "首次修正_s":r["first_correction"],"首次低速修正_s":r["first_low"],
            "截至最近点修正包数":r["before_closest"],"纵向约束点数":r["replaced_knots"],
            "首次规划制动_s":r["first_plan"],"首次前车制动_s":r["first_lead"],
            "首次规划状态6_s":r["first_six"],"首次实际求解非零_s":r["first_error"],
            "试验运行耗时_s":r["wall_s"],"几何净距复核误差_mm":r["obb_error_mm"],
            "P1最大回读误差_m":r["p1_error"],"P2最大回读误差_m":r["p2_error"]}


def differing(a,b):
    assert a.shape==b.shape
    return (a!=b)&~(np.isnan(a)&np.isnan(b))


def compare_packets(s,i,a,b):
    """Distinguish altered forecasts from changed states downstream of an earlier intervention."""
    d1,d2=[folder(arm,s,i) for arm in ARMS]
    r={}
    f1,f2=a["files"],b["files"]
    for key,file in (("原始网络文件","neural_xy.npy"),("预测压缩包","raw5s.npz"),("模式文件","mode.npy"),
                     ("加速度文件","accel.npy"),("触发信号文件","signals.npy"),("P2回读文件","mgs_p2.csv")):
        r[key+"一致"]=int(f1[file]==f2[file])
    orig1,orig2=[np.load(d/"neural_xy.npy",allow_pickle=False) for d in (d1,d2)]
    m1,m2=[np.load(d/"mode.npy",allow_pickle=False) for d in (d1,d2)]
    with np.load(d1/"raw5s.npz",allow_pickle=False) as ar1,np.load(d2/"raw5s.npz",allow_pickle=False) as ar2:
        n=min(len(ar1["times"]),len(ar2["times"]))
        t=ar1["times"][:n]
        same_length=len(ar1["times"])==len(ar2["times"])
        r["共同刷新帧数"]=n
        r["等时长"]=int(a["samples"]==b["samples"])
        assert np.array_equal(t,ar2["times"][:n]) and np.array_equal(ar1["future_s"],ar2["future_s"])
        def first_change(x):
            return geo.first(t,x.reshape(len(t),-1).any(axis=1))
        state1,state2=ar1["state"][:n],ar2["state"][:n]
        out1,out2=ar1["xy"][:n],ar2["xy"][:n]
        dx=differing(out1,out2).any(axis=(2,3))
        raw=differing(orig1[:n],orig2[:n]).any(axis=(2,3))
        obs=differing(state1,state2)
        md=m1[:n]!=m2[:n]
        r.update({"模型包数":b["net"],"低速修正包数":b["low_mode"],
                  "首次低速修正_s":b["first_low"],"模式不同包数":int(md.sum()),
                  "首次模式分歧_s":first_change(md),"观测首次分歧_s":first_change(obs),
                  "原始网络点首次分歧_s":first_change(raw),"实发坐标首次分歧_s":first_change(dx),
                  "实发坐标不同包数":int(dx.sum()),"实发5秒坐标一致":int(same_length and not dx.any()),
                  "网络原始输出一致":int(same_length and not raw.any()),"来源码一致":int(np.array_equal(ar1["code"],ar2["code"])),
                  "邻车索引一致":int(np.array_equal(ar1["ids"],ar2["ids"])),
                  "低速触发时原始网络相同包数":int(((m2[:n]==2)&~raw).sum())})
        if md.any():
            k,j=map(int,np.argwhere(md)[0])
            h=state2[k-60:k+1,j+1,3]
            assert len(h)==61
            r.update({"首次分歧槽":j+1,"首次分歧基准模式":int(m1[k,j]),"首次分歧对照模式":int(m2[k,j]),
                      "首次分歧当帧及此前观测一致":int(not obs[:k+1].any()),
                      "首次分歧对应模型包一致":int(not raw[k,j]),
                      "首次分歧周车纵速_mps":h[-1],"首次分歧3秒纵速极差_mps":np.ptp(h),
                      "首次分歧纵向预报最大改变量_m":np.max(np.abs(out1[k,j,:,0]-out2[k,j,:,0]))})
            if not obs[:k+1].any() and not raw[k,j]:
                assert m2[k,j]==2 and m1[k,j]==0 and np.ptp(h)<=.2
    r["完整预测包一致"]=int(all(r[k] for k in ("来源码一致","邻车索引一致","实发5秒坐标一致",
                                           "网络原始输出一致","模式文件一致","加速度文件一致","P2回读文件一致")))
    return r


def audit(s,i):
    x,y=(collect(src,s,i) for src in ARMS)
    q,a,g=x
    q2,b,h=y
    assert q==q2,(s,i,"scenario mismatch")
    for key in ("seed","name","actual_id","checkpoint","runner","service","policy","projection","adapter"):
        assert a[key]==b[key],(s,i,key)
    old=[load(initial.folder(initial.P2,s,j)/"scenario.json") for j in (1,2,3)]
    assert q["seed"] not in {z["seed"] for z in old},(s,i,"not a new seed")
    form=dict(old[0],prediction_mode=0,scheduled_oracle=False,input_profile="mgs_pipe_v1",oracle_fill=False)
    omit={"case","seed","actors"}
    fixed=lambda obj:{k:v for k,v in obj.items() if k not in omit}
    assert fixed(q)==fixed(form),(s,i,"P2 controller parameters")
    # geo.inspect requires the real run_id. The local ordinal is used only as a directory index.
    z={**id_key(a),**pair(x,y),**compare_packets(s,i,a,b)}
    z.update({"实际run_id":a["actual_id"],"场景标识":a["name"],"场景配置一致":1,"与旧批次同场景种子无重复":1,
              "基准首次碰撞_s":a["first_collision_s"],"对照首次碰撞_s":b["first_collision_s"],
              "基准首次规划状态6_s":a["first_six"],"对照首次规划状态6_s":b["first_six"],
              "基准自车SHA256":a["motion_sha256"],"对照自车SHA256":b["motion_sha256"],
              "基准周车SHA256":a["actor_history_sha256"],"对照周车SHA256":b["actor_history_sha256"]})
    for name,key in MEASURES.items():
        z["基准"+name]=a.get(key)
        z["对照"+name]=b.get(key)
    return [a,b],z


def diff_summary(label,ps,table):
    z=differences(label,LAT,HIST,ps,table)
    z["低速触发组数"]=sum(p["低速修正包数"]>0 for p in ps)
    z["完整预测包一致数"]=sum(p["完整预测包一致"] for p in ps)
    z["回读文件一致数"]=sum(p["P2回读文件一致"] for p in ps)
    z["最低TTC升高数"]=sum(p["最低TTC_s差"]>0 for p in ps)
    z["净距升高数"]=sum(p["最小净距_m差"]>0 for p in ps)
    z["净距无变化数"]=sum(p["最小净距_m差"]==0 for p in ps)
    for key in ("最小净距_m","最低TTC_s","TET_s","平均车速_kmh","纵向加加速度RMS_mps3"):
        z["最大绝对"+key+"差"]=max(abs(p[key+"差"]) for p in ps)
        z[key+"逐对差值样本标准差"]=stdev([float(p[key+"差"]) for p in ps]) if len(ps)>1 else None
    for key in ("最低THW_s","至250米时间_s","BR并排超越原前车净距_m"):
        z[key+"可比较数"]=sum(p[key+"差"] is not None for p in ps)
    return z


def expected_seed(scene,rid):
    # scenario_engine.cpp:38-46. CI-7 inherits a CH4 case. v2_scenarios.cpp:59-63,334,420-445.
    if scene in ("CI-7","S1-dense","S5-mixed"):
        return ((4000 if scene=="CI-7" else 5000)+10*sum(scene.encode("ascii"))+rid)%2147483647
    v=2166136261
    for c in (scene+"/"+str(rid)).encode("ascii"):
        v=((v^c)*16777619)&0xffffffff
    return v


def guard():
    build=load(HERE/"runner/build.json")
    manifest=load(HERE/"manifest.json")
    parent=load(PRE/"manifest.json")
    ids=manifest["run_ids"]
    assert ids==build["run_ids"]==[70689,54101,23332]
    runner=sha(HERE/"runner/rp_sim_runner.exe")
    assert runner==build["runner"]==manifest["runner"] and runner!=parent["runner"]
    assert manifest["arms"]==list(ARMS) and manifest["matched_original"]==len(JOBS)
    assert manifest["build"]==sha(HERE/"runner/build.json") and manifest["launcher"]==sha(HERE/"run_new.py")
    assert manifest["seed_check"]==sha(HERE/"seed_audit.json") and manifest["describe_archive"]==sha(HERE/"cases.json")
    assert manifest["adapter"]==sha(PRE/"ablate.py")
    assert all(manifest[k]==parent[k] for k in ("p2","gate","model","policy","projection","stats_sha"))
    seed_audit=load(HERE/"seed_audit.json")
    assert not seed_audit["errors"] and seed_audit["run_ids"]==ids
    for key in ("policy","projection"):
        assert sha(PRE/(key+".py"))==parent[key]
    assert sha(PRE/"ablate.py")==load(PRE/"ablation/manifest.json")["script"]
    cases={(v["scene"],v["i"]):v for v in manifest["cases"]}
    assert len(cases)==len(manifest["cases"]) and set(cases)==set(JOBS)
    seeds={q["seed"] for q in cases.values()}
    assert len(seeds)==len(JOBS) and not seeds.intersection(seed_audit["old_seeds"])
    for (scene,i),row in cases.items():
        rid=ids[i-1]
        assert row["run_id"]==rid and row["case"]==f"CH5_{scene}_{ARM}_run{rid}"
        assert row["seed"]==expected_seed(scene,rid),(scene,i,"actual seed mismatch")
    return cases,runner,parent


def background_rows(d,r):
    # geo.inspect has independently recomputed every oriented rectangle pair.
    return [{**id_key(r),"预测来源":r["source"],"周车槽A":z["slot_a"],"周车槽B":z["slot_b"],
             "周车净距_m":z["bg_min_m"],"最近时刻_s":z["closest_s"],"相交帧数":z["hit_frames"],
             "首次相交_s":z["first_hit_s"]} for z in d]


def br_row(r):
    z={**id_key(r),"预测来源":r["source"],"成功":r["success"],"最近周车槽":r["closest_slot"],
       "最近时刻_s":r["closest_s"],"全程最小净距_m":r["min_gap_m"],"最低TTC_s":r["min_ttc_s"],
       "触发时刻_s":r["trigger"],"首次低速修正_s":r["first_low"],"低速修正包数":r["low_mode"],
       "首次故障停车_s":r["first_fault_s"],"实驶路线":r["lane_route"],"越线时刻_s":r["lane_times_s"],
       "首次前车制动_s":r["first_lead"],"首次规划制动_s":r["first_plan"],
       "原前车制动时刻_s":r["scripted_brake_s"],"原前车最近时刻_s":r["lead_gap_s"],
       "左侧车最近时刻_s":r["left_gap_s"],"原前车完整超越_s":r["lead_pass_complete_s"],
       "与原前车并排起点_s":r["lead_parallel_start_s"],"原前车前向TET2_s":r["lead_front_tet_2_s"]}
    z.update({k:r.get(v) for k,v in MEASURES.items() if k.startswith("BR")})
    return z


def report(records,ps,table,diff,missing):
    n=len(ps)
    def fmt(v,d=3):
        return "—" if v is None else f"{v:.{d}f}"
    def show(s,key,d=3):
        return " / ".join(fmt(table[s,arm][key],d) for arm in ARMS)
    z=diff["全部"]
    low=[p for p in ps if p["低速修正包数"]]
    changed=[p for p in ps if not p["自车运动一致"]]
    lines=["# 新种子联合闭环的低速分支配对试验",""]
    if missing:
        lines+= [f"**阶段结果**　完整配对 {n}/{len(JOBS)} 组。尚未齐全的场景及本批序号为 "
                 +"、".join(f"{s} 第{i}组" for s,i in missing)+"。",""]
    lines += [f"仅横向运动触发成功 **{table['全部',LAT]['成功数']}/{n}**，"
              f"增加 3 秒低速稳定分支后成功 **{table['全部',HIST]['成功数']}/{n}**。"
              f"后者恢复成功 {z['恢复成功数']} 次，新增失败 {z['新增失败数']} 次。"
              f"低速修正在 {len(low)} 组触发，两方案自车运动与控制记录有差异的共 {len(changed)} 组。","",
              "各单元格的顺序为 **仅横向运动触发 / 横向运动或低速稳定 3 秒触发**。两方案均用六维 MGS，"
              "都只调整触发条件满足时的纵向预测坐标。差值均为后者减前者。净距和 TTC 先逐次取最小值，"
              "再按运行等权平均，失败试验全部保留。","",
              "| 场景 | 每方案组数 | 成功数 | 净距 m | 最低 TTC s | TET s | 均速 km/h | 触发低速分支组数 |",
              "|---|---:|---|---|---|---|---|---:|"]
    for s,_ in prior.GROUPS:
        if s in diff:
            lines.append(f"| {s} | {diff[s]['配对数']} | {show(s,'成功数',0)} | {show(s,'最小净距_m',5)} | "
                         f"{show(s,'最低TTC_s')} | {show(s,'TET_s')} | {show(s,'平均车速_kmh',2)} | "
                         f"{diff[s]['低速触发组数']} |")
    lines+=["","## 分支生效与运动变化","",
            f"两方案的实际 5 秒预测坐标有 {sum(p['实发5秒坐标一致'] for p in ps)}/{n} 组逐点一致，"
            f"C++ 回读表有 {z['回读文件一致数']}/{n} 组字节一致，"
            f"自车运动及控制哈希有 {z['自车运动一致数']}/{n} 组相同。"
            f"使用低速分支的 {len(low)} 组中，{sum(p['自车运动一致'] for p in low)} 组自车运动及控制仍相同。"]
    explain=[p for p in ps if p["低速修正包数"] or not p["完整预测包一致"] or not p["自车运动一致"]]
    if explain:
        lines+=["","下表列出出现低速修正或预测、运动变化的配对。首次分歧时刻由同步日志确定。"
                "两条闭环一旦产生不同观测，后续预测差异也可能来自输入变化。","",
                "| 场景 | 实际种子 | 低速修正包 | 首次模式分歧 s | 首次观测分歧 s | 成功 | 净距差 m | TTC 差 s | 均速差 km/h |",
                "|---|---:|---:|---:|---:|---|---:|---:|---:|"]
        for p in explain:
            lines.append(f"| {p['场景']} | {p['种子']} | {p['低速修正包数']} | {fmt(p['首次模式分歧_s'])} | "
                         f"{fmt(p['观测首次分歧_s'])} | {p['基准成功']} / {p['对照成功']} | "
                         f"{p['最小净距_m差']:+.5f} | {p['最低TTC_s差']:+.3f} | {p['平均车速_kmh差']:+.2f} |")
    if "BR-02" in diff:
        lines+=["",f"**BR-02**　前 8 s 与原前车的最小净距均值为 {show('BR-02','BR前8秒原前车净距_m')} m，"
                f"左邻车全程净距均值为 {show('BR-02','BR左邻最小净距_m')} m，"
                f"完整超越次数为 {show('BR-02','BR超越原前车组数',0)}，故障停车次数为 {show('BR-02','故障停车数',0)}。"
                "最近车辆可能变化，前车跟驰和后续超车分别核对。"]
    if "CI-7" in diff:
        lines+=["",f"**CI-7**　最差净距 {show('CI-7','最差净距_m',5)} m，"
                f"碰撞 {show('CI-7','车体碰撞数',0)} 次。两方案均为联合控制。"]
    if "常规六场景" in diff:
        q=diff["常规六场景"]
        lines+=["",f"**常规六场景**　在 {q['配对数']} 组配对中，净距下降 {q['净距下降数']} 组，"
                f"最低 TTC 下降 {q['最低TTC下降数']} 组，路线变化 {q['路线变化数']} 组，"
                f"横向轨迹 RMS 差最大值 {q['最大横向RMS差_m']:.4f} m。"
                "历史 T0-2 与 G5-2 容差仅用于两方案间的敏感性复核。"]
    bad=[r for r in records if not r["success"]]
    if bad:
        lines+=["","## 未通过试验","","| 场景 | 种子 | 方案 | 首碰 s | 首次故障停车 s | 越界 | 非零求解帧 / 尝试帧 |",
                "|---|---:|---|---:|---:|---:|---:|"]
        for r in bad:
            lines.append(f"| {r['scene']} | {r['seed']} | {TITLE[r['source']]} | {fmt(r['first_collision_s'])} | "
                         f"{fmt(r['first_fault_s'])} | {r['offroad']} | {r['solver_nonzero']} / {r['solver_attempts']} |")
    kin=[row for r in records for row in r["kinetics"] if row["修正包数"]]
    lines+=["","## 比较与复核口径","",
            "场景目录中的序号 1、2、3 分别对应 70689、54101、23332。场景运行编号与规划器实际随机种子分别保存。"
            "实际种子根据场景生成函数独立复算，与旧批次同场景的三个种子无重复。"
            "两方案使用同一隔离运行程序、模型权重、控制参数、周车脚本与初态。","",
            f"周车 25 ms 轨迹逐帧一致 {z['周车一致数']}/{n} 组，"
            f"前 3 秒自车运动与控制一致 {sum(p['前3秒自车运动一致'] for p in ps)}/{n} 组。"
            f"按保存轨迹复算有向矩形净距，与程序记录的最大绝对误差为 {max(r['obb_error_mm'] for r in records):.4f} mm。"
            "相同的运动轨迹不视作独立泛化样本。","",
            "低速分支在原低速稳定与预测异常条件之外，要求最近 3 秒 61 个观测点的纵速极差不超过 0.20 m/s。"
            f"本批两方案低速修正包总数为 {show('全部','低速稳定修正包数',0)}。"
            "全部包复算触发信号和决策，未修正包的输出与网络原始点相同，所有包横向坐标保持原值。"]
    if kin:
        lines+=["",f"修正包在 0.2 s 节点上由纵向位移、当前速度反算加速度，最小和最大值为 "
                f"{min(r['反算最小加速度_mps2'] for r in kin):.4f}、{max(r['反算最大加速度_mps2'] for r in kin):.4f} m/s²。"
                f"与记录加速度的最大偏差为 {max(r['反算与日志最大加速度差_mps2'] for r in kin):.2e} m/s²。"]
    lines+=["","缺值或零分母的百分比留空。指标差按有效配对取均值，百分比按两组均值的比值计算。"
            "最低 TTC 上限 10 s，TET 为低于 2 s 的累计时间。控制器与端到端时延分别统计，分位数逐次计算后取均值。"
            "完整预测包一致要求网络原始点、5 秒发出坐标、来源码、邻车索引、模式、加速度记录及 P2 回读均一致。","",
            "[平均指标](配对平均指标.csv) · [逐次指标](配对逐次指标.csv) · [逐种子差值](配对逐种子差值.csv) · "
            "[平均差值](配对平均差值.csv) · [几何复核](配对几何复核.csv) · [策略复核](配对策略复核.csv)",""]
    return "\n".join(lines)


def main(partial=False,check=False):
    assert __debug__
    ready=[(s,i) for s,i in JOBS if all((folder(k,s,i)/"verified.json").is_file() for k in ARMS)]
    missing=[j for j in JOBS if j not in ready]
    if not partial and missing:
        raise RuntimeError(("Missing verified run pairs",missing))
    if not ready:
        print("No complete pairs yet. Nothing written.")
        return
    cases,runner,parent=guard()
    records,ps,table,diff=[],[],{},{}
    for s,i in ready:
        rs,p=audit(s,i)
        expected=cases[s,i]
        for r in rs:
            assert (r["name"],r["actual_id"],r["seed"])==(expected["case"],expected["run_id"],expected["seed"])
            assert (r["runner"],r["checkpoint"],r["service"])==(runner,parent["model"],parent["runtime"])
        records.extend(rs)
        ps.append(p)
    for label,scenes in prior.GROUPS:
        pairs=[p for p in ps if p["场景"] in scenes]
        if not pairs:
            continue
        for k in ARMS:
            group=[r for r in records if r["source"]==k and r["scene"] in scenes]
            assert len(group)==len(pairs) and len({(r["scene"],r["seed"]) for r in group})==len(group)
            table[label,k]=summary(label,k,group)
        diff[label]=diff_summary(label,pairs,table)
        print(label,len(pairs),"success",[table[label,k]["成功数"] for k in ARMS],
              "gap",[round(table[label,k]["最小净距_m"],6) for k in ARMS],
              "low-speed runs",diff[label]["低速触发组数"],"same motion",diff[label]["自车运动一致数"])
    assert len(records)==2*len(ready)==2*len(ps)
    outputs={"平均指标":list(table.values()),"平均差值":list(diff.values()),"逐次指标":[detail(r) for r in records],
             "逐种子差值":ps,"几何复核":[pose_table(r) for r in records],
             "策略复核":[q for r in records for q in r["kinetics"]],
             "BR分相复核":[br_row(r) for r in records if r["scene"]=="BR-02"],
             "S5逐车复核":[q for r in records for q in r["s5"]],
             "周车相交复核":[q for r in records for q in r["background"]]}
    md=report(records,ps,table,diff,missing)
    if not check:
        for name,data in outputs.items():
            write("配对"+name+".csv",data or [{"场景":"暂无适用场景"}])
        (HERE/"配对说明.md").write_text(md,encoding="utf8")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--partial",action="store_true",help="Use only available complete pairs")
    parser.add_argument("--check",action="store_true",help="Verify without writing results")
    main(**vars(parser.parse_args()))


