"""Five-source comparison after the BR-02 low-speed diagnostic.
Run python -B -X utf8 compare_3s.py [--partial] [--check]. No simulation.
Numeric and geometric conventions are shared with compare_adaptive.py.
"""
import argparse
import csv
from itertools import combinations
import sys
sys.dont_write_bytecode=True
import compare_adaptive as initial
from compare_adaptive import (P2,MGS,FULL,ARM,HERE,EXTRA,JOBS,prior,geo,load,number,ratio,rows,sha,
                              differences,pair,special,intervals,retention)
import numpy as np

ADAPT="自适应初版"
HIST="低速3秒复验"
NAMES=(P2,MGS,FULL,ADAPT,HIST)
PAIRS=tuple(combinations(NAMES,2))
ABL=HERE/"ablation"
CONF=HERE/"confirm_3s"


def folder(src,s,i):
    if src==HIST:
        return ABL/"history_3s"/str(i) if s=="BR-02" else CONF/"runs"/s/str(i)/ARM
    return initial.folder(initial.ADAPT if src==ADAPT else src,s,i)


def write(name, data):
    assert name.startswith("复验") and data
    with (HERE/name).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for row in data for k in row)))
        w.writeheader()
        w.writerows(data)


def verify_modes(d,state,original,actual,mode,logged):
    """Use only current/past observations, prior mode and this packet's raw forecast."""
    manifest=load(HERE/"manifest.json")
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
    expected[(expected==2)&(span3>c["span_mps"])]=0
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
    signals=verify_modes(d,state,original,actual,mode,logged)
    r["lat_mode"]=int((mode==1).sum())
    r["low_mode"]=int((mode==2).sum())
    r["scaled"]=int((signals[:,:,-1]<1.).sum())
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
        row={"场景":r["scene"],"序号":r["run"],"种子":r["seed"],"预测来源":r["source"],"周车槽":i+1,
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


def collect(src, scene, i):
    if src!=HIST:
        q,r,g=initial.collect(initial.ADAPT if src==ADAPT else src,scene,i)
        r["source"]=src
        for row in [*r.get("kinetics",[]),*r["s5"]]:
            row["预测来源"]=src
        return q,r,g
    d = folder(src, scene, i)
    stamp = load(d/"verified.json")
    hashes = stamp["files"]
    for path, expected in hashes.items():
        assert sha(d/path) == expected, (d, path)
    q = load(d/"scenario.json")
    case = f"CH5_{scene}_{ARM}_run{i}"
    assert q["seed"] == stamp["seed"] and q["case"] == stamp["case"] == case
    assert q["plant"] == "carsim" and q["method"] == ARM
    assert {"scenario.json","metrics_ch5kernel_carsim.csv",f"traj/{case}.csv"} <= set(hashes)
    g = geo.inspect(d, scene, i, ARM)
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
    r.update(source=src, origin=str(d.relative_to(HERE.parent)), checkpoint=stamp.get("checkpoint"),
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
    assert stamp["intervention"]=="history_3s" and r["adapter"]==sha(HERE/"ablate.py")
    assert r["projection"]==sha(HERE/"projection.py") and r["policy"]==sha(HERE/"policy.py")
    assert {"mode.npy","signals.npy","neural_xy.npy","raw5s.npz","accel.npy","mgs_p2.csv"}<=set(hashes)
    if scene!="BR-02":
        assert stamp["confirm"]==sha(HERE/"confirm.py")
    assert load(d/"finished.json")["returncode"]==0
    r["kinetics"]=kinetics(d,r,codes,tr)
    assert stamp["modes"]==[r["unchanged"],r["lat_mode"],r["low_mode"]]
    return q,r,g


def summary(label,src,group):
    stats=initial.summary(label,initial.ADAPT if src in (ADAPT,HIST) else src,group)
    stats["预测来源"]=src
    return stats


def guard(ready):
    launch=load(HERE/"manifest.json")
    assert launch["launcher"]==sha(HERE/"run_adaptive.py")
    assert launch["policy"]==sha(HERE/"policy.py") and launch["projection"]==sha(HERE/"projection.py")
    aux=load(ABL/"manifest.json")
    assert aux["script"]==sha(HERE/"ablate.py") and aux["parent"]==sha(HERE/"manifest.json")
    assert "history_3s" in aux["arms"] and aux["scene"]=="BR-02"
    if any(s!="BR-02" for s,_ in ready):
        confirm=load(CONF/"manifest.json")
        assert confirm["rule"]=="history_3s" and confirm["parent"]==sha(ABL/"manifest.json")
        assert confirm["script"]==sha(HERE/"confirm.py")
        ids={r["case"]:(r["seed"],r["folder"]) for r in confirm["cases"]}
        assert len(ids)==len(JOBS)
        for s,i in ready:
            d=folder(HIST,s,i)
            stamp=load(d/"verified.json")
            assert ids[stamp["case"]]==(stamp["seed"],d.relative_to(HERE).as_posix())


def differ(x,y):
    """NaNs outside active slots denote absent samples. Compare all other values exactly."""
    assert x.shape==y.shape
    return (x!=y)&~(np.isnan(x)&np.isnan(y))


def first(mask):
    idx=np.flatnonzero(np.asarray(mask).reshape(len(mask),-1).any(axis=1))
    return int(idx[0])/20 if len(idx) else None


def compare_packets(s,i,cases):
    old,new=(cases[k][1] for k in (ADAPT,HIST))
    a,b=(folder(k,s,i) for k in (ADAPT,HIST))
    ha,hb=(load(d/"verified.json")["files"] for d in (a,b))
    info={"场景":s,"序号":i,"种子":new["seed"],"批次":"BR-02补跑" if s=="BR-02" else "独立复验",
          "五源周车一致":int(len({c[1]["actor_history_sha256"] for c in cases.values()})==1),
          "外接四源前3秒自车运动一致":int(len({cases[k][1]["cold"] for k in NAMES[1:]})==1),
          "自车运动一致":int(old["motion_sha256"]==new["motion_sha256"]),
          "周车运动一致":int(old["actor_history_sha256"]==new["actor_history_sha256"]),
          "复验与原六维自车运动一致":int(cases[MGS][1]["motion_sha256"]==new["motion_sha256"]),
          "复验与全时段自车运动一致":int(cases[FULL][1]["motion_sha256"]==new["motion_sha256"])}
    for key,v in retention(cases[P2][1]["min_gap_m"],cases[FULL][1]["min_gap_m"],new["min_gap_m"]).items():
        info[key.replace("自适应","复验")]=v
    for kind in NAMES:
        r=cases[kind][1]
        info.update({kind+"成功":r["success"],kind+"净距_m":r["min_gap_m"],kind+"最低TTC_s":r["min_ttc_s"],
                     kind+"均速_kmh":r["v_mean_kmh"],kind+"首次故障停车_s":r["first_fault_s"]})
    for prefix,row in (("初版",old),("复验",new)):
        info.update({prefix+"自车运动SHA256":row["motion_sha256"],prefix+"周车运动SHA256":row["actor_history_sha256"],
                     prefix+"横向运动修正包":row["lat_mode"],prefix+"低速修正包":row["low_mode"],
                     prefix+"原样保留包":row["unchanged"]})
    for key,file in (("原始网络文件","neural_xy.npy"),("预测压缩包","raw5s.npz"),
                     ("修正模式文件","mode.npy"),("加速度文件","accel.npy"),("触发信号文件","signals.npy"),
                     ("P2回读文件","mgs_p2.csv")):
        info[key+"一致"]=int(ha[file]==hb[file])
        if file in ("neural_xy.npy","raw5s.npz","mgs_p2.csv"):
            info["初版"+key+"SHA256"]=ha[file]
            info["复验"+key+"SHA256"]=hb[file]
    with np.load(a/"raw5s.npz",allow_pickle=False) as x, np.load(b/"raw5s.npz",allow_pickle=False) as y:
        assert set(x.files)==set(y.files)=={"times","state","code","xy","future_s","ids"}
        for key,label in (("times","刷新时刻"),("state","观测"),("code","来源码"),("future_s","预测时域"),
                          ("ids","邻车索引"),("xy","实发5秒坐标")):
            diff=differ(x[key],y[key])
            info[label+"一致"]=int(not diff.any())
            if key in ("state","xy","ids"):
                info[label+"首次分歧_s"]=first(diff)
        obs=y["state"][:,1:]
        xy_diff=differ(x["xy"],y["xy"]).any(axis=(2,3))
        info["实发坐标不同包数"]=int(xy_diff.sum())
        info["实发坐标最大绝对差_m"]=np.nanmax(np.abs(x["xy"]-y["xy"]))
        info["双方有效模型包数"]=int(((x["code"]==1)&(y["code"]==1)).sum())
    for key,file in (("原始网络点","neural_xy"),("模式","mode"),("加速度","accel"),("触发信号","signals")):
        x,y=(np.load(d/(file+".npy"),allow_pickle=False) for d in (a,b))
        diff=differ(x,y)
        info[key+"一致"]=int(not diff.any())
        info[key+"首次分歧_s"]=first(diff)
        if file=="mode":
            info["模式不同包数"]=int(diff.sum())
            if diff.any():
                k,j=map(int,np.argwhere(diff)[0])
                assert k>=60
                hist=obs[k-60:k+1,j,3]
                info.update({"模式首分歧槽":j+1,"初版首分歧模式":x[k,j],"复验首分歧模式":y[k,j],
                             "复验首分歧0.6秒纵速极差_mps":np.ptp(hist[-13:]),
                             "复验首分歧3秒纵速极差_mps":np.ptp(hist)})
    timing={"wall_s","ctrl_over_25ms_frames","ctrl_over_period_frames"}
    stats=[rows(d/"metrics_ch5kernel_carsim.csv")[0] for d in (a,b)]
    nonclock={k for k in stats[0] if "_ms_" not in k and k not in timing}
    unequal=sorted(k for k in nonclock if stats[0][k]!=stats[1][k])
    info["非耗时指标一致"]=int(not unequal)
    info["变化的非耗时指标"]="、".join(unequal)
    info["全部预测包一致"]=int(all(info[k+"一致"] for k in
        ("原始网络点","刷新时刻","来源码","预测时域","实发5秒坐标","邻车索引","模式","加速度","P2回读文件")))
    info["自车与预测均一致"]=int(info["自车运动一致"] and info["全部预测包一致"])
    return info


def audit(s,i):
    cases={k:collect(k,s,i) for k in NAMES}
    expected=dict(cases[P2][0],scheduled_oracle=False,prediction_mode=0,input_profile="mgs_pipe_v1",oracle_fill=False)
    assert all(cases[k][0]==expected for k in NAMES[1:]),(s,i)
    for key,sources in (("seed",NAMES),("checkpoint",NAMES[1:]),("runner",NAMES[1:]),("service",NAMES[1:]),
                        ("projection",NAMES[2:]),("policy",NAMES[3:])):
        assert len({cases[k][1][key] for k in sources})==1,(s,i,key)
    return [v[1] for v in cases.values()],[pair(cases[x],cases[y]) for x,y in PAIRS],compare_packets(s,i,cases)


def report(records,pairs,table,diff,missing,matches):
    def fmt(n,k=3):
        return f"{n:.{k}f}" if n is not None else "—"
    def show(s,key,k=3):
        return " / ".join(fmt(table[s,x][key],k) for x in NAMES)
    n=len(matches)
    now=table["全部",HIST]
    old=table["全部",ADAPT]
    change=diff["全部",ADAPT,HIST]
    lines=["# 低速稳定性检查延长至 3 秒的联合闭环复验",""]
    if missing:
        lines+=[f"**阶段结果**　完成 {n}/{len(JOBS)} 组配对。未完成 "
                +"、".join(f"{s} 第{i}组" for s,i in missing)+"。",""]
    lines+=[f"复验版成功 **{now['成功数']}/{n}**，车体碰撞 {now['车体碰撞数']} 次，故障停车 {now['故障停车数']} 次。"
            f"自适应初版成功 {old['成功数']}/{n}。复验版恢复成功 {change['恢复成功数']} 次，新增失败 {change['新增失败数']} 次。","",
            "在原低速稳定条件基础上，复验版还要求最近 3 秒 61 个观测点的周车纵向速度极差不超过 0.20 m/s。"
            "原横向运动分支优先，判断逻辑不变。网络输入历史、5 秒输出和 50 ms 接口不变。"
            "BR-02 采用补充试验的 3 组结果，其他场景采用独立复验运行。该规则在观察 BR-02 初版结果后选择，属于同一场景集合内复验。","",
            "各单元格按 **冻结 P2 / 六维 MGS / 全时段修正 / 自适应初版 / 低速 3 秒复验** 排列，"
            "均为第五章联合控制，失败试验保留。净距和 TTC 为逐次最小值的等权均值。","",
            "| 场景 | 各源组数 | 成功数 | 净距 m | 最低 TTC s | TET s | 均速 km/h |",
            "|---|---:|---|---|---|---|---|"]
    for s,_ in prior.GROUPS:
        if (s,HIST) in table:
            lines.append(f"| {s} | {table[s,HIST]['试验数']} | {show(s,'成功数',0)} | {show(s,'最小净距_m')} | "
                         f"{show(s,'最低TTC_s')} | {show(s,'TET_s')} | {show(s,'平均车速_kmh',2)} |")
    extra=[r for r in matches if r["场景"]!="BR-02"]
    if extra:
        lines+=["","## 其余九场景与初版的一致性","",
                "| 核查项 | 完全一致的组数 | 不同的场景与种子 |","|---|---:|---|"]
        for key in ("自车运动一致","周车运动一致","原始网络点一致","实发5秒坐标一致","修正模式文件一致",
                    "加速度文件一致","P2回读文件一致","全部预测包一致","自车与预测均一致","非耗时指标一致"):
            changes=[f"{r['场景']} {r['种子']}" for r in extra if not r[key]]
            lines.append(f"| {key} | {len(extra)-len(changes)}/{len(extra)} | {'、'.join(changes) or '—'} |")
        lines+=["","自车运动哈希按保存精度覆盖 25 ms 位置、速度、姿态、转角、轮端扭矩和控制来源。"
                "预测包逐点核对网络原始输出、刷新时刻、来源码、预测时域、5 秒发出坐标、邻车索引、修正模式、加速度，"
                "并比较 C++ 回读表的完整 SHA-256。缺席槽的 NaN 视为缺失。耗时字段与超周期帧数另行保留。"]
    br=[r for r in matches if r["场景"]=="BR-02"]
    if br:
        lines+=["","## BR-02 低速分支","",
                "| 种子 | 初版 → 复验成功 | 低速修正包数 | 首次模式分歧 s | 周车槽 | 0.6 s / 3 s 纵速极差 m/s | 与原六维自车运动一致 |",
                "|---|---|---|---:|---:|---|---|"]
        for r in br:
            lines.append(f"| {r['种子']} | {r[ADAPT+'成功']} → {r[HIST+'成功']} | {r['初版低速修正包']} → {r['复验低速修正包']} | "
                         f"{fmt(r['模式首次分歧_s'])} | {r.get('模式首分歧槽','—')} | "
                         f"{fmt(r.get('复验首分歧0.6秒纵速极差_mps'))} / {fmt(r.get('复验首分歧3秒纵速极差_mps'))} | "
                         f"{'是' if r['复验与原六维自车运动一致'] else '否'} |")
        lines+=["",f"与原前车前 8 s 最小净距均值为 {show('BR-02','BR前8秒原前车净距_m')} m，"
                f"完整超越次数为 {show('BR-02','BR超越原前车组数',0)}，故障停车次数为 {show('BR-02','故障停车数',0)}。"]
    if ("CI-7",HIST) in table:
        k=retention(*(table["CI-7",s]["最小净距_m"] for s in (P2,FULL,HIST)))
        lines+=["",f"**CI-7**　复验相对冻结 P2 联合平均净距变化 {k['自适应相对冻结P2变化_pct']:+.2f}%，"
                f"保留全时段修正绝对净距的 {fmt(k['全时段净距保持率_pct'],2)}%，"
                f"保留全时段相对 P2 正增益的 {fmt(k['全时段相对P2增益保留_pct'],2)}%。"
                "本表未使用第三章单独作分母。"]
    if ("常规六场景",HIST) in table:
        lines+=["","## 常规六场景","",
                "| 场景 | 成功 | 对初版运动一致 | 对 P2 净距下降 | 对 P2 最低 TTC 下降 | T0-2 参考通过 | G5-2 参考通过 |",
                "|---|---:|---:|---:|---:|---:|---:|"]
        for s in (*geo.REGULAR,"常规六场景"):
            z=diff.get((s,P2,HIST))
            if z:
                k=z["配对数"]
                lines.append(f"| {s} | {table[s,HIST]['成功数']}/{k} | {diff[s,ADAPT,HIST]['自车运动一致数']}/{k} | "
                             f"{z['净距下降数']}/{k} | {z['最低TTC下降数']}/{k} | {z['T0-2参考通过数']}/{k} | {z['G5-2参考通过数']}/{k} |")
        lines+=["","两组历史容差仅供与冻结 P2 联合的轨迹变化复核，逐种子未满足项详见配对差异表。"]
    lines+=["",f"五源周车轨迹逐帧一致 {sum(r['五源周车一致'] for r in matches)}/{n} 组。"
            "配对差值为对照减基准，组百分比采用均值之比，基准为零时留空。时延分位数先逐次计算再取均值。","",
            "[联合指标](复验联合指标.csv) · [逐次明细](复验逐次明细.csv) · [配对差异](复验配对差异.csv) · "
            "[分组差异](复验差异汇总.csv) · [初版逐组一致性](复验初版逐组一致性.csv) · "
            "[低速分支](复验低速分支.csv) · [常规复核](复验常规退化核验.csv) · [S5 逐车表](复验S5逐车复核.csv)",""]
    return "\n".join(lines)


def main(partial=False, check=False):
    assert __debug__
    ready = [(s,i) for s,i in JOBS if (folder(HIST,s,i)/"verified.json").is_file()]
    missing = [x for x in JOBS if x not in ready]
    if missing and not partial:
        raise RuntimeError(("Missing verified 3 s cases",missing))
    if not ready:
        print("No verified 3 s cases. No files written.")
        return
    guard(ready)
    records,pairs,table,diff,matches = [],[],{},{},[]
    for s,i in ready:
        rs,ps,match = audit(s,i)
        matches.append(match)
        records.extend(rs)
        pairs.extend(ps)
    for label,scenes in prior.GROUPS:
        subset = [r for r in records if r["scene"] in scenes]
        if not subset:
            continue
        for src in NAMES:
            group = [r for r in subset if r["source"]==src]
            table[label,src] = summary(label,src,group)
        for src in NAMES:
            z=table[label,src]
            for ref in NAMES[:-1]:
                z["相对"+ref+"净距变化_pct"]=ratio(z["最小净距_m"],table[label,ref]["最小净距_m"])
        for x,y in PAIRS:
            ps = [p for p in pairs if p["场景"] in scenes and p["基准"]==x and p["对照"]==y]
            assert len(ps) == table[label,x]["试验数"] == table[label,y]["试验数"]
            diff[label,x,y] = differences(label,x,y,ps,table)
        print(label, len(ps), "success", [table[label,s]["成功数"] for s in NAMES],
              "gap", [round(table[label,s]["最小净距_m"],5) for s in NAMES])
    md = report(records,pairs,table,diff,missing,matches)
    details = [{**{k:v for k,v in prior.detail(r).items() if k!="匀速对照包"}, **{k:r.get(v) for k,v in EXTRA.items()},
                "服务SHA256":r["service"], "适配脚本SHA256":r["adapter"], "约束脚本SHA256":r["projection"],
                "策略脚本SHA256":r["policy"],"修正包数":r.get("applied"),"原样保留包数":r.get("unchanged"),
                "横向运动修正包数":r.get("lat_mode"),"低速稳定修正包数":r.get("low_mode"),"低速缩放包数":r.get("scaled"),
                "修正占模型包_pct":r.get("share"),"有修正的刷新数":r.get("corrected_refreshes"),
                "首次修正_s":r.get("first_correction"),"截至最近点修正包数":r.get("before_closest"),
                "纵向约束点数":r["replaced_knots"],"首次规划制动_s":r["first_plan"],"首次前车制动_s":r["first_lead"],
                "首次规划状态6_s":r["first_six"],"首次实际求解非零_s":r["first_error"],
                "试验运行耗时_s":r["wall_s"],
                "几何净距复核误差_mm":r["obb_error_mm"]} for r in records]
    regular = [z for (label,x,y),z in diff.items() if label in (*geo.REGULAR,"常规六场景")]
    assert len(records)==len(NAMES)*len(ready) and len(pairs)==len(PAIRS)*len(ready)
    print(len(ready),"verified matches;",len(records),"runs;",sum(1-r["success"] for r in records),"failures retained")
    if not check:
        write("复验联合指标.csv",list(table.values()))
        write("复验初版逐组一致性.csv",matches)
        write("复验逐次明细.csv",details)
        write("复验配对差异.csv",pairs)
        write("复验差异汇总.csv",list(diff.values()))
        write("复验常规退化核验.csv",regular or [{"场景":"暂无已核验的常规场景"}])
        write("复验低速分支.csv",[q for r in records if r["source"] in (ADAPT,HIST) for q in r["kinetics"]])
        write("复验S5逐车复核.csv",[q for r in records for q in r["s5"]] or [{"场景":"暂无已核验的S5场景"}])
        (HERE/"复验说明.md").write_text(md,encoding="utf-8")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--partial",action="store_true",help="Use available verified matches")
    parser.add_argument("--check",action="store_true",help="Run checks without writing files")
    main(**vars(parser.parse_args()))
