"""Matched joint_k2 CarSim comparisons. Run python -B -X utf8 compare_adaptive.py [--partial] [--check].

The parent batch handles model and service provenance. Offline checks here cover
frozen run hashes, pairings, geometry, per-vehicle coverage, actual packet timing
and accelerations independently recovered from the corrected 5 s displacements.
"""
import argparse
import csv
from itertools import combinations
from pathlib import Path
from statistics import mean
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
MGS_DIR = HERE.parent / "mgs_hd_causal_v1_s42"
sys.path.insert(0, str(MGS_DIR))
import compare_sources as prior
from compare_loops import ARM, BASE, geo, load, number, ratio, rows, sha
import numpy as np

P2, MGS, FULL, ADAPT = NAMES = ("冻结P2", "六维MGS", "全时段修正", "自适应修正")
ROOTS = {P2: BASE, MGS: MGS_DIR, FULL: HERE.parent / "mgs_project_s42", ADAPT: HERE}
PAIRS = tuple(combinations(NAMES, 2))
EXTRA = {"至250米时间_s":"t_goal_s", "峰值归一化风险":"rnorm_max", "累计风险":"risk_exposure",
         "求解非零比例":"infeasible_ratio", "求解次数":"solver_attempts",
         "前车制动帧数":"lead_brake_frames", "规划制动帧数":"plan_brake_frames",
         "故障停车帧数":"fault_stop_frames","保持停车帧数":"holding_frames",
         "限速接管帧数":"lead_speed_cap_frames","制动释放帧数":"brake_release_frames",
         "规划风险积分":"plan_risk_exposure","规划平均风险":"plan_risk_mean",
         "规划耗时均值_ms":"plan_ms_mean","规划最大耗时_ms":"plan_ms_max","预测内部耗时均值_ms":"pred_ms_mean",
         "MPC耗时均值_ms":"mpc_ms_mean","MPC最大耗时_ms":"mpc_ms_max","MPC耗时P95_ms":"mpc_ms_p95",
         "SQP迭代均值":"sqp_mean","控制均值_ms":"ctrl_ms_mean","控制最大_ms":"ctrl_ms_max",
         "控制超25ms帧数":"ctrl_over_25ms_frames","控制超周期帧数":"ctrl_over_period_frames",
         "外接端到端P95_ms":"e2e_p95","外接端到端均值_ms":"e2e_mean",
         "外接端到端超25ms帧数":"e2e_over25","外接刷新往返P95_ms":"pipe_p95",
         "BR原前车前向净距_m":"lead_front_gap_m",
         "BR原前车前向最低TTC_s":"lead_front_ttc_s", "BR原前车前向TET2.5_s":"lead_front_tet_2p5_s"}
MEASURES = dict(prior.MEANS, **EXTRA)
JOBS = [(scene,i) for scene in geo.SCENES for i in range(1,4)]


def write(name, data):
    assert name.startswith("四源") and data
    with (HERE/name).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for row in data for k in row)))
        w.writeheader()
        w.writerows(data)


def folder(src, scene, i):
    return ROOTS[src]/"runs"/scene/str(i)/ARM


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


def intervals(mask):
    idx=np.flatnonzero(mask)
    if not len(idx):
        return ""
    parts=np.split(idx,np.flatnonzero(np.diff(idx)>1)+1)
    return "；".join(f"{s[0]/20:.2f}–{s[-1]/20:.2f}" for s in parts)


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
    adaptive=r["source"]==ADAPT
    mode=np.load(d/"mode.npy",allow_pickle=False) if adaptive else actual.astype(np.int8)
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
    if adaptive:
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
        if adaptive:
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


def special(r,tr,q):
    ego=geo.Vehicle(tr,"ego_",*geo.EGO)
    rows=[]
    for a in q["actors"]:
        if not a["active"]:
            continue
        i=a["slot"]
        vehicle=geo.Vehicle(tr,f"a{i}_",a["length"],a["width"])
        gaps=ego.gap(vehicle)
        idx=int(gaps.argmin())
        assert abs(gaps[idx]-r[f"slot{i}_gap_m"])<1.e-9
        rows.append({"场景":r["scene"],"序号":r["run"],"种子":r["seed"],"预测来源":r["source"],
                     "周车槽":i,"角色":{1:"原前车",2:"左侧切入车",3:"右侧车"}[i],
                     "实际触发_s":r["trigger"],"成功":r["success"],"车体碰撞":r["collision_obb"],
                     "全局最近周车":int(i==r["closest_slot"]),"单车净距_m":gaps[idx],"最近时刻_s":tr["t"][idx],
                     "中心纵差_m":vehicle.x[idx]-ego.x[idx],"中心横差_m":vehicle.y[idx]-ego.y[idx],
                     "自车Y_m":ego.y[idx],"自车速度_kmh":3.6*tr["ego_vx"][idx],
                     "此时控制来源":geo.SOURCES[int(tr["control_source"][idx])],
                     "此时规划状态":int(tr["plan_status"][idx]),"实驶路线":r["lane_route"],
                     "越线时刻_s":r["lane_times_s"],"首次前车制动_s":r["first_lead"],
                     "首次规划制动_s":r["first_plan"],"首次故障停车_s":r["first_fault_s"],
                     "全程平均速度_kmh":r["v_mean_kmh"],"全程最低TTC_s":r["min_ttc_s"],"全程TET_s":r["tet_s"]})
    return rows


def collect(src, scene, i):
    d = folder(src, scene, i)
    stamp = load(d/"verified.json")
    hashes = stamp["hashes" if src == P2 else "files"]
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
    assert r["min_gap_m"] == stamp["gap" if src == P2 else "gap_m"]
    assert r["samples"] == stamp["samples" if src == P2 else "control_steps"]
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
    if src != P2:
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
        if src in (FULL,ADAPT):
            label="adaptive" if src==ADAPT else "project"
            assert stamp["intervention"]==label
            assert r["adapter"]==sha(ROOTS[src]/("run_"+label+".py"))
            assert r["projection"]==sha(ROOTS[src]/"projection.py")
            if src==ADAPT:
                assert r["policy"]==sha(HERE/"policy.py") and {"mode.npy","signals.npy"}<=set(hashes)
            assert {"neural_xy.npy","accel.npy","raw5s.npz"} <= set(hashes)
            r["kinetics"]=kinetics(d,r,codes,tr)
            if src==ADAPT:
                assert stamp["modes"]==[r["unchanged"],r["lat_mode"],r["low_mode"]]
        else:
            assert "intervention" not in stamp
    return q,r,g


def delta(a,b):
    return b-a if a is not None and b is not None else None


def tolerance(c):
    """T0-2/G5-2 thresholds as a sensitivity check between two joint controllers."""
    within = lambda x,lim: x is not None and abs(x) <= lim
    t0 = {"等时长":c["equal_duration"],"横向RMS":c["y_rms_m"]<=.2,
          "换道次数":c["base_lane_changes"]==c["joint_lane_changes"],
          "均速":within(c["speed_pct"],1),"加加速度":c["jerk_diff_mps3"]<=.05*c["base_jerk_rms"],
          "规划切换":abs(c["switches_diff"])<=1}
    g5 = dict(t0)
    g5.update({"路线或换道时刻":c["same_route"] and (c["lc_dt_max_s"] is None or c["lc_dt_max_s"]<=.5),
               "到250米时间":within(c["goal_pct"],2),"行程":within(c["dx_pct"],1),
               "转角":c["steer_diff_deg"]<=.05*c["base_delta_max_deg"],
               "净距":c["gap_diff_m"]>=0,"碰撞":c["collision_diff"]<=0})
    out = {}
    for name,test in (("T0-2",t0),("G5-2",g5)):
        out[name+"参考通过"] = int(all(test.values()))
        out[name+"未满足项"] = "、".join(k for k,v in test.items() if not v)
    return out


def pair(a,b):
    _,x,g = a
    _,y,h = b
    c = geo.compare(g,h)
    r = {"场景":x["scene"],"序号":x["run"],"种子":x["seed"],"基准":x["source"],"对照":y["source"],
         "周车逐帧一致":int(x["actor_history_sha256"]==y["actor_history_sha256"]),
         "自车运动一致":int(x["motion_sha256"]==y["motion_sha256"]),
         "前3秒自车运动一致":int(x["cold"]==y["cold"]),"共同帧数":c["common_samples"],
         "基准触发_s":x["trigger"],"对照触发_s":y["trigger"],"基准成功":x["success"],"对照成功":y["success"],
         "新增失败":int(x["success"] and not y["success"]),"恢复成功":int(y["success"] and not x["success"]),
         "最近周车槽变化":int(x["closest_slot"]!=y["closest_slot"]),
         "基准最近周车槽":x["closest_slot"],"对照最近周车槽":y["closest_slot"],
         "基准最近时刻_s":x["closest_s"],"对照最近时刻_s":y["closest_s"],
         "基准首次规划制动_s":x["first_plan"],"对照首次规划制动_s":y["first_plan"],
         "基准首次前车制动_s":x["first_lead"],"对照首次前车制动_s":y["first_lead"],
         "基准首次故障停车_s":x["first_fault_s"],"对照首次故障停车_s":y["first_fault_s"],
         "基准路线":x["lane_route"],"对照路线":y["lane_route"],"路线一致":c["same_route"],
         "越线时差_s":c["lc_dt_s"],"最大越线时差_s":c["lc_dt_max_s"],
         "横向RMS差_m":c["y_rms_m"],"横向最大差_m":c["y_max_diff_m"],
         "净距变化_pct":c["gap_pct"],"均速变化_pct":c["speed_pct"],"加加速度变化_pct":c["jerk_pct"],
         "转角变化_pct":c["steer_pct"],"到250米时间变化_pct":c["goal_pct"],"行程变化_pct":c["dx_pct"]}
    r.update({k+"差":int(bool(y[v]))-int(bool(x[v])) for k,v in prior.FLAGS.items()})
    r.update({k+"差":delta(x.get(v),y.get(v)) for k,v in MEASURES.items()})
    if x["scene"] in geo.REGULAR:
        r.update(tolerance(c))
    return r


def audit(scene,i):
    cases = {s:collect(s,scene,i) for s in NAMES}
    expected = dict(cases[P2][0], scheduled_oracle=False, prediction_mode=0,
                    input_profile="mgs_pipe_v1", oracle_fill=False)
    assert cases[MGS][0] == cases[FULL][0] == cases[ADAPT][0] == expected, (scene,i,"scenario mismatch")
    for key in ("checkpoint","runner","service"):
        assert cases[MGS][1][key] == cases[FULL][1][key] == cases[ADAPT][1][key]
    assert cases[FULL][1]["projection"]==cases[ADAPT][1]["projection"]
    assert len({v[1]["seed"] for v in cases.values()})==1
    return [cases[s][1] for s in NAMES], [pair(cases[x],cases[y]) for x,y in PAIRS]


def summary(label, src, group):
    r = prior.summarize(label,src,group)
    r.update({k:prior.nonempty_mean(group,v) for k,v in EXTRA.items()})
    r["到250米组数"] = sum(x["t_goal_s"] is not None for x in group)
    r["失败数"] = len(group)-r["成功数"]
    r["成功率_pct"] = 100*r["成功数"]/len(group)
    r["发生规划状态6组数"] = sum(x["first_six"] is not None for x in group)
    r["前车制动组数"] = sum(x["first_lead"] is not None for x in group)
    r["规划制动组数"] = sum(x["first_plan"] is not None for x in group)
    r["已用模型包总数"] = sum(x["net"] for x in group) if src!=P2 else None
    if src==ADAPT:
        r["横向运动修正包数"]=sum(x["lat_mode"] for x in group)
        r["低速稳定修正包数"]=sum(x["low_mode"] for x in group)
        r["低速缩放包数"]=sum(x["scaled"] for x in group)
    if src in (FULL,ADAPT):
        r["纵向约束点总数"] = sum(x["replaced_knots"] for x in group)
        r["修正包数"] = sum(x["applied"] for x in group)
        r["原样保留包数"] = sum(x["unchanged"] for x in group)
        r["修正占模型包_pct"] = 100*r["修正包数"]/r["已用模型包总数"] if r["已用模型包总数"] else None
        r["有修正的运行数"] = sum(x["applied"]>0 for x in group)
        r["有修正的刷新数"] = sum(x["corrected_refreshes"] for x in group)
        r["全部模型原始倒退区间数"] = sum(t["全部模型原始倒退区间数"] for x in group for t in x["kinetics"])
        r["全部模型输出倒退区间数"] = sum(t["全部模型输出倒退区间数"] for x in group for t in x["kinetics"])
    return r


def differences(label, x, y, ps, table):
    r = {"场景":label,"基准":x,"对照":y,"配对数":len(ps),
         "周车一致数":sum(p["周车逐帧一致"] for p in ps),"自车运动一致数":sum(p["自车运动一致"] for p in ps),
         "新增失败数":sum(p["新增失败"] for p in ps),"恢复成功数":sum(p["恢复成功"] for p in ps),
         "净距下降数":sum(p["最小净距_m差"]<0 for p in ps),"最低TTC下降数":sum(p["最低TTC_s差"]<0 for p in ps),
         "TET增加数":sum(p["TET_s差"]>0 for p in ps),"路线变化数":sum(1-p["路线一致"] for p in ps),
         "最大横向RMS差_m":max(p["横向RMS差_m"] for p in ps),
         "最大越线时差_s":max((p["最大越线时差_s"] for p in ps if p["最大越线时差_s"] is not None),default=None),
         "最差净距差_m":min(p["最小净距_m差"] for p in ps),"最差TTC差_s":min(p["最低TTC_s差"] for p in ps)}
    for k in prior.FLAGS:
        r[k+"数差"] = sum(p[k+"差"] for p in ps)
    for k in MEASURES:
        r[k+"差"] = prior.nonempty_mean(ps,k+"差")
    for k in ("最小净距_m","平均车速_kmh","纵向加加速度RMS_mps3","峰值转角_deg"):
        r[k+"变化_pct"] = ratio(table[label,y][k], table[label,x][k])
    regular = [p for p in ps if p["场景"] in geo.REGULAR]
    if regular:
        r["常规配对数"] = len(regular)
        for name in ("T0-2","G5-2"):
            r[name+"参考通过数"] = sum(p[name+"参考通过"] for p in regular)
            r[name+"未满足项及种子"] = "；".join(str(p["种子"])+" "+p[name+"未满足项"]
                                             for p in regular if not p[name+"参考通过"])
    return r


def retention(p,f,a):
    return {"自适应减冻结P2净距_m":a-p,"自适应减全时段净距_m":a-f,
            "自适应相对冻结P2变化_pct":ratio(a,p),"自适应相对全时段变化_pct":ratio(a,f),
            "全时段净距保持率_pct":100*a/f if f else None,
            "全时段相对P2增益保留_pct":100*(a-p)/(f-p) if f>p else None}


def wide(rows):
    d={r["source"]:r for r in rows}
    a=d[ADAPT]
    assert set(d)==set(NAMES)
    assert all(len({r[key] for r in rows})==1 for key in ("scene","run","seed"))
    info={"场景":a["scene"],"序号":a["run"],"种子":a["seed"],
          "四源周车逐帧一致":int(len({r["actor_history_sha256"] for r in rows})==1),
          "三种外接输入冷启动轨迹一致":int(len({d[k]["cold"] for k in NAMES[1:]})==1),
          "自适应与全时段运动一致":int(a["motion_sha256"]==d[FULL]["motion_sha256"]),
          "自适应与原MGS运动一致":int(a["motion_sha256"]==d[MGS]["motion_sha256"]),
          "自适应模型包数":a["net"],"自适应修正包数":a["applied"],"修正比例_pct":a["share"],
          "横向运动修正包数":a["lat_mode"],"低速稳定修正包数":a["low_mode"],
          "自适应首次修正_s":a["first_correction"],"截至最近点修正包数":a["before_closest"]}
    info.update(retention(d[P2]["min_gap_m"],d[FULL]["min_gap_m"],a["min_gap_m"]))
    for label,field in (("成功","success"),("净距_m","min_gap_m"),("最低TTC_s","min_ttc_s"),
                         ("TET_s","tet_s"),("均速_kmh","v_mean_kmh"),("最近车槽","closest_slot"),
                         ("最近时刻_s","closest_s"),("实驶路线","lane_route"),("越线时刻_s","lane_times_s"),
                         ("首次规划状态6_s","first_six"),("首次前车制动_s","first_lead"),
                         ("首次规划制动_s","first_plan"),("首次故障停车_s","first_fault_s"),
                         ("首次碰撞_s","first_collision_s"),("触发时刻_s","trigger"),
                         ("峰值转角_deg","delta_max_deg"),("加加速度RMS_mps3","jerk_rms")):
        for kind in NAMES:
            info[kind+"_"+label]=d[kind][field]
    return info


def report(records,pairs,table,diff,missing,quartets):
    def fmt(v,n=3):
        return "—" if v is None else f"{v:.{n}f}"
    def show(scope,key,n=3):
        return " / ".join(fmt(table[scope,s][key],n) for s in NAMES)
    def mix(row,key,n=3):
        return " / ".join(fmt(row[s+"_"+key],n) for s in NAMES)
    def for_scene(s):
        return [q for q in quartets if q["场景"]==s]
    n=len(quartets)
    a=table["全部",ADAPT]
    ft=diff["全部",FULL,ADAPT]
    old=diff["全部",MGS,ADAPT]
    lines=["# 自适应运动学约束修正与三种基准的联合闭环比较",""]
    if missing:
        lines+= [f"**阶段结果**　按已核验的 {n}/{len(JOBS)} 组场景与种子统计。尚缺 "
                 +"、".join(f"{s} 第{i}组" for s,i in missing)+"。",""]
    lines += [f"自适应修正成功 **{a['成功数']}/{n}**，碰撞 {a['车体碰撞数']} 次，故障停车 {a['故障停车数']} 次。"
              f"相对原六维 MGS，恢复成功 {old['恢复成功数']} 次，新增失败 {old['新增失败数']} 次。"
              f"相对全时段修正，恢复成功 {ft['恢复成功数']} 次，新增失败 {ft['新增失败数']} 次。","",
              "同一单元格依次为 **冻结 P2 / 六维 MGS / 全时段修正 / 自适应修正**。"
              "每次运行等权，失败结果保留。净距和 TTC 均为逐次最小值的均值。","",
              "| 场景 | 每源组数 | 成功数 | 净距 m | 最低 TTC s | TET s | 均速 km/h | 自适应修正包占比 |",
              "|---|---:|---|---|---|---|---|---:|"]
    for label,_ in prior.GROUPS:
        if (label,ADAPT) not in table:
            continue
        r=table[label,ADAPT]
        lines.append(f"| {label} | {r['试验数']} | {show(label,'成功数',0)} | {show(label,'最小净距_m')} | "
                     f"{show(label,'最低TTC_s')} | {show(label,'TET_s')} | {show(label,'平均车速_kmh',2)} | "
                     f"{fmt(r['修正占模型包_pct'],2)}% |")
    if for_scene("CI-7"):
        t=table["CI-7",ADAPT]
        keep=retention(*(table["CI-7",src]["最小净距_m"] for src in (P2,FULL,ADAPT)))
        lines+=["","## CI-7 净距是否保持","",
                f"自适应成功 {t['成功数']}/{t['试验数']}，最差净距 {t['最差净距_m']:.4f} m，"
                f"发生规划状态 6 的有 {t['发生规划状态6组数']} 组。相对冻结 P2，平均净距变化 "
                f"{keep['自适应减冻结P2净距_m']:+.5f} m（{keep['自适应相对冻结P2变化_pct']:+.2f}%）。"
                f"相对全时段修正变化 {keep['自适应减全时段净距_m']:+.5f} m，"
                f"净距为全时段的 {fmt(keep['全时段净距保持率_pct'],2)}%，"
                f"保留其相对 P2 正增益的 {fmt(keep['全时段相对P2增益保留_pct'],2)}%。","",
                "| 种子 | 四源净距 m | 自适应减 P2 m | 自适应减全时段 m | 全时段净距保持率 | 全时段增益保留率 | 运动与全时段一致 |",
                "|---|---|---:|---:|---:|---:|---|"]
        for q in for_scene("CI-7"):
            lines.append(f"| {q['种子']} | {mix(q,'净距_m',5)} | {q['自适应减冻结P2净距_m']:+.5f} | "
                         f"{q['自适应减全时段净距_m']:+.5f} | {fmt(q['全时段净距保持率_pct'],2)}% | "
                         f"{fmt(q['全时段相对P2增益保留_pct'],2)}% | {'是' if q['自适应与全时段运动一致'] else '否'} |")
        lines+=["","净距保持率取自适应与全时段净距之比。增益保留率先分别扣除冻结 P2 净距，再取比值，"
                "仅在全时段相对 P2 有正增益时计算。汇总使用组均值。四源均为联合控制，"
                "无法据此检验以同预测来源第三章单独为基准的 15% 目标。"]
    if for_scene("BR-02"):
        b="BR-02"
        lines+=["","## BR-02 前向制动与超车","",
                f"前 8 s 原前车最小净距均值为 {show(b,'BR前8秒原前车净距_m')} m，"
                f"左邻车全程最小净距为 {show(b,'BR左邻最小净距_m')} m。"
                f"完整超车 {show(b,'BR超越原前车组数',0)} 次，故障停车 {show(b,'故障停车数',0)} 次。"
                "全程最近周车可能是左邻车，需同时查看前向 TTC、制动与完成情况。"]
    if for_scene("CO-01"):
        lines+=["","## CO-01 逐种子比较","",
                "| 种子 | 最低 TTC s | TET s | 均速 km/h | 首次规划制动 s | 首次前车制动 s | 自适应修正包 / 模型包 |",
                "|---|---|---|---|---|---|---:|"]
        for q in for_scene("CO-01"):
            lines.append(f"| {q['种子']} | {mix(q,'最低TTC_s')} | {mix(q,'TET_s')} | {mix(q,'均速_kmh',2)} | "
                         f"{mix(q,'首次规划制动_s')} | {mix(q,'首次前车制动_s')} | "
                         f"{q['自适应修正包数']} / {q['自适应模型包数']} |")
        c=diff["CO-01",FULL,ADAPT]
        lines+=["",f"相对全时段修正，自适应平均最低 TTC 变化 {c['最低TTC_s差']:+.3f} s，"
                f"TET 变化 {c['TET_s差']:+.3f} s，均速变化 {c['平均车速_kmh差']:+.2f} km/h。"
                f"与原六维 MGS 的实测自车运动和控制记录一致 {diff['CO-01',MGS,ADAPT]['自车运动一致数']}/{c['配对数']} 组。"]
    if ("常规六场景",ADAPT) in table:
        lines+=["","## 常规六场景退化核验","",
                "表内以冻结 P2 联合为基准，逐种子检查自适应修正。净距与 TTC 下降按保存数值分别计数。","",
                "| 场景 | 成功 | 净距下降 | TTC 下降 | 最差净距差 m | 最大横向 RMS 差 m | T0-2 通过 | G5-2 通过 | 未满足项 |",
                "|---|---:|---:|---:|---:|---:|---:|---:|---|"]
        for s in (*geo.REGULAR,"常规六场景"):
            z=diff.get((s,P2,ADAPT))
            if not z:
                continue
            k=z["配对数"]
            issues={tag for p in pairs if p["基准"]==P2 and p["对照"]==ADAPT and p["场景"] in geo.REGULAR
                    and (p["场景"]==s or s=="常规六场景") for tag in p["G5-2未满足项"].split("、") if tag}
            lines.append(f"| {s} | {table[s,ADAPT]['成功数']}/{k} | {z['净距下降数']}/{k} | {z['最低TTC下降数']}/{k} | "
                         f"{z['最差净距差_m']:+.5f} | {z['最大横向RMS差_m']:.4f} | {z['T0-2参考通过数']}/{k} | "
                         f"{z['G5-2参考通过数']}/{k} | {'、'.join(sorted(issues)) or '—'} |")
        for base in (MGS,FULL):
            z=diff["常规六场景",base,ADAPT]
            k=z["配对数"]
            lines+=["",f"相对{base}，净距下降 {z['净距下降数']}/{k} 组，最低 TTC 下降 {z['最低TTC下降数']}/{k} 组，"
                    f"新增失败 {z['新增失败数']} 组，路线变化 {z['路线变化数']} 组，"
                    f"T0-2 参考通过 {z['T0-2参考通过数']}/{k}，G5-2 参考通过 {z['G5-2参考通过数']}/{k}。"]
        lines+=["","历史容差仅作敏感性复核。T0-2 检查等时长、横向 RMS 差不超过 0.20 m、换道次数相同、"
                "均速差不超过 1%、纵向加加速度 RMS 增幅不超过 5%、规划切换数相差至多 1 次。"
                "G5-2 还要求同路线、过线时差不超过 0.5 s、到 250 m 用时差不超过 2%、行程差不超过 1%、"
                "峰值转角增幅不超过 5%、净距不减、碰撞不增。"]
    if for_scene("S5-mixed"):
        lines+=["","## S5 混合车流","",
                "槽 1 为原前车，槽 2 为左侧切入车，槽 3 为右侧车。最近点取整段 25 ms 记录内车体最小净距。","",
                "| 种子 | 四源净距 m | 最近周车槽 | 最近时刻 s | 首次规划制动 s | 首次前车制动 s | 自适应修正包 / 模型包 |",
                "|---|---|---|---|---|---|---:|"]
        for q in for_scene("S5-mixed"):
            lines.append(f"| {q['种子']} | {mix(q,'净距_m',4)} | {mix(q,'最近车槽',0)} | {mix(q,'最近时刻_s')} | "
                         f"{mix(q,'首次规划制动_s')} | {mix(q,'首次前车制动_s')} | {q['自适应修正包数']} / {q['自适应模型包数']} |")
        for base in (P2,MGS,FULL):
            z=diff["S5-mixed",base,ADAPT]
            lines+=["",f"相对{base}，自适应的平均最小净距变化 {z['最小净距_m差']:+.3f} m，"
                    f"最低 TTC 变化 {z['最低TTC_s差']:+.3f} s，TET 变化 {z['TET_s差']:+.3f} s，"
                    f"均速变化 {z['平均车速_kmh差']:+.2f} km/h，纵向加加速度 RMS 变化 "
                    f"{z['纵向加加速度RMS_mps3差']:+.3f} m/s³。"]
        lines+=["","各车最近点、实际过线时刻与制动控制详见[逐车复核表](四源S5逐车复核.csv)。"]
    failed=[r for r in records if not r["success"]]
    if failed:
        lines+=["","## 全部未通过试验","",
                "| 场景 | 来源 | 种子 | 首碰 s | 首次故障停车 s | 越界 | 非零求解帧 / 尝试帧 |",
                "|---|---|---:|---:|---:|---:|---:|"]
        for r in failed:
            lines.append(f"| {r['scene']} | {r['source']} | {r['seed']} | {fmt(r['first_collision_s'])} | "
                         f"{fmt(r['first_fault_s'])} | {r['offroad']} | {r['solver_nonzero']} / {r['solver_attempts']} |")
    checks=[q for r in records if r["source"]==ADAPT for q in r["kinetics"]]
    active=[q for q in checks if q["修正包数"]]
    lines+=["","## 自适应修正范围与配对核验","",
            f"按每 50 ms、每辆周车的有效模型包计数，共 {a['已用模型包总数']:,} 包。"
            f"修正 {a['修正包数']:,} 包，保留原预测 {a['原样保留包数']:,} 包。"
            f"横向运动分支 {a['横向运动修正包数']:,} 包，低速稳定分支 {a['低速稳定修正包数']:,} 包，"
            f"其中 {a['低速缩放包数']:,} 包进一步限制了纵向速度漂移。两种分支都只改变纵向预测。"
            f"在 {len(checks)} 个运行与周车槽配对中，{len(active)} 个至少修正一次。"
            "未修正包的纵横坐标逐点与原始网络输出一致，所有修正包保持原横向坐标。"
            f"全体自适应模型包纵向倒退区间数由 {a['全部模型原始倒退区间数']:,} 变为 {a['全部模型输出倒退区间数']:,}，"
            "按 0.2 s 位移小于 −0.000001 m 统计。未选中的原始包可能仍有倒退区间。"]
    if active:
        lines+=["",f"对 {a['纵向约束点总数']:,} 个已修正节点，按当前观测速度和 0.2 s 分段位移独立反算。"
                f"最低节点纵速为 {min(q['反算最小纵速_mps'] for q in active):.2e} m/s，"
                f"加速度范围为 {min(q['反算最小加速度_mps2'] for q in active):.4f} 至 "
                f"{max(q['反算最大加速度_mps2'] for q in active):.4f} m/s²，"
                f"与保存加速度的最大偏差为 {max(q['反算与日志最大加速度差_mps2'] for q in active):.2e} m/s²。"
                "核验阈值为节点速度非负、纵向加速度 −5 至 +3 m/s²，数值容差 10⁻⁶。"]
    same=sum(q['四源周车逐帧一致'] for q in quartets)
    cold=sum(q['三种外接输入冷启动轨迹一致'] for q in quartets)
    lines+=["",f"四源按场景、实际种子、初态、周车脚本及控制参数配对。周车 25 ms 轨迹逐帧一致 {same}/{n} 组，"
            f"三种外接输入的前 3 s 自车运动与控制一致 {cold}/{n} 组。相同输入脚本可因自车状态变化而出现不同的距离触发时间。"
            "同轨迹重复试验不作为独立泛化证据。","",
            "冻结 P2 在常规六场景与 BR-02 使用预定脚本，CI-7 在切入触发后继续已启用的切入计划，S1、S5 使用内置 LSTM。"
            "三个外接方案使用同一六维 MGS 权重和程序，关闭脚本预测。历史不足时采用匀速回退。"
            "全时段修正处理所有有效模型包，自适应修正只处理策略标记为正的包。","",
            "配对差值为对照减基准，汇总百分比按两组均值计算。分母为零时留空。最低 TTC 上限 10 s，"
            "TET 为 TTC 低于 2 s 的累计时间。控制耗时不含外接往返，端到端另列。P95 先按各次运行计算再等权平均。","",
            "[四源指标](四源联合指标.csv) · [逐种子摘要](四源逐种子摘要.csv) · [逐次明细](四源逐次明细.csv) · "
            "[配对差异](四源配对差异.csv) · [差异汇总](四源差异汇总.csv) · "
            "[常规核验](四源常规退化核验.csv) · [约束核验](四源约束复核.csv)",""]
    return "\n".join(lines)


def main(partial=False, check=False):
    assert __debug__
    ready = [(s,i) for s,i in JOBS if (folder(ADAPT,s,i)/"verified.json").is_file()]
    missing = [x for x in JOBS if x not in ready]
    if missing and not partial:
        raise RuntimeError(("Missing verified adaptive cases",missing))
    if not ready:
        print("No verified adaptive cases. No files written.")
        return
    records,pairs,table,diff,quartets = [],[],{},{},[]
    for s,i in ready:
        rs,ps = audit(s,i)
        quartets.append(wide(rs))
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
            for ref in (P2,MGS,FULL):
                z["相对"+ref+"净距变化_pct"]=ratio(z["最小净距_m"],table[label,ref]["最小净距_m"])
        for x,y in PAIRS:
            ps = [p for p in pairs if p["场景"] in scenes and p["基准"]==x and p["对照"]==y]
            assert len(ps) == table[label,x]["试验数"] == table[label,y]["试验数"]
            diff[label,x,y] = differences(label,x,y,ps,table)
        print(label, len(ps), "success", [table[label,s]["成功数"] for s in NAMES],
              "gap", [round(table[label,s]["最小净距_m"],5) for s in NAMES])
    md = report(records,pairs,table,diff,missing,quartets)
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
    print(len(ready),"verified quartets;",len(records),"runs;",sum(1-r["success"] for r in records),"failures retained")
    if not check:
        write("四源联合指标.csv",list(table.values()))
        write("四源逐种子摘要.csv",quartets)
        write("四源逐次明细.csv",details)
        write("四源配对差异.csv",pairs)
        write("四源差异汇总.csv",list(diff.values()))
        write("四源常规退化核验.csv",regular or [{"场景":"暂无已核验的常规场景"}])
        write("四源约束复核.csv",[q for r in records if r["source"] in (FULL,ADAPT) for q in r["kinetics"]])
        write("四源S5逐车复核.csv",[q for r in records for q in r["s5"]] or [{"场景":"暂无已核验的S5场景"}])
        (HERE/"四源对照.md").write_text(md,encoding="utf-8")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--partial",action="store_true",help="Use available verified quartets")
    parser.add_argument("--check",action="store_true",help="Run checks without writing files")
    main(**vars(parser.parse_args()))
