"""Matched joint_k2 CarSim comparisons. Run python -B -X utf8 compare_project.py [--partial] [--check].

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

P2, MGS, PROJ = NAMES = ("冻结P2", "六维MGS", "六维MGS+运动学约束修正")
ROOTS = {P2: BASE, MGS: MGS_DIR, PROJ: HERE}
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
    assert name.startswith("三源") and data
    with (HERE/name).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for row in data for k in row)))
        w.writeheader()
        w.writerows(data)


def folder(src, scene, i):
    return ROOTS[src]/"runs"/scene/str(i)/ARM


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
    assert np.array_equal(state[:,:,0]>0,codes>0)
    assert np.array_equal(post[actual,:,1],original[actual,:,1])
    data=[]
    for i in range(5):
        valid=codes[:,i]>0
        if not valid.any():
            continue
        use=actual[:,i]
        x0=state[use,i,1]
        vel=state[use,i,3]
        assert np.all(np.abs(x0-tr[f"a{i+1}_x"][::2][use])<.000051)
        assert np.all(np.abs(vel-tr[f"a{i+1}_vx"][::2][use])<.000051)
        row={"场景":r["scene"],"序号":r["run"],"种子":r["seed"],"周车槽":i+1,
             "有效刷新数":int(valid.sum()),"历史不足包":int((codes[:,i]==2).sum()),
             "其他回退包":int((codes[:,i]>=3).sum()),"模型包数":int(use.sum()),
             "纵向约束点数":25*int(use.sum()),"首次修正_s":tr["t"][::2][use][0] if use.any() else None}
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
            row.update({"修正前纵向倒退区间数":int((raw_dx< -1.e-6).sum()),
                        "修正后纵向倒退区间数":int((dx< -1.e-6).sum()),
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
             adapter=stamp.get("adapter"),projection=stamp.get("projection"),replaced_knots=stamp.get("replaced_knots"),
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
        if src == PROJ:
            assert stamp["intervention"]=="project" and r["replaced_knots"]==25*r["net"]
            assert r["adapter"]==sha(HERE/"run_project.py") and r["projection"]==sha(HERE/"projection.py")
            assert {"neural_xy.npy","accel.npy","raw5s.npz"} <= set(hashes)
            r["kinetics"]=kinetics(d,r,codes,tr)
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
    assert cases[MGS][0] == cases[PROJ][0] == expected, (scene,i,"scenario mismatch")
    for key in ("checkpoint","runner","service"):
        assert cases[MGS][1][key] == cases[PROJ][1][key]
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
    r["纵向约束点总数"] = sum(x["replaced_knots"] for x in group) if src==PROJ else None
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


def report(records, pairs, table, diff, missing):
    def show(label,k,n=3):
        values = [table[label,s][k] for s in NAMES]
        return " / ".join("—" if v is None else f"{v:.{n}f}" for v in values)
    def fmt(v):
        return "—" if v is None else f"{v:.3f}"
    n = len(JOBS)-len(missing)
    total = table["全部",PROJ]
    lines = ["# 六维 MGS 运动学约束修正与两种基准的联合闭环比较",""]
    if missing:
        lines += [f"**阶段结果**　已核验 {n}/{len(JOBS)} 组配对，未完成的场景和序号为 "
                  + "、".join(f"{s} 第{i}组" for s,i in missing)+"。",""]
    lines += [f"六维 MGS 加运动学约束修正后成功 **{total['成功数']}/{n}**，"
              f"碰撞 {total['车体碰撞数']} 次，故障停车 {total['故障停车数']} 次。"
              f"冻结 P2 与六维 MGS 分别成功 {table['全部',P2]['成功数']}/{n} 和 {table['全部',MGS]['成功数']}/{n}。"
              "碰撞与故障停车可在同一试验发生。","",
              "表内依次为 **冻结 P2 / 六维 MGS / 六维 MGS 加运动学约束修正**。"
              "全部运行等权，失败组保留。净距与 TTC 均为逐次最小值的算术平均。","",
              "| 场景 | 每源组数 | 成功数 | 净距 m | TTC s | TET s | 均速 km/h |",
              "|---|---:|---|---|---|---|---|"]
    for label,_ in prior.GROUPS:
        if (label,PROJ) in table:
            lines.append(f"| {label} | {table[label,PROJ]['试验数']} | {show(label,'成功数',0)} | "
                         f"{show(label,'最小净距_m')} | {show(label,'最低TTC_s')} | {show(label,'TET_s')} | "
                         f"{show(label,'平均车速_kmh',2)} |")
    if ("CI-7",PROJ) in table:
        a = table["CI-7",PROJ]
        lines += ["",f"**CI-7**　修正版最差净距 {a['最差净距_m']:.3f} m，碰撞 {a['车体碰撞数']} 次。"
                  f"相对冻结 P2 平均净距变化 {diff['CI-7',P2,PROJ]['最小净距_m差']:+.3f} m。"
                  f"三源规划制动帧数均值分别为 {show('CI-7','规划制动帧数',1)}。"
                  "这里的三种方法均为联合控制，不能检验以相同输入的第三章单独为基准的 15% 目标。"]
    if ("BR-02",PROJ) in table:
        lines += ["",f"**BR-02**　前 8 s 原前车最小净距均值为 {show('BR-02','BR前8秒原前车净距_m')} m，"
                  f"左邻车全程最小净距均值为 {show('BR-02','BR左邻最小净距_m')} m，"
                  f"完整超越原前车 {show('BR-02','BR超越原前车组数',0)} 次，"
                  f"故障停车 {show('BR-02','故障停车数',0)} 次。全程净距受最近车辆变化影响。"]
    if ("S1-dense",PROJ) in table:
        lines += ["",f"**S1-dense**　不同自车运动记录数为 {show('S1-dense','不同自车轨迹数',0)}。"
                  "轨迹一致的重复运行只用于检查复现性。"]
    if ("S5-mixed",PROJ) in table:
        label="S5-mixed"
        change=diff[label,MGS,PROJ]
        base=diff[label,P2,PROJ]
        lines += ["","## S5 混合车流","",
                  f"与原六维 MGS 相比，修正版平均最小净距变化 {change['最小净距_m差']:+.3f} m，"
                  f"最低 TTC 变化 {change['最低TTC_s差']:+.3f} s，均速变化 {change['平均车速_kmh差']:+.2f} km/h。"
                  f"相对冻结 P2，净距变化 {base['最小净距_m差']:+.3f} m，最低 TTC 变化 {base['最低TTC_s差']:+.3f} s。"
                  "逐车净距按 25 ms 轨迹复算。原前车为槽 1，左侧切入车为槽 2，右侧车为槽 3。","",
                  "| 种子 | 来源 | 最近槽 | 时刻 s | 原前车 m | 切入车 m | 右侧车 m | 首次规划制动 s | 首次前车制动 s | 路线 |",
                  "|---|---|---:|---:|---:|---:|---:|---:|---:|---|"]
        for r in records:
            if r["scene"]!=label:
                continue
            name="修正版" if r["source"]==PROJ else r["source"]
            lines.append(f"| {r['seed']} | {name} | {r['closest_slot']} | {r['closest_s']:.3f} | "
                         f"{r['slot1_gap_m']:.3f} | {r['slot2_gap_m']:.3f} | {r['slot3_gap_m']:.3f} | "
                         f"{fmt(r['first_plan'])} | {fmt(r['first_lead'])} | {r['lane_route']} |")
        lines+=["",f"规划制动平均帧数为 {show(label,'规划制动帧数',1)}，纵向加加速度 RMS 均值为 "
               f"{show(label,'纵向加加速度RMS_mps3')} m/s³。制动和净距按照同一组种子比较，"
               "单次最近车辆可能变化，完整信息见[逐车复核表](三源S5逐车复核.csv)。"]
    if ("常规六场景",PROJ) in table:
        lines += ["","## 常规六场景逐项复核","",
                  "下表以冻结 P2 联合为基准，逐一核查运动学约束修正版。"
                  "下降按日志数值逐种子计数。容差沿用历史阈值，仅作换预测源后的敏感性检查。","",
                  "| 场景 | 成功 | 净距下降 | TTC 下降 | 组内最差净距差 m | 最大横向 RMS 差 m | T0-2 通过 | G5-2 通过 | 未满足项 |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|---|"]
        for scene in (*geo.REGULAR,"常规六场景"):
            d = diff.get((scene,P2,PROJ))
            if not d:
                continue
            k = d["配对数"]
            issues = sorted({tag for p in pairs if p["基准"]==P2 and p["对照"]==PROJ
                             and (p["场景"]==scene or (scene=="常规六场景" and p["场景"] in geo.REGULAR))
                             for tag in p["G5-2未满足项"].split("、") if tag})
            lines.append(f"| {scene} | {table[scene,PROJ]['成功数']}/{k} | {d['净距下降数']}/{k} | "
                         f"{d['最低TTC下降数']}/{k} | {d['最差净距差_m']:+.5f} | {d['最大横向RMS差_m']:.4f} | "
                         f"{d['T0-2参考通过数']}/{k} | {d['G5-2参考通过数']}/{k} | {'、'.join(issues) or '—'} |")
        z = diff["常规六场景",MGS,PROJ]
        lines += ["",f"相对六维 MGS，常规工况修正版净距下降 {z['净距下降数']}/{z['配对数']} 次，"
                  f"最低 TTC 下降 {z['最低TTC下降数']}/{z['配对数']} 次，新增失败 {z['新增失败数']} 次，"
                  f"实驶路线变化 {z['路线变化数']} 次，T0-2 参考通过 {z['T0-2参考通过数']}/{z['配对数']}，"
                  f"G5-2 参考通过 {z['G5-2参考通过数']}/{z['配对数']}。","",
                  "T0-2 检查等时长、横向轨迹 RMS 差不超过 0.20 m、换道次数相同、均速差不超过 1%、"
                  "纵向加加速度 RMS 增幅不超过 5%、规划切换数相差至多 1 次。"
                  "G5-2 还要求同路线、过线时差不超过 0.5 s、到 250 m 用时差不超过 2%、行程差不超过 1%、"
                  "峰值转角增幅不超过 5%、净距不减且碰撞不增。最低 TTC 单列。"]
    refpairs=[p for p in pairs if p["基准"]==MGS and p["对照"]==PROJ]
    worst=min(refpairs,key=lambda p:p["最小净距_m差"])
    high=max(refpairs,key=lambda p:p["最小净距_m差"])
    allchange=diff["全部",MGS,PROJ]
    changed=[p for p in refpairs if p["新增失败"] or p["恢复成功"]]
    lines+=["","## 相对原六维 MGS 的逐种子变化","",
            f"恢复成功 {allchange['恢复成功数']} 次，新增失败 {allchange['新增失败数']} 次。"
            f"最小净距差的下限为 {worst['最小净距_m差']:+.4f} m（{worst['场景']}，种子 {worst['种子']}），"
            f"上限为 {high['最小净距_m差']:+.4f} m（{high['场景']}，种子 {high['种子']}）。"
            f"最近周车变化 {sum(p['最近周车槽变化'] for p in refpairs)} 次，路线变化 {allchange['路线变化数']} 次。"]
    if changed:
        lines+=["","| 场景 | 种子 | 变化 | 净距差 m | 最低 TTC 差 s | 均速差 km/h | 规划制动帧数差 |",
                "|---|---|---|---:|---:|---:|---:|"]
        for p in changed:
            lines.append(f"| {p['场景']} | {p['种子']} | {'新增失败' if p['新增失败'] else '恢复成功'} | "
                         f"{p['最小净距_m差']:+.4f} | {p['最低TTC_s差']:+.3f} | {p['平均车速_kmh差']:+.2f} | "
                         f"{p['规划制动帧数差']:+d} |")
    failed = [r for r in records if not r["success"]]
    if failed:
        lines += ["","## 未通过试验","","| 场景 | 来源 | 种子 | 首碰 s | 首次故障停车 s | 越界 | 非零求解帧 / 尝试帧 |",
                  "|---|---|---:|---:|---:|---:|---:|"]
        for r in failed:
            lines.append(f"| {r['scene']} | {r['source']} | {r['seed']} | {fmt(r['first_collision_s'])} | "
                         f"{fmt(r['first_fault_s'])} | {r['offroad']} | {r['solver_nonzero']} / {r['solver_attempts']} |")
    same = sum(len({r["actor_history_sha256"] for r in records if r["scene"]==s and r["run"]==i})==1
               for s,i in JOBS if (s,i) not in missing)
    cold = sum(p["前3秒自车运动一致"] for p in pairs if p["基准"]==MGS and p["对照"]==PROJ)
    kinetic=[q for r in records if r["source"]==PROJ for q in r["kinetics"]]
    active=[q for q in kinetic if q["模型包数"]>0]
    if active:
        minimum=min(q['反算最小纵速_mps'] for q in active)
        lines+=["","## 修正范围与约束复核","",
                f"共复核 {len(kinetic)} 组运行与周车槽的配对，其中 {len(active)} 组有模型输出。"
                f"修正覆盖 {sum(q['模型包数'] for q in active):,} 个模型包、"
                f"{sum(q['纵向约束点数'] for q in active):,} 个纵向点。"
                f"修正前有 {sum(q['修正前纵向倒退区间数'] for q in active):,} 个 0.2 s 区间的位移小于 −0.000001 m，"
                f"修正后有 {sum(q['修正后纵向倒退区间数'] for q in active):,} 个。"
                "同一包修正前后的横向坐标逐点一致。","",
                "从当前纵速与每个 0.2 s 区间的起止位置反算分段恒定加速度。"
                f"所得范围为 {min(q['反算最小加速度_mps2'] for q in active):.4f} 至 "
                f"{max(q['反算最大加速度_mps2'] for q in active):.4f} m/s²，"
                f"最低节点纵速为 {minimum:.2e} m/s（核验容差 10⁻⁶ m/s）。"
                f"反算加速度与保存记录的最大偏差为 {max(q['反算与日志最大加速度差_mps2'] for q in active):.2e} m/s²。"
                "纵向约束为节点速度非负、加速度 −5 至 +3 m/s²。以上核验针对 5 s 预测的 25 个原始时域节点。"
                "后续 50 ms 线性插值仅用于接口对齐。"]
    lines += ["","## 口径","",
              f"三源按场景、实际种子、初态及控制配置配对。25 ms 周车状态逐帧一致 {same}/{n} 组，"
              f"两种外接方案前 3 s 自车运动与控制一致 {cold}/{n} 组。重复轨迹数可由联合指标表核查。"
              "冻结 P2 在常规六场景与 BR-02 用预定脚本，CI-7 隐藏触发前的切入并在触发后延续已启用的切入计划，"
              "S1 和 S5 用内置 LSTM。两个外接方案关闭脚本预测，历史不足时使用匀速。"
              "修正版每 50 ms 对所有有效模型包的 25 个纵向预测点进行约束优化，横向坐标不变。","",
              "差值方向为对照减基准，汇总百分比按两组均值之比计算。基准为零时百分比留空。"
              "单项缺值时仅对两端均有值的样本计算配对差。最低 TTC 上限 10 s，TET 为 TTC 低于 2 s 的累计时间。"
              "控制 P95 为各次控制耗时分位数的均值，未计入外部预测往返。外接端到端另按日志统计，"
              "分位数取各次运行的最近秩后等权平均。耗时受计算机负载与并发影响。","",
              "[联合指标](三源联合指标.csv) · [逐次明细](三源逐次明细.csv) · [配对差异](三源配对差异.csv) · "
              "[差异汇总](三源差异汇总.csv) · [常规核验](三源常规退化核验.csv) · [约束核验](三源约束复核.csv)",""]
    return "\n".join(lines)


def main(partial=False, check=False):
    assert __debug__
    ready = [(s,i) for s,i in JOBS if (folder(PROJ,s,i)/"verified.json").is_file()]
    missing = [x for x in JOBS if x not in ready]
    if missing and not partial:
        raise RuntimeError(("Missing verified project cases",missing))
    if not ready:
        print("No verified project cases. No files written.")
        return
    records,pairs,table,diff = [],[],{},{}
    for s,i in ready:
        rs,ps = audit(s,i)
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
            for ref in (P2,MGS):
                z["相对"+ref+"净距变化_pct"]=ratio(z["最小净距_m"],table[label,ref]["最小净距_m"])
        for x,y in PAIRS:
            ps = [p for p in pairs if p["场景"] in scenes and p["基准"]==x and p["对照"]==y]
            assert len(ps) == table[label,x]["试验数"] == table[label,y]["试验数"]
            diff[label,x,y] = differences(label,x,y,ps,table)
        print(label, len(ps), "success", [table[label,s]["成功数"] for s in NAMES],
              "gap", [round(table[label,s]["最小净距_m"],5) for s in NAMES])
    md = report(records,pairs,table,diff,missing)
    details = [{**{k:v for k,v in prior.detail(r).items() if k!="匀速对照包"}, **{k:r.get(v) for k,v in EXTRA.items()},
                "服务SHA256":r["service"], "适配脚本SHA256":r["adapter"], "约束脚本SHA256":r["projection"],
                "纵向约束点数":r["replaced_knots"],"首次规划制动_s":r["first_plan"],"首次前车制动_s":r["first_lead"],
                "首次规划状态6_s":r["first_six"],"首次实际求解非零_s":r["first_error"],
                "试验运行耗时_s":r["wall_s"],
                "几何净距复核误差_mm":r["obb_error_mm"]} for r in records]
    regular = [z for (label,x,y),z in diff.items() if label in (*geo.REGULAR,"常规六场景")]
    assert len(records) == len(pairs) == 3*len(ready)
    print(len(ready),"verified triples;",len(records),"runs;",sum(1-r["success"] for r in records),"failures retained")
    if not check:
        write("三源联合指标.csv",list(table.values()))
        write("三源逐次明细.csv",details)
        write("三源配对差异.csv",pairs)
        write("三源差异汇总.csv",list(diff.values()))
        write("三源常规退化核验.csv",regular or [{"场景":"暂无已核验的常规场景"}])
        write("三源约束复核.csv",[q for r in records if r["source"]==PROJ for q in r["kinetics"]])
        write("三源S5逐车复核.csv",[q for r in records for q in r["s5"]] or [{"场景":"暂无已核验的S5场景"}])
        (HERE/"三源对照.md").write_text(md,encoding="utf-8")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--partial",action="store_true",help="Use available verified triplets")
    parser.add_argument("--check",action="store_true",help="Run checks without writing files")
    main(**vars(parser.parse_args()))
