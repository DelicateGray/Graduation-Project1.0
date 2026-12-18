"""Read-only inputs. Pair four independently logged joint_k2 CarSim runs per seed.

python -B compare_sources.py [--check] [--partial]
With --partial, use only complete four-way matches from the verified new cases.
By default the full matrix is required. No count of successes or failures is fixed.
"""
import argparse
import csv
from statistics import mean, stdev
import sys
sys.dont_write_bytecode = True
import numpy as np
from compare_loops import ARM, BASE, HERE, geo, load, number, ratio, rows, sha

PRIOR = HERE.parent / "mgs_online_1216"
P2, CV, OLD, NEW = NAMES = ("冻结P2", "独立匀速", "旧MGS", "新六维MGS")
FOCUS = tuple(s for s in geo.SCENES if s not in geo.REGULAR)
GROUPS = [(s,(s,)) for s in geo.SCENES] + [
    ("重点四场景",FOCUS), ("常规六场景",geo.REGULAR), ("全部",geo.SCENES)]
MEANS = {
    "最小净距_m":"min_gap_m", "最低TTC_s":"min_ttc_s","TET_s":"tet_s","最低THW_s":"min_thw_s",
    "平均车速_kmh":"v_mean_kmh", "末速_kmh":"v_end_kmh","峰速_kmh":"peak_kmh","纵向位移_m":"dx_m",
    "最大横移_m":"max_abs_y", "最小道路余量_m":"minimum_edge_m", "换道次数":"lane_changes",
    "规划切换次数":"plan_switches", "峰值转角_deg":"delta_max_deg","纵向加加速度RMS_mps3":"jerk_rms",
    "纵向加速度峰值_mps2":"ax_max","横向加速度峰值_mps2":"ay_max","最小h":"h_min",
    "负h时长_s":"h_neg_s","最小CBF残差":"cbf_res_min","最大松弛":"slack_max",
    "前车制动段数":"lead_brake_episodes","规划制动段数":"plan_brake_episodes",
    "制动释放段数":"brake_release_episodes","控制P95_ms":"ctrl_ms_p95",
    "BR前8秒原前车净距_m":"lead_gap_0_8_m","BR原前车最小净距_m":"lead_gap_m",
    "BR左邻最小净距_m":"left_gap_m","BR并排超越原前车净距_m":"lead_parallel_gap_m",
}
FLAGS = {"成功":"success","车体碰撞":"collision_obb","故障停车":"fault_stop_frames",
         "越界":"offroad","提前终止":"stopped_early","周车重叠":"bg_hit","求解非零":"solver_nonzero"}


def paths(scene, i):
    rel = f"runs/{scene}/{i}/{ARM}"
    return {P2:BASE/rel, CV:PRIOR/"cv_control"/scene/str(i), OLD:PRIOR/rel, NEW:HERE/rel}


def nonempty_mean(group, key):
    v = [r[key] for r in group if r.get(key) is not None]
    return mean(v) if v else None


def write(name, records):
    with (HERE/name).open("w",encoding="utf-8-sig",newline="") as f:
        fields = list(dict.fromkeys(k for r in records for k in r))
        w = csv.DictWriter(f, fields)
        w.writeheader()
        w.writerows(records)


def collect(source,d,scene,run,manifests):
    stamp=load(d/"verified.json")
    hashes=stamp["hashes" if source==P2 else "files"]
    for key,h in hashes.items():
        assert sha(d/key)==h,(d,key)
    q=load(d/"scenario.json")
    case=f"CH5_{scene}_{ARM}_run{run}"
    assert q["seed"]==stamp["seed"] and q["case"]==stamp["case"]==case
    assert q["plant"]=="carsim" and q["method"]==ARM
    if source==P2:
        assert stamp["exe"]==manifests[P2]["runner_sha256"]
    else:
        assert stamp["runner"]==manifests[NEW]["runner"]
        if source in (OLD,NEW):
            man=manifests[source]
            assert (stamp["checkpoint"],stamp["service"])==(man["model"],man["runtime"])
            assert case in man["seed_pairs"] and max(stamp["p1_error_m"],stamp["p2_error_m"])<1e-7
        else:
            assert max(stamp[k] for k in ("cv_max_m","p1_max_m","p2_max_m"))<1e-7
    metric,=rows(d/"metrics_ch5kernel_carsim.csv")
    rec={k:number(v) for k,v in metric.items()}
    assert rec["name"]==case
    g=geo.inspect(d,scene,run,ARM)
    rec.update(g[0])
    if g[5]:
        rec.update(g[5])
    assert rec["success"]==int(not(rec["collision"] or rec["offroad"] or rec["fault_stop_frames"])
        and rec["solver_attempts"]>0 and rec["solver_nonzero"]/rec["solver_attempts"]<.05)
    assert stamp.get("success",rec["success"])==rec["success"]
    assert rec["min_gap_m"]==stamp.get("gap_m",stamp.get("gap",rec["min_gap_m"]))
    rec.update(source=source,origin=str(d.relative_to(HERE.parent)),
               checkpoint=stamp.get("checkpoint"),runner=stamp.get("runner",stamp.get("exe")),
               trigger=rec["cutin_t"] if rec["cutin_t"]>=0 else None)
    tr=geo.read_trace(d)
    assert len(tr["t"])==rec["samples"] and np.sum(tr["solver_status"]!=-100)==rec["solver_attempts"]
    assert np.sum((tr["solver_status"]!=-100)&(tr["solver_status"]!=0))==rec["solver_nonzero"]
    if source!=P2:
        steps=rows(d/"mgs_steps.csv")
        assert len(steps)==len(tr["t"])
        codes=np.asarray([[int(r[f"code{i}"]) for i in range(1,6)] for r in steps[::2]])
        active=np.column_stack([tr[f"a{i}_valid"][::2]!=0 for i in range(1,6)])
        assert np.array_equal(codes>0,active)
        if source==CV:
            assert np.all(codes==np.where(active,np.where(tr["t"][::2,None]<3.,2,4),0))
        else:
            assert (codes==1).sum()==stamp["network_packets"]
        rec.update(net=int(np.sum(codes==1)),history=int(np.sum(codes==2)),invalid=int(np.sum(codes==3)),
                   cv=int(np.sum(codes==4)),other=int(np.sum(codes==5)))
        rec["cold_motion"]=geo.history_hashes({k:v[tr["t"]<3.] for k,v in tr.items()})[0]
    return q,rec,g


def audit(scene,i,manifests):
    cases={s:collect(s,d,scene,i,manifests) for s,d in paths(scene,i).items()}
    cfg=cases[P2][0]
    online=dict(cfg,scheduled_oracle=False,prediction_mode=0,input_profile="mgs_pipe_v1",oracle_fill=False)
    for s in (CV,OLD,NEW):
        assert cases[s][0]==online,(scene,i,s,"configuration mismatch")
    new=cases[NEW][1]
    r={"场景":scene,"序号":i,"种子":cfg["seed"],"四源场景及控制参数匹配":1,
       "四源周车逐帧一致":int(len({z[1]["actor_history_sha256"] for z in cases.values()})==1),
       "三种外部输入冷启动运动一致":int(len({cases[s][1]["cold_motion"] for s in (CV,OLD,NEW)})==1)}
    for s in NAMES:
        b=cases[s][1]
        r[s+"_实际触发_s"]=b["trigger"]
        r[s+"_样本数"]=b["samples"]
        if s==NEW:
            continue
        a=geo.compare(cases[s][2],cases[NEW][2])
        r["新模型对"+s+"_周车轨迹一致"]=int(b["actor_history_sha256"]==new["actor_history_sha256"])
        r["新模型对"+s+"_横向RMS_m"]=a["y_rms_m"]
        r["新模型对"+s+"_同行驶路线"]=a["same_route"]
        r["新模型对"+s+"_最大换道时差_s"]=a["lc_dt_max_s"]
        r["新模型减"+s+"_净距_m"]=a["gap_diff_m"]
        r["新模型对"+s+"_净距变化_pct"]=a["gap_pct"]
        r["新模型减"+s+"_最低TTC_s"]=a["ttc_diff_s"]
        r["新模型对"+s+"_均速变化_pct"]=a["speed_pct"]
        r["新模型对"+s+"_加加速度变化_pct"]=a["jerk_pct"]
    return [v[1] for v in cases.values()],r


def detail(b):
    r={"场景":b["scene"],"序号":b["run"],"种子":b["seed"],"预测来源":b["source"],
       "时长_s":b["t_end"],"实际触发_s":b["trigger"],"最近周车槽":b["closest_slot"],
       "最近时刻_s":b["closest_s"],"首次碰撞_s":b["first_collision_s"],
       "首次故障停车_s":b["first_fault_s"],"越线时刻_s":b["lane_times_s"],"实驶路线":b["lane_route"]}
    r.update({k:int(bool(b[v])) for k,v in FLAGS.items()})
    r.update({k:b.get(v) for k,v in MEANS.items()})
    r.update({"BR完整超越_s":b.get("lead_pass_complete_s"),"周车最小净距_m":b["bg_min_m"],
              "故障停车帧":b["fault_stop_frames"],"求解非零帧":b["solver_nonzero"],
              "已用模型包":b.get("net"),"历史不足包":b.get("history"),"无效预测包":b.get("invalid"),
              "匀速对照包":b.get("cv"),"其他回退包":b.get("other"),
              "周车轨迹SHA256":b["actor_history_sha256"],"自车运动SHA256":b["motion_sha256"],
              "模型SHA256":b["checkpoint"],"程序SHA256":b["runner"],"相对结果根目录":b["origin"]})
    return r


def summarize(label,kind,v):
    gaps=[b["min_gap_m"] for b in v]
    z={"场景":label,"预测来源":kind,"试验数":len(v),"种子数":len({b["seed"] for b in v}),
       "不同自车轨迹数":len({b["motion_sha256"] for b in v})}
    z.update({k+"数":sum(bool(b[key]) for b in v) for k,key in FLAGS.items()})
    z.update({k:nonempty_mean(v,key) for k,key in MEANS.items()})
    z.update({"净距样本标准差_m":stdev(gaps) if len(v)>1 else None,"最差净距_m":min(gaps),
              "最差TTC_s":min(b["min_ttc_s"] for b in v),
              "成功子集净距_m":nonempty_mean([r for r in v if r["success"]],"min_gap_m"),
              "有效THW组数":sum(b["min_thw_s"] is not None for b in v),
              "BR超越原前车组数":sum(b.get("lead_pass_complete_s") is not None for b in v) if label=="BR-02" else None})
    return z


def report(records,pairs,tables):
    index={(r["场景"],r["预测来源"]):r for r in tables}
    def line(label):
        return [index[label,k] for k in NAMES]
    def show(group,field,digits=3):
        return " / ".join(f'{r[field]:.{digits}f}' for r in group)
    a=line("全部")
    n=len(pairs)
    same=sum(r["四源周车逐帧一致"] for r in pairs)
    cold=sum(r["三种外部输入冷启动运动一致"] for r in pairs)
    lines=["# 六维 MGS 与三种预测来源的联合闭环对照","",
           f"新六维 MGS 成功 **{a[-1]['成功数']}/{n}**，碰撞 {a[-1]['车体碰撞数']} 次，故障停车 {a[-1]['故障停车数']} 次。"
           f"同一批种子下，冻结 P2、独立匀速、旧 MGS 的成功数分别为 {show(a[:3],'成功数',0)}。"
           "碰撞与故障停车可能出现在同一次试验中。","",
           "每格按 **冻结 P2 / 独立匀速 / 旧 MGS / 新六维 MGS** 排列。各项均保留失败试验。净距、最低 TTC 和均速先按每次运行计算，再在组内等权平均。","",
           "| 场景 | 每源组数 | 成功数 | 平均最小净距 m | 平均最低 TTC s | 均速 km/h |",
           "|---|---:|---|---|---|---|"]
    for label,scenes in GROUPS:
        if (label,NEW) not in index:
            continue
        group=line(label)
        lines.append(f"| {label} | {group[-1]['试验数']} | {show(group,'成功数',0)} | {show(group,'最小净距_m')} | "
                     f"{show(group,'最低TTC_s')} | {show(group,'平均车速_kmh',2)} |")
    lines+=["","## 重点工况",""]
    if ("CI-7",NEW) in index:
        g=line("CI-7")
        new=g[-1]
        lines.append(f"- **极限 CI-7** 新模型 {new['成功数']}/{new['试验数']} 成功，"
                     f"最差净距 {new['最差净距_m']:.3f} m，故障停车 {new['故障停车数']} 次，"
                     f"碰撞 {new['车体碰撞数']} 次。相较冻结联合，平均最小净距变化 "
                     f"{new['最小净距_m']-g[0]['最小净距_m']:+.3f} m。"
                     "原 15% 目标以同一预测输入的第三章单独为分母。四组均为联合控制，不能据此确认新预测输入下也达到该目标。")
    if ("BR-02",NEW) in index:
        g=line("BR-02")
        new=g[-1]
        lines.append(f"- **标准 BR-02** 四种来源前 8 s 与原前车的最小净距均值为 {show(g,'BR前8秒原前车净距_m')} m，"
                     f"完整超车次数为 {show(g,'BR超越原前车组数',0)}。"
                     f"新模型 TET 均值 {new['TET_s']:.3f} s，故障停车 {new['故障停车数']} 次。"
                     "全程最近车辆可由原前车变为侧车，前向跟驰与后程超车应分开解释。")
    if ("常规六场景",NEW) in index:
        g=line("常规六场景")
        new=g[-1]
        regular=[r for r in pairs if r["场景"] in geo.REGULAR]
        lines.append(f"- **常规六场景** 新模型 {new['成功数']}/{new['试验数']} 成功。相较冻结 P2，"
                     f"{sum(p['新模型减冻结P2_净距_m']<0 for p in regular)} 组净距下降，"
                     f"{sum(p['新模型对冻结P2_同行驶路线']==0 for p in regular)} 组越线路线不同，"
                     f"横向轨迹 RMS 差的最大值为 {max(p['新模型对冻结P2_横向RMS_m'] for p in regular):.3f} m。"
                     f"新模型与冻结 P2 的纵向加加速度 RMS 均值分别为 {new['纵向加加速度RMS_mps3']:.3f} 与 {g[0]['纵向加加速度RMS_mps3']:.3f} m/s³。")
    failed=[r for r in records if r["source"]==NEW and not r["success"]]
    if failed:
        lines+=["","### 新模型未通过的试验","","| 场景 | 种子 | 首次碰撞 s | 首次故障停车 s | 其他失败条件 |",
                "|---|---:|---:|---:|---|"]
        for r in failed:
            fmt=lambda v:"—" if v is None else f"{v:.3f}"
            other=[label for label,key in (("越界","offroad"),("提前终止","stopped_early")) if r[key]]
            if r["solver_attempts"]==0 or r["infeasible_ratio"]>=.05:
                other.append("求解条件未满足")
            lines.append(f"| {r['scene']} | {r['seed']} | {fmt(r['first_collision_s'])} | {fmt(r['first_fault_s'])} | {'、'.join(other) or '—'} |")
    lines+=["","## 可比范围","",
            f"四种来源按场景、实际种子、初态、周车脚本及控制配置配对。四源 25 ms 周车状态逐帧一致 {same}/{n} 组。"
            f"两版 MGS 和独立匀速在前 3 s 实测自车状态与控制一致 {cold}/{n} 组。"
            "相同的距离触发规则可能因自车速度不同而改变切入时刻。轨迹比较限于日志保存精度。","",
            "冻结 P2 沿用各场景原预测来源，常规六场景和 BR-02 可利用脚本，CI-7 使用现态递推，S1、S5 使用占位 LSTM。"
            "其余三源使用同一外部接口，关闭脚本预测。独立匀速为单独闭环运行。S1 等重复轨迹不视为独立泛化样本。"
            "最低 TTC 上限为 10 s，TET 统计 TTC 低于 2 s 的累计时间。","",
            "[四源指标](四源联合指标.csv) · [逐次明细](四源逐次明细.csv) · [种子与轨迹核验](四源配对核验.csv)",""]
    return "\n".join(lines)


def main(check=False,partial=False):
    assert __debug__
    jobs=[(s,i) for s in geo.SCENES for i in range(1,4)]
    ready=[(s,i) for s,i in jobs if (paths(s,i)[NEW]/"verified.json").is_file()]
    if not partial and len(ready)!=len(jobs):
        raise RuntimeError(("Incomplete new batch",[job for job in jobs if job not in ready]))
    if not ready:
        print("No verified new cases.")
        return
    manifests={k:load(d/"manifest.json") for k,d in ((P2,BASE),(OLD,PRIOR),(NEW,HERE))}
    assert manifests[P2]["runner_sha256"]==manifests[NEW]["p2"]==manifests[OLD]["p2"]
    assert manifests[NEW]["runner"]==manifests[OLD]["runner"]
    assert manifests[NEW]["model"]!=manifests[OLD]["model"]
    records,pairs,tables=[],[],[]
    for scene,i in ready:
        group,row=audit(scene,i,manifests)
        records.extend(group)
        pairs.append(row)
    for label,scenes in GROUPS:
        groups=[[r for r in records if r["scene"] in scenes and r["source"]==kind] for kind in NAMES]
        if not groups[0]:
            continue
        assert len({tuple((r["scene"],r["run"],r["seed"]) for r in g) for g in groups})==1
        block=[summarize(label,src,v) for src,v in zip(NAMES,groups)]
        for r in block:
            r["相对冻结P2净距变化_pct"]=ratio(r["最小净距_m"],block[0]["最小净距_m"])
            r["相对旧MGS净距变化_pct"]=ratio(r["最小净距_m"],block[2]["最小净距_m"])
        tables.extend(block)
        print(label, [r["成功数"] for r in block], [round(r["最小净距_m"],5) for r in block])
    md=report(records,pairs,tables)
    if not check:
        write("四源联合指标.csv",tables)
        write("四源逐次明细.csv",[detail(v) for v in records])
        write("四源配对核验.csv",pairs)
        (HERE/"四源对照.md").write_text(md,encoding="utf-8")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true",help="Check without writing reports")
    parser.add_argument("--partial",action="store_true",help="Allow a partial new matrix")
    opts=parser.parse_args()
    main(opts.check,opts.partial)
