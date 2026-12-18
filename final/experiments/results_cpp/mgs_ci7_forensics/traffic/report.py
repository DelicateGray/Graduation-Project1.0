"""Summarise train-only highD observations; read three CI-7 P2 case logs for geometry."""
from extract_train import HERE,TRAIN,HASH,read,sha,require,savecsv,np,pd
import csv

def stats(label,frame,tag="c",limit=.5,metric="dv_mps"):
    v=frame[tag+"_"+metric].dropna()
    n=len(v)
    require(n>0, label)
    count=lambda q:int(np.count_nonzero(q))
    de,up=count(v<=-limit),count(v>=limit)
    row={"分组":label,"主体":"切入车" if tag=="c" else "后车","速度差字段":metric,
         "阈值_mps":limit,"事件数":n,"减速":de,"变化小":n-de-up,"加速":up,
         "减速_pct":round(100*de/n,3),"变化小_pct":round(100*(n-de-up)/n,3),
         "加速_pct":round(100*up/n,3),"速度变化中位数_mps":round(v.median(),4),
         "速度变化25分位_mps":round(v.quantile(.25),4),"速度变化75分位_mps":round(v.quantile(.75),4)}
    if metric=="dv_mps":
        row["净速度下降_不设阈值"]=count(v<0)
        row["换道帧纵向加速度为负"]=count(frame[tag+"_ax0_mps2"]<0)
        row["窗内出现负纵向加速度"]=count(frame[tag+"_min_ax_mps2"]<0)
        row["全窗纵速极差小于0.1mps"]=count(frame[tag+"_speed_span_mps"]<.1)
        row["全窗纵向加速度非负且纵速逐帧不降且净增至少0.5mps"]=count(
            (frame[tag+"_min_ax_mps2"]>=0)&(frame[tag+"_min_step_mps"]>=0)&(v>=.5))
    return row

def ci():
    logs=[]
    for seed in range(1,4):
        folder=HERE.parents[1]/"p2_matrix_1216/runs/CI-7"/str(seed)/"joint_k2"
        ev=read(folder/"verified.json")
        scenario=read(folder/"scenario.json")
        trajectory="traj/"+scenario["case"]+".csv"
        for name in [trajectory,"metrics_ch5kernel_carsim.csv","scenario.json"]:
            require(sha((folder/name).read_bytes())==ev["hashes"][name],name)
        actor=scenario["actors"][0]
        frame=pd.read_csv(folder/trajectory)
        info=pd.read_csv(folder/"metrics_ch5kernel_carsim.csv").iloc[0]
        k=np.flatnonzero(frame.a1_y.values<=1.75)[0]
        trig=int(round(info.cutin_t*40))
        use=frame.iloc[trig]; crossing=frame.iloc[k]
        require(abs(actor["v0"]*3.6-40)<1e-9 and not actor["speed_events"] and actor["d0"]==13 and
                np.allclose(frame.a1_vx,actor["v0"],atol=5.1e-5,rtol=0),scenario["case"])
        logs.append({"试验":seed,"种子":scenario["seed"],"切入车初速_kmh":round(actor["v0"]*3.6,4),
            "主车初速_kmh":round(scenario["ego_v0_mps"]*3.6,4),"触发_s":info.cutin_t,
            "触发主车车身纵速_kmh":round(use.ego_vx*3.6,4),
            "触发中心差_m":round(use.a1_x-use.ego_x,4),"触发后延迟_s":actor["delay_s"],
            "越线_s":crossing.t,"越线中心差_m":round(crossing.a1_x-crossing.ego_x,4),
            "越线主车横向位置_m":crossing.ego_y,"横向峰速_mps":frame.a1_vy.abs().max(),
            "换道时长_s":actor["t_lc_s"],"轨迹SHA256":ev["hashes"][trajectory]})
    savecsv("CI-7触发与越线.csv",logs)
    return logs

def main():
    a=read(HERE/"train_sources.json")
    b=read(HERE/"pre_entry_sources.json")
    require(a["train"]==TRAIN and a["split_sha256"]==HASH and len(a["inputs"])==144,"Split")
    for file,ref in [("extract_train.py",a["script_sha256"]),("train_events.csv",a["events_sha256"]),
                     ("train_counts.csv",a["counts_sha256"]),("pre_entry.py",b["script_sha256"]),
                     ("pre_entry.csv",b["events_sha256"]),("train_sources.json",b["train_sources_sha256"])]:
        require(sha((HERE/file).read_bytes())==ref,file)
    all_lc=pd.read_csv(HERE/"train_events.csv")
    require(set(all_lc.record)==set(TRAIN) and not all_lc.duplicated(["record","cutter","frame"]).any(),"Events")
    p=all_lc[all_lc.pair==1]
    t=pd.read_csv(HERE/"train_counts.csv").sum()
    require(len(p)==t.pair and len(all_lc)==t.stable_entry,"Totals")
    close=p.closing_pre_kmh.between(15,25)
    slow=(p.c_pre_mps*3.6).between(30,50)
    right=p.move=="right"
    groups=[("全部确认切入",p),("向右切入",p[right]),("向左切入",p[~right]),
        ("双方为小客车",p[(p.cutter_type=="Car")&(p.rear_type=="Car")]),
        ("切入车不高于60 km/h",p[p.c_pre_mps*3.6<=60]),
        ("切入车30至50 km/h",p[slow]),("后车不快于切入车",p[p.closing_pre_kmh<=0]),
        ("后车快10 km/h或以上",p[p.closing_pre_kmh>=10]),("后车快15至25 km/h",p[close]),
        ("后车快15至25 km/h且向右",p[close&right]),("后车快15至25 km/h且向左",p[close&~right]),
        ("切入车30至50且后车快15至25 km/h",p[close&slow]),("越线后关系持续至少0.4 s",p[p.persistent==1])]
    result=[stats(name,frame,tag) for name,frame in groups for tag in "cb"]
    result+=[stats("不限后车的相邻换道",all_lc)]
    for val in (.2,1.0):
        result.extend(stats("阈值敏感性",p,tag,val) for tag in "cb")
    for k,tag in [("dv_pre_mps","越线前1秒"),("dv_post_mps","越线后1秒"),
                  ("dv_smoothed_mps","端点各5帧均值"),("dv44_mps","前后各1.76秒且两车稳定")]:
        result.extend(stats(tag,p,role,.5,k) for role in "cb")
    savecsv("分组与敏感性.csv",result)
    cuts=lambda d:np.where(d<=-.5,"减速",np.where(d>=.5,"加速","变化小"))
    grid=[]
    for name,frame in groups:
        for cat in ["减速","变化小","加速"]:
            rows=frame[cuts(frame.c_dv_mps)==cat]
            grid.append({"分组":name,"切入车":cat,"次数":len(rows),**{"后车"+k:int(sum(cuts(rows.b_dv_mps)==k)) for k in ["减速","变化小","加速"]}})
    savecsv("切入车与后车交叉.csv",grid)
    # Independent match before the manoeuvre, including cars which later evade.
    long=pd.read_csv(HERE/"pre_entry.csv")
    require(set(long.record)==set(TRAIN),"Pre-entry recordings")
    early=long[long.rear_pre_id>0]
    speed=early.c_pre_kmh.between(30,50)&early.b_pre_kmh.between(50,70)
    relative=early.closing_pre_kmh.between(15,25)
    distance=early.pre_center_m.between(8,18)
    matching=[]
    for label,q in [("找到最近后车",early),("两车速度",early[speed]),("两车速度和速度差",early[speed&relative]),
                   ("两车速度、速度差与中心差",early[speed&relative&distance]),
                   ("只限速度差和中心差",early[relative&distance]),
                   ("只限速度差和中心差且向右",early[relative&distance&(early.move=="right")])]:
        matching.append({"筛选":label,"事件数":len(q),"向右":int(sum(q.move=="right")),
                         "最小中心差_m":q.pre_center_m.min() if len(q) else "",
                         "最大中心差_m":q.pre_center_m.max() if len(q) else "",
                         "切入车减速":int(sum(q.c_dv44_mps<=-.5)),"切入车变化小":int(sum(q.c_dv44_mps.abs()<.5)),
                         "切入车加速":int(sum(q.c_dv44_mps>=.5))})
    savecsv("CI-7相近条件.csv",matching)
    early[speed&relative].to_csv(HERE/"CI-7近速案例.csv",encoding="utf-8-sig",index=False)
    ci_log=ci()
    # Short source check of the two examples quoted in the note.
    examples=p[((p.record==12)&(p.frame==10786)&(p.cutter==1301))|
               ((p.record==8)&(p.frame==6092)&(p.cutter==351))|
               ((p.record==26)&(p.frame==16863)&(p.cutter==1624))]
    require(len(examples)==3,"Examples")
    examples.to_csv(HERE/"代表事件.csv",encoding="utf-8-sig",index=False)
    report(result,matching,ci_log,long,p,t)

def report(result,matching,logs,long,p,t):
    vlat=long.c_ay_signfree_peak_vlat_mps
    def tri(row):
        return f"{row['减速']:,} / {row['变化小']:,} / {row['加速']:,}"
    lines=["# 车辆切入时一定会减速吗？","",
        "**不一定。** 训练录制中有 7,199 次能在越线时明确配到目标车道后车的切入。"
        "切入车在越线前后各 1 秒的纵速净降至少 0.5 m/s 占 22.1%，变化幅度小于该值占 52.9%，净增至少 0.5 m/s 占 25.1%。"
        "其中 1,752 次切入车记录的纵速逐帧不降，纵向加速度每帧非负且净增至少 0.5 m/s。"
        "另有 534 次全窗纵速极差小于 0.1 m/s。真实记录同时支持加速、近匀速和减速切入。","",
        "判断是否减速取决于时间范围和定义。把任意微小净下降都算入时有 3,516 次（48.8%），"
        "越线单帧纵向加速度为负有 3,525 次（49.0%），全窗任一帧出现负值有 4,122 次（57.3%）。"
        "净变化小仍可能先减后加。highD 观测不到制动踏板操作，以下只讨论纵向运动。","",
        "## 切入车与后车分别统计","",
        "每个数字组合依次为**减速 / 变化小 / 加速**的事件数。分组速度取越线前 1 s，速度差为目标车道后车减切入车，单位 km/h。两列来自同一批事件。分组可重叠。","",
        "| 条件 | 事件数 | 切入车 | 后车 |","|---|---:|---:|---:|"]
    for i in range(0,26,2):
        r,s=result[i:i+2]
        lines.append(f"| {r['分组']} | {r['事件数']:,} | {tri(r)} | {tri(s)} |")
    lines+=["","若后车快 15 至 25 km/h，切入车减速 51/550，后车减速 267/550。"
        "该组有 532 次向左、18 次向右。与 CI-7 同方向的 18 次中，3 次切入车减速，12 次后车减速。"
        "不能将后车的速度响应归到切入车，也不能用这一小组估计 CI-7 的行为概率。","",
        "## 可核查的原始事件","",
        "- 录制 12 的第 10,786 帧，小客车 1301 向右切入，纵速从 9.84 升至 14.05 m/s，"
        "窗内最低纵向加速度仍为 +1.28 m/s²。后车 1328 从 16.70 升至 16.72 m/s。越线前 1 s 两车纵向中心差为 51.595 m。","",
        "- 录制 08 的第 6,092 帧，小客车 351 向右切入，后车 353 在越线前 1 s 快 19.26 km/h，"
        "切入车全窗纵速极差仅 0.04 m/s。","",
        "- 录制 26 的第 16,863 帧，车辆 1624 向左切入，前后纵速从 11.29 升至 11.82 m/s，"
        "后车 1652 从 17.07 降至 14.93 m/s。越线时中心差 40.64 m。"
        "三例都可从[代表事件](代表事件.csv)追溯，均不等同于 CI-7 的小间距工况。","",
        "## CI-7 能匹配到什么程度","",
        f"冻结 P2 的三个种子中，切入车初速 40 km/h，自车初速 60 km/h，触发时自车车身纵速约 {logs[0]['触发主车车身纵速_kmh']:.2f} km/h，"
        f"纵向中心差约 {logs[0]['触发中心差_m']:.3f} m。13 m 是触发中心差。"
        f"切入车中心越过 y=1.75 m 时，纵向中心差仅为 {min(q['越线中心差_m'] for q in logs):.2f}–{max(q['越线中心差_m'] for q in logs):.2f} m，"
        "而此时自车已向右避让。车身纵向投影有重叠不等于两车碰撞，中心差不能当作车体净距。","",
        "为避免只选中越线后仍留在原车道的后车，另取切入车前后各 44 帧车道稳定的长窗。"
        f"共 {len(long):,} 次。在越线前 1.76 s，从目标车道同向、中心在切入车后方的车辆里取最近者，之后允许后车变道或超越。"
        "这是对 3.5 s 脚本换道半程的近似时点，未判定 highD 实际横移起点，也未计入 CI-7 触发后延迟。"
        "以下均为描述性匹配，切入车 30–50、后车 50–70、后车快 15–25 km/h，纵向中心差 8–18 m，含边界。","",
        "| 条件 | 次数 | 向右次数 |","|---|---:|---:|"]
    lines.extend(f"| {r['筛选']} | {r['事件数']:,} | {r['向右']} |" for r in matching)
    lines+=["","两车速度和速度差都相近的 4 次均向左，早期中心差 27.035–50.510 m。"
        "再限制中心差后没有同时匹配的事件。仅按速度差与中心差筛选所得的 2 次也均向左。"
        "这说明这批录制难以覆盖 CI-7，未找到匹配不表示真实道路上不存在。","",
        f"在 {len(long):,} 个长窗中，横向速度绝对值峰值的中位数为 {vlat.median():.2f} m/s，"
        f"第 99 百分位为 {vlat.quantile(.99):.2f} m/s。CI-7 横向峰速约 1.875 m/s，"
        f"仅 {int((vlat>=1.875).sum())} 个长窗达到该数值。该对照还受实测轨迹平滑及窗口长度影响。","",
        "## 仿真建议","",
        "保留 CI-7 原有纵向匀速作为压力基线，另外设置切入车加速和减速两个分支。"
        "若要隔离纵向运动影响，三种分支可在同一触发时刻和相同横移曲线下，分别施加 +0.5、0、−0.5 m/s² 持续 2 s，"
        "对应净速差 +1、0、−1 m/s。此为敏感性设计，未从让行概率标定。"
        "分别记录触发、越线及最近接近时刻的中心差、净距、TTC、自车制动和转向。"
        "如需更接近实测的工况，另选训练记录作完整轨迹回放，避免把大间距事件的速度变化直接移植到 13 m 场景。","",
        "## 口径和局限","",
        f"只使用 hd_causal_v1_s42 的 48 个训练录制编号。逐一核对 144 个 highD 原始 CSV 的 SHA-256。"
        f"计 {int(t.vehicles):,} 条车轨、{int(t.transitions):,} 次 laneId 变化、{int(t.adjacent):,} 次相邻有效车道变化。"
        "以首个新车道帧为 0，要求此前 25 帧连续属于原车道，随后含 0 的 26 帧连续属于目标车道。"
        "主表从 9,755 次稳定换道里选取同向 followingId 指向目标车道后车，后车在 0 帧的 precedingId 首次相对上一帧变为切入车，"
        "两车前后各 1 s 完整，后车持续在目标车道，越线时纵向中心差大于两车半长和。"
        "这会漏掉提前避让、并排和未完成的尝试，故另作早期后车匹配。","",
        "按 drivingDirection 转换 xVelocity 和 xAcceleration 的正负方向。纵向中心取 x + width/2，车道左右按行驶方向判定。"
        "主指标为 v(+1 s) − v(−1 s)。阈值 ±0.5 m/s 只用于描述，不代表法规或经验制动界线。"
        "原始记录按 25 Hz 统计，未将训练缓存 5 Hz 滑窗重复计数。"
        f"主表 {len(p):,} 个事件来自 {len(p[['record','cutter']].drop_duplicates()):,} 个不同的录制与切入车组合，"
        f"其中 {int((p.location==1).sum()):,} 次来自地点 1。抽样偏向特定路段，事件未必独立。"
        "未读取验证、独立测试轨迹或测试标签。原始 CSV 含轨迹估计及量化误差。","",
        "复核时在本目录按顺序运行 `python -B extract_train.py`、`python -B pre_entry.py`、`python -B report.py`。"
        "统计脚本只读取已存档的三组 CI-7 数据，未启动仿真。","",
        "[训练来源校验](train_sources.json) · [事件明细](train_events.csv) · [逐录制筛选](train_counts.csv) · "
        "[分组与阈值敏感性](分组与敏感性.csv) · [双方交叉表](切入车与后车交叉.csv) · "
        "[越线前匹配明细](pre_entry.csv) · [CI-7 条件匹配](CI-7相近条件.csv) · [近速样本](CI-7近速案例.csv) · "
        "[CI-7 触发与越线](CI-7触发与越线.csv)",""]
    (HERE/"highD切入实测分析.md").write_text("\n".join(lines),encoding="utf8")

if __name__=="__main__":main()
