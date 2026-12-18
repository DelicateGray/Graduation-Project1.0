"""从历史运行记录复算第三至第五章独立实验。仅读取 ZIP，无需 CarSim 或训练数据。"""
import argparse
from collections import Counter, defaultdict
import csv
from hashlib import sha256
import io
import json
from math import isclose
from pathlib import Path
import re
from statistics import mean
from struct import Struct
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
PREFIX = "final/experiments/results_cpp/"
DEF = "defense_ppt30_20261203"
TIME = "ch3_time_kernel_scale_20261204"
L0 = "ch3_lookahead_l0l1_20261208"
ABL = "ablation_carsim_1215"
OPT = "ci_br_opt_1215"
ADAPT = "mgs_adaptive_s42"
NEW = "mgs_newseed_s42"
CI = "mgs_ci7_forensics"
NET = "mgs_hd_causal_v1_s42"
FAIR = "mpc_fair_1218"
SIX = ("CI-01", "CO-01", "LC-01", "DN-01", "BS-01", "CH-01")
FOUR = ("CI-7", "BR-02", "S5-mixed", "LC-01")
NEW_IDS = (70689, 54101, 23332)
KEYS = ("min_gap_m", "min_ttc_s", "tet_s", "v_mean_kmh", "jerk_rms")
MOTION = "t ego_x ego_y ego_yaw ego_vx ego_vy ego_r delta_rad T_fl T_fr T_rl T_rr control_source".split()


def check(condition, detail):
    if not condition:
        raise ValueError("复核未通过 " + str(detail))


def close(a, b, detail, tol=1e-8):
    check(isclose(float(a), float(b), rel_tol=1e-9, abs_tol=tol), (detail, a, b))


def key(path):
    # 历史表内 G 盘绝对路径只取 results_cpp 之后的部分。禁止访问原工作盘。
    return str(path).replace("\\", "/").split("results_cpp/")[-1].strip("/")


def digest(data):
    return sha256(data).hexdigest()


class Source:
    def __init__(self, studies, main):
        self.z = studies
        self.main = main
        meta = json.loads(studies.read("STUDIES.json"))
        self.index = meta["files"]
        check(meta["schema"] == 1 and len(studies.infolist()) == len(self.index)+1
              and set(studies.namelist()) == set(self.index) | {"STUDIES.json"}, "压缩包清单")
        self.visited = set()
        self.shared = {}
        main_index = self.js("chapters_qp_1218/index.json")
        check(len(main_index) == len(meta["aliases"]) == 180, "主档映射数")
        for item in main_index:
            path, name = key(item["path"]), item["case"]
            check(meta["aliases"][PREFIX+path] == name, name)
            if item["reuse"]:
                self.shared[path] = (name, item["archive_sha256"])
        self.uses = {}
        self.metrics = {}
        for name in self.index:
            if name.startswith(PREFIX) and re.search(r"/metrics_\w+_(?:carsim|bicycle)\.csv$", name):
                folder, file = name[len(PREFIX):].rsplit("/", 1)
                self.metrics[folder] = file

    def historical(self, member):
        b = self.z.read(member)
        ref = self.index[member]
        check(len(b) == ref["bytes"] and digest(b) == ref["sha256"], member)
        self.visited.add(member)
        return b

    def data(self, path):
        path = key(path)
        if PREFIX+path in self.index:
            return self.historical(PREFIX+path)
        folder = path.split("/traj/")[0] if "/traj/" in path else path.rsplit("/", 1)[0]
        if folder not in self.shared:
            raise FileNotFoundError("归档无此文件 " + path)
        case, stamp = self.shared[folder]
        if case not in self.uses:
            raw = self.main.read(case+"/verified.json")
            check(digest(raw) == stamp, case)
            self.uses[case] = json.loads(raw)["files"]
        file = path[len(folder)+1:]
        b = self.main.read(case+"/"+file)
        check(digest(b) == (stamp if file == "verified.json" else self.uses[case][file]), path)
        return b

    def js(self, path):
        return json.loads(self.data(path).decode("utf-8-sig"))

    def rows(self, path):
        return list(csv.DictReader(io.StringIO(self.data(path).decode("utf-8-sig"))))

    def metric(self, folder, expect=None):
        folder = key(folder)
        file = self.metrics.get(folder, "metrics_ch5kernel_carsim.csv")
        r, = self.rows(folder+"/"+file)
        check(int(r["metrics_valid"]) == 1 and int(r["error"]) == 0, folder)
        if expect:
            for field in ("success", "collision_obb", "offroad", "fault_stop_frames", *KEYS, "dx_m"):
                close(r[field], expect[field], (folder, field))
        return r

    def trace(self, folder, m):
        return self.rows(folder+"/traj/"+m["name"]+".csv")

    def full(self):
        for f in self.index:
            if f not in self.visited:
                self.historical(f)
        check(len(self.visited) == len(self.index), "文件覆盖")
        print(f"历史包全部 {len(self.visited):,} 个原始成员长度、SHA-256 和 ZIP CRC 通过。")


def motion(tr):
    """复刻 geometry_audit.py 的小端 float64 行序和正负零规范化。"""
    h = sha256((",".join(MOTION)+"\n").encode("ascii"))
    fmt = Struct("<13d")
    for row in tr:
        h.update(fmt.pack(*(float(row[k]) or 0.0 for k in MOTION)))
    return h.hexdigest()


def summary(group, items):
    good = sum(int(r["success"]) for r in items)
    hit = sum(int(r["collision_obb"]) for r in items)
    fault = sum(int(r["fault_stop_frames"]) > 0 for r in items)
    values = "  ".join(f"{mean(float(r[k]) for r in items):.6f}" for k in KEYS)
    print(f"  {group}  {good}/{len(items)}  {hit}碰撞  {fault}故停  {values}")


def independent(a):
    print("\n第三章  12 月 3 日 CarSim 30 秒独立对照")
    rows = a.rows(DEF+"/metrics.csv")
    groups = defaultdict(list)
    lookup = {}
    for suite, count in (("v2ch3", 36), ("v2base", 120)):
        tab = a.rows(f"{DEF}/manifests/{suite}.csv")
        check(len(tab) == count, suite)
        for rec in tab:
            lookup[suite, rec["name"]] = rec
    check(len(rows) == len(lookup) == 156, "独立对照")
    for r in rows:
        suite, name = r["suite"], r["name"]
        folder = f"{DEF}/runs/{suite}/{name}"
        cfg = lookup.pop((suite, name))
        st = a.js(folder+"/execution.json")
        m = a.metric(folder, r)
        check(st["verified"] and not st["returncode"] and st["name"] == m["name"] == name and
              cfg["scenario"] == m["scenario"] and cfg["method"] == m["method"] and
              float(cfg["stop_time_s"]) == float(m["t_end"]) == 30, folder)
        check(a.data(folder+"/traj/"+name+".csv").count(b"\n") in (1201, 1202), name)
        groups[suite, m["method"]].append(m)
    check(not lookup and len(groups) == 6, "独立对照覆盖")
    for (suite, meth), items in sorted(groups.items()):
        check(Counter(m["scenario"] for m in items) == Counter({s:3 if suite=="v2ch3" else 5 for s in SIX}), meth)
        summary(suite+" "+meth, items)


def time_kernel(a):
    # 由四种重放的原始日志提取首动作和完整序列，不重新运行规划器。
    print("\n第三章  12 月 4 日时空一致项")
    frames = a.rows(TIME+"/decision-frames.csv")
    tab = {(r["scene"], float(r["t"]), r["mode"]):r for r in frames}
    check(len(frames) == len(tab) == 1464, "快照")
    lookup = {}
    for scene in SIX:
        name = "CH3_"+scene+"_MCTS_run1"
        for mode in ("legacy", "zero", "spatial_raw", "current"):
            log = a.data(f"{TIME}/captures/{name}/replay_{mode}.log").decode(errors="replace")
            frames = defaultdict(dict)
            for line in log.splitlines():
                if not line.startswith(("[UCT]", "[MCTS]")):
                    continue
                d = dict(re.findall(r"(\w+)=([^ ]+)", line))
                frames[float(d["t"])].update(d)
            check(len(frames) == 61, (scene, mode))
            for t, obj in frames.items():
                rec = tab[scene,t,mode]
                seq = obj["actions"].replace(",", "")
                check(rec["status"] == obj["status"] == "feasible" and
                      obj["decision"] == rec["decision"] and seq == rec["sequence"], (name, mode, t))
                lookup[scene,t,mode] = (int(obj["decision"]), seq)
    for row in a.rows(TIME+"/decision-comparisons.csv"):
        group, left, right = row["group"], row["from_mode"], row["to_mode"]
        pairs = [(x,lookup[s,t,right]) for (s,t,m),x in lookup.items()
                 if m == left and group in ("all",s)]
        counts = [len(pairs), sum(x!=y for (x,_),(y,_) in pairs),
                  sum(x//3!=y//3 for (x,_),(y,_) in pairs),
                  sum(x!=y for (_,x),(_,y) in pairs)]
        check(counts == [int(row[k]) for k in ("n","first_changes","lateral_changes","sequence_changes")], row)
        if group == "all" and right == "current":
            print(f"  {left} → {right}  配对、首动作、横向、整序列  {counts}")


def l0(a):
    print("\n第三章  12 月 8 日 Bicycle，五档时间核与两项消融")
    group = {}
    treatments = ("map_only_off", "no_risk_reward")
    for mode in (*treatments, *("L0_tau_"+t for t in ("0","0p6","1p2","2","3"))):
        folder = "controls/"+mode if mode in treatments else "L0/"+mode[3:]
        samples = {}
        for scene in SIX:
            for i in range(1,4):
                d = f"{L0}/{folder}/CH3_{scene}_MCTS_run{i}"
                cfg = a.js(d+"/scenario.json")
                m = a.metric(d)
                check(m["scenario"] == scene and m["plant"] == "bicycle" and float(m["t_end"]) == 30, d)
                close(cfg["time_tau_s"], .6 if mode in treatments else mode[7:].replace("p","."), d, 1e-6)
                if mode in treatments:
                    check(a.js(d+"/control.json")["control"] == mode, d)
                tr = a.trace(d, m)
                actions = [int(x["plan_a0"]) for x in tr if x["replanned"] == "1"]
                check(len(tr) == 1201 and len(actions) == 61, d)
                samples[scene,i] = (cfg,m,actions)
        group[mode] = samples
    rows = a.rows(L0+"/controls/paired_summary.csv")
    check(len(rows) == 11, "消融配对数")
    for row in rows:
        test, control = row["treatment"], row["reference"]
        changes = Counter()
        for k,(c,m,act) in group[test].items():
            c0,m0,a0 = group[control][k]
            check(c["seed"] == c0["seed"] and c["actors"] == c0["actors"], (test, control, k))
            for field in ("min_gap_m","min_ttc_s","jerk_rms","v_mean_kmh","dx_m","lane_changes","success","collision_obb","offroad"):
                changes[field] += float(m[field])-float(m0[field])
            changes["actions"] += sum(i!=j for i,j in zip(act,a0))
            changes["lat"] += sum(i//3!=j//3 for i,j in zip(act,a0))
        check(changes.pop("actions") == int(row["changed_first_actions_out_of_1098"])
              and changes.pop("lat") == int(row["changed_lateral_actions_out_of_1098"]), (test,control))
        for k,v in changes.items():
            close(v/18,row["mean_diff_"+k], (test,control,k))
        if control == "L0_tau_0p6":
            print(" ",test,"相对 τ=0.6 的净距、行程、Jerk 均差",*(f"{changes[k]/18:+.6f}" for k in ("min_gap_m","dx_m","jerk_rms")))


def fourth(a):
    print("\n第四章  12 月 15 日固定参考与保护分级")
    details = a.rows(ABL+"/逐种子结果.csv")
    grouped = defaultdict(list)
    owners = {}
    sig = {}
    seeds = {}
    check(Counter(x["group"] for x in details) == {"main":72,"four":48,"layer":24}, "第四章样本")
    for r in details:
        d = key(r["path"])
        cfg, stamp = a.js(d+"/scenario.json"), a.js(d+"/verified.json")
        group, scene, arm, i = r["group"], r["scene"], r["arm"], r["run"]
        m = a.metric(d, r)
        check(cfg["seed"] == int(r["seed"]) and cfg["case"] == m["name"]
              and cfg["safety_stage"] == int(r["stage"]) and m["run_id"] == i, d)
        seed = (cfg["seed"],cfg["actors"])
        check(seeds.setdefault((scene,i),seed) == seed,d)
        exe = "NP76" if arm == "full_preview" else "NP40"
        check(stamp["exe"] == a.js(f"{ABL}/{group}_build.json")[exe], (d,exe))
        tr = a.trace(d,m)
        check(len(tr) == stamp["samples"] and sum(x["control_source"]=="4" for x in tr)
              == int(m["fault_stop_frames"]), d)
        if arm in ("ch4only","full_k2") and scene in ("CI-7","BR-02"):
            sig[scene,i,arm] = motion(tr)
        grouped[group,scene,arm].append(m)
        check((scene,i,arm) not in owners, d)
        owners[scene,i,arm] = d
    check(len(sig)==12 and all(sig[s,i,"ch4only"]==sig[s,i,"full_k2"]
                               for s in ("CI-7","BR-02") for i in "123"), "固定参考与第四章")
    tab = a.rows(ABL+"/按方法汇总.csv")
    check(len(tab)==len(grouped)==48, "汇总维度")
    for r in tab:
        k = r["group"],r["scene"],r["arm"]
        items = grouped.pop(k)
        check(len(items)==3 and len({x["run_id"] for x in items})==3,k)
        for field in ("success","collision_obb","offroad","fault_stop_frames"):
            close(sum(int(x[field]) for x in items),r[field],(k,field))
        for field in KEYS:
            close(mean(float(x[field]) for x in items),r[field],(k,field))
        if k[0] != "main":
            summary(k[1]+" "+k[2],items)
    print("  48 组八方法、24 组阶段 1/2、72 组历史跨章。对照第三阶段复用八方法中的记录。")
    for r in a.rows(OPT+"/means.csv"):
        g,ver = r["group"],r["version"]
        samples = []
        for i in "123":
            if ver=="base":
                scene,arm = {"cij":("CI-7","joint_k2"), "br4":("BR-02","ch4only")}[g]
                d = owners[scene,i,arm]
            else:
                d = f"{OPT}/{ver}/{g}/{i}"
            samples.append(a.metric(d))
        close(mean(float(x["min_gap_m"]) for x in samples),r["min_gap_m"],(g,ver))
        if g=="ci":
            summary("CI-7 后续 "+ver,samples)


def check_cn(a,r,path,indicator):
    folder = key(path)
    m = a.metric(folder)
    cfg = a.js(folder+"/scenario.json")
    check(m["scenario"] == r["场景"] and m["name"] == cfg["case"] and
          cfg["seed"] == int(r[indicator]),folder)
    for col,field in zip(("最小净距_m","最低TTC_s","TET_s","均速_kmh" if "均速_kmh" in r
                          else "平均车速_kmh","纵向加加速度RMS_mps3","成功","车体碰撞","越界"),
                         (*KEYS,"success","collision_obb","offroad")):
        close(m[field],r[col],(folder,field))
    check((int(m["fault_stop_frames"])>0)==bool(int(r["故障停车"])),folder)
    stamped = a.js(folder+"/verified.json")
    if "files" in stamped:
        check(stamped["seed"] == cfg["seed"] and stamped["case"] == m["name"],folder)
    tr = a.trace(folder,m)
    h = motion(tr)
    check(h==r.get("自车运动控制指纹",r.get("自车运动SHA256")), (folder,h))
    return m,cfg,stamped,h


def sources(a):
    print("\n第五章  试验 A 原编号四种预测与试验 B 新编号两种策略")
    for new, file in [(False,ADAPT+"/自适应3秒版四方案逐次明细.csv"), (True,NEW+"/配对逐次指标.csv")]:
        grouped = defaultdict(list)
        cases = defaultdict(dict)
        by_seed = {}
        expected = ("lateral_only","history_3s") if new else ("冻结P2","六维MGS","全时段修正","低速3秒复验")
        for r in a.rows(file):
            d = key(r["相对结果根目录"])
            m,cfg,v,h = check_cn(a,r,d,"种子")
            label = r["预测来源"]
            rid = int(m["run_id"])
            scene = m["scenario"]
            ix = int(r["序号"])-1
            check(rid == (NEW_IDS[ix] if new else ix+1), d)
            if new:
                check(int(r["实际run_id"])==rid and v["intervention"] == label, d)
            k = (scene,rid)
            actor = (cfg["seed"],cfg["actors"])
            check(by_seed.setdefault(k,actor) == actor and label not in cases[k], d)
            cases[k][label] = (m,h,v)
            grouped[label].append(m)
        check(len(cases)==30 and all(set(t)==set(expected) for t in cases.values()),file)
        for label in expected:
            summary(label,grouped[label])
        ci = {label:mean(float(m["min_gap_m"]) for m in grouped[label] if m["scenario"]=="CI-7")
              for label in expected}
        if not new:
            ref = ci["冻结P2"]
            target = ci["低速3秒复验"]
            print(f"  原编号 CI-7  冻结 {ref:.6f} m，低速 3 秒复验 {target:.6f} m，变化 {target/ref-1:+.2%}")
            check({r["scenario"] for r in grouped["六维MGS"] if not int(r["success"])}=={"CI-7"},file)
        else:
            changed = []
            for k,t in cases.items():
                x,h,v = t["lateral_only"]
                y,h2,w = t["history_3s"]
                for field in KEYS[:3]:
                    close(x[field],y[field],(k,field))
                check(v["modes"][2]==0,k)
                if h!=h2:
                    changed.append((*k,w["modes"][2]))
            check(changed == [("BR-02",70689,92)], changed)
            ref = mean(float(a.metric(f"{NEW}/controls/CI-7/{i}/p2")["min_gap_m"]) for i in "123")
            target = ci["lateral_only"]
            print(f"  新编号 CI-7  冻结 {ref:.6f} m，仅横向触发 {target:.6f} m，变化 {target/ref-1:+.2%}")
            print("  30 对净距、TTC、TET 一致。运动指纹不同的场景、编号及低速修正包数",changed)


def forensic(a):
    print("\n第五章  CI-7 预测失效与干预")
    ref = {(x["variant"],x["arm"],int(x["seed"])):x for x in a.rows(CI+"/cases.csv")}
    check(len(ref)==27, "CI-7 诊断数")
    for row in a.rows(CI+"/results.csv"):
        variant,arm = row["variant"],row["arm"]
        sample = []
        for i in range(1,4):
            d = f"{NET}/runs/CI-7/{i}/joint_k2" if (variant,arm)==("base","raw") else f"{CI}/runs/{variant}/{arm}/{i}"
            m = a.metric(d)
            seed = a.js(d+"/scenario.json")["seed"]
            check(seed==6400+i,d)
            refrow = ref[variant,arm,seed]
            close(m["min_gap_m"], refrow["gap_m"], d)
            sample.append(m)
            if (variant,arm)!=("base","raw"):
                continue
            records = [x for x in a.rows(d+"/mgs_p2.csv") if x["slot"]=="1" and x["source"]=="mgs"]
            def back(r):
                seq = [float(r["obs_x"])]+[float(r["x"+str(j)]) for j in range(1,62)]
                return any(x>y for x,y in zip(seq,seq[1:]))
            first = next(float(r["t"]) for r in records if back(r))
            point = next(float(r["t"]) for r in records if float(r["x4"])<float(r["obs_x"]))
            close(first,refrow["t_first_neg_3p05"],d)
            close(point,refrow["t_first_neg_0p2"],d)
            tr = a.trace(d,m)
            step = next(float(x["t"]) for x in tr if x["replanned"]=="1" and x["plan_status"]=="6")
            close(step,refrow["first_plan6_s"],d)
            measured = next(float(r["x4"])-float(r["obs_x"]) for r in records if float(r["t"])==5.95)
            attr, = [r for r in a.rows(CI+"/network/attribution.csv") if int(r["seed"])==seed]
            close(measured,attr["measured_dx_m"],d,2e-4)
            print(f"  {seed}  3.05 s 内首见负段 {first:.2f} s，+0.2 s 首点倒退 {point:.2f} s，"
                  f"首次状态 6 为 {step:.2f} s，5.95 s 时首点纵移 {measured:.4f} m")
        for k,field in (("success","success"),("collision_obb","hit"),("offroad","offroad")):
            close(sum(int(m[k]) for m in sample),row[field],(variant,arm,field))
        close(mean(float(m["min_gap_m"]) for m in sample),row["avg_gap_m"],(variant,arm))
        if variant=="base":
            summary("原脚本 "+arm,sample)


def quadrants(a):
    print("\n第五章  试验 C  四场景配对成功数")
    matrix = defaultdict(dict)
    scripts = {}
    for row in a.rows(FAIR+"/六方案逐次指标.csv"):
        d = key(row["归档目录"])
        m,cfg,v,h = check_cn(a,row,d,"实际种子")
        g = row["组"]
        k = (row["场景"],int(row["编号"]))
        check(k[1]==int(m["run_id"]) and g not in matrix[k], (k,g))
        if g!="O":
            check(v["arm"]==g and a.js(d+"/command.json")["env"]["FAIR_ARM"]==g,d)
        script = (cfg["seed"],cfg["actors"],cfg["duration_s"],cfg["ego_v0_mps"])
        check(scripts.setdefault(k,script)==script,(k,g))
        matrix[k][g] = (int(m["success"]),h)
    check(set(matrix)=={(s,n) for s in FOUR for n in (1,2,3,*NEW_IDS)}, "四格种子覆盖")
    patterns = {(x["场景"],int(x["编号"])):x["组合"] for x in a.rows(FAIR+"/配对成功模式.csv")}
    check(set(patterns)==set(matrix),"成功模式覆盖")
    for k,t in matrix.items():
        check(set(t)==set("OFDCBJ") and t["O"][0]==t["F"][0]==t["D"][0], k)
        check(patterns[k]=="".join(str(t[g][0]) for g in "DCBJ"),k)
    print("  场景  O F D C B J  | J−B  J−C")
    for s in (*FOUR,"合计"):
        group = [t for (scene,_),t in matrix.items() if scene==s or s=="合计"]
        count = [sum(t[g][0] for t in group) for g in "OFDCBJ"]
        print(f"  {s}", *count, " | ",count[-1]-count[-2],count[-1]-count[3])
        if s=="合计":
            check(count == [7,7,7,16,15,24], count)
        else:
            ref, = [r for r in a.rows(FAIR+"/CBF与监督贡献分解.csv") if r["范围"]==s and r["指标"]=="成功"]
            close(count[-1]-count[-2],ref["增强监督下CBF"],s)
            close(count[-1]-count[3],ref["有CBF时监督"],s)
    matched = sum(t["F"][1]==t["D"][1] for t in matrix.values())
    check(matched==11,matched)
    print("  F 与 D 运动指纹一致",matched,"/ 24。按 D C B J 排列的成功模式",dict(Counter(patterns.values())))


def historical_tracking(a):
    print("\n第三章  六维 MGS 接入后、数值修正前的 60 次跟踪控制")
    cases = set()
    status = Counter()
    results = []
    for row in a.rows("mgs_lateral_6seed/三章逐次明细.csv"):
        if row["方法"]!="第三章单独":
            continue
        d = key(row["归档目录"])
        m,cfg,_,_ = check_cn(a,row,d,"实际种子")
        token = (m["scenario"],int(m["run_id"]))
        check(token not in cases and cfg["controller_mask"]==1,d)
        cases.add(token)
        results.append(m)
        calls = [line.split() for line in a.data(d+"/run.log").decode(errors="replace").splitlines()
                 if line.startswith("[RP_QP]")]
        check(len(calls)==int(row["原生QP调用"])==int(m["solver_attempts"]),d)
        check(all(x[2]=="1" for x in calls) and len(set(x[1] for x in calls))==len(calls),d)
        counted = Counter((int(x[3]),int(x[4])) for x in calls)
        check(counted[0,1]==int(row["最终接受但内层非零帧"]) and
              counted[4,2]==int(m["solver_nonzero"]), d)
        status.update(counted)
    check(len(cases)==60 and status==Counter({(0,1):53824,(4,2):17}),status)
    summary("数值修正前",results)
    print("  原生 QP 调用",sum(status.values()),"按外层、内层状态组合计数",dict(status))


def qp(a):
    print("\n第三章与第五章  CI-7 编号 1 的 QP 诊断")
    fields = ("t n outer hp it budget resumed refresh follow limit enabled risk stat eq ineq comp "
              "gtol btol dtol mtol mu lam peak bound peak_d bound_d stage row guard nc clip").split()
    rows = a.rows(FAIR+"/首帧与上限诊断.csv")
    check(len(rows)==11, "QP 隔离对照")
    for r in rows:
        g = r["组"]
        d = key(r["记录"])
        log = a.data(d+"/run.log").decode(errors="replace").splitlines()
        native = [line.split()[1:] for line in log if line.startswith("[RP_QP]")]
        entries = [dict(zip(fields,map(float,line.split()[1:]))) for line in log if line.startswith("[FAIR_QP]")]
        check(len(entries)==len(native)==int(r["原生QP调用"]), d)
        for raw,obs in zip(native,entries):
            check([float(x) for x in raw[:5]]==[obs[k] for k in fields[:5]], d)
            check(obs["budget"]==(100 if g=="V" else 50),d)
        cap = sum(x["hp"]==1 for x in entries)
        check(cap==int(r["触顶"]), d)
        comp = sum(x["comp"]>x["mtol"] and abs(x["bound"])>9e8 for x in entries)
        ineq = sum(x["ineq"]>x["dtol"] and abs(x["bound_d"])>9e8 for x in entries)
        check(comp==int(r["互补超限且峰值在大边界"]) and ineq==int(r["不等式超限且峰值在大边界"]),d)
        if g in ("old","mask","F","V"):
            print(f"  {g}  预算 {entries[0]['budget']:.0f}，触顶 {cap}/{len(entries)}，大边界互补超限 {comp}，不等式超限 {ineq}")
        if g=="V":
            peaks = [list(map(float,line.split()[1:])) for line in log if line.startswith("[PEAK]")]
            table = a.rows(FAIR+"/百次上限互补峰值.csv")
            check(len(peaks)==len(table)==len(entries), "百次上限峰值")
            for x,y in zip(peaks,table):
                close(abs(x[6]*x[7]-x[8]),x[9],d,1e-14)
                close(x[9],y["互补残差"],d,1e-14)
            check(peaks[0][2:4]==[0,261] and peaks[0][5]==1,d)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--chapter", choices=["3","4","5"], help="仅复核指定章节")
    parser.add_argument("--full", action="store_true", help="另校验历史 ZIP 每个原始成员的长度和 SHA-256")
    args = parser.parse_args()
    print("方法行依次为成功比、碰撞数、故停数、净距 m、最低 TTC s、TET s、均速 km/h、纵向 Jerk RMS m/s³")
    with ZipFile(ROOT/"evidence/chapter_studies.zip") as z, ZipFile(ROOT/"evidence/CarSim180.zip") as main_zip:
        a = Source(z,main_zip)
        if args.chapter in (None,"3"):
            independent(a)
            time_kernel(a)
            l0(a)
            historical_tracking(a)
        if args.chapter in (None,"4"):
            fourth(a)
        if args.chapter in (None,"5"):
            sources(a)
            forensic(a)
            quadrants(a)
        if args.chapter in (None,"3","5"):
            qp(a)
        print(f"\n复核通过。已读取 {len(a.visited):,} 个历史原始文件，按索引复用主档 {len(a.uses)} 个用例。")
        if args.full:
            a.full()


if __name__ == "__main__":
    main()
