"""Compare highD causal v1 s42 with the original MGS closed loops, no simulation.

python -B forecast_delta.py --complete   # produces both forecast_report.md and forecast_delta.md
python -B forecast_delta.py --self-test  # in-memory comparison of archived runs, no writes
"""
from forecast_errors import (HERE, REGULAR, SCENES, TARGETS, HORIZONS, collect,
                             publish, read, require, sha, np, pd)
from pathlib import Path
import argparse
import json

OLD=HERE.parent/"mgs_online_1216"
KEYS=["scene","run","seed","slot","seq","horizon_s"]
FLAGS=["same_target_now","same_target_history","same_truth","same_ids",
       "same_target","same_selected","same_raw"]
LABELS={"closed":"各自闭环","common":"同键","same_target":"目标历史和真值相同",
        "same_selected":"所选车辆历史、顺序和真值相同","same_raw":"全场历史和真值相同"}


def match(old,new):
    """Keep the full per-arm denominators, then verify each paired prefix.

    State contains validity, x, y, world vx, vy, length, width. Comparison uses
    every logged 50 ms observation, including ego, not rounded trajectory CSVs.
    """
    a,_,old_raw,info_a=old
    b,_,new_raw,info_b=new
    require(set(old_raw)==set(new_raw),"Different case sets")
    require(info_a["p2"]==info_b["p2"],"P2 build mismatch")
    require(info_a["runner"]==info_b["runner"],"Runner mismatch")
    for case in old_raw:
        require(old_raw[case][2]==new_raw[case][2],("Scenario or seed mismatch",case))
    both=a.merge(b,on=KEYS,how="inner",suffixes=("_old","_new"),validate="one_to_one",sort=False)
    require(len(both)>0,"No matched predictions")
    require((both.t_s_old==both.t_s_new).all() and (both.truth_t_s_old==both.truth_t_s_new).all(),
            "Time grid mismatch")
    flags={key:np.zeros(len(both),bool) for key in FLAGS}
    for case,ix in both.groupby(["scene","run"],sort=False).indices.items():
        s0,i0,_=old_raw[case]
        s1,i1,_=new_raw[case]
        n=min(len(s0),len(s1))
        seq=both.seq.values[ix]
        slot=both.slot.values[ix]
        end=seq+np.rint(both.horizon_s.values[ix]*20).astype(np.int64)
        require(seq.min()>=60 and end.max()<n,(case,"Window exceeds logged data"))
        # A nonzero difference anywhere in the window disqualifies this match.
        changed=np.any(s0[:n]!=s1[:n],axis=2)
        xy_changed=np.any(s0[:n,:,1:3]!=s1[:n,:,1:3],axis=2)
        def cumulative(arr):
            return np.vstack([np.zeros((1,arr.shape[1]),np.int64),arr.cumsum(axis=0)])
        past=cumulative(changed)
        future=cumulative(xy_changed)
        same_hist=past[seq+1]==past[seq-60]
        same_truth=future[end+1,slot]==future[seq+1,slot]
        same_actor=same_hist[np.arange(len(seq)),slot]
        ids_a=i0[seq,slot-1]
        ids_b=i1[seq,slot-1]
        # Padding length is not an observed vehicle. Preserve agent order.
        width=max(ids_a.shape[1],ids_b.shape[1])
        def pad(x):
            return np.pad(x,((0,0),(0,width-x.shape[1])),constant_values=-1)
        equal_ids=(pad(ids_a)==pad(ids_b)).all(axis=1)
        require(all(np.isin(x,[-1,0,1,2,3,4,5]).all() for x in [ids_a,ids_b]),(case,"Agent IDs"))
        same_kept=np.take_along_axis(same_hist,np.maximum(ids_a,0),axis=1)
        flags["same_target_now"][ix]=~changed[seq,slot]
        flags["same_target_history"][ix]=same_actor
        flags["same_truth"][ix]=same_truth
        flags["same_ids"][ix]=equal_ids
        flags["same_target"][ix]=same_actor & same_truth
        flags["same_selected"][ix]=equal_ids & same_truth & ((ids_a==-1)|same_kept).all(axis=1)
        flags["same_raw"][ix]=same_hist.all(axis=1) & same_truth
    for name,f in flags.items():
        both[name]=f
    require((~both.same_raw | both.same_target).all() and
            (~both.same_selected | both.same_target).all(),"History subset invariant")
    for key in ["mse","mse_x","mse_y","ade_m","fde_m"]:
        col="cv_"+key
        require(np.array_equal(both.loc[both.same_target,col+"_old"].values,
                               both.loc[both.same_target,col+"_new"].values),"CV control mismatch")
    return both


def stats(data,suffix=""):
    def values(key):return data[key+suffix].values
    n=len(data)
    res={"n":n}
    for field in ["mse","mse_x","mse_y"]:
        res[field.replace("mse","rmse")+"_m"]=np.sqrt(values("mgs_"+field).mean()) if n else np.nan
    res["cv_rmse_m"]=np.sqrt(values("cv_mse").mean()) if n else np.nan
    fde=values("mgs_fde_m")
    res["ade_m"]=values("mgs_ade_m").mean() if n else np.nan
    res["fde_m"]=fde.mean() if n else np.nan
    for label,value in zip(["p95","p99","max"],np.percentile(fde,[95,99,100]) if n else [np.nan]*3):
        res["fde_"+label+"_m"]=value
    for threshold in (1,5,10):
        count=int((fde>threshold).sum())
        res["gt%dm_n"%threshold]=count
        res["gt%dm_rate"%threshold]=count/n if n else np.nan
    return res


def compare(scope,name,hz,kind,a,b=None):
    paired=b is None
    before=stats(a,"_old" if paired else "")
    after=stats(a,"_new") if paired else stats(b)
    r=dict(scope=scope,group=name,horizon_s=hz,cohort=kind)
    for k in before:
        r["old_"+k]=before[k]
        r["new_"+k]=after[k]
        r["delta_"+k]=after[k]-before[k]
    for k in ["rmse_m","ade_m","fde_m"]:
        r[k+"_reduction_pct"]=100*(1-after[k]/before[k]) if before[k]>0 else np.nan
    if paired:
        x=a.mgs_fde_m_old.values
        y=a.mgs_fde_m_new.values
        r["fde_lower_n"]=int((x-y>1e-9).sum())
        r["gt5m_resolved_n"]=int(((x>5)&(y<=5)).sum())
        r["gt5m_emerged_n"]=int(((x<=5)&(y>5)).sum())
        require(r["gt5m_resolved_n"]-r["gt5m_emerged_n"]==-r["delta_gt5m_n"],"Cross-count")
    return r


def summarize(a,b,both):
    rows=[]
    def groups(d):
        yield ("all","all"),d
        yield ("regular","regular6"),d[d.scene.isin(REGULAR)]
        for scene,part in d.groupby("scene",sort=False):
            yield ("scene",scene),part
            for slot,sub in part.groupby("slot",sort=False):
                yield ("actor",scene+"#"+str(slot)),sub
    ga,gb,gp=[dict(groups(d)) for d in (a,b,both)]
    for scope,name in dict.fromkeys([*ga,*gb]):
        group=scope,name
        if not len(ga.get(group,[])) and not len(gb.get(group,[])):continue
        x,y,p=[g.get(group,d.iloc[:0]) for g,d in zip((ga,gb,gp),(a,b,both))]
        for h in HORIZONS:
            hz=h/20
            xh,yh,ph=[d.loc[d.horizon_s==hz] for d in (x,y,p)]
            if not len(xh)+len(yh):continue
            rows.append(compare(scope,name,hz,"closed",xh,yh))
            rows.append(compare(scope,name,hz,"common",ph))
            for kind in ["same_target","same_selected","same_raw"]:
                rows.append(compare(scope,name,hz,kind,ph.loc[ph[kind]]))
    return pd.DataFrame(rows)


def audit(a,b,both):
    keys=["scene","run","seed","slot","horizon_s"]
    counts=[d.groupby(keys,sort=False).size().rename(label) for d,label in
            [(a,"n_old"),(b,"n_new"),(both,"common")]]
    df=pd.concat(counts+[both.groupby(keys,sort=False)[FLAGS].sum()],axis=1).fillna(0).astype("int64")
    for m in ["old","new"]:df[m+"_only"]=df["n_"+m]-df.common
    require((df.old_only>=0).all() and (df.new_only>=0).all(),"Unmatched counts")
    return df.reset_index()



def report(table,coverage,ncases):
    def pick(name,hz,kind):
        selected=table[(table.group==name)&(table.horizon_s==hz)&(table.cohort==kind)]
        return None if selected.empty else selected.iloc[0]
    def fmt(x):return f"{x:.3f}" if np.isfinite(x) else "—"
    def pair(row,k):
        return " → ".join(fmt(row[tag+"_"+k]) for tag in ["old","new"])
    def number_pair(row,k):
        return f"{int(row['old_'+k]):,} → {int(row['new_'+k]):,}"
    def label(name):
        return {"regular6":"常规六场景","all":"全部周车"}.get(name,name)
    lines=["# 重训前后的联合闭环预测误差","",
           f"同一 P2、同一场景配置与种子，共 {ncases}/30 组。旧版为 mgs_online_1216，新版为 highD causal v1 s42。"
           "下表箭头均由旧版指向新版，距离单位为米。失败试验仍参与统计。",""]
    r=pick("all",3,"closed")
    first=pick("all",.2,"closed")
    if r is not None and first is not None:
        lines.extend([f"各自闭环的 **3 s 逐坐标 RMSE 为 {pair(r,'rmse_m')} m**，"
                      f"原始 +0.2 s 首点误差超过 5 m 的次数为 **{number_pair(first,'gt5m_n')}**。"
                      "这些变化同时包含预测器差异与闭环行驶轨迹变化。",""])
    lines.extend(["## 配对条件与覆盖","",
        "同键要求场景、运行编号、种子、车辆槽、预测发出时刻及预测时域一致。两版只计网络输出且真值完整的样本。"
        "若有效时长不同，各自闭环保留单侧样本，其余统计只用交集。","",
        "历史按 50 ms 检查从 −3 s 到 0 s 的 61 帧有效性、位置、世界速度和车身尺寸。真值按同一网格检查从 +0.05 s 到终点的目标全部位置。"
        "使用原始记录逐值相等判定。只校验终点会漏掉中途轨迹分叉。","",
        "| 时域 s | 各自起点数 | 同键 | 目标历史和真值相同 | 所选历史、顺序和真值相同 | 全场历史和真值相同 |",
        "|---:|---:|---:|---:|---:|---:|"])
    for hz,w in coverage.groupby("horizon_s",sort=True):
        v=w.sum(numeric_only=True)
        lines.append(f"| {hz:g} | {int(v.n_old):,} → {int(v.n_new):,} | {int(v.common):,} | "
                     f"{int(v.same_target):,} | {int(v.same_selected):,} | {int(v.same_raw):,} |")
    lines.extend(["",
        "全场包括自车及五个周车槽，所选车辆按预测包记录的有序 ID 检查。两种筛法分别统计。"
        "原始观测相同仍允许两版使用不同的原点、归一化或选车规则。"
        "一致子集可能偏向模型刚接管或轨迹尚未分叉的时段，不能代替固定输入下的全量离线重放。","",
        "## 全部周车的分组结果","",
        "| 范围 | 时域 s | RMSE | 纵向 RMSE | 横向 RMSE | ADE | FDE | FDE P95 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"])
    for hz in (h/20 for h in HORIZONS):
        for kind in LABELS:
            r=pick("all",hz,kind)
            if r is None:continue
            values=[pair(r,k) for k in ("rmse_m","rmse_x_m","rmse_y_m","ade_m","fde_m","fde_p95_m")]
            lines.append(f"| {LABELS[kind]} | {hz:g} | "+" | ".join(values)+" |")
    lines.extend(["","## 首点异常和 3 s 误差","",
        "按各自闭环的全部有效样本汇总。首点异常使用 +0.2 s 的欧氏误差，严格大于表中距离才计入。"
        "比例分母是对应版本有首点真值的网络输出数。","",
        "| 范围 | 首点样本 | >5 m 次数 | >5 m 比例 | >10 m 次数 | 首点最大值 | 3 s RMSE | 3 s FDE |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"])
    names=["all","regular6"]+[f"{s}#{slot}" for s,slot in TARGETS.items()]+SCENES
    for name in names:
        f=pick(name,.2,"closed")
        if f is None:continue
        r=pick(name,3,"closed")
        rates=" → ".join(f"{x:.2%}" if np.isfinite(x) else "—" for x in (f.old_gt5m_rate,f.new_gt5m_rate))
        extra=[pair(r,k) if r is not None else "—" for k in ("rmse_m","fde_m")]
        lines.append(f"| {label(name)} | {number_pair(f,'n')} | {number_pair(f,'gt5m_n')} | {rates} | "
                     f"{number_pair(f,'gt10m_n')} | {pair(f,'fde_max_m')} | "+" | ".join(extra)+" |")
    lines.extend(["","### 相同时刻的首点跨档次数","",
                  "| 范围 | 配对数 | 旧 >5 m → 新 ≤5 m | 旧 ≤5 m → 新 >5 m | 两版均 >5 m |",
                  "|---|---:|---:|---:|---:|"])
    for kind in list(LABELS)[1:]:
        f=pick("all",.2,kind)
        if f is None:continue
        lines.append(f"| {LABELS[kind]} | {int(f.old_n):,} | {int(f.gt5m_resolved_n):,} | "
                     f"{int(f.gt5m_emerged_n):,} | {int(f.old_gt5m_n-f.gt5m_resolved_n):,} |")
    lines.extend(["","## 统计与复核","",
        "前缀 RMSE 按横纵坐标元素等权，ADE 为前缀欧氏距离均值，FDE 为终点欧氏距离均值。"
        "网络原始点间隔 0.2 s，补当前锚点后线性插值至 50 ms。首点统计直接使用原始输出。"
        "各起点等权，窗口重叠。没有样本时误差显示为破折号，计数为零。","",
        "- [分场景和车辆比较](forecast_delta.csv) 中 delta 为新版减旧版，reduction_pct 为相对旧版的降幅。CV 在各自闭环的同一观测上做匀速外推。",
        "- [逐车配对覆盖](forecast_delta_coverage.csv)记录单侧样本、原始历史、邻车 ID 和未来真值的核对数量。",
        "- [首点逐对误差](forecast_delta_first.csv)及[完整逐时域核对](forecast_delta_pairs.npz)可追踪具体时刻。",
        "- [新版与同点 CV](forecast_report.md)及[输入输出指纹](forecast_delta_manifest.json)供复核。",""])
    return "\n".join(lines)


def evaluate(old,new):
    both=match(old,new)
    a,b=old[0],new[0]
    table=summarize(a,b,both)
    coverage=audit(a,b,both)
    text=report(table,coverage,len(new[2]))
    return table,coverage,both,text


def dump(old,new):
    table,coverage,both,text=evaluate(old,new)
    publish(*new)
    fields=KEYS+["t_s_old","truth_t_s_old"]+FLAGS
    for side in ("old","new"):
        fields += [f"{k}_{side}" for k in
                   ["truth_x_m","truth_y_m","mgs_dx_m","mgs_dy_m","mgs_mse","mgs_ade_m","mgs_fde_m","cv_fde_m"]]
    paired=both[fields].rename(columns={"t_s_old":"t_s","truth_t_s_old":"truth_t_s"}).copy()
    paired["delta_fde_m"]=paired.mgs_fde_m_new-paired.mgs_fde_m_old
    paired["old_gt5m"]=paired.mgs_fde_m_old>5
    paired["new_gt5m"]=paired.mgs_fde_m_new>5
    first=paired[paired.horizon_s==.2].sort_values("mgs_fde_m_new",ascending=False,kind="mergesort")
    output={}
    for name,df in [("forecast_delta",table),("forecast_delta_coverage",coverage),("forecast_delta_first",first)]:
        path=HERE/(name+".csv")
        df.to_csv(path,index=False,encoding="utf-8-sig",float_format="%.12g")
        output[path.name]=sha(path)
    path=HERE/"forecast_delta_pairs.npz"
    np.savez_compressed(path,**{k:paired[k].to_numpy(dtype="U10" if k=="scene" else None) for k in paired})
    output[path.name]=sha(path)
    path=HERE/"forecast_delta.md"
    path.write_text(text,encoding="utf8")
    output[path.name]=sha(path)
    check=dict(script=sha(Path(__file__)),old=old[3],new=new[3],output=output,old_dir=OLD.name,
               new_report_manifest=sha(HERE/"forecast_manifest.json"),history_points=61,equality="exact")
    (HERE/"forecast_delta_manifest.json").write_text(json.dumps(check,indent=2,ensure_ascii=False)+"\n",encoding="utf8")
    print(table.loc[(table.group=="all")&table.horizon_s.isin([.2,3]),
        ["horizon_s","cohort","old_n","new_n","old_rmse_m","new_rmse_m","old_gt5m_n","new_gt5m_n"]].to_string(index=False))


def self_test():
    sample=collect(OLD,True,{("CI-7",1),("BR-02",2),("LC-01",3)})
    table,coverage,both,text=evaluate(sample,sample)
    require(both[FLAGS].values.all() and (table.delta_rmse_m==0).all() and
            (table.delta_gt5m_n==0).all() and (coverage.common==coverage.same_raw).all(),"Self comparison")
    require("首点" in text and "nan" not in text,"Report fields")
    # Keep the terminal point intact. A changed intermediate state must
    # invalidate the prefix, and an ego-only change must invalidate raw history.
    scene=("CI-7",1)
    packets=dict(sample[2])
    s,ids,config=packets[scene]
    s=s.copy()
    s[61,1,1]+=1
    s[30,0,1]+=1
    packets[scene]=(s,ids,config)
    masked=match(sample,(sample[0],sample[1],packets,sample[3]))
    pick=masked[(masked.scene=="CI-7")&(masked.seq==60)&(masked.horizon_s==.2)]
    require(len(pick)==1 and not pick.same_truth.iloc[0] and pick.same_target_history.iloc[0],"Truth prefix")
    s[61,1,1]=sample[2][scene][0][61,1,1]
    masked=match(sample,(sample[0],sample[1],packets,sample[3]))
    pick=masked[(masked.scene=="CI-7")&(masked.seq==60)&(masked.horizon_s==.2)]
    require(pick.same_target.iloc[0] and not pick.same_raw.iloc[0],"Ego history")
    print("PASS: archive identity, truth prefix, ego history,",len(both),"matched horizon rows. No files written.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--complete",action="store_true",help="Require all 30 verified runs")
    parser.add_argument("--self-test",action="store_true",help="Archive-only sanity checks, no writes")
    args=parser.parse_args()
    if args.self_test:
        self_test()
    else:
        new=collect(HERE,args.complete)
        old=collect(OLD,True,set(new[2]))
        require(old[3]["model"]!=new[3]["model"],"Both manifests pin the same checkpoint")
        dump(old,new)
