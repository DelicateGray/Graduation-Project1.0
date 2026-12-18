"""Paired errors of causal highD v1 s42 forecasts and a synchronous CV shadow.

python -B forecast_errors.py [--complete]
No simulator, model or external data needed. Only writes forecast_* files.
"""
import os
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMEXPR_NUM_THREADS"):
    os.environ[key]="1"
import argparse
import hashlib
import json
from pathlib import Path
import io
import numpy as np
import pandas as pd


HERE=Path(__file__).resolve().parent
REGULAR=["CI-01","CO-01","LC-01","DN-01","BS-01","CH-01"]
TARGETS={"CI-7":1,"BR-02":1,"S5-mixed":2}
SCENES=["CI-7","BR-02","S1-dense","S5-mixed"]+REGULAR
HORIZONS=(4,20,25,60,61,100)  # 50 ms ticks, including the 3.05 s guard point
DT=.05
METHODS=("mgs","cv")


def require(test,text):
    if not test:
        raise ValueError(str(text))


def digest(blob):
    return hashlib.sha256(blob).hexdigest()


def sha(path):
    return digest(path.read_bytes())


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def inputs(folder,scene,run,manifest):
    verified=read(folder/"verified.json")
    case=f"CH5_{scene}_joint_k2_run{run}"
    require(verified["case"]==case and case in manifest["seed_pairs"],case)
    for a,b in [("runner","runner"),("checkpoint","model"),("service","runtime")]:
        require(verified[a]==manifest[b],case+" version")
    def blob(name):
        data=(folder/name).read_bytes()
        require(digest(data)==verified["files"][name],(case,name))
        return data
    config=json.loads(blob("scenario.json").decode("utf-8-sig"))
    require(config["seed"]==verified["seed"] and config["case"]==case and
            config["input_profile"]=="mgs_pipe_v1" and not config["oracle_fill"],case+" config")
    with np.load(io.BytesIO(blob("raw5s.npz")),allow_pickle=False) as d:
        times,state,code,xy,ids,future=(d[k] for k in ["times","state","code","xy","ids","future_s"])
    n=len(times)
    require(n==verified["n_obs"] and state.shape==(n,6,7) and code.shape==(n,5) and
            xy.shape==(n,5,25,2) and ids.ndim==3 and ids.shape[:2]==(n,5) and
            ids.shape[2]>=1,case+" shape")
    require(np.allclose(times,np.arange(n)*DT,atol=1e-9,rtol=0) and
            np.allclose(future,np.arange(1,26)*.2,atol=1e-9,rtol=0),case+" timing")
    require(np.isin(code,[0,1,2,3]).all() and np.array_equal(code>0,state[:,1:,0]>0)
            and np.isfinite(xy[code==1]).all(),case+" source")
    require(np.isfinite(state).all() and (code==1).sum()==verified["network_packets"]
            and (code==2).sum()==verified["history_cv"] and (code==3).sum()==verified["invalid_cv"],
            case+" count")
    row,col=np.nonzero(code==1)
    require((row>=60).all() and np.array_equal(ids[row,col,0],col+1),case+" slot")
    # Independent truth check against the logged 25 ms trajectory rounded to 4 decimals.
    logged=pd.read_csv(io.BytesIO(blob("traj/"+case+".csv")))
    require(len(logged)==verified["control_steps"] and np.allclose(logged.t.values[::2],times,
            atol=1e-7,rtol=0),case+" trajectory time")
    for slot in range(1,6):
        valid=logged[f"a{slot}_valid"].values[::2].astype(bool)
        require(np.array_equal(valid,state[:,slot,0]>0),case+" validity")
        fields=[f"a{slot}_{q}" for q in ("x","y","vx","vy")]
        reported=logged[fields].values[::2][valid]
        require(np.allclose(reported,state[valid,slot,1:5],rtol=0,atol=5.1e-5),
                (case,slot,"trajectory position or velocity"))
    return verified,state,code,xy,ids,config


def slot_errors(scene,run,slot,verified,state,codes,predictions):
    # Require continuous identity from the 3-second historical buffer through
    # the full truth interval. A missing slot cannot be bridged.
    track=state[:,slot]
    code=codes[:,slot-1]
    frames=np.flatnonzero(code==1)
    active=track[:,0]>0
    n=len(active)
    missing=np.r_[0,np.cumsum(~active)]
    require(np.all(missing[frames+1]==missing[frames-60]),(scene,run,slot,"history"))
    common=dict(scene=scene,run=run,seed=verified["seed"],slot=slot)
    counts=dict(active=int(active.sum()),cold=int((code==2).sum()),invalid=int((code==3).sum()),
                network=len(frames))
    coverage=[]
    chunks=[]
    for h in HORIZONS:
        end=frames+h
        existing=frames[end<n]
        keep=existing[missing[existing+1+h]==missing[existing]]
        coverage.append(dict(**common,horizon_s=h/20,**counts,tail=len(frames)-len(existing),
                             interrupted=len(existing)-len(keep),paired=len(keep)))
        if not len(keep):
            continue
        steps=np.arange(1,h+1)
        truth=track[keep[:,None]+steps[None,:],1:3]
        current=track[keep,1:3]
        velocity=track[keep,3:5]
        knots=np.concatenate((current[:,None,:],predictions[keep,slot-1]),axis=1)
        # Interpolate the native +0.2 ... +5.0 s coordinates. No extrapolation.
        lo=steps//4
        hi=(steps+3)//4
        mgs=knots[:,lo]+(knots[:,hi]-knots[:,lo])*((steps%4)*.25)[None,:,None]
        cv=current[:,None,:]+velocity[:,None,:]*(steps*DT)[None,:,None]
        require(np.array_equal(mgs[:,3::4],knots[:,1:1+h//4]),"Native knot mismatch")
        row=dict(**common,horizon_s=h/20,seq=keep,t_s=keep/20,truth_t_s=(keep+h)/20,
                 x_m=current[:,0],y_m=current[:,1],vx_mps=velocity[:,0],vy_mps=velocity[:,1],
                 truth_x_m=truth[:,-1,0],truth_y_m=truth[:,-1,1])
        for method,p in (("mgs",mgs),("cv",cv)):
            error=p-truth
            norm=np.linalg.norm(error,axis=2)
            row.update({method+"_mse":(error**2).mean(axis=(1,2)),method+"_ade_m":norm.mean(axis=1),
                        method+"_mse_x":(error[:,:,0]**2).mean(axis=1),
                        method+"_mse_y":(error[:,:,1]**2).mean(axis=1),
                        method+"_fde_m":norm[:,-1],method+"_dx_m":error[:,-1,0],
                        method+"_dy_m":error[:,-1,1]})
        chunks.append(pd.DataFrame(row))
    return coverage,chunks


def metrics(frame):
    out={"n_pairs":len(frame)}
    for m in METHODS:
        ade=frame[m+"_ade_m"].values
        fde=frame[m+"_fde_m"].values
        dx,dy=(frame[m+"_"+k+"_m"].values for k in ("dx","dy"))
        q=dict(rmse=np.sqrt(frame[m+"_mse"].mean()),ade=ade.mean(),fde=fde.mean(),
               rmse_x=np.sqrt(frame[m+"_mse_x"].mean()),rmse_y=np.sqrt(frame[m+"_mse_y"].mean()),
               endpoint_rmse=np.sqrt((fde**2).mean()*.5),
               endpoint_x_rmse=np.sqrt((dx**2).mean()),endpoint_y_rmse=np.sqrt((dy**2).mean()),
               endpoint_x_bias=dx.mean(),endpoint_y_bias=dy.mean())
        for label,v in (("ade",ade),("fde",fde)):
            for suffix,value in zip(("p50","p95","p99","max"),np.percentile(v,[50,95,99,100])):
                q[label+"_"+suffix]=value
        out.update({m+"_"+k+"_m":v for k,v in q.items()})
    for key in ("rmse","ade","fde","endpoint_rmse"):
        out["delta_"+key+"_m"]=out["mgs_"+key+"_m"]-out["cv_"+key+"_m"]
    out["mgs_fde_lower_n"]=int((frame.mgs_fde_m < frame.cv_fde_m-1e-9).sum())
    out["mgs_fde_gt1m_n"]=int((frame.mgs_fde_m>1).sum())
    out["mgs_fde_gt5m_n"]=int((frame.mgs_fde_m>5).sum())
    out["mgs_fde_gt10m_n"]=int((frame.mgs_fde_m>10).sum())
    return out


def aggregate(points):
    groups=[("all","all",points),("regular","regular6",points[points.scene.isin(REGULAR)])]
    for scene,part in points.groupby("scene",sort=False):
        groups.append(("scene",scene,part))
        for slot,sub in part.groupby("slot",sort=False):
            groups.append(("actor",scene+"#"+str(slot),sub))
    summary=[]
    for scope,name,part in groups:
        for hz,data in part.groupby("horizon_s",sort=True):
            summary.append(dict(scope=scope,group=name,horizon_s=hz,**metrics(data)))
    individual=[]
    keys=["scene","run","seed","slot","horizon_s"]
    for group,data in points.groupby(keys,sort=False):
        individual.append(dict(**dict(zip(keys,group)),**metrics(data)))
    return pd.DataFrame(summary),pd.DataFrame(individual)


def report(summary,totals,first,peaks,ncases):
    combined=summary[(summary.group=="all") & (summary.horizon_s==3)]
    lead=[]
    if not combined.empty:
        g=combined.iloc[0]
        s=summary[(summary.scope=="scene") & (summary.horizon_s==3)]
        lead=[f"**3 s 前缀逐坐标 RMSE 为 MGS {g.mgs_rmse_m:.3f} m、CV {g.cv_rmse_m:.3f} m。** "
              f"按场景分别合并周车后，{int((s.mgs_rmse_m>s.cv_rmse_m).sum()):d}/{len(s)} 个场景的 MGS 误差高于 CV。"
              "本批脚本周车有大段匀速直行，匀速外推在这些区间天然占优。",""]
    lines=["# highD causal v1 s42 联合闭环中的周车预测误差", "",
           *lead,
           f"覆盖 {ncases}/30 组已核验的 CarSim 在线实验。每个预测时刻与每辆有效周车形成一对样本。"
           "MGS 使用当时记录的原始输出，CV 使用同一时刻的周车世界坐标和速度做匀速外推。"
           "两者对照同一次 MGS 闭环中实际发生的运动，包含未成功的试验。这里的 CV 是逐点匀速外推，未用它重新运行控制器。","",
           "## 误差与覆盖范围","",
           "轨迹按槽位和 50 ms 时间索引配对，另与 25 ms 轨迹日志逐槽核对位置和速度。"
           "只纳入连续 3 s 历史完整、来源码为 1、未来真值连续到所列时域末点的样本。"
           "尾部不补点。锚定当前实测位置后对 25 个网络输出点做线性插值，保留所有原始节点。"
           "1.25 s 由 1.2、1.4 s 插值得到，3.05 s 由 3.0、3.2 s 插值得到。","",
           "| 时域 s | 活跃 | 历史不足 | 无效回退 | 网络输出 | 尾部不足 | 中途失效 | 入选配对 |",
           "|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for h,v in totals.iterrows():
        lines.append(f"| {h:g} | "+" | ".join(f"{int(v[k]):,}" for k in
                     ["active","cold","invalid","network","tail","interrupted","paired"])+" |")
    lines.extend(["","各表均为米。RMSE 按预测起点之后 50 ms 至时域末点的所有横纵坐标元素计算，"
                  "ADE 为同期欧氏位置误差均值，FDE 为时域末点欧氏误差均值。分位数按各起点的末点误差统计。"
                  "前缀 RMSE 和 ADE 含插值点，使用 50 ms 网格，区别于 highD 离线 200 ms 采样。"
                  "每格按 MGS / CV 排列。不同起点的窗口相互重叠，统计量仅描述本批轨迹。",""])
    preferred=["CI-7#1","BR-02#1","S5-mixed#2","regular6","all"]
    for title,allowed in [("重点车辆与合并统计",preferred),("常规六场景分项",REGULAR)]:
        lines.extend(["## "+title,"","| 范围 | 时域 s | 样本 | RMSE | ADE | FDE | FDE p95 | FDE p99 |",
                      "|---|---:|---:|---:|---:|---:|---:|---:|"])
        for name in allowed:
            for _,r in summary[summary.group==name].iterrows():
                label={"regular6":"常规六场景合并","all":"全部周车"}.get(name,name)
                values=[f"{r['mgs_'+k+'_m']:.3f} / {r['cv_'+k+'_m']:.3f}"
                        for k in ["rmse","ade","fde","fde_p95","fde_p99"]]
                lines.append(f"| {label} | {r.horizon_s:g} | {int(r.n_pairs):,} | "+" | ".join(values)+" |")
        lines.append("")
    lines.extend(["## 原生首点的最大偏差","",
                  f"在有 +0.2 s 真值的 {len(first):,} 个起点中，MGS 首点误差超过 5 m 的有 "
                  f"{int((first.mgs_fde_m>5).sum()):,} 个，超过 10 m 的有 {int((first.mgs_fde_m>10).sum()):,} 个。"
                  "这两个距离分档用于描述异常程度，不作为删样或运行时触发阈值。","",
                  "每行取指定车辆或范围内 +0.2 s 欧氏误差最大的一个起点。横纵分量均为预测减真值，"
                  "纵向正值表示预测位置更靠前，横向正值表示预测位置更靠左。CV 取相同起点。","",
                  "| 场景 | 槽 | 种子 | 发出 s | 目标 s | 纵向 m | 横向 m | MGS m | CV m |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|---:|"])
    for scene in SCENES:
        part=peaks[peaks.scene==scene]
        if scene in TARGETS:
            part=part[part.slot==TARGETS[scene]]
        if part.empty:
            continue
        p=part.iloc[0]
        lines.append(f"| {scene} | {p.slot} | {p.seed} | {p.t_s:.2f} | {p.truth_t_s:.2f} | "
                     f"{p.mgs_dx_m:+.3f} | {p.mgs_dy_m:+.3f} | {p.mgs_fde_m:.3f} | {p.cv_fde_m:.3f} |")
    lines.extend(["","这些偏差已存在于网络首个原始输出点。误差较大的时刻是否导致闭环异常，"
                  "需要另结合控制与规划记录判断。","",
                  "## 复核文件","",
                  "- [按场景与车辆汇总](forecast_summary.csv)和[逐种子逐车结果](forecast_slots.csv)包含末点逐坐标 RMSE、分轴误差和分位数。",
                  "- [覆盖与剔除](forecast_coverage.csv)、[逐车首点峰值](forecast_peaks.csv)、[全部首点](forecast_first.csv)可按种子和时刻核查。",
                  "- [逐起点数据](forecast_points.npz)按列保存六个时域的同点误差。以 scene、run、slot、seq、horizon_s 为键，seq 从 0 开始，slot 从 1 开始。mse 的单位为 m²。对应预测位置等于 truth_x_m、truth_y_m 加相应 dx、dy。",
                  "- [输入和输出指纹](forecast_manifest.json)与[统计脚本](forecast_errors.py)支持复核。运行 `python -B forecast_errors.py --complete` 要求全部 30 组已经核验。",""])
    return "\n".join(lines)


def collect(root,complete=False,cases=None):
    """Read and check verified runs only. No writes, including for the old arm."""
    manifest=read(root/"manifest.json")
    checked=[]
    pending=[]
    for scene in SCENES:
        for i in (1,2,3):
            if cases is not None and (scene,i) not in cases:
                continue
            folder=root/"runs"/scene/str(i)/"joint_k2"
            if (folder/"verified.json").is_file():
                checked.append((folder,scene,i))
            else:
                pending.append([scene,i])
    require(checked and (not complete or not pending),("Missing cases",pending))
    packets={}
    sources={}
    coverage=[]
    chunks=[]
    for folder,scene,i in checked:
        v,state,code,xy,ids,config=inputs(folder,scene,i,manifest)
        packets[scene,i]=(state,ids,config)
        sources[v["case"]]=dict(verified=sha(folder/"verified.json"),raw5s=v["files"]["raw5s.npz"],
                                seed=v["seed"],success=v["success"])
        for slot in np.flatnonzero((code>0).any(axis=0))+1:
            rows,frames=slot_errors(scene,i,slot,v,state,code,xy)
            coverage.extend(rows)
            chunks.extend(frames)
    require(chunks,"No verified network output with +0.2 s truth")
    points=pd.concat(chunks,ignore_index=True)
    del chunks
    counts=pd.DataFrame(coverage)
    totals=counts.groupby("horizon_s").sum(numeric_only=True)
    require(np.array_equal(totals.active,totals.cold+totals.invalid+totals["tail"]+totals.interrupted+totals.paired),
            "Coverage mismatch")
    require(np.array_equal(totals.paired,points.groupby("horizon_s").size().reindex(totals.index,fill_value=0)),"Pair counts")
    require(not points.duplicated(["scene","run","slot","seq","horizon_s"]).any(),"Duplicate")
    check=dict(runs=len(checked),pending=pending,script=sha(Path(__file__)),manifest=sha(root/"manifest.json"),
               input=sources,dt_s=DT,horizons_s=[h/20 for h in HORIZONS],
               model=manifest["model"],p2=manifest["p2"],runner=manifest["runner"],runtime=manifest["runtime"])
    return points,counts,packets,check


def publish(points,counts,packets,check):
    totals=counts.groupby("horizon_s").sum(numeric_only=True)
    summary,individual=aggregate(points)
    first=points[points.horizon_s==.2].sort_values("mgs_fde_m",ascending=False,kind="mergesort")
    peaks=first.drop_duplicates(["scene","run","slot"])
    outputs={}
    for name,table in [("summary",summary),("slots",individual),("coverage",counts),
                       ("first",first),("peaks",peaks)]:
        path=HERE/("forecast_"+name+".csv")
        table.to_csv(path, index=False, encoding="utf-8-sig", float_format="%.12g")
        outputs[path.name]=sha(path)
    data=HERE/"forecast_points.npz"
    np.savez(data,**{col:points[col].to_numpy(dtype="U10" if col=="scene" else None) for col in points})
    outputs[data.name]=sha(data)
    doc=HERE/"forecast_report.md"
    doc.write_text(report(summary,totals,first,peaks,len(packets)),encoding="utf-8")
    outputs[doc.name]=sha(doc)
    check=dict(check,output=outputs)
    (HERE/"forecast_manifest.json").write_text(json.dumps(check,ensure_ascii=False,indent=2)+"\n",encoding="utf8")
    print(len(packets),"runs,",len(points),"paired horizons")
    print(peaks[["scene","run","slot","seed","t_s","mgs_fde_m","cv_fde_m"]].head(10).to_string(index=False))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--complete",action="store_true",help="Require all 30 verified runs")
    publish(*collect(HERE,parser.parse_args().complete))
