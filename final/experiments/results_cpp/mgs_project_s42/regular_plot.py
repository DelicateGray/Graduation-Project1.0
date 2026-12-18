"""Compare 18 verified, same-seed regular CarSim triples. Read only the archived inputs.

python -B regular_plot.py          # requires all 54 verified runs
python -B regular_plot.py --check  # verify inputs and dry-render without saving
"""
from pathlib import Path
from functools import lru_cache
import argparse
import csv
import hashlib
import json
import math
import os
import typing
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMEXPR_NUM_THREADS"):
    os.environ[key]="1"
import numpy as np
# Pillow 10 annotates NDArray, which the local NumPy 1.20 lacks.
try:
    import numpy.typing as npt
    if not hasattr(npt,"NDArray"): npt.NDArray=typing.List
except ImportError:
    pass
from PIL import Image,ImageDraw,ImageFont

HERE=Path(__file__).resolve().parent
DIRS=(HERE.parent/"p2_matrix_1216",HERE.parent/"mgs_hd_causal_v1_s42",HERE)
SCENES=("CI-01","CO-01","LC-01","DN-01","BS-01","CH-01")
LABELS=("P2","MGS","约束")
# Source column, label, display unit, factor, number of decimals, preferred direction
FIELDS=(
    ("min_gap_m","最小车体净距","mm",1000,2,1),
    ("min_ttc_s","最低 TTC","s",1,5,1),
    ("tet_s","低 TTC 暴露时间","s",1,3,-1),
    ("v_mean_kmh","平均车速","km/h",1,4,1),
    ("jerk_rms","纵向加加速度 RMS","m/s³",1,6,-1),
    ("ay_max","横向加速度峰值","m/s²",1,5,-1))
FLAGS=("success","collision_obb","offroad","fault_stop_frames","stopped_early","solver_nonzero")
MOTION="t ego_x ego_y ego_yaw ego_vx ego_vy ego_r delta_rad T_fl T_fr T_rl T_rr control_source".split()
STEM="常规六场景逐种子对照"
def check(v,msg):
    if not v:raise ValueError(str(msg))
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(path):return json.loads(path.read_text("utf-8-sig"))
def rows(path):
    with path.open(encoding="utf-8-sig",newline="") as f:return list(csv.DictReader(f))
def fingerprint(array):
    v=np.asarray(array,dtype="<f8")
    v[v==0]=0.
    check(np.isfinite(v).all(),"Nonfinite trajectory")
    return hashlib.sha256(v.tobytes()).hexdigest()

def verify_projection(state,xy,raw,accel):
    # Independently reconstruct equal-duration, constant-acceleration segments.
    # The model positions are the target, not ground truth from the simulator.
    count=len(state)
    check(count>0 and state.shape==(count,7) and xy.shape==raw.shape==(count,25,2)
          and accel.shape==(count,25),"Projection shapes")
    check(np.isfinite(raw).all() and np.isfinite(xy).all() and np.isfinite(accel).all(),"Nonfinite packet")
    check(np.array_equal(xy[:,:,1],raw[:,:,1]),"Lateral correction detected")
    x0=state[:,1,None]
    v0=state[:,3,None]
    dt=.2
    vel=np.column_stack([v0,v0+np.cumsum(accel*dt,axis=1)])
    expected=x0+np.cumsum(.5*dt*(vel[:,:-1]+vel[:,1:]),axis=1)
    err=np.max(abs(xy[:,:,0]-expected))
    check(vel.min()>=-1e-7 and accel.min()>=-5.-1e-8 and accel.max()<=3.+1e-8,"Acceleration/speed bounds")
    check(err<1e-8,"Kinematic integration differs")
    # Box-constrained stations without active speed constraint. Re-solve only
    # packets reaching zero speed, where extra multipliers would be needed.
    k=np.arange(25)
    kernel=np.maximum(k[:,None]-k[None,:]+.5,0.)*dt**2
    delta=xy[:,:,0]-raw[:,:,0]
    grad=delta@kernel+.04*accel
    free=np.min(vel[:,1:],axis=1)>1e-6
    res=abs(accel-np.clip(accel-grad,-5.,3.)).max(axis=1)
    check(not free.any() or np.max(res[free])<1e-6,"Projection stationarity")
    for i in np.flatnonzero(~free):
        from projection import project
        d,a=project(raw[i,:,0]-x0[i,0],v0[i,0])
        check(np.max(abs(x0[i,0]+d-xy[i,:,0]))<1e-7 and np.max(abs(a-accel[i]))<1e-6,"Active speed constraint")
    return dict(网络输出轨迹数=count,核验纵向点数=25*count,横向完全相同点数=25*count,
                轨迹重构最大偏差_m=float(err),约束最小预测速度_mps=float(vel.min()),
                约束最小预测加速度_mps2=float(accel.min()),约束最大预测加速度_mps2=float(accel.max()),
                首点最大纵向修正_m=float(abs(delta[:,0]).max()),首点修正超1m次数=int(sum(abs(delta[:,0])>1.)),
                速度约束边界复算条数=int((~free).sum()),
                内部速度解最大投影梯度残差=float(np.max(res[free])) if free.any() else "")

def projection_audit(folder,man,stamp):
    hashes=stamp["files"]
    check(stamp["intervention"]==man["intervention"]=="project" and
          stamp["adapter"]==man["launcher"] and stamp["projection"]==man["projection"] and
          stamp["replaced_knots"]==25*stamp["network_packets"],"Intervention")
    check(all(sha(folder/k)==hashes[k] for k in ("neural_xy.npy","raw5s.npz","accel.npy")),folder)
    with np.load(folder/"raw5s.npz",allow_pickle=False) as packets:
        state=packets["state"][:,1:]
        code=packets["code"]
        xy=packets["xy"]
        time=packets["times"]
        check(np.allclose(packets["future_s"],np.arange(1,26)*.2,atol=1e-9,rtol=0),"Prediction grid")
    use=code==1
    raw=np.load(folder/"neural_xy.npy",allow_pickle=False)
    accel=np.load(folder/"accel.npy",allow_pickle=False)
    check(np.array_equal(code,np.where(state[:,:,0]>0,np.where(time[:,None]<3.,2,1),0)),folder)
    check(use.sum()==stamp["network_packets"] and use.shape==xy.shape[:2]==raw.shape[:2]==accel.shape[:2],folder)
    check(np.isnan(xy[~use]).all() and np.isnan(raw[~use]).all() and np.isnan(accel[~use]).all(),folder)
    return verify_projection(state[use],xy[use],raw[use],accel[use])

def case(index,scene,i,man):
    folder=DIRS[index]/"runs"/scene/str(i)/"joint_k2"
    name=f"CH5_{scene}_joint_k2_run{i}"
    stamp=read(folder/"verified.json")
    hashes=stamp["files" if index else "hashes"]
    traj=f"traj/{name}.csv"
    metrics="metrics_ch5kernel_carsim.csv"
    for k in ["scenario.json",metrics,traj]:
        check(sha(folder/k)==hashes[k],(folder,k))
    config=read(folder/"scenario.json")
    r,=rows(folder/metrics)
    check(stamp["case"]==r["name"]==config["case"]==name and stamp["seed"]==config["seed"],name)
    check(r["plant"]=="carsim" and r["method"]=="joint_k2" and r["metrics_valid"]=="1" and r["error"]=="0",name)
    audit={}
    if not index:
        check(stamp["exe"]==man["runner_sha256"] and config["scheduled_oracle"] and config["prediction_mode"]==0,name)
    else:
        check(stamp["checkpoint"]==man["model"] and stamp["runner"]==man["runner"] and
              stamp["service"]==man["runtime"] and name in man["seed_pairs"],name)
        check(max(stamp["p1_error_m"],stamp["p2_error_m"])<1e-7 and stamp["invalid_cv"]==0,name)
        check(stamp["history_cv"]==60*sum(q["active"] for q in config["actors"]),name)
        if index==2:
            audit=projection_audit(folder,man,stamp)
    t=rows(folder/traj)
    check(len(t)==round(float(r["t_end"])*40)+1 and
          all(abs(float(k["t"])-j*.025)<1e-8 for j,k in enumerate(t)),name)
    d={k:float(r[k]) for k in [f[0] for f in FIELDS]+list(FLAGS)+
       ["t_end","lane_changes","plan_switches","dx_m","delta_max_deg","min_thw_s"]}
    check(all(math.isfinite(d[k]) for k,*_ in FIELDS) and d["success"]==stamp["success"],name)
    d["ego"]=fingerprint([[q[k] for k in MOTION] for q in t])
    d["warm"]=fingerprint([[q[k] for k in MOTION] for q in t if float(q["t"])<3])
    d["actors"]=fingerprint([[q["t"]]+[q[f"a{j}_{k}"] if int(q[f"a{j}_valid"]) else 0
                            for j in range(1,6) for k in ("valid","x","y","vx","vy","yaw")] for q in t])
    d["path"]=str(folder.relative_to(HERE.parent))
    d["stamp"]=sha(folder/"verified.json")
    d["audit"]=audit
    return config,d

def collect(partial=False):
    man=[read(p/"manifest.json") for p in DIRS]
    check(man[0]["runner_sha256"]==man[1]["p2"]==man[2]["p2"],"P2 mismatch")
    for k in ("model","runner","runtime","stats_sha"):
        check(man[1][k]==man[2][k],k)
    check(sha(HERE/"projection.py")==sha(HERE.parent/"mgs_ci7_forensics/projection.py")==man[2]["projection"] and
          man[2]["limits"]==[-5.,3.] and man[2]["regularization"]==.04 and man[2]["dt"]==.2,
          "Projection version")
    group=[]
    for s in SCENES:
        for i in (1,2,3):
            path=HERE/"runs"/s/str(i)/"joint_k2/verified.json"
            if not path.is_file() and partial:continue
            cfg,data=zip(*(case(j,s,i,man[j]) for j in (0,1)))
            config,projected=case(2,s,i,man[2])
            check(config==cfg[1]==dict(cfg[0],scheduled_oracle=False,input_profile="mgs_pipe_v1",oracle_fill=False),
                  (s,i,"case configuration"))
            group.append((s,i,config["seed"],(*data,projected)))
    check(len({x[2] for x in group})==len(group),"Repeated seed")
    return group

def diff(g,field,j,ref=0):
    return (g[3][j][field[0]]-g[3][ref][field[0]])*field[3]

def same(g,j,ref=0):
    return all(diff(g,f,j,ref)==0 for f in FIELDS)

def detailed(g):
    s,i,seed,obs=g
    row={"场景":s,"组":i,"种子":seed}
    for tag,d in zip(LABELS,obs):
        for k,name in zip(FLAGS+("t_end","min_thw_s","lane_changes","plan_switches","dx_m","delta_max_deg"),
                  ("成功","碰撞","越界","故障停车帧","提前终止","求解非零次数","时长_s","最低THW_s","换道次数","规划切换次数","行程_m","转角峰值_deg")):
            row[tag+name]=d[k]
    for j,ref in [(1,0),(2,0),(2,1)]:
        tag=LABELS[j]+"相对"+LABELS[ref]
        for key,desc in [("ego","自车状态与控制"),("actors","周车状态"),("warm","热身段自车状态与控制")]:
            row[tag+desc+"逐帧相同"]=int(obs[j][key]==obs[ref][key])
        row[tag+"六项相同"]=int(same(g,j,ref))
    for f in FIELDS:
        k,name,unit,scale,prec,sign=f
        for label,d in zip(LABELS,obs):
            row[name+"_"+label+"_"+unit]=format(d[k]*scale,".10g")
        for j,ref in [(1,0),(2,0),(2,1)]:
            label=name+"_"+LABELS[j]+"减"+LABELS[ref]
            row[label+"_"+unit]=format(diff(g,f,j,ref),".10g")
            row[label+"_pct"]=format(diff(g,f,j,ref)*100/(obs[ref][k]*scale),".8g") if obs[ref][k] else ""
    for tag,d in zip(LABELS,obs):
        row[tag+"目录"]=d["path"]
        row[tag+"核验记录SHA256"]=d["stamp"]
    row.update(obs[2]["audit"])
    return row

def brief(g):
    return f"{g[0]} 第{g[1]}组"

def fmt(x,d,signed=True):
    if not signed:return f"{x:.{d}f}"
    if x==0:return "·"
    value=f"{x:+.{d}f}"
    return f"{x:+.2g}" if float(value)==0 else value

def render(group):
    total=len(group)
    check(total>0,"No completed triples")
    fontdir=Path(os.environ.get("WINDIR","C:/Windows"))/"Fonts"
    bg="#FFFFFF";base="#173649";ink="#132E40";sub="#456172";rule="#CBD8DD"
    good="#00675E";bad="#A63819"
    margin=48;lead=304;w=122;space=10;band=3*w+space
    W=2*margin+lead+6*band
    RH=50;top=310
    scenes=[(s,[g for g in group if g[0]==s]) for s in SCENES]
    scenes=[a for a in scenes if a[1]]
    end=top+total*RH+len(scenes)*8
    H=end+182
    scale=2
    im=Image.new("RGB",(W*scale,H*scale),bg)
    p=ImageDraw.Draw(im)
    @lru_cache(maxsize=64)
    def face(size,b,mono):
        name=(("consolab.ttf" if b else "consola.ttf") if mono else ("msyhbd.ttc" if b else "msyh.ttc"))
        return ImageFont.truetype(str(fontdir/name),size*scale)
    def txt(x,y,t,size=23,color=ink,b=False,mono=False,center=False,limit=None):
        f=face(size,b,mono)
        a,c,u,v=p.textbbox((0,0),t,font=f)
        if limit and u-a>scale*limit:
            return txt(x,y,t,size-1,color,b,mono,center,limit)
        p.text((x*scale-((u+a)/2 if center else a),y*scale-(c+v)/2),t,fill=color,font=f)
    def box(x,y,width,height,fill):
        p.rectangle((x*scale,y*scale,(x+width)*scale-1,(y+height)*scale-1),fill=fill)
    def paint(v,maximum,positive):
        tone=(29,149,132) if positive else (222,91,44)
        fraction=(abs(v)/maximum)**.55
        weight=.055+.28*fraction
        return tuple(round(255+(c-255)*weight) for c in tone)
    def tally(j,k):return sum(bool(g[3][j][k]) for g in group)
    def mint(g,j):return all(diff(g,f,j)==0 for f in FIELDS)
    box(0,0,W,8,"#12776F")
    txt(margin,58,"常规六场景  /  六维 MGS 加入运动学一致性约束后的变化",43,ink,True)
    txt(W-348,58,f"第五章联合  ·  {total} 组配对",25,sub,True,limit=300)
    txt(margin,115,"P2 为预定脚本预测。MGS 为原六维模型。约束版只修正 MGS 纵向预测，限制预测速度非负、加速度在 −5 至 +3 m/s²，保留同次网络的横向输出。",25,sub)
    # All counts refer to complete paired comparisons. Never infer safety from colour alone.
    box(margin,152,W-2*margin,64,"#EAF2F5")
    group1="    ".join(f"{tag} {tally(j,'success')}/{total}" for j,tag in enumerate(LABELS))
    group2="    ".join(f"{LABELS[j]} {sum(mint(g,j) for g in group)}/{total}" for j in (1,2))
    txt(margin+24,184,"成功组数",24,base,True)
    txt(margin+151,184,group1,24,base,False,limit=564)
    box(margin+738,166,2,36,"#B6C8D3")
    txt(margin+768,184,"六项与 P2 相同",24,base,True)
    txt(margin+978,184,group2,24,base,False,limit=393)
    box(margin+1418,166,2,36,"#B6C8D3")
    txt(margin+1450,184,"差值 = 方案 − P2",24,base,True,limit=286)
    for x,tone,t in ((1760,good,"有利"),(1900,bad,"不利"),(2040,"#A6B7C2","数值相同")):
        box(margin+x,174,20,20,tone)
        txt(margin+x+32,184,t,23,base)
    left=margin+lead
    maxima=[max([abs(diff(g,f,j)) for g in group for j in (1,2)]+[1.e-30]) for f in FIELDS]
    box(margin,232,lead-6,74,base)
    for x,name in ((54,"场景"),(136,"组"),(228,"随机种子")):
        txt(margin+x,269,name,22,"white",True,center=True)
    for z,f in enumerate(FIELDS):
        k,name,unit,fac,dec,sign=f
        x=left+band*z
        box(x,232,3*w,40,base if z<3 else "#315264")
        txt(x+1.5*w,252,name+(" ↑" if sign>0 else " ↓")+"   "+unit,22,"white",True,center=True,limit=3*w-18)
        box(x,272,3*w,34,"#DFE9EE")
        for j,t in enumerate(("P2","Δ MGS","Δ 约束")):
            txt(x+(j+.5)*w,289,t,19,base,True,center=True)
    y=top
    for n,(s,subset) in enumerate(scenes):
        height=len(subset)*RH
        box(margin,y,lead-6,height,"#EAF2F5" if n%2==0 else "#F0F5F7")
        txt(margin+56,y+height/2,s,28,ink,True,True,True,104)
        for row,g in enumerate(subset):
            cy=y+row*RH
            txt(margin+136,cy+RH/2,str(g[1]),23,sub,True,True,True)
            txt(margin+228,cy+RH/2,str(g[2]),22,sub,False,True,True)
            if row:box(margin+114,cy,lead-120,1,rule)
            for z,f in enumerate(FIELDS):
                k,name,unit,fac,dec,sign=f
                x=left+band*z
                box(x,cy,w,RH-1,"#EEF3F6")
                txt(x+w/2,cy+RH/2,fmt(g[3][0][k]*fac,dec,False),21,base,False,True,True,w-8)
                for j in (1,2):
                    v=diff(g,f,j)
                    favorable=v*sign>0
                    tx=x+w*j
                    box(tx+1,cy,w-1,RH-1,paint(v,maxima[z],favorable) if v else "#F7F9FA")
                    if v:
                        txt(tx+w/2,cy+RH/2,fmt(v,dec),22,good if favorable else bad,True,True,True,w-9)
                    else:
                        box(tx+w//2-3,cy+RH//2-3,6,6,"#ADBDC5")
        y+=height+8
    box(margin,end+6,W-2*margin,2,rule)
    txt(margin,end+42,"读图",22,base,True)
    txt(margin+88,end+42,"箭头标明指标有利方向。底色越深，该列绝对差越大。灰点表示归档数值相同。各列尺度独立，颜色不代表统计显著性或验收结论。",22,sub,limit=W-2*margin-92)
    txt(margin,end+88,"安全",22,base,True)
    txt(margin+88,end+88,"净距取两车有向包围盒的最小间距。TTC 为前向接近条件下的最小碰撞时间，上限 10 s。暴露时间为 TTC 低于 2 s 的累计时长。",22,sub,limit=W-2*margin-92)
    ego=sum(g[3][1]["ego"]==g[3][2]["ego"] for g in group)
    actors=sum(len({d["actors"] for d in g[3]})==1 for g in group)
    txt(margin,end+134,"配对",22,base,True)
    txt(margin+88,end+134,f"同场景、同种子独立闭环。三种输入的周车轨迹在 {actors}/{total} 组中逐帧一致。MGS 与约束版的自车运动和控制在 {ego}/{total} 组中逐帧一致。核对精度以 25 ms 轨迹日志为准。",22,sub,limit=W-2*margin-92)
    return im.resize((W,H),Image.Resampling.LANCZOS)
def describe(group):
    t=len(group)
    text=["# 常规六场景的纵向预测修正","",
          "![常规六场景逐种子对照]("+STEM+".png)","",
          "三组均使用第五章联合控制，按同场景同种子比较。P2 在这六个场景采用预定脚本预测。"
          "六维 MGS 和约束版共用同一权重与 3 s 热身。约束版将纵向位置拟合为分段恒加速度轨迹，"
          "每段 0.2 s，预测速度非负，加速度在 −5 至 +3 m/s²。该限制不施加于自车控制器或仿真周车。","",
          "| 输入 | 成功 | 碰撞 | 越界 | 故障停车 | 提前结束 | 外层求解非零 |",
          "|---|---:|---:|---:|---:|---:|---:|"]
    for j,label in enumerate(LABELS):
        text.append(f"| {label} | "+" | ".join(f"{sum(bool(g[3][j][k]) for g in group)}/{t}" for k in FLAGS)+" |")
    text+=["","## 约束版在哪些试验中改变了闭环",""]
    for b in [0,1]:
        matches=sum(same(g,2,b) for g in group)
        same_motion=sum(g[3][2]["ego"]==g[3][b]["ego"] for g in group)
        changed="、".join(brief(g) for g in group if not same(g,2,b))
        text.append(f"- 相对 {LABELS[b]}，六项指标原值相同 {matches}/{t} 组，自车运动与控制逐帧相同 {same_motion}/{t} 组。"+
                    (f"指标变化见 {changed}。" if changed else ""))
    text+=["","下表按**改善 / 相同 / 变差**统计组数，右列列出约束版相对 P2 最不利的一次差值。"
           "均速只评价效率。按归档原值判断方向，微小差异需结合输出精度理解。","",
           "| 指标 | MGS 相对 P2 | 约束相对 P2 | 约束相对 MGS | 约束相对 P2 的最不利变化 |",
           "|---|---:|---:|---:|---|"]
    for f in FIELDS:
        parts=[]
        for j,b in ((1,0),(2,0),(2,1)):
            changes=[diff(g,f,j,b)*f[-1] for g in group]
            pos=sum(u>0 for u in changes)
            neg=sum(u<0 for u in changes)
            parts.append(f"{pos} / {t-pos-neg} / {neg}")
        worst=min(group,key=lambda g:diff(g,f,2)*f[-1])
        amount=diff(worst,f,2)
        change=brief(worst)+" "+fmt(amount,f[4])+" "+f[2] if amount*f[-1]<0 else "—"
        text.append(f"| {f[1]} | "+" | ".join(parts)+" | "+change+" |")
    text+=["","## 约束版与原六维 MGS 的直接对比","",
           "仅展开六项中至少一项发生变化的组。数值为约束版减原六维 MGS。","",
           "| 试验 | 净距 mm | TTC s | TET s | 均速 km/h | 纵向加加速度 RMS m/s³ | 横向加速度峰值 m/s² |",
           "|---|---:|---:|---:|---:|---:|---:|"]
    for g in group:
        if same(g,2,1):continue
        text.append("| "+brief(g)+" | "+" | ".join(fmt(diff(g,f,2,1),f[4]) if diff(g,f,2,1) else "0" for f in FIELDS)+" |")
    if all(same(g,2,1) for g in group):
        text.append("| 无差异组 | 0 | 0 | 0 | 0 | 0 | 0 |")
    packets=sum(g[3][2]["audit"]["网络输出轨迹数"] for g in group)
    kn=sum(g[3][2]["audit"]["核验纵向点数"] for g in group)
    max_err=max(g[3][2]["audit"]["轨迹重构最大偏差_m"] for g in group)
    same_actors=sum(len({d["actors"] for d in g[3]})==1 for g in group)
    warm=sum(g[3][1]["warm"]==g[3][2]["warm"] for g in group)
    text+=["","## 复核范围","",
       f"逐一检查约束版的 {packets:,} 条输出、{kn:,} 个预测点，"
       f"由当前纵向速度和保存的加速度逐段积分，纵向位置最大重构差 {max_err:.2e} m。"
       "横向坐标与该次推理修正前的横向坐标逐值相同。两次独立闭环的后续网络输入可能不同。","",
       f"按 25 ms 记录核对，三组周车轨迹逐帧相同 {same_actors}/{t} 组。"
       f"原六维 MGS 与约束版在热身期自车运动与控制相同 {warm}/{t} 组。"
       "净距取车身有向包围盒间最小距离。最低 TTC 封顶 10 s，TET 累计 TTC 严格低于 2 s 的时长。各项最小值可能来自不同车辆或时刻。","",
       "[逐种子 CSV]("+STEM+".csv)包含所有原值、两两差值、相对变化和来源校验值。"
       "原值为零时不计算相对变化。每个场景仅三个种子。",""]
    return "\n".join(text)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true",help="Inspect completed triples, do not write")
    args=parser.parse_args()
    g=collect(args.check)
    if args.check and not g:
        print("No verified regular cases available yet.")
        return
    check(args.check or len(g)==18,"Need all 18 triples")
    out=[detailed(x) for x in g]
    image=render(g)
    md=describe(g)
    if not args.check:
        image.save(HERE/(STEM+".png"),dpi=(180,180))
        with (HERE/(STEM+".csv")).open("w",encoding="utf-8-sig",newline="") as f:
            w=csv.DictWriter(f,fieldnames=list(out[0]))
            w.writeheader()
            w.writerows(out)
        (HERE/(STEM+".md")).write_text(md,encoding="utf8")
    print("triples",len(g),"image",image.size,"written",not args.check)
    for j,b in ((1,0),(2,0),(2,1)):
        print(j,"vs",b,"same-six",sum(same(x,j,b) for x in g),
              "same-motion",sum(x[3][j]["ego"]==x[3][b]["ego"] for x in g))
if __name__=="__main__":main()
