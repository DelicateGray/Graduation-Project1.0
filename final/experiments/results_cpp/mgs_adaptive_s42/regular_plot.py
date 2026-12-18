"""Compare 18 verified same-seed regular CarSim quartets, plus CO-01 run 2.

python -B regular_plot.py          # requires all 72 verified runs
python -B regular_plot.py --check  # verify inputs and dry-render without saving
python -B regular_plot.py --co     # CO-01 run 2 only
"""
from pathlib import Path
from functools import lru_cache
import argparse
import csv
import hashlib
import json
import sys
import re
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
DIRS=(HERE.parent/"p2_matrix_1216",HERE.parent/"mgs_hd_causal_v1_s42",HERE.parent/"mgs_project_s42",HERE)
sys.dont_write_bytecode=True
sys.path.insert(0,str(DIRS[0]))
import geometry_audit as geo
SCENES=("CI-01","CO-01","LC-01","DN-01","BS-01","CH-01")
LABELS=("P2","六维MGS","全时段","自适应")
PAIRS=tuple((j,b) for j in range(1,4) for b in range(j))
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
STEM="常规六场景四源逐种子对照"
COSTEM="CO01第2组四源时序复核"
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

def verify_projection(state,xy,raw,accel,steady):
    # Independently reconstruct equal-duration, constant-acceleration segments.
    # The model positions are the target, not ground truth from the simulator.
    count=len(state)
    check(state.shape==(count,7) and xy.shape==raw.shape==(count,25,2)
          and accel.shape==(count,25),"Projection shapes")
    if not count:return dict(修正轨迹数=0,核验修正纵向点数=0,轨迹重构最大偏差_m=0.,
                约束最小预测速度_mps="",约束最小预测加速度_mps2="",约束最大预测加速度_mps2="",
                首点最大纵向修正_m="",首点修正超1m次数=0,速度约束边界复算条数=0,内部速度解最大投影梯度残差="")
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
    moving=np.min(vel[:,1:],axis=1)>1e-6
    free=moving & ~steady
    res=abs(accel-np.clip(accel-grad,-5.,3.)).max(axis=1)
    check(not free.any() or np.max(res[free])<1e-6,"Projection stationarity")
    for i in np.flatnonzero(~free):
        from projection import project,movement
        d,a=project(raw[i,:,0]-x0[i,0],v0[i,0])
        if steady[i]:
            # Mode 2 enforces an additional speed-drift limit after projection.
            from policy import CONFIG
            bound=max(CONFIG["drift_min_mps"],CONFIG["drift_frac"]*v0[i,0])
            a=a*min(1.,bound/max(1.e-12,np.max(abs(np.cumsum(a)*dt))))
            d=movement(v0[i,0],a)
        check(np.max(abs(x0[i,0]+d-xy[i,:,0]))<1e-7 and np.max(abs(a-accel[i]))<1e-6,"Active speed constraint")
    return dict(修正轨迹数=count,核验修正纵向点数=25*count,
                轨迹重构最大偏差_m=float(err),约束最小预测速度_mps=float(vel.min()),
                约束最小预测加速度_mps2=float(accel.min()),约束最大预测加速度_mps2=float(accel.max()),
                首点最大纵向修正_m=float(abs(delta[:,0]).max()),首点修正超1m次数=int(sum(abs(delta[:,0])>1.)),
                速度约束边界复算条数=int((~moving).sum()),
                内部速度解最大投影梯度残差=float(np.max(res[free])) if free.any() else "")

def projection_audit(folder,man,stamp,adaptive):
    hashes=stamp["files"]
    variant="adaptive" if adaptive else "project"
    check(stamp["intervention"]==man["intervention"]==variant and
          stamp["adapter"]==man["launcher"]==sha(folder.parents[3]/("run_"+variant+".py")) and
          stamp["projection"]==man["projection"]==sha(HERE/"projection.py"),"Intervention")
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
    check(np.isnan(xy[~use]).all() and np.isnan(raw[~use]).all(),folder)
    if adaptive:
        check(sha(folder/"mode.npy")==hashes["mode.npy"] and
              stamp["policy"]==man["policy"]==sha(HERE/"policy.py"),"Policy")
        mode=np.load(folder/"mode.npy",allow_pickle=False)
        check(mode.shape==use.shape and np.issubdtype(mode.dtype,np.integer) and
              (mode>=0).all() and (mode[~use]==0).all(),"Adaptive modes")
        modified=mode>0
        from policy import test_packet, CONFIG
        check(man["thresholds"]==CONFIG and stamp["modes"]==[
              int(np.sum(use & (mode==0))),int(np.sum(mode==1)),int(np.sum(mode==2))],"Mode counts")
        for frame,actor in zip(*np.nonzero(use)):
            h=state[frame-CONFIG["stable_samples"]+1:frame+1,actor]
            m,_=test_packet(h,raw[frame,actor],int(mode[frame-1,actor]))
            check(m==mode[frame,actor],(folder,frame,actor,m,"mode"))
    else:
        modified=use
        mode=np.zeros_like(use,dtype=int)
    untouched=use & ~modified
    check(np.isnan(accel[~modified]).all() and np.isfinite(raw[use]).all(),folder)
    check(np.array_equal(raw[untouched],xy[untouched]),"Coordinates changed with mode 0")
    check(np.array_equal(raw[use][:,:,1],xy[use][:,:,1]),"Lateral coordinates changed")
    a=dict(网络输出轨迹数=int(use.sum()),保留原预测轨迹数=int(untouched.sum()),
           横向完全相同点数=int(use.sum()*25),修正占比_pct=round(100*modified.sum()/use.sum(),6))
    if adaptive:
        a["横向活动修正轨迹数"]=int((mode==1).sum())
        a["低速平稳修正轨迹数"]=int((mode==2).sum())
    a.update(verify_projection(state[modified],xy[modified],raw[modified],accel[modified],mode[modified]==2))
    check(stamp["replaced_knots"]==25*a["修正轨迹数"],"Replaced knots")
    return a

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
        if index>=2:
            audit=projection_audit(folder,man,stamp,index==3)
    t=rows(folder/traj)
    check(len(t)==round(float(r["t_end"])*40)+1 and
          all(abs(float(k["t"])-j*.025)<1e-8 for j,k in enumerate(t)),name)
    d={k:float(r[k]) for k in [f[0] for f in FIELDS]+list(FLAGS)+
       ["t_end","lane_changes","plan_switches","dx_m","delta_max_deg","min_thw_s","lead_brake_frames"]}
    check(all(math.isfinite(d[k]) for k,*_ in FIELDS) and d["success"]==stamp["success"],name)
    d["ego"]=fingerprint([[q[k] for k in MOTION] for q in t])
    d["warm"]=fingerprint([[q[k] for k in MOTION] for q in t if float(q["t"])<3])
    d["actors"]=fingerprint([[q["t"]]+[q[f"a{j}_{k}"] if int(q[f"a{j}_valid"]) else 0
                            for j in range(1,6) for k in ("valid","x","y","vx","vy","yaw")] for q in t])
    d["path"]=str(folder.relative_to(HERE.parent))
    d["stamp"]=sha(folder/"verified.json")
    d["audit"]=audit
    return config,d

def collect(partial=False,co_only=False):
    man=[read(p/"manifest.json") for p in DIRS]
    check(man[0]["runner_sha256"]==man[1]["p2"]==man[2]["p2"]==man[3]["p2"],"P2 mismatch")
    for k in ("model","runner","runtime","stats_sha"):
        check(man[1][k]==man[2][k]==man[3][k],k)
    check(sha(HERE/"projection.py")==sha(HERE.parent/"mgs_ci7_forensics/projection.py")==man[2]["projection"] and
          man[2]["limits"]==[-5.,3.] and man[2]["regularization"]==.04 and man[2]["dt"]==.2,
          "Projection version")
    group=[]
    for s in SCENES:
        for i in (1,2,3):
            if co_only and (s,i)!=("CO-01",2):continue
            path=HERE/"runs"/s/str(i)/"joint_k2/verified.json"
            if not path.is_file() and partial:continue
            cfg,data=zip(*(case(j,s,i,man[j]) for j in range(4)))
            check(cfg[3]==cfg[2]==cfg[1]==dict(cfg[0],scheduled_oracle=False,input_profile="mgs_pipe_v1",oracle_fill=False),
                  (s,i,"case configuration"))
            group.append((s,i,cfg[3]["seed"],data))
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
        for k,name in zip(FLAGS+("t_end","min_thw_s","lane_changes","plan_switches","dx_m","delta_max_deg","lead_brake_frames"),
                  ("成功","碰撞","越界","故障停车帧","提前终止","求解非零次数","时长_s","最低THW_s","换道次数","规划切换次数","行程_m","转角峰值_deg","前车应急制动帧")):
            row[tag+name]=d[k]
    for j,ref in PAIRS:
        tag=LABELS[j]+"相对"+LABELS[ref]
        for key,desc in [("ego","自车状态与控制"),("actors","周车状态"),("warm","热身段自车状态与控制")]:
            row[tag+desc+"逐帧相同"]=int(obs[j][key]==obs[ref][key])
        row[tag+"六项相同"]=int(same(g,j,ref))
    for f in FIELDS:
        k,name,unit,scale,prec,sign=f
        for label,d in zip(LABELS,obs):
            row[name+"_"+label+"_"+unit]=format(d[k]*scale,".10g")
        for j,ref in PAIRS:
            label=name+"_"+LABELS[j]+"减"+LABELS[ref]
            row[label+"_"+unit]=format(diff(g,f,j,ref),".10g")
            row[label+"_pct"]=format(diff(g,f,j,ref)*100/(obs[ref][k]*scale),".8g") if obs[ref][k] else ""
    for tag,d in zip(LABELS,obs):
        row[tag+"目录"]=d["path"]
        row[tag+"核验记录SHA256"]=d["stamp"]
        row.update({tag+k:v for k,v in d["audit"].items()})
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
    check(total>0,"No completed quartets")
    fontdir=Path(os.environ.get("WINDIR","C:/Windows"))/"Fonts"
    bg="#FFFFFF";base="#173649";ink="#132E40";sub="#456172";rule="#CBD8DD"
    good="#00675E";bad="#A63819"
    margin=48;lead=304;w=118;space=12;band=4*w+space
    W=2*margin+lead+6*band
    RH=54;top=310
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
    txt(margin,58,"常规六场景  /  四种预测方案对联合闭环的影响",43,ink,True)
    txt(W-348,58,f"第五章联合  ·  {total} 组配对",25,sub,True,limit=300)
    txt(margin,115,"P2 使用预定脚本。原六维 MGS 不做修正。全时段对每条网络轨迹施加纵向约束，自适应仅对满足条件的轨迹施加约束。两者均保留该次网络的横向预测。",25,sub)
    # All counts refer to complete paired comparisons. Never infer safety from colour alone.
    box(margin,152,W-2*margin,64,"#EAF2F5")
    group1="    ".join(f"{tag} {tally(j,'success')}/{total}" for j,tag in enumerate(LABELS))
    group2="    ".join(f"{LABELS[j]} {sum(mint(g,j) for g in group)}/{total}" for j in (1,2,3))
    txt(margin+24,184,"成功组数",24,base,True)
    txt(margin+151,184,group1,24,base,False,limit=730)
    box(margin+933,166,2,36,"#B6C8D3")
    txt(margin+974,184,"六项与 P2 相同",24,base,True)
    txt(margin+1188,184,group2,24,base,False,limit=600)
    box(margin+1850,166,2,36,"#B6C8D3")
    txt(margin+1900,184,"差值 = 方案 − P2",24,base,True,limit=286)
    for x,tone,t in ((2260,good,"有利"),(2430,bad,"不利"),(2600,"#A6B7C2","数值相同")):
        box(margin+x,174,20,20,tone)
        txt(margin+x+32,184,t,23,base)
    left=margin+lead
    maxima=[max([abs(diff(g,f,j)) for g in group for j in (1,2,3)]+[1.e-30]) for f in FIELDS]
    box(margin,232,lead-6,74,base)
    for x,name in ((54,"场景"),(136,"组"),(228,"随机种子")):
        txt(margin+x,269,name,22,"white",True,center=True)
    for z,f in enumerate(FIELDS):
        k,name,unit,fac,dec,sign=f
        x=left+band*z
        box(x,232,4*w,40,base if z<3 else "#315264")
        txt(x+2*w,252,name+(" ↑" if sign>0 else " ↓")+"   "+unit,22,"white",True,center=True,limit=4*w-18)
        box(x,272,4*w,34,"#DFE9EE")
        for j,t in enumerate(("P2","Δ MGS","Δ 全时段","Δ 自适应")):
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
                for j in (1,2,3):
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
    txt(margin+88,end+42,"箭头标明指标有利方向。底色越深，该列绝对差越大。灰点表示归档数值相同。各指标尺度独立，颜色不代表统计显著性或验收结论。",22,sub,limit=W-2*margin-92)
    txt(margin,end+88,"安全",22,base,True)
    txt(margin+88,end+88,"净距取两车有向包围盒的最小间距。TTC 为前向接近条件下的最小碰撞时间，上限 10 s。暴露时间为 TTC 低于 2 s 的累计时长。",22,sub,limit=W-2*margin-92)
    ego=sum(g[3][1]["ego"]==g[3][3]["ego"] for g in group)
    actors=sum(len({d["actors"] for d in g[3]})==1 for g in group)
    txt(margin,end+134,"配对",22,base,True)
    txt(margin+88,end+134,f"同场景、同种子独立闭环。四种输入的周车轨迹在 {actors}/{total} 组中逐帧一致。六维 MGS 与自适应版的自车运动和控制在 {ego}/{total} 组中逐帧一致。核对精度以 25 ms 轨迹日志为准。",22,sub,limit=W-2*margin-92)
    return im.resize((W,H),Image.Resampling.LANCZOS)

def describe(group):
    t=len(group)
    def count(j,field):
        return sum(g[3][j]["audit"][field] for g in group)
    n=count(3,"网络输出轨迹数")
    nmod=count(3,"修正轨迹数")
    count_same=sum(same(g,3,1) for g in group)
    diff_motion=sum(g[3][3]["ego"]!=g[3][1]["ego"] for g in group)
    text=["# 常规六场景的四版闭环对照","",
          f"同一场景、同一种子的四次独立闭环组成一组，共 {t} 组。"
          f"自适应修正了 {nmod:,}/{n:,} 条网络轨迹（{nmod/n:.2%}）。"
          f"与六维 MGS 相比，{count_same}/{t} 组六项指标相同，{diff_motion}/{t} 组的自车运动或控制记录发生变化。","",
          "![逐种子四源对照]("+STEM+".png)","",
          "四版均为第五章联合控制。P2 在这六个场景用预定脚本预测，另外三版共用六维 MGS 权重和 3 s 热身。"
          "全时段修正处理所有网络轨迹，自适应按每个目标、每次更新分别决定。"
          f"自适应触发中，横向活动 {count(3,'横向活动修正轨迹数'):,} 条，低速平稳 {count(3,'低速平稳修正轨迹数'):,} 条。"
          "两者将纵向位置拟合为每段 0.2 s 的恒加速度轨迹，预测速度非负，加速度限于 −5 至 +3 m/s²。低速平稳分支另限制速度漂移。"
          "约束只施加于周车预测。","",
          "| 输入 | 成功 | 碰撞 | 越界 | 故障停车 | 提前结束 | 外层求解非零 | 前车应急制动 |",
          "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for j,label in enumerate(LABELS):
        text.append(f"| {label} | "+" | ".join(f"{sum(bool(g[3][j][k]) for g in group)}/{t}" for k in FLAGS+("lead_brake_frames",))+" |")
    text+=["","## 自适应与三种基准的差异",""]
    for b in (0,1,2):
        matches=sum(same(g,3,b) for g in group)
        same_motion=sum(g[3][3]["ego"]==g[3][b]["ego"] for g in group)
        changed="、".join(brief(g) for g in group if not same(g,3,b))
        text.append(f"- 相对 {LABELS[b]}，六项指标相同 {matches}/{t} 组，自车运动与控制逐帧相同 {same_motion}/{t} 组。"+
                    (f"指标变化见 {changed}。" if changed else ""))
    if t==18:
        worse=lambda g,b:any(diff(g,f,3,b)*f[-1]<0 for f in FIELDS[:3])
        check(not any(worse(g,1) for g in group),"Reassess MGS safety")
        check([g[:2] for g in group if worse(g,0)]==[("CO-01",2),("BS-01",2)],"Reassess P2 safety")
        check([g[:2] for g in group if not same(g,3,1)]==[("CO-01",3),("CH-01",3)],"Reassess differences")
        text+=["","**相对六维 MGS，18 组中没有出现最小净距减少、最低 TTC 降低或 TET 增长。** "
               "CO-01 和 CH-01 的第 3 组均回到 P2 的六项指标值。CH-01 第 3 组同时出现均速微降和横向加速度峰值微升。","",
               "相对 P2，BS-01 第 2 组的净距减少 2.22 mm，最低 TTC 降低 0.17295 s。"
               "CO-01 第 2 组的最低 TTC 降低 0.00319 s。这两组自适应与原六维 MGS 的自车记录相同。"
               "LC-01 第 2 组的净距增加 33.88 mm，TET 减少 0.100 s，横向加速度峰值增加 0.10334 m/s²。"]
    text+=["","各列为**改善 / 相同 / 变差**的组数，末列为自适应相对原六维 MGS 最不利的一组。均速只评价效率。","",
           "| 指标 | 自适应对 P2 | 自适应对六维 MGS | 自适应对全时段 | 对六维 MGS 最不利变化 |",
           "|---|---:|---:|---:|---|"]
    for f in FIELDS:
        parts=[]
        for b in (0,1,2):
            changes=[diff(g,f,3,b)*f[-1] for g in group]
            pos=sum(u>0 for u in changes)
            neg=sum(u<0 for u in changes)
            parts.append(f"{pos} / {t-pos-neg} / {neg}")
        worst=min(group,key=lambda g:diff(g,f,3,1)*f[-1])
        amount=diff(worst,f,3,1)
        change=brief(worst)+" "+fmt(amount,f[4])+" "+f[2] if amount*f[-1]<0 else "—"
        text.append(f"| {f[1]} | "+" | ".join(parts)+" | "+change+" |")
    text+=["","仅列自适应与六维 MGS、全时段修正至少一方存在差别的试验。正负号表示自适应减相应基准。","",
           "| 试验 | 基准 | 净距 mm | TTC s | TET s | 均速 km/h | 纵向加加速度 RMS m/s³ | 横向加速度峰值 m/s² |",
           "|---|---|---:|---:|---:|---:|---:|---:|"]
    for g in group:
        for b in (1,2):
            if same(g,3,b):continue
            text.append("| "+brief(g)+" | "+LABELS[b]+" | "+" | ".join(fmt(diff(g,f,3,b),f[4]) if diff(g,f,3,b) else "0" for f in FIELDS)+" |")
    maxerr=max(g[3][j]["audit"]["轨迹重构最大偏差_m"] for g in group for j in (2,3))
    actors=sum(len({d["actors"] for d in g[3]})==1 for g in group)
    warm=sum(len({d["warm"] for d in g[3][1:]})==1 for g in group)
    text+=["","## 可复核性","",
       f"以 25 ms 轨迹为准，四版周车状态逐帧一致 {actors}/{t} 组，三版 MGS 在热身期自车状态与控制一致 {warm}/{t} 组。"
       f"全时段和自适应共核验 {count(3,'核验修正纵向点数')+count(2,'核验修正纵向点数'):,} 个修正预测点，"
       f"由当前速度和拟合加速度积分重建，纵向位置最大差 {maxerr:.2e} m。"
       f"自适应的 {n-nmod:,} 条未触发轨迹两轴均与同次网络输出逐值一致。所有横向预测均未改动。"
       "闭环分歧后，两版后续观测可能不同。","",
       "净距为车身有向包围盒间最小距离。最低 TTC 封顶 10 s，TET 为 TTC 严格小于 2 s 的累计时长。"
       "各项极值可能来自不同车辆或时刻。每个场景仅三次，按归档精度判断方向，不能据微小差异推断显著改善或退化。","",
       "[逐次原值、全部两两差值、修正比例和来源校验值]("+STEM+".csv) · [CO-01 第 2 组时序复核]("+COSTEM+".md)",""]
    return "\n".join(text)


# CO-01 run 2. Recompute metrics from logged samples. The CSV kernel TTC column
# is a different diagnostic and must not be used to explain metrics' front TTC.
def blocks(mask):
    jumps=np.diff(np.r_[0,mask.astype(int),0])
    return list(zip(np.flatnonzero(jumps==1),np.flatnonzero(jumps==-1)-1))
def windows(t,mask):
    return "、".join(f"{t[i]:.3f}–{t[k]:.3f}" for i,k in blocks(mask)) or "无"
def val(v):
    return round(float(v),8) if np.isfinite(v) else ""
def plan_log(folder,stamp,t):
    log=folder/"run.log"
    check(sha(log)==stamp.get("hashes",stamp.get("files"))["run.log"],"MCTS hash")
    p={}
    for n,row in enumerate(log.read_text(errors="ignore").splitlines(),1):
        if row.startswith("[MCTS] "):
            kv=dict(s.split("=",1) for s in row.split()[1:])
            i=round(float(kv["t"])*40)
            check(i not in p and abs(t[i]-float(kv["t"]))<1e-7,"MCTS clock")
            p[i]=(float(kv["y_end"]),kv["actions"],n)
    return p
def co_trace(j,g):
    label=LABELS[j]
    results=g[3][j]
    d=HERE.parent/results["path"]
    cfg=read(d/"scenario.json")
    stamp=read(d/"verified.json")
    tr=geo.read_trace(d)
    t=tr["t"]
    code=tr["control_source"].astype(int)
    ego=geo.Vehicle(tr,"ego_",*geo.EGO)
    vroad=tr["ego_vx"]*ego.c-tr["ego_vy"]*ego.s
    lane_t,route=geo.lanes(t,ego.y)
    plan=plan_log(d,stamp,t)
    check(np.array_equal(list(plan),np.flatnonzero(tr["replanned"])),"MCTS clock")
    check(len(t)==1201 and np.array_equal(t,np.round(np.arange(len(t))*.025,3)),"CO duration")
    check(len(lane_t)==results["lane_changes"] and sum(code==2)==results["lead_brake_frames"],"CO counts")
    gaps=[];ttcs=[]
    for k,actor in enumerate(cfg["actors"],1):
        check(actor["active"] and actor["slot"]==k and tr[f"a{k}_valid"].all(),"CO slots")
        car=geo.Vehicle(tr,f"a{k}_",actor["length"],actor["width"])
        dx,dy=car.x-ego.x,car.y-ego.y
        dist=dx-ego.hx-car.hx
        closing=vroad-tr[f"a{k}_vx"]*car.c
        front=(dx>0)&(abs(dy)<ego.hy+car.hy+.3)
        ttc=np.divide(np.maximum(0,dist),closing,out=np.full_like(t,np.inf),where=front&(closing>.01))
        gaps.append(ego.gap(car))
        ttcs.append(ttc)
        if k==2:
            # At the late approach A2 is already at steady speed. After the
            # supervisor's 0.15 s delay, max closure is dv^2 / (2 * decel).
            check(np.all(car.y==0) and np.ptp(tr["a2_vx"][t>=6.425])==0,"A2 not steady")
            long=dx*ego.c+dy*ego.s
            lateral=abs(-dx*ego.s+dy*ego.c)
            lat_gate=ego.hy+car.hy*abs(ego.c)+car.hx*abs(ego.s)
            gproj=long-ego.hx-car.hx*abs(ego.c)-car.hy*abs(ego.s)
            vrel=tr["ego_vx"]-tr["a2_vx"]*ego.c
            valid=(t>=10)&(vrel>.05)&(long>0)
            service=np.where(valid,2.+.15*vrel+vrel**2/4,np.nan)
            hard=np.where(valid,2.+.15*vrel+vrel**2/8,np.nan)
            a2=dict(look=front,dtc=dist,closing=closing,lat=lateral,gate=lat_gate,gproj=gproj,
                    service=service,hard=hard,ttc=ttc,gap=gaps[-1],dx=dx,dy=dy)
    ttcs=np.array(ttcs)
    gaps=np.array(gaps)
    kt,it=np.unravel_index(ttcs.argmin(),ttcs.shape)
    kg,ig=np.unravel_index(gaps.argmin(),gaps.shape)
    low=ttcs.min(axis=0)<2
    tet=np.diff(t)[low[:-1]].sum()
    check(abs(ttcs.min()-results["min_ttc_s"])<.0003 and abs(tet-results["tet_s"])<1e-7,"CO TTC")
    check(abs(gaps.min()-results["min_gap_m"])<.0003,"CO OBB")
    check(kt==kg==1 and np.array_equal(low,ttcs[1]<2),"Reassess CO target")
    return dict(label=label,d=d,tr=tr,t=t,plan=plan,code=code,lane_t=lane_t,route=route,
                it=it,ig=ig,low=low,a=a2,v=tr["ego_vx"]*3.6,ego=ego,results=results)
def frames(z):
    a,t,tr=z["a"],z["t"],z["tr"]
    plan=None
    for i,now in enumerate(t):
        p=z["plan"].get(i)
        if p:plan=p
        yield dict(输入=z["label"],时间_s=now,自车x_m=tr["ego_x"][i],自车y_m=tr["ego_y"][i],
             自车车身纵速_kmh=val(z["v"][i]),转角_rad=tr["delta_rad"][i],左前轮扭矩_Nm=tr["T_fl"][i],
             控制源=geo.SOURCES[z["code"][i]],是否重规划=int(bool(p)),最近规划终点y_m=plan[0],
             最近动作序列=plan[1],最近规划日志行号=plan[2],A2道路纵速_mps=tr["a2_vx"][i],
             A2纵向中心差_m=val(a["dx"][i]),A2横向中心差_m=val(a["dy"][i]),
             A2车体净距_m=val(a["gap"][i]),前向横向门限内=int(a["look"][i]),
             A2纵向净距_m=val(a["dtc"][i]),A2道路闭合速度_mps=val(a["closing"][i]),
             A2前向TTC_s=val(a["ttc"][i]),A2前向TTC低于2s=int(z["low"][i]),
             A2航向投影净距_m=val(a["gproj"][i]),A2横向投影距离_m=val(a["lat"][i]),
             A2航向门限_m=val(a["gate"][i]),A2平稳速度下常规制动阈值_m=val(a["service"][i]),
             A2平稳速度下应急制动阈值_m=val(a["hard"][i]))
def predictions(z,j):
    d=z["d"]
    with np.load(d/"raw5s.npz",allow_pickle=False) as a:
        stamps=read(d/"verified.json")["files"]
        check(stamps["raw5s.npz"]==sha(d/"raw5s.npz"),"Forecast hash")
        s,post,code,t,ids=[a[k] for k in ("state","xy","code","times","ids")]
    raw=post if j==1 else np.load(d/"neural_xy.npy",allow_pickle=False)
    mode=np.load(d/"mode.npy",allow_pickle=False) if j==3 else (code==1).astype(int)*(j==2)
    check(np.allclose(t,z["t"][::2],rtol=0,atol=1e-8),"Forecast clock")
    z.update(state=s,raw=raw,post=post,mode=mode,ids=ids,code_net=code)
    for i,k in zip(*np.nonzero(code==1)):
        r=dict(输入=z["label"],更新时间_s=val(t[i]),目标="A"+str(k+1),修正标记=int(mode[i,k]),
               对应规划更新=int(2*i in z["plan"]),当前纵速_mps=val(s[i,k+1,3]),当前横速_mps=val(s[i,k+1,4]))
        if j==3:
            from policy import CONFIG,test_packet
            hist=s[i-CONFIG["stable_samples"]+1:i+1,k+1]
            m,info=test_packet(hist,raw[i,k],int(mode[i-1,k]))
            check(m==mode[i,k],"CO policy")
            r.update(异常评分=val(info[0]),横向活动=int(info[8]),低速平稳=int(info[9]),
                     近期横速峰值_mps=val(info[4]),未来2秒预测横移峰值_m=val(info[5]))
        for knot in (1,5,10,15):
            label=f"{knot*.2:g}s"
            idx=i+knot*4
            for title,x in (("原始",raw),("输出",post)):
                r[title+label+"纵向误差_m"]=val(x[i,k,knot-1,0]-s[idx,k+1,1]) if idx<len(t) else ""
        yield r
def first_difference(z,b,cols):
    a=np.column_stack([z["tr"][k] for k in cols])
    c=np.column_stack([b["tr"][k] for k in cols])
    return geo.first(z["t"],(a!=c).any(axis=1))
def same_until(u,v):
    different=np.zeros(len(u["state"]),dtype=bool)
    for key in ("state","ids","raw"):
        a,b=u[key],v[key]
        different|=~np.isclose(a,b,atol=0,rtol=0,equal_nan=True).reshape(len(a),-1).all(axis=1)
    return u["t"][::2][np.flatnonzero(different)[0]-1] if different.any() else u["t"][-1]


def co_checks(zs,g):
    p,m,f,a=zs
    check(g[:3]==("CO-01",2,3219778376),"Unexpected CO-01 seed")
    check(len({d["actors"] for d in g[3]})==1,"Actor mismatch")
    check(same_until(m,f)==7 and same_until(m,a)==30,"Reassess same-input interval")
    check(len(a["state"])==601 and first_difference(a,m,MOTION)==None and same(g,3,1),"Reassess overlap")
    check(all(a["plan"][k][:2]==m["plan"][k][:2] for k in a["plan"]) and
          len(a["plan"])==len(m["plan"]),"Overlaid MGS plans")
    check(np.all((a["mode"][:,0]==1)==((a["t"][::2]>=3)&(a["t"][::2]<=6.5))) and
          np.sum(a["mode"]>0)==71 and not np.any(a["mode"]==2),"CO mode chronology")
    check(first_difference(f,m,MOTION)==7 and first_difference(f,m,MOTION[1:7])==7.025 and
          next(k for k,v in f["plan"].items() if v[:2]!=m["plan"][k][:2])==280,"Plan divergence")
    check(f["plan"][280][:2]==(-.005,"1,7,7,7,7,7") and
          all(z["plan"][280][:2]==(3.523,"1,1,1,1,1,1") for z in [p,m,a]),"CO MCTS")
    check(f["lane_t"]==[1.425,7.525,15.375] and a["lane_t"]==[1.425,24.375] and
          a["ego"].y[280:361].min()==1.8919 and f["ego"].y[301]==1.7477,"CO crossing")
    check(blocks(f["low"])==[(461,513)] and blocks(f["code"]==2)==[(494,525)] and
          blocks(f["code"]==5)==[(526,543)] and f["it"]==494 and a["it"]==325 and
          not (a["code"]==2).any() and not a["low"].any() and not p["low"].any(),"CO TTC and brake")
    for i,key in ((475,"service"),(494,"hard")):
        q=f["a"]
        check(q["gproj"][i-1]>q[key][i-1] and q["gproj"][i]<q[key][i] and
              q["lat"][i]<q["gate"][i] and f["code"][i]-f["code"][i-1]==1,"CO threshold")
    check(all(abs(z["a"]["dx"][z["ig"]])<4.89 for z in zs),"CO parallel")
    check(np.all(f["tr"]["a2_vx"][257:]==11.0382) and f["tr"]["a2_vx"][256]>11.0382,"A2 speed")
    return True

def co_report(zs,samples):
    p,m,f,a=zs
    ad=a["results"];fc=f["results"];q=f["a"]
    idx=f["it"]
    out=["# CO-01 第 2 组为何避免了提前回中","",
         "**自适应保留了原六维 MGS 的行驶轨迹。** 相对全时段修正，"
         f"最低 TTC 从 {fc['min_ttc_s']:.5f} s 回到 {ad['min_ttc_s']:.5f} s，"
         f"TTC 低于 2 s 的时间从 {fc['tet_s']:.3f} s 降为 0，前车应急制动从 {int(fc['lead_brake_frames'])} 帧降为 0。"
         f"均速提高 {ad['v_mean_kmh']-fc['v_mean_kmh']:.4f} km/h，纵向加加速度 RMS 下降 {fc['jerk_rms']-ad['jerk_rms']:.6f} m/s³。","",
         "![CO-01 四版时序]("+COSTEM+".png)","",
         "随机种子 3219778376。四版 30 s 内周车状态逐帧一致。A1 从中道转入左道，A2 留在中道，"
         "从 5.275 s 首次观测到减速，6.425 s 起稳定在 11.0382 m/s。A3 为右后方车辆。","",
         "| 版本 | 自车车道顺序 | 跨线时刻 s | 最低 TTC / 时刻 s | TET s | 车体最小净距 m / 时刻 s | 均速 km/h | 纵向加加速度 RMS m/s³ |",
         "|---|---|---|---:|---:|---:|---:|---:|"]
    for z in zs:
        r=z["results"]
        out.append(f"| {z['label']} | {z['route']} | "+'、'.join(f'{v:.3f}' for v in z['lane_t'])+
               f" | {r['min_ttc_s']:.5f} / {z['t'][z['it']]:.3f} | {r['tet_s']:.3f} | {r['min_gap_m']:.5f} / {z['t'][z['ig']]:.3f} | {r['v_mean_kmh']:.4f} | {r['jerk_rms']:.6f} |")
    out+=["","## 7 秒时，首动作相同，后续选择不同","",
          "自适应只对 A1 在 3.000–6.500 s 的 71 条预测触发了横向活动分支，占全部 1,623 条网络预测的 4.37%。"
          "之后三车均保留原输出。全程自适应与六维 MGS 的 601 批观测、邻居编号、原始网络输出相同，"
          f"{len(a['plan'])} 次规划的动作序列与终点横向坐标相同，1,201 帧自车状态与控制相同。"
          "横向坐标沿道路法线，左道中心 y=3.5 m，中道中心 y=0。","",
          "全时段版和六维 MGS 在 0–7.000 s 的 141 批观测、邻居编号、原始网络输出相同。"
          f"7.000 s 时自车 y={a['state'][140,0,2]:.4f} m，沿道路横向速度 {a['state'][140,0,4]:.4f} m/s。"
          "两车都正向中道移动，前一拍都规划回中。此时全时段版仍规划回中，其他三版转为回左。"
          "下表为各版归档 run.log 的完整动作序列。","",
          "| 版本 | 日志行 | 7.000 s 规划序列 | 终点 y m | 前轮转角 rad | 7.500 s 实际 y m | 8.500 s 规划终点 y m |",
          "|---|---:|---|---:|---:|---:|---:|"]
    for z in zs:
        y,seq,line=z["plan"][280]
        out.append(f"| {z['label']} | {line} | `{seq}` | {y:.3f} | {z['tr']['delta_rad'][280]:.6f} | {z['ego'].y[300]:.4f} | {z['plan'][340][0]:.3f} |")
    out+=["","7.000 s 首次出现控制差异，7.025 s 自车状态开始分离。尽管 7.500 s 两条规划均重新指向左道，"
          "全时段版在 7.525 s 已跨过 1.75 m 的车道线，y=1.7477 m。自适应在 7.600 s 的局部低点 y=1.8919 m，仍留在左道。"
          "8.500 s 首动作又相同，此时两车所属车道不同，规划终点仍不同。","",
          "## 为何没有修正 A2","",
          "7.000 s 的 3 个目标均不满足横向活动或低速平稳条件。A2 虽有较大异常分数，但近期横速为 0，"
          "当前纵速高于低速门限 4 m/s。表中误差为在该次共同观测下的预测减去后续实测纵坐标，正数表示预测偏前。","",
          "| 目标 | 异常分数 | 自适应模式 | 原始 0.2 s 误差 m | 全时段 0.2 s 误差 m | 原始 3 s 误差 m | 全时段 3 s 误差 m |",
          "|---|---:|---:|---:|---:|---:|---:|"]
    for k in range(1,4):
        r,h=[next(x for x in samples if x["更新时间_s"]==7 and x["目标"]==f"A{k}" and x["输入"]==lab)
             for lab in (LABELS[3],LABELS[2])]
        check(not r["修正标记"] and not r["横向活动"] and not r["低速平稳"],"CO policy 7 s")
        out.append(f"| A{k} | {r['异常评分']:.3f} | 保留 | {r['输出0.2s纵向误差_m']:+.4f} | {h['输出0.2s纵向误差_m']:+.4f} | {r['输出3s纵向误差_m']:+.4f} | {h['输出3s纵向误差_m']:+.4f} |")
    out+=["","全时段修正降低了 A2 这两个时点的位置误差，但当时 A1、A3 的预测也同时改变。"
          "本次配对能定位规划分歧，无法把变化单独归因于 A2 的某个预测点。7 s 之后各闭环使用自己的新观测。","",
          "## 为何出现应急制动","",
          "四版最低 TTC 均对应 A2。按 metrics.cpp 第 182–191 行逐帧复算，"
          "A2 位于前方且横向中心差绝对值小于 2.165 m 时才进入统计，"
          "道路纵向闭合速度须大于 0.01 m/s。轨迹中的 a2_ttc_s 是冲突核诊断，采用不同定义。","",
          f"- 全时段版在 {windows(f['t'],f['low'])} s 共 {int(f['low'].sum())} 帧低于 2 s。"
          f"12.350 s 时纵向净距 {q['dtc'][idx]:.4f} m、道路闭合速度 {q['closing'][idx]:.4f} m/s，"
          f"两者相除得到 {q['ttc'][idx]:.5f} s。自适应版此时与 A2 横向中心差 {abs(a['a']['dy'][idx]):.4f} m，已在相邻车道。",
          f"- 11.875 s 全时段版沿自车航向的投影间距降至 {q['gproj'][475]:.4f} m，低于常规制动门限 {q['service'][475]:.4f} m，开始限速。"
          f"12.325 s 投影间距仍为 {q['gproj'][493]:.4f} m，稍高于应急门限 {q['hard'][493]:.4f} m。"
          f"12.350 s 为 {q['gproj'][494]:.4f} m，跌破 {q['hard'][494]:.4f} m 门限，触发应急制动。"
          "2 s 是暴露时间的统计门限。",
          f"- 应急制动持续 {windows(f['t'],f['code']==2)} s 共 32 帧，"
          f"随后 {windows(f['t'],f['code']==5)} s 释放制动。"
          f"最低车速 {f['v'].min():.2f} km/h 出现在 {f['t'][f['v'].argmin()]:.3f} s，15.375 s 重新进入左道。","",
          f"四版全程最小车体净距均来自与 A2 并行时。全时段版追近阶段（10–14 s）的最小车体净距为 {q['gap'][400:561].min():.4f} m。"
          f"全程最小净距相对自适应只减少 {(ad['min_gap_m']-fc['min_gap_m'])*1000:.2f} mm，无法单独反映追近时的速度风险。","",
          "## 复核说明","",
          "原始指标取 metrics_ch5kernel_carsim.csv。25 ms 轨迹有舍入，复算 TTC 与净距的末位可略有差异。"
          "各时间区间给出首帧与末帧时刻，累计时长按帧数乘采样间隔。"
          "应急门限按冻结版 brake_supervisor.hpp 的稳定前车分支复算，使用自车航向投影、0.15 s 延时、2 m 净空及常规/应急减速度 2/4 m/s²。"
          "CSV 仅在 10 s 后、A2 位于车前且仍在接近时列出这两条门限，实际介入由控制源记录确认。","",
          "[逐控制帧记录](CO01第2组逐帧.csv) · [逐目标预测与选择](CO01第2组逐目标预测.csv) · [四版常规对照]("+STEM+".md)","",
          "逐目标表仅列三版 MGS 的有效网络预测，修正标记 0 表示保留，1 表示修正，2 表示低速平稳修正并限制速度漂移。"
          "异常指标仅在自适应版列出。尾端没有完整后续实测时，误差留空。",""]
    return "\n".join(out)


def co_figure(zs):
    p,m,f,a=zs
    W,H,S=2280,1660,2
    im=Image.new("RGB",(W*S,H*S),"white")
    pen=ImageDraw.Draw(im)
    ink="#142F44";sub="#445D71";rule="#D4DFE5";gray="#596280"
    teal="#00766C";clay="#BC4821";rose="#FBEDE7"
    @lru_cache(maxsize=60)
    def font(size,b,mono):
        ff=("consolab.ttf" if b else "consola.ttf") if mono else ("msyhbd.ttc" if b else "msyh.ttc")
        return ImageFont.truetype(str(Path(os.environ.get("WINDIR","C:/Windows"))/"Fonts"/ff),size*S)
    def txt(x,y,word,size=25,c=ink,b=False,align="left",limit=None,mono=False):
        word=str(word)
        face=font(size,b,mono)
        l,u,r,v=pen.textbbox((0,0),word,font=face)
        if limit and r-l>limit*S:return txt(x,y,word,size-1,c,b,align,limit,mono)
        x0=(l+r)/2 if align=="center" else r if align=="right" else l
        pen.text((x*S-x0,y*S-(u+v)/2),word,font=face,fill=c)
    def box(x,y,w,h,c):pen.rectangle((x*S,y*S,(x+w)*S-1,(y+h)*S-1),fill=c)
    def line(x1,y1,x2,y2,c,w=2):
        pen.line((x1*S,y1*S,x2*S,y2*S),fill=c,width=int(w*S))
    def dash(x1,y1,x2,y2,c,w=2,on=12,off=8):
        r=math.hypot(x2-x1,y2-y1)
        for k in range(0,math.ceil(r),on+off):
            u,v=k/r,min(1,(k+on)/r)
            line(x1+u*(x2-x1),y1+u*(y2-y1),x1+v*(x2-x1),y1+v*(y2-y1),c,w)
    def point(x,y,c,r=8):
        pen.ellipse(((x-r)*S,(y-r)*S,(x+r)*S,(y+r)*S),fill=c,outline="white",width=2*S)
    x0,x1=155,1583
    def X(t):return x0+(x1-x0)*(t-5)/12
    box(0,0,W,9,teal)
    txt(55,72,"CO-01 第 2 组    |    自适应保留左道行驶，避开中道慢车",44,ink,True)
    txt(W-52,74,"第五章联合   ·   种子 3219778376",25,sub,True,"right")
    txt(55,133,"全时段修正与原六维 MGS 在 7 s 作出不同的后续规划。自适应此时保留三个目标的原预测，30 s 自车运动与控制均与原六维 MGS 重合。",27,sub,False,limit=W-110)
    for x,c,title in [(56,teal,"自适应与六维 MGS 重合"),(550,clay,"全时段修正"),(883,gray,"P2 预定脚本")]:
        if c==gray:dash(x,196,x+80,196,c,4)
        else:line(x,196,x+80,196,c,7)
        txt(x+100,196,title,25,c,True)
    txt(W-55,196,"下图放大 5–17 s    ·    底表统计全程 30 s",24,sub,False,"right")
    panels=[
      ("规划终点 y   /   m",-.45,4.0,[0,1.75,3.5],"7.000 s    后续动作分开",
       ["首动作均为 1。全时段后五步均为 7，","终点指向中道。其他三版后五步均为 1，","终点仍在左道。"],clay),
      ("自车中心 y   /   m",-.25,3.95,[0,1.75,3.5],"7.525 s    仅全时段跨线",
       ["全时段版跨过 y = 1.75 m 的分界线，回到中道。","自适应在 7.600 s 降至 1.8919 m 后回升，","仍在左道。A2 留在中道，车速约 39.7 km/h。"],ink),
      ("中道 A2 前向 TTC   /   s",0,6.3,[0,2,4,6],"12.350 s    全时段 TTC 最低",
       ["纵向净距 4.512 m，闭合速度 3.913 m/s。","全时段有 53 帧低于 2 s，累计 1.325 s。","缺线表示不满足前向接近条件或 TTC 超过 6 s。"],clay),
      ("自车纵向速度   /   km/h",32,61,[35,45,55,60],"12.350–13.125 s    应急制动",
       ["全时段触发前车应急制动 32 帧。","13.725 s 车速降至 35.21 km/h，","15.375 s 重新进入左道。其他三版无应急制动。"],clay)]
    for q,(title,lo,hi,ticks,headline,body,color) in enumerate(panels):
        top=287+q*249
        h=181
        def Y(v):return top+h*(hi-v)/(hi-lo)
        txt(55,top-30,title,26,ink,True)
        box(x0,top,x1-x0,h,"#F6F9FA")
        if q==2:box(x0,Y(2),x1-x0,Y(0)-Y(2),rose)
        if q==3:box(X(12.35),top,X(13.15)-X(12.35),h,rose)
        for k in range(5,18):
            line(X(k),top,X(k),top+h,rule,1)
            if q==3:txt(X(k),top+h+25,k,23,sub,False,"center",mono=True)
        for v in ticks:
            line(x0,Y(v),x1,Y(v),rule,1)
            txt(x0-18,Y(v),f"{v:g}",22,sub,False,"right",mono=True)
        dash(X(7.),top,X(7.),top+h,"#9F8053",2)
        dash(X(12.35),top,X(12.35),top+h,"#B68268",2)
        if q==1:dash(x0,Y(1.75),x1,Y(1.75),"#8B795C",2)
        if q==2:dash(x0,Y(2),x1,Y(2),clay,2)
        for z,c,width in [(f,clay,6),(a,teal,6),(p,gray,3)]:
            if q==0:
                last=0
                vals=[]
                for i in range(len(z["t"])):
                    if i in z["plan"]:last=z["plan"][i][0]
                    vals.append(last)
                vals=np.asarray(vals)
            elif q==1:vals=z["ego"].y
            elif q==2:vals=z["a"]["ttc"]
            else:vals=z["v"]
            xs=z["t"]
            valid=(xs>=5)&(xs<=17)&(vals>=lo)&(vals<=(6 if q==2 else hi))
            for i,j in blocks(valid):
                for k in range(i+1,j+1):
                    l,r=X(xs[k-1]),X(xs[k]);u,v=Y(vals[k-1]),Y(vals[k])
                    if q==0 and v!=u:
                        if c==gray:dash(r,u,r,v,c,width)
                        else:line(r,u,r,v,c,width)
                        v=u
                    if c!=gray or k%7<4:line(l,u,r,v,c,width)
        for stamp,value,clr,word,dx,dy in [
            [(7.,-.005,clay,"−0.005",-100,-26),(7.,3.523,teal,"3.523",-84,30)],
            [(7.525,1.7477,clay,"7.525 s",15,32),(7.60,1.8919,teal,"1.8919 m",4,-53)],
            [(8.125,4.8783,teal,"4.878 s",17,-28),(12.35,1.15324,clay,"1.153 s",24,15)],
            [(13.725,f["v"].min(),clay,"35.21 km/h",20,-35)]
        ][q]:
            point(X(stamp),Y(value),clr)
            txt(X(stamp)+dx,Y(value)+dy,word,22,clr,True,mono=True)
        box(1620,top-2,605,h+4,"#F1F6F7")
        box(1620,top-2,5,h+4,color)
        txt(1648,top+28,headline,26,color,True,limit=555)
        for l,word in enumerate(body):txt(1648,top+77+l*37,word,23,sub,limit=552)
    txt(x1+40,1240,"时间 / s",21,sub)
    xs=[175,515,899,1136,1350,1592,1850,2092]
    labels=["预测方案","跨线时刻   s","最小净距   m","最低 TTC   s","TET   s","应急制动帧","均速   km/h","纵向 jerk RMS   m/s³"]
    box(55,1290,W-110,49,ink)
    for x,t in zip(xs,labels):txt(x,1314,t,22,"white",True,"center")
    for j,z in enumerate(zs):
        row=1339+j*52
        box(55,row,W-110,51,["#F2F5F8","#F7FBFB","#FFF2EA","#E6F4EF"][j])
        r=z["results"]
        fields=[z["label"],' / '.join(f'{s:.3f}' for s in z["lane_t"]),f'{r["min_gap_m"]:.5f}',
            f'{r["min_ttc_s"]:.5f}',f'{r["tet_s"]:.3f}',int(r["lead_brake_frames"]),f'{r["v_mean_kmh"]:.4f}',f'{r["jerk_rms"]:.6f}']
        for col,(x,word) in enumerate(zip(xs,fields)):
            txt(x,row+26,word,24,([gray,teal,clay,teal][j] if not col or j>=2 else ink),j>=2 or not col,"center",mono=bool(col))
    txt(55,1583,"TET 按 TTC 小于 2 s 的控制帧累计。最低 TTC 和最小净距均来自 A2，发生时刻不同。四版最小净距都在并排行驶时出现。",23,sub,limit=W-110)
    txt(55,1623,"规划终点按 0.5 s 间隔显示最近一次决策，状态与控制每 25 ms 采样。标注区间为首末采样时刻。图中 y = 3.5 m 为左道中心，y = 0 为中道中心。",23,sub,limit=W-110)
    return im.resize((W,H),Image.Resampling.LANCZOS)

def save_csv(name,data):
    with (HERE/(name+".csv")).open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in data for k in row)))
        w.writeheader();w.writerows(data)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true",help="Inspect completed quartets, do not write")
    parser.add_argument("--co",action="store_true",help="CO-01 run 2 analysis only")
    args=parser.parse_args()
    if args.check and not (HERE/"manifest.json").exists():
        print("No adaptive manifest yet")
        return
    groups=collect(args.check,args.co)
    if args.check and not groups:
        print("No verified regular cases available yet.")
        return
    check(args.check or len(groups)==(1 if args.co else 18),"Incomplete paired runs")
    co=next((g for g in groups if g[:2]==("CO-01",2)),None)
    if co:
        zs=[co_trace(j,co) for j in range(4)]
        pred=[q for j in (1,2,3) for q in predictions(zs[j],j)]
        fullframes=[q for z in zs for q in frames(z)]
        co_checks(zs,co)
        co_md=co_report(zs,pred)
        co_png=co_figure(zs)
        print("CO-01/2",len(fullframes),"control frames",len(pred),"network packets",co_png.size)
    if not args.co:
        out=[detailed(x) for x in groups]
        image=render(groups)
        md=describe(groups)
        print("quartets",len(groups),"image",image.size)
        for j,b in PAIRS:
            print(j,"vs",b,"same-six",sum(same(x,j,b) for x in groups),
                  "same-motion",sum(x[3][j]["ego"]==x[3][b]["ego"] for x in groups))
    if not args.check:
        co_png.save(HERE/(COSTEM+".png"),dpi=(180,180))
        (HERE/(COSTEM+".md")).write_text(co_md,encoding="utf8")
        save_csv("CO01第2组逐帧",fullframes)
        save_csv("CO01第2组逐目标预测",pred)
        if not args.co:
            image.save(HERE/(STEM+".png"),dpi=(180,180))
            save_csv(STEM,out)
            (HERE/(STEM+".md")).write_text(md,encoding="utf8")
    print("Written",not args.check)
if __name__=="__main__":main()

