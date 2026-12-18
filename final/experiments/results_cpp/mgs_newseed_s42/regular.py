"""Paired regular-scenario audit. All inputs are archived. Never invoke CarSim.
Run python -B -X utf8 regular.py after all 36 regular simulations finish.
Use --check for a read-only audit of all completed pairs.
"""
import os,sys,hashlib,json,csv,math,statistics,argparse,typing
from functools import lru_cache
from pathlib import Path
sys.dont_write_bytecode=True
for k in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMEXPR_NUM_THREADS"):os.environ[k]="1"
import numpy as np
try:
    import numpy.typing as npt
    if not hasattr(npt,"NDArray"):npt.NDArray=typing.List
except ImportError:pass
from PIL import Image,ImageDraw,ImageFont
HERE=Path(__file__).resolve().parent
PRE=HERE.parent/"mgs_adaptive_s42"
OLD=PRE/"confirm_3s"
P2=HERE.parent/"p2_matrix_1216"
sys.path.insert(0,str(P2))
import geometry_audit as geo
SCENES=("CI-01","CO-01","LC-01","DN-01","BS-01","CH-01")
LAT,HIST=ARMS=("lateral_only","history_3s")
DESC={LAT:"仅横向触发",HIST:"含低速稳定3秒"}
FIELDS=(("min_gap_m","净距","m",5),("min_ttc_s","最低TTC","s",5),("tet_s","TET","s",3),
        ("v_mean_kmh","均速","km/h",4),("jerk_rms","纵向加加速度RMS","m/s³",6),("ay_max","横向加速度峰值","m/s²",5))
MORE={"success":"成功","collision_obb":"碰撞","offroad":"越界","stopped_early":"提前停止","fault_stop_frames":"故障停车帧",
      "lead_brake_frames":"前车应急制动帧","plan_brake_frames":"规划制动帧","solver_nonzero":"求解非零次数",
      "lane_changes":"换道次数","plan_switches":"规划切换次数","min_thw_s":"最低THW_s","t_end":"仿真末时刻_s"}
EGO="ego_x ego_y ego_yaw ego_vx ego_vy ego_r".split()
CTRL="delta_rad T_fl T_fr T_rl T_rr control_source parking_hold control_fault".split()
ACTORS=[f"a{i}_{k}" for i in range(1,6) for k in ("x","y","vx","vy","yaw","valid")]
STEM="常规六场景新种子核验"
def check(ok,where):
    if not ok:raise ValueError(where)
def read(path):return json.loads(path.read_text("utf-8-sig"))
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def dump(name,data):
    with (HERE/("常规"+name+".csv")).open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for r in data for k in r)))
        w.writeheader();w.writerows(data)
def flat(d,keys):return np.column_stack([d[k] for k in keys])
def first(t,mask):
    idx=np.flatnonzero(mask)
    return float(t[idx[0]]) if len(idx) else ""
def ranges(t,mask):
    jump=np.diff(np.r_[0,np.asarray(mask,int),0])
    return "、".join(f"{t[i]:.3f}–{t[j-1]:.3f}" for i,j in zip(np.flatnonzero(jump==1),np.flatnonzero(jump==-1)))
def times(values):return "、".join(f"{v:.3f}" for v in values)
def brief(a):return f"{a['场景']} 第{a['序号']}组"
def get_folder(scene,i,arm,old):
    return (OLD if old else HERE)/"runs"/scene/str(i)/("joint_k2" if old else arm)
def plancodes(d):
    seq=[]
    for row in (d/"run.log").read_text(errors="ignore").splitlines():
        if row.startswith("[MCTS] "):
            it=dict(x.split("=",1) for x in row.split()[1:])
            seq.append((float(it["t"]),it["actions"],float(it["y_end"])))
    return seq
def geometry(tr,cfg,r):
    t=tr["t"]
    e=geo.Vehicle(tr,"ego_",*geo.EGO)
    speed=tr["ego_vx"]*e.c-tr["ego_vy"]*e.s
    gaps=[];ttcs=[];numbers=[]
    for c in cfg["actors"]:
        if not c["active"]:continue
        k=c["slot"];tag=f"a{k}_"
        a=geo.Vehicle(tr,tag,c["length"],c["width"])
        dx=a.x-e.x;dy=a.y-e.y
        front=(dx>0)&(abs(dy)<e.hy+a.hy+.3)&(tr[tag+"valid"]>0)
        closure=speed-tr[tag+"vx"]*a.c
        gap=np.where(tr[tag+"valid"]>0,e.gap(a),np.inf)
        ttc=np.divide(np.maximum(0,dx-e.hx-a.hx),closure,out=np.full_like(t,np.inf),where=front&(closure>.01))
        gaps.append(gap);ttcs.append(ttc);numbers.append(k)
    gaps=np.array(gaps);ttcs=np.array(ttcs)
    g,gi=np.unravel_index(gaps.argmin(),gaps.shape)
    k,i=np.unravel_index(ttcs.argmin(),ttcs.shape)
    low=ttcs.min(axis=0)<2.
    tet=np.sum(np.diff(t)[low[:-1]])
    check(abs(gaps[g,gi]-r["min_gap_m"])<.00025 and abs(tet-r["tet_s"])<.0001,("OBB or TET",cfg["case"],gaps.min(),tet,r))
    check(abs(min(10.,ttcs[k,i])-r["min_ttc_s"])<.001,("TTC",cfg["case"],ttcs[k,i],r["min_ttc_s"]))
    code=tr["control_source"]
    edges,route=geo.lanes(t,e.y)
    check(len(edges)==r["lane_changes"] and (code==2).sum()==r["lead_brake_frames"],("Lane/brake counts",cfg["case"]))
    hit=ttcs[k,i]<10.
    out={"最小净距对象":"A"+str(numbers[g]),"最小净距时刻_s":t[gi],"最低TTC对象":"A"+str(numbers[k]) if hit else "",
         "最低TTC时刻_s":t[i] if hit else "","低TTC采样区间_s":ranges(t,low),"前车应急采样区间_s":ranges(t,code==2),
         "规划应急采样区间_s":ranges(t,code==3),"路线":route,"越线时刻_s":times(edges),
         "最低车速_kmh":round(3.6*tr["ego_vx"].min(),5),"最低车速时刻_s":t[tr["ego_vx"].argmin()]}
    lead=next(a for a in cfg["actors"] if a["slot"]==numbers[k])
    pre=f"a{numbers[k]}_"
    out.update(最低TTC时纵距_m=round(tr[pre+"x"][i]-e.x[i]-(geo.EGO[0]+lead["length"])/2,5) if hit else "",
               最低TTC时闭合速度_mps=round(speed[i]-tr[pre+"vx"][i]*np.cos(tr[pre+"yaw"][i]),6) if hit else "",
               最低TTC时自车y_m=e.y[i] if hit else "",最低TTC时目标y_m=tr[pre+"y"][i] if hit else "",
               A1初始纵速_mps=tr["a1_vx"][0],A1初始纵向中心差_m=tr["a1_x"][0]-e.x[0],
               A1终点纵向中心差_m=round(tr["a1_x"][-1]-e.x[-1],5),A1最小有符号纵向中心差_m=round((tr["a1_x"]-e.x).min(),5))
    if cfg["case"].find("CO-01")>=0:
        local=(t>=5)&(t<12)
        ci=np.argmin(np.where(local,e.y,np.inf))
        closest=next(a for a in cfg["actors"] if a["slot"]==2)
        ego_ahead=e.x-tr["a2_x"]
        returning=first(t,(t>=5)&(abs(e.y)<1.75))
        out.update(A2实际最低纵速_mps=tr["a2_vx"].min(),A2首次降速_s=first(t,tr["a2_vx"]<tr["a2_vx"][0]),
                   A2稳定最低速_s=t[tr["a2_vx"].argmin()],A2初始纵距_m=float(tr["a2_x"][0]-e.x[0]),
                   局部最低y_m=e.y[ci],局部最低y时刻_s=t[ci],
                   纵向超过A2半车长之和_s=first(t,ego_ahead>(geo.EGO[0]+closest["length"])/2),
                   回到中道_s=returning,回到中道时领先A2中心_m=round(ego_ahead[round(40*returning)],4) if returning!="" else "",
                   早期回中_s=first(t,(t>=5)&(t<12)&(abs(e.y)<1.75)))
    return out
BASE=read(PRE/"manifest.json")
OLD_MAN=read(OLD/"manifest.json")
@lru_cache(None)
def implementation():
    return {"checkpoint":BASE["model"],"service":BASE["runtime"],"projection":sha(PRE/"projection.py"),
            "policy":sha(PRE/"policy.py"),"adapter":sha(PRE/"ablate.py")}
@lru_cache(None)
def runbook():
    manifest=read(HERE/"manifest.json");build=read(HERE/"runner/build.json")
    check(manifest["run_ids"]==build["run_ids"]==[70689,54101,23332],"New identifiers")
    check(manifest["runner"]==build["runner"]==sha(HERE/"runner/rp_sim_runner.exe") and
          manifest["build"]==sha(HERE/"runner/build.json") and manifest["launcher"]==sha(HERE/"run_new.py"),"Runner")
    check(manifest["describe_archive"]==sha(HERE/"cases.json") and
          manifest["seed_check"]==sha(HERE/"seed_audit.json"),"New batch hashes")
    check(all(manifest[s]==BASE[s] for s in ("model","stats_sha","gate","projection","policy","p2")),"Model settings")
    all_seeds=[r["seed"] for r in manifest["cases"]]
    check(len(set(all_seeds))==30 and not set(all_seeds).intersection(read(HERE/"seed_audit.json")["old_seeds"]),"Seed reuse")
    return manifest,build
def inspect_case(scene,i,arm,old=False):
    d=get_folder(scene,i,arm,old)
    cfg=read(d/"scenario.json");stamp=read(d/"verified.json")
    name=cfg["case"];seed=cfg["seed"]
    check(stamp["case"]==name and stamp["seed"]==seed and stamp["intervention"]==arm,("Identity",d))
    for key,v in implementation().items():check(stamp[key]==v,(d,key))
    if old:
        check(stamp["confirm"]==OLD_MAN["script"]==sha(PRE/"confirm.py") and stamp["runner"]==BASE["runner"],d)
        check(any(x["case"]==name and x["seed"]==seed and x["folder"]==d.relative_to(PRE).as_posix() for x in OLD_MAN["cases"]),d)
    files=stamp["files"]
    for k in ["scenario.json","metrics_ch5kernel_carsim.csv","traj/"+name+".csv","run.log","mode.npy","neural_xy.npy",
              "raw5s.npz","accel.npy","signals.npy","mgs_p2.csv","command.json"]:
        check(files[k]==sha(d/k),("Hash mismatch",d,k))
    check(cfg["plant"]=="carsim" and cfg["method"]=="joint_k2" and not cfg["scheduled_oracle"] and not cfg["oracle_fill"],d)
    with (d/"metrics_ch5kernel_carsim.csv").open(encoding="utf-8-sig",newline="") as handle:
        row,=csv.DictReader(handle)
    if not old:
        manifest,build=runbook()
        check(all(stamp[k]==manifest[k] for k in ("runner","build","launcher")) and
              read(HERE/"cases.json")[name]==cfg,"Archived runner and scenario")
        rec,=[x for x in manifest["cases"] if x["scene"]==scene and x["i"]==i]
        check((rec["case"],rec["seed"],rec["run_id"])==(name,seed,int(row["run_id"])) and
              rec["run_id"]==manifest["run_ids"][i-1]==stamp["run_id"],(name,"Seed card mismatch"))
    check(row["scenario"]==scene and row["name"]==name and row["metrics_valid"]=="1" and row["error"]=="0",d)
    r={key:float(row[key]) for key in list(MORE)+[f[0] for f in FIELDS]}
    check(r["success"]==stamp["success"] and r["collision_obb"]==stamp["collision"] and
          r["min_ttc_s"]==stamp["ttc_s"] and r["min_gap_m"]==stamp["gap_m"],d)
    tr=geo.read_trace(d)
    t=tr["t"]
    check(len(t)==stamp["control_steps"] and np.allclose(t,np.arange(len(t))*.025,atol=1e-8,rtol=0),d)
    check(abs(t[-1]-r["t_end"])<1e-8,d)
    plans=plancodes(d)
    geom=geometry(tr,cfg,r)
    mode,raw,acc,sig=[np.load(d/(key+".npy"),allow_pickle=False) for key in ("mode","neural_xy","accel","signals")]
    with np.load(d/"raw5s.npz",allow_pickle=False) as packet:
        obs,xy,code,ts,ids=[packet[k] for k in ("state","xy","code","times","ids")]
        check(np.allclose(packet["future_s"],np.arange(1,26)*.2,rtol=0,atol=1e-9),d)
    use=code==1;mod=mode>0
    check(len(ts)==stamp["n_obs"] and np.allclose(ts,t[::2],atol=1e-8,rtol=0) and
          np.array_equal(code,np.where(obs[:,1:,0]>0,np.where(ts[:,None]<3.,2,1),0)),d)
    check(mode.shape==use.shape==(len(ts),5) and np.isin(mode,[0,1,2]).all() and not (mod&~use).any(),d)
    counts=[int((mode[use]==j).sum()) for j in range(3)]
    check(counts==stamp["modes"] and sum(counts)==stamp["network_packets"] and stamp["replaced_knots"]==25*int(mod.sum()),d)
    check(stamp["invalid_cv"]==0 and max(stamp["p1_error_m"],stamp["p2_error_m"])<1.e-7,d)
    check(np.array_equal(raw[use][:,:,1],xy[use][:,:,1]) and np.array_equal(xy[use&~mod],raw[use&~mod]),d)
    check(np.isfinite(xy[use]).all() and np.isnan(acc[~mod]).all() and np.isfinite(acc[mod]).all(),d)
    c=BASE["thresholds"]
    ti,jj=np.nonzero(use)
    hist=obs[ti[:,None]-np.arange(60,-1,-1),jj[:,None]+1,:]
    check(np.min(ti)>=60 and hist[:,:,0].all(),d)
    vx=hist[:,-1,3]
    span=np.ptp(hist[:,:,3],axis=1)
    short=hist[:,-c["stable_samples"]:]
    vymax=np.max(abs(short[:,-c["lateral_samples"]:,4]),axis=1)
    dymax=np.max(abs(raw[use][:,:10,1]-short[:,-1,2,None]),axis=1)
    lat=(vymax>=c["vy_mps"])|((vymax>=c["incipient_vy_mps"])&(dymax>=c["dy_m"]))
    steady=(vx<=c["low_mps"])&(np.ptp(short[:,:,3],axis=1)<=c["span_mps"])&(abs((vx-short[:,-5,3])/.2)<=c["steady_acc"])
    eligible=(~lat)&steady&(span<=c["span_mps"])
    family=np.where(lat,1,np.where(eligible&(arm==HIST),2,0))
    score=sig[use][:,0]
    check(np.isfinite(score).all(),d)
    threshold=np.where(family==mode[ti-1,jj],c["stay"],c["enter"])
    check(np.array_equal(np.where(score>=threshold,family,0),mode[use]),d)
    line={"批次":"原种子" if old else "新种子","场景":scene,"序号":i,"运行编号":int(row["run_id"]),"种子":seed,"方案":DESC[arm],"arm":arm,"运行名":name,
          "控制帧":len(t),"观测批次":len(ts),"网络预测条数":len(ti),"横向触发条数":counts[1],"低速触发条数":counts[2],
          "低速稳定3秒候选条数":int(eligible.sum()),"周车网络输入最低纵速_mps":float(vx.min())}
    line.update({v:r[k] for k,v in MORE.items()})
    line.update({n+"_"+u:r[k] for k,n,u,_ in FIELDS})
    line.update(geom)
    ego_digest,actor_digest=geo.history_hashes(tr)
    line.update(自车状态控制摘要SHA256=ego_digest,周车状态摘要SHA256=actor_digest)
    if scene=="CO-01":
        plan,=[p for p in plans if p[0]==7.]
        line.update(七秒规划序列=plan[1],七秒规划终点y_m=plan[2])
    line.update(目录=d.relative_to(HERE.parent).as_posix(),核验文件SHA256=sha(d/"verified.json"),
                轨迹文件SHA256=files["traj/"+name+".csv"],执行程序SHA256=stamp["runner"])
    return dict(line=line,cfg=cfg,metrics=r,stamp=stamp,tr=tr,t=t,plans=plans,obs=obs,ts=ts,ids=ids,code=code,
                raw=raw,xy=xy,acc=acc,mode=mode,sig=sig,d=d)


def equal_mask(a,b):
    m=min(len(a),len(b))
    x,y=a[:m],b[:m]
    return ((x==y)|(np.isnan(x)&np.isnan(y))).reshape(m,-1).all(axis=1)
def pair(left,right):
    u,v=left["line"],right["line"]
    check(left["cfg"]==right["cfg"] and left["stamp"]["runner"]==right["stamp"]["runner"],("Pair",u["运行名"]))
    t1,t2=left["t"],right["t"];t=t1 if len(t1)>=len(t2) else t2
    check(np.array_equal(t1[:min(len(t1),len(t2))],t2[:min(len(t1),len(t2))]),"Timeline")
    result={"场景":u["场景"],"序号":u["序号"],"运行编号":u["运行编号"],"种子":u["种子"],"运行名":u["运行名"],
            "仅横向控制帧":len(t1),"含3秒控制帧":len(t2),"仅横向观测批次":len(left["ts"]),"含3秒观测批次":len(right["ts"]),
            "含3秒网络预测条数":v["网络预测条数"],"含3秒横向触发条数":v["横向触发条数"],
            "含3秒低速候选条数":v["低速稳定3秒候选条数"],"含3秒低速触发条数":v["低速触发条数"]}
    equalities=[]
    def record(label,a,b,ts):
        mask=equal_mask(a,b)
        total=max(len(a),len(b))
        eq=int(mask.sum())
        result[label+"一致数"]=eq
        first_bad=first(ts[:len(mask)],~mask)
        if first_bad=="" and eq<total:first_bad=float(ts[eq])
        result[label+"首次不同_s"]=first_bad
        equalities.append(eq==total)
    check(left["tr"].keys()==right["tr"].keys(),"Trace schema")
    cols=[k for k in left["tr"] if k not in ("solve_ms","t_ctrl_ms")]
    result["轨迹非耗时列数"]=len(cols)
    for lab,ks in [("自车状态帧",EGO),("自车控制帧",CTRL),("周车状态帧",ACTORS),("所有非耗时轨迹帧",cols)]:
        record(lab,flat(left["tr"],ks),flat(right["tr"],ks),t)
    ts=left["ts"] if len(left["ts"])>=len(right["ts"]) else right["ts"]
    for lab,k in [("观测批次","obs"),("邻居批次","ids"),("预测来源批次","code"),("原始网络预测批次","raw"),
                  ("修正模式批次","mode"),("拟合加速度批次","acc"),("触发信号批次","sig"),("输出5秒预测批次","xy")]:
        record(lab,left[k],right[k],ts)
    lp,rp=left["plans"],right["plans"]
    result["规划次数"]=max(len(lp),len(rp))
    result["规划一致次数"]=sum(x==y for x,y in zip(lp,rp))
    result["实际接入预测文件相同"]=int(left["stamp"]["files"]["mgs_p2.csv"]==right["stamp"]["files"]["mgs_p2.csv"])
    key=u["运行名"]+".jsonl"
    result["可视化轨迹文件相同"]=int(left["stamp"]["files"][key]==right["stamp"]["files"][key])
    result["所列闭环指标一致"]=int(left["metrics"]==right["metrics"])
    result["逐帧全同"]=int(all(equalities) and lp==rp and result["实际接入预测文件相同"] and
                           result["可视化轨迹文件相同"] and result["所列闭环指标一致"])
    for k,n,unit,_ in FIELDS:
        tag=n+"_"+unit
        result[tag+"_仅横向"]=u[tag]
        result[tag+"_含3秒"]=v[tag]
        result[tag+"_含3秒减仅横向"]=round(v[tag]-u[tag],9)
    for label,obj in [("仅横向",left),("含3秒",right)]:
        result[label+"核验SHA256"]=obj["line"]["核验文件SHA256"]
        result[label+"接入预测SHA256"]=obj["stamp"]["files"]["mgs_p2.csv"]
    return result

def cases(partial=False):
    old=[];new=[];pairs=[];old_seeds=set();new_seeds=set()
    for scene in SCENES:
        for i in (1,2,3):
            prev=inspect_case(scene,i,HIST,True)
            old.append(prev["line"])
            old_seeds.add(old[-1]["种子"])
            if partial and not all((get_folder(scene,i,arm,False)/"verified.json").is_file() for arm in ARMS):continue
            left,right=[inspect_case(scene,i,arm) for arm in ARMS]
            changes={k for k in set(right["cfg"])|set(prev["cfg"]) if prev["cfg"].get(k)!=right["cfg"].get(k)}
            check(changes=={"case","seed","actors"},(scene,i,changes))
            pairs.append(pair(left,right))
            new.extend([left["line"],right["line"]])
            new_seeds.add(new[-1]["种子"])
    check(len(old_seeds)==18 and not (old_seeds&new_seeds),"Seed overlap")
    if not partial:check(len(pairs)==18,"Missing pairs")
    return old,new,pairs

def distribution(old,history):
    report=[]
    for scene in SCENES+("六场景合计",):
        a=[r for r in old if r["场景"]==scene or scene=="六场景合计"]
        b=[r for r in history if r["场景"]==scene or scene=="六场景合计"]
        if not b:continue
        for _,metric,unit,precision in FIELDS:
            tag=metric+"_"+unit
            x=[r[tag] for r in a];y=[r[tag] for r in b]
            line={"场景":scene,"指标":metric,"单位":unit}
            for label,arr in [("原种子",x),("新种子",y)]:
                line[label+"组数"]=len(arr)
                line[label+"均值"]=round(statistics.mean(arr),9)
                line[label+"最小"]=min(arr);line[label+"中位数"]=statistics.median(arr);line[label+"最大"]=max(arr)
            line["新均值减原均值_非配对"]=round(statistics.mean(y)-statistics.mean(x),9)
            line["新低于原最小个数"]=sum(value<min(x) for value in y)
            line["新高于原最大个数"]=sum(value>max(x) for value in y)
            report.append(line)
    return report


INK="#143446";SUB="#456274";TEAL="#006F64";GRAY="#6A7187";WARN="#AF4016"
RULE="#C8D8E0";FAINT="#EEF4F7";PEACH="#FCEDE4";MINT="#E2F3ED"
class Canvas:
    def __init__(self,w,h):
        self.w,self.h=w,h
        self.im=Image.new("RGB",(2*w,2*h),"white")
        self.p=ImageDraw.Draw(self.im)
        self.box(0,0,w,9,TEAL)
    @staticmethod
    @lru_cache(maxsize=100)
    def font(size,bold,mono):
        ff=("consolab.ttf" if bold else "consola.ttf") if mono else ("msyhbd.ttc" if bold else "msyh.ttc")
        return ImageFont.truetype(str(Path(os.environ.get("WINDIR","C:/Windows"))/"Fonts"/ff),size*2)
    def text(self,x,y,s,size=24,c=INK,b=False,mono=False,w=None,align="middle"):
        s=str(s);font=self.font(size,b,mono)
        l,u,r,v=self.p.textbbox((0,0),s,font=font)
        if w and r-l>w*2:return self.text(x,y,s,size-1,c,b,mono,w,align)
        ox=l if align=="left" else r if align=="right" else (l+r)/2
        self.p.text((x*2-ox,y*2-(u+v)/2),s,font=font,fill=c)
    def left(self,x,y,s,size=24,c=INK,b=False,w=None):
        self.text(x,y,s,size,c,b,False,w or self.w-x-44,"left")
    def box(self,x,y,w,h,c):self.p.rectangle((x*2,y*2,(x+w)*2-1,(y+h)*2-1),fill=c)
    def line(self,x,y,a,b,c,w=2):self.p.line((x*2,y*2,a*2,b*2),fill=c,width=round(w*2))
    def dot(self,x,y,c,s=6,square=False):
        if square:self.p.polygon([(x*2,(y-s)*2),((x+s)*2,y*2),(x*2,(y+s)*2),((x-s)*2,y*2)],fill=c)
        else:self.p.ellipse(((x-s)*2,(y-s)*2,(x+s)*2,(y+s)*2),fill=c)
    def finish(self):return self.im.resize((self.w,self.h),Image.Resampling.LANCZOS)
def overview(history,pairs):
    n=len(pairs);same=sum(q["逐帧全同"] for q in pairs)
    check(n==len(history),"History rows")
    data={(x["场景"],x["序号"]):x for x in history}
    grid=[
      ("场景",139),("序号",80),("实际种子",179),("逐帧核对",155),("横向触发",131),("低速触发",131),
      ("净距 / m",165),("TTC / s",157),("TET / s",139),("均速 / km/h",170),("纵向 jerk RMS",200),
      ("峰值 |ay|",155),("车道顺序",227),("应急帧",116),("结局",131)]
    W=sum(w for _,w in grid)+96;rh=57;top=330
    scenes=[(s,[q for q in pairs if q["场景"]==s]) for s in SCENES];scenes=[x for x in scenes if x[1]]
    bottom=top+rh*n+len(scenes)*8
    art=Canvas(W,bottom+230)
    art.left(48,63,"常规六场景    |    加入低速稳定 3 秒条件后，两版逐帧一致" if same==n else
             "常规六场景    |    加入低速稳定 3 秒条件后的闭环对照",42,INK,True)
    art.left(48,123,"同种子对照    ·    两版均有横向活动分支，第二版增加低速稳定分支。两者都只修正周车预测的纵向坐标。下表列出第二版实测。",25,SUB)
    vals=[("逐帧一致",f"{same} / {n} 组"),("低速分支触发",f"{sum(a['低速触发条数'] for a in history):,} 条"),
          ("两版合计成功",f"{sum(int(x['成功']) for x in history)*2} / {2*n} 次" if same==n else "见明细"),
          ("第二版最低 TTC",f"{min(x['最低TTC_s'] for x in history):.3f} s")]
    for k,(title,v) in enumerate(vals):
        w=(W-96)/4;x=48+k*w
        art.box(x,164,w-2,78,FAINT)
        art.left(x+25,203,title,25,SUB,True)
        art.text(x+w-38,203,v,33,TEAL if k<2 else INK,True,align="right")
    x=48
    for j,(label,w) in enumerate(grid):
        art.box(x,260,w-2,63,INK if j not in (6,7,8) else "#225C62")
        art.text(x+w/2,292,label,22,"white",True,w=w-8);x+=w
    y=top
    for ix,(scene,part) in enumerate(scenes):
        art.box(48,y,grid[0][1]-2,rh*len(part),FAINT)
        art.text(48+grid[0][1]/2,y+rh*len(part)/2,scene,29,INK,True,True)
        for q in part:
            a=data[(scene,q["序号"])]
            x=48+grid[0][1]
            low=a["最低TTC_s"]<2
            emergency=int(a["前车应急制动帧"]+a["规划制动帧"])
            cells=[a["序号"],a["种子"],"相同" if q["逐帧全同"] else "有差异",
                   a["横向触发条数"],a["低速触发条数"]]+[f"{a[s+'_'+u]:.{k}f}" for _,s,u,k in FIELDS]+[
                       a["路线"],emergency,"成功" if a["成功"] else "未通过"]
            for j,(v,(_,w)) in enumerate(zip(cells,grid[1:]),1):
                adverse=(j in (7,8) and low) or (j==13 and emergency>0) or (j==14 and not a["成功"]) or (j==3 and not q["逐帧全同"])
                color=TEAL if j in (3,14) else INK
                fill=MINT if j==3 else ("#F7FAFC" if a["序号"]%2 else "#F1F6F8")
                if adverse:fill,color=PEACH,WARN
                art.box(x,y,w-2,rh-2,fill)
                art.text(x+w/2,y+rh/2,v,24,color,adverse or j in (3,14),j not in (3,12,14),w=w-9)
                x+=w
            y+=rh
        y+=8
    art.line(48,bottom,W-48,bottom,RULE)
    for i,(tag,s) in enumerate([
      ("核对","以 25 ms 日志核对自车状态、控制、周车及求解诊断，按 50 ms 比较观测和预测。排除计时字段。修正条数按目标与预测批次计。"),
      ("安全","净距、TTC 均取全程最小值。TTC 封顶 10 s，TET 为 TTC 低于 2 s 的累计时间。橙色标示低 TTC、应急制动、配对差异或失败。"),
      ("单位","纵向加加速度 RMS 为 m/s³，横向加速度峰值为 m/s²。应急帧合计前车与规划应急制动。车道顺序按车身中心跨线统计。"),
      ("编号","序号 1、2、3 对应运行编号 70689、54101、23332。同一编号在不同场景下的实际随机种子以表中数值为准。")]):
        art.left(48,bottom+40+i*49,tag,23,INK,True);art.left(146,bottom+40+i*49,s,23,SUB)
    return art.finish()

def stripplot(old,history):
    W,H=2480,1275
    art=Canvas(W,H)
    art.left(48,63,"低速稳定 3 秒方案    |    原种子与新种子的取值范围",43,INK,True)
    art.left(48,123,"每个场景每批 3 次独立运行。线段连接批内最小值与最大值，点为单次值，右侧为中位数。每列共用同一数轴，重合点可能被遮盖。",26,SUB)
    for x,c,title,square in [(68,GRAY,"上行    原种子",False),(431,TEAL,"下行    新种子",True)]:
        art.line(x,192,x+64,192,c,3);art.dot(x+32,192,c,9,square);art.left(x+90,192,title,25,c,True)
    art.left(1030,192,"新旧批次的交通条件随随机种子改变，跨批差异不代表增设低速分支的作用。",25,INK,True)
    x0=218;w=(W-48-x0)/6;top=330;rh=128
    art.box(48,240,164,82,INK);art.text(130,281,"场景",25,"white",True)
    for j,(_,label,u,prec) in enumerate(FIELDS):
        col=label+"_"+u
        allvals=[r[col] for r in old+history]
        lo=min(allvals);hi=max(allvals)
        if hi==lo:hi=lo+1
        x=x0+w*j
        art.box(x,240,w-6,82,INK if j>=3 else "#225C62")
        art.text(x+w/2-3,264,label+"   /   "+u,22,"white",True,w=w-21)
        art.text(x+w/2-3,301,f"{lo:.{min(prec,4)}f} – {hi:.{min(prec,4)}f}",20,"#DCEBED",False,True)
        for row,scene in enumerate(SCENES):
            y=top+rh*row
            art.box(x,y,w-6,rh-5,"#F2F6F8" if row%2 else "#F8FAFB")
            if j==0:
                art.box(48,y,164,rh-5,FAINT)
                art.text(130,y+rh/2,scene,29,INK,True,True)
            for l,(batch,color) in enumerate([(old,GRAY),(history,TEAL)]):
                a,b=x+23,x+w-152
                vals=sorted(r[col] for r in batch if r["场景"]==scene)
                if not vals:continue
                yy=y+37+l*49
                art.line(a,yy,b,yy,RULE,1.2)
                xp=[a+(b-a)*(z-lo)/(hi-lo) for z in vals]
                art.line(xp[0],yy,xp[-1],yy,color,3)
                for xx in xp:art.dot(xx,yy,color,7,bool(l))
                art.text(x+w-17,yy,f"{statistics.median(vals):.{prec}f}",22,color,bool(l),True,align="right")
    art.line(48,1120,W-48,1120,RULE)
    art.left(48,1165,"两个批次均为第五章联合控制，使用同一六维 MGS 权重。横向活动与低速稳定分支均需满足预测异常条件。",24,SUB)
    art.left(48,1217,"净距、TTC 取全程最小值，TTC 封顶 10 s。TET 为 TTC 低于 2 s 的累计时长。每批仅 3 个种子，范围不代表置信区间。",24,SUB)
    return art.finish()


def examples():
    """Different traffic draws with the same history_3s policy. Never a paired effect."""
    W,H=2240,1285
    art=Canvas(W,H)
    art.left(50,61,"CO-01 与 CI-01    |    车道选择和前车距离怎样影响 TTC",41,INK,True)
    art.left(50,123,"同一低速稳定 3 秒方案    ·    两列均比较不同交通种子。新批图示两组中，两种方案的轨迹和控制逐帧一致。",26,SUB)
    for x,c,word in ((55,GRAY,"原种子"),(335,TEAL,"新种子")):
        art.line(x,182,x+70,182,c,6);art.left(x+90,182,word,24,c,True)
    art.left(920,182,"虚线标示车道线、纵向齐平位置或 TTC 统计门限。图中时间均从仿真起点计算。",23,SUB)
    for col,(s,i) in enumerate([("CO-01",2),("CI-01",1)]):
        x=50+col*1086
        zs=[inspect_case(s,i,HIST,op) for op in [True,False]]
        a,b=[z["line"] for z in zs]
        art.box(x,231,1054,99,FAINT)
        art.left(x+22,260,["CO-01   第 2 组    |    回到中道时已超过 A2","CI-01   第 1 组    |    相同自车轨迹，前车距离不同"][col],28,INK,True)
        art.left(x+22,302,f"原种子 {a['种子']}      新种子 {b['种子']}",22,SUB)
        x0,x1=x+77,x+1026
        xlo,xhi=(5,26) if col==0 else (20,23)
        def X(v):return x0+(x1-x0)*(v-xlo)/(xhi-xlo)
        xticks=[5,8,11,14,17,20,23,26] if col==0 else [20,20.5,21,21.5,22,22.5,23]
        for row in (0,1):
            title,ticks,lo,hi,ref=[
                ("自车中心横向坐标 y   /   m",[0,1.75,3.5],-.2,3.9,1.75),
                ("自车中心相对 A2 的纵向位置   /   m",[-40,0,40,80],-45,91,0),
                ("对 A1 的前向 TTC   /   s",[0,2,4,6],0,7.3,2)][0 if not row else col+1]
            upper=410+row*344;height=226
            art.left(x+6,upper-39,title,24,INK,True)
            art.text(x1,upper-39,"时间 / s",21,SUB,align="right")
            def Y(v):return upper+height*(hi-v)/(hi-lo)
            art.box(x0,upper,x1-x0,height,"#F8FAFB")
            if row and col:art.box(x0,Y(2),x1-x0,Y(0)-Y(2),PEACH)
            for tick in xticks:
                art.line(X(tick),upper,X(tick),upper+height,RULE,1)
                art.text(X(tick),upper+height+24,f"{tick:g}",20,SUB,False,True)
            for tick in ticks:
                if tick!=ref:art.line(x0,Y(tick),x1,Y(tick),RULE,1)
                else:
                    for xx in range(x0,x1,18):art.line(xx,Y(tick),min(x1,xx+9),Y(tick),WARN,1.7)
                art.text(x0-14,Y(tick),f"{tick:g}",20,SUB,False,True,align="right")
            for j,z in enumerate(zs):
                c=(GRAY,TEAL)[j]
                tr=z["tr"];t=z["t"]
                if row==0:vals=tr["ego_y"]
                elif col==0:vals=tr["ego_x"]-tr["a2_x"]
                else:
                    actor=z["cfg"]["actors"][0]
                    dx=tr["a1_x"]-tr["ego_x"];dy=tr["a1_y"]-tr["ego_y"]
                    vx=tr["ego_vx"]*np.cos(tr["ego_yaw"])-tr["ego_vy"]*np.sin(tr["ego_yaw"])
                    closure=vx-tr["a1_vx"]*np.cos(tr["a1_yaw"])
                    mask=(dx>0)&(abs(dy)<.5*(actor["width"]+geo.EGO[1])+.3)&(closure>.01)
                    vals=np.divide(np.maximum(0,dx-.5*(actor["length"]+geo.EGO[0])),closure,
                                   out=np.full_like(t,np.nan),where=mask)
                good=(t>=xlo)&(t<=xhi)&np.isfinite(vals)
                for k in np.flatnonzero(good[1:]&good[:-1])+1:
                    art.line(X(t[k-1]),Y(vals[k-1]),X(t[k]),Y(vals[k]),c,6 if not j else 4)
                if not col:
                    stamp=z["line"]["回到中道_s"];v=vals[round(stamp*40)]
                    word=f"{stamp:.3f} s" if not row else f"+{v:.2f} m"
                    art.dot(X(stamp),Y(v),c,8)
                    art.text(X(stamp)-(38 if not row else 16),Y(v)+(35 if row and j==0 else -23),word,22,c,True,True,align="right")
                elif row:
                    stamp=z["line"]["最低TTC时刻_s"];v=vals[round(stamp*40)]
                    art.dot(X(stamp),Y(v),c,8)
                    art.text(X(stamp)+16,Y(v)+(-6 if j==0 else 7),f"{v:.3f} s",22,c,True,True,align="left")
                elif j==1:
                    art.text(X(20.9),Y(2.95),"两批自车轨迹重合",23,TEAL,True)
            if row==0 and not col:
                art.dot(X(7.6),Y(b["局部最低y_m"]),TEAL,7)
                art.text(X(7.6)+16,Y(1.17),f"y = {b['局部最低y_m']:.4f} m",22,TEAL,True,True,align="left")
        if col==0:
            notes=["新批 7.600 s 的局部低点仍在左道。自车在 16.900 s 回到中道时，",
                   "已领先 A2 中心 21.62 m。两批在这组的低 TTC 暴露时间均为 0。"]
        else:
            notes=["两批在 21.950 s 跨过车道线。22.450 s 时，新批与 A1 的纵距少了",
                   "1.72 m，闭合速度高了 0.16 m/s。横向距离超出前向门限后不再计算 TTC。"]
        for l,note in enumerate(notes):art.left(x+8,1075+46*l,note,24,SUB,w=1034)
    art.line(50,1180,W-50,1180,RULE)
    art.left(50,1231,"同序号仅方便查找记录。两批的周车初始位置、速度或动作时刻不同，不能用图中的跨批差异估计低速分支的因果效应。",24,INK)
    return art.finish()

def minmax(batch,tag,d):
    return f"{min(x[tag] for x in batch):.{d}f}–{max(x[tag] for x in batch):.{d}f}"
def report(old,new,history,pairs):
    n=len(pairs)
    if not n:return ""
    identical=sum(r["逐帧全同"] for r in pairs)
    ctrl=sum(p["含3秒控制帧"] for p in pairs);obs=sum(p["含3秒观测批次"] for p in pairs)
    plans=sum(p["规划次数"] for p in pairs)
    packets=sum(r["网络预测条数"] for r in history)
    lc=sum(r["横向触发条数"] for r in history)
    slow=sum(r["低速触发条数"] for r in history)
    eligible=sum(r["低速稳定3秒候选条数"] for r in history)
    vmin=min(r["周车网络输入最低纵速_mps"] for r in history)
    out=["# 新种子下常规六场景的闭环核验","",
         f"**两版逐帧一致 {identical}/{n} 组。** 两版均在横向活动且预测异常时修正纵向预测。"
          "第二版额外检查低速平稳目标近 3 秒的速度极差，不超过 0.20 m/s 且预测异常时允许触发纵向修正。",""]
    if eligible==slow==0 and vmin>4:
        out+=[f"第二版共有 {packets:,} 条网络预测，横向活动分支触发 {lc:,} 条（{lc/packets:.2%}）。"
              f"网络开始工作后，周车最低实测纵速 {vmin:.4f} m/s，高于低速门限 4 m/s。"
              "没有目标符合新增分支的低速条件。此次比较只能说明该分支未扰动这些常规场景，不能评价其在低速工况中的收益。",""]
    else:out+=[f"第二版共 {packets:,} 条网络预测，其中低速稳定候选 {eligible:,} 条，实际触发 {slow:,} 条，横向活动分支触发 {lc:,} 条。",""]
    out+=["![新种子逐帧核对]("+STEM+".png)","",
         "## 同种子配对","",
         "| 方案 | 成功 | 碰撞 | 越界 | 故障停车 | 求解非零 | 前车应急制动 | 规划应急制动 | TTC 低于 2 s |",
         "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for a in ARMS:
        rows=[x for x in new if x["arm"]==a]
        out.append("| "+DESC[a]+" | "+" | ".join(f"{sum(r[k]>0 for r in rows)}/{len(rows)}" for k in
          ["成功","碰撞","越界","故障停车帧","求解非零次数","前车应急制动帧","规划制动帧","TET_s"])+" |")
    out+=["",f"按 {ctrl:,} 对控制帧、{obs:,} 对观测批次及 {plans:,} 次规划对齐。每份轨迹核对除 solve_ms、t_ctrl_ms 外的 {pairs[0]['轨迹非耗时列数']} 列，"
          "包括自车运动、转角与四轮扭矩、周车、规划和求解诊断。"
          "另核对观测、邻居、原始预测、修正标记、触发信号、加速度、5 s 输出、执行端接收的预测文件、规划序列和轨迹回放文件。"
          "同值以归档精度为准，计时不在一致性判据内。",""]
    if identical<n:
        out.append("不一致组见 "+'、'.join(brief(x) for x in pairs if not x["逐帧全同"])+"，首个差异时刻见[逐帧配对表](常规逐帧配对.csv)。")
    out+=["## CO-01 的回中时机","",
          "![两组种子下的回中与追近](常规重点事件时序.png)","",
          "两批均取含低速稳定 3 秒规则的实跑记录。A2 在中道减速，记录中同时给出初始中心纵距和开始减速后的最低纵速。","",
          "| 批次 / 序号 | 种子 | A2 初始纵距 m | A2 最低纵速 m/s | 自车路线 | 跨线时刻 s | 最低 TTC s / 对象 | TET s | 应急帧 |",
          "|---|---:|---:|---:|---|---|---:|---:|---:|"]
    co=[r for r in old+history if r["场景"]=="CO-01"]
    for r in co:
        out.append(f"| {r['批次']} {r['序号']} | {r['种子']} | {r['A2初始纵距_m']:.3f} | {r['A2实际最低纵速_mps']:.4f} | "
                   f"{r['路线']} | {r['越线时刻_s'] or '—'} | {r['最低TTC_s']:.5f} / {r['最低TTC对象'] or '封顶'} | {r['TET_s']:.3f} | "
                   f"{int(r['前车应急制动帧']+r['规划制动帧'])} |")
    active=[r for r in history if r["场景"]=="CO-01"]
    if active:
        low=min(active,key=lambda r:r["最低TTC_s"])
        check(not any(x["早期回中_s"]!="" or x["前车应急制动帧"] for x in active),"CO brake or early lane return")
        out+=["",f"新批 CO-01 的最低 TTC 出现在第 {low['序号']} 组的 {low['最低TTC时刻_s']} s，对应 {low['最低TTC对象']}。"
              "5 至 12 s 期间，自车中心在各组均保持在左道。全程未触发前车应急制动。"
              "此前全时段修正版在旧种子下出现的提前回中属于另一种方案。此处只对比低速稳定 3 秒方案的新旧批次。",""]
        if len(active)==3:
            check(low["序号"]==2 and low["最低TTC对象"]=="A2" and low["最小净距对象"]=="A1" and
                  low["局部最低y_m"]>1.75 and low["纵向超过A2半车长之和_s"]<low["回到中道_s"],"CO events")
            out+=[f"新批第 2 组在 7 s 选择 `{low['七秒规划序列']}`，规划终点 y={low['七秒规划终点y_m']:.3f} m。"
                  f"自车中心在 {low['局部最低y时刻_s']:.3f} s 降至 y={low['局部最低y_m']:.4f} m，仍在 1.75 m 车道线左侧。"
                  f"最低 TTC 时与 A2 的纵距为 {low['最低TTC时纵距_m']:.4f} m，闭合速度 {low['最低TTC时闭合速度_mps']:.4f} m/s。"
                  f"{low['纵向超过A2半车长之和_s']:.3f} s 两车纵向中心差已超过半车长之和。"
                  f"自车在 {low['回到中道_s']:.3f} s 回中时已领先 A2 中心 {low['回到中道时领先A2中心_m']:.2f} m。"
                  f"全程最小净距 {low['净距_m']:.5f} m 出现在 {low['最小净距时刻_s']:.3f} s 与左道 A1 并行时。",""]
    out+=["## 低 TTC 和应急事件","",
          "| 场景 / 新序号 | 最低 TTC s | 对象 | 时刻 s | TTC 低于 2 s 的采样区间 | 累计时长 s | 前车应急采样区间 |",
          "|---|---:|---|---:|---|---:|---|"]
    for r in history:
        if r["TET_s"] or r["前车应急制动帧"] or r["规划制动帧"]:
            out.append(f"| {brief(r)} | {r['最低TTC_s']:.5f} | {r['最低TTC对象']} | {r['最低TTC时刻_s']} | "
                       f"{r['低TTC采样区间_s'] or '—'} | {r['TET_s']:.3f} | {r['前车应急采样区间_s'] or '—'} |")
    ci=[r for r in history if r["场景"]=="CI-01"]
    if len(ci)==3:
        x=next(v for v in old if v["场景"]=="CI-01" and v["序号"]==1)
        y=ci[0]
        check(x["自车状态控制摘要SHA256"]==y["自车状态控制摘要SHA256"] and x["周车状态摘要SHA256"]!=y["周车状态摘要SHA256"] and
              x["最低TTC时刻_s"]==y["最低TTC时刻_s"]==22.45 and x["最低TTC对象"]==y["最低TTC对象"]=="A1","CI comparison")
        out+=["","**CI-01 新批第 1、2 组出现短时低 TTC。** 原批三组 TET 均为零。新批两次暴露均在约 22 s 自车向相邻车道超越 A1 时发生，"
              "两版均出现。自车中心已越线，但与 A1 的横向距离仍在 TTC 统计范围内。","",
              "两批的 CI-01 第 1 组恰好有相同的自车状态与控制记录，周车轨迹不同。下表用该例说明种子变化如何改变观测风险。","",
              "| 批次 | A1 初始纵速 m/s | 22.450 s 纵距 m | 闭合速度 m/s | TTC s | TET s |",
              "|---|---:|---:|---:|---:|---:|"]
        for row in (x,y):
            out.append(f"| {row['批次']} | {row['A1初始纵速_mps']:.4f} | {row['最低TTC时纵距_m']:.4f} | "
                       f"{row['最低TTC时闭合速度_mps']:.4f} | {row['最低TTC_s']:.5f} | {row['TET_s']:.3f} |")
    lc=[r for r in history if r["场景"]=="LC-01"]
    if len(lc)==3:
        old_lc=[r for r in old if r["场景"]=="LC-01"]
        check(all(r["TET_s"]>0 and r["最低TTC对象"]=="A1" for r in lc+old_lc),"LC events")
        out+=["",f"**LC-01 两批共 6 组均有低 TTC 暴露**，最低 TTC 的对象均为 A1。"
              f"新批 TET 为 {minmax(lc,'TET_s',3)} s，在原批 {minmax(old_lc,'TET_s',3)} s 范围内。"
              f"新批第 2 组最低 TTC 为 {lc[1]['最低TTC_s']:.5f} s。"]
    r=min(history,key=lambda x:x["净距_m"])
    out+=["",f"新批最小车体净距出现在 {brief(r)}，{r['最小净距时刻_s']:.3f} s 时与 {r['最小净距对象']} 相距 {r['净距_m']:.5f} m。"
          "TTC 只对横向距离满足前向接近条件的车辆计算，取值封顶 10 s。净距按车体有向包围盒复算，二者的最小时刻可以不同。"
          "区间显示首末采样时刻，TET 按低于 2 s 的控制帧累计。","",
          "## 原种子与新种子的分布","",
          "![新旧种子描述性分布](常规新旧种子分布.png)","",
          "两批均使用同一套六维 MGS 权重、同一预测修正规则和第五章联合控制。"
          "旧批来自 mgs_adaptive_s42/confirm_3s/runs，新批来自本目录的 history_3s。"
          "新批运行编号 70689、54101、23332 通过独立入口生成，场景与原批的差异字段为运行名、随机种子和周车设置。"
          "新旧批次的同序号不配对。旧批与新批每个场景各 3 次，交通条件随种子改变，跨批差值仅作描述。","",
          "| 场景 | 原净距范围 m | 新净距范围 m | 原 TTC 范围 s | 新 TTC 范围 s | 原 TET 范围 s | 新 TET 范围 s |",
          "|---|---:|---:|---:|---:|---:|---:|"]
    for scene in SCENES:
        batches=[[r for r in arr if r["场景"]==scene] for arr in (old,history)]
        if not batches[1]:continue
        out.append("| "+scene+" | "+" | ".join(minmax(batch,f[1]+"_"+f[2],f[3]) for f in FIELDS[:3] for batch in batches)+" |")
    if len(history)==18:
        out+=["","## 为什么净距均值升高而中位数几乎不变","",
              "| 六场景合计，每批 18 次 | 原均值 | 新均值 | 原中位数 | 新中位数 |","|---|---:|---:|---:|---:|"]
        for line in distribution(old,history):
            if line["场景"]!="六场景合计":continue
            out.append(f"| {line['指标']}（{line['单位']}） | "+" | ".join(f"{line[k]:.6f}" for k in
                ["原种子均值","新种子均值","原种子中位数","新种子中位数"])+" |")
        abnormal=max(history,key=lambda r:r["净距_m"])
        check((abnormal["场景"],abnormal["序号"])==("CH-01",2) and abnormal["最小净距时刻_s"]==30 and
              abnormal["A1最小有符号纵向中心差_m"]>5,"CH terminal distance")
        other=[statistics.mean(x["净距_m"] for x in batch if x["场景"]!="CH-01") for batch in (old,history)]
        out+=["",f"新批 CH-01 第 2 组的最小净距为 **{abnormal['净距_m']:.5f} m**，出现在仿真终点 30 s。"
              f"此时 A1 中心仍在自车前方 {abnormal['A1终点纵向中心差_m']:.4f} m。"
              "固定时长内两车尚未并行，这一组拉高了全批净距均值。"
              f"若同时去掉两批的整个 CH-01 场景，只看其余 15 组，原、新均值分别为 {other[0]:.5f} m 和 {other[1]:.5f} m。"
              "这项敏感性检查说明均值依赖场景构成，正式统计保留全部 18 组。"]
    out+=["","[逐帧配对表](常规逐帧配对.csv) · [两批逐次原值](常规两批逐次指标.csv) · [各场景分布统计](常规新旧种子分布.csv)",""]
    return "\n".join(out)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--check",action="store_true",help="read completed pairs only, without saving")
    args=p.parse_args()
    old,new,pairs=cases(args.check)
    if not pairs:print("No completed pairs yet");return
    history=[r for r in new if r["arm"]==HIST]
    d=distribution(old,history)
    md=report(old,new,history,pairs)
    overview_img=overview(history,pairs)
    strips=stripplot(old,history)
    print("Complete pairs",len(pairs),"identical",sum(q["逐帧全同"] for q in pairs))
    print("Predictions, lateral, steady",*(sum(r[k] for r in history) for k in ("网络预测条数","横向触发条数","低速触发条数")))
    print("TTC < 2 s",[(brief(r),r["最低TTC_s"],r["TET_s"]) for r in history if r["TET_s"]])
    if args.check:return
    check(len(old)==len(pairs)==len(history)==18 and len(new)==36 and len(d)==42,"Missing runs")
    timeline=examples()
    dump("逐帧配对",pairs)
    dump("两批逐次指标",old+new)
    dump("新旧种子分布",d)
    (HERE/(STEM+".md")).write_text(md,encoding="utf8")
    overview_img.save(HERE/(STEM+".png"),dpi=(180,180))
    strips.save(HERE/"常规新旧种子分布.png",dpi=(180,180))
    timeline.save(HERE/"常规重点事件时序.png",dpi=(180,180))
    print("Written",overview_img.size,strips.size)
if __name__=="__main__":main()

