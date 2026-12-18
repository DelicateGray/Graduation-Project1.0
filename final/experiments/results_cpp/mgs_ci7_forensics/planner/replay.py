"""Offline deterministic CI-7 hard-constraint replay. No executable launch or simulation.
Run python -B -X utf8 replay.py. All output paths point to this file's directory.
"""
import csv
from collections import Counter
import hashlib
import json
from math import atan, atan2, cos, degrees, exp, hypot, sin, sqrt, tan
from pathlib import Path
import sys
sys.dont_write_bytecode=True
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
BASE=ROOT/'p2_matrix_1216'
ORIG=ROOT/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(BASE))
sys.path.insert(0,str(HERE.parent))
import geometry_audit as geo
from projection import correct

ACT="AK CK DK AL CL DL AR CR DR".split()
AX=(1,0,-1)*3
AY=(0,0,0,1,1,1,-1,-1,-1)
EH,EW,AH,AW=4.69/2,1.85/2,5.27/2,1.95/2
DT=.05
LABELS=["原始MGS","仅换真实X","仅换真实Y","换真实XY"]


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def write(name,rows):
    with (HERE/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def lane(y):
    return int(y>=1.75)-int(y<=-1.75)


def sat(ego,actor):
    """Separation-axis tests, vehicle_geometry.hpp:34-45. Positive means disjoint."""
    x,y,z=ego[:3]
    dx,dy,a=actor[0]-x,actor[1]-y,actor[2]
    c,s,u,v=cos(z),sin(z),cos(a),sin(a)
    p,q=abs(c*u+s*v),abs(c*v-s*u)
    return ((dx*c+dy*s, EH+p*AH+q*AW,s),(-dx*s+dy*c, EW+q*AH+p*AW,c),
            (dx*u+dy*v, AH+p*EH+q*EW,v),(-dx*v+dy*u, AW+q*EH+p*EW,u))


def sep(ego,actor):
    return max(abs(a)-b for a,b,_ in sat(ego,actor))


def extra_right(ego,actor):
    """Additional rightward ego translation needed to reach OBB tangency at fixed x, headings."""
    terms=sat(ego,actor)
    if any(abs(a)>b for a,b,_ in terms):
        return 0.
    return min((b-a)/d if d>0 else (-b-a)/d for a,b,d in terms if abs(d)>1e-12)


def actor_path(xy,head):
    path=[(*xy[0],head,0.)]
    for (x,y),(prior_x,prior_y) in zip(xy[1:],xy):
        dx,dy=x-prior_x,y-prior_y
        if hypot(dx,dy)>1e-4:
            head=atan2(dy,dx)
        path.append((x,y,head,dx/DT))
    return path


def rear_freeze(root,ego,actor,speed):
    # long_horizon_planner.cpp:72-140, 512-532, rear_vehicle_risk.hpp:17-52
    x,y,yaw,_=ego
    ax,ay,aa,av=actor
    target=lane(y)
    if target==root or ax>=x or lane(ay)!=target or av-speed<=1.e-9:
        return False
    h=EH*abs(cos(yaw))+EW*abs(sin(yaw))
    ha=AH*abs(cos(aa))+AW*abs(sin(aa))
    gap=max(0.,x-ax-h-ha)
    return (1.+av-speed)*exp(-gap/max(.5,av-speed)/1.75-.5*((3.5*target-ay)/1.75)**2)>=1.


def edge(ego,root,a,k,path):
    # long_horizon_planner.cpp:435-452, 470-532. Straight reference, fr=kp=0.
    x,y,z,v=ego
    target=(root+AY[a])*3.5
    command=max(0.,min(v+5.*AX[a],33.))
    for g in range(k+1,k+11):
        dd=target-y
        alpha=atan2(dd,sqrt(max(225.-dd*dd,1.)))-z
        steer=max(-.5,min(atan2(2*2.66*sin(alpha),15.),.5))
        beta=atan(1.61/2.66*tan(steer))
        v=max(0.,v+DT*max(-4.,min(3.,.4*(command-v))))
        vx=v*cos(z+beta)
        x+=vx*DT
        y+=v*sin(z+beta)*DT
        z+=v/1.61*sin(beta)*DT
        state=(x,y,z,v)
        if abs(y)+EH*abs(sin(z))+EW*abs(cos(z))>5.25:
            return state,g,"越界"
        if sep(state,path[g])<=0.:
            return state,g,"车体相交"
        if rear_freeze(root,state,path[g],vx):
            return state,g,"后车"
    return state,g,None


def search(ego,legal,path):
    """DFS. For each first action stop only at a complete 6-stage witness or exhaustion."""
    lost=[]
    nodes=1
    root=lane(ego[1])
    def visit(state,prefix):
        nonlocal nodes
        a=prefix[-1]
        nodes+=1
        end,k,cause=edge(state,root,a,10*(len(prefix)-1),path)
        if cause:
            lost.append((prefix,k,cause,end))
            return None
        if len(prefix)==6:
            return prefix
        for b in legal:
            found=visit(end,prefix+(b,))
            if found:
                return found
        return None
    witnesses={a:visit(ego,(a,)) for a in legal}
    return {a:p for a,p in witnesses.items() if p},lost,nodes


def seq_text(p):
    return ' '.join(ACT[a] for a in p)


class Case:
    def __init__(self,i):
        self.i=i
        d=ORIG/'runs'/'CI-7'/str(i)/'joint_k2'
        info=read(d/'verified.json')
        for key,h in info["files"].items():
            assert sha(d/key)==h,key
        cfg=read(d/'scenario.json')
        self.seed=cfg["seed"]
        assert cfg['case']==info['case'] and cfg['seed']==info['seed']==6400+i
        assert cfg["safety_stage"]==3 and cfg['planner_mode']==0 and not cfg['scheduled_oracle']
        assert [a['slot'] for a in cfg['actors'] if a['active']]==[1]
        self.tr=tr=geo.read_trace(d)
        self.ref=geo.read_trace(BASE/'runs'/'CI-7'/str(i)/'joint_k2')
        assert geo.history_hashes(tr)[1]==geo.history_hashes(self.ref)[1]
        self.g=geo.inspect(d,'CI-7',i,'joint_k2')[0]
        with np.load(d/'raw5s.npz') as z:
            self.raw=z['xy'][:,0]
            self.s=z['state']
            assert np.allclose(z['times'],tr['t'][::2]) and np.allclose(z["future_s"],np.arange(1,26)*.2)
        with (d/'mgs_p2.csv').open(encoding='utf-8-sig',newline='') as f:
            self.p2=list(csv.DictReader(f))
        self.view=[json.loads(line) for line in (d/(cfg['case']+'.jsonl')).read_text(encoding='utf8').splitlines()]
        assert len(self.view)==151 and len(self.p2)==301 and np.all(tr['a1_valid']==1)
        self.log={}
        self.attempts={}
        for line in (d/'run.log').read_text(errors='replace').splitlines():
            if line.startswith('[UCT]'):
                data=dict(v.split('=',1) for v in line.split()[1:])
                t=float(data["t"])
                self.log[t]=data
                self.attempts[t]={}
            if line.startswith('  a='):
                z=dict(v.split('=',1) for v in line.split())
                self.attempts[t][int(z["a"])]=int(z['attempts'])
        assert sorted(self.log)==list(tr['t'][tr['replanned']==1])
        bad=np.flatnonzero(tr['plan_status']==6)
        assert np.array_equal(bad,np.arange(bad[0],bad[-1]+1))
        assert np.array_equal(tr['control_source']==3,tr['plan_status']==6)
        assert np.all(tr['solver_status'][bad]==-100)
        assert not np.any((tr['solver_status']!=0)&(tr['solver_status']!=-100))
        self.t0,self.release=tr['t'][bad[0]],tr['t'][bad[-1]+1]
        self.hit=self.g['first_collision_s']
        assert self.t0<self.hit<self.release

    def context(self,t):
        # Lane-change cooldown in long_horizon_planner.cpp:202-229.
        j=round(t*20)
        frame=self.view[j//2]
        assert frame['t']==t and frame['ego'][3:]==[4.69,1.85] and frame['agents'][0]['pose'][3:]==[5.27,1.95]
        assert abs(frame['vx']-self.tr['ego_vx'][j*2])<.000051
        ego=(*self.s[j,0,1:3],frame['ego'][2],frame['vx'])
        current=lane(ego[1])
        seq=[lane(self.s[n,0,2]) for n in range(0,j+1,10)]
        locked=len(set(seq[-5:]))>1
        legal=[a for a in range(9) if abs(current+AY[a])<=1 and (not locked or AY[a]==0)]
        row=self.p2[j]
        assert row['source']=="mgs" and float(row['t'])==t and int(row['slot'])==1 and float(row['max_error_m'])<1e-7
        pred=np.array([[float(row['obs_x']),float(row['obs_y'])]]+
                      [[float(row['x'+str(g)]),float(row['y'+str(g)])] for g in range(1,61)])
        assert np.max(abs(pred[0]-self.s[j,1,1:3]))<1e-7
        for a in range(2):
            interp=np.interp(np.arange(61),np.arange(0,101,4),np.r_[pred[0,a],self.raw[j,:,a]])
            assert np.max(abs(interp-pred[:,a]))<1e-7
        actual=self.s[j:j+61,1,1:3]
        assert len(actual)==61
        curves=[pred,np.column_stack((actual[:,0],pred[:,1])),np.column_stack((pred[:,0],actual[:,1])),actual]
        return ego,legal,[actor_path(xy,frame['agents'][0]['pose'][2]) for xy in curves]

    def variants(self,t,paths,k):
        raw,xfix,_,real=paths
        j=round(t*20)
        x0,vx=self.s[j,1,1],self.s[j,1,3]
        def change_x(x):
            xx=np.interp(np.arange(61),np.arange(0,101,4),np.r_[x0,x])
            return actor_path(np.column_stack((xx,np.array(raw)[:,1])),raw[0][2])
        def yaw_only(base,source):
            return [(x,y,other[2],v) for (x,y,_,v),other in zip(base,source)]
        yield from zip(LABELS,paths)
        yield "仅换真实差分方向",yaw_only(raw,real)
        yield "真实X但保持原方向",yaw_only(xfix,raw)
        right=(k+3)//4
        x=self.raw[j,:,0].copy()
        x[right-1]=real[right*4][0]
        yield "仅换关键段右端X",change_x(x)
        for kind in ('mono','project'):
            d,_=correct(kind,self.raw[j,:,0]-x0,vx)
            yield kind,change_x(x0+d)

    def collisions(self):
        tr=self.tr
        def gap(tt):
            return geo.Vehicle(tt,"ego_",4.69,1.85).gap(geo.Vehicle(tt,"a1_",5.27,1.95))
        gg=gap(tr)
        ref=gap(self.ref)
        def state(k,tag):
            return [tr[tag+"_"+v][k] for v in ("x","y","yaw")]
        rows=[]
        for k,t in enumerate(tr["t"]):
            if not self.t0-.5<=t<=self.release+.025:
                continue
            ego,actor=state(k,"ego"),state(k,"a1")
            s=sep(ego,actor)
            assert (s<=0)==(gg[k]==0)
            shift=extra_right(ego,actor)
            if shift>0.:
                assert abs(sep([ego[0],ego[1]-shift,ego[2]],actor))<1e-10
            rows.append({"种子":self.seed,"时刻_s":t,"规划状态":int(tr["plan_status"][k]),
                "控制来源":int(tr["control_source"][k]),"求解状态":int(tr['solver_status'][k]),
                "自车X_m":ego[0],"自车Y_m":ego[1],"自车航向_deg":degrees(ego[2]),"自车纵速_mps":tr["ego_vx"][k],
                "转角_deg":degrees(tr['delta_rad'][k]),"周车X_m":actor[0],"周车Y_m":actor[1],
                "周车航向_deg":degrees(actor[2]),"中心纵差_m":actor[0]-ego[0],"中心横差_m":actor[1]-ego[1],
                "实际净距_m":gg[k],"车体相交":int(gg[k]==0),"SAT最大分离量_m":s,
                "固定纵距和航向右移至相切_m":shift,"冻结P2同时自车Y_m":self.ref["ego_y"][k],
                "冻结P2同时净距_m":ref[k]})
        assert next(r['时刻_s'] for r in rows if r['车体相交'])==self.hit
        assert sum(r["车体相交"] for r in rows)==np.sum(gg==0)
        return rows

    def replay(self,logs,rejects,points,tests,summary):
        for t in np.arange(self.t0-.5,self.release+.01,.5):
            row=self.log[t]
            failed=self.t0<=t<self.release
            e,a,p=self.context(t)
            wit,lost,nodes=search(e,a,p[0])
            assert failed==(not wit)==(row["status"]=="infeasible")
            if not failed:
                assert int(row["decision"]) in wit
            else:
                assert (nodes,len(lost))==(int(row["nodes"]),int(row["frozen"]))
                assert int(row['successful'])==int(row['rear_speed_frozen'])==0
                assert int(row['iterations'])==len(lost)<int(row['budget'])
                assert all(h=="车体相交" for _,_,h,_ in lost)
                assert Counter(s[0] for s,_,_,_ in lost)==Counter(self.attempts[t])
                assert sum(len(a)**(6-len(s)) for s,_,_,_ in lost)==len(a)**6
            key={"种子":self.seed,"规划时刻_s":t}
            logs.append({**key,"原日志状态":row["status"],"规划状态码":int(self.tr["plan_status"][round(t*40)]),
                "原日志首动作":ACT[int(row["decision"])] if not failed else "无",
                "原日志尝试":int(row["iterations"]),"原日志预算":int(row["budget"]),
                "原日志成功样本":int(row["successful"]),"原日志节点":int(row["nodes"]),
                "原日志冻结":int(row["frozen"]),"原日志后车冻结":int(row["rear_speed_frozen"]),
                "可选首动作":seq_text(a),"存在可行续接的首动作":seq_text(wit),
                "不可行时复算节点":nodes if failed else None,"不可行时复算冻结":len(lost) if failed else None,
                "不可行时排除完整序列":len(a)**6 if failed else None,
                "最早拒绝预测时域_s":min(z[1] for z in lost)/20 if failed else None,
                "最晚拒绝预测时域_s":max(z[1] for z in lost)/20 if failed else None})
            if not failed:
                continue
            raw,_,_,real=p
            kr=max(k for _,k,_,_ in lost)
            dist=Counter(k for _,k,_,_ in lost)
            for s,k,h,ego in lost:
                v=raw[k]
                u=real[k]
                rejects.append({**key,"首动作":ACT[s[0]],"第一次相交所在前缀":seq_text(s),"第几段":len(s),
                    "代表的完整序列数":len(a)**(6-len(s)),"原因":h,"预测步":k,
                    "预测时域_s":k/20,"对应绝对时刻_s":t+k/20,"自车候选X_m":ego[0],
                    "自车候选Y_m":ego[1],"自车候选航向_deg":degrees(ego[2]),"预测X_m":v[0],"预测Y_m":v[1],
                    "预测差分方向_deg":degrees(v[2]),"实际X_m":u[0],"实际Y_m":u[1],
                    "实际差分方向_deg":degrees(u[2]),"原预测SAT最大分离量_m":sep(ego,v),
                    "同一候选替换实际周车SAT最大分离量_m":sep(ego,u),
                    "同一候选替换实际周车仍相交":int(sep(ego,u)<=0)})
            for k in range(1,61):
                v,u=raw[k],real[k]
                points.append({**key,"预测步":k,"预测时域_s":k/20,"对应绝对时刻_s":t+k/20,
                    "原始200ms节点":int(k%4==0),"预测X_m":v[0],"实际X_m":u[0],"预测Y_m":v[1],"实际Y_m":u[1],
                    "X误差_m":v[0]-u[0],"Y误差_m":v[1]-u[1],"预测纵向差分_mps":v[3],
                    "实际纵向差分_mps":u[3],"预测方向_deg":degrees(v[2]),"实际差分方向_deg":degrees(u[2]),
                    "此步首次相交前缀数":dist[k],"最后淘汰步":int(k==kr)})
            by={}
            for label,path in self.variants(t,p,kr):
                w,l,_=search(e,a,path)
                by[label]=len(w)
                tests.append({**key,"首次失效根":int(t==self.t0),"替换方式":label,"可选首动作数":len(a),
                    "可行首动作数":len(w),"可行首动作":seq_text(w),
                    "每个可行首动作的一个完整续接":"；".join(seq_text(s) for s in w.values()),
                    "原最后淘汰时域_s":kr/20,"该时域X_m":path[kr][0],"该时域Y_m":path[kr][1],
                    "该时域纵向差分_mps":path[kr][3],"该时域方向_deg":degrees(path[kr][2]),
                    "仍无可行解时冻结边数":len(l) if not w else None})
            if t!=self.t0:
                continue
            v,u=raw[kr],real[kr]
            start=4*((kr-1)//4)
            stop=start+4
            cr,= [z for z in lost if all(aa==7 for aa in z[0])]
            assert cr[1]==kr
            motion=self.collisions()
            hit=next(r for r in motion if r["车体相交"])
            summary.append({**key,"前次决策":ACT[int(self.log[t-.5]["decision"])],
                "此前可行首动作数":len(logs[-2]["存在可行续接的首动作"].split()),"拒绝前缀数":len(lost),
                "最后淘汰步":kr,"最后淘汰时域_s":kr/20,"最后淘汰对应绝对时刻_s":t+kr/20,
                "最后淘汰前缀数":dist[kr],"原始段起点时域_s":start/20,"原始段终点时域_s":stop/20,
                "原始段起点X_m":raw[start][0],"原始段终点X_m":raw[stop][0],"最后淘汰步X误差_m":v[0]-u[0],
                "最后淘汰步Y误差_m":v[1]-u[1],"预测差分纵速_mps":v[3],"预测差分方向_deg":degrees(v[2]),
                "实际差分方向_deg":degrees(u[2]),"连续CR前缀":seq_text(cr[0]),
                "连续CR原预测SAT_m":sep(cr[3],v),"连续CR真实周车SAT_m":sep(cr[3],u),
                **{label+"可行首动作数":n for label,n in by.items()},"应急起点自车Y_m":e[1],
                "应急前一帧转角_deg":degrees(self.tr['delta_rad'][round(t*40)-1]),
                "应急后50ms转角_deg":degrees(self.tr['delta_rad'][round(t*40)+2]),
                "首碰_s":self.hit,"制动到首碰_s":round(self.hit-t,3),
                "首碰自车Y_m":hit["自车Y_m"],"首碰周车Y_m":hit["周车Y_m"],
                "首碰中心纵差_m":hit["中心纵差_m"],"首碰中心横差_m":hit["中心横差_m"],
                "首碰右移至相切_m":hit["固定纵距和航向右移至相切_m"],
                "冻结P2首碰同时Y_m":hit["冻结P2同时自车Y_m"],"冻结P2首碰同时净距_m":hit["冻结P2同时净距_m"],
                "轨迹相交帧数":sum(r["车体相交"] for r in motion),"制动释放_s":self.release})


def report(rows,tests,logs):
    n=sum(r["原日志状态"]=="infeasible" for r in logs)
    lines=["# CI-7 原六维 MGS 的规划拒绝与实车模型轨迹","",
           "三个种子在首次碰撞前均已进入规划状态 6。对原始预测的离线复算表明，"
           "**关键影响来自相邻纵向预测点的间距和由此推得的周车车框朝向**。"
           "保持预测中心不动，仅用实际相邻位置差分替换车框方向，原来没有可行解的三个时刻就能分别找到 6、3、6 种可行首动作。"
           "这项替换只用于定位问题，实际决策时不能使用未来真值。","",
           "## 首次进入状态 6","",
           "| 种子 | 前次决策 | 进入制动 s | 冻结边数 | 最晚拒绝时域 s | 对应绝对时刻 s | 此步首次相交的前缀数 | 实际首碰 s | 恢复规划 s |",
           "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in rows:
        lines.append(f"| {r['种子']} | {r['前次决策']} | {r['规划时刻_s']:.2f} | {r['拒绝前缀数']} | "
                     f"+{r['最后淘汰时域_s']:.2f} | {r['最后淘汰对应绝对时刻_s']:.2f} | {r['最后淘汰前缀数']} | "
                     f"{r['首碰_s']:.3f} | {r['制动释放_s']:.2f} |")
    lines+=["","每个初始根有 9 种动作，6 段各 0.5 s，共 531,441 种完整组合。"
            "一条动作前缀若已相交，后续任意动作都无法消除该时域的冲突。表中的最晚拒绝时域是各条前缀首次相交时域的最大值，"
            "与搜索程序访问节点的先后无关。6401、6403 在 5.5 s 规划时已经看到针对 6.95 s 的冲突，"
            "实际首碰比这个预报点更早。6402 在 6.0 s 规划的第一步已将 9 个动作全部排除，实际首碰晚于预报点。","",
            f"三例累计有 {n} 次重规划报告 infeasible。复算的节点数、冻结边数、各首动作失败前缀数逐次与 run.log 一致。"
            "首次拒绝及后续每个不可行根的全部失败边均为有向矩形相交，后车速度约束和越界各为零。"
            "所有不可行根的 UCT 迭代均少于 300，返回 6 表示无可行序列，预算耗尽对应 7。","",
            "## 哪一段预测改变了车框朝向","",
            "预测包中的位置每 0.2 s 一点。规划端以当前实测坐标为锚，每 0.05 s 插值，"
            "用相邻位置的 atan2(ΔY, ΔX) 设置车框航向。下表按最后一批前缀被排除的采样点计算。实际周车纵向速度恒为 11.111 m/s。","",
            "| 种子 | 原始预测段 s | 预测 X 起止 m | 差分纵速 m/s | 预测方向 | 实际差分方向 | 点位 X 误差 m | 点位 Y 误差 m |",
            "|---|---|---|---:|---:|---:|---:|---:|"]
    for r in rows:
        lines.append(f"| {r['种子']} | +{r['原始段起点时域_s']:.1f} 至 +{r['原始段终点时域_s']:.1f} | "
                     f"{r['原始段起点X_m']:.3f} → {r['原始段终点X_m']:.3f} | {r['预测差分纵速_mps']:.3f} | "
                     f"{r['预测差分方向_deg']:.2f}° | {r['实际差分方向_deg']:.2f}° | "
                     f"{r['最后淘汰步X误差_m']:+.3f} | {r['最后淘汰步Y误差_m']:+.3f} |")
    lines+=["","6401、6403 的 +1.45 s 点纵向位置误差仅约 4 cm、13 cm，但相邻节点纵向间距过小，车框大幅旋转。"
            "6402 的首个 0.2 s 节点甚至比当前 X 小 0.615 m。矩形绕中心旋转 180° 后形状相同，"
            "−150.37° 的车框等效于 +29.63°，仍与实测差分的 −9.56° 明显不同。","",
            "## 同一首次失效根的离线替换","",
            "数字为可行首动作数。每个首动作至少找到一条通过全部 60 次检查的完整续接才计数，"
            "详见[逐根替换表](逐根替换.csv)。只核验硬约束，不比较代价，也不推断新闭环的轨迹或成败。","",
            "| 替换方式 | 6401 | 6402 | 6403 |","|---|---:|---:|---:|"]
    for label in dict.fromkeys(r["替换方式"] for r in tests):
        lines.append("| "+label+" | "+" | ".join(str(r[label+"可行首动作数"]) for r in rows)+" |")
    lines+=["","单独换 X、Y 或 XY 时，方向随替换后的轨迹重新差分。单独换方向时，中心与所用纵向速度保持原值。"
            "关键段右端 X 只替换 6401、6403 的 +1.6 s 点或 6402 的 +0.2 s 点，然后重插值。","",
            "mono 只保证位移非负且不减，6401、6403 的关键段本来就在缓慢前进，6402 的第一个区间变成零纵向位移，方向为 −90°。"
            "project 在当前观测速度基础上，按 0.2 s 分段优化纵向加速度，约束为 −5 至 +3 m/s² 且速度非负。"
            "两种方式均保留预测 Y，不读取实际未来。project 在三个关键点的方向依次为 "
            +"、".join(f"{r['该时域方向_deg']:.2f}°" for r in tests if r["首次失效根"] and r["替换方式"]=="project")+"。","",
            "以连续 CR（匀速向右）为例，三颗种子的同一候选姿态在原始车框下的最大分离轴余量分别为 "
            +"、".join(f"{r['连续CR原预测SAT_m']:.3f}" for r in rows)+" m，换成实测周车位置并重算方向后为 "
            +"、".join(f"{r['连续CR真实周车SAT_m']:+.3f}" for r in rows)+" m。非正表示车框相交或刚好相切，正值表示分离。"
            "该量与两车的欧氏净距定义不同。","",
            "## 制动接管后为何仍相交","",
            "首次进入状态 6 时，自车中心均仍在中间车道。控制器接管后将制动跟踪目标锁在该车道中心 Y=0，"
            "跳过 QP 并把转向从右转改为左转。三个全过程均无实际求解非零帧。6402 虽短暂越过右侧车道线，"
            "制动目标仍为接管时锁定的中心线。","",
            "| 种子 | 制动前 25 ms → 后 50 ms 转角 | 首碰自车 Y m | 首碰周车 Y m | 中心纵差 m | 中心横差 m | 右移至相切 cm | 冻结 P2 同时 Y m | 冻结 P2 同时净距 m |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in rows:
        lines.append(f"| {r['种子']} | {r['应急前一帧转角_deg']:+.2f}° → {r['应急后50ms转角_deg']:+.2f}° | "
                     f"{r['首碰自车Y_m']:.4f} | {r['首碰周车Y_m']:.4f} | {r['首碰中心纵差_m']:.4f} | "
                     f"{r['首碰中心横差_m']:.4f} | {r['首碰右移至相切_m']*100:.2f} | "
                     f"{r['冻结P2首碰同时Y_m']:.4f} | {r['冻结P2首碰同时净距_m']:.3f} |")
    lines+=["","首碰指 25 ms 轨迹中第一帧车体有向矩形相交。按自车 4.69 × 1.85 m、周车 5.27 × 1.95 m 及各自实测航向复算。"
            "右移至相切只描述该帧固定纵距、航向下的几何量。要保持分离还需继续右移，且后续仍有相交帧，"
            "不能把这几厘米解释成全程所需的安全避让量。冻结 P2 采用另一种预测来源，三组周车轨迹哈希均一致。","",
            "## 复核依据","",
            "- 原始运行位于 [六维 MGS 结果](../../mgs_hd_causal_v1_s42/runs/CI-7/)。逐组核对 verified.json 文件哈希、实际种子、"
            "run.log、预测包 raw5s.npz 与规划回读 mgs_p2.csv。重规划时刻均与 50 ms 刷新对齐。回读列 +1 至 +60 对应 0.05 至 3.00 s，"
            "+61 的 3.05 s 点不参与本次 MCTS 车框枚举。根位置来自观测，航向和车体纵速采用高精度 viewer 记录。"
            "日志未逐条保存失败边坐标，本文给出的是按冻结函数复算的前缀和时刻。",""
            "- [规划器](../../p2_matrix_1216/frozen/cpp_port/src/long_horizon_planner.cpp) 第 202–229、231–273、315–327、425–452、470–532、569–599 行分别定义根状态、采样、朝向、合法动作和硬约束。"
            "[冻结树](../../p2_matrix_1216/frozen/cpp_port/src/frozen_uct.hpp) 第 128–159 行定义失败边与父节点封锁。",""
            "- [接口状态](../../p2_matrix_1216/frozen/cpp_port/include/risk_planner_api.h) 第 51–56、268 行与"
            "[制动控制](../../p2_matrix_1216/frozen/cpp_port/src/mpc_controller.cpp) 第 600–634、746–782 行确定状态 6、来源 3、锁定车道与求解跳过。",""
            "- [车框相交](../../p2_matrix_1216/frozen/cpp_port/include/vehicle_geometry.hpp) 第 34–45 行按四条分离轴判定。"
            "原始 25 ms 轨迹位置保留 0.0001 m，无法判定采样间的精确接触时刻。","",
            "[三种子摘要](三种子摘要.csv) · [规划过程](规划过程.csv) · [不可行前缀](不可行前缀.csv) · "
            "[逐点预测](逐点预测.csv) · [碰撞与控制](碰撞与控制.csv) · [脚本](replay.py)",""]
    return "\n".join(lines)


def main():
    assert __debug__
    for rel,h in read(BASE/"manifest.json")["sources"].items():
        if rel.startswith("cpp_port/"):
            assert sha(BASE/"frozen"/rel)==h,rel
    logs,rejects,points,tests,summary,motion=[],[],[],[],[],[]
    for i in range(1,4):
        c=Case(i)
        c.replay(logs,rejects,points,tests,summary)
        motion.extend(c.collisions())
    md=report(summary,tests,logs)
    for name,rows in [("规划过程",logs),("不可行前缀",rejects),("逐点预测",points),
                      ("逐根替换",tests),("三种子摘要",summary),("碰撞与控制",motion)]:
        write(name+".csv",rows)
        print(name,len(rows))
    (HERE/"规划失效与碰撞.md").write_text(md,encoding="utf8")


if __name__=="__main__":
    main()
