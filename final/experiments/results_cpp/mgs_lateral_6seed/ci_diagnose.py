# -*- coding: utf-8 -*-
"""Only reads the 18 indexed CI-7 cases. No simulator, training or external service."""
import sys
sys.dont_write_bytecode = True
import csv, hashlib, itertools, json, re
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from PIL import Image, ImageDraw, ImageFont
D = Path(__file__).resolve().parent
sys.path.insert(0, str(D.parent / 'p2_matrix_1216'))
import geometry_audit as geo
ARMS = dict(ch3only='第三章', ch4only='第四章', joint_k2='第五章联合')
C3,C4,J = ARMS
rids = [1,2,3,70689,54101,23332]
def read(p):
    return json.loads(p.read_text(encoding='utf-8-sig'))
def save(name, items):
    with (D/('CI7'+name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for x in items for k in x)))
        w.writeheader()
        w.writerows({k:round(float(v),9) if isinstance(v,(float,np.floating)) and abs(v)>1e-8 else v for k,v in row.items()} for row in items)
def first(mask, dt=.025):
    i=np.flatnonzero(mask)
    return round(i[0]*dt,4) if len(i) else None
def pt(P,h,dt=.05):
    return np.array([np.interp(h,np.arange(len(P))*dt,c) for c in np.asarray(P).T])
def load(r):
    p=Path(r['path']); a=r['arm']; rid=r['run_id']; seed=r['seed']
    v=read(p/'verified.json'); s=read(p/'scenario.json')
    assert v['case']==s['case']==r['case'] and v['seed']==s['seed']==seed==6400+rid
    assert (s['planner_mode'], s['controller_mask'])=={C3:(0,1),C4:(2,5),J:(0,5)}[a]
    assert s['safety_stage']==3 and s['input_profile']=='mgs_pipe_v1' and not s['oracle_fill'] and not s['scheduled_oracle']
    assert v['intervention'] in ('lateral_only','history_3s')
    for f,h in v['files'].items():
        assert hashlib.sha256((p/f).read_bytes()).hexdigest()==h,(p,f)
    m=geo.inspect(p,'CI-7',rid,a)[0]
    with (p/'metrics_ch5kernel_carsim.csv').open(encoding='utf-8-sig',newline='') as stream:
        metric,=csv.DictReader(stream)
    trigger=float(metric['cutin_t'])
    assert trigger==(4.11 if a==C4 else 4.15)
    assert m['samples']==601 and m['collision']==v['collision'] and m['success']==v['success']
    t=geo.read_trace(p); e=geo.Vehicle(t,'ego_',*geo.EGO)
    target=s['actors'][0]
    actor=geo.Vehicle(t,'a1_',target['length'],target['width'])
    gap=e.gap(actor); dx=actor.x-e.x;dy=actor.y-e.y
    f=e.c*dx+e.s*dy; l=-e.s*dx+e.c*dy
    ca=np.abs(np.cos(actor.yaw-e.yaw));sa=np.abs(np.sin(actor.yaw-e.yaw))
    gate=np.abs(l)-e.hy-actor.hy*ca-actor.hx*sa
    lon=f-e.hx-actor.hx*ca-actor.hy*sa
    with np.load(p/'raw5s.npz') as data:
        state,code,xy,times=[data[k] for k in ('state','code','xy','times')]
        np.testing.assert_allclose(data['future_s'],np.arange(1,26)*.2,atol=1e-6)
    np.testing.assert_allclose(times,t['t'][::2],atol=1e-9)
    mode=np.load(p/'mode.npy'); net=np.load(p/'neural_xy.npy')
    assert not np.any(code[:,1:]) and (code[:60,0]==2).all() and (code[60:,0]==1).all()
    assert set(np.unique(mode))=={0,1} and (state[:,1,3]>4).all() and v['replaced_knots']==np.count_nonzero(mode)*25
    assert np.array_equal(xy[...,1],net[...,1],equal_nan=True) and np.array_equal(xy[mode==0],net[mode==0],equal_nan=True)
    with (p/'mgs_p2.csv').open(encoding='utf-8-sig') as fcsv:
        rows=list(csv.DictReader(fcsv))
    assert len(rows)==301 and max(v['p1_error_m'],v['p2_error_m'])<1e-7 and not v['invalid_cv']
    assert all(int(z['slot'])==1 and int(z['code'])==code[i,0] and abs(float(z['t'])-times[i])<1e-9 for i,z in enumerate(rows))
    pred=np.array([[[float(z[k]) for k in ('obs_x','obs_y')]]+[[float(z[f'x{j}']),float(z[f'y{j}'])] for j in range(1,62)] for z in rows])
    np.testing.assert_allclose(pred[:,0],state[:,1,1:3],rtol=0,atol=1e-8)
    # Network knots aligned at +0.2 ... +3.0. Remaining samples are interpolated.
    np.testing.assert_allclose(pred[60:,4::4],xy[60:,0,:15],rtol=0,atol=1e-7)
    view=[json.loads(line) for line in (p/(v['case']+'.jsonl')).read_text().splitlines()]
    assert len(view)==151 and len(view[60]['plan'])==61 and len(view[60]['mpc'])==51
    logs=(p/'run.log').read_text(encoding='utf-8',errors='replace').splitlines()
    qp={}
    for line in logs:
        if line.startswith('[RP_QP] '):
            _,clock,n,outer,inner,it,*_=line.split()
            bucket=qp.setdefault(round(float(clock)*40),[])
            assert int(n)==len(bucket)+1
            bucket.append((int(outer),int(inner),int(it)))
    assert set(qp)==set(np.flatnonzero(t['solver_status']!=-100))
    # Universal interval strictly before the first brake intervention in any of the six seeds.
    for tick in range(200,249):
        assert len(qp[tick])==1 and qp[tick][0][:2]==(0,int(a==C3))
        if a==C3:assert qp[tick][0][2]==50
    uct={float(s.split()[1][2:]):dict(re.findall(r'(\w+)=([^ ]+)',s)) for s in logs if s.startswith('[UCT] t=')}
    acts={float(s.split()[1][2:]):s.split('actions=')[-1] for s in logs if s.startswith('[MCTS] t=')}
    if a!=C4:
        assert uct[6.]['status']=='feasible' and acts[6.].startswith('7,')
    src=t['control_source']; ix=np.argmin(gap);br=first(src==2); fail=first(t['plan_status']==6);err=first(t['solver_status']>0)
    key={'种子':seed,'run_id':rid,'方法':ARMS[a],'arm':a}
    z={**key,'复用':int(r['reuse']),'原始标记':v['intervention'],'成功':m['success'],'接触':m['collision_obb'],'最近净距_m':m['min_gap_m'],'最近时刻_s':m['closest_s'],
       '脚本触发_s':trigger,'触发延迟_s':target['delay_s'],'计划切入起点_s':trigger+target['delay_s'],'观测中心差首次不大于13m_s':first(dx<=13),'周车横速首次非零_s':first(t['a1_vy']!=0),'首个修正_s':first(mode[:,0]>0,.05),'修正包数':int(mode.sum()),
       '右移进入首动作_s':first(t['plan_a0']==7),'扩大核首次覆盖_s':first(t['cutin_widened_supported_nodes']>0) if 'cutin_widened_supported_nodes' in t else None,
       '约束正乘子首次_s':first(t['barrier_max_binding_dual']>0) if 'barrier_max_binding_dual' in t else None,
       '门内且前向为正首次_s':first((f>0)&(gate<0)),'前方门余量最小_m':np.min(gate[f>0]),'前车制动_s':br,'接触开始_s':m['first_collision_s'],'接触帧数':int((gap==0).sum()),'规划状态6_s':fail,
       '求解器正错误码_s':err,'求解跳过帧':m['skipped_solver_frames'],'故障停车_s':m['first_fault_s'],'越线时刻_s':m['lane_times_s'],'轨迹':m['lane_route'],
       '周车状态摘要':m['actor_history_sha256'],'运动摘要':m['motion_sha256'],'OBB复算差_mm':m['obb_error_mm'],'P1回读差_m':v['p1_error_m'],'P2回读差_m':v['p2_error_m'],'路径':str(p)}
    return SimpleNamespace(**locals())
def different(A,B,eps=0):
    A=np.asarray(A); B=np.asarray(B)
    return (~np.isclose(A,B,rtol=0,atol=eps,equal_nan=True)).reshape(len(A),-1).any(axis=1)
def compare(x,y,detail):
    shared=[k for k in x.t if k in y.t and k not in ('t','t_ctrl_ms','solve_ms')]
    d={k:different(x.t[k],y.t[k]) for k in shared}
    key={'种子':x.seed,'run_id':x.rid,'甲':ARMS[x.a],'乙':ARMS[y.a]}
    groups={'自车状态':['ego_'+k for k in ('x','y','yaw','vx','vy','r')],'控制指令':['delta_rad','T_fl','T_fr','T_rl','T_rr'],'周车状态':[k for k in shared if re.fullmatch('a[1-5]_(x|y|vx|vy|yaw|valid)',k)],
            '规划及控制状态':['plan_status','step_status','solver_status','replanned','plan_a0','control_source','parking_hold','control_fault']}
    masks={k:np.logical_or.reduce([d[n] for n in names]) for k,names in groups.items()}
    for i,ti in enumerate(x.t['t']):
        fields=[k for k in shared if d[k][i]]
        detail.append({**key,'时刻_s':ti,'共有非计时字段':len(shared),'差异字段数':len(fields),'差异字段':','.join(fields),
                       **{k+'不同':int(mask[i]) for k,mask in masks.items()},'乙减甲净距_m':y.gap[i]-x.gap[i],'乙减甲Y_m':y.e.y[i]-x.e.y[i],
                       '乙减甲前轮角_deg':np.degrees(y.t['delta_rad'][i]-x.t['delta_rad'][i])})
    pairs={**key,'周车逐帧相同':int(x.m['actor_history_sha256']==y.m['actor_history_sha256']),'共有非计时字段':len(shared),
           '非计时全相同帧数':int(np.logical_not(np.logical_or.reduce(list(d.values()))).sum()),**{k+'首差_s':first(mask) for k,mask in masks.items()},
           '首动作首差_s':first(d['plan_a0']),'转角差超0.001rad_s':first(different(x.t['delta_rad'],y.t['delta_rad'],.001)),'横向位置差超0.01m_s':first(different(x.e.y,y.e.y,.01)),
           '规划XY差超0.1mm_s':first(different([v['plan'] for v in x.view],[v['plan'] for v in y.view],1e-4),.1)}
    for label,k in [('观测','state'),('模式','mode'),('原始MGS','net'),('发出轨迹','xy'),('P2回读','pred')]:
        mask=different(getattr(x,k),getattr(y,k))
        pairs[label+'首差_s']=first(mask,.05);pairs[label+'相同帧数']=int((~mask).sum())
    return pairs
def frame(x,i):
    t=x.t
    return {**x.key,'时刻_s':t['t'][i],'净距_m':x.gap[i],'接触':int(x.gap[i]==0),'自车X_m':x.e.x[i],'自车Y_m':x.e.y[i],'自车航向_deg':np.degrees(x.e.yaw[i]),'自车纵速_mps':t['ego_vx'][i],
            '周车X_m':x.actor.x[i],'周车Y_m':x.actor.y[i],'周车航向_deg':np.degrees(x.actor.yaw[i]),'周车横速_mps':t['a1_vy'][i],
            '车身前向_m':x.f[i],'门余量_m':x.gate[i],'前向投影余量_m':x.lon[i],'转角_deg':np.degrees(t['delta_rad'][i]),'左前扭矩_Nm':t['T_fl'][i],
            '控制源':geo.SOURCES[int(x.src[i])],'源码':int(x.src[i]),'首动作':int(t['plan_a0'][i]),'规划码':int(t['plan_status'][i]),'求解码':int(t['solver_status'][i]),'总状态':int(t['step_status'][i]),
            '正乘子':t['barrier_max_binding_dual'][i] if 'barrier_max_binding_dual' in t else None,'扩大核覆盖节点':t['cutin_widened_supported_nodes'][i] if 'cutin_widened_supported_nodes' in t else None,
            'QP调用数':len(x.qp.get(i,[])),'末次外层码':x.qp[i][-1][0] if i in x.qp else None,'末次内层码':x.qp[i][-1][1] if i in x.qp else None,'末次内层迭代':x.qp[i][-1][2] if i in x.qp else None,
            '重规划':int(t['replanned'][i]),'UCT':x.uct.get(t['t'][i],{}).get('status'),'序列':x.acts.get(t['t'][i]),'投影修正':int(x.mode[i//2,0]) if i%2==0 else None}
def anchor(x,j):
    h=(j-240)*.025; assert 0<h<=1.25
    p=pt(x.view[60]['plan'],h); u=pt(x.view[60]['mpc'],h,.025);a=pt(x.pred[120],h)
    raw=pt(np.vstack([x.pred[120,0],x.net[120,0]]),h,.2)
    def swap(y):
        e=geo.Vehicle(dict(x.t,ego_y=np.full(601,y)),'ego_',*geo.EGO)
        return e.gap(x.actor)[j]
    return {**x.key,'对齐时刻_s':j/40,'时域_s':h,'6秒净距_m':x.gap[240],'6秒自车Y_m':x.e.y[240],'6秒转角_deg':np.degrees(x.t['delta_rad'][240]),
            '6秒控制源':geo.SOURCES[int(x.src[240])],'6秒重规划序列':x.acts.get(6.),'6秒UCT成功次数':x.uct.get(6.,{}).get('successful'),
            '原始X误差_m':raw[0]-x.actor.x[j],'回读X误差_m':a[0]-x.actor.x[j],'回读Y误差_m':a[1]-x.actor.y[j],
            '周车回读Y_m':a[1],'周车实际Y_m':x.actor.y[j],'自车计划Y_m':p[1],'自车MPC预览Y_m':u[1],'自车实际Y_m':x.e.y[j],
            '实际减计划Y_m':x.e.y[j]-p[1],'实际减预览Y_m':x.e.y[j]-u[1],
            '实际净距_m':x.gap[j],'仅替换计划Y的静态净距_m':swap(p[1]),'仅替换预览Y的静态净距_m':swap(u[1])}

def run():
    rr=[r for r in read(D/'index.json') if r['scene']=='CI-7']
    assert len(rr)==18 and all((Path(r['path'])/'verified.json').is_file() for r in rr)
    db={(r['run_id'],r['arm']):load(r) for r in rr}
    assert all(len({x.v[k] for x in db.values()})==1 for k in ('checkpoint','service','projection','policy'))
    pairs=[];detail=[];events=[];anchors=[];timeline=[];samples=[]
    for rid in rids:
        c,b,j=[db[rid,a] for a in ARMS]
        assert c.target==j.target==b.target
        k=c.ix
        for x,y in itertools.combinations([c,b,j],2):
            row=compare(x,y,detail)
            pairs.append(row)
            if y is j and x is c:
                assert row['周车逐帧相同'] and row['模式相同帧数']==301 and row['控制指令首差_s']<row['P2回读首差_s']
                samples.append(row)
        for x in (c,b,j):
            anchors.append(anchor(x,k))
            timeline.extend(frame(x,i) for i in range(601))
        if c.br:
            ib=int(round(c.br*40))
            assert ib<k<c.fail*40<c.err*40 and c.gate[ib-1]>=0>c.gate[ib] and c.f[ib]>0 and c.lon[ib]<0
            assert c.t['solver_status'][ib]==-100 and c.src[k]==2 and c.t['plan_status'][k]==0
            assert c.uct[c.fail]['status']=='infeasible'
        else:
            ib=np.argmin(np.where(c.f>0,c.gate,np.inf))
        events.append({**c.key,'取样依据':'首帧前车制动' if c.br else '前向正且门余量最小','时刻_s':ib/40,'门余量前一帧_mm':1000*c.gate[ib-1],'门余量本帧_mm':1000*c.gate[ib],
          '前向中心差_m':c.f[ib],'纵向投影余量_m':c.lon[ib],'当时OBB净距_m':c.gap[ib],'自车Y_m':c.e.y[ib],'前一帧转角_deg':np.degrees(c.t['delta_rad'][ib-1]),'本帧转角_deg':np.degrees(c.t['delta_rad'][ib]),
          '接触前一帧净距_m':c.gap[k-1] if c.br else None,'接触_s':c.m['first_collision_s'],'制动至接触_ms':25*(k-ib) if c.br else None,
          '对应联合净距_m':j.gap[k],'对应第四章净距_m':b.gap[k],'联合额外右移_m':c.e.y[k]-j.e.y[k],'规划6_s':c.fail,'求解器4_s':c.err,
          '接触至规划6_ms':round(1000*(c.fail-k/40)) if c.fail else None})
    for name,data in [('三臂审计', [x.z for x in db.values()]),('制动与接触',events),('六秒预测与响应',anchors),('逐帧配对摘要',pairs),('非计时逐帧差异',detail),('几何控制时序',timeline)]:save(name,data)
    chart(db)
    report(db,samples,events,anchors)
    print('Validated',len(db),'cases,',len(timeline),'samples,',len(detail),'paired frames')

def chart(db):
    img=Image.new('RGB',(2190,1410),'white')
    d=ImageDraw.Draw(img)
    from functools import lru_cache
    @lru_cache(None)
    def font(size,strong):
        return ImageFont.truetype('C:/Windows/Fonts/msyh'+('bd' if strong else '')+'.ttc',size)
    ink='#142B40';sub='#425A71';colors=['#BD451C','#168376','#255AC2']
    def label(x,y,text,size,color=ink,strong=False,anchor='lm'):
        d.text((x,y),text,font=font(size,strong),fill=color,anchor=anchor)
    label(75,62,'CI-7  |  第三章单独运行时，5 个种子在前车制动接管后发生接触',44,ink,True)
    label(78,133,'矩形车身最小净距（m）',28,sub)
    for k,name in enumerate(ARMS.values()):
        xx=630+k*290
        d.line((xx,133,xx+63,133),fill=colors[k],width=8)
        label(xx+80,133,name,27)
    for xx,txt,shape in [(1510,'前车制动','b'),(1830,'首次接触','c')]:
        if shape=='b':d.ellipse((xx-10,122,xx+10,142),fill=colors[0])
        else:d.polygon([(xx,119),(xx+14,133),(xx,147),(xx-14,133)],fill=ink)
        label(xx+25,133,txt,27)
    for idx,rid in enumerate(rids):
        x0=111+712*(idx%3);y0=296+521*(idx//3);w=592;h=336
        def xy(t,v):
            return (x0+min(1,max(0,(t-5.75)/1.5))*w, y0+h*(1-max(0,min(1,v/1.4))))
        c=db[rid,C3]
        desc=('接触  %.3f s'%c.m['first_collision_s']) if c.br else '通过  0.137 m'
        label(x0-12,y0-56,'种子 '+str(c.seed),32,ink,True)
        label(x0+w,y0-56,desc,28,colors[0] if c.br else colors[1],True,'rm')
        for v in [0,.3,.6,.9,1.2]:
            y=xy(0,v)[1]
            d.line((x0,y,x0+w,y),fill='#DEE6EF' if v else '#B7C7D8',width=2)
            label(x0-15,y,f'{v:.1f}',24,sub,False,'rm')
        for tick in [5.75,6.,6.25,6.5,6.75,7.,7.25]:
            xx=xy(tick,0)[0]
            d.line((xx,y0+h,xx,y0+h+9),fill=sub,width=2)
            label(xx,y0+h+34,f'{tick:.2f}',22,sub,False,'mm')
        for color,a in zip(colors,ARMS):
            x=db[rid,a];d.line([xy(i/40,x.gap[i]) for i in range(230,291)],fill=color,width=6,joint='curve')
        if c.br:
            xx,y=xy(c.br,c.gap[round(c.br*40)])
            d.ellipse((xx-11,y-11,xx+11,y+11),fill=colors[0],outline='white',width=2)
            xx,y=xy(c.ix/40,0)
            d.polygon([(xx,y-14),(xx+14,y),(xx,y+14),(xx-14,y)],fill=ink)
    label(1095,1253,'仿真时间（s）',28,sub,False,'mm')
    d.line((70,1300,2120,1300),fill='#DEE6EF',width=2)
    label(80,1345,'25 ms 采样，接触帧的净距记为 0。第三章与联合的周车状态逐帧一致。第四章因距离触发，周车更早开始切入。',26,sub)
    img.save(D/'CI7六种子净距.png')

def report(db,rows,events,anchors):
    failed=[z for z in events if z['接触_s'] is not None]
    assert len(failed)==5
    lines=['# CI-7 同源预测下的六种子碰撞复核','',
           '第三章单独运行通过 1/6，第四章与第五章联合各通过 6/6。第三章失败的五次运行中，规划器在 6.000 s 均找到了向右变道的可行序列。实际右移不足，进入前车制动接管后发生车身接触。规划不可行与求解器报错均出现于首次接触之后。','',
           '![CI-7 放大时窗](CI7六种子净距.png)','','## 首次接触前后的顺序','',
           '下表时间均为仿真秒数。净距为全程有向矩形（OBB）最小净距，含失败组。空项表示该事件未出现。','',
           '|种子|第三章 / m|第四章 / m|联合 / m|第三章前车制动|首次接触|规划码 6|求解码 4|',
           '|---:|---:|---:|---:|---:|---:|---:|---:|']
    fmt=lambda v:'—' if v is None else f'{v:.3f}'
    for rid in rids:
        c,b,j=[db[rid,a] for a in ARMS]
        lines.append('|'+str(c.seed)+'|'+'|'.join(fmt(k) for k in (c.m['min_gap_m'],b.m['min_gap_m'],j.m['min_gap_m'],c.br,c.m['first_collision_s'],c.fail,c.err))+'|')
    lines+=['|均值|'+'|'.join(fmt(np.mean([db[rid,a].m['min_gap_m'] for rid in rids])) for a in ARMS)+'|—|—|—|—|','',
    '## 触发制动时还有多少余量','',
    '下表只列第三章发生接触的五个种子。横向门余量与净距均取接管帧。最后两列在第三章首次接触时同步取值。','',
    '|种子|横向门余量 / mm|OBB 净距 / m|上帧前轮指令 / °|接管帧前轮指令 / °|至接触 / ms|联合多右移 / m|联合净距 / m|',
    '|---:|---:|---:|---:|---:|---:|---:|---:|']
    for z in failed:
        lines.append('|'+str(z['种子'])+'|'+'|'.join(fmt(z[k]) for k in ('门余量本帧_mm','当时OBB净距_m','前一帧转角_deg','本帧转角_deg'))+f"|{z['制动至接触_ms']}|{z['联合额外右移_m']:.3f}|{z['对应联合净距_m']:.3f}|")
    lines+=['','## 事件机制','',
    '1. **预测与指令的先后。** 第三章使用 MCTS 和跟踪 MPC（模式 0、掩码 1），联合使用 MCTS 和带控制屏障函数的 MPC（0、5）。两者每个种子的修正模式与周车轨迹均逐帧相同。按轨迹 CSV 保存精度，转角或扭矩首次不同在 4.850–5.150 s，原始网络输出与 P2 回读首次不同均晚 50 ms。联合首次出现扩大核覆盖节点在 4.800–5.000 s，随后记录到屏障约束正乘子。不能将较晚的预测差异作为最早控制差异的原因。','',
    '2. **长时域计划与执行。** 五个失败种子在 6.000 s 的 UCT 搜索均返回可行，六段动作均为 7（向右、纵向保持）。对齐各自首次接触帧，实车较这次计划少向右 0.354–0.382 m，实车与当时 MPC 预览的横向偏差绝对值却不超过 0.038 m。右移不足在制动接管前的短时域预览中已有迹象。','',
    '3. **接管触发。** 车身坐标系中，令前向中心差为 F，横向中心差为 L，两车航向差为 θ。前车横向门余量为 |L| − (1.85 + 1.95|cos θ| + 5.27|sin θ|)/2，单位 m。五次失败的首次 F > 0 且余量 < 0 均与源 2 前车制动同帧。此时纵向投影已经重叠，仍在接近，OBB 尚有 0.064–0.228 m 净距。横向门只检查一个投影方向，不能据此判定碰撞。','',
    '4. **转向与接触。** 五次接管时自车 Y 为 −0.974 至 −0.688 m，仍在中车道。制动逻辑按最近车道中心锁定目标 Y = 0。前轮指令由负转正，MPC 跳过求解（−100）。100–175 ms 后才出现 OBB 接触，接触帧仍是控制源 2、规划码 0。联合在这些帧中比第三章多向右 0.484–0.524 m，净距尚有 0.603–0.631 m。','',
    '5. **后续故障。** 接触后 25–525 ms 才在重规划时出现不可行码 6，日志记录 UCT 为 infeasible，切换到源 3。9.025–10.025 s 释放后才报求解码 4、进入源 4。以上为记录内后续事件，不足以推断实车碰撞后的物理运动。','',
    '## 外层成功与内层迭代上限要分开看','',
    '所有种子首次前车制动前的共同窗口 5.000–6.200 s 包含每种方法 6 × 49 = 294 次求解。第三章 294 次均记录外层码 0、内层码 1、迭代 50 次，包括通过的 60501。第四章和联合在该窗口各有 294 次外层与内层均为 0。源码中仅特定配置会将内层非零转为外层求解失败，见 src/mpc_controller.cpp 第 1059、1081–1090 行。第三章的预览是实际返回并获接受的迭代结果，不能据此声称已经收敛。内层达到迭代上限与接触并非一一对应，现有配置也无法单独量化求解精度的影响。','',
    '## 为什么 60501 通过','',
    '该种子在 6.000 s 已右移 0.531 m，五个失败种子此时仅右移 0.349–0.450 m。只看前向中心差为正的帧，60501 最小横向门余量仍有 0.128 m，未触发接管。6.725 s 时最小净距 0.137 m。两例切入延迟更长的 6403 和 77089 仍发生接触，单凭延迟长短无法说明成败。','',
    '## 同一时刻的计划、短时域预览和实际运动','',
    '取 6.000 s 的预测、计划和 MPC 预览，统一对齐到第三章首次接触或最近时刻。Y 向右为负，周车误差为 P2 回读减实际。最后一列只把自车 Y 换成 6 s 计划值，保持实测 X、航向与周车位姿，复算静态净距。','',
    '|种子|时刻 / s|周车 Y 误差 / m|计划 Y / m|预览 Y / m|实际 Y / m|替换后净距 / m|','|---:|---:|---:|---:|---:|---:|---:|']
    for z in anchors:
        if z['arm']==C3:lines.append('|'+str(z['种子'])+'|'+'|'.join(fmt(z[k]) for k in ('对齐时刻_s','回读Y误差_m','自车计划Y_m','自车MPC预览Y_m','自车实际Y_m','仅替换计划Y的静态净距_m'))+'|')
    lines+=['',
    '五个接触帧中，周车横向误差为 +0.019 至 +0.028 m，预测略偏向切入前车道。该时刻有误差，量级小于自车计划与执行的差额。60501 对齐时的周车误差更大却通过。此处无法排除厘米级误差对阈值的影响，也不能由静态替换推断轨迹动力学可达性。','',
    '## 论文表述边界','',
    '- 比较对象是相同预测策略下的闭环配置。第四章使用车道参考与屏障 MPC（2、5）。其自车纵向进度不同，13 m 距离门的脚本触发时刻为 4.110 s，另外两臂为 4.150 s。第四章的 25 ms 轨迹在 4.125 s 首次记录到纵向中心距不超过 13 m。周车横速首次非零早 25–50 ms。第四章六次均先右移再返中。联合六次均右移一次，全部通过，最小净距均小于第四章。不可宣称联合在该场景净距最大。','',
    '- 第三章与联合最有利于识别控制配置作用。共同规划首动作保持一致直至第三章首次接触，闭环反馈使后续预测、计划坐标等发生变化。掩码同时影响屏障、局部核和监督逻辑。尚无固定预测回放、关闭制动接管或逐项消融来分离各机制的独立贡献。仅能描述接管与原有跟踪偏差共同出现。','',
    '- 每组 6 个种子，不据此估计总体事故概率。第三章净距为零的种子不计算相对增幅，用通过数和净距绝对差描述。指标和接触均按 25 ms 采样，实际首次接触可落在前一采样点之后。','',
    '## 数据复核与索引','',
    '核对 18 份 verified.json 中的文件哈希、种子、方法、控制配置、模型、服务、策略和投影版本。原三种子联合复用 history_3s 记录，CI-7 目标车始终快于 4 m/s，低速分支从未启用。18 组都只有未修正或横向运动触发的纵向修正，网络 Y 保留。未启用计划真值。每次记录 60 个冷启动匀速包和 241 个网络包；报告中的预测对齐取实际 P2 回读，50 ms 网格间线性插值。预览与计划取 6 s 同步帧，不把未来真值用于在线控制。'.replace('；','。'),'',
    '- [三臂审计](CI7三臂审计.csv)、[制动与接触](CI7制动与接触.csv)、[六秒预测与响应](CI7六秒预测与响应.csv) 记录各次事件和静态几何对照。','- [几何控制时序](CI7几何控制时序.csv)、[逐帧配对摘要](CI7逐帧配对摘要.csv)、[非计时逐帧差异](CI7非计时逐帧差异.csv) 覆盖各 601 帧，逐对取共有字段，排除 solve_ms 与 t_ctrl_ms，缺测同位视为相同。非计时全字段含模式相关的风险诊断，故其差异不能直接等同于运动差异。观测包括未舍入自车状态，可能早于轨迹 CSV 出现细小差异。','',
    '冻结源码位于同级 p2_matrix_1216/frozen/cpp_port。方法见 include/risk_planner_api.h 第 44–55、205–217 行。触发见 sim/scenarios/scenario_engine.cpp 第 495–510 行。规划周期见 src/planner_core.cpp 第 329–356 行，动作见 src/long_horizon_planner.cpp 第 34–36、680–686 行。制动门见 src/brake_supervisor.hpp 第 104–110、157–159、183–214 行。核覆盖、乘子、制动和接管顺序见 src/mpc_controller.cpp 第 214–243、289–292、433–436、600–634、744–782 行。','']
    (D/'CI7碰撞复核.md').write_text('\n'.join(lines),encoding='utf-8')
if __name__=='__main__':
    run()
