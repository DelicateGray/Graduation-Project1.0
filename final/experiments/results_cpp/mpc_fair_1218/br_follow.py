# -*- coding: utf-8 -*-
"""Read-only analysis of BR-02 recordings. python -B br_follow.py [--partial] [--check]"""
from pathlib import Path
import csv, json, sys, os, io, hashlib, argparse
os.environ['OPENBLAS_NUM_THREADS']='1'
sys.dont_write_bytecode=True
import numpy as np
D=Path(__file__).resolve().parent
P2=D.parent/'p2_matrix_1216'
sys.path.insert(0,str(P2))
import geometry_audit as geo

SOURCE=('常规MPC','限速','前车应急','规划应急','故障停车','释放制动')
ARMS=('历史第三章','F','B','J')
PAIRS=((0,1),(1,2),(2,3))
SCALE=1.e-6

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def load(p):
    return json.loads(p.read_text(encoding='utf-8-sig'))

def groups(partial):
    config=load(D/'experiment.json')
    assert sha(D/'build.json')==config['build'] and sha(D/'run.py')==config['code']
    for file,s in load(D/'build.json')['hashes'].items():
        assert sha(D/file)==s,file
    head=config['original']
    items=[r for r in config['jobs'] if r['scene']=='BR-02']
    assert len(items)==18 and len(set(it['path'] for it in items))==18
    assert len(set(it['seed'] for it in items))==6
    done=[]
    for run in head['ids']:
        rows=[it for it in items if it['run_id']==run]
        assert [r['arm'] for r in rows]==list('FBJ') and len(set(it['seed'] for it in rows))==1
        assert rows[1]['base']==rows[2]['base'] and rows[1]['archive']==rows[2]['archive']
        if not all((Path(r['path'])/'verified.json').is_file() for r in rows):
            if partial: continue
            raise FileNotFoundError(f'BR-02 {run} 缺少 F、B、J 的完整核验记录')
        done.append([dict(rows[0],arm=ARMS[0],path=rows[0]['base']),*rows])
    assert len(done)==6 or partial
    if not done: raise RuntimeError('尚无完整三臂配对')
    return config,done

def spans(mask):
    edges=np.diff(np.r_[0,np.asarray(mask,int),0])
    return list(zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)-1))

def closure(e,v,d,b):
    def distance(v,d,t):
        q=t if d<1e-6 else min(t,v/d)
        return q*(v-.5*d*q)
    def delta(t):
        return e*min(.15,t)+distance(e,b,max(0,t-.15))-distance(v,d,t)
    end=.15+e/b
    stop=v/d if d>1e-6 else end
    worst=max(0.,delta(.15),delta(end),delta(stop))
    if b>d:
        eq=(e-v+.15*b)/(b-d)
        if .15<eq<min(end,stop): worst=max(worst,delta(eq))
    return worst+2.

def braking(tr,actor):
    # Rebuild the two gap thresholds on the recorded states, without simulating the policy.
    t=tr['t']
    vx=tr['a1_vx']
    c,s=np.cos(tr['ego_yaw']),np.sin(tr['ego_yaw'])
    assert (tr['a1_yaw']==0).all() and (tr['a1_vy']==0).all()
    gap=(tr['a1_x']-tr['ego_x'])*c+(tr['a1_y']-tr['ego_y'])*s-.5*(geo.EGO[0]+actor['length']*abs(c)+actor['width']*abs(s))
    d=0.; out=[]
    for i in range(len(t)):
        if i: d=max(0.,min(10.,d+(-40*(vx[i]-vx[i-1])*c[i]-d)/3))
        v,e=max(0.,vx[i]*c[i]),max(0.,tr['ego_vx'][i])
        out.append([gap[i],closure(e,v,d,4.)+.8,closure(e,v,d,2.),e-v,d])
    return np.array(out).T

def facts(item,arm,config):
    d=Path(item['path']); v=load(d/'verified.json'); cfg=load(d/'scenario.json')
    assert sha(Path(item['base'])/'verified.json')==item['archive']
    assert cfg==load(Path(item['base'])/'scenario.json')
    assert cfg['case']==v['case']==item['case'] and cfg['seed']==item['seed']==v['seed']
    assert not cfg['scheduled_oracle'] and cfg['safety_stage']==3
    assert cfg['method']==('ch3only' if arm in ARMS[:2] else 'joint_k2')
    assert cfg['controller_mask']==(1 if arm in ARMS[:2] else 5)
    assert v['checkpoint']==config['original']['model'] and v['modes']==[1023,0,0]
    assert all(v[k]==config['original'][k] for k in ('adapter','policy','projection','service','intervention'))
    if arm!=ARMS[0]:
        assert v['runner']==sha(D/'fair.exe') and v['launcher']==config['code']
        assert v['arm']==arm and v['run_id']==item['run_id'] and load(d/'command.json')['env']['FAIR_ARM']==arm
    assert load(d/'finished.json')['returncode']==0
    for file,s in v['files'].items():
        assert sha(d/file)==s,(d,file)
    return d,cfg,v

def audit_qp(d,k,tr,attempts):
    log=(d/'run.log').read_text(errors='replace').splitlines()
    audit=[line.split()[1:] for line in log if line.startswith('[FAIR_QP]')]
    plain=[line.split()[1:] for line in log if line.startswith('[RP_QP]')]
    old=k['方案']==ARMS[0]
    assert plain and len(audit)==(0 if old else len(plain))
    series={}
    for j,r in enumerate(plain):
        frame=round(float(r[0])*40)
        attempt,outer,native,it=map(int,r[1:5])
        values=dict(**k,时刻_s=tr['t'][frame],调用序号=attempt,外层码=outer,原生码=native,迭代数=it,
                    恢复后实测初始化=None,刷新初值=None,监督跟车=None,限速=None,QP风险侧数=None,CBF下界数=None,
                    其他约束侧数=None,初始对偶参数=None,帧最终状态=int(tr['solver_status'][frame]),
                    控制来源=SOURCE[int(tr['control_source'][frame])])
        if not old:
            a=audit[j]
            assert len(a)==31 and a[:5]==r[:5] and int(a[5])==50
            resumed,refresh,follow,service,active,risk=map(int,a[6:12])
            guard=int(a[28])
            assert guard==600 and active==risk==(50 if k['方案']=='J' else 0)
            assert (not follow and not refresh) or k['方案'] in ('B','J')
            values.update(恢复后实测初始化=resumed,刷新初值=refresh,监督跟车=follow,限速=service,
                          QP风险侧数=active,CBF下界数=risk,其他约束侧数=guard,初始对偶参数=float(a[20]))
        series.setdefault(frame,[]).append(values)
        attempts.append(values)
    assert set(series)==set(np.flatnonzero(tr['solver_status']!=-100))
    for frame,group in series.items():
        r=group[-1]
        assert len(group)==r['调用序号'] and len(group)<=2
        assert (r['帧最终状态']==0)==(r['外层码']==0 and (old or r['原生码']==0))
    return series

def inspect(item,config,attempts,events,following,activity):
    arm=item['arm']
    d,cfg,v=facts(item,arm,config)
    k={'运行编号':item['run_id'],'种子':item['seed'],'方案':arm}
    g,_,_,_,_,b=geo.inspect(d,'BR-02',item['run_id'],cfg['method'])
    assert v['success']==g['success']
    tr=geo.read_trace(d); t=tr['t']; code=tr['control_source'].astype(int)
    assert len(t)==801 and abs(t[-1]-20)<1.e-8
    if arm=='J':
        prior=geo.read_trace(Path(item['base']))
        assert geo.history_hashes(tr)==geo.history_hashes(prior)
        for name in ('solver_status','plan_status','plan_a0','control_fault'):
            assert np.array_equal(tr[name],prior[name])
    with np.load(d/'raw5s.npz',allow_pickle=False) as h:
        obs,xy=h['state'],h['xy']
        assert (obs[:,1:4,4]==0.).all() and (h['code'][60:,:3]==1).all()
        assert np.allclose(h['times'],t[::2])
    plans={}
    for line in (d/(item['case']+'.jsonl')).read_text(encoding='utf-8-sig').splitlines():
        view=json.loads(line)
        plans[round(view['t']*40)]=np.array(view['plan'])
    assert len(plans)==201
    actor=cfg['actors'][0]
    ego=geo.Vehicle(tr,'ego_',*geo.EGO)
    lead=geo.Vehicle(tr,'a1_',actor['length'],actor['width'])
    road=lead.x-ego.x-ego.ext_x-lead.ext_x
    speed=tr['ego_vx']*ego.c-tr['ego_vy']*ego.s
    closing=speed-tr['a1_vx']
    slow=tr['a1_vx']==2.
    assert slow.any() and slow[np.flatnonzero(slow)[0]:].all()
    gap=ego.gap(lead)
    calc=braking(tr,actor)
    qp=audit_qp(d,k,tr,attempts)
    first=lambda mask: geo.first(t,mask)
    brake=spans(code==2)
    release=spans(code==5)
    rel=release[0][0]
    assert brake[0][1]+1==rel
    fault=first(code==4)
    assert (fault is None)==(g['fault_stop_frames']==0)
    frame_fault=round(40*fault) if fault is not None else None
    if frame_fault is not None:
        assert (code[frame_fault:]==4).all() and tr['solver_status'][frame_fault]==4
    valid=(tr.get('barrier_valid',np.zeros(801))==1)
    bind=valid&(tr.get('barrier_max_binding_dual',np.zeros(801))>SCALE)
    slack=valid&(tr.get('barrier_max_lower_slack',np.zeros(801))>SCALE)
    if arm in ('B','J'): assert np.array_equal(valid,tr['solver_status']==0)
    if arm=='B': assert not bind.any() and not slack.any()
    tags={}
    def note(n,txt):
        if n is not None: tags.setdefault(int(n),[]).append(txt)
    def add(mask,txt):
        at=first(mask)
        if at is not None: note(round(40*at),txt)
    add(tr['a1_vx']<tr['a1_vx'][0],'原前车减速')
    add(slow,'原前车达到2m/s')
    for n in np.r_[0,np.flatnonzero(np.diff(code))+1]:
        note(n,SOURCE[code[n]])
    for n in (rel-1,rel,rel+1,320,400,800): note(n,'定时记录')
    for n,series in qp.items():
        if series[0]['原生码'] or len(series)>1:
            if arm!=ARMS[0] or series[0]['外层码']: note(n,'求解异常或重试')
    for field,label in ((b['lead_front_ttc_time_s'],'最小TTC'),(b['lead_parallel_start_s'],'并行开始'),
            (b['lead_pass_complete_s'],'完整超越'),(g['closest_s'],'全局最近'),(b['lead_gap_s'],'原前车最近')):
        if field is not None: note(round(field*40),label)
    if b['lead_pass_complete_s'] is not None:
        assert ((lead.x+lead.ext_x-ego.x+ego.ext_x)[t>=b['lead_pass_complete_s']]<0).all()
    add(abs(ego.y)>=1.75,'出中道')
    add(bind,'首次CBF绑定')
    add(slack,'首次明显松弛')
    add(tr['parking_hold']>0,'驻车保持')
    stable=slow&(abs(ego.y)<1.75)&(road>0)&(code<=1)&(tr['solver_status']==0)
    spans_main=spans(stable&(abs(closing)<=.25))
    longest=max(spans_main,key=lambda ab:ab[1]-ab[0],default=None)
    duration=(longest[1]-longest[0])/40 if longest else 0.
    tail=any(hi-lo>=80 and hi==800 for lo,hi in spans_main)
    for lo,hi in spans_main:
        u=slice(lo,hi+1)
        if hi-lo>=80:
            note(lo,'持续跟车开始'); note(hi,'持续跟车末帧')
        following.append({**k,'起点_s':t[lo],'终点_s':t[hi],'跨度_s':(hi-lo)/40,'至少2秒':int(hi-lo>=80),
            '保持到终点':int(hi==800),'平均道路纵速_kmh':speed[u].mean()*3.6,'速差RMS_mps':np.mean(closing[u]**2)**.5,
            '平均纵距_m':road[u].mean(),'最小纵距_m':road[u].min(),'最大纵距_m':road[u].max(),
            '限速帧比例':np.mean(code[u]==1),'末帧横向位置_m':ego.y[hi]})
    for n,labels in sorted(tags.items()):
        gp,hard,service,relative,decel=calc[:,n]
        events.append({**k,'时刻_s':t[n],'事件':'、'.join(labels),'自车道路纵速_kmh':3.6*speed[n],
            '前车速度_kmh':tr['a1_vx'][n]*3.6,'原前车车体净距_m':gap[n],'投影纵距_m':road[n],
            '自车横位_m':ego.y[n],'沿自车朝向间距_m':gp,'普通保持线_m':hard,'常规制动放行线_m':service,
            '朝向接近速度_mps':relative,'前车滤波减速度_mps2':decel,'左前轮力矩_Nm':tr['T_fl'][n],
            '控制来源':SOURCE[code[n]],'最终状态':tr['solver_status'][n],'CBF绑定':int(bind[n]),
            '规划末点y_m':plans[n][-1,1] if n in plans else None})
    for n in np.flatnonzero(valid):
        activity.append({**k,'时刻_s':t[n],'CBF下界数':qp[n][-1]['CBF下界数'],'最小残差':tr['barrier_min_residual'][n],
            '最小残差节点':int(tr['barrier_min_stage'][n]),'最大下界乘子':tr['barrier_max_lower_dual'][n],
            '最大绑定乘子':tr['barrier_max_binding_dual'][n],'最大下界松弛':tr['barrier_max_lower_slack'][n],
            '绑定':int(bind[n]),'左前轮力矩_Nm':tr['T_fl'][n],'自车横位_m':ego.y[n],'前车净距_m':gap[n]})
    fail=' → '.join(f"{x['外层码']}/{x['原生码']}/{x['迭代数']}" for x in qp.get(frame_fault,[]))
    rec={**k,'成功':g['success'],'碰撞':g['collision'],'越界':g['offroad'],'故障停车_s':fault,'故障帧调用':fail,
        '驻车保持_s':first(tr['parking_hold']>0),'前车首次降速_s':first(tr['a1_vx']<tr['a1_vx'][0]),'前车降至2mps_s':first(slow),
        '首次应急_s':t[brake[0][0]],'首次释放_s':t[rel],'首次保压时长_s':t[rel]-t[brake[0][0]],
        '首次释放左前轮力矩_Nm':tr['T_fl'][rel],'首次释放持续_s':(release[0][1]-rel+1)/40,
        '前车应急次数':len(brake),'前8秒前车应急次数':sum(lo<320 for lo,hi in brake),
        '后续应急时刻_s':' | '.join(f'{t[n]:.3f}' for n,_ in brake[1:]),'8秒原前车净距_m':gap[320],
        '制动段前车最小净距_m':gap[(tr['a1_vx']<tr['a1_vx'][0])&(t<=first(slow))].min(),
        '前车在前方最小净距_m':b['lead_front_gap_m'],'前车全程最小净距_m':b['lead_gap_m'],
        '前车最小TTC_s':b['lead_front_ttc_s'],'前车最小TTC时刻_s':b['lead_front_ttc_time_s'],
        '前车TET_s':b['lead_front_tet_2_s'],'全局最小净距_m':g['min_gap_m'],'全局最近车号':g['closest_slot'],
        '全局最近时刻_s':g['closest_s'],'路线':g['lane_route'],'出中道_s':first(abs(ego.y)>=1.75),
        '并行开始_s':b['lead_parallel_start_s'],'并行最小净距_m':b['lead_parallel_gap_m'],
        '完整超越_s':b['lead_pass_complete_s'],'最长速度匹配_s':duration,'持续跟车到终点':int(tail),
        '行程_m':g['dx_m'],'均速_kmh':g['v_mean_kmh'],'纵向jerk有效值_mps3':g['jerk_rms'],
        '有效求解帧':len(qp),'原生非零次数':sum(x['原生码']!=0 for seq in qp.values() for x in seq),
        '重试帧':sum(len(seq)>1 for seq in qp.values()),'恢复实测初始化帧':sum(x[0]['恢复后实测初始化'] for x in qp.values()) if arm!=ARMS[0] else None,
        '刷新初值帧':sum(x[0]['刷新初值'] for x in qp.values()) if arm!=ARMS[0] else None,
        '监督跟车求解帧':sum(x[0]['监督跟车'] for x in qp.values()) if arm!=ARMS[0] else None,
        'CBF有效记录帧':int(valid.sum()),'首次绑定_s':first(bind),'绑定帧':int(bind.sum()),'首次明显松弛_s':first(slack),
        '最大下界松弛':tr['barrier_max_lower_slack'][valid].max() if valid.any() else None}
    return dict(tr=tr,rec=rec,obs=obs,xy=xy,plans=plans,calc=calc,bind=bind,valid=valid,qp=qp,g=g)


def compare(u,v,snapshots):
    a,b=u['tr'],v['tr']
    old,new=u['rec'],v['rec']
    t=a['t']; assert u['g']['actor_history_sha256']==v['g']['actor_history_sha256']
    assert np.array_equal(u['obs'][:,1:],v['obs'][:,1:])
    key={'运行编号':old['运行编号'],'种子':old['种子'],'基准':old['方案'],'对照':new['方案']}
    def first(mask):return geo.first(t,mask)
    def delta(name):return abs(a[name]-b[name])
    torque=np.maximum.reduce([delta('T_'+x) for x in ('fl','fr','rl','rr')])
    steering=delta('delta_rad')
    execution=first((torque>0)|(steering>0))
    practical=first((torque>.01)|(steering>.0001))
    code=first(delta('control_source')>0)
    abt=t[::2]
    obs=np.abs(u['obs'][:,:1,1:5]-v['obs'][:,:1,1:5]).max((1,2))
    raw=np.abs(u['xy'][:,:3]-v['xy'][:,:3])
    L,R=u['plans'],v['plans']
    plan=next((t[n] for n in L if L[n].shape!=R[n].shape or np.abs(L[n]-R[n]).max()>.0001),None)
    lane=next((t[n] for n in L if abs(L[n][-1,1]-R[n][-1,1])>.1),None)
    p=geo.first(abt,raw[:,0].max((1,2))>1.e-7)
    other=geo.first(abt,raw.max((1,2,3))>1.e-7)
    binding=new['首次绑定_s']
    slack=new['首次明显松弛_s']
    row={**key,'首次执行差_s':execution,'首次转角差_s':first(steering>0),'首次任一力矩差_s':first(torque>0),
        '执行差超过观察阈值_s':practical,'首次控制来源差_s':code,'首次自车纵速差大于0.01mps_s':first(delta('ego_vx')>.01),
        '首次横位差大于1cm_s':first(delta('ego_y')>.01),'首次求解状态差_s':first(delta('solver_status')>0),
        '首次规划动作差_s':first(delta('plan_a0')>0),'首次规划状态差_s':first(delta('plan_status')>0),
        '首次规划轨迹差过0.1mm_s':plan,'首次规划末点横差过0.1m_s':lane,
        '首次50ms观测自车位置速度差过1e-7_s':geo.first(abt,obs>1.e-7),
        '首次1号预测差过1e-7m_s':p,'首次任意预测差过1e-7m_s':other,
        '首次1号预测差过1cm_s':geo.first(abt,raw[:,0].max((1,2))>.01),
        '对照首次CBF绑定_s':binding,'对照首次明显松弛_s':slack,
        '对照首次绑定减首次执行差_s':binding-execution if binding is not None and execution is not None else None}
    if execution is not None and new['方案']=='J':
        before=(t<execution)&v['valid']
        assert before.any()
        row.update({'首次执行差前J有效帧':before.sum(),'首次执行差前J最小残差':b['barrier_min_residual'][before].min(),
            '首次执行差前J最大下界乘子':b['barrier_max_lower_dual'][before].max(),
            '首次执行差前J最大绑定乘子':b['barrier_max_binding_dual'][before].max()})
    else:
        row.update({name:None for name in ('首次执行差前J有效帧','首次执行差前J最小残差','首次执行差前J最大下界乘子','首次执行差前J最大绑定乘子')})
    pre=round(old['首次释放_s']*40)
    for label,case in (('基准',u),('对照',v)):
        gp,limit,service,closing,d=case['calc'][:,pre]
        row[label+'释放比较帧控制来源']=SOURCE[int(case['tr']['control_source'][pre])]
        row[label+'释放比较帧左前轮力矩_Nm']=case['tr']['T_fl'][pre]
        row[label+'释放比较帧实距_m']=gp
        row[label+'释放比较帧实距减普通保持线_m']=gp-limit
        row[label+'释放比较帧常规放行线减实距_m']=service-gp
        row[label+'释放比较帧接近速度_mps']=closing
    for name in ('成功','首次释放_s','前车应急次数','8秒原前车净距_m','前车在前方最小净距_m','前车最小TTC_s',
                 '前车TET_s','全局最小净距_m','行程_m','均速_kmh','纵向jerk有效值_mps3'):
        row['对照减基准_'+name]=new[name]-old[name]
    marks={}
    for event,sec in (('首次执行差',execution),('执行差过观察阈值',practical),('首次控制来源差',code),
            ('首次规划动作差',row['首次规划动作差_s']),('规划末点横差过0.1m',lane),
            ('基准首次释放',old['首次释放_s']),('对照首次释放',new['首次释放_s']),
            ('对照首次CBF绑定',binding),('对照首次明显松弛',slack),
            ('基准故障',old['故障停车_s']),('对照故障',new['故障停车_s'])):
        if sec is None:continue
        k=round(sec*40)
        for n in range(max(0,k-1),min(801,k+2)):
            marks.setdefault(n,[]).append(event+('前一帧' if n<k else '后一帧' if n>k else ''))
    for n,label in sorted(marks.items()):
        s={**key,'时刻_s':t[n],'事件':'、'.join(label),'最大力矩差_Nm':torque[n],'转角差_rad':steering[n],
           '1号预测最大坐标差_m':raw[n//2,0].max() if n>=120 else None}
        for prefix,q in (('基准',u),('对照',v)):
            tr=q['tr']
            call=q['qp'].get(n,[{}])[-1]
            s[prefix+'控制来源']=SOURCE[int(tr['control_source'][n])]
            s[prefix+'左前轮力矩_Nm']=tr['T_fl'][n]
            s[prefix+'转角_rad']=tr['delta_rad'][n]
            s[prefix+'自车纵速_mps']=tr['ego_vx'][n]
            s[prefix+'横位_m']=tr['ego_y'][n]
            s[prefix+'规划动作']=tr['plan_a0'][n]
            s[prefix+'最近规划末点y_m']=q['plans'][n//4*4][-1,1]
            s[prefix+'原生码']=call.get('原生码')
            s[prefix+'监督跟车']=call.get('监督跟车')
            for name,field in (('最小残差','barrier_min_residual'),('最大绑定乘子','barrier_max_binding_dual'),
                    ('最大下界松弛','barrier_max_lower_slack')):
                s[prefix+name]=tr[field][n] if q['valid'][n] else None
        snapshots.append(s)
    return row

def collect(partial=False):
    config,batches=groups(partial)
    rows,attempts,events,following,activity,pairs,snapshots=[],[],[],[],[],[],[]
    for batch in batches:
        cases=[inspect(it,config,attempts,events,following,activity) for it in batch]
        rows.extend(o['rec'] for o in cases)
        for i,j in PAIRS:
            pairs.append(compare(cases[i],cases[j],snapshots))
    return rows,pairs,snapshots,events,following,activity,attempts


TABLES=('监督逐次指标','监督配对分叉','分叉前后帧','制动事件','跟车区间','约束活动','求解时序')

def fmt(v,n=3):
    if v is None:return '—'
    return f'{v:.{n}f}'

def outcome(r):
    if r['故障停车_s'] is not None:return f"故障 {fmt(r['故障停车_s'])} s"
    if r['完整超越_s'] is not None:return f"{r['路线'][-1]}超 {fmt(r['完整超越_s'])} s"
    if r['持续跟车到终点']:return f"跟车 {fmt(r['最长速度匹配_s'])} s"
    return '未持续匹配'

def report(tables,prefix):
    rows,pairs,marks,events,following,activity,attempts=tables
    old,F,B,J=groups_arms=[rows[j::4] for j in range(4)]
    n=len(F)
    of,fb,bj=[pairs[j::3] for j in range(3)]
    def avg(rs,k):return np.mean([r[k] for r in rs])
    def count(rs,k):return sum(x[k] is not None for x in rs)
    assert all(q['首次应急_s']==r['首次应急_s']==s['首次应急_s'] for q,r,s in zip(F,B,J))
    assert all(q['首次释放_s']==r['首次释放_s'] for q,r in zip(B,J))
    assert all(p['首次执行差_s']==p['首次控制来源差_s']==f['首次释放_s'] for p,f in zip(fb,F))
    assert all(p['基准释放比较帧实距减普通保持线_m']>0 and p['基准释放比较帧常规放行线减实距_m']>0
               and p['基准释放比较帧接近速度_mps']>.05 for p in fb)
    assert all(p['基准释放比较帧左前轮力矩_Nm']==0 and p['对照释放比较帧左前轮力矩_Nm']==-650 for p in fb)
    assert all(q['首次释放左前轮力矩_Nm']==-612.5 for q in B+J)
    assert all(p['首次执行差_s']<p['首次1号预测差过1e-7m_s'] for p in fb)
    assert all(x['碰撞']==x['越界']==0 for x in rows)
    assert all(x['成功']==int(x['故障停车_s'] is None) for x in rows)
    assert all(x['CBF有效记录帧']>0 for x in B+J)
    ss=[r for r in following if r['至少2秒'] and r['保持到终点']]
    fault=[r for r in rows if r['故障停车_s'] is not None]
    header='全量' if n==6 else '阶段'
    doc=[f'# BR-02 统一求解设置后的跟车与超越复核（{header} {n}/6）','',
        f"**成功次数为历史第三章 {sum(r['成功'] for r in old)}/{n}、F {sum(r['成功'] for r in F)}/{n}、B {sum(r['成功'] for r in B)}/{n}、J {sum(r['成功'] for r in J)}/{n}。** 各组均无碰撞和越界，未成功的 {len(fault)} 次均触发故障停车。J 与相同种子的原第五章归档运动、执行、求解状态与规划动作逐帧一致。",'',
        'F 保留第三章跟踪控制，统一无效约束掩码、原生求解验收、释放后初值、限速参数与适用时的重试。B 保留第五章制动监督、跟车、超越和求解逻辑，只屏蔽 CBF 下界。J 启用该下界。按 [experiment.json](experiment.json) 的 FAIR_ARM 与 [fair.diff](fair.diff) 认定方案，B 的场景文件仍沿用联合配置。','',
        '## 逐组结果','',
        '故障和完整超越列示发生时刻，跟车列示持续到终点的最长匹配时长。三者单位均为秒。','',
        '| 编号 | 种子 | 历史第三章 | F | B | J |','|---|---|---|---|---|---|']
    for group in zip(*groups_arms):
        doc.append(f"| {group[0]['运行编号']} | {group[0]['种子']} | "+' | '.join(map(outcome,group))+' |')
    doc+=['','每个指标先逐次计算，再按种子等权平均。故障后的帧保留到 20 s。','',
        '| 指标 | 历史第三章 | F | B | J | B 减 F | J 减 B |','|---|---:|---:|---:|---:|---:|---:|']
    for title,name in [('首次应急持续 s','首次保压时长_s'),('前 8 s 应急次数','前8秒前车应急次数'),
           ('8 s 原前车净距 m','8秒原前车净距_m'),('原前车制动中最小净距 m','制动段前车最小净距_m'),
           ('原前车在前方最小净距 m','前车在前方最小净距_m'),('原前车全程最小净距 m','前车全程最小净距_m'),
           ('所有车最小净距 m','全局最小净距_m'),('原前车最小 TTC s','前车最小TTC_s'),
           ('原前车 TTC 低于 2 s 累计 s','前车TET_s'),('纵向加加速度 RMS m/s³','纵向jerk有效值_mps3'),
           ('均速 km/h','均速_kmh'),('行程 m','行程_m')]:
        x=[avg(rs,name) for rs in groups_arms]
        doc.append('| '+title+' | '+' | '.join(map(fmt,x))+f' | {x[2]-x[1]:+.3f} | {x[3]-x[2]:+.3f} |')
    doc+=['',
        f"将历史第三章换成 F，成功次数不变，首次应急持续时间不变。F 换成 B 后，前 8 s 应急次数平均减少 {avg(F,'前8秒前车应急次数')-avg(B,'前8秒前车应急次数'):.3f} 次，纵向加加速度 RMS 降低 {(1-avg(B,'纵向jerk有效值_mps3')/avg(F,'纵向jerk有效值_mps3'))*100:.2f}%。保留第五章监督逻辑且屏蔽 CBF 的 B 仍有 {count(B,'故障停车_s')}/{n} 次故障，其最小 TTC 均值相对 F 变化 {avg(B,'前车最小TTC_s')-avg(F,'前车最小TTC_s'):+.3f} s。",'',
        '## 首次应急何时释放','',
        'F 与 B 都屏蔽 CBF。首次应急开始时刻一致，首次执行差在 F 首次释放时出现，早于原前车预测轨迹的首次差异。F 在该帧左前轮力矩已回到 0，B 仍为 −650 N·m。B 与 J 首次释放时刻一致，首帧都是 −612.5 N·m。','',
        '| 编号 | 首次应急 | F 释放 | B、J 释放 | F 释放时距普通保持线的余量 m | 距常规放行线仍差 m | F、B 首次前车预测差 | 前 8 s 应急次数 F / B / J |',
        '|---|---:|---:|---:|---:|---:|---:|---:|']
    for f,b,j,p in zip(F,B,J,fb):
        doc.append(f"| {f['运行编号']} | {fmt(f['首次应急_s'])} | {fmt(f['首次释放_s'])} | {fmt(b['首次释放_s'])} | {p['基准释放比较帧实距减普通保持线_m']:.3f} | {p['基准释放比较帧常规放行线减实距_m']:.3f} | {fmt(p['首次1号预测差过1e-7m_s'])} | {f['前8秒前车应急次数']} / {b['前8秒前车应急次数']} / {j['前8秒前车应急次数']} |")
    doc+=['',
        '复算依据为[制动监督器](../p2_matrix_1216/frozen/cpp_port/src/brake_supervisor.hpp)第 106–116、183–215、228–229、347–370 行。普通保持线由 4 m/s² 制动距离加 2 m 基础值和 0.8 m 滞回得到，常规放行线按 2 m/s² 加 2 m 基础值。两者均计入 0.15 s 延迟和前车减速。此处使用沿自车朝向的间距。周车横向速度始终为零，无切入走廊附加余量。F 首次释放时实际间距已超过普通保持线，但仍低于常规放行线，且两车仍在接近。B 和 J 按跟车状态继续维持应急制动。','',
        '这将首次分叉定位到制动监督。F 与 B 还同时改变后续跟车限速、超越参考、低速初值刷新和风险参数，后续差异不能全部归因于第一次保压。','',
        '## 单独恢复 CBF 下界后的分叉','',
        '记录每个对照最早出现差异的时刻，单位 s。执行差按归档的四轮力矩或转角任一不同计。另设观察阈值为 0.01 N·m 或 0.0001 rad，供判断差异量级。较高精度的在线观测差可能早于舍入后的执行记录差。','',
        '| 编号 | B、J 首次执行差 | 执行差过阈值 | 规划动作差 | 控制来源差 | J 首次明显松弛 | J 首次绑定 | J 绑定帧数 |',
        '|---|---:|---:|---:|---:|---:|---:|---:|']
    for r,j in zip(bj,J):
        doc.append(f"| {j['运行编号']} | {fmt(r['首次执行差_s'])} | {fmt(r['执行差超过观察阈值_s'])} | {fmt(r['首次规划动作差_s'])} | {fmt(r['首次控制来源差_s'])} | {fmt(j['首次明显松弛_s'])} | {fmt(j['首次绑定_s'])} | {j['绑定帧']} |")
    doc+=['',
        f"J 在 {count(J,'首次绑定_s')}/{n} 组出现明显绑定，其中 {sum(r['对照首次绑定减首次执行差_s'] is not None and r['对照首次绑定减首次执行差_s']>0 for r in bj)} 组首次执行差更早。按 [mpc_controller.cpp](mpc_controller.cpp) 中 read_activity 的记录，约束残差加松弛的绝对值 ≤ 10⁻⁴ 且绑定乘子大于 10⁻⁶ 记作绑定。下界松弛大于 10⁻⁶ 另行记录。只统计成功求解帧。关闭约束后仍会计算残差，B 的负残差不能算作活动约束违反。",'']
    doc+=['逐组比较，J 相对 B 在原前车前方阶段最小净距、最小 TTC、TTC 低于 2 s 的累计时长三个指标上均有改善。全局最小净距的平均变化受最近对象和个别超越轨迹影响。','',
        '| 编号 | B 原前车最小 TTC s | J 原前车最小 TTC s | 在前方最小净距差 m | 低于 2 s 时长差 s | 全局最近车号 B → J | 全局最小净距差 m |',
        '|---|---:|---:|---:|---:|---|---:|']
    for u,j,p in zip(B,J,bj):
        assert p['对照减基准_前车最小TTC_s']>0 and p['对照减基准_前车在前方最小净距_m']>0 and p['对照减基准_前车TET_s']<0
        doc.append(f"| {u['运行编号']} | {u['前车最小TTC_s']:.3f} | {j['前车最小TTC_s']:.3f} | {p['对照减基准_前车在前方最小净距_m']:+.3f} | {p['对照减基准_前车TET_s']:+.3f} | {u['全局最近车号']} → {j['全局最近车号']} | {p['对照减基准_全局最小净距_m']:+.3f} |")
    doc+=['']
    if any(q['运行编号']==2 for q in J):
        u=next(i for i,r in enumerate(J) if r['运行编号']==2)
        if not J[u]['绑定帧'] and B[u]['完整超越_s'] is not None and J[u]['持续跟车到终点']:
            assert B[u]['路线']=='中→左' and B[u]['完整超越_s']==16.675 and bj[u]['首次规划动作差_s']==6.
            doc+=['编号 2 的 B 虽然成功完成左侧超越，但在 10.100 s 跨车道线后，10.850 s 原前车 TTC 降至 0.342 s，10.950 s 两车净距仅 0.754 m。11.200 s 开始并行后，最小净距为 0.868 m，16.675 s 完成超越。J 最后 9.600 s 保持跟车，全程没有明显绑定或松弛。两者规划动作在 6.000 s 已不同。启用约束会改变求解器的数值路径，细小状态差异也可能影响后续离散规划。不能把全部路线差异解释为约束绑定直接触发。','']
    if n==6:
        others=[p for p in bj if p['运行编号']!=2]
        doc+=[f"编号 2 是唯一全局净距增加的配对。作为敏感性检查，去掉该组，另外五组的全局最小净距均值差为 {avg(others,'对照减基准_全局最小净距_m'):+.3f} m。六组的首次执行差之前，J 的最小约束残差均为 +0.050。70689 的首次执行差与首次明显松弛同在 5.800 s，其余四个出现绑定的种子均先记录执行差、后出现明显松弛。",'']
    doc+=['## 持续跟车与并行超越','',
        '要求原前车已匀速 2 m/s，自车中心在中道且投影纵距为正，处于常规 MPC 或限速、求解成功，按道路方向的速度差绝对值 ≤ 0.25 m/s 连续至少 2 s。下表仅列持续到终点的区间。','',
        '| 编号 | 方案 | 起点 s | 跨度 s | 平均速度 km/h | 速度差 RMS m/s | 投影纵距范围 m |',
        '|---|---|---:|---:|---:|---:|---:|']
    for s in ss:
        doc.append(f"| {s['运行编号']} | {s['方案']} | {s['起点_s']:.3f} | {s['跨度_s']:.3f} | {s['平均道路纵速_kmh']:.3f} | {s['速差RMS_mps']:.4f} | {s['最小纵距_m']:.3f}–{s['最大纵距_m']:.3f} |")
    doc+=['','原前车为 1 号车。完整超越以自车车尾越过原前车车头且保持到终点为准。并行时车体净距不能当作同道跟车间距。','',
        '| 编号 | 方案 | 出中道 s | 开始并行 s | 完整超越 s | 并行最小净距 m | 全局最近车号 |',
        '|---|---|---:|---:|---:|---:|---:|']
    for r in rows:
        if r['完整超越_s'] is not None:
            doc.append(f"| {r['运行编号']} | {r['方案']} | {r['出中道_s']:.3f} | {r['并行开始_s']:.3f} | {r['完整超越_s']:.3f} | {r['并行最小净距_m']:.3f} | {r['全局最近车号']} |")
    doc+=['','## 故障时序及复算','',
        'B 的所有故障都发生在监督跟车求解帧，且均已重试。','',
        '核对 [diagnostics.inc](diagnostics.inc) 的每次 FAIR_QP 调用。F、B 的 CBF 下界数均为 0，J 为 50，其他保护约束侧数均为 600。历史第三章仅有 RP_QP，缺失的内部状态留空。释放恢复帧的实测初值已经重建，不再按常规路径重试。','',
        '| 编号 | 方案 | 进入故障 s | 恢复后实测初始化 | 已处于监督跟车 | 外层码 / 原生码 / 迭代次数 | 驻车保持 s |',
        '|---|---|---:|---:|---:|---|---:|']
    for r in fault:
        call=next(q for q in attempts if q['运行编号']==r['运行编号'] and q['方案']==r['方案'] and q['时刻_s']==r['故障停车_s'])
        if r['方案']=='B':assert call['监督跟车']==1 and '→' in r['故障帧调用']
        doc.append(f"| {r['运行编号']} | {r['方案']} | {r['故障停车_s']:.3f} | {fmt(call['恢复后实测初始化'],0)} | {fmt(call['监督跟车'],0)} | {r['故障帧调用']} | {fmt(r['驻车保持_s'])} |")
    doc+=['',
        '轨迹按 25 ms 检查，预测从 3 s 开始每 50 ms 比较 25 个未来点，任一坐标差大于 10⁻⁷ m 记为不同。原前车在前方的筛选、TTC、并行及车体净距沿用 [geometry_audit.py](../p2_matrix_1216/geometry_audit.py)。配对差均为对照减基准。空白及破折号代表不适用或未发生。','',
        '执行 `python -B br_follow.py` 生成完整结果，加 `--check` 只读比对。`--partial` 仅取 F、B、J 都已核验的配对，单独保存阶段产物。','',
        ' · '.join(f'[{name}]({prefix}{name}.csv)' for name in TABLES),'']
    return '\n'.join(doc)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--partial',action='store_true')
    parser.add_argument('--check',action='store_true')
    args=parser.parse_args()
    if not __debug__:raise RuntimeError('Use python -B with assertions enabled')
    data=collect(args.partial)
    prefix='BR02阶段' if args.partial else 'BR02'
    doc=report(data,prefix)
    def publish(name,body):
        dest=D/(prefix+name)
        if args.check: assert dest.read_bytes()==body,dest
        else: dest.write_bytes(body)
    for name,rows in zip(TABLES,data):
        if not rows:rows=[{'说明':'本批未出现对应记录'}]
        buffer=io.StringIO(newline='')
        writer=csv.DictWriter(buffer,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        for row in rows:
            writer.writerow({k:format(float(x),'.12g') if isinstance(x,(float,np.floating)) else x for k,x in row.items()})
        publish(name+'.csv',buffer.getvalue().encode('utf-8-sig'))
    publish('监督跟车复核.md',doc.encode('utf-8'))
    print(prefix,'checked' if args.check else 'written',dict(zip(TABLES,map(len,data))))

if __name__=='__main__':
    main()
