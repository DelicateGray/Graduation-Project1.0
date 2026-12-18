# -*- coding: utf-8 -*-
"""Four-source BR-02 comparison from archived trajectories. Run python -B brake.py [--check]."""
import csv
import hashlib
import io
import json
from pathlib import Path
import sys
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np

HERE = Path(__file__).resolve().parent
P2 = HERE.parent / 'p2_matrix_1216'
SIX = HERE.parent / 'mgs_hd_causal_v1_s42'
FULL = HERE.parent / 'mgs_project_s42'
ROOTS = (P2,SIX,FULL,HERE)
LABELS = ('冻结P2', '六维MGS', '全时段修正', '自适应修正')
SOURCES = ('常规MPC', '跟车限速', '前车应急制动', '规划应急制动', '故障停车', '制动释放')
sys.dont_write_bytecode = True
sys.path.insert(0, str(P2))
import geometry_audit as geo


def load(path):
    return json.loads(path.read_text('utf-8-sig'))


def output(name, content, bom=False):
    path = HERE/('BR02'+name)
    if isinstance(content, list):
        f = io.StringIO(newline='')
        w = csv.DictWriter(f, list(content[0]), lineterminator='\n')
        w.writeheader()
        for row in content:
            w.writerow({k: round(float(v), 6) if isinstance(v, (float, np.floating)) else v
                        for k,v in row.items()})
        content = f.getvalue()
    data = content.encode('utf-8-sig' if bom else 'utf-8')
    if '--check' in sys.argv:
        assert path.read_bytes()==data, path
    else:
        path.write_bytes(data)


def intervals(mask):
    jumps = np.diff(np.r_[0,mask.astype(int),0])
    return list(zip(np.flatnonzero(jumps==1),np.flatnonzero(jumps==-1)-1))


def following(key,tr,ego,car,gap,closing,road,ax,ke,segments,changed):
    t = tr['t']
    code = tr['control_source']
    valid = (t>=t[ke]) & (abs(ego.y)<1.75) & (road>0) & (code<=1) & (tr['solver_status']==0)
    assert np.all(car.y==0) and np.all(tr['a1_vx'][ke:]==2)
    result = {'终点投影纵距_m':road[-1],'终点车体净距_m':gap[-1],'终点道路纵速差_mps':closing[-1],
              '终点自车y_m':ego.y[-1],'最高横偏绝对值_m':abs(ego.y).max(),
              '首次跨出中车道_s':geo.first(t,abs(ego.y)>=1.75),
              '前车降至7.2时投影纵距_m':road[ke],
              '8秒投影纵距_m':road[320],'10秒投影纵距_m':road[400],
              '15秒投影纵距_m':road[600],'最后5秒最大绝对速差_mps':abs(closing[600:]).max(),
              '最后5秒投影纵距极差_m':np.ptp(road[600:]),'最后5秒常规同道在后帧数':valid[600:].sum()}
    for tol in (.1,.25,.5):
        spans = intervals(valid & (abs(closing)<=tol))
        span = max(spans,key=lambda ab:ab[1]-ab[0],default=None)
        dt = (span[1]-span[0])/40 if span else 0.
        result['最长连续匹配%.2fmps_s'%tol] = dt
        if tol==.25:
            result['最长匹配开始_s'] = t[span[0]] if span else None
            result['最长匹配结束_s'] = t[span[1]] if span else None
            result['最长匹配纵距极差_m'] = np.ptp(road[span[0]:span[1]+1]) if span else None
            result['最长匹配末帧仍在终点'] = int(span is not None and span[1]==len(t)-1)
            result['连续匹配至少2秒'] = int(dt>=2)
            if dt>=2:
                changed.setdefault(span[0],[]).append('最长持续匹配起点')
                changed.setdefault(span[1],[]).append('最长持续匹配终点')
        for left,right in spans:
            s = slice(left,right+1)
            segments.append({**key,'道路纵速差绝对值上限_mps':tol,'起始_s':t[left],'末帧_s':t[right],
                '跨度_s':(right-left)/40,'本阈值首次最长':int((left,right)==span),'持续到终点':int(right==len(t)-1),
                '起始投影纵距_m':road[left],'末帧投影纵距_m':road[right],
                '最小投影纵距_m':road[s].min(),'最大投影纵距_m':road[s].max(),
                '平均投影纵距_m':road[s].mean(),'距离参考3.6的均差_m':road[s].mean()-3.6,
                '最小净距_m':gap[s].min(),'最大净距_m':gap[s].max(),
                '最小自车道路纵速_kmh':3.6*(closing[s].min()+2),'最大自车道路纵速_kmh':3.6*(closing[s].max()+2),
                '平均自车道路纵速_kmh':3.6*(closing[s].mean()+2),'纵速差均方根_mps':np.sqrt(np.mean(closing[s]**2)),
                '自车纵向加速度均方根_mps2':np.sqrt(np.mean(ax[s]**2)),'末帧自车y_m':ego.y[right],
                '跟车限速帧比例':np.mean(code[s]==1)})
    return result


def inspect(root, label, run, details, predictions, segments, qp, changes=None):
    d = root/'runs'/'BR-02'/str(run)/'joint_k2'
    stamp = load(d/'verified.json')
    for file,expected in stamp.get('hashes',stamp.get('files')).items():
        assert hashlib.sha256((d/file).read_bytes()).hexdigest()==expected,(d,file)
    cfg = load(d/'scenario.json')
    assert stamp['seed']==cfg['seed'] and cfg['scheduled_oracle']==(root==P2)
    assert cfg['safety_stage']==3 and cfg['qp_require_native_success']
    g,_,_,_,events,br = geo.inspect(d,'BR-02',run,'joint_k2')
    tr = geo.read_trace(d)
    with (d/'metrics_ch5kernel_carsim.csv').open(encoding='utf-8-sig') as f:
        metrics, = csv.DictReader(f)
    n,bad = int(metrics['solver_attempts']),int(metrics['solver_nonzero'])
    assert stamp['success']==g['success']==int(not (g['collision'] or g['offroad'] or g['fault_stop_frames'] or int(metrics['stopped_early']))
                                             and n>0 and bad/n<.05)
    t,v,vl = tr['t'],tr['ego_vx'],tr['a1_vx']
    assert len(t)==801 and np.allclose(t,np.arange(801)*.025)
    assert cfg['follow_headway_s']==.8 and cfg['follow_low_speed_mps']==4
    code = tr['control_source'].astype(int)
    status = tr['solver_status'].astype(int)
    calls = [ln.split() for ln in (d/'run.log').read_text(errors='replace').splitlines() if ln.startswith('[RP_QP] ')]
    if calls:
        assert sum(int(c[2])==1 for c in calls)==n
        assert len(calls)==n+sum(int(c[2])==2 for c in calls)
    assert (status!=-100).sum()==n and ((status!=-100)&(status!=0)).sum()==bad
    lead = cfg['actors'][0]
    (trigger, vt, decel), = lead['speed_events']
    assert (lead['slot'],vt,decel)==(1,2,5)
    # ScenarioEngine::integrate_dyn advances time before the 5 ms speed update.
    tick = int(np.ceil(trigger/.005))
    count = np.maximum(0,np.arange(len(t))*5-tick+1)
    expected = np.maximum(vt,lead['v0']-.005*decel*count)
    assert np.max(np.abs(vl-expected))<.000051
    k0 = np.flatnonzero(vl<vl[0])[0]
    ke = np.flatnonzero(vl==vt)[0]
    assert np.all(vl[ke:]==vt)
    ego = geo.Vehicle(tr,'ego_',*geo.EGO)
    car = geo.Vehicle(tr,'a1_',lead['length'],lead['width'])
    gap = ego.gap(car)
    road = car.x-ego.x-ego.ext_x-car.ext_x
    dx,dy = car.x-ego.x, car.y-ego.y
    ahead = (dx>0)&(abs(dy)<ego.hy+car.hy+.3)
    dist = dx-ego.hx-car.hx
    speed = v*ego.c-tr['ego_vy']*ego.s
    closing = speed-vl*car.c
    ttc = np.divide(np.maximum(0,dist),closing,out=np.full(len(t),np.inf),where=ahead&(closing>.01))
    thw = np.where(ahead&(dist>0),dist/np.maximum(speed,.1),np.inf)
    assert abs(ttc.min()-br['lead_front_ttc_s'])<1.e-8
    assert abs(ttc.min()-g['min_ttc_s'])<.0002 and abs(thw.min()-float(metrics['min_thw_s']))<.0002
    during = (t>=t[k0])&(t<=t[ke])
    danger = int(ttc.argmin())
    ag = np.flatnonzero(ahead)
    gmin = int(ag[gap[ag].argmin()])
    axraw = np.gradient(v,t)-tr['ego_vy']*tr['ego_r']
    ax = np.convolve(axraw,np.ones(3),'same')/np.convolve(np.ones(len(v)),np.ones(3),'same')
    strong = int(np.flatnonzero((t>=t[k0])&(ax<=-3))[0])
    stop = geo.first(t, np.abs(v*3.6)<1)
    fault = geo.first(t,code==4)
    err_frames = np.flatnonzero((status!=-100)&(status!=0))
    retry = ''
    if bad:
        k = int(err_frames[0])
        assert t[k]==fault and status[k]==4
        assert (code[k:]==4).all()
        failed = [c for c in calls if abs(float(c[1])-t[k])<1e-7]
        retry = ' → '.join('/'.join(c[3:6]) for c in failed)
    key = {'序号':run,'种子':cfg['seed'],'来源':label}
    point = {}
    plans = {}
    if root in (FULL,HERE):
        assert stamp['intervention']==('project' if root==FULL else 'adaptive')
        raw = np.load(d/'neural_xy.npy',allow_pickle=False)
        accel = np.load(d/'accel.npy',allow_pickle=False)
        with np.load(d/'raw5s.npz',allow_pickle=False) as h:
            projected = h['xy']
            mode = np.load(d/'mode.npy',allow_pickle=False) if root==HERE else (h['code']==1).astype(int)
        assert projected.shape==raw.shape==(401,5,25,2) and accel.shape==(401,5,25)
    with (d/(cfg['case']+'.jsonl')).open(encoding='utf-8-sig') as f:
        for line in f:
            view = json.loads(line)
            k = round(view['t']*40)
            plans[k] = np.asarray(view['plan'],dtype=float)
            if k<100 or k+50>=len(t):
                continue
            a = view['agents'][0]
            assert abs(a['pose'][0]-car.x[k])<.00006 and len(a['pred'])==51
            pred = np.array(a['pred'])
            ex = pred[50,0]-car.x[k+50]
            point[k] = ex
            ix = k//2
            model_data = root in (FULL,HERE) and k>=120
            corrected = model_data and mode[ix,0]>0
            uncorrected = (.75*raw[ix,0,5,0]+.25*raw[ix,0,6,0]-car.x[k+50]) if model_data else None
            if model_data:
                assert np.max(abs(pred[8::8]-projected[ix,0,:6]))<1e-5
                assert abs(pred[50,0]-(.75*projected[ix,0,5,0]+.25*projected[ix,0,6,0]))<1e-5
            predictions.append({**key,'起报_s':t[k],'前车速度_mps':vl[k],'自车速度_kmh':3.6*v[k],
                '前车净距_m':gap[k],'前车预测模式':'预定脚本' if root==P2 else '冷启动匀速' if k<120
                    else '六维网络' if not corrected else '六维网络加运动学约束修正',
                '本次前车修正模式码':int(mode[ix,0]) if model_data else None,
                '前车0.2秒纵向误差_m':pred[8,0]-car.x[k+8],
                '前车1.25秒预测x_m':pred[50,0],'前车1.25秒真值x_m':car.x[k+50],
                '前车1.25秒纵向误差_m':ex,'前车1.25秒横向误差_m':pred[50,1]-car.y[k+50],
                '修正前同输入1.25秒纵向误差_m':uncorrected,
                '修正前同输入0.2秒纵向误差_m':raw[ix,0,0,0]-car.x[k+8] if model_data else None,
                '前车首段拟合加速度_mps2':accel[ix,0,0] if corrected else None,
                '当前规划末点y_m':view['plan'][-1][1],'规划状态':int(tr['plan_status'][k]),'控制来源':SOURCES[code[k]]})
    early = [point[k] for k in range(120,177,4)]
    if root==P2:
        assert max(map(abs,point.values()))<.00006
    changed = {0:['起点'],k0:['前车首次可见降速'],ke:['前车降至目标速度'],strong:['自车首次达到−3 m/s²'],
               120:['3秒复核'],320:['8秒复核'],400:['10秒复核'],600:['15秒复核'],800:['终点']}
    def note(k,what):
        changed.setdefault(int(k),[]).append(what)
    if changes:
        for k,what in changes:
            note(k,what)
    if root in (HERE,FULL):
        for i in range(3):
            idx = onset(mode[:,i]>0)
            if idx is not None:
                note(2*idx,f'{i+1}号车首次修正')
    follow = following(key,tr,ego,car,gap,closing,road,ax,ke,segments,changed)
    for event in events:
        note(round(event['start_s']*40),'进入'+SOURCES[event['source']])
    for name,stamp_time in [('首次车道变化',geo.first(t,abs(ego.y)>=1.75)),('首次并行',br['lead_parallel_start_s']),
                            ('完成超越',br['lead_pass_complete_s']),('速度首次低于1 km/h',stop),
                            ('首次驻车保持',geo.first(t,tr['parking_hold']>0)),('全局最小净距',g['closest_s'])]:
        if stamp_time is not None:
            note(round(stamp_time*40),name)
    for k,what in [(danger,'前车最小TTC'),(thw.argmin(),'前车最小THW'),(gmin,'前方阶段最小净距'),
                   (gap.argmin(),'前车全程最小净距'),(ax.argmin(),'峰值减速度'),(abs(v).argmin(),'最低速度')]:
        note(k,what)
    for k,tags in sorted(changed.items()):
        details.append({**key,'时刻_s':t[k],'事件':'、'.join(tags),'自车纵速_kmh':3.6*v[k],'前车纵速_kmh':3.6*vl[k],
            '自车纵向加速度_mps2':ax[k],'自车y_m':ego.y[k],'前车中心纵差_m':dx[k],'前车净距_m':gap[k],
            '投影纵距_m':road[k],'道路纵速差_mps':closing[k],'当前规划末点y_m':plans[k][-1,1] if k in plans else None,
            '前车在前方范围':int(ahead[k]),'前车TTC_s':ttc[k] if np.isfinite(ttc[k]) else None,
            '前车THW_s':thw[k] if np.isfinite(thw[k]) else None,'规划状态':int(tr['plan_status'][k]),
            '控制来源':SOURCES[code[k]],'求解状态':status[k],'前车1.25秒纵向误差_m':point.get(k)})
    def duration(mask):
        return round(np.diff(t)[mask[:-1]].sum(),3)
    rec = {**key,'成功':g['success'],'碰撞':g['collision_obb'],'越界':g['offroad'],'提前终止':int(metrics['stopped_early']),
        '前车设定触发_s':trigger,'前车5ms首降速_s':tick*.005,'前车25ms首降速_s':t[k0],
        '前车初速_kmh':lead['v0']*3.6,'前车降至7.2kmh_s':t[ke],'自车首次限速_s':geo.first(t,code==1),
        '自车刹车期间首次减速度达3_s':t[strong],'自车前车应急制动首次_s':geo.first(t,code==2),
        '首次前车应急制动距首降速_s':geo.first(t,code==2)-t[k0],'前车应急制动次数':g['lead_brake_episodes'],
        '前车应急制动时长_s':duration(code==2),'规划制动首次_s':geo.first(t,code==3),
        '规划制动时长_s':duration(code==3),'峰值减速度_mps2':-ax.min(),'峰值减速时刻_s':t[ax.argmin()],
        '纵向jerk有效值_mps3':g['jerk_rms'],'1号车制动段最小净距_m':gap[during].min(),
        '1号车制动段最小TTC_s':ttc[during].min(),'1号车制动段最小THW_s':thw[during].min(),
        '1号车前8秒最小净距_m':br['lead_gap_0_8_m'],'1号车前方阶段最小净距_m':gap[gmin],
        '前方阶段最小净距时刻_s':t[gmin],'1号车最小TTC_s':ttc[danger],'最小TTC时刻_s':t[danger],
        '最小TTC时净距_m':gap[danger],'最小TTC时自车纵速_kmh':v[danger]*3.6,
        '1号车TTC低于2秒时长_s':duration(ttc<2),'1号车最小THW_s':thw.min(),'最小THW时刻_s':t[thw.argmin()],
        '1号车全程最小净距_m':gap.min(),'1号车最近时刻_s':t[gap.argmin()],
        '2号车最小净距_m':g['slot2_gap_m'],'3号车最小净距_m':g['slot3_gap_m'],
        '全局最近车号':g['closest_slot'],'全局最小净距_m':g['min_gap_m'],'全局最近时刻_s':g['closest_s'],
        '全局最小TTC_s':g['min_ttc_s'],'全局最小THW_s':float(metrics['min_thw_s']),
        '路线':g['lane_route'],'换道时刻_s':g['lane_times_s'],'开始并行_s':br['lead_parallel_start_s'],
        '完成超越_s':br['lead_pass_complete_s'],'终点前车中心纵差_m':dx[-1],
        '均速_kmh':g['v_mean_kmh'],'8秒纵速_kmh':v[320]*3.6,'终点纵速_kmh':float(metrics['v_end_kmh']),
        '最小纵速绝对值_kmh':np.abs(v).min()*3.6,'行程_m':g['dx_m'],'首次故障停车_s':fault,
        '故障停车时长_s':duration(code==4),'首次纵速绝对值低于1kmh_s':stop,'首次驻车保持_s':geo.first(t,tr['parking_hold']>0),
        '有效求解帧':n,'求解非零帧':bad,'求解非零比例':bad/n,'故障帧各次求解状态与迭代':retry,
        '3至4点4秒前车1.25秒纵向偏差均值_m':float(np.mean(early)),'5点5秒前车1.25秒纵向偏差_m':point[220]}
    rec.update(follow)
    for i in range(3):
        active = mode[:,i]>0 if root in (FULL,HERE) else np.zeros(401,bool)
        rec[f'{i+1}号车修正包数'] = int(active.sum())
        rec[f'{i+1}号车首次修正_s'] = geo.first(t[::2],active)
    if br['lead_pass_complete_s'] is not None:
        assert np.all((dx+ego.ext_x+car.ext_x)[t>=br['lead_pass_complete_s']]<0)
    later = [(lo,hi) for lo,hi in intervals(code==2) if lo>=ke]
    second = later[0][0] if later else None
    first_bad_qp = next((float(c[1]) for c in calls if int(c[3]) or int(c[4])),None)
    rec.update({'第二次应急起点_s':t[second] if second else None,
                '原生首次异常_s':first_bad_qp,'故障帧车体纵速_kmh':None,
                '故障帧前车净距_m':None,'故障帧规划状态':None,'故障前含应急最长速度匹配跨度_s':None,
                '应急后恢复求解_s':None,'恢复成功帧数至故障或终点':None})
    if later:
        end = round(fault*40) if fault else len(t)
        restart = int(np.flatnonzero((status!=-100) & (t>=t[second]))[0])
        rec['应急后恢复求解_s'] = t[restart]
        rec['恢复成功帧数至故障或终点'] = np.sum(status[restart:end]==0)
        if fault:
            assert status[end]==4 and np.all(status[end+1:]==-100)
            assert (tr['control_fault'][end:]==4).all() and (tr['control_fault'][:end]==0).all()
            if root==FULL:
                assert first_bad_qp==t[end] and ttc.argmin()==second and gap.argmin()<end and closing[end]<0
                assert tr['plan_status'][end]==0
            rec['故障帧车体纵速_kmh'] = v[end]*3.6
            rec['故障帧前车净距_m'] = gap[end]
            rec['故障帧规划状态'] = int(tr['plan_status'][end])
            rec['故障前含应急最长速度匹配跨度_s'] = max(((hi-lo)/40 for lo,hi in
                intervals(abs(closing[second:end])<=.25)),default=0.)
    if root!=P2:
        with (d/'mgs_steps.csv').open(encoding='utf-8-sig') as f:
            steps = list(csv.DictReader(f))
        assert len(steps)==len(t) and all(int(a['seq'])==j//2 and abs(float(a['snapshot_t'])-j//2/20)<1.e-7
                                          for j,a in enumerate(steps))
    if calls:
        times = {}
        for call in calls:
            p = round(float(call[1])*40)
            times.setdefault(p,[]).append(call)
        assert sorted(times)==list(np.flatnonzero(status!=-100))
        for p,series in sorted(times.items()):
            assert [int(c[2]) for c in series]==list(range(1,len(series)+1))
            assert (status[p]==0)==(int(series[-1][3])==int(series[-1][4])==0)
            if len(series)==1 and status[p]==0 and (p==0 or status[p-1]!=-100) and not (run==2 and 10.4<=t[p]<=10.75):
                continue
            for call in series:
                qp.append({**key,'时刻_s':t[p],'上帧控制来源':SOURCES[code[p-1]] if p else None,
                     '规划状态':int(tr['plan_status'][p]),'本帧控制来源':SOURCES[code[p]],
                     '调用序号':int(call[2]),'外层返回':int(call[3]),'原生QP返回':int(call[4]),'迭代':int(call[5]),
                     '求解前自车纵速_mps':float(call[6]),'初值最小纵速_mps':float(call[7]),
                     '前车净距_m':gap[p],'道路纵速差_mps':closing[p],'帧最终求解状态':status[p],
                     '帧故障码':int(tr['control_fault'][p]),'当前起报_s':p//2/20 if root!=P2 else None,
                     '当前前车修正模式':int(mode[p//2,0]) if root in (FULL,HERE) else None,
                     'RP调用_ms':float(steps[p]['rp_step_ms']) if root!=P2 else None,
                     '整步耗时_ms':float(steps[p]['e2e_ms']) if root!=P2 else None})
    rec.update({'原生QP尝试次数':len(calls) or None,'原生QP非零次数':sum(int(c[4])!=0 for c in calls) if calls else None,
                '二次重试帧':len(calls)-n if calls else None,'3至4点4秒前车1.25秒纵向平均绝对误差_m':np.mean(abs(np.asarray(early))),
                '5点7至10秒前车1.25秒纵向平均绝对误差_m':np.mean([abs(point[k]) for k in range(228,401,4)])})
    return rec,g['actor_history_sha256'],tr,cfg,plans



def onset(mask):
    a = np.flatnonzero(mask)
    return int(a[0]) if len(a) else None


def replay_selection(state,raw):
    """Independent BR-02 reconstruction of routing, including the hysteresis threshold."""
    # Raw network times run from 3.00 through 20.00 s. Observation windows include the issue frame.
    hist = np.array([state[k-12:k+1,1:4] for k in range(60,401)])
    assert hist[:,:, :,0].all() and np.all(hist[:,:,:,4]==0.)
    z = raw[60:,:3]
    x,y,v = (hist[:,-1,:,k] for k in (1,2,3))
    future = z[:,:,:15,0]
    velocities = np.diff(np.concatenate([x[:,:,None],future],axis=2),axis=2)/.2
    mid = .2*(np.arange(15)+.5)
    lower = np.maximum(0,v[:,:,None]-5.*mid)-velocities
    upper = velocities-v[:,:,None]-3.*mid
    excess = np.maximum(0,np.maximum(lower,upper).max(-1))
    reverse = velocities.min(-1)<-.05
    first = .2*abs(velocities[:,:,0]-v)
    score = np.maximum(reverse,np.maximum(first/.35,excess/np.maximum(2.,v*.25)))
    peak = abs(hist[:,-9:,:,4]).max(1)
    shift = abs(z[:,:,:10,1]-y[:,:,None]).max(2)
    motion = (peak>=.2)|((peak>=.05)&(shift>=.5))
    span = np.ptp(hist[:,:,:,3],axis=1)
    accel = (v-hist[:,-5,:,3])/.2
    steady = (v<=4.) & (span<=.2) & (abs(accel)<=.5)
    family = np.where(motion,1,np.where(steady,2,0))
    expect = np.zeros_like(family)
    threshold = np.zeros_like(score)
    previous = np.zeros(3,int)
    for j in range(len(score)):
        threshold[j] = np.where((previous==family[j])&(family[j]!=0),.5,1.)
        expect[j] = np.where(score[j]>=threshold[j],family[j],0)
        previous = expect[j]
    return expect,np.stack([score,reverse,first,excess,peak,shift,span,accel,motion,steady],axis=-1),threshold


def packets(root,rel,key,mode_rows,windows):
    d = root/rel
    idx = ROOTS.index(root)
    name = LABELS[idx]
    info = load(d/'verified.json')
    with np.load(d/'raw5s.npz',allow_pickle=False) as h:
        state,xy,code,ids,t = (h[k] for k in ('state','xy','code','ids','times'))
        assert np.allclose(h['future_s'],.2*np.arange(1,26)) and np.allclose(t,np.arange(401)/20)
    valid = code==1
    assert valid[60:,:3].all() and valid.sum()==1023 and not valid[:60].any()
    assert np.isnan(xy[~valid]).all() and np.isfinite(xy[valid]).all()
    if root==SIX:
        return state,xy,xy,valid,ids
    assert {'neural_xy.npy','raw5s.npz','accel.npy'}<=set(info['files'])
    def verify(file,field):
        assert hashlib.sha256((root/file).read_bytes()).hexdigest()==info[field]
    verify('projection.py','projection')
    raw = np.load(d/'neural_xy.npy',allow_pickle=False)
    accel = np.load(d/'accel.npy',allow_pickle=False)
    if root==HERE:
        verify('run_adaptive.py','adapter')
        verify('policy.py','policy')
        assert 'mode.npy' in info['files']
        mode = np.load(d/'mode.npy',allow_pickle=False)
        sig = np.load(d/'signals.npy',allow_pickle=False)
        expected,signals,threshold = replay_selection(state,raw)
        assert np.array_equal(mode[60:,:3],expected) and np.isin(mode,[0,2]).all()
        assert np.max(abs(signals-sig[60:,:3,:-1]))<1e-7
        assert np.isfinite(sig[valid]).all() and np.isnan(sig[~valid]).all()
        assert list(np.bincount(mode[valid],minlength=3))==info['modes']
    else:
        verify('run_project.py','adapter')
        mode = valid.astype(int)
    assert mode.shape==valid.shape and np.isfinite(mode).all() and (mode>=0).all() and (mode==np.floor(mode)).all()
    applied = mode>0
    assert not (applied&~valid).any()
    assert 25*int(applied.sum())==info['replaced_knots']
    assert np.isfinite(accel[applied]).all() and np.isnan(accel[~applied]).all()
    assert np.isfinite(raw[valid]).all() and np.isnan(raw[~valid]).all()
    assert np.array_equal(raw[valid,:,1],xy[valid,:,1])
    assert np.array_equal(raw[valid&~applied],xy[valid&~applied])
    vel = state[:,1:,3,None]+.2*np.cumsum(accel,axis=2)
    pos = state[:,1:,1,None]+np.cumsum(.2*(vel-.1*accel),axis=2)
    if applied.any():
        assert accel[applied].min()>=-5.-1e-7 and accel[applied].max()<=3.+1e-7
        assert vel[applied].min()>=-1.e-7
        assert np.max(abs(xy[applied,:,0]-pos[applied]))<1e-7
    if root==HERE:
        assert np.all((sig[valid,-1]>0)&(sig[valid,-1]<=1))
        assert np.all(sig[valid&~applied,-1]==1)
        drift = abs(vel[applied]-state[:,1:,3][applied,None]).max(-1)
        limits = np.maximum(.25,state[:,1:,3][applied]*.1)
        assert np.all(drift<=limits+1.e-7)
        assert np.all(abs(drift[sig[applied,-1]<1]-limits[sig[applied,-1]<1])<1e-7)
    assert root!=FULL or abs(vel[110,0,2:]).max()<1e-7
    # Each row is a contiguous set of 50 ms forecast issue times with identical mode.
    for i in range(3):
        times = [60]+list(np.flatnonzero(np.diff(mode[60:,i])!=0)+61)+[401]
        assert sum(b-a for a,b in zip(times,times[1:]))==341
        for start,stop in zip(times,times[1:]):
            s = slice(start,stop)
            z = raw[s,i,:,0]
            current = state[s,i+1,1]
            before = np.diff(np.column_stack((current,z)),axis=1)
            after = np.diff(np.column_stack((current,xy[s,i,:,0])),axis=1)
            mode_rows.append({**key,'来源':name,'车号':i+1,'本段模式码':int(mode[start,i]),
                '本段修正':int(applied[start,i]),'起报首帧_s':start/20,'起报末帧_s':(stop-1)/20,
                '包数':stop-start,'起报时道路纵速最小_mps':state[s,i+1,3].min(),
                '起报时道路纵速最大_mps':state[s,i+1,3].max(),
                '原首点倒退包数':(before[:,0]<-1e-7).sum(),'输出首点倒退包数':(after[:,0]<-1e-7).sum(),
                '原5秒存在负增量包数':(before.min(1)<-1e-7).sum(),
                '输出5秒存在负增量包数':(after.min(1)<-1e-7).sum(),
                '修正最大绝对纵向位移_m':abs(z-xy[s,i,:,0]).max()})
    for j in range(60,301):
        origin = state[j,1,1]
        selected = bool(applied[j,0])
        row = {**key,'来源':name,'起报_s':j/20,'前车实测纵速_mps':state[j,1,3],
            '自适应低速稳定条件':int(sig[j,0,9]) if root==HERE else None,
            '自适应历史速度极差_mps':sig[j,0,6] if root==HERE else None,
            '自适应近0.2秒加速度_mps2':sig[j,0,7] if root==HERE else None,
            '自适应异常分值':sig[j,0,0] if root==HERE else None,
            '自适应当帧阈值':threshold[j-60,0] if root==HERE else None,
            '自适应加速度保留比例':sig[j,0,10] if root==HERE else None,
            '前车模式码':int(mode[j,0]),'本帧前车修正':int(selected),
            '首段拟合加速度_mps2':accel[j,0,0] if selected else None,
            '拟合0.6秒末速度_mps':vel[j,0,2] if selected else None,
            '拟合首段加速度到上限':int(accel[j,0,0]>=3.-1e-7) if selected else None}
        for horizon in (.2,.4,.6,1.25,3.,5.):
            now = state[j+round(horizon*20),1,1]-origin
            k = f'{horizon:g}秒'
            row[k+'纵向实测位移_m'] = now
            for label,values in [('同输入原网络',raw),('实际输出',xy)]:
                pred = np.interp(horizon,.2*np.arange(1,26),values[j,0,:,0])-origin
                row[k+label+'纵向位移_m'] = pred
                row[k+label+'纵向误差_m'] = pred-now
        windows.append(row)
    return state,xy,raw,valid,ids


def compare(tables,cases,left,right,key):
    a,xy,original,valid,ids = tables[left]
    b,z,raw,other,who = tables[right]
    old,new = cases[left][2],cases[right][2]
    L,R = cases[left][4],cases[right][4]
    assert np.array_equal(valid,other) and np.array_equal(a[:,1:],b[:,1:])
    ts = lambda j: None if j is None else j/20
    seconds = lambda k: None if k is None else k/40
    inp = onset((a!=b).any((1,2)))
    neural = onset((abs(original-raw)>1e-9).any((1,2,3)))
    corrected = onset((abs(z-xy)>1e-7).any((1,2,3)))
    kept = slice(None,inp)
    assert np.array_equal(original[kept][valid[kept]],raw[kept][valid[kept]])
    assert np.array_equal(ids[kept],who[kept])
    def when(name,limit=0):
        return onset(np.abs(old[name]-new[name])>limit)
    def some(*values):
        return min((v for v in values if v is not None),default=None)
    torque = some(*(when('T_'+w) for w in ('fl','fr','rl','rr')))
    actuator = some(torque,when('delta_rad'))
    control = when('control_source')
    vx = when('ego_vx')
    assert L.keys()==R.keys()
    diff = next((k for k in sorted(L) if L[k].shape!=R[k].shape or abs(L[k]-R[k]).max()>1.e-4),None)
    lane = next((k for k in sorted(L) if abs(L[k][-1,1]-R[k][-1,1])>.1),None)
    row = {**key,'基准':LABELS[left],'对照':LABELS[right],
           '初次任一周车发出预测差_s':ts(corrected),
           '初次1号车发出预测差_s':ts(onset((abs(z[:,0]-xy[:,0])>1e-7).any((1,2)))),
           '初次2号车发出预测差_s':ts(onset((abs(z[:,1]-xy[:,1])>1e-7).any((1,2)))),
           '初次3号车发出预测差_s':ts(onset((abs(z[:,2]-xy[:,2])>1e-7).any((1,2)))),
           '首个观测输入差_s':ts(inp),'首个未修正网络预测差_s':ts(neural),
           '首个规划轨迹差0.1mm_s':seconds(diff),'首个规划末点横差过0.1m_s':seconds(lane),
           '首个规划动作差_s':seconds(when('plan_a0')),'首个规划状态差_s':seconds(when('plan_status')),
           '首个控制来源差_s':seconds(control),'首个执行差_s':seconds(actuator),'首个转角差_s':seconds(when('delta_rad')),
           '首个扭矩差_s':seconds(torque),'首个自车纵速差_s':seconds(vx),
           '首个自车横位差_s':seconds(when('ego_y')),'首个自车纵速差过0.1mps_s':seconds(when('ego_vx',.1)),
           '自车运动逐帧一致':int(geo.history_hashes(old)[0]==geo.history_hashes(new)[0]),
           '控制来源差帧数':int((old['control_source']!=new['control_source']).sum()),
           '控制器最终求解状态差帧数':int((old['solver_status']!=new['solver_status']).sum()),
           '全时段最大自车纵速差_mps':abs(old['ego_vx']-new['ego_vx']).max(),
           '全时段最大自车横位差_m':abs(old['ego_y']-new['ego_y']).max()}
    row['首次规划差异帧纵向最大差_m'] = (abs(L[diff][:,0]-R[diff][:,0]).max()
                                  if diff is not None and L[diff].shape==R[diff].shape else None)
    for name,k in [('执行',actuator),('规划末点横差',lane)]:
        j = k//2 if k is not None else None
        for label,trace,pred,plan in [('基准',old,xy,L),('对照',new,z,R)]:
            prefix = name+'分叉'+label
            row[prefix+'规划状态'] = int(trace['plan_status'][k]) if k is not None else None
            row[prefix+'控制来源'] = SOURCES[int(trace['control_source'][k])] if k is not None else None
            row[prefix+'左前轮扭矩_Nm'] = trace['T_fl'][k] if k is not None else None
            row[prefix+'规划末点y_m'] = plan[k][-1,1] if k in plan else None
            row[prefix+'最新起报_s'] = ts(j)
            row[prefix+'前车1.25秒预测误差_m'] = (.75*pred[j,0,5,0]+.25*pred[j,0,6,0]-a[j+25,1,1]
                                             if j is not None and j+25<len(a) else None)
    return row


def collect():
    rows,moments,forecasts,segments,forks,qp,windows,modes = [],[],[],[],[],[],[],[]
    for i in (1,2,3):
        rel = Path('runs/BR-02')/str(i)/'joint_k2'
        cases = [inspect(root,label,i,moments,forecasts,segments,qp)
                 for root,label in zip(ROOTS,LABELS)]
        assert len({z[1] for z in cases})==len({z[0]['种子'] for z in cases})==1
        assert cases[1][3]==cases[2][3]==cases[3][3]==dict(cases[0][3],scheduled_oracle=False,
                prediction_mode=0,input_profile='mgs_pipe_v1',oracle_fill=False)
        key = {'序号':i,'种子':cases[0][0]['种子']}
        marks = [load(root/rel/'verified.json') for root in ROOTS[1:]]
        for k in ('seed','checkpoint','service','runner'):
            assert len({mark[k] for mark in marks})==1
        assert marks[1]['projection']==marks[2]['projection']
        tables = {k:packets(ROOTS[k],rel,key,modes,windows) for k in (1,2,3)}
        for k,l in ((1,2),(1,3),(2,3)):
            forks.append(compare(tables,cases,k,l,key))
        rows.extend(case[0] for case in cases)
    return rows,moments,forecasts,segments,forks,qp,windows,modes,summarize_forecast(windows)


def summarize_forecast(windows):
    groups = []
    for a,b in [(3.,5.65),(5.7,6.25),(6.30,8.65),(8.70,9.80),(9.85,10.75)]:
        for label in LABELS[2:]:
            r = [x for x in windows if a<=x['起报_s']<=b and x['来源']==label]
            assert len(r)==3*(round((b-a)*20)+1)
            rec = {'来源':label,'起报首帧_s':a,'起报末帧_s':b,'样本数':len(r),
                   '实际修正包数':sum(x['本帧前车修正'] for x in r)}
            for name in ('同输入原网络','实际输出'):
                for h in (.2,1.25,3.):
                    k = f'{h:g}秒'+name
                    errors = np.array([x[k+'纵向误差_m'] for x in r])
                    rec[k+'纵向MAE_m'] = abs(errors).mean()
                    rec[k+'纵向偏差均值_m'] = errors.mean()
                    if h==.2:
                        rec[k+'倒退包数'] = sum(x[k+'纵向位移_m'] < -1.e-7 for x in r)
            groups.append(rec)
    return groups


def report(rows,moments,forecasts,segments,forks,qp,windows,modes,blocks):
    groups = [[r for r in rows if r['来源']==s] for s in LABELS]
    p,n,u,a = groups
    assert [sum(r['成功'] for r in g) for g in groups]==[3,3,0,2]
    assert [sum(r['完成超越_s'] is not None for r in g) for g in groups]==[3,2,0,2]
    assert [sum(r['连续匹配至少2秒'] for r in g) for g in groups]==[0,1,0,0]
    assert all(r['前车降至7.2kmh_s']==5.7 and not (r['碰撞'] or r['越界'] or r['提前终止']) for r in rows)
    assert all(r['全局最近车号']==2 and r['路线']=='中' and r['开始并行_s'] is None and r['首次故障停车_s'] for r in u)
    adapted = [r for r in forks if (r['基准'],r['对照'])==LABELS[1::2]]
    assert len(adapted)==3 and all(r['初次任一周车发出预测差_s']==6.3 and r['首个执行差_s']==6.5
        and r['首个规划轨迹差0.1mm_s']==6.5 and r['首个自车纵速差_s']==6.525
        and r['首个观测输入差_s']==r['首个未修正网络预测差_s']==6.55 for r in adapted)
    first = [r for r in forks if r['基准']==LABELS[1] and r['对照']==LABELS[2]]
    assert len(first)==3 and all(r['首个执行差_s']==5.5 for r in first)
    assert [r['路线'] for r in a]==['中→左','中','中→左']
    assert [r['1号车修正包数'] for r in a]==[82,65,81]
    assert all(r['2号车修正包数']==r['3号车修正包数']==0 for r in a)
    assert a[1]['首次故障停车_s']==10.75 and a[1]['故障帧规划状态']==0
    assert a[1]['故障帧各次求解状态与迭代']=='0/1/50 → 4/2/46'
    assert [r['迭代'] for r in qp if r['来源']==LABELS[3] and r['时刻_s']>=10.675]==[19,24,34,50,46]
    match, = [r for r in segments if r['道路纵速差绝对值上限_mps']==.25 and r['跨度_s']>=2]
    assert match['来源']==LABELS[1] and match['序号']==2 and match['跟车限速帧比例']==1
    focus = [r for r in windows if r['来源']==LABELS[3] and r['序号']==2 and r['起报_s'] in (9.8,10.65,10.7,10.75)]
    assert [r['前车模式码'] for r in focus]==[0,2,0,0]
    triggered = [r for r in modes if r['来源']==LABELS[3] and r['本段修正']]
    assert all(r['车号']==1 and r['本段模式码']==2 for r in triggered)
    assert sum(x['包数'] for x in triggered)==228
    assert sum(x['包数'] for x in triggered if x['序号']==2 and x['起报首帧_s']>10.75)==7
    assert abs(focus[-1]['1.25秒实际输出纵向误差_m']+.03145)<.000005
    def fmt(x):
        return '—' if x is None else f'{x:.3f}'
    def sequence(g,key):
        return ' / '.join(fmt(r[key]) for r in g)
    txt = [
        '# BR-02 四种预测输入下的急刹、跟车和超越',
        '',
        '**自适应修正三次无碰撞，两次从左侧完整超越，另一次因低速求解失败进入故障停车。** 相比全时段修正，成功从 0/3 恢复到 2/3。相比原六维 MGS，两次超越提前，唯一一次持续跟车却变成了故障停车。冻结 P2 三次均完成左侧超越。',
        '',
        '[逐次指标](BR02逐次指标.csv) · [关键时刻](BR02关键时刻.csv) · [跟车区间](BR02跟车区间.csv) · [求解记录](BR02求解记录.csv) · [首次分叉](BR02首次分叉.csv) · [修正区间](BR02修正区间.csv) · [控制预测](BR02预报对齐.csv) · [同输入修正](BR02同输入修正.csv) · [预测分段](BR02预测分段.csv) · [复算](brake.py)',
        '',
        '## 1 号前车减速后继续行驶',
        '',
        '四种来源同种子的周车轨迹逐帧一致。1 号车从约 60 km/h 以 5 m/s² 减速。三组在 5.700 s 的轨迹帧均已到达 2 m/s（7.2 km/h），随后保持到 20 s。按每 5 ms 先更新时钟和速度再积分位置还原，与 25 ms 轨迹的前车速度最大差小于 0.000051 m/s。',
        '',
        '| 序号 | 种子 | 初速 km/h | 触发设定 s | 首次积分降速 s | 首次记录降速 s |',
        '|---|---|---:|---:|---:|---:|']
    for r in p:
        txt.append(f"| {r['序号']} | {r['种子']} | {r['前车初速_kmh']:.3f} | {r['前车设定触发_s']:.6f} | {r['前车5ms首降速_s']:.3f} | {r['前车25ms首降速_s']:.3f} |")
    txt += [
        '',
        '## 四种来源对照',
        '',
        '冻结 P2 使用预定脚本。其余三种输入共享六维模型和 3 s 匀速冷启动。全时段修正对每个有效网络包做纵向投影，自适应修正逐车选择是否干预。除次数外，各值先逐次计算再等权平均，保留全部失败样本。',
        '',
        '| 指标 | 冻结 P2 | 六维 MGS | 全时段修正 | 自适应修正 |',
        '|---|---:|---:|---:|---:|']
    for label,k in [('成功','成功'),('完整超越','完成超越_s'),('持续匹配至少 2 s','连续匹配至少2秒'),('故障停车','首次故障停车_s')]:
        txt.append('| '+label+' | '+' | '.join(f"{sum(bool(r[k]) for r in g)}/3" for g in groups)+' |')
    for label,k in [('全局最小净距 m','全局最小净距_m'),('前车减速期最小净距 m','1号车制动段最小净距_m'),
            ('前车减速期最小 TTC s','1号车制动段最小TTC_s'),('前车减速期最小 THW s','1号车制动段最小THW_s'),
            ('前 8 s 原前车最小净距 m','1号车前8秒最小净距_m'),('原前车处于前方时最小净距 m','1号车前方阶段最小净距_m'),
            ('全程与原前车最小净距 m','1号车全程最小净距_m'),('原前车最小 TTC s','1号车最小TTC_s'),
            ('原前车最小 THW s','1号车最小THW_s'),('原前车 TTC 低于 2 s 时长 s','1号车TTC低于2秒时长_s'),
            ('首次记录降速至前车应急介入 s','首次前车应急制动距首降速_s'),('前车应急累计 s','前车应急制动时长_s'),
            ('规划应急累计 s','规划制动时长_s'),('峰值减速度 m/s²','峰值减速度_mps2'),('纵向加加速度 RMS m/s³','纵向jerk有效值_mps3'),
            ('8 s 自车纵速 km/h','8秒纵速_kmh'),('均速 km/h','均速_kmh'),('行程 m','行程_m')]:
        txt.append('| '+label+' | '+' | '.join(f"{np.mean([r[k] for r in g]):.3f}" for g in groups)+' |')
    txt += [
        '',
        '第 2 组四种输入中，全时段修正、自适应修正和原六维 MGS 的全局最近对象均为左侧 2 号车，最近净距均为 1.635 m。三者后续分别出现故障停车、故障停车、稳定跟车。全局最小净距本身无法区分这些行为。',
        '',
        '表中 @ 后为发生时间，单位 s。各极小值独立取时。中心纵差为原前车减自车，正值表示原前车在前。',
        '',
        '| 序号 | 来源 | 最近车号 / 全局净距 m @ s | 1 号前方净距 m @ s | 1 号 TTC s @ s | 1 号 THW s @ s | 路线 | 首次并行 / 完整超越 s | 终点中心纵差 m |',
        '|---|---|---:|---:|---:|---:|---|---:|---:|']
    for r in rows:
        label = r['来源']
        txt.append(f"| {r['序号']} | {label} | {r['全局最近车号']} / {r['全局最小净距_m']:.3f} @ {r['全局最近时刻_s']:.3f} "
            f"| {r['1号车前方阶段最小净距_m']:.3f} @ {r['前方阶段最小净距时刻_s']:.3f} "
            f"| {r['1号车最小TTC_s']:.3f} @ {r['最小TTC时刻_s']:.3f} | {r['1号车最小THW_s']:.3f} @ {r['最小THW时刻_s']:.3f} "
            f"| {r['路线']} | {fmt(r['开始并行_s'])} / {fmt(r['完成超越_s'])} | {r['终点前车中心纵差_m']:.3f} |")
    txt += [
        '',
        '## 持续跟车和超越的判别',
        '',
        '前车降至恒速后，取自车中心仍在中车道、沿道路投影在前车后且留有正间距、常规 MPC 或限速控制且求解成功的连续帧。以道路纵速差绝对值不超过 0.25 m/s、首末采样跨度至少 2 s 为事后持续匹配判据。另核对 0.10 和 0.50 m/s，表中以三种门限顺序列出最长跨度。用投影纵距变化检查距离是否稳定。跟车判据仅用于诊断，未改变矩阵成功条件。',
        '',
        '| 序号 | 来源 | 最长跨度 0.10 / 0.25 / 0.50 m/s 下的秒数 | 5.7 s 投影纵距 m | 8 s | 10 s | 15 s | 20 s | 末速绝对值 km/h |',
        '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        if r['完成超越_s']:
            continue
        label = r['来源']
        series = ' / '.join(fmt(r['最长连续匹配%.2fmps_s'%k]) for k in (.1,.25,.5))
        txt.append(f"| {r['序号']} | {label} | {series} | {r['前车降至7.2时投影纵距_m']:.3f} | "
            f"{r['8秒投影纵距_m']:.3f} | {r['10秒投影纵距_m']:.3f} | {r['15秒投影纵距_m']:.3f} | "
            f"{r['终点投影纵距_m']:.3f} | {abs(r['终点纵速_kmh']):.3f} |")
    txt += [
        '',
        '- 冻结 P2 三组在 8.150–8.325 s 跨入左车道，15.275–15.500 s 完整超越。原六维第 1、3 组在 11.225、11.100 s 跨入右车道，18.375、18.250 s 完整超越。自适应第 1、3 组均在 10.775 s 跨入左车道，17.800、17.675 s 完整超越，比原六维各提前 0.575 s，比冻结 P2 晚 2.300、2.225 s。七次完整超越后均保持领先至终点。自适应这两次全局最近距离均在并行阶段出现。',
        '- 原六维第 2 次在 9.500 s 规划末点 y 已到 −3.322 m，但实际最大横偏仅 1.262 m，9.525 s 再次前车应急，随后回到中车道中心附近。10.400–20.000 s 连续 385 帧均为跟车限速、求解成功。'
        f"自车道路纵速 {match['最小自车道路纵速_kmh']:.3f}–{match['最大自车道路纵速_kmh']:.3f} km/h，均值 {match['平均自车道路纵速_kmh']:.3f} km/h，速差 RMS {match['纵速差均方根_mps']:.3f} m/s，纵向加速度 RMS {match['自车纵向加速度均方根_mps2']:.3f} m/s²。"
        f"车体净距 {match['最小净距_m']:.3f}–{match['最大净距_m']:.3f} m，平均投影纵距 {match['平均投影纵距_m']:.3f} m，低于控制器的间距参考 2 + 0.8 × 2 = 3.6 m。可确认持续低速跟车，间距参考仍未完全达到。",
        '- 自适应第 2 组在 9.500 s 的规划末点 y 为 −3.151 m，但实际最大横偏 1.122 m，未过车道边界。与原六维同组相比，二次应急延后 0.275 s，介入时净距由 3.839 m 降至 3.369 m，最小 TTC 从 1.292 s 略增至 1.326 s，最小 THW 从 0.780 s 降至 0.749 s。第二次应急至故障前即使计入应急、释放，速度匹配最长也仅 0.150 s。停车后原前车继续行驶，15–20 s 投影纵距增大约 10 m。',
        '- 全时段修正三组均未跨出中车道，也未进入并行。从第二次应急到故障前，自车与前车纵速差在 0.25 m/s 以内的连续时段均不足 0.2 s，随后故障停车。',
        '',
        '## 自适应修正在何时介入',
        '',
        '每组有 341 个可调用网络的时刻，三辆周车各有 341 个网络包。三组共 3,069 包，只有 1 号车触发模式 2，分别修正 82、65、81 包。合计 228 包，占 1 号车的 22.29%，占所有周车的 7.43%，共改写 5,700 个纵向点。这些统计包括第 2 组故障锁存后的 7 个修正包。所有横向坐标保持不变。',
        '',
        '- 1 号车无横向运动。模式 2 要求速度不超过 4 m/s，近 13 个 50 ms 采样点的速度极差不超过 0.20 m/s，近 0.2 s 加速度绝对值不超过 0.5 m/s²，并满足异常分值门限。分值取前三秒反向运动标记、首段偏差比和速度越界幅度比的最大值，进入门限 1，延续门限 0.5。投影后按比例收缩加速度，使速度漂移限制在当前前车速度 2 m/s 的 ±0.25 m/s 内。',
        '- 6.250 s 三组的速度极差仍为 0.237、0.214、0.244 m/s，均未达稳定条件。6.300 s 速度极差均降至零，异常分值均超过 10，三组从该帧连续修正至 8.650 s。第 1、3 组分别从 9.150、9.200 s 再次修正至 10.800 s。第 2 组出现多次切换，见[逐段记录](BR02修正区间.csv)。',
        '',
        '### 1 号车同一输入下的纵向误差',
        '',
        '每行按该方案实际收到的同一历史，比较修正前网络输出和实际发出值，单位 m，含未启动修正的帧。各行按 50 ms 起报，三组等权。各方案闭环输入会分开，跨方案横比需保留这一条件。5.700–6.250 s 自适应方案保留了 26 次倒退首点。随后连续 144 个修正包消除了该段原有的 23 次首点倒退。',
        '',
        '| 来源 | 起报区间 s | 修正包 / 总包 | +0.2 s MAE 前→后 | +1.25 s MAE 前→后 | +3 s MAE 前→后 | 首点倒退包 前→后 |',
        '|---|---|---:|---:|---:|---:|---:|']
    for r in blocks:
        vals = ' | '.join(f"{r[k+'同输入原网络纵向MAE_m']:.3f} → {r[k+'实际输出纵向MAE_m']:.3f}" for k in ('0.2秒','1.25秒','3秒'))
        txt.append(f"| {r['来源']} | {r['起报首帧_s']:.2f}–{r['起报末帧_s']:.2f} | {r['实际修正包数']} / {r['样本数']} | {vals} "
                   f"| {r['0.2秒同输入原网络倒退包数']} → {r['0.2秒实际输出倒退包数']} |")
    txt += [
        '',
        '## 预测、计划和执行的首次差异',
        '',
        '下表为自适应修正对原六维 MGS，时间单位 s。计划轨迹差异按任一坐标差超过 0.1 mm，执行差异按已存转角与轮端力矩的记录精度判定。控制来源是控制器状态类别，执行量即使不同，类别仍可能相同。',
        '',
        '| 序号 | 首个预测差 | 首个规划轨迹差 | 首个执行差 | 首个实测纵速差 | 首个观测 / 神经预测差 | 首个控制来源差 | 首个纵速差超过 0.1 m/s |',
        '|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in adapted:
        txt.append(f"| {r['序号']} | {r['初次任一周车发出预测差_s']:.3f} | {r['首个规划轨迹差0.1mm_s']:.3f} "
            f"| {r['首个执行差_s']:.3f} | {r['首个自车纵速差_s']:.3f} | {r['首个观测输入差_s']:.3f} / {r['首个未修正网络预测差_s']:.3f} "
            f"| {r['首个控制来源差_s']:.3f} | {r['首个自车纵速差过0.1mps_s']:.3f} |")
    txt += [
        '',
        '全时段修正于 3.000 s 首次改变预测。与原六维比较，4.000 s 规划轨迹出现差异，5.500 s 控制来源与轮端力矩出现差异。原六维与自适应此时均为规划状态 6，额外制动 0.500 s。全时段修正状态 0，继续释放制动。',
        '',
        '原六维与自适应直至 6.500 s 的观测和修正前神经预测完全一致。6.500 s 的 1 号车 +1.25 s 纵向误差三组依次由 '
        +sequence(adapted,'执行分叉基准前车1.25秒预测误差_m')+' m 降至 '+sequence(adapted,'执行分叉对照前车1.25秒预测误差_m')
        +' m。两边当时都在限速控制，左前轮扭矩仅相差 0.006 N·m。其后即使 2、3 号车始终未启动修正，自车运动变化亦可经后续观测影响其神经预测。原六维与自适应三组的规划状态码均全程一致。',
        '',
        '## 低速求解和故障停车',
        '',
        '四次故障都发生在前车转为匀速后的第二次应急之后。故障帧规划状态均为 0，自车已慢于前车，净距开始回升。求解记录依次为外层状态、原生 QP 状态和迭代数。',
        '',
        '| 来源 | 序号 | 二次应急 s | 再开始求解 s | 先成功帧数 | 故障 s | 故障时自车 km/h | 与前车净距 m | 每次求解 | 非零帧 / 求解帧 | 低于 1 km/h s | 驻车保持 s |',
        '|---|---|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|']
    for r in u+[a[1]]:
        txt.append(f"| {r['来源']} | {r['序号']} | {r['第二次应急起点_s']:.3f} | {r['应急后恢复求解_s']:.3f} | {r['恢复成功帧数至故障或终点']} "
            f"| {r['首次故障停车_s']:.3f} | {r['故障帧车体纵速_kmh']:.3f} | {r['故障帧前车净距_m']:.3f} | {r['故障帧各次求解状态与迭代']} "
            f"| {r['求解非零帧']}/{r['有效求解帧']} | {r['首次纵速绝对值低于1kmh_s']:.3f} | {r['首次驻车保持_s']:.3f} |")
    txt += [
        '',
        '自适应第 2 组在 9.800 s 二次应急，10.400 s 开始释放制动，10.675 s 恢复限速求解。最初三帧迭代数为 19、24、34。10.750 s 首次调用与同帧重试均失败，随后故障状态 4 锁存，持续 9.250 s。该帧端到端耗时 112.945 ms，含求解与重试，无法据此判定耗时超限导致失败。',
        '',
        '这组前车修正在 10.350–10.650 s 为开启。10.700 s 异常分值降到 0.247，低于保持门限 0.5，恢复原预测。10.750 s 仍为关闭，+1.25 s 前车纵向误差为 −0.03145 m。二次应急与故障时刻均未直接修正当前包，但此前的历史控制与规划已不同。日志无法证明切换造成求解失败，也无法唯一定位失效约束。',
        '',
        '全时段修正第 1 次在 9.000 s 释放制动、轮端力矩归零，下一帧首次恢复求解即失败，日志只记一次调用。控制器恢复时按实测执行器状态初始化，代码的普通重试条件要求未进入该恢复分支。第 2、3 次恢复后先成功 6、2 帧，在故障帧各有两次调用。严格求解模式要求原生 QP 成功，即使外层返回 0，原生状态 1 也不通过。三次均在本帧锁存故障 4，之后不再求解，直至 20 s。无法从这些记录唯一确定导致异常的约束。',
        '',
        '另有原六维第 1 次 8.650 s 首次调用为 0/1/50，同帧重试为 0/0/39，最终状态 0，未进入故障停车。原生异常次数与最终非零帧要区分。',
        '',
        '## 口径与复算',
        '',
        '- 成功条件为无车体相交、无提前终止、无越界、无故障停车帧、有求解且最终非零帧占比低于 5%。TTC、THW、跟车和超越分别报告。四次故障的最终非零帧占比均不足 0.5%，故障停车已足以判失败。',
        '- 净距取有向车体矩形的最短边界距离。投影纵距为中心纵差减沿道路的两车半投影长度之和。并行取两车纵向投影重叠，完整超越取自车投影后缘超过原前车前缘。前方指标要求原前车中心在前、横向中心差绝对值小于 2.2 m。TTC 与 THW 按程序用中心纵差减去半车长之和，TTC 除以大于 0.01 m/s 的接近速度，THW 除以自车道路纵速（下限 0.1 m/s）。',
        '- 控制预测表取 2.5–18.7 s 每 100 ms 的控制记录。同输入表取 3–15 s 每 50 ms 的网络起报，5 s 结果仅作离线核查。分段统计保留故障后仍发送的预测包。修正区间表列出连续相同模式的首末起报，0 代表不改，1 代表横向运动修正，2 代表低速稳定修正。全时段修正的模式码单列为 1 表示强制投影。控制事件按 25 ms 帧计时，持续跟车按首末帧跨度。空白表示未发生或无定义。',
        '- 在本目录运行 `python -B brake.py` 重建，`python -B brake.py --check` 只读复算。脚本核对存档哈希、逐帧周车状态、几何指标和求解日志，独立还原自适应条件与迟滞门限，检查未修正包逐点一致、全部修正纵向位置重积分与横向不变性。阈值见[自适应规则](policy.py)，接口见[在线入口](run_adaptive.py)。',
        '- 代码依据包括[前车更新](../p2_matrix_1216/frozen/cpp_port/sim/scenarios/scenario_engine.cpp)第 475–491 行、[跟车参考](../p2_matrix_1216/frozen/cpp_port/src/brake_supervisor.hpp)第 89、135–180 行、[释放与求解](../p2_matrix_1216/frozen/cpp_port/src/mpc_controller.cpp)第 745–782、1001–1002、1073–1118、1160–1165 行及[纵向修正](projection.py)。自适应求解日志见[第 1 次](runs/BR-02/1/joint_k2/run.log)、[第 2 次](runs/BR-02/2/joint_k2/run.log)、[第 3 次](runs/BR-02/3/joint_k2/run.log)。[全时段诊断](../mgs_project_s42/BR02急刹分析.md)另含三次故障的原始记录。',
        '']
    return '\n'.join(txt)


if __name__=='__main__':
    if not __debug__ or sys.argv[1:] not in ([],['--check']):
        raise ValueError('python -B brake.py [--check]')
    results = collect()
    document = report(*results)
    for name,rows in zip(('逐次指标','关键时刻','预报对齐','跟车区间','首次分叉','求解记录','同输入修正','修正区间','预测分段'),results):
        output(name+'.csv',rows,bom=True)
        print(name,len(rows))
    output('急刹分析.md',document)
