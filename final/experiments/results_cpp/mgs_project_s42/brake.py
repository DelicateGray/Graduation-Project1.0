# -*- coding: utf-8 -*-
"""Read-only BR-02 source comparison. Run python -B brake.py [--check]."""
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
LABELS = ('冻结P2', '六维MGS', '六维MGS+运动学约束修正')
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
    if root==HERE:
        assert stamp['intervention']=='project'
        raw = np.load(d/'neural_xy.npy',allow_pickle=False)
        accel = np.load(d/'accel.npy',allow_pickle=False)
        with np.load(d/'raw5s.npz',allow_pickle=False) as h:
            projected = h['xy']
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
            corrected = root==HERE and k>=120
            uncorrected = (.75*raw[ix,0,5,0]+.25*raw[ix,0,6,0]-car.x[k+50]) if corrected else None
            if corrected:
                assert np.max(abs(pred[8::8]-projected[ix,0,:6]))<1e-5
                assert abs(pred[50,0]-(.75*projected[ix,0,5,0]+.25*projected[ix,0,6,0]))<1e-5
            predictions.append({**key,'起报_s':t[k],'前车速度_mps':vl[k],'自车速度_kmh':3.6*v[k],
                '前车净距_m':gap[k],'前车预测模式':'预定脚本' if root==P2 else '冷启动匀速' if k<120
                    else '六维网络' if root==SIX else '六维网络加运动学约束修正',
                '前车0.2秒纵向误差_m':pred[8,0]-car.x[k+8],
                '前车1.25秒预测x_m':pred[50,0],'前车1.25秒真值x_m':car.x[k+50],
                '前车1.25秒纵向误差_m':ex,'前车1.25秒横向误差_m':pred[50,1]-car.y[k+50],
                '修正前同输入1.25秒纵向误差_m':uncorrected,
                '修正前同输入0.2秒纵向误差_m':raw[ix,0,0,0]-car.x[k+8] if corrected else None,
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
            assert first_bad_qp==t[end] and status[end]==4 and np.all(status[end+1:]==-100)
            assert (tr['control_fault'][end:]==4).all() and (tr['control_fault'][:end]==0).all()
            assert ttc.argmin()==second and gap.argmin()<end and closing[end]<0
            assert tr['plan_status'][end]==0
            rec['故障帧车体纵速_kmh'] = v[end]*3.6
            rec['故障帧前车净距_m'] = gap[end]
            rec['故障帧规划状态'] = int(tr['plan_status'][end])
            rec['故障前含应急最长速度匹配跨度_s'] = max(((hi-lo)/40 for lo,hi in
                intervals(abs(closing[second:end])<=.25)),default=0.)
    if calls:
        times = {}
        for call in calls:
            p = round(float(call[1])*40)
            times.setdefault(p,[]).append(call)
        assert sorted(times)==list(np.flatnonzero(status!=-100))
        for p,series in sorted(times.items()):
            assert [int(c[2]) for c in series]==list(range(1,len(series)+1))
            assert (status[p]==0)==(int(series[-1][3])==int(series[-1][4])==0)
            if len(series)==1 and status[p]==0 and (p==0 or status[p-1]!=-100):
                continue
            for call in series:
                qp.append({**key,'时刻_s':t[p],'上帧控制来源':SOURCES[code[p-1]] if p else None,
                     '规划状态':int(tr['plan_status'][p]),'本帧控制来源':SOURCES[code[p]],
                     '调用序号':int(call[2]),'外层返回':int(call[3]),'原生QP返回':int(call[4]),'迭代':int(call[5]),
                     '求解前自车纵速_mps':float(call[6]),'初值最小纵速_mps':float(call[7]),
                     '前车净距_m':gap[p],'道路纵速差_mps':closing[p],'帧最终求解状态':status[p],
                     '帧故障码':int(tr['control_fault'][p])})
    rec.update({'原生QP尝试次数':len(calls) or None,'原生QP非零次数':sum(int(c[4])!=0 for c in calls) if calls else None,
                '二次重试帧':len(calls)-n if calls else None,'3至4点4秒前车1.25秒纵向平均绝对误差_m':np.mean(abs(np.asarray(early))),
                '5点7至10秒前车1.25秒纵向平均绝对误差_m':np.mean([abs(point[k]) for k in range(228,401,4)])})
    return rec,g['actor_history_sha256'],tr,cfg,plans



def onset(mask):
    a = np.flatnonzero(mask)
    return int(a[0]) if len(a) else None


def audit(run,details,forecasts,segments,forks,qp,windows):
    rel = Path('runs/BR-02')/str(run)/'joint_k2'
    a,b = SIX/rel,HERE/rel
    base,proj = (load(d/'verified.json') for d in (a,b))
    for k in ('seed','checkpoint','service','runner'):
        assert base[k]==proj[k]
    assert proj['intervention']=='project' and {'neural_xy.npy','raw5s.npz','accel.npy'}<=set(proj['files'])
    assert hashlib.sha256((HERE/'projection.py').read_bytes()).hexdigest()==proj['projection']
    assert hashlib.sha256((HERE/'run_project.py').read_bytes()).hexdigest()==proj['adapter']
    with np.load(a/'raw5s.npz',allow_pickle=False) as six, np.load(b/'raw5s.npz',allow_pickle=False) as h:
        x,raw= h['state'],np.load(b/'neural_xy.npy',allow_pickle=False)
        z,c,xy = h['xy'],h['code'],six['xy']
        modified = c==1
        assert np.array_equal(c,six['code']) and modified[60:,:3].all() and not modified[:60].any()
        assert modified.sum()==1023 and proj['replaced_knots']==25*modified.sum()
        assert np.array_equal(z[modified,:,1],raw[modified,:,1])
        assert np.array_equal(x[:,1:,:],six['state'][:,1:,:])
        tfirst = onset((x!=six['state']).any((1,2)))
        first_neural = onset(((abs(xy-raw)>1e-9)&modified[:,:,None,None]).any((1,2,3)))
        if tfirst is not None:
            assert np.array_equal(xy[:tfirst][modified[:tfirst]],raw[:tfirst][modified[:tfirst]])
        ac = np.load(b/'accel.npy',allow_pickle=False)[modified]
        valid = x[:,1:][modified]
        speed = valid[:,3,None]+.2*np.cumsum(ac,axis=1)
        positions = valid[:,1,None]+np.cumsum(.2*(speed-.1*ac),axis=1)
        assert ac.min()>=-5.-1e-7 and ac.max()<=3.+1e-7 and speed.min()>=-1e-7
        assert abs(z[modified,:,0]-positions).max()<1e-7
        start = onset((abs(z[:,:,:,0]-xy[:,:,:,0])>1e-7).any((1,2)))
        assert start==60
        vel = speed.reshape(341,3,25)[:,0]
        assert abs(vel[50,2:]).max()<1e-7
        us = ac.reshape(341,3,25)[:,0]
        for j in range(60,201):
            origin = x[j,1,1]
            obs = x[j,1,3]
            row = {'序号':run,'种子':base['seed'],'起报_s':j/20,'前车实测纵速_mps':obs,
                '首段拟合加速度_mps2':us[j-60,0],'拟合0.6秒末速度_mps':vel[j-60,2],
                '拟合首段加速度到上限':int(us[j-60,0]>=3.-1e-7)}
            for horizon in (.2,.4,.6,1.25,3.,5.):
                now = x[j+round(horizon*20),1,1]-origin
                k = f'{horizon:g}秒'
                row[k+'纵向实测位移_m'] = now
                for label,values in [('同输入原网络',raw),('修正后',z)]:
                    pred = np.interp(horizon,.2*np.arange(1,26),values[j,0,:,0])-origin
                    row[k+label+'纵向位移_m'] = pred
                    row[k+label+'纵向误差_m'] = pred-now
            windows.append(row)
    old,new = (geo.read_trace(d) for d in (a,b))
    def when(name,limit=0):
        return onset(np.abs(old[name]-new[name])>limit)
    def some(*values):
        return min((v for v in values if v is not None),default=None)
    torque = some(*(when('T_'+w) for w in ('fl','fr','rl','rr')))
    actuator = some(torque,when('delta_rad'))
    control = when('control_source')
    vx = when('ego_vx')
    changed = [(k,what) for k,what in ((actuator,'外接方案执行量首次不同'),(control,'外接方案控制来源首次不同'),
            (when('plan_status'),'外接方案规划状态首次不同'),(vx,'外接方案车体纵速首次不同')) if k is not None]
    data = [inspect(root,label,run,details,forecasts,segments,qp,changed if root!=P2 else None)
            for root,label in zip((P2,SIX,HERE),LABELS)]
    assert len({z[1] for z in data})==len({z[0]['种子'] for z in data})==1
    assert data[1][3]==data[2][3]==dict(data[0][3],scheduled_oracle=False,
        prediction_mode=0,input_profile='mgs_pipe_v1',oracle_fill=False)
    L,R = data[1][4],data[2][4]
    assert L.keys()==R.keys()
    diff = next((k for k in sorted(L) if L[k].shape!=R[k].shape or abs(L[k]-R[k]).max()>1.e-4),None)
    lane = next((k for k in sorted(L) if abs(L[k][-1,1]-R[k][-1,1])>.1),None)
    seconds = lambda k: k/40 if k is not None else None
    row = {'序号':run,'种子':base['seed'],'首处网络预测修正_s':start/20,
           '首个观测输入差_s':tfirst/20 if tfirst is not None else None,
           '首个未修正网络预测差_s':first_neural/20 if first_neural is not None else None,
           '首个规划轨迹差0.1mm_s':seconds(diff),'首个规划末点横差过0.1m_s':seconds(lane),
           '首个规划动作差_s':seconds(when('plan_a0')),'首个规划状态差_s':seconds(when('plan_status')),
           '首个控制来源差_s':seconds(control),'首个执行差_s':seconds(actuator),'首个转角差_s':seconds(when('delta_rad')),
           '首个扭矩差_s':seconds(torque),'首个自车纵速差_s':seconds(vx),
           '首个自车横位差_s':seconds(when('ego_y')),'首个自车纵速差过0.1mps_s':seconds(when('ego_vx',.1))}
    row['首次计划差异帧纵向最大差_m'] = abs(L[diff][:,0]-R[diff][:,0]).max()
    for name,k in [('执行',actuator),('规划末点横差',lane)]:
        j = k//2 if k is not None else None
        for label,trace,pred,plan in [('六维',old,xy,L),('修正',new,z,R)]:
            prefix = name+'分叉'+label
            row[prefix+'规划状态'] = int(trace['plan_status'][k]) if k is not None else None
            row[prefix+'控制来源'] = SOURCES[int(trace['control_source'][k])] if k is not None else None
            row[prefix+'左前轮扭矩_Nm'] = trace['T_fl'][k] if k is not None else None
            row[prefix+'规划末点y_m'] = plan[k][-1,1] if k in plan else None
            row[prefix+'最新起报_s'] = j/20 if j is not None else None
            row[prefix+'前车1.25秒预测误差_m'] = (.75*pred[j,0,5,0]+.25*pred[j,0,6,0]-x[j+25,1,1]
                                             if j is not None and j+25<len(x) else None)
    forks.append(row)
    return [r[0] for r in data]


def collect():
    all_rows, moments, forecasts, segments, forks, qp, windows = [], [], [], [], [], [], []
    for i in (1,2,3):
        all_rows.extend(audit(i,moments,forecasts,segments,forks,qp,windows))
    return all_rows, moments, forecasts, segments, forks, qp, windows


def report(rows,segments,forks,windows):
    groups = [[r for r in rows if r['来源']==s] for s in LABELS]
    p,n,u = groups
    assert [sum(r['成功'] for r in g) for g in groups]==[3,3,0]
    assert [sum(r['完成超越_s'] is not None for r in g) for g in groups]==[3,2,0]
    assert [sum(r['连续匹配至少2秒'] for r in g) for g in groups]==[0,1,0]
    assert all(r['前车降至7.2kmh_s']==5.7 and not (r['碰撞'] or r['越界'] or r['提前终止']) for r in rows)
    assert all(r['全局最近车号']==2 and r['路线']=='中' and r['开始并行_s'] is None and r['首次故障停车_s'] for r in u)
    assert all(r['首个规划轨迹差0.1mm_s']==4 and r['首个规划末点横差过0.1m_s']==5 and
               r['首个控制来源差_s']==r['首个执行差_s']==5.5 and r['首个自车纵速差_s']==5.525 and
               r['首个观测输入差_s']==r['首个未修正网络预测差_s']==5.55 for r in forks)
    match, = [r for r in segments if r['道路纵速差绝对值上限_mps']==.25 and r['跨度_s']>=2]
    assert match['来源']==LABELS[1] and match['序号']==2 and match['跟车限速帧比例']==1
    sample = [r for r in windows if 6<=r['起报_s']<=8]
    assert len(sample)==123
    err = [r['1.25秒修正后纵向误差_m'] for r in sample]
    assert min(err)>0
    def fmt(x):
        return '—' if x is None else f'{x:.3f}'
    def sequence(g,key):
        return ' / '.join(fmt(r[key]) for r in g)
    def absmean(key):
        return np.mean([abs(r[key]) for r in sample])
    txt = [
        '# BR-02 急刹、低速跟车与控制故障',
        '',
        '**六维 MGS 加运动学约束修正后，三次均未碰撞，但三次均因低速求解失败进入故障停车，未形成持续跟车，也没有完成超越。** 冻结 P2 三次均从左侧超越。原六维 MGS 第 1、3 次从右侧超越，第 2 次在再次制动后持续跟车 9.600 s。',
        '',
        '[逐次指标](BR02逐次指标.csv) · [关键时刻](BR02关键时刻.csv) · [跟车区间](BR02跟车区间.csv) · [求解记录](BR02求解记录.csv) · [首次分叉](BR02首次分叉.csv) · [控制预测](BR02预报对齐.csv) · [同输入修正](BR02同输入修正.csv) · [复算](brake.py)',
        '',
        '## 1 号前车减速后继续行驶',
        '',
        '三种来源同种子的周车轨迹逐帧一致。1 号车从约 60 km/h 以 5 m/s² 减速。三组在 5.700 s 的轨迹帧均已到达 2 m/s（7.2 km/h），随后保持到 20 s。按每 5 ms 先更新时钟和速度再积分位置还原，与 25 ms 轨迹的前车速度最大差小于 0.000051 m/s。',
        '',
        '| 序号 | 种子 | 初速 km/h | 触发设定 s | 首次积分降速 s | 首次记录降速 s |',
        '|---|---|---:|---:|---:|---:|']
    for r in p:
        txt.append(f"| {r['序号']} | {r['种子']} | {r['前车初速_kmh']:.3f} | {r['前车设定触发_s']:.6f} | {r['前车5ms首降速_s']:.3f} | {r['前车25ms首降速_s']:.3f} |")
    txt += [
        '',
        '## 三种来源对照',
        '',
        '表中“修正”指六维 MGS 加纵向运动学约束。除次数外，各值先逐次计算再等权平均，保留全部失败样本。',
        '',
        '| 指标 | 冻结 P2 | 六维 MGS | 修正 |',
        '|---|---:|---:|---:|']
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
        '修正版全局最近对象三次均为左侧 2 号车，最近距离均为 1.635 m，发生在 4.425–4.675 s。对前车急刹的评价应另看 1 号车。在 5.700 s 前三组修正版与它尚有 11 m 以上净距，最小 TTC 均发生在前车已经匀速的第二次接近阶段。',
        '',
        '表中 @ 后为发生时间，单位 s。各极小值独立取时。中心纵差为原前车减自车，正值表示原前车在前。',
        '',
        '| 序号 | 来源 | 最近车号 / 全局净距 m @ s | 1 号前方净距 m @ s | 1 号 TTC s @ s | 1 号 THW s @ s | 路线 | 首次并行 / 完整超越 s | 终点中心纵差 m |',
        '|---|---|---:|---:|---:|---:|---|---:|---:|']
    for r in rows:
        label = '修正' if r['来源']==LABELS[-1] else r['来源']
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
        label = '修正' if r['来源']==LABELS[-1] else r['来源']
        series = ' / '.join(fmt(r['最长连续匹配%.2fmps_s'%k]) for k in (.1,.25,.5))
        txt.append(f"| {r['序号']} | {label} | {series} | {r['前车降至7.2时投影纵距_m']:.3f} | "
            f"{r['8秒投影纵距_m']:.3f} | {r['10秒投影纵距_m']:.3f} | {r['15秒投影纵距_m']:.3f} | "
            f"{r['终点投影纵距_m']:.3f} | {abs(r['终点纵速_kmh']):.3f} |")
    txt += [
        '',
        '- 冻结 P2 三次在 8.150–8.325 s 跨入左车道，原六维第 1、3 次在 11.225、11.100 s 跨入右车道。五次完整超越后均保持领先至终点。并行阶段的侧向净距可比跟车时的前向净距小，两个量应分开看。',
        '- 原六维第 2 次在 9.500 s 规划末点 y 已到 −3.322 m，但实际最大横偏仅 1.262 m，9.525 s 再次前车应急，随后回到中车道中心附近。10.400–20.000 s 连续 385 帧均为跟车限速、求解成功。'
        f"自车道路纵速 {match['最小自车道路纵速_kmh']:.3f}–{match['最大自车道路纵速_kmh']:.3f} km/h，均值 {match['平均自车道路纵速_kmh']:.3f} km/h，速差 RMS {match['纵速差均方根_mps']:.3f} m/s，纵向加速度 RMS {match['自车纵向加速度均方根_mps2']:.3f} m/s²。"
        f"车体净距 {match['最小净距_m']:.3f}–{match['最大净距_m']:.3f} m，平均投影纵距 {match['平均投影纵距_m']:.3f} m，低于控制器的间距参考 2 + 0.8 × 2 = 3.6 m。可确认持续低速跟车，间距参考仍未完全达到。",
        '- 修正后三次在 7 s 的规划末点曾偏向左侧，到 7.5 s 又回到中间。第 2 次在 8 s 的末点偏向右侧，8.025 s 即进入前车应急。三次实测最大横偏仅 '
        +sequence(u,'最高横偏绝对值_m')+' m，均未越过 1.75 m 车道边界。即使计入第二次应急和释放，至故障前速差不超过 0.25 m/s 的最长跨度也仅 '
        +sequence(u,'故障前含应急最长速度匹配跨度_s')+' s。后续停车时前车以每秒 2 m 继续行驶，末 5 s 投影纵距均增大约 10 m。',
        '',
        '## 同种子的预测和控制何时分开',
        '',
        '以下时间由归档数据分别查找。冻结 P2 读预定脚本。两种外接方案前 3 s 均按匀速，随后每 50 ms 预测一次。修正覆盖所有有效周车，不能把分叉单独归因于 1 号车。',
        '',
        '1. 3.000 s 三组均首次出现纵向预测修正。3.00–4.40 s 每 0.10 s 一帧，各取 45 个前车预测，+1.25 s 纵向有符号误差均值依次 '
        +' / '.join(f"{np.mean([r['3至4点4秒前车1.25秒纵向偏差均值_m'] for r in g]):+.3f}" for g in groups)+' m。正值表示预测超前。',
        '2. 4.000 s 两外接方案的规划轨迹首次相差超过 0.1 mm，三组最大纵差 '+sequence(forks,'首次计划差异帧纵向最大差_m')+' m。5.000 s 原六维规划末点均向右，修正版均向左，当时两者仍在前车应急制动。',
        '3. 5.500 s 首次出现规划状态、控制来源及轮端力矩差。原六维规划状态 6，触发额外 0.500 s 规划制动。修正版状态 0，继续释放制动。5.525 s 实测自车纵速首次不同。到 5.500 s 为止，双方观测及修正前神经预测逐点完全相同，5.550 s 才首次出现不同。此后同输入比较取自修正版自己的 neural_xy.npy 和 raw5s.npz。',
        '4. 在 5.500 s，原网络对 1 号车的 +0.4 s 位移预测均小于零。修正把 +0.2 s 位移误差压到 0.003 m 以内，却预测从 +0.6 s 到 +5 s 停在前移 0.882–0.897 m 处。实际前车继续行驶。该帧修正后 +1.25 s 误差为 '+sequence(forks,'执行分叉修正前车1.25秒预测误差_m')+' m。',
        f"5. 6.00–8.00 s 每 50 ms 起报一次，123 帧中 {sum(r['拟合首段加速度到上限'] for r in sample)} 帧触及首段加速度上限 +3 m/s²。"
        f"同输入修正前后 +0.2 s 纵向平均绝对误差从 {absmean('0.2秒同输入原网络纵向误差_m'):.3f} 降至 {absmean('0.2秒修正后纵向误差_m'):.3f} m，"
        f"+1.25 s 从 {absmean('1.25秒同输入原网络纵向误差_m'):.3f} 降至 {absmean('1.25秒修正后纵向误差_m'):.3f} m，但仍全部高估 {min(err):.3f}–{max(err):.3f} m。"
        '8 s 修正组自车速度仍达 18.293–18.775 km/h，显著快于 7.2 km/h 的前车。多时距偏差、前车应急与后续求解故障可按此时间顺序观察，现有日志无法证明某一预测点直接造成求解失败。',
        '',
        '## 第二次接近与故障停车',
        '',
        '修正后三组最小 TTC 均出现在第二次前车应急制动的首帧。第 1、3 次又在 8.500–9.000 s 转入规划应急制动。到实际求解故障时，三次规划状态都已为 0，自车已慢于前车，净距开始回升。每格求解记录依次为外层状态、原生 QP 状态、迭代数。',
        '',
        '| 序号 | 二次应急 s | 再开始求解 s | 先成功帧数 | 故障 s | 故障时自车 km/h | 与前车净距 m | 每次求解 | 非零帧 / 求解帧 | 低于 1 km/h s | 驻车保持 s |',
        '|---|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|']
    for r in u:
        txt.append(f"| {r['序号']} | {r['第二次应急起点_s']:.3f} | {r['应急后恢复求解_s']:.3f} | {r['恢复成功帧数至故障或终点']} "
            f"| {r['首次故障停车_s']:.3f} | {r['故障帧车体纵速_kmh']:.3f} | {r['故障帧前车净距_m']:.3f} | {r['故障帧各次求解状态与迭代']} "
            f"| {r['求解非零帧']}/{r['有效求解帧']} | {r['首次纵速绝对值低于1kmh_s']:.3f} | {r['首次驻车保持_s']:.3f} |")
    txt += [
        '',
        '第 1 次在 9.000 s 释放制动、轮端力矩归零，下一帧首次恢复求解即失败，日志只记一次调用。控制器恢复时按实测执行器状态初始化，代码的普通重试条件要求未进入该恢复分支。第 2、3 次恢复后先成功 6、2 帧，在故障帧各有两次调用。严格求解模式要求原生 QP 成功，即使外层返回 0，原生状态 1 也不通过。三次均在本帧锁存故障 4，之后不再求解，直至 20 s。无法从这些记录唯一确定导致异常的约束。',
        '',
        '另有原六维第 1 次 8.650 s 首次调用为 0/1/50，同帧重试为 0/0/39，最终状态 0，未进入故障停车。原生异常次数与最终非零帧要区分。',
        '',
        '## 口径与复算',
        '',
        '- 成功条件为无车体相交、无提前终止、无越界、无故障停车帧、有求解且最终非零帧占比低于 5%。TTC、THW、跟车和超越分别报告。三次修正后最终非零帧占比均不足 0.5%，故障停车已足以判失败。',
        '- 净距取有向车体矩形的最短边界距离。投影纵距为中心纵差减沿道路的两车半投影长度之和。并行取两车纵向投影重叠，完整超越取自车投影后缘超过原前车前缘。前方指标要求原前车中心在前、横向中心差绝对值小于 2.2 m。TTC 与 THW 按程序用中心纵差减去半车长之和，TTC 除以大于 0.01 m/s 的接近速度，THW 除以自车道路纵速（下限 0.1 m/s）。',
        '- 控制预测表取轨迹 JSONL 中 2.5–18.7 s 每 100 ms 的控制记录。修正同输入表取 3–10 s 每 50 ms 的预测，并以同槽未来位置复核。5 s 仅作离线核查。控制事件按 25 ms 帧计时，持续跟车用连续首末样本跨度。空白表示未发生或无定义。',
        '- 在本目录运行 `python -B brake.py` 重建，`python -B brake.py --check` 只读复算。脚本检查存档哈希、配对种子、逐帧周车状态、求解日志、几何指标、全部修正纵向位置重积分与横向不变性。',
        '- 代码依据包括[前车更新](../p2_matrix_1216/frozen/cpp_port/sim/scenarios/scenario_engine.cpp)第 475–491 行、[跟车参考](../p2_matrix_1216/frozen/cpp_port/src/brake_supervisor.hpp)第 89、135–180 行、[释放与求解](../p2_matrix_1216/frozen/cpp_port/src/mpc_controller.cpp)第 745–782、1001–1002、1073–1118、1160–1165 行及[纵向修正](projection.py)。原始求解日志见[第 1 次](runs/BR-02/1/joint_k2/run.log)、[第 2 次](runs/BR-02/2/joint_k2/run.log)、[第 3 次](runs/BR-02/3/joint_k2/run.log)。',
        '']
    return '\n'.join(txt)


if __name__=='__main__':
    if not __debug__ or sys.argv[1:] not in ([],['--check']):
        raise ValueError('python -B brake.py [--check]')
    results = collect()
    document = report(results[0],results[3],results[4],results[6])
    for name,rows in zip(('逐次指标','关键时刻','预报对齐','跟车区间','首次分叉','求解记录','同输入修正'),results):
        output(name+'.csv',rows,bom=True)
        print(name,len(rows))
    output('急刹分析.md',document)
