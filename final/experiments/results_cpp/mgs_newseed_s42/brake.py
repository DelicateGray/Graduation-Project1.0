# -*- coding: utf-8 -*-
"""New-seed paired BR-02 comparison from archived trajectories. Run python -B brake.py [--check]."""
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
ADAPT = HERE.parent/'mgs_adaptive_s42'
ARMS = ('lateral_only','history_3s')
LABELS = ('仅横向运动触发','横向运动或低速稳定3秒触发')
SOURCES = ('常规MPC', '跟车限速', '前车应急制动', '规划应急制动', '故障停车', '制动释放')
sys.dont_write_bytecode = True
sys.path.insert(0, str(P2))
import geometry_audit as geo


def load(path):
    return json.loads(path.read_text('utf-8-sig'))


def output(name, content, bom=False):
    path = HERE/('BR02'+name)
    if isinstance(content, list):
        if not content:
            content = [{'说明':'本批未观察到满足条件的样本'}]
        f = io.StringIO(newline='')
        w = csv.DictWriter(f, list(content[0]), lineterminator='\n')
        w.writeheader()
        for row in content:
            w.writerow({k: round(float(v), 6) if isinstance(v, (float, np.floating)) else v
                        for k,v in row.items()})
        content = f.getvalue()
    data = content if isinstance(content,bytes) else content.encode('utf-8-sig' if bom else 'utf-8')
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



def inspect(d,label,run,details,predictions,segments,qp,series_out):
    stamp = load(d/'verified.json')
    for file,expected in stamp.get('hashes',stamp.get('files')).items():
        assert hashlib.sha256((d/file).read_bytes()).hexdigest()==expected,(d,file)
    cfg = load(d/'scenario.json')
    assert stamp['intervention']==d.name and cfg['seed']==stamp['seed']
    assert cfg['case']==stamp['case'] and not cfg['scheduled_oracle'] and cfg['method']=='joint_k2'
    assert cfg['safety_stage']==3 and cfg['qp_require_native_success']
    tr = geo.read_trace(d)
    with (d/'metrics_ch5kernel_carsim.csv').open(encoding='utf-8-sig') as f:
        metrics, = csv.DictReader(f)
    assert metrics['name']==cfg['case']
    g,_,_,_,events,br = geo.inspect(d,'BR-02',int(metrics['run_id']),'joint_k2')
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
    key = {'序号':run,'种子':cfg['seed'],'来源':label,'分组':d.name,'实际运行编号':metrics['run_id'],'实验名':cfg['case']}
    point = {}
    plans = {}
    raw = np.load(d/'neural_xy.npy',allow_pickle=False)
    accel = np.load(d/'accel.npy',allow_pickle=False)
    with np.load(d/'raw5s.npz',allow_pickle=False) as h:
        projected = h['xy']
        mode = np.load(d/'mode.npy',allow_pickle=False)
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
            model_data = k>=120
            corrected = model_data and mode[ix,0]>0
            uncorrected = (.75*raw[ix,0,5,0]+.25*raw[ix,0,6,0]-car.x[k+50]) if model_data else None
            if model_data:
                assert np.max(abs(pred[8::8]-projected[ix,0,:6]))<1e-5
                assert abs(pred[50,0]-(.75*projected[ix,0,5,0]+.25*projected[ix,0,6,0]))<1e-5
            predictions.append({**key,'起报_s':t[k],'前车速度_mps':vl[k],'自车速度_kmh':3.6*v[k],
                '前车净距_m':gap[k],'前车预测模式':'冷启动匀速' if k<120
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
    changed = {0:['起点'],ke:['前车降至目标速度'],strong:['自车首次达到−3 m/s²'],
               120:['3秒复核'],320:['8秒复核'],400:['10秒复核'],600:['15秒复核'],800:['终点']}
    def note(k,what):
        changed.setdefault(int(k),[]).append(what)
    note(k0,'前车首次可见降速')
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
        '首次前车应急制动距首降速_s':geo.first(t,code==2)-t[k0] if np.any(code==2) else None,'前车应急制动次数':g['lead_brake_episodes'],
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
        active = mode[:,i]>0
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
            rec['故障帧车体纵速_kmh'] = v[end]*3.6
            rec['故障帧前车净距_m'] = gap[end]
            rec['故障帧规划状态'] = int(tr['plan_status'][end])
            rec['故障前含应急最长速度匹配跨度_s'] = max(((hi-lo)/40 for lo,hi in
                intervals(abs(closing[second:end])<=.25)),default=0.)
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
            if len(series)==1 and status[p]==0 and (p==0 or status[p-1]!=-100) and not (fault and fault-.25<=t[p]<fault):
                continue
            for call in series:
                qp.append({**key,'时刻_s':t[p],'上帧控制来源':SOURCES[code[p-1]] if p else None,
                     '规划状态':int(tr['plan_status'][p]),'本帧控制来源':SOURCES[code[p]],
                     '调用序号':int(call[2]),'外层返回':int(call[3]),'原生QP返回':int(call[4]),'迭代':int(call[5]),
                     '求解前自车纵速_mps':float(call[6]),'初值最小纵速_mps':float(call[7]),
                     '前车净距_m':gap[p],'道路纵速差_mps':closing[p],'帧最终求解状态':status[p],
                     '帧故障码':int(tr['control_fault'][p]),'当前起报_s':p//2/20,
                     '当前前车修正模式':int(mode[p//2,0]),
                     'RP调用_ms':float(steps[p]['rp_step_ms']),
                     '整步耗时_ms':float(steps[p]['e2e_ms'])})
    rec.update({'原生QP尝试次数':len(calls) or None,'原生QP非零次数':sum(int(c[4])!=0 for c in calls) if calls else None,
                '二次重试帧':len(calls)-n if calls else None,'3至4点4秒前车1.25秒纵向平均绝对误差_m':np.mean(abs(np.asarray(early))),
                '5点7至10秒前车1.25秒纵向平均绝对误差_m':np.mean([abs(point[k]) for k in range(228,401,4)])})
    for k in range(len(t)):
        series_out.append({**key,'时刻_s':t[k],'自车道路纵速_kmh':speed[k]*3.6,'前车纵速_kmh':3.6*vl[k],
            '自车横位_m':ego.y[k],'原前车中心纵差_m':dx[k],'原前车投影纵距_m':road[k],
            '原前车车体净距_m':gap[k],'自车道路纵速差_mps':closing[k],
            '前车TTC_s':ttc[k] if np.isfinite(ttc[k]) else None,'前车THW_s':thw[k] if np.isfinite(thw[k]) else None,
            '控制来源':SOURCES[code[k]],'控制器求解状态':status[k],'规划状态':int(tr['plan_status'][k]),
            '前车最新包起报_s':t[2*(k//2)],'前车最新包模式':int(mode[k//2,0]),
            '左前轮力矩_Nm':tr['T_fl'][k],'转角_rad':tr['delta_rad'][k]})
    return rec,g['actor_history_sha256'],tr,cfg,plans,mode,road,gap,speed


def onset(mask):
    a = np.flatnonzero(mask)
    return int(a[0]) if len(a) else None


def replay_selection(state,raw,arm):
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
    longspan = np.array([np.ptp(state[k-60:k+1,1:4,3],axis=0) for k in range(60,401)])
    eligible = steady & (longspan<=.2) & (arm=='history_3s')
    family = np.where(motion,1,np.where(eligible,2,0))
    expect = np.zeros_like(family)
    threshold = np.zeros_like(score)
    previous = np.zeros(3,int)
    for j in range(len(score)):
        threshold[j] = np.where((previous==family[j])&(family[j]!=0),.5,1.)
        expect[j] = np.where(score[j]>=threshold[j],family[j],0)
        previous = expect[j]
    return expect,np.stack([score,reverse,first,excess,peak,shift,span,accel,motion,steady],axis=-1),threshold,longspan


def packets(d,key,mode_rows,windows):
    name = LABELS[ARMS.index(d.name)]
    info = load(d/'verified.json')
    with np.load(d/'raw5s.npz',allow_pickle=False) as h:
        state,xy,code,ids,t = (h[k] for k in ('state','xy','code','ids','times'))
        assert np.allclose(h['future_s'],.2*np.arange(1,26)) and np.allclose(t,np.arange(401)/20)
    valid = code==1
    assert valid[60:,:3].all() and valid.sum()==1023 and not valid[:60].any()
    assert np.isnan(xy[~valid]).all() and np.isfinite(xy[valid]).all()
    assert {'neural_xy.npy','raw5s.npz','accel.npy'}<=set(info['files'])
    def verify(file,field):
        assert hashlib.sha256((ADAPT/file).read_bytes()).hexdigest()==info[field]
    verify('projection.py','projection')
    raw = np.load(d/'neural_xy.npy',allow_pickle=False)
    accel = np.load(d/'accel.npy',allow_pickle=False)
    verify('ablate.py','adapter')
    verify('policy.py','policy')
    assert 'mode.npy' in info['files']
    mode = np.load(d/'mode.npy',allow_pickle=False)
    sig = np.load(d/'signals.npy',allow_pickle=False)
    expected,signals,threshold,longspan = replay_selection(state,raw,d.name)
    assert np.array_equal(mode[60:,:3],expected) and np.isin(mode,[0,2]).all()
    assert np.max(abs(signals-sig[60:,:3,:-1]))<1e-7
    assert np.isfinite(sig[valid]).all() and np.isnan(sig[~valid]).all()
    assert list(np.bincount(mode[valid],minlength=3))==info['modes']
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
    assert np.all((sig[valid,-1]>0)&(sig[valid,-1]<=1))
    assert np.all(sig[valid&~applied,-1]==1)
    drift = abs(vel[applied]-state[:,1:,3][applied,None]).max(-1)
    limits = np.maximum(.25,state[:,1:,3][applied]*.1)
    assert np.all(drift<=limits+1.e-7)
    assert np.all(abs(drift[sig[applied,-1]<1]-limits[sig[applied,-1]<1])<1e-7)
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
                '原首点倒退包数':(before[:,0]<-1e-6).sum(),'输出首点倒退包数':(after[:,0]<-1e-6).sum(),
                '原5秒存在负增量包数':(before.min(1)<-1e-6).sum(),
                '输出5秒存在负增量包数':(after.min(1)<-1e-6).sum(),
                '修正最大绝对纵向位移_m':abs(z-xy[s,i,:,0]).max()})
    for j in range(60,401):
        origin = state[j,1,1]
        selected = bool(applied[j,0])
        row = {**key,'来源':name,'起报_s':j/20,'前车实测纵速_mps':state[j,1,3],
            '3秒历史速度极差_mps':longspan[j-60,0],'短窗低速稳定条件':int(sig[j,0,9]),
            '自适应历史速度极差_mps':sig[j,0,6],
            '自适应近0.2秒加速度_mps2':sig[j,0,7],
            '自适应异常分值':sig[j,0,0],
            '自适应当帧阈值':threshold[j-60,0],
            '自适应加速度保留比例':sig[j,0,10],
            '前车模式码':int(mode[j,0]),'本帧前车修正':int(selected),
            '前车首次开启或重启':int(selected and mode[j-1,0]==0),
            '原网络触发倒退判据':int(sig[j,0,1]),
            '原网络首点误差达到启动阈值':int(sig[j,0,2]>=.35),
            '原网络超速或减速量达到启动阈值':int(sig[j,0,3]>=max(2,.25*state[j,1,3])),
            '首段拟合加速度_mps2':accel[j,0,0] if selected else None,
            '拟合0.6秒末速度_mps':vel[j,0,2] if selected else None,
            '拟合首段加速度到上限':int(accel[j,0,0]>=3.-1e-7) if selected else None}
        for prefix,source in (('同输入原网络',raw),('实际输出',xy)):
            increments = np.diff(np.r_[origin,source[j,0,:,0]])
            for q in range(3):
                row[prefix+f'{.2*q:g}至{.2*(q+1):g}秒纵向步长_m'] = increments[q]
            row[prefix+'首点倒退'] = int(increments[0]<-1.e-6)
            row[prefix+'前3秒负增量段数'] = int((increments[:15]<-1.e-6).sum())
            row[prefix+'全5秒负增量段数'] = int((increments<-1.e-6).sum())
        for horizon in (.2,.4,.6,1.25,3.,3.05,5.):
            end = j+round(horizon*20)
            now = state[end,1,1]-origin if end<len(t) else None
            k = f'{horizon:g}秒'
            row[k+'纵向实测位移_m'] = now
            for label,values in [('同输入原网络',raw),('实际输出',xy)]:
                pred = np.interp(horizon,.2*np.arange(1,26),values[j,0,:,0])-origin
                row[k+label+'纵向位移_m'] = pred
                row[k+label+'纵向误差_m'] = pred-now if now is not None else None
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



def measure(predictions,results):
    # Raw and corrected projections are assessed on the exact same observation and truth.
    summaries=[]
    for i in (1,2,3,0):
        seeds = [i] if i else [1,2,3]
        tab = {(r['序号'],r['来源'],r['起报_s']):r for r in predictions if r['序号'] in seeds}
        marks = {(n,t) for (n,arm,t),row in tab.items() if arm==LABELS[1] and row['本帧前车修正']}
        for segment,select in [('全部起报',lambda n,t:True),
                ('前车已转恒速_3秒尚不稳定',lambda n,t:t>=results[2*n-2]['前车降至7.2kmh_s'] and tab[n,LABELS[1],t]['3秒历史速度极差_mps']>.2),
                ('低速分支修正的起报',lambda n,t:(n,t) in marks),
                ('同道在后且控制有效时修正的起报',lambda n,t:(n,t) in marks and tab[n,LABELS[1],t]['自车同道在后且未故障']),
                ('低速稳定后全部起报',lambda n,t:tab[n,LABELS[1],t]['3秒历史速度极差_mps']<=.2 and tab[n,LABELS[1],t]['前车实测纵速_mps']<=4.)]:
            src = [(n,t) for (n,arm,t) in tab if arm==LABELS[1] and select(n,t)]
            for h in (.2,1.25,3.,3.05,5.):
                h0 = f'{h:g}秒'
                rows = [(tab[n,LABELS[0],t],tab[n,LABELS[1],t]) for n,t in src
                        if tab[n,LABELS[1],t][h0+'纵向实测位移_m'] is not None]
                if not rows:
                    continue
                stats = {'序号':i or '合计','种子':results[2*i-2]['种子'] if i else '合并',
                    '范围':segment,'预测时距_s':h,'起报数':len(src),'有真值数':len(rows),
                    '有真值且修正数':sum(u['本帧前车修正'] for _,u in rows)}
                for source,index,label in [('仅横向触发',0,'实际输出'),('加低速同输入原值',1,'同输入原网络'),('加低速实际输出',1,'实际输出')]:
                    err = np.array([pair[index][h0+label+'纵向误差_m'] for pair in rows])
                    stats.update({source+'纵向MAE_m':np.mean(abs(err)),source+'纵向偏差_m':err.mean(),
                           source+'纵向RMSE_m':np.sqrt(np.mean(err**2)),source+'纵向绝对误差P95_m':np.percentile(abs(err),95)})
                stats['同输入修正后减原值_MAE_m'] = stats['加低速实际输出纵向MAE_m']-stats['加低速同输入原值纵向MAE_m']
                stats['闭环加低速减仅横向_MAE_m'] = stats['加低速实际输出纵向MAE_m']-stats['仅横向触发纵向MAE_m']
                summaries.append(stats)
    return summaries


def check_seed(i,stamp):
    manifest = load(HERE/'manifest.json')
    build = load(HERE/'runner/build.json')
    audit = load(HERE/'seed_audit.json')
    ids = [10000+int(hashlib.sha256(('MGS-20261217-holdout-%02d'%q).encode()).hexdigest(),16)%80000
           for q in (1,2,3)]
    assert ids==build['run_ids']==manifest['run_ids']==audit['run_ids']
    run = ids[i-1]
    h = 2166136261
    for byte in f'BR-02/{run}'.encode('ascii'):
        h = ((h ^ byte)*16777619) & 0xffffffff
    assert h not in audit['old_seeds'] and run not in audit['old_run_ids']
    item, = [case for case in manifest['cases'] if case['scene']=='BR-02' and case['i']==i]
    assert item['run_id']==run and item['seed']==stamp['seed']==h
    assert item['case']==stamp['case']==f'CH5_BR-02_joint_k2_run{run}'
    assert manifest['adapter']==stamp['adapter'] and manifest['model']==stamp['checkpoint']
    assert manifest['policy']==stamp['policy'] and manifest['projection']==stamp['projection']
    assert manifest['build']==stamp['build'] and manifest['launcher']==stamp['launcher']
    assert build['runner']==stamp['runner']==hashlib.sha256((HERE/'runner/rp_sim_runner.exe').read_bytes()).hexdigest()


def collect():
    rows,moments,forecasts,segments,forks,qp,windows,modes,trace = [],[],[],[],[],[],[],[],[]
    records = []
    for i in (1,2,3):
        paths = [HERE/'runs'/'BR-02'/str(i)/arm for arm in ARMS]
        cases = [inspect(d,label,i,moments,forecasts,segments,qp,trace) for d,label in zip(paths,LABELS)]
        assert cases[0][1]==cases[1][1] and cases[0][3]==cases[1][3]==load(HERE/'cases.json')[cases[0][3]['case']]
        key = {'序号':i,'种子':cases[0][0]['种子']}
        marks = [load(d/'verified.json') for d in paths]
        for k in ('seed','checkpoint','service','runner','projection','policy','adapter'):
            assert marks[0][k]==marks[1][k]
        check_seed(i,marks[0])
        tables = [packets(d,key,modes,windows) for d in paths]
        for j,case in enumerate(cases):
            rec,_,tr,cfg,plan,mode,road,gap,speed = case
            mask = mode[:,0]>0
            front = (road[::2]>0)&(abs(tr['ego_y'][::2])<1.75)&(tr['control_source'][::2]!=4)
            new = [r for r in windows if r['序号']==i and r['来源']==LABELS[j]]
            assert len(new)==401-60 and not mode[:,1:].any()
            for k,r in enumerate(new,60):
                r['自车同道在后且未故障'] = int(front[k])
                r['当前控制来源'] = SOURCES[int(tr['control_source'][2*k])]
                r['自车纵距_m'] = road[2*k]
                r['自车横位_m'] = tr['ego_y'][2*k]
            rec['修正区间数'] = len(intervals(mask))
            rec['同道在后且未故障包总数'] = int(front[60:].sum())
            rec['同道在后且未故障前向阶段末时刻_s'] = np.flatnonzero(front)[-1]/20 if front.any() else None
            rec['前车最小TTC时已修正包数'] = int((mask & (tr['t'][::2]<=rec['最小TTC时刻_s'])).sum())
            rec['两车最近时已修正包数'] = int((mask & (tr['t'][::2]<=rec['1号车最近时刻_s'])).sum())
            rec['3秒稳定条件前仍由原网络输出的倒退首点数'] = sum(r['实际输出首点倒退'] for r in new if r['3秒历史速度极差_mps']>.2)
            rec['修正包中原网络前3秒负增量段数'] = sum(r['同输入原网络前3秒负增量段数'] for r in new if r['本帧前车修正'])
            rec['修正时同道在后且未故障包数'] = int(sum(mask&front))
            rec['故障后修正包数'] = int(sum(mask&(tr['control_source'][::2]==4)))
            rec['第一次满足3秒低速稳定_s'] = next((r['起报_s'] for r in new if r['短窗低速稳定条件'] and r['3秒历史速度极差_mps']<=.2),None)
            rec['满足3秒稳定后最大异常分值'] = max(r['自适应异常分值'] for r in new if r['起报_s']>=rec['第一次满足3秒低速稳定_s'])
            for s in (8.,9.,9.5,10.,13.):
                rec[f'{s:g}秒规划末点横坐标y_m'] = plan[int(s*40)][-1,1]
            for field in ('同输入原网络首点倒退','实际输出首点倒退','同输入原网络前3秒负增量段数','实际输出前3秒负增量段数'):
                rec[field] = sum(r[field] for r in new)
        row = compare(tables,cases,0,1,key)
        for k in ('成功','1号车前方阶段最小净距_m','1号车最小TTC_s','1号车最小THW_s','全局最小净距_m','行程_m',
                  '完成超越_s','最长连续匹配0.25mps_s','故障停车时长_s','纵向jerk有效值_mps3','均速_kmh'):
            a,b = [c[0][k] for c in cases]
            row[k+'差'] = b-a if a is not None and b is not None else None
        forks.append(row)
        rows.extend(c[0] for c in cases)
        records.append((cases,tables))
    assert len(set(r['种子'] for r in rows))==3
    return (rows,moments,forecasts,segments,forks,qp,windows,modes,trace,measure(windows,rows)),records


def figure(records):
    """Three aligned panels per seed. The labels represent actual plans transmitted to the controller."""
    from typing import List
    import numpy.typing as npt
    if not hasattr(npt,'NDArray'):
        npt.NDArray=List
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    from matplotlib.font_manager import FontProperties
    def font(n,bold=False):
        return FontProperties(fname='C:/Windows/Fonts/'+('msyhbd.ttc' if bold else 'msyh.ttc'),size=n)
    ink,muted,blue,red,band='#16354A','#4A6578','#0F4D92','#BE5125','#D8EEE8'
    fig,axes = plt.subplots(3,3,figsize=(15.4,9.6),sharex=True,sharey='row')
    fig.subplots_adjust(left=.085,right=.978,bottom=.14,top=.786,hspace=.195,wspace=.125)
    def note(x,y,s,size=10,c=muted,bold=False):
        fig.text(x,y,s,color=c,fontproperties=font(size,bold),ha='left')
    note(.046,.932,'BR-02   |   加入低速稳定分支后的跟车与超越',20,ink,True)
    note(.046,.884,'三组新种子，同一组内的原前车轨迹完全一致。浅绿色区域覆盖启用低速修正的 50 ms 预测包。',11)
    leg = [Line2D([],[],color=red,lw=2,ls=(0,(4,3))),
           Line2D([],[],color=blue,lw=2.4),Line2D([],[],color=muted,lw=1.5,ls=':'),
           Patch(fc=band,ec='#9ACEBF')]
    fig.legend(leg,['仅横向运动触发','增加低速稳定 3 s 分支','原前车速度','低速修正开启'],
               loc='upper right',bbox_to_anchor=(.986,.977),prop=font(10),frameon=False,
               ncol=2,columnspacing=1.5,handlelength=2.6)
    ymax = max(max(case[7]) for cases,_ in records for case in cases)
    for i,(cases,pack) in enumerate(records):
        top,mid,end = axes[:,i]
        run = cases[1][0]
        mode = cases[1][5][:,0]
        blocks = intervals(mode==2)
        tr = cases[1][2]
        t = tr['t']
        for k,ax in enumerate((top,mid,end)):
            ax.set_xlim(0,20)
            ax.set_xticks(np.arange(0,21,5))
            ax.set_axisbelow(True)
            ax.grid(axis='y',color='#D9E3EA',lw=.65)
            ax.spines['top'].set_visible(False)
            ax.spines['right'].set_visible(False)
            ax.spines['left'].set_visible(False)
            ax.spines['bottom'].set_color('#BCCBD6')
            ax.tick_params(length=0,labelsize=10,pad=5,color=muted,labelcolor=muted)
            for a,b in blocks:
                ax.axvspan(a/20,min((b+1)/20,20),facecolor=band,edgecolor='none',zorder=-1)
            if i==0:
                ax.set_ylabel(('道路纵速 (km/h)','原前车净距 (m)','自车横向位置 (m)')[k],fontproperties=font(11),color=ink,labelpad=10)
        top.set_ylim(-3,66)
        top.set_yticks([0,20,40,60])
        mid.set_ylim(-.2,np.ceil(ymax/5)*5+.2)
        mid.set_yticks(np.arange(0,np.ceil(ymax/5)*5+.1,5 if ymax<=25 else 10))
        end.set_ylim(-4.2,4.2)
        end.set_yticks([-3.5,0,3.5])
        end.set_xlabel('仿真时刻 (s)',fontproperties=font(10),color=ink)
        for y in (-1.75,1.75):
            end.axhline(y,color='#899EAD',lw=1.1,ls=':')
        top.text(0,1.16,f"第 {i+1} 组    种子 {run['种子']}",transform=top.transAxes,
                 fontproperties=font(12,True),color=ink)
        top.text(0,1.035,f"低速修正 {int(sum(mode==2))} 包    "+outcome(run),transform=top.transAxes,
                 fontproperties=font(10),color=muted)
        for j,col,lw,style in ((1,blue,2.65,'-'),(0,red,1.45,(0,(4,3)))):
            case = cases[j]
            cur = case[2]
            top.plot(t,3.6*case[8],color=col,lw=lw,ls=style)
            mid.plot(t,case[7],color=col,lw=lw,ls=style)
            end.plot(t,cur['ego_y'],color=col,lw=lw,ls=style)
        top.plot(t,3.6*tr['a1_vx'],color=muted,ls=':',lw=1.7)
        for code in ('首次故障停车_s','完成超越_s'):
            if run[code] is not None:
                t0=run[code]
                v0=cases[1][8][round(t0*40)]*3.6
                top.scatter([t0],[v0],s=42,edgecolors='white',lw=.9,zorder=5,color=blue)
                top.text(t0-.4,v0+6,f"{t0:.3f} s",color=blue,ha='right' if t0>15. else 'left',fontsize=10)
    note(.047,.057,'蓝点表示自车车尾完全通过原前车车头的时刻。两线重合时可见橙蓝相间。',10)
    note(.047,.020,'净距按两车车体轮廓计算，包含并行和超越后的时段。横向位置正值向左，点线为车道分界。',10)
    buffer = io.BytesIO()
    fig.savefig(buffer,format='png',dpi=300,facecolor='white')
    output('跟车与超越.png',buffer.getvalue())
    plt.close(fig)


def outcome(row):
    if row['首次故障停车_s'] is not None:
        return '故障停车'
    if row['完成超越_s'] is not None:
        return row['路线'][-1]+'侧超越'
    if row['连续匹配至少2秒']:
        return f"持续跟车 {row['最长连续匹配0.25mps_s']:.2f} s"
    return '未完整超越'




TABLES = ('逐次指标','关键时刻','预报对齐','跟车区间','首次分叉','求解记录','同输入修正','修正区间','闭环时序','分时距误差')


def report(rows,moments,forecasts,segments,forks,qp,windows,modes,trace,errors):
    a,b=rows[:2]
    base,added=rows[::2],rows[1::2]
    assert all(r['成功']==1 and r['求解非零帧']==0 and r['最小纵速绝对值_kmh']>1 for r in rows)
    assert all(r['控制来源差帧数']==r['控制器最终求解状态差帧数']==0 for r in forks)
    assert [r['自车运动逐帧一致'] for r in forks]==[0,1,1]
    assert all(r['初次任一周车发出预测差_s'] is None for r in forks[1:])
    assert all(r['1号车前方阶段最小净距_m差']==r['1号车最小TTC_s差']==r['1号车最小THW_s差']==r['全局最小净距_m差']==0 for r in forks)
    assert [r['路线'] for r in rows]==['中']*2+['中→右']*4
    assert [r['1号车修正包数'] for r in rows]==[0,92,0,0,0,0]
    assert all(r['1号车修正包数']==r['修正时同道在后且未故障包数'] for r in rows)
    assert all(r['实际输出首点倒退']==r['3秒稳定条件前仍由原网络输出的倒退首点数'] for r in rows)
    assert all(r['完成超越_s差']==0 for r in forks[1:])
    assert [(r['时刻_s'],r['原生QP返回'],r['迭代']) for r in qp if r['分组']==ARMS[0] and r['序号']==1 and r['时刻_s'] in (5.85,8.55)]==[(5.85,1,50),(5.85,0,49),(8.55,1,50),(8.55,0,49)]
    match=[r for r in segments if r['道路纵速差绝对值上限_mps']==.25 and r['跨度_s']>=2]
    assert len(match)==2 and all(r['起始_s']==10.125 and r['末帧_s']==20 and r['跟车限速帧比例']==1 for r in match)
    direct=[r for r in forecasts if r['本次前车修正模式码']==2]
    hits=[r for r in windows if r['本帧前车修正']]
    starts=[r for r in hits if r['前车首次开启或重启']]
    assert len(starts)==10 and all(r['原网络触发倒退判据'] for r in starts)
    assert not any(r['原网络首点误差达到启动阈值'] or r['原网络超速或减速量达到启动阈值'] for r in hits)
    assert sum(r['原网络触发倒退判据'] for r in hits)==79
    assert sum(r['同输入原网络0.2至0.4秒纵向步长_m']<-1e-6 for r in hits)==2
    assert sum(r['同输入原网络0.4至0.6秒纵向步长_m']<-1e-6 for r in hits)==74
    assert sum(r['同输入原网络前3秒负增量段数'] for r in hits)==80
    assert sum(r['实际输出前3秒负增量段数'] for r in hits)==0
    assert sum(r['自适应加速度保留比例']<1 for r in hits)==29
    def mae(k):
        return np.mean([abs(r[k]) for r in direct])
    f=forks[0]
    doc=['# BR-02 急刹、跟车和超越的三组新种子复核','',
    '**两方案均成功 3/3，均有 1 组持续跟车、2 组完整超越。** 低速分支只在第 1 组跟车形成后启动。它改善了部分短时纵向预测，未改变急刹阶段最小净距、最小 TTC、求解状态或超越结果。三组中只有一次独立的低速干预试验，不能把连续的预测包当作独立试验。','',
    '比较 `lateral_only`（仅横向运动触发）和 `history_3s`（另允许低速稳定 3 s 后触发）。每种方案均使用同一六维网络、同一在线观测方式和第五章联合控制。三辆周车在本场景的实际横向速度始终为零，因此没有触发横向分支。','',
    '![三组新种子下两方案的道路纵速、车体净距和横向位置](BR02跟车与超越.png)','',
    '## 原前车减速及最小净距','',
    '每行对应一对同种子试验，表中时刻和极值在两方案相同。时刻均从仿真起点计，距离单位 m，时间单位 s。斜杠后为极值发生时刻。','',
    '| 运行编号 | 实际种子 | 前车初速 km/h | 首次可见降速 → 降至 7.2 km/h | 首次前车应急制动 | 原前车最小 TTC / 时刻 | 最小 THW / 时刻 | 前方阶段最小净距 / 时刻 | 全程所有车最小净距 / 时刻 / 车号 |',
    '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in base:
        doc.append(f"| {r['实际运行编号']} | {r['种子']} | {r['前车初速_kmh']:.2f} | {r['前车25ms首降速_s']:.3f} → {r['前车降至7.2kmh_s']:.3f} | {r['自车前车应急制动首次_s']:.3f} | {r['1号车最小TTC_s']:.3f} / {r['最小TTC时刻_s']:.3f} | {r['1号车最小THW_s']:.3f} / {r['最小THW时刻_s']:.3f} | {r['1号车前方阶段最小净距_m']:.3f} / {r['前方阶段最小净距时刻_s']:.3f} | {r['全局最小净距_m']:.3f} / {r['全局最近时刻_s']:.3f} / {r['全局最近车号']} |")
    doc+=['',
    '前车 1 号以 5 m/s² 制动，随后持续以 2 m/s 行驶。按设定触发时刻与 5 ms 积分步长重建的速度与 25 ms 轨迹逐帧吻合。第 1 组首次降速在积分时刻 2.985 s，轨迹首次记录在 3.000 s。该组原前车最小 TTC 和 THW 发生在前车已匀速、自车再次接近时。第 2、3 组全程最近均发生在并行阶段，不能用该距离代表跟车间距。','',
    '## 为什么一组跟车、两组超越','',
    '第 1 组在 8 s 的原前车净距已缩至 4.989 m，另两组仍有 8.371、8.301 m。第 1 组在 8.625 s 以 16.07 km/h 接近 7.2 km/h 的前车，净距 3.291 m，触发第二次前车应急制动，TTC 低于 2 s 累计 1.050 s。9.175 s 两车距离最小，9.200 s 开始释放制动，9.475 s 恢复跟车限速。规划末点 y 从 9.0 s 的 +2.37 m 收回至 9.5 s 的 +1.50 m，自车中心始终在中车道。','',
    '另两组在 5.500 s 均进入 0.500 s 规划应急制动，没有第二次前车应急制动。9.0 s 规划末点已位于右侧，随后自车越过车道线并完成超越。各组出现这些差异时，低速分支均尚未介入。根据已有日志只能确定时序，无法把种子间的差异归因于单个初始参数。','',
    '| 运行编号 | 9 s 规划末点 y / m | 自车中心出中道 s | 开始并行 s | 完整超越 s | 终点自车领先 m | 终速 km/h |',
    '|---|---:|---:|---:|---:|---:|---:|']
    for r in base[1:]:
        doc.append(f"| {r['实际运行编号']} | {r['9秒规划末点横坐标y_m']:.3f} | {r['首次跨出中车道_s']:.3f} | {r['开始并行_s']:.3f} | {r['完成超越_s']:.3f} | {-r['终点前车中心纵差_m']:.3f} | {r['终点纵速_kmh']:.2f} |")
    doc+=['',
    '终点领先量按两车中心计算。完整超越要求自车车尾在道路纵向上越过前车车头，另复核该关系保持到终点。','',
    '## 70689 的低速稳定性','',
    '前车已降到 2 m/s 后，要求自车中心在中道、投影纵距为正、采用常规 MPC 或跟车限速且求解成功。道路纵速差绝对值 ≤ 0.25 m/s 连续至少 2 s 记为持续跟车。两方案均从 10.125 s 保持到 20 s，持续 9.875 s，396 帧均为跟车限速。速度差门限改为 0.10 或 0.50 m/s，最长时长分别为 7.500 和 10.525 s。','',
    '| 方案 | 区间平均速度 km/h | 平均纵距 m | 纵距范围 m | 末帧纵距 m | 速差 RMS m/s | 纵向加速度 RMS m/s² | 最后 5 s 最大绝对速差 m/s | 最后 5 s 纵距极差 m |',
    '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for name,r,s in zip(('仅横向','加低速'),(a,b),match):
        doc.append(f"| {name} | {s['平均自车道路纵速_kmh']:.3f} | {s['平均投影纵距_m']:.3f} | {s['最小投影纵距_m']:.3f}–{s['最大投影纵距_m']:.3f} | {s['末帧投影纵距_m']:.3f} | {s['纵速差均方根_mps']:.4f} | {s['自车纵向加速度均方根_mps2']:.4f} | {r['最后5秒最大绝对速差_mps']:.4f} | {r['最后5秒投影纵距极差_m']:.4f} |")
    doc+=['',
    '增加分支后，平均纵距增加 2.46 cm，速差与加速度 RMS 略增。按[跟车监督器](../p2_matrix_1216/frozen/cpp_port/src/brake_supervisor.hpp)中固定项与时距项，2 m/s 时的间距参考为 2 + 0.8 × 2 = 3.6 m。两个方案的实测跟车距离都小于该参考。速度匹配并不代表达到了参考间距。','',
    '## 低速分支何时起作用','',
    '按[策略](../mgs_adaptive_s42/policy.py)和[消融入口](../mgs_adaptive_s42/ablate.py)逐包复算。前车速度 ≤ 4 m/s、短窗 0.6 s 极差 ≤ 0.2 m/s、近 0.2 s 平均加速度绝对值 ≤ 0.5 m/s²，并要求含当前帧的 3 s 共 61 帧速度极差 ≤ 0.2 m/s。异常分数达到 1 才启动，同分支持续时阈值降至 0.5。','',
    '| 运行编号 | 首次满足速度条件 s | 此后最高异常分数 | 首次修正 s | 修正区间 | 修正包数 / 341 | 首点倒退包数 | 前 3 s 负增量段数，仅横向 → 加低速 |',
    '|---|---:|---:|---:|---:|---:|---:|---:|']
    for u,r in zip(base,added):
        t0=r['1号车首次修正_s']
        first='—' if t0 is None else f'{t0:.3f}'
        doc.append(f"| {r['实际运行编号']} | {r['第一次满足3秒低速稳定_s']:.3f} | {r['满足3秒稳定后最大异常分值']:.3f} | {first} | {r['修正区间数']} | {r['1号车修正包数']} | {r['实际输出首点倒退']} | {u['实际输出前3秒负增量段数']} → {r['实际输出前3秒负增量段数']} |")
    doc+=['',
    '原前车从 3 s 开始每 50 ms 预测一次。低速分支修改 92/1023 个前车预测包，全部来自 70689 且自车均处于同道跟车。另两组在稳定后未达到启动分数，两方案的预测与自车运动逐帧一致。两种方案均有 55 包首点纵向倒退，全部发生在 3 s 稳定条件成立前。对 70689 在加低速方案下保留的同一网络输出，当前至未来 3 s 的 15 个区间内，负纵向增量总计 450 段，修正后剩 370 段。仅横向方案为 428 段，后期观测已随闭环改变。','',
    '具体到这 92 包，10 次启动均由未来区间倒退触发。79 包满足倒退判据，其余 13 包在较低阈值下延续修正，另有 29 包在拟合后压缩了加速度。修正消除的 80 段负增量中，2 段位于起报后 0.2–0.4 s，74 段位于 0.4–0.6 s。因此低速分支实际修复了短期预测的局部倒退，但没有覆盖前车刚结束急刹时的首点倒退。','',
    '### 原前车纵向位置平均绝对误差','',
    '表中单位 m。按加低速方案的触发时刻挑选共同起报点。仅横向列来自另一场实测闭环，原网络与修正后列来自同一闭环的同一输入。去掉没有未来真值的尾部，非 0.2 s 整倍数时距用邻近预测点线性插值。','',
    '| 时距 s | 有真值的修正包 | 仅横向 | 加低速同输入原网络 | 修正后 | 同输入差值 | 全部有真值包 | 全部仅横向 | 全部加低速 |',
    '|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    pooled={(r['范围'],r['预测时距_s']):r for r in errors if r['序号']=='合计'}
    for h in (.2,1.25,3.,3.05,5.):
        x=pooled['低速分支修正的起报',h]
        y=pooled['全部起报',h]
        doc.append(f"| {h:g} | {x['有真值数']} | {x['仅横向触发纵向MAE_m']:.4f} | {x['加低速同输入原值纵向MAE_m']:.4f} | {x['加低速实际输出纵向MAE_m']:.4f} | {x['同输入修正后减原值_MAE_m']:+.4f} | {y['有真值数']} | {y['仅横向触发纵向MAE_m']:.4f} | {y['加低速实际输出纵向MAE_m']:.4f} |")
    doc+=['',
    f"修正时刻的 0.2、1.25 和 3 s 终点误差下降，5 s 终点误差上升。单查已写入规划日志且可对齐真值的 {len(direct)} 次修正，1.25 s 纵向 MAE 由 {mae('修正前同输入1.25秒纵向误差_m'):.4f} 降到 {mae('前车1.25秒纵向误差_m'):.4f} m。全体起报的改善很小，前车刚转恒速但 3 s 历史尚不稳定时共 179 包，两方案在 1.25 s 的 MAE 均为 2.069 m。5 s 仅作预测诊断，MPC 窗口为 1.25 s。",'',
    '### 从预测到控制','',
    f"70689 在 {f['初次1号车发出预测差_s']:.3f} s 首次发出不同预测。按已存规划点 0.1 mm 差异门限，{f['首个规划轨迹差0.1mm_s']:.3f} s 首次出现不同规划，{f['首个执行差_s']:.3f} s 首次记录转角及左前轮力矩差，{f['首个自车纵速差_s']:.3f} s 的自车纵速、观测和原网络预测开始不同。全程最大纵速差 {f['全时段最大自车纵速差_mps']:.4f} m/s、最大横位差 {f['全时段最大自车横位差_m']:.4f} m，行程 {a['行程_m']:.3f} → {b['行程_m']:.3f} m。三组的控制来源和帧最终求解状态均未改变。",'',
    '第 1 组两方案都在 5.850 和 8.550 s 出现原生 QP 首次返回码 1、迭代 50 次，重试 49 次迭代后返回 0。两次均早于低速修正。第 2、3 组无重试。所有试验均无碰撞、越界、故障停车或提前终止，最终非零求解帧数为 0。试验成功条件不要求超越。','',
    '## 复核方式','',
    '在当前目录执行 `python -B brake.py --check`，只读核对六次归档的哈希、[种子](seed_audit.json)、[配置](manifest.json)、模式判定、修正轨迹积分、规划记录以及下列输出。去掉 `--check` 可重建。','',
    '车体净距按[有向包围盒](../p2_matrix_1216/geometry_audit.py)估算。投影纵距按前车后沿与自车前沿在道路纵轴的坐标差计算。前方筛选要求原前车中心纵差为正、横向偏差小于两车半宽之和加 0.3 m。TTC 使用扣除两车半长的纵距与正接近速度，THW 使用该纵距与自车道路纵速。前方筛选与车道中心越线的时刻可以不同。','',
    ' · '.join(f'[{name}](BR02{name}.csv)' for name in TABLES),'']
    return '\n'.join(doc)


if __name__=='__main__':
    if not __debug__ or sys.argv[1:] not in ([],['--check']):
        raise ValueError('Use python -B brake.py [--check]')
    tables,records=collect()
    document=report(*tables)
    assert len(tables)==len(TABLES)
    for name,rows in zip(TABLES,tables):
        output(name+'.csv',rows,bom=True)
    figure(records)
    output('急刹分析.md',document)
    print('BR-02', 'checked' if '--check' in sys.argv else 'written', dict(zip(TABLES,map(len,tables))))
