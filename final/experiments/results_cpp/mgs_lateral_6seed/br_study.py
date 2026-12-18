# -*- coding: utf-8 -*-
"""Six-seed BR-02 comparison from archived trajectories. Run python -B br_study.py [--check]."""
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
ARMS = ('ch3only','ch4only','joint_k2')
LABELS = ('第三章','第四章','第五章')
RUNS = (1,2,3,70689,54101,23332)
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



def inspect(item,details,predictions,segments,qp,series_out):
    d=Path(item['path'])
    run,arm=item['run_id'],item['arm']
    label=LABELS[ARMS.index(arm)]
    stamp = load(d/'verified.json')
    for file,expected in stamp.get('hashes',stamp.get('files')).items():
        assert hashlib.sha256((d/file).read_bytes()).hexdigest()==expected,(d,file)
    cfg = load(d/'scenario.json')
    assert cfg['seed']==stamp['seed']==item['seed']
    assert cfg['case']==stamp['case']==f'CH5_BR-02_{arm}_run{run}'
    assert not cfg['scheduled_oracle'] and cfg['method']==arm and cfg['safety_stage']==3
    assert stamp['intervention']=='lateral_only' and stamp['modes']==[1023,0,0]
    assert (cfg['planner_mode'],cfg['controller_mask'])==((0,1),(2,5),(0,5))[ARMS.index(arm)]
    strict=arm!='ch3only'
    if strict:
        assert cfg['qp_require_native_success'] and cfg['follow_headway_s']==.8 and cfg['follow_low_speed_mps']==4
    else:
        assert not cfg.get('qp_require_native_success',False)
    tr = geo.read_trace(d)
    with (d/'metrics_ch5kernel_carsim.csv').open(encoding='utf-8-sig') as f:
        metrics, = csv.DictReader(f)
    assert metrics['name']==cfg['case']
    g,_,_,_,events,br = geo.inspect(d,'BR-02',run,arm)
    n,bad = int(metrics['solver_attempts']),int(metrics['solver_nonzero'])
    assert stamp['success']==g['success']==int(not (g['collision'] or g['offroad'] or g['fault_stop_frames'] or int(metrics['stopped_early']))
                                             and n>0 and bad/n<.05)
    t,v,vl = tr['t'],tr['ego_vx'],tr['a1_vx']
    assert len(t)==801 and np.allclose(t,np.arange(801)*.025)
    code = tr['control_source'].astype(int)
    status = tr['solver_status'].astype(int)
    calls = [ln.split() for ln in (d/'run.log').read_text(errors='replace').splitlines() if ln.startswith('[RP_QP] ')]
    assert calls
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
    key = {'运行编号':run,'种子':cfg['seed'],'章节':label,'方法':arm,'复用归档':int(item['reuse']),'实验名':cfg['case']}
    point = {}
    plans = {}
    raw = np.load(d/'neural_xy.npy',allow_pickle=False)
    accel = np.load(d/'accel.npy',allow_pickle=False)
    with np.load(d/'raw5s.npz',allow_pickle=False) as h:
        projected = h['xy']
        obs,code_xy = h['state'],h['code']
        assert (code_xy[60:,:3]==1).all() and (code_xy==1).sum()==1023
        assert np.array_equal(projected[code_xy==1],raw[code_xy==1])
        assert (obs[:,1:4,4]==0.).all()
        assert np.allclose(h['times'],t[::2])
        mode = np.load(d/'mode.npy',allow_pickle=False)
    assert not mode.any() and np.isnan(accel).all()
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
            if model_data:
                assert np.max(abs(pred[8::8]-projected[ix,0,:6]))<1e-5
                assert abs(pred[50,0]-(.75*projected[ix,0,5,0]+.25*projected[ix,0,6,0]))<1e-5
            predictions.append({**key,'起报_s':t[k],'前车速度_mps':vl[k],'自车速度_kmh':3.6*v[k],
                '前车净距_m':gap[k],'前车预测模式':'冷启动匀速' if k<120
                    else '六维网络',
                '本次前车修正模式码':int(mode[ix,0]) if model_data else None,
                '前车0.2秒纵向误差_m':pred[8,0]-car.x[k+8],
                '前车1.25秒预测x_m':pred[50,0],'前车1.25秒真值x_m':car.x[k+50],
                '前车1.25秒纵向误差_m':ex,'前车1.25秒横向误差_m':pred[50,1]-car.y[k+50],
                '当前规划末点y_m':view['plan'][-1][1],'规划状态':int(tr['plan_status'][k]),'控制来源':SOURCES[code[k]]})
    assert list(plans)==list(range(0,801,4))
    assert np.allclose(t[::2],np.arange(401)/20)
    early = [point[k] for k in range(120,177,4)]
    changed = {0:['起点'],ke:['前车降至目标速度'],strong:['自车首次达到−3 m/s²'],
               120:['3秒复核'],320:['8秒复核'],400:['10秒复核'],600:['15秒复核'],800:['终点']}
    def note(k,what):
        changed.setdefault(int(k),[]).append(what)
    note(k0,'前车首次可见降速')
    for sec in (5.5,6,7,8.5,9,9.5,11,12,13,14,16,18):
        note(round(40*sec),'定时复核')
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
        '最小TTC时接近速度_mps':closing[danger],'最小TTC时TTC公式纵距_m':dist[danger],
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
    rec['前车应急制动各次起点_s']=' | '.join(f'{t[left]:.3f}' for left,_ in intervals(code==2))
    rec['前车已恒速后应急制动次数']=sum(lo>=ke for lo,hi in intervals(code==2))
    later = [(lo,hi) for lo,hi in intervals(code==2) if lo>=ke]
    second = later[0][0] if later else None
    first_bad_qp = next((float(c[1]) for c in calls if int(c[3]) or int(c[4])),None)
    rec.update({'前车已恒速后首个前车应急起点_s':t[second] if second else None,
                '原生首次异常_s':first_bad_qp,'故障帧车体纵速_kmh':None,
                '故障帧前车净距_m':None,'故障帧规划状态':None,'故障前含应急最长速度匹配跨度_s':None,
                '应急后恢复求解_s':None,'恢复成功帧数至故障或终点':None})
    end = round(fault*40) if fault is not None else len(t)
    if later:
        restart = int(np.flatnonzero((status!=-100) & (t>=t[second]))[0])
        rec['应急后恢复求解_s'] = t[restart]
        rec['恢复成功帧数至故障或终点'] = np.sum(status[restart:end]==0)
    if fault is not None:
        assert status[end]==4 and np.all(status[end+1:]==-100)
        assert (tr['control_fault'][end:]==4).all() and (tr['control_fault'][:end]==0).all()
        rec['故障帧车体纵速_kmh'] = v[end]*3.6
        rec['故障帧前车净距_m'] = gap[end]
        rec['故障帧规划状态'] = int(tr['plan_status'][end])
        rec['故障前含应急最长速度匹配跨度_s'] = max(((hi-lo)/40 for lo,hi in
            intervals(abs(closing[ke:end])<=.25)),default=0.)
    jerk=np.diff(ax)*40
    rec['前8秒纵向jerk有效值_mps3']=np.mean(jerk[:320]**2)**.5
    rec['前8秒均速_kmh']=np.mean(v[:321])*3.6
    rec['前8秒行程_m']=ego.x[320]-ego.x[0]
    brake_intervals=intervals(code==2)
    rec['首次前车应急制动持续_s']=(brake_intervals[0][1]-brake_intervals[0][0]+1)*.025
    rec['首次前车制动释放_s']=geo.first(t,code==5)
    rec['前8秒应急制动次数']=sum(lo<320 for lo,hi in intervals(code==2))
    rec['前8秒最大减速度_mps2']=-ax[:321].min()
    rec['前8秒原前车最小TTC_s']=ttc[:321].min()
    rec['前8秒原前车最小THW_s']=thw[:321].min()
    rec['前8秒原前车TTC低于2秒时长_s']=float(np.sum(ttc[:320]<2)/40)
    rec['8秒后行程_m']=ego.x[-1]-ego.x[320]
    rec['纵向jerk复算_mps3']=np.mean(jerk**2)**.5
    rec['纵向jerk峰值时刻_s']=t[abs(jerk).argmax()]
    rec['纵向jerk绝对峰值_mps3']=abs(jerk).max()
    assert abs(rec['纵向jerk复算_mps3']-g['jerk_rms'])<.1
    assert not g['bg_hit']
    assert abs(duration(ttc<2)-g['tet_s'])<1.e-6
    assert not fault or fault>8.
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
            assert (status[p]==0)==(int(series[-1][3])==0 and (int(series[-1][4])==0 or not strict))
            if len(series)==1 and status[p]==0 and int(series[-1][4])==0 and (p==0 or status[p-1]!=-100) and not (fault and fault-.25<=t[p]<fault):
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
    rec.update({'最小路缘余量_m':g['minimum_edge_m'],'1号车TTC低于2.5秒时长_s':br['lead_front_tet_2p5_s'],
                '规划切换次数':g['plan_switches'],'峰值转角_deg':g['delta_max_deg'],
                '峰值横向加速度_mps2':float(metrics['ay_max']),'控制步耗时P95_ms':float(metrics['ctrl_ms_p95']),
                '控制超25ms帧':int(metrics['ctrl_over_25ms_frames']),'全局TET_s':g['tet_s'],
                '完整超越':int(br['lead_pass_complete_s'] is not None),
                '终点仍持续跟车':int(follow['最长匹配末帧仍在终点'] and follow['连续匹配至少2秒']),
                '故障停车':int(fault is not None),'末帧驻车保持':int(tr['parking_hold'][-1]!=0),
                '1号车最近时并行':br['lead_gap_parallel'],'1号车并行最小净距_m':br['lead_parallel_gap_m'],
                '前车首次可见降速时净距_m':gap[k0],'前车首次可见降速时本车纵速_kmh':v[k0]*3.6,
                '8秒前车净距_m':gap[320],'10秒前车净距_m':gap[400],
                '起始前车净距_m':gap[0],'原生QP非零但本帧成功未重试帧':sum(int(c[4])!=0 and int(c[3])==0 for c in calls) if not strict else 0,
                '20秒自车道路纵速_kmh':speed[-1]*3.6,'前车至7.2时自车道路纵速_kmh':speed[ke]*3.6})
    for sec in (5.5,6,8,9,9.5,10,11,12,14):
        rec[f'{sec:g}秒规划末点y_m']=plans[round(40*sec)][-1,1]
    for k in range(len(t)):
        series_out.append({**key,'时刻_s':t[k],'自车道路纵速_kmh':speed[k]*3.6,'前车纵速_kmh':3.6*vl[k],
            '自车横位_m':ego.y[k],'原前车中心纵差_m':dx[k],'原前车投影纵距_m':road[k],
            '原前车车体净距_m':gap[k],'自车加速度_mps2':ax[k], '自车纵向位置_m':ego.x[k],
            '规划末点y_m':plans[k][-1,1] if k in plans else None,'自车道路纵速差_mps':closing[k],
            '前车TTC_s':ttc[k] if np.isfinite(ttc[k]) else None,'前车THW_s':thw[k] if np.isfinite(thw[k]) else None,
            '控制来源':SOURCES[code[k]],'控制器求解状态':status[k],'规划状态':int(tr['plan_status'][k]),
            '前车最新包起报_s':t[2*(k//2)],'前车最新包模式':int(mode[k//2,0]),
            '左前轮力矩_Nm':tr['T_fl'][k],'转角_rad':tr['delta_rad'][k]})
    return rec,g['actor_history_sha256'],tr,cfg,plans,(obs,raw,code_xy==1),road,gap,speed


def onset(mask):
    a = np.flatnonzero(mask)
    return int(a[0]) if len(a) else None


def compare(cases,left,right,key):
    a,xy,valid = cases[left][5]
    b,z,other = cases[right][5]
    old,new = cases[left][2],cases[right][2]
    L,R = cases[left][4],cases[right][4]
    assert np.array_equal(valid,other) and np.array_equal(a[:,1:],b[:,1:])
    ts = lambda j: None if j is None else j/20
    seconds = lambda k: None if k is None else k/40
    inp = onset((abs(a-b)>1.e-7).any((1,2)))
    corrected = onset((abs(z-xy)>1e-7).any((1,2,3)))
    kept = slice(None,inp)
    assert np.allclose(xy[kept][valid[kept]],z[kept][valid[kept]],rtol=0,atol=1e-7)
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
           '首个观测输入差过1e-7_s':ts(inp),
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
                                             if j is not None and j>=60 and j+25<len(a) else None)
    return row




MEASURES = ('成功','碰撞','越界','故障停车','故障停车时长_s','完整超越','终点仍持续跟车','最长连续匹配0.25mps_s',
    '全局最小净距_m','全局最小TTC_s','全局最小THW_s','全局TET_s','1号车前方阶段最小净距_m',
    '1号车制动段最小净距_m','1号车全程最小净距_m','1号车前8秒最小净距_m','前8秒原前车最小TTC_s',
    '前8秒原前车最小THW_s','前8秒原前车TTC低于2秒时长_s','2号车最小净距_m','3号车最小净距_m',
    '前车应急制动次数','前8秒应急制动次数','首次前车应急制动持续_s','前车至7.2时自车道路纵速_kmh','前车应急制动时长_s','规划制动时长_s','峰值减速度_mps2',
    '纵向jerk有效值_mps3','前8秒纵向jerk有效值_mps3','峰值转角_deg','峰值横向加速度_mps2','最小路缘余量_m',
    '均速_kmh','行程_m','终点纵速_kmh','前8秒均速_kmh','前8秒行程_m','8秒后行程_m','规划切换次数',
    '有效求解帧','求解非零帧','原生QP非零次数','二次重试帧','控制步耗时P95_ms','控制超25ms帧',
    '3至4点4秒前车1.25秒纵向平均绝对误差_m','5点7至10秒前车1.25秒纵向平均绝对误差_m')

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inputs():
    head = load(HERE/'manifest.json')
    assert head['index']==sha(HERE/'index.json') and head['cases']==sha(HERE/'cases.json')
    assert head['launcher']==sha(HERE/'run_six.py')
    cases=load(HERE/'cases.json')
    index=load(HERE/'index.json')
    selected=[r for r in index if r['scene']=='BR-02']
    assert len(selected)==18 and list(RUNS)==head['ids'] and list(ARMS)==head['arms']
    assert head['intervention']=='lateral_only'
    checks=[]
    for order,run in enumerate(RUNS,1):
        group=[]
        h=2166136261
        for n in f'BR-02/{run}'.encode('ascii'):
            h=((h^n)*16777619)&0xffffffff
        for arm in ARMS:
            it,=[r for r in selected if r['run_id']==run and r['arm']==arm]
            assert it['i']==order and it['seed']==h and it['reuse']==(arm==ARMS[-1])
            d=Path(it['path'])
            v=load(d/'verified.json')
            if it['reuse']:
                assert sha(d/'verified.json')==it['archive_sha256']
            else:
                assert v['launcher']==head['launcher'] and v['run_id']==run
            assert v['runner']==head['original_runner' if it['reuse'] and order<4 else 'runner']
            assert v['checkpoint']==head['model']
            assert all(v[k]==head[k] for k in ('adapter','projection','policy','service','intervention'))
            assert load(d/'scenario.json')==cases[it['case']]
            assert load(d/'finished.json')['returncode']==0
            group.append(it)
        checks.append(group)
    return checks


def collect():
    rows,moments,forecasts,segments,forks,qp,trace,pairs=[],[],[],[],[],[],[],[]
    records=[]
    for items in inputs():
        cases = [inspect(item,moments,forecasts,segments,qp,trace) for item in items]
        assert len(set(case[1] for case in cases))==1
        for name in ('actors','seed','ego_v0_mps','mu','duration_s','desired_speed_mps','input_profile'):
            assert all(case[3][name]==cases[0][3][name] for case in cases)
        k={'运行编号':items[0]['run_id'],'种子':items[0]['seed']}
        for ix in (0,1):
            forks.append(compare(cases,ix,2,k))
            a,b=cases[ix][0],cases[2][0]
            d={**k,'基准':a['章节'],'对照':b['章节'],'基准最近车号':a['全局最近车号'],'第五章最近车号':b['全局最近车号'],
               '基准最近时刻_s':a['全局最近时刻_s'],'第五章最近时刻_s':b['全局最近时刻_s'],
               '基准故障起点_s':a['首次故障停车_s'],'第五章完成超越_s':b['完成超越_s']}
            for col in MEASURES:
                d['基准'+col]=a[col]
                d['第五章'+col]=b[col]
                d['差值'+col]=b[col]-a[col]
            d['历史G5_1对第四章']=int(d['差值碰撞']<=0 and d['差值全局最小净距_m']>=-.3
                                  and d['差值全局最小TTC_s']>=-.2) if ix==1 else None
            pairs.append(d)
        rows.extend(c[0] for c in cases)
        records.append(cases)
    summary=[]
    for col in MEASURES:
        x=np.array([a[col] for a in rows],float).reshape(6,3)
        assert np.isfinite(x).all()
        row={'指标':col}
        for j,chapter in enumerate(LABELS):
            row[chapter+'均值']=x[:,j].mean()
            row[chapter+'最小']=x[:,j].min()
            row[chapter+'最大']=x[:,j].max()
        for j in range(2):
            name='第五章减'+LABELS[j]
            avg=x[:,j].mean()
            diff=x[:,2]-x[:,j]
            row[name+'均差']=diff.mean()
            row[name+'中位差']=np.median(diff)
            row[name+'均值相对差_pct']=diff.mean()/avg*100 if avg>.01 and col not in MEASURES[:4] else None
            row[name+'正差次数']=int((diff>1.e-8).sum())
            row[name+'负差次数']=int((diff< -1.e-8).sum())
            row[name+'相等次数']=6-row[name+'正差次数']-row[name+'负差次数']
        summary.append(row)
    return (rows,summary,pairs,moments,forecasts,segments,forks,qp,trace),records


def figure(records):
    """One row per seed. Marks distinguish fault onset and completed overtaking."""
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
    ink,muted='#142F45','#50687A'
    blue,orange,teal='#175DA4','#B35327','#168074'
    colors=[orange,teal,blue]
    styles=[(0,(3,2)),(0,(5,2,1.5,2)),'-']
    weights=[1.6,1.65,2.05]
    fig,axes = plt.subplots(6,3,figsize=(15.8,12.6),sharex=True,sharey='col')
    fig.subplots_adjust(left=.170,right=.974,bottom=.119,top=.824,hspace=.225,wspace=.145)
    def note(x,y,s,size=10,c=muted,bold=False):
        fig.text(x,y,s,color=c,fontproperties=font(size,bold),ha='left')
    note(.04,.945,'BR-02   |   六组急刹后的制动、跟车与超越',20,ink,True)
    note(.04,.908,'每行对应同一组初始条件。浅灰区表示原前车减速的时间，速度图中的灰点线为原前车速度。',11)
    leg=[Line2D([],[],color=colors[i],lw=weights[i],ls=styles[i]) for i in range(3)]
    leg.append(Line2D([],[],color=ink,marker='X',ls='',markersize=8))
    leg.append(Line2D([],[],color=blue,marker='o',ls='',markersize=7))
    fig.legend(leg,['第三章单独','第四章单独','第五章联合','故障停车开始','完整超越'],
               loc='upper right',bbox_to_anchor=(.983,.975),prop=font(11),frameon=False,
               ncol=3,columnspacing=1.45,handlelength=2.6)
    for k,name in enumerate(('自车道路纵速  (km/h)','与原前车的车体净距  (m)','自车横向位置  (m)')):
        axes[0,k].set_title(name,fontproperties=font(12,True),pad=16,color=ink)
    for i,cases in enumerate(records):
        row=axes[i]
        run=cases[2][0]
        tr=cases[2][2]
        t=tr['t']
        bbox=row[0].get_position()
        center=.5*(bbox.y0+bbox.y1)
        note(.04,center+.023,f"编号 {run['运行编号']}",12,ink,True)
        note(.04,center-.003,f"种子 {run['种子']}",9.6)
        note(.04,center-.03,'联合'+(f"右超 {run['完成超越_s']:.3f} s" if run['完整超越'] else f"跟车 {run['最长连续匹配0.25mps_s']:.3f} s"),10,blue)
        for k,ax in enumerate(row):
            ax.set_xlim(0,20)
            ax.set_xticks(np.arange(0,21,5))
            ax.set_axisbelow(True)
            ax.grid(axis='y',color='#D9E3EA',lw=.65)
            for spine in ('top','right','left'):
                ax.spines[spine].set_visible(False)
            ax.spines['bottom'].set_color('#BCCBD6')
            ax.tick_params(length=0,labelsize=9.5,pad=4,labelcolor=muted)
            ax.axvspan(run['前车25ms首降速_s'],run['前车降至7.2kmh_s'],facecolor='#EBEFF4',edgecolor='none',zorder=-1)
            if i==5:
                ax.set_xlabel('仿真时刻  (s)',fontproperties=font(10),color=ink)
        row[0].set_ylim(-4.,65.)
        row[0].set_yticks([0,20,40,60])
        row[1].set_ylim(-.7,27.)
        row[1].set_yticks([0,8,16,24])
        row[2].set_ylim(-4.15,1.45)
        row[2].set_yticks([-3.5,-1.75,0])
        row[2].axhline(-1.75,color='#879DAD',ls=':',lw=1.3)
        for j in (2,1,0):
            case=cases[j]
            cur=case[2]
            series=(3.6*case[8],case[7],cur['ego_y'])
            assert min(series[1])>=0 and max(series[1])<27 and max(series[2])<1.45 and min(series[2])>-4.15
            for k,ax in enumerate(row):
                ax.plot(t,series[k],color=colors[j],lw=weights[j],ls=styles[j])
            for code,col,symbol in (('首次故障停车_s',0,'X'),('完成超越_s',2,'o')):
                t0=case[0][code]
                if t0 is not None:
                    row[col].scatter([t0],[series[col][round(t0*40)]],marker=symbol,s=58,edgecolors='white',
                                     lw=.85,zorder=8,color=colors[j])
        row[0].plot(t,3.6*tr['a1_vx'],color='#6C727B',ls=':',lw=1.45)
    note(.04,.043,'中列包含换道并行时段。右列横向位置负值向右，−1.75 m 为中、右车道分界。跟车标注为速度差不超过 0.25 m/s 的最长有效跟车时长。',10)
    note(.04,.016,'故障标记位于进入保护停车的首帧。超越标记位于自车车尾通过原前车车头的首帧。',10)
    buffer=io.BytesIO()
    fig.savefig(buffer,format='png',dpi=300,facecolor='white')
    output('六种子时序.png',buffer.getvalue())
    plt.close(fig)


TABLES=('逐次指标','配对汇总','逐种子差距','关键时刻','前车预测','持续跟车','首次分叉','求解与重试','逐帧轨迹')


def report(rows,summary,pairs,moments,forecasts,segments,forks,qp,trace):
    a,b,c=(rows[i::3] for i in range(3))
    assert all(len(v)==6 for v in (a,b,c))
    assert [sum(r['成功'] for r in v) for v in (a,b,c)]==[0,3,6]
    assert not any(r['碰撞'] or r['越界'] or r['提前终止'] for r in rows)
    assert all(r['成功']+r['故障停车']==1 for r in rows)
    assert all(r['完整超越']+r['终点仍持续跟车']==r['成功'] for r in rows)
    assert all(r['末帧驻车保持']==r['故障停车'] for r in rows)
    assert all(r['路线']=='中' for r in a+b)
    assert [r['运行编号'] for r in c if r['路线']=='中→右']==[1,3,54101,23332]
    assert all(r['全局最近车号']==(1 if r['完整超越'] else 2) for r in rows)
    assert all(r['1号车最近时并行']==r['完整超越'] for r in rows)
    assert all(u['自车前车应急制动首次_s']==w['自车前车应急制动首次_s'] for u,w in zip(a,c))
    assert all(f['首个执行差_s']==f['首个控制来源差_s']==r['首次前车制动释放_s']<f['初次1号车发出预测差_s'] for r,f in zip(a,forks[::2]))
    assert all(r['首次故障停车_s']>8. for r in rows if r['故障停车'])
    assert all(r['故障帧各次求解状态与迭代'].startswith('4/2/') for r in a)
    assert sum(r['原生QP非零但本帧成功未重试帧'] for r in a)==1744
    assert sum(r['原生QP非零次数'] for r in a)==sum(r['原生QP尝试次数'] for r in a)==1750
    assert sum(r['二次重试帧'] for r in c)==3
    assert [r['运行编号'] for r in pairs if r['历史G5_1对第四章']==0]==[2]
    assert [r['运行编号'] for r in b if r['故障停车']]==[1,2,70689]
    f={r['指标']:r for r in summary}
    def fmt(x):
        return '—' if x is None else f'{x:.3f}'
    text=['# BR-02 六组配对试验中的急刹、跟车和超越','',
    '**第五章 6/6 成功，第三章 0/6，第四章 3/6。** 18 次均跑满 20 s，均无碰撞或越界。9 次未成功都在急刹后低速求解失败，进入故障停车。第五章 4 次完成右侧超越，另外 2 次保持同道跟车。故障停车和正常跟车分开统计。','',
    '相对第三章，第五章六次最小 TTC 都上升，低于 2 s 的累计时长都缩短，纵向加加速度均方根都降低。全程最小净距均值反而减小 5.62 cm。第三章最近对象始终是左侧 2 号车，第五章四次超越时最近对象变为与自车并行的原前车。','',
    '## 同种子均值与差距','',
    '原前车为 1 号车。每列取相同六个种子的算术均值，含故障停车后的完整轨迹。差值均为第五章减对照。最后一列按两章均值之差除以第三章均值计算。','',
    '| 指标 | 第三章 | 第四章 | 第五章 | 五减三 | 五减四 | 相对第三章 |',
    '|---|---:|---:|---:|---:|---:|---:|']
    for k,label in [('全局最小净距_m','所有车最小净距 m'),('1号车前方阶段最小净距_m','原前车在前方时最小净距 m'),
            ('1号车全程最小净距_m','原前车全程最小净距 m'),('1号车制动段最小净距_m','原前车减速期间最小净距 m'),
            ('全局最小TTC_s','最小 TTC s'),('全局最小THW_s','最小 THW s'),('全局TET_s','TTC 低于 2 s 的累计时长 s'),
            ('前车应急制动次数','前车应急制动次数'),('峰值减速度_mps2','峰值减速度 m/s²'),
            ('纵向jerk有效值_mps3','纵向加加速度 RMS m/s³'),('峰值横向加速度_mps2','峰值横向加速度 m/s²'),
            ('峰值转角_deg','峰值转角 °'),('最小路缘余量_m','最小路缘余量 m'),('均速_kmh','均速 km/h'),
            ('行程_m','20 s 纵向行程 m'),('故障停车时长_s','故障停车时长 s')]:
        h=f[k]
        text.append(f"| {label} | {h['第三章均值']:.3f} | {h['第四章均值']:.3f} | {h['第五章均值']:.3f} | {h['第五章减第三章均差']:+.3f} | {h['第五章减第四章均差']:+.3f} | {h['第五章减第三章均值相对差_pct']:+.2f}% |")
    text+=['',
    '原前车在前方时的最小净距平均增加 0.404 m，但只在 4/6 次上升。编号 70689 和 54101 分别下降 0.384、0.056 m。单独比较左侧 2 号车，第三章最小净距平均 1.629 m，第五章 1.635 m。第五章最小 THW 在 5/6 次增加，70689 从 0.800 降到 0.771 s。','',
    '纵向加加速度 RMS 下降 64.93%，峰值减速度仍约 5.04 m/s²。峰值转角六次都上升，均值由 5.12° 增至 9.49°。四次右超中，距右侧路缘最近仅 0.667–0.683 m，仍未越界。纵向平顺性改善不能代表横向控制负担也减小。','',
    '## 第五章相对第三章的逐组差距','',
    '| 编号 | 实际种子 | 第三章故障开始 s | 第五章结果 | 全局净距差 m | 前方净距差 m | 最小 TTC 差 s | 纵向加加速度 RMS 差 m/s³ | 行程差 m |',
    '|---|---|---:|---|---:|---:|---:|---:|---:|']
    for r,w in zip(pairs[::2],c):
        outcome=f"右超于 {w['完成超越_s']:.3f} s" if w['完整超越'] else f"跟车 {w['最长连续匹配0.25mps_s']:.3f} s"
        text.append(f"| {r['运行编号']} | {r['种子']} | {fmt(r['基准故障起点_s'])} | {outcome} | {r['差值全局最小净距_m']:+.3f} | {r['差值1号车前方阶段最小净距_m']:+.3f} | {r['差值全局最小TTC_s']:+.3f} | {r['差值纵向jerk有效值_mps3']:+.2f} | {r['差值行程_m']:+.2f} |")
    text+=['','![三章在相同种子下的车速、车体净距与车道位置](BR02六种子时序.png)','',
    '## 差异从何时开始','',
    '1. **第一次应急制动开始时刻相同。** 原前车以 5 m/s² 减速至 2 m/s 后保持匀速。按 5 ms 积分重建的前车速度与 25 ms 归档逐帧吻合。第三章和第五章在同一次试验中的首个前车应急制动时刻完全一致。','',
    '2. **第一次释放制动时开始分化。** 第三章首次应急仅维持 0.200–0.250 s，随后释放、限速并多次重新制动。第五章首次持续 1.975–2.000 s。两章首个控制来源及执行指令差都发生在第三章首次释放时，比原前车预测轨迹出现差异早 25–50 ms。前车降到 7.2 km/h 时，三章自车道路纵速均值分别为 23.58、18.82、17.32 km/h。','',
    '| 编号 | 前车首次可见降速 s | 两章首次应急 s | 第三章首次释放 s | 第五章首次释放 s | 两章前车预测首次不同 s | 前 8 s 应急次数，三 → 五 |',
    '|---|---:|---:|---:|---:|---:|---:|']
    for u,w,d in zip(a,c,forks[::2]):
        assert d['首个观测输入差过1e-7_s']==d['初次1号车发出预测差_s']
        text.append(f"| {u['运行编号']} | {u['前车25ms首降速_s']:.3f} | {u['自车前车应急制动首次_s']:.3f} | {u['首次前车制动释放_s']:.3f} | {w['首次前车制动释放_s']:.3f} | {d['初次1号车发出预测差_s']:.3f} | {u['前8秒应急制动次数']} → {w['前8秒应急制动次数']} |")
    text+=['',
    '3. **共同前 8 s 内，联合方案已降低追近风险。** 首次故障最早出现在 8.050 s。沿用前 8 s 窗口可避免停车后的静止帧影响。第五章比第三章少行驶 4.83 m，换来更大的原前车间距和更少的应急制动。这一时段对第四章则有平顺性代价，纵向加加速度 RMS 高 9.04%。','',
    '| 共同前 8 s | 第三章 | 第四章 | 第五章 |',
    '|---|---:|---:|---:|']
    for k,label in [('1号车前8秒最小净距_m','原前车最小净距 m'),('前8秒原前车最小TTC_s','原前车最小 TTC s'),
              ('前8秒原前车TTC低于2秒时长_s','TTC 低于 2 s 的时长 s'),('前8秒应急制动次数','前车应急制动次数'),
              ('前8秒纵向jerk有效值_mps3','纵向加加速度 RMS m/s³'),('前8秒行程_m','纵向行程 m')]:
        h=f[k]
        text.append(f"| {label} | {h['第三章均值']:.3f} | {h['第四章均值']:.3f} | {h['第五章均值']:.3f} |")
    text+=['',
    '4. **通行收益主要来自后 12 s。** 从 8 s 到终点，三章平均继续行驶 7.00、17.97、46.33 m。第五章对第三章在这一段多行驶 39.34 m，抵消前段少行驶的 4.83 m 后，全程多行驶 34.50 m。该差距同时包含避免故障停车和超越后的再加速。','',
    '## 跟车与超越的时间线','',
    '跟车要求前车已降至 2 m/s，自车中心在中车道、仍在前车后方、处于常规 MPC 或跟车限速且求解成功，道路纵速差绝对值 ≤ 0.25 m/s 连续至少 2 s。下列区间均保持到 20 s，均全程由跟车限速控制。第三章最长连续匹配仅 1.675 s。','',
    '| 编号 | 方法 | 起点 s | 跨度 s | 平均道路纵速 km/h | 速度差 RMS m/s | 平均纵距 m | 纵距范围 m |',
    '|---|---|---:|---:|---:|---:|---:|---:|']
    for s in segments:
        if s['道路纵速差绝对值上限_mps']!=.25 or s['跨度_s']<2: continue
        assert s['跟车限速帧比例']==1 and s['末帧_s']==20
        text.append(f"| {s['运行编号']} | {s['章节']} | {s['起始_s']:.3f} | {s['跨度_s']:.3f} | {s['平均自车道路纵速_kmh']:.3f} | {s['纵速差均方根_mps']:.4f} | {s['平均投影纵距_m']:.3f} | {s['最小投影纵距_m']:.3f}–{s['最大投影纵距_m']:.3f} |")
    text+=['',
    '在 2 m/s 时，第四、五章跟车间距参考为 2 + 0.8 × 2 = 3.6 m。上述 5 次试验速度接近前车，纵距均未达到该参考值。第五章编号 2、70689 在 9.525、8.625 s 分别出现第二次前车应急制动，10.400、10.125 s 开始持续跟车。两组均未出中道。编号 2 规划末点 y 从 9.5 s 的 −3.32 m 回到 11 s 的 −1.30 m，70689 从 9 s 的 +2.37 m 回到 9.5 s 的 +1.50 m。','',
    '其余四次联合试验只有一次前车应急制动，均在 5.5–6.0 s 进入过规划应急制动，之后转入右道。超越要求自车车尾沿道路纵轴超过原前车车头，另核实该关系维持到终点。','',
    '| 编号 | 右跨车道线 s | 开始并行 s | 最近时刻 s | 并行最小净距 m | 完整超越 s | 自车终速 km/h |',
    '|---|---:|---:|---:|---:|---:|---:|']
    for r in c:
        if r['完整超越']:
            text.append(f"| {r['运行编号']} | {r['首次跨出中车道_s']:.3f} | {r['开始并行_s']:.3f} | {r['1号车最近时刻_s']:.3f} | {r['1号车并行最小净距_m']:.3f} | {r['完成超越_s']:.3f} | {r['终点纵速_kmh']:.2f} |")
    text+=['',
    '## 相对第四章的两处 TTC 下降','',
    '第五章的原前车前方阶段最小净距六次均增加，TTC 低于 2 s 的时长六次均缩短，但最小 TTC 有两次下降。低点处第五章接近速度更高，与前车净距更大仍可出现更小 TTC。','',
    '| 编号 | 章节 | 最小 TTC s | 时刻 s | 当时车体净距 m | 当时接近速度 m/s | 低于 2 s 时长 s |',
    '|---|---|---:|---:|---:|---:|---:|']
    for r in rows:
        if r['运行编号'] in (2,70689) and r['方法']!='ch3only':
            text.append(f"| {r['运行编号']} | {r['章节']} | {r['全局最小TTC_s']:.3f} | {r['最小TTC时刻_s']:.3f} | {r['最小TTC时净距_m']:.3f} | {r['最小TTC时接近速度_mps']:.3f} | {r['全局TET_s']:.3f} |")
    text+=['',
    '沿用[历史 G5-1 逐次比较](../p2_matrix_1216/geometry_audit.py)，要求碰撞不增加、全局最小净距下降不超过 0.3 m、最小 TTC 下降不超过 0.2 s。编号 2 的最小 TTC 下降 0.472 s，超出该界限，70689 下降 0.153 s。该口径为 5/6 通过，与仿真成功率单独记录。编号 2 还是唯一全程纵向加加速度 RMS 高于第四章的试验，5.824 升至 5.917 m/s³。','',
    '## 故障停车与求解记录','',
    '第三章每组最终只有一帧求解非零，但都随即锁存故障至 20 s。第三章共 1,750 次底层 QP 调用，1,744 次达到 50 次迭代且原生返回 1，外层仍返回 0。六次最终失败均为外层 4、原生 2，随后控制不再调用求解器。第四章有 3 帧重试后仍失败。第五章编号 1 在 8.650 s、70689 在 5.850 和 8.550 s 重试成功，最终零故障。','',
    '| 编号 | 章节 | 故障起点 s | 当时纵速 km/h | 当时前车净距 m | 驻车保持开始 s | 各次外层码 / 原生码 / 迭代数 |',
    '|---|---|---:|---:|---:|---:|---|']
    for r in rows:
        if r['故障停车']:
            text.append(f"| {r['运行编号']} | {r['章节']} | {r['首次故障停车_s']:.3f} | {r['故障帧车体纵速_kmh']:.3f} | {r['故障帧前车净距_m']:.3f} | {fmt(r['首次驻车保持_s'])} | {r['故障帧各次求解状态与迭代']} |")
    text+=['',
    '三章均启用急刹保护。第三章使用 MCTS 规划和仅跟踪控制，第四章使用车道保持参考与 K2 控制，第五章组合 MCTS 与 K2。[控制器](../p2_matrix_1216/frozen/cpp_port/src/mpc_controller.cpp)第 433–435、747–781、1059–1118、1162–1165 行将 K2 条件用于制动后跟车、渐进释放、严格求解检查和重试。结合[跟车监督器](../p2_matrix_1216/frozen/cpp_port/src/brake_supervisor.hpp)第 126–173、192–215 行，可以解释第三章为何更频繁切换制动，以及原生非零返回码为何没有全部记为最终失败。各方案同时改变多条控制逻辑，现有比较无法单独量化每个机制的贡献。','',
    '## 复算范围与定义','',
    '由 [index.json](index.json) 只取 BR-02，六份联合结果直接复用，另两章本轮分别运行六次。三种方法在每个种子下使用相同初始条件和逐帧一致的三辆周车轨迹。同一六维 MGS 权重只允许横向运动触发纵向修正，三辆周车均未触发。每次共 1,023 个有效网络预测包，核对输出与网络原值相同。自车作为邻车影响前车预测，闭环分化后各章预测值允许不同。比较原始观测和预测的首个差异时均使用 10⁻⁷ 的绝对阈值以排除数值舍入。首次分叉表中 3 s 冷启动期的网络误差留空。','',
    '全程指标取原始 metrics。车体净距按 25 ms 轨迹重建有向矩形。前方阶段要求原前车中心在前且两车横向中心差小于两车半宽之和加 0.3 m。TTC 用扣除车身半长后的纵距除以正接近速度，THW 除以自车道路纵速。跟车纵距用车身在道路纵轴投影的两端之差，换道时与二维净距不同。前 8 s 加加速度按[原指标定义](../p2_matrix_1216/frozen/cpp_port/sim/analysis/metrics.cpp)对 25 ms 记录的车体纵速求导，扣除横速与横摆角速度之积，再作三点滑动平均并差分。轨迹有舍入误差。','',
    '在本目录执行 `python -B br_study.py --check` 可只读校验输入哈希并逐项比对产物。去掉 `--check` 可重新生成。','',
    ' · '.join(f'[{name}](BR02{name}.csv)' for name in TABLES),'']
    return '\n'.join(text)


if __name__=='__main__':
    if not __debug__ or sys.argv[1:] not in ([],['--check']):
        raise ValueError('Use python -B br_study.py [--check]')
    tables,records=collect()
    document=report(*tables)
    assert len(tables)==len(TABLES)
    for name,rows in zip(TABLES,tables):
        output(name+'.csv',rows,bom=True)
    figure(records)
    output('六种子对照.md',document)
    print('BR-02', 'checked' if '--check' in sys.argv else 'written', dict(zip(TABLES,map(len,tables))))
