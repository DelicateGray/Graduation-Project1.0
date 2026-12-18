"""Recheck raw CarSim files, recompute OBB minima and summarize paired runs."""
from run import *
import statistics as stats
from collections import Counter
from analyze_ch5_kinematics import Box, EGO_DIMENSIONS, obb_separation
import math
GROUPS={'main':MAIN,'four':FOUR,'layer':LAYER}
SCENES=REGULAR+SPECIAL
NAMES={'CI-01':'常规切入','CO-01':'前车切出','LC-01':'邻道后方快车','DN-01':'密集跟驰','BS-01':'双侧切入','CH-01':'连锁切入','CI-7':'极限切入','BR-02':'前车急刹'}
LABEL={'ch3only':'仅第三章','ch4only':'仅第四章','joint_k2':'第五章联合','tracking':'跟踪 MPC','ellipse':'椭圆约束','full':'原始 CBF','full_rotated':'前方旋转核','full_conflict':'冲突幅值','full_preview':'预测车体屏障','k2_220':'核 v2 · 2.20 m','full_k2':'核 v2 · 2.80 m','tracking_s1':'跟踪 · S1','tracking_s2':'跟踪 · S2','k2_s1':'核 v2 · S1','k2_s2':'核 v2 · S2'}
def write(dest,records):
    with (HERE/dest).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]))
        w.writeheader()
        w.writerows(records)
def value(t):
    try:return int(t)
    except ValueError:pass
    try:return float(t) if math.isfinite(float(t)) else None
    except ValueError:return t
def geom(q,tr):
    dims={a['slot']:(a['length'],a['width']) for a in q['actors'] if a['active']}
    low={s:(float('inf'),None) for s in dims}
    for z in tr:
        ego=Box(float(z['ego_x']),float(z['ego_y']),float(z['ego_yaw']),*EGO_DIMENSIONS)
        for s,dim in dims.items():
            p=f'a{s}_'
            if z.get(p+'valid')!='1':continue
            px,py=float(z[p+'x']),float(z[p+'y'])
            if math.hypot(px-ego.x,py-ego.y)>.5*(math.hypot(*dim)+math.hypot(*EGO_DIMENSIONS))+low[s][0]:continue
            gap=obb_separation(ego,Box(px,py,float(z[p+'yaw']),*dim))[1]
            if gap<low[s][0]:low[s]=(gap,float(z['t']))
    s=min(low,key=lambda j:low[j])
    return low[s][0],s,low[s][1],low[1][0],low.get(2,(None,None))[0]
def trace(p):return rows(next(p.glob('traj/*.csv')))
def equal_traces(t,u,keys=None):
    if keys is None:keys=set(t[0])-{'t_ctrl_ms','solve_ms'}
    return len(t)==len(u) and all(all(x[k]==y[k] for k in keys) for x,y in zip(t,u))
def inspect(group,scene,arm,i,verify=True):
    p=folder(scene,i,arm)
    q=read(p/'scenario.json')
    check(scene,i,arm,q)
    stamp=read(p/'verified.json')
    key,args,env=cfg(scene,i,arm)
    assert stamp['exe']==read(HERE/(group+'_build.json'))[key]
    m,=rows(next(p.glob('metrics*_carsim.csv')))
    d=dict(group=group,scene=scene,arm=arm,stage=q['safety_stage'],run=i,seed=q['seed'],duration_s=q['duration_s'],path=p.relative_to(ROOT).as_posix())
    d.update({k:value(v) for k,v in m.items()})
    tr=trace(p)
    assert len(tr)==stamp['samples']
    assert sum(int(r['solver_status']) not in (-100,0) for r in tr)==d['solver_nonzero']
    assert sum(r['control_source']=='4' for r in tr)==d['fault_stop_frames']
    assert d['collision']==int(bool(d['stopped_early'] or d['collision_obb']))
    assert d['success']==int(not any(d[k] for k in ('collision','offroad','fault_stop_frames')) and d['solver_attempts']>0 and d['solver_nonzero']/d['solver_attempts']<.05)
    warnings=next(p.glob('carsim_tmp/*/out/LastRun_log.txt')).read_text(errors='replace')
    first=next((r for r in tr if r['control_source']=='4'),None)
    d.update(solver_build=key,samples=len(tr),first_fault_time=float(first['t']) if first else None,
        fault_speed_kmh=3.6*float(first['ego_vx']) if first else None,
        fault_solver_status=int(first['solver_status']) if first else None,
        widened_frames=sum(int(z.get('cutin_widened_nodes') or 0)>0 for z in tr[:-1]),
        tail_frames=sum(int(z.get('cutin_tail_nodes') or 0)>0 for z in tr[:-1]),
        tire_warning=int(any(k in warnings for k in ('FY_TIRE_CARPET','MZ_TIRE_CARPET'))))
    if verify:
        gap,s,t,lead,_=geom(q,tr)
        assert abs(gap-d['min_gap_m'])<.001,(p,gap,d['min_gap_m'])
        d.update(closest_slot=s,closest_t_s=t,slot1_gap_m=lead,obb_diff_m=abs(gap-d['min_gap_m']))
        d.update(br_early_abs_y_m=None,br_early_gap_m=None,br_early_lead_m=None,br_early_left_m=None,br_late_gap_m=None)
        if scene=='BR-02':
            start=q['actors'][0]['speed_events'][0][0]
            early=[r for r in tr if start-.5<=float(r['t'])<=start+2.8]
            later=[r for r in tr if float(r['t'])>start+2.8]
            if early:
                earlygap,_,_,leadgap,leftgap=geom(q,early)
                d.update(br_early_abs_y_m=max(abs(float(r['ego_y'])) for r in early),br_early_gap_m=earlygap,
                         br_early_lead_m=leadgap,br_early_left_m=leftgap)
            if later:d['br_late_gap_m']=geom(q,later)[0]
        if arm=='full_k2':
            assert equal_traces(tr,trace(folder(scene,i,'ch4only'))),p
        if arm in ('ch4only','joint_k2') and scene in SPECIAL:
            ref=(FROZEN/('controls/CI-7' if scene=='CI-7' else 'final/standard')/arm/str(i))
            assert equal_traces(tr,trace(ref)),p
    return d
def avg(records,field):return stats.mean(r[field] for r in records)
def summarize(data):
    out=[]
    for group,arms in GROUPS.items():
        for scene in SCENES if group=='main' else SPECIAL:
            for arm in arms:
                sel=[r for r in data if r['arm']==arm and r['scene']==scene]
                assert [r['run'] for r in sel]==[1,2,3]
                d=dict(group=group,scene=scene,arm=arm,label=LABEL[arm],stage=sel[0]['stage'],n=len(sel))
                for k in ('success','collision_obb','offroad','stopped_early','fault_stop_frames','solver_nonzero','tire_warning','lead_brake_frames','plan_brake_frames','widened_frames','tail_frames'):
                    d[k]=sum(r[k] for r in sel)
                d['fault_runs']=sum(r['fault_stop_frames']>0 for r in sel)
                d['worst_gap_m']=min(r['min_gap_m'] for r in sel)
                d['gap_sd_m']=stats.stdev(r['min_gap_m'] for r in sel)
                for k in ('min_gap_m','min_ttc_s','tet_s','slot1_gap_m','v_mean_kmh','v_end_kmh','dx_m','jerk_rms','ax_max','ay_max','lane_changes','max_abs_y'):
                    d[k]=avg(sel,k)
                for k in ('br_early_abs_y_m','br_early_gap_m','br_early_lead_m','br_early_left_m','br_late_gap_m'):
                    d[k]=avg(sel,k) if all(r[k] is not None for r in sel) else None
                out.append(d)
    return out
def paired(data):
    m={(r['scene'],r['arm'],r['run']):r for r in data}
    out=[]
    for scene in SCENES:
        for i in (1,2,3):
            base=m[scene,'ch3only',i]
            joint=m[scene,'joint_k2',i]
            four=m[scene,'ch4only',i]
            a=trace(folder(scene,i,'ch3only'))
            b=trace(folder(scene,i,'joint_k2'))
            motion=('ego_x','ego_y','ego_yaw','ego_vx','ego_vy','delta_rad','T_fl','T_fr','T_rl','T_rr')
            same=len(a)==len(b) and all(all(float(x[k])==float(y[k]) for k in motion) for x,y in zip(a,b))
            d=dict(scene=scene,run=i,seed=base['seed'],same_motion=int(same))
            for ref,label in ((base,'ch3'),(four,'ch4')):
                for k in ('min_gap_m','v_mean_kmh','v_end_kmh','jerk_rms','success'):
                    d[label+'_delta_'+k]=joint[k]-ref[k]
                d[label+'_gap_pct']=100*(joint['min_gap_m']/ref['min_gap_m']-1) if ref['min_gap_m'] else None
            out.append(d)
    return out
if __name__=='__main__':
    partial='--partial' in sys.argv
    data=[]
    for g,arms in GROUPS.items():
        for scene in SCENES if g=='main' else SPECIAL:
            for arm in arms:
                for i in range(1,4):
                    if partial and not (folder(scene,i,arm)/'verified.json').exists():continue
                    data.append(inspect(g,scene,arm,i))
    print(len(data),Counter(r['group'] for r in data),'max OBB discrepancy',max(r['obb_diff_m'] for r in data))
    if partial:
        save(HERE/'partial.json',data)
    else:
        assert len(data)==144
        summary=summarize(data)
        pairs=paired(data)
        save(HERE/'rows.json',data)
        write('逐种子结果.csv',data)
        write('按方法汇总.csv',summary)
        write('联合配对变化.csv',pairs)
        save(HERE/'summary.json',summary)
        save(HERE/'paired.json',pairs)
