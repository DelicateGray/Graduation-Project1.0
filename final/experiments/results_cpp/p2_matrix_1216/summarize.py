# -*- coding: utf-8 -*-
"""Recompute paired evidence from 90 verified runs. Never reruns a simulation."""
from matrix import *
from math import isfinite
from statistics import mean,stdev
from collections import Counter

CN={'ch3only':'第三章单独','ch4only':'第四章单独','joint_k2':'第五章联合'}
def dump(file,items):
    with (OUT/file).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for r in items for k in r)))
        w.writeheader();w.writerows(items)
def num(x):
    try:
        f=float(x)
        return int(f) if f.is_integer() else f if isfinite(f) else None
    except (TypeError,ValueError):return x if x else None
def getid(x):return (x['scene'],int(x['run']),x['arm'])
def avg(group,key):
    v=[r[key] for r in group if r.get(key)!=None]
    return mean(v) if v else None
def pct(j,b):
    return 100*(j/b-1) if b and j!=None else None

def records():
    g={getid(x):x for x in rows(OUT/'geometry.csv')}
    assert set(g)==set(JOBS)
    settings=read(OUT/'cases.json')
    oldchecks=[]; warnings=[]; out=[]; fingerprints={}; timeline=[]
    for job in JOBS:
        s,i,a=job
        d=folder(*job); name=cmd(*job)[3]
        geo=g[job]
        spec=read(d/'scenario.json')
        assert spec==settings[name] and int(geo['seed'])==spec['seed']
        m,=rows(d/'metrics_ch5kernel_carsim.csv')
        r=dict(scene=s,run=i,arm=a,seed=spec['seed'],label=CN[a],prediction_mode=spec['prediction_mode'],scheduled_oracle=int(spec['scheduled_oracle']))
        r.update({k:num(v) if k not in ['name','chapter','scenario','method','plant'] else v for k,v in m.items()})
        r.update({k:num(v) for k,v in geo.items() if k not in r})
        r['path']=d.relative_to(OUT).as_posix()
        stamp=read(d/'verified.json')
        assert stamp['exe']==P2 and stamp['samples']==r['samples'] and stamp['gap']==r['min_gap_m']
        assert read(d/'exit.json')['returncode']==0
        tr=rows(d/'traj'/(name+'.csv'))
        assert sum(row['solver_status'] not in ('0','-100') for row in tr)==r['solver_nonzero']
        assert r['solver_attempts']+r['skipped_solver_frames']==len(tr)
        assert int(not r['collision'] and not r['offroad'] and not r['fault_stop_frames'] and r['solver_attempts'] and r['solver_nonzero']/r['solver_attempts']<.05)==r['success']
        logs=(d/'run.log').read_text(errors='replace').splitlines()
        qp=[x.split() for x in logs if x.startswith('[RP_QP]')]
        assert len(qp)>=r['solver_attempts']
        r.update(qp_calls=len(qp),qp_nonzero=sum(int(v[4])!=0 for v in qp),qp_retries=sum(int(v[2])>1 for v in qp),
                 qp_max_iter=max(int(z[5]) for z in qp),uct_feasible=sum(x.startswith('[UCT]') and 'status=feasible' in x for x in logs),
                 bounds_proven=sum(x.startswith('[BOUNDS]') and 'status=sequence_proven' in x for x in logs),
                 replans=sum(int(z['replanned']) for z in tr),controls_negative_h=int((r['h_neg_s'] or 0)>0))
        cslog=d/'carsim_tmp'/name/'out/LastRun_log.txt'
        warn=[x for x in cslog.read_text(errors='replace').splitlines() if 'extrapolated' in x]
        r['tire_warning']=int(any('_TIRE_' in x for x in warn))
        for x in warn:warnings.append(dict(scene=s,run=i,arm=a,seed=r['seed'],tire=int('_TIRE_' in x),line=x))
        archive=FOCUS.get(s) if a=='joint_k2' else {'CI-7':'ci','BR-02':'br4'}.get(s) if a=='ch4only' else None
        if archive:
            source=PRE/'p2'/archive/str(i)
            old=rows(next(source.glob('traj/*.csv')))
            diffs=[k for k in tr[0] if k not in ('solve_ms','t_ctrl_ms') and any(x[k]!=y[k] for x,y in zip(tr,old))]
            oldchecks.append(dict(scene=s,run=i,arm=a,seed=spec['seed'],historical=source.relative_to(ROOT).as_posix(),same_samples=int(len(tr)==len(old)),
                                  matched_columns=len(tr[0])-2-len(diffs),different_columns=' '.join(diffs),same_motion=int(not diffs and len(tr)==len(old))))
        out.append(r)
        for f in d.rglob('*'):
            if f.is_file():fingerprints[f.relative_to(OUT).as_posix()]=sha(f)
        timeline.append((read(d/'command.json')['started'],read(d/'exit.json')['finished']))
    assert len(oldchecks)==18
    dump('历史P2轨迹复核.csv',oldchecks)
    dump('CarSim外推日志.csv',warnings)
    dump('逐次指标.csv',out)
    save(OUT/'run_evidence.json',dict(count=len(out),start=min(t[0] for t in timeline),finish=max(t[1] for t in timeline),samples=sum(r['samples'] for r in out),files_sha256=fingerprints))
    print('historical non-timing equality',sum(x['same_motion'] for x in oldchecks),'/18. Files',len(fingerprints))
    return out

def summarize(s,a,group,subset):
    v=group if subset=='全部' else [r for r in group if r['success']]
    rec=dict(场景=s,方法=CN[a],范围=subset,纳入数=len(v),总数=len(group),成功数=sum(r['success'] for r in v))
    for key,k in [('故障停车次数','fault_stop_frames'),('车体碰撞次数','collision_obb'),('提前终止次数','stopped_early'),('越界次数','offroad'),('周车重叠次数','bg_hit'),('轮胎外推次数_按试验','tire_warning'),('控制超25ms次数_按试验','ctrl_over_25ms_frames'),('h为负次数_按试验','controls_negative_h')]:
        rec[key]=sum(bool(r[k]) for r in v)
    for key,k in [('净距均值_m','min_gap_m'),
        ('最低TTC均值_s','min_ttc_s'),
        ('TET均值_s','tet_s'),
        ('最低THW均值_s','min_thw_s'),
        ('均速_kmh','v_mean_kmh'),
        ('末速均值_kmh','v_end_kmh'),
        ('峰速均值_kmh','peak_kmh'),
        ('位移均值_m','dx_m'),
        ('到250m时间均值_s','t_goal_s'),
        ('最大横移均值_m','max_abs_y'),
        ('最小道路余量均值_m','minimum_edge_m'),
        ('实际换道均值','lane_changes'),
        ('规划切换均值','plan_switches'),
        ('峰值转角均值_deg','delta_max_deg'),
        ('纵向峰值加速度均值_mps2','ax_max'),
        ('侧向峰值加速度均值_mps2','ay_max'),
        ('纵向加加速度RMS均值_mps3','jerk_rms'),
        ('最小h均值','h_min'),
        ('负h时长均值_s','h_neg_s'),
        ('残差最小值均值','cbf_res_min'),
        ('最大松弛均值','slack_max'),
        ('规划风险暴露均值','plan_risk_exposure'),
        ('控制风险暴露均值','risk_exposure'),
        ('MPC次均耗时的均值_ms','mpc_ms_mean'),
        ('控制次均耗时的均值_ms','ctrl_ms_mean'),
        ('控制P95均值_ms','ctrl_ms_p95'),
        ('规划次均耗时的均值_ms','plan_ms_mean'),
        ('预测次均耗时的均值_ms','pred_ms_mean')]:
        rec[key]=avg(v,k)
    g=[r['min_gap_m'] for r in v]
    rec.update(净距样本标准差_m=stdev(g) if len(g)>1 else None,最差净距_m=min(g,default=None),最差TTC_s=min((r['min_ttc_s'] for r in v),default=None),
               到达250m次数=sum(r['t_goal_s']!=None for r in v),有有效THW次数=sum(r['min_thw_s']!=None for r in v),不同运动轨迹数=len(set(r['motion_sha256'] for r in v)))
    for k in 'solver_attempts solver_nonzero skipped_solver_frames fault_stop_frames lead_brake_frames plan_brake_frames holding_frames ctrl_over_25ms_frames qp_nonzero qp_retries'.split():
        rec[k+'_sum']=sum(r[k] for r in v)
    for k in 'slack_max mpc_ms_max ctrl_ms_max peak_kmh'.split():
        rec[k+'_worst']=max((r[k] for r in v),default=None)
    return rec

def main():
    data=records()
    by={getid(r):r for r in data}
    pairs=rows(OUT/'pairs.csv')
    tables=[];main=[];audit=[]
    for s in SCENES:
        rec=dict(场景=s,时长_s=by[s,1,ARMS[0]]['t_end'],种子=' / '.join(str(by[s,i,ARMS[0]]['seed']) for i in range(1,4)))
        groups=[[by[s,i,a] for i in range(1,4)] for a in ARMS]
        for a,g in zip(ARMS,groups):
            tables.extend([summarize(s,a,g,part) for part in ['全部','成功']])
        for i in range(1,4):
            trio=[by[s,i,a] for a in ARMS]
            q=[read(folder(s,i,a)/'scenario.json') for a in ARMS]
            assert all(q[0][k]==q[1][k]==q[2][k] for k in PAIR)
            assert all(q[0][k]==q[2][k] for k in PLAN)
            audit.append(dict(scene=s,run=i,seed=trio[0]['seed'],config_paired=1,plan_paired_3_5=1,
                        same_actors_3_5=int(trio[0]['actor_history_sha256']==trio[2]['actor_history_sha256']),
                        same_actors_4_5=int(trio[1]['actor_history_sha256']==trio[2]['actor_history_sha256']),
                        same_motion_3_5=int(trio[0]['motion_sha256']==trio[2]['motion_sha256']),
                        **{'cutin_t_'+r['arm']:r['cutin_t'] for r in trio}))
        for k in 'success min_gap_m min_ttc_s tet_s v_mean_kmh max_abs_y lane_changes jerk_rms slack_max h_min h_neg_s'.split():
            for a,g in zip(ARMS,groups):
                rec[CN[a]+'_'+k]=sum(r[k] for r in g) if k=='success' else avg(g,k)
            if k in ['min_gap_m','min_ttc_s','v_mean_kmh','jerk_rms']:
                for j in [0,1]:
                    x,y=avg(groups[2],k),avg(groups[j],k)
                    rec['联合减'+CN[ARMS[j]]+'_'+k]=x-y
                    if k=='min_gap_m':rec['联合相对'+CN[ARMS[j]]+'_净距变化_pct']=pct(x,y)
        main.append(rec)
    dump('三章对照主表.csv',main)
    dump('分方法全样本与成功子集.csv',tables)
    dump('配对核验.csv',audit)
    dump('常规六场景逐对.csv',[r for r in pairs if r['base']=='ch3only' and r['scene'] in REGULAR])
    d=[]
    for sset,name in [(REGULAR,'常规六场景'),(list(FOCUS),'重点四场景'),(SCENES,'全矩阵')]:
        for a in ARMS:
            v=[r for r in data if r['arm']==a and r['scene'] in sset]
            d.extend(summarize(name,a,v,part) for part in ['全部','成功'])
    dump('分组汇总.csv',d)
    for x in d[::2]:print(*[x[k] for k in ['场景','方法','成功数','净距均值_m','最低TTC均值_s','均速_kmh','纵向加加速度RMS均值_mps3','ctrl_over_25ms_frames_sum','ctrl_ms_max_worst','轮胎外推次数_按试验']])
    for r in main:print(r['场景'],*[round(r[CN[a]+'_min_gap_m'],6) for a in ARMS],r['联合相对第三章单独_净距变化_pct'])
    print('samples',sum(r['samples'] for r in data),'max gap error mm',max(r['obb_error_mm'] for r in data))
if __name__=='__main__':main()
