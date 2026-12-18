"""Recompute geometry from 25 ms poses; compare CarSim before and after by seed."""
from simulate import *
from analyze import equal_traces,geom,value
from math import sin,cos,degrees,isfinite
from statistics import mean
import csv,difflib
def dump(name,items):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for r in items for k in r)))
        w.writeheader();w.writerows(items)
def samples(q,t):
    a=q['actors'][0]
    for z in t:
        r={k:float(v) for k,v in z.items() if v}
        x,y,yaw=r['ego_x'],r['ego_y'],r['ego_yaw']
        rx,ry,ang=r['a1_x'],r['a1_y'],r['a1_yaw']
        e=Box(x,y,yaw,*EGO_DIMENSIONS)
        b=Box(rx,ry,ang,a['length'],a['width'])
        dx=rx-x
        span=.5*(e.length*abs(cos(yaw))+e.width*abs(sin(yaw))+b.length*abs(cos(ang))+b.width*abs(sin(ang)))
        edge=q['road_half_width_m']-abs(y)-.5*(e.length*abs(sin(yaw))+e.width*abs(cos(yaw)))
        yield dict(t=r['t'],y=y,yaw_deg=degrees(yaw),vx_kmh=r['ego_vx']*3.6,dx=dx,front=dx-span,rear=-dx-span,
                   gap=obb_separation(e,b)[1],left_right_edge=edge,delta_deg=degrees(r['delta_rad']),
                   kernel_yaw=r.get('a1_kernel_yaw_rad'),res=r.get('cbf_res'),slack=r.get('slack'),source=r['control_source'])
def inspect(tag,key,i):
    d=loc(tag,key,i)
    q=read(d/'scenario.json');stamp=read(d/'verified.json')
    m,=rows(next(d.glob('metrics*_carsim.csv')))
    assert q['plant']=='carsim' and m['metrics_valid']=='1' and m['error']=='0'
    t=trace(d);assert len(t)==stamp['samples']==round(q['duration_s']*40)+1
    assert all(abs(float(z['t'])-.025*j)<1e-5 for j,z in enumerate(t))
    if tag!='base':
        assert (OUT/tag/'sha256.txt').read_text()==stamp['sha']
        old=read(loc('base',key,i)/'scenario.json')
        assert all(old[k]==q[k] for k in ['case','seed','actors','mu','ego_v0_mps','scheduled_oracle','planner_mode','controller_mask','lane_half_m','cutin_local_radius_m','gamma_cbf','mpc_intervals','mpc_sample_time_s','mpc_horizon_s','gain','ttc_ref_s','prediction_mode'])
    if tag=='repeat':assert equal_traces(t,trace(loc('base',key,i)))
    gap,slot,when,g1,g2=geom(q,t)
    err=abs(gap-float(m['min_gap_m']))
    assert err<.0003
    series=list(samples(q,t));nearest=series[round(when*40)]
    log=(d/'run.log').read_text(errors='replace')
    qp=[l.split() for l in log.splitlines() if l.startswith('[RP_QP]')]
    warnings=next(d.glob('carsim_tmp/*/out/LastRun_log.txt')).read_text(errors='replace')
    r=dict(group=key,version=tag,seed=q['seed'],run=i,path=d.relative_to(ROOT).as_posix())
    r.update({k:value(v) for k,v in m.items()})
    r.update(closest_slot=slot,closest_t_s=when,gap_check_error_mm=1000*err,slot1_gap_m=g1,slot2_gap_m=g2,
             y_at_min_m=nearest['y'],yaw_at_min_deg=nearest['yaw_deg'],min_edge_m=min(z['left_right_edge'] for z in series),
             tire_warning=int(any(name in warnings for name in ('FY_TIRE_CARPET','MZ_TIRE_CARPET'))),
             qp_calls=len(qp) or None,qp_retries=sum(int(z[2])>1 for z in qp) if qp else None,
             qp_inner_nonzero=sum(int(z[4])!=0 for z in qp) if qp else None,qp_iter_max=max((int(z[5]) for z in qp),default=None))
    if tag in ('repeat','stable','extended','longbase'):assert len(qp)>=int(m['solver_attempts'])>0
    if key.startswith('br'):
        start=q['actors'][0]['speed_events'][0][0]
        early=[z for z in t if start-.5<=float(z['t'])<=start+2.8]
        same,_,_,lead,left=geom(q,early)
        r.update(early_min_m=same,early_lead_m=lead,early_left_m=left)
        if key=='br':
            cross=next((z for z in series if z['y']>=1.75),None)
            enter=next((z for z in series if z['front']<=0.),None)
            passed=next((z for z in series if z['rear']>0.),None)
            r.update(cross_s=cross and cross['t'],alongside_s=enter and enter['t'],pass_clear_s=passed and passed['t'],
                parallel_center_err_m=enter and abs(enter['y']-3.5),parallel_yaw_deg=enter and enter['yaw_deg'],
                post_pass_max_kmh=max((z['vx_kmh'] for z in series if passed and z['t']>=passed['t']),default=None))
    if key=='ci':
        r.update(first_offset_s=next((z['t'] for z in series if abs(z['y'])>.05),None),
                 yaw_jump_660_deg=degrees(series[264]['kernel_yaw']-series[263]['kernel_yaw']),
                 y_at_725_m=series[290]['y'],last_return_s=max(z['t'] for z in series if abs(z['y'])>.1)+.025)
    return r,series
def build():
    results=[];alltr=[];pairs=[]
    for key,tags in [('ci',['repeat','stable']),('br',['repeat','stable','longbase','extended']),('cij',['base','stable']),('br4',['base','stable'])]:
        for i in range(1,4):
            for tag in tags:
                r,series=inspect(tag,key,i);results.append(r)
                if key in ('ci','br') and tag in ('repeat','stable'):
                    alltr.extend(dict(group=key,run=i,version=tag,seed=r['seed'],**z) for z in series)
                if tag=='stable':
                    orig=trace(loc('base',key,i));mod=trace(loc(tag,key,i))
                    keys=set(orig[0])-{'solve_ms','t_ctrl_ms'}
                    first=next((x['t'] for x,y in zip(orig,mod) if any(x[k]!=y[k] for k in keys)),None)
                    if key in ('cij','br4'):assert first is None,(key,i,first)
                    pairs.append(dict(group=key,run=i,first_difference_s=first,identical=first is None))
    dump('cases.csv',results);dump('series.csv',alltr);dump('paired.csv',pairs)
    stats=[]
    for key,tag in dict.fromkeys((r['group'],r['version']) for r in results):
        group=[r for r in results if r['group']==key and r['version']==tag]
        s=dict(group=key,version=tag)
        for k in group[0]:
            values=[r[k] for r in group]
            if k not in ('run','run_id','seed') and all(isinstance(x,(float,int)) and isfinite(x) for x in values):s[k]=mean(values)
        s.update(worst_gap_m=min(r['min_gap_m'] for r in group),worst_ttc_s=min(r['min_ttc_s'] for r in group),
                 worst_slack=max(r['slack_max'] for r in group),worst_edge_m=min(r['min_edge_m'] for r in group))
        stats.append(s)
    dump('means.csv',stats)
    probes=[]
    for tag in ('yaw','blend','peak','align','rear','taper','track','pace','center','final','nopace','stable'):
        for key in ('ci','br'):
            for i in range(1,4):
                if (loc(tag,key,i)/'verified.json').exists():probes.append(inspect(tag,key,i)[0])
    dump('pilots.csv',probes)
    comparison=[]
    for key in ('ci','br'):
        for i in (1,2,3):
            versions=['repeat','yaw' if key=='ci' else 'nopace','stable']
            vals=[next(r for r in results+probes if r['group']==key and r['run']==i and r['version']==v) for v in versions]
            data={'场景':vals[0]['scenario'],'控制器':'第四章独立' if key=='ci' else '第五章联合','种子':vals[0]['seed'],
                  '单项改动':'仅连续核朝向' if key=='ci' else '仅回正','净距增幅（%）':round(100*(vals[2]['min_gap_m']/vals[0]['min_gap_m']-1),4)}
            for field,label in [('min_gap_m','最小净距 m'),('closest_t_s','最近时刻 s'),('min_ttc_s','最小 TTC s'),('tet_s','TET s'),('min_edge_m','最小道路余量 m'),('max_abs_y','最大横移 m'),('delta_max_deg','转角峰值 °'),('ax_max','纵向加速度峰值 m/s²'),('ay_max','横向加速度峰值 m/s²'),('jerk_rms','加加速度 RMS m/s³'),('v_mean_kmh','均速 km/h'),('v_end_kmh','末速 km/h'),('dx_m','前进距离 m'),('cross_s','越线 s'),('parallel_center_err_m','并排初始偏差 m'),('pass_clear_s','完成超车 s'),('h_min','最小 h'),('h_neg_s','h 负值时长 s'),('cbf_res_min','最小残差'),('slack_max','松弛峰值'),('lead_brake_frames','前车制动帧数'),('solver_nonzero','求解失败'),('qp_retries','QP 重试'),('fault_stop_frames','故障停车帧数'),('collision_obb','车体碰撞'),('offroad','越界'),('ctrl_ms_p95','控制 P95 ms')]:
                for ver,item in zip(['原版','单项','本轮'],vals):data[label+' · '+ver]=item.get(field)
            comparison.append(data)
    dump('同种子对照.csv',comparison)
    for key in ('s1','s5'):
        assert equal_traces(trace(loc('base',key,1)),trace(loc('stable',key,1)))
    assert sha(PROG/'stable.exe')==(OUT/'stable/sha256.txt').read_text()
    assert sha(RUNNERS['NP40'])==read(HERE/'main_build.json')['NP40']
    save(OUT/'fingerprints.json',dict(baseline=read(HERE/'main_build.json'),used='stable.exe',
        builds={p.name:sha(p) for p in PROG.glob('*.exe')},s1_s5_first_run_unchanged=True,
        source={str(p.relative_to(ROOT)):sha(p) for sub in ['apps','include','src','sim','tests'] for p in (ROOT/'cpp_port'/sub).rglob('*') if p.suffix in ('.cpp','.h','.hpp','.c')}))
    print('geometry error mm',max(r['gap_check_error_mm'] for r in results))
    print('tire warnings',sum(r['tire_warning'] for r in results),'/',len(results))
    patch=[]
    for orig in sorted((OUT/'before/cpp_port').rglob('*')):
        if not orig.is_file():continue
        p=orig.relative_to(OUT/'before')
        if not (ROOT/p).is_file():continue
        patch.extend(difflib.unified_diff(orig.read_text(encoding='utf8').splitlines(True),(ROOT/p).read_text(encoding='utf8').splitlines(True),fromfile='a/'+p.as_posix(),tofile='b/'+p.as_posix()))
    (OUT/'controller.diff').write_text(''.join(patch),encoding='utf8')
if __name__=='__main__':build()
