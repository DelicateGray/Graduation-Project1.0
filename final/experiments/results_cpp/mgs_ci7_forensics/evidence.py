"""Independently check per-case metrics, P2 actor histories, inputs, and closed-loop incidence."""
from pathlib import Path
import csv, json, sys
import numpy as np
import pandas as pd
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
P=D.parent/'p2_matrix_1216'
sys.path.insert(0,str(A))
from compare_loops import ARM,geo,sha,load,rows
def folder(sc,arm,i):
    if (sc,arm)==('base','raw'):return A/'runs/CI-7'/str(i)/ARM
    return D/'runs'/sc/arm/str(i)
def first(t,z):
    i=np.flatnonzero(z)
    return float(t[i[0]]) if len(i) else None
def curve(pred,obs):
    h=np.arange(1,62)
    xy=np.concatenate((obs[:,None,1:3],pred),axis=1)
    return xy[:,h//4]+(xy[:,(h+3)//4]-xy[:,h//4])*((h%4)*.25)[None,:,None]
def measure(sc,arm,i,manifest):
    f=folder(sc,arm,i)
    v=load(f/'verified.json')
    for k,h in v['files'].items():assert sha(f/k)==h,(f,k)
    assert (v['seed'],v['runner'],v['service'],v['checkpoint'])==(6400+i,manifest['runner'],manifest['service'],manifest['checkpoint'])
    if D in f.parents:
        assert v['script']==manifest['adapter'] and v['projection']==manifest['project']
        assert load(f/'command.json')['manifest']==sha(D/'manifest.json')
    cfg=load(f/'scenario.json')
    assert not cfg['scheduled_oracle'] and not cfg['oracle_fill']
    q=load(A/'runs/CI-7'/str(i)/ARM/'scenario.json')
    if sc!='base':
        t,w,a=manifest['variants'][sc]
        q['actors'][0]['speed_events']=[[t,w/3.6,a]]
    assert q==cfg
    g=geo.inspect(f,'CI-7',i,ARM)[0]
    t=geo.read_trace(f)
    m,=rows(f/'metrics_ch5kernel_carsim.csv')
    assert g['samples']==v['control_steps']==601 and float(m['cutin_t'])==4.15
    assert v['collision']==g['collision_obb'] and v['success']==g['success']==int(not any(g[z] for z in ['collision','offroad','fault_stop_frames']) and int(m['solver_attempts'])>0 and float(m['infeasible_ratio'])<.05)
    with np.load(f/'raw5s.npz') as r:
        s=r['state'][:,1];p=r['xy'][:,0];code=r['code'][:,0];tm=r['times']
        assert np.all(code[:60]==2) and np.all(code[60:]==1) and ((r['code'][:,1:])==0).all()
        for k,name in enumerate(('x','y','vx','vy'),1):assert np.max(np.abs(t['a1_'+name][::2]-s[:,k]))<.000051
    x0=s[:,None,1]
    if (sc,arm)==('base','raw'):net=p.copy()
    else:
        with np.load(f/'intervention.npz') as j:
            net=j['raw_xy'];u=j['a']
        assert np.array_equal(net[60:,:,1],p[60:,:,1])
        if arm=='project':
            u=u[60:]
            vv=s[60:,3,None]+.2*np.cumsum(u,axis=1)
            xx=x0[60:]+np.cumsum((vv-.1*u)*.2,axis=1)
            assert np.max(abs(xx-p[60:,:,0]))<1e-7 and vv.min()>=-1e-7
            assert u.min()>=-5.000001 and u.max()<=3.000001
        if arm=='raw':assert np.array_equal(net[60:],p[60:])
    if arm!='raw':assert np.diff(np.hstack((x0,p[:,:,0]))[60:],axis=1).min()>-1e-7
    pkt=curve(p,s)
    steps=np.diff(np.concatenate([s[:,None,1:3],pkt],1),axis=1)
    first6=first(t['t'],t['plan_status']==6)
    first_hit=g['first_collision_s']
    rr=dict(variant=sc,arm=arm,seed=g['seed'],success=g['success'],hit=v['collision'],offroad=g['offroad'],
        fault=int(g['fault_stop_frames']>0),first_plan6_s=first6,first_contact_s=first_hit,first_fault_s=g['first_fault_s'],
        gap_m=g['min_gap_m'],gap_time_s=g['closest_s'],road_margin_m=g['minimum_edge_m'],independent_diff_mm=g['obb_error_mm'],
        v_mean_kmh=g['v_mean_kmh'],min_ttc_s=g['min_ttc_s'],jerk_rms=g['jerk_rms'],plan_brake_s=g['plan_brake_frames']*.025,
        solver_nonzero=int(m['solver_nonzero']),max_p2_error=v['p2_error_m'],max_p1_error=v['p1_error_m'],
        t_first_neg_3p05=first(tm,np.min(steps[:,:,0],axis=1)<-1e-7),t_first_neg_1p25=first(tm,np.min(steps[:,:25,0],axis=1)<-1e-7),
        t_first_neg_0p2=first(tm,p[:,0,0]<s[:,1]-1.e-7),t_first_raw_neg_0p2=first(tm,net[:,0,0]<s[:,1]-1.e-7),
        input_sha=sha(f/'verified.json'),actor_sha=g['actor_history_sha256'])
    records=[]
    for k in range(83,119):
        y=s[k+4,1:3]
        gain=p[k,:,0]-s[k,1]
        speed=s[k,3]
        records.append(dict(variant=sc,arm=arm,seed=g['seed'],t=tm[k],obs_vx=speed,
            true_dx=y[0]-s[k,1],net_dx=net[k,0,0]-s[k,1],fed_dx=gain[0],raw_dx_err=net[k,0,0]-y[0],
            dx_err=p[k,0,0]-y[0],dy_err=p[k,0,1]-y[1],delta_to_linear_3s=gain[14]-3*speed,
            x_negative_steps=int((steps[k,:,0]<-1.e-7).sum()),
            within_pre_contact=int(first_hit is None or tm[k+4]<first_hit-1.e-6)))
    return rr,records
def main():
    if not __debug__:raise ValueError('checks required')
    manifest=load(D/'manifest.json')
    assert sha(D/'projection.py')==manifest['project'] and sha(D/'diagnose.py')==manifest['adapter']
    assert sha(A/'manifest.json')==manifest['parent']
    rows0=[];samples=[]
    for sc,arm,i in manifest['cases']:
        m,r=measure(sc,arm,i,manifest)
        rows0.append(m);samples.extend(r)
    z=pd.DataFrame(rows0);e=pd.DataFrame(samples)
    assert (z.groupby(['variant','seed']).actor_sha.nunique()==1).all() and len(z)==27
    assert len(e)==27*36
    g=[]
    for (sc,arm),a in z.groupby(['variant','arm'],sort=False):
        b=e[(e.variant==sc)&(e.arm==arm)]
        g.append(dict(variant=sc,arm=arm,cases=len(a),success=a.success.sum(),hit=a.hit.sum(),offroad=a.offroad.sum(),fault=a.fault.sum(),
            plan6=a.first_plan6_s.notna().sum(),avg_gap_m=a.gap_m.mean(),worst_gap_m=a.gap_m.min(),min_road_margin_m=a.road_margin_m.min(),
            v_mean_kmh=a.v_mean_kmh.mean(),jerk_rms=a.jerk_rms.mean(),all_before_contact=int(b.within_pre_contact.min()),
            first_point_rmse_x_m=np.sqrt((b.dx_err**2).mean()),first_point_rmse_y_m=np.sqrt((b.dy_err**2).mean()),
            raw_rmse_x_same_input=np.sqrt((b.raw_dx_err**2).mean()),dx_3s_departure_from_linear_m=b.delta_to_linear_3s.abs().mean()))
    res=pd.DataFrame(g)
    for name,tbl in [('cases.csv',z),('precontact.csv',e),('results.csv',res)]:
        tbl.to_csv(D/name,index=False,encoding='utf-8-sig',float_format='%.12g')
    print(res.round(4).to_string(index=False))
    print(z[['variant','arm','seed','success','hit','offroad','fault','first_plan6_s','first_contact_s','gap_m','t_first_neg_3p05','t_first_neg_0p2']].iloc[:9].to_string(index=False))
    print('max errors',z.independent_diff_mm.max(),z.max_p2_error.max(),z.max_p1_error.max())
if __name__=='__main__':main()
