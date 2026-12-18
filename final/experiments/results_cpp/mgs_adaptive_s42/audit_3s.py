"""Pooled timing, same-input checks and prediction diagnostics for the independent 3 s arm."""
import sys,json,csv
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
from compare_loops import geo,load,sha,rows,timings,audit_steps,ARM
def main():
    cases=load(D/'confirm_3s/manifest.json')['cases']
    assert len(cases)==len(set(x['case'] for x in cases))==30
    packets=[];steps=[];observations=[];tires=0
    for item in cases:
        f=D/item['folder']
        cfg=load(f/'scenario.json')
        job=cfg['case'];sc=job.split('_')[1];i=int(job[-1])
        main=D/'runs'/sc/str(i)/ARM
        assert load(main/'scenario.json')==cfg
        v=load(f/'verified.json')
        assert v['adapter']==sha(D/'ablate.py') and v['intervention']=='history_3s'
        assert job==item['case'] and v['seed']==item['seed']
        assert v['policy']==sha(D/'policy.py') and v['projection']==sha(D/'projection.py')
        for k,s in v['files'].items():assert sha(f/k)==s
        tr=geo.read_trace(f)
        z={};steps.extend(audit_steps(f,tr,z))
        text=(f/'carsim_tmp'/job/'out/LastRun_log.txt').read_text(errors='replace')
        tires+=int(any('_TIRE_' in s and 'extrapolated' in s for s in text.splitlines()))
        with np.load(f/'raw5s.npz') as r:xy,code,state=r['xy'],r['code'],r['state']
        m=np.load(f/'mode.npy');raw=np.load(f/'neural_xy.npy')
        if sc!='BR-02':
            assert geo.history_hashes(tr)==geo.history_hashes(geo.read_trace(main))
            assert np.array_equal(np.load(main/'mode.npy'),m)
            with np.load(main/'raw5s.npz') as l:
                assert np.array_equal(l['xy'],xy,equal_nan=True)
        t,j=np.where(code==1)
        p=state[t,j+1,1]
        event=m[t,j]
        assert np.array_equal(raw[t,j,:,1],xy[t,j,:,1])
        ax=np.load(f/'accel.npy')[t,j]
        v0=state[t,j+1,3]
        vel=v0[:,None]+.2*np.cumsum(ax,axis=1)
        active=event>0
        assert np.isfinite(ax[active]).all() and np.isnan(ax[~active]).all()
        if active.any():
            assert np.min(vel[active])>=-1.e-7 and np.min(ax[active])>=-5.000001 and np.max(ax[active])<3.000001
        if (event==2).any():
            mask=event==2
            assert np.all(np.max(abs(vel[mask]-v0[mask,None]),axis=1)<=np.maximum(.25,.1*v0[mask])+1e-7)
            assert (np.ptp(state[t[mask,None]+np.arange(-60,1),j[mask,None]+1,3],axis=1)<=.2).all()
        q=dict(场景=sc,序号=i,种子=cfg['seed'],神经轨迹数=len(t),横向模式=sum(event==1),低速模式=sum(event==2),
               成功=v['success'],故障停车=int((tr['control_source']==4).any()),超时25ms=sum(int(w['e2e_ms']>25) for w in steps[-len(tr['t']):]))
        for name,z in [('修正前',raw),('修正后',xy)]:
            dx=np.diff(np.column_stack([p,z[t,j,:,0]]),axis=1)
            q[name+'首点倒退']=int(sum(dx[:,0]<-1.e-6))
            q[name+'3s倒退段']=int((dx[:,:15]<-1.e-6).sum())
            q[name+'5s倒退段']=int((dx<-1.e-6).sum())
        packets.append(q)
        if sc=='BR-02':
            a=geo.Vehicle(tr,'ego_',*geo.EGO);b=geo.Vehicle(tr,'a1_',cfg['actors'][0]['length'],cfg['actors'][0]['width'])
            road=b.x-a.x-b.ext_x-a.ext_x;ego_speed=tr['ego_vx']*a.c-tr['ego_vy']*a.s
            w=tr['t']>=10.4
            if i==2:
                print('Follow',min(road[w]),np.mean(road[w]),max(road[w]),np.mean(ego_speed[w])*3.6,np.sqrt(np.mean((ego_speed[w]-2)**2)))
                assert np.max(abs(ego_speed[w]-2))<.25 and (tr['solver_status'][w]==0).all()
            observations.extend([dict(序号=i,时刻_s=tr['t'][k],自车道路纵速_kmh=ego_speed[k]*3.6,前车纵速_kmh=tr['a1_vx'][k]*3.6,
               投影纵距_m=road[k],横向位置_m=a.y[k],控制来源=tr['control_source'][k],求解状态=tr['solver_status'][k],前车最新修正模式=m[k//2,0]) for k in range(len(w))])
    pool=timings('ALL',steps)
    for name,content in [('稳定3秒预测审计.csv',packets),('稳定3秒时延.csv',pool),('稳定3秒急刹时序.csv',observations)]:
        with (D/name).open('w',newline='',encoding='utf-8-sig') as f:
            cw=csv.DictWriter(f,list(dict.fromkeys(k for row in content for k in row)));cw.writeheader();cw.writerows(content)
    totals={k:int(sum(r[k] for r in packets)) for k in list(packets[0])[3:]}
    print(totals,'tire warnings',tires,'control steps',len(steps))
    print([(v['phase'],v['e2e_ms_p95'],v['e2e_ms_over25']) for v in pool])
    (D/'稳定3秒审计.json').write_text(json.dumps(dict(totals=totals,tire_warnings=tires,steps=len(steps)),ensure_ascii=False,indent=2),encoding='utf8')
if __name__=='__main__':main()
