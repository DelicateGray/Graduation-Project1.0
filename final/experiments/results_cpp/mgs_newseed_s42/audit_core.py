"""Read-only recheck of P2 archives and main MGS packets, pooled wall timings."""
from pathlib import Path
import csv,sys,json
D=Path(__file__).resolve().parent
P=D.parent/'p2_matrix_1216'
sys.path.insert(0,str(D.parent/'mgs_hd_causal_v1_s42'))
from compare_loops import geo,sha,load,rows,timings,audit_steps,np
def write(name,data):
    with (D/name).open('w',newline='',encoding='utf-8-sig') as z:
        w=csv.DictWriter(z,fieldnames=list(dict.fromkeys(k for r in data for k in r)))
        w.writeheader();w.writerows(data)
def audit():
    assert __debug__
    h=load(P/'manifest.json')
    ev=load(P/'run_evidence.json')
    assert h['runner_sha256']==sha(Path(h['runner']))==load(D/'manifest.json')['p2']
    for k,v in h['car_inputs'].items():assert sha(Path(v['path']))==v['sha256']
    for name,digest in h['sources'].items():
        assert sha(P/'frozen'/name)==digest,name
    for name,digest in ev['files_sha256'].items():assert sha(P/name)==digest,name
    out=dict(archive_sha256=sha(P/'run_evidence.json'),frozen_source_files=len(h['sources']),original_runs=ev['count'],original_files=len(ev['files_sha256']),car_inputs=len(h['car_inputs']))
    print(out,flush=True)
    return out
def analyse():
    info=audit()
    head=load(D/'manifest.json')
    pq=[];times=[]
    for arm in head['arms']:
        steps=[]
        for item in head['cases']:
            s,i=item['scene'],item['i']
            p=D/'runs'/s/str(i)/arm
            v=load(p/'verified.json')
            assert v['runner']==head['runner'] and v['checkpoint']==head['model']
            assert all(sha(p/k)==h for k,h in v['files'].items())
            tr=geo.read_trace(p)
            log=(p/'carsim_tmp'/v['case']/'out/LastRun_log.txt').read_text(errors='replace')
            counts={};z=audit_steps(p,tr,counts)
            steps.extend(z)
            with np.load(p/'raw5s.npz') as f:state,raw,code=f['state'],f['xy'],f['code']
            a=np.load(p/'neural_xy.npy')
            modes=np.load(p/'mode.npy')
            t,j=np.where(code==1)
            m=modes[t,j]
            x=state[t,j+1,1]
            assert np.array_equal(raw[t,j,:,1],a[t,j,:,1])
            tt=t[m==2];jj=j[m==2]
            if len(tt):
                recent=state[tt[:,None]+np.arange(-60,1),jj[:,None]+1,3]
                assert (np.ptp(recent,axis=1)<=.2).all()
                v0=recent[:,-1]
                acc=np.load(p/'accel.npy')[tt,jj]
                assert (np.abs(.2*np.cumsum(acc,axis=1)).max(axis=1)<=np.maximum(.25,.1*v0)+1.e-7).all()
            q=dict(方案=arm,场景=s,组号=i,run_id=item['run_id'],seed=v['seed'],控制帧=len(z),
                   轮胎外推提示=int(any('_TIRE_' in l and 'extrapolated' in l for l in log.splitlines())),
                   网络轨迹数=len(m),不改=sum(m==0),横向分支=sum(m==1),低速分支=sum(m==2),
                   横向首触发_s=t[m==1][0]*.05 if any(m==1) else '',横向末触发_s=t[m==1][-1]*.05 if any(m==1) else '',
                   低速首触发_s=tt[0]*.05 if len(tt) else '',低速末触发_s=tt[-1]*.05 if len(tt) else '',
                   超25ms=sum(w['e2e_ms']>25 for w in z),超50ms=sum(w['e2e_ms']>50 for w in z),
                   最大重采样误差_m=max(max(w['p2_max_error_m'],w['p1_max_error_m']) for w in z))
            for name,xy in [('原始',a),('发出',raw)]:
                dx=np.diff(np.column_stack([x,xy[t,j,:,0]]),axis=1)
                q[name+'首段倒退']=int(sum(dx[:,0]<-1.e-6))
                q[name+'3秒内倒退段']=int((dx[:,:15]<-1.e-6).sum())
                q[name+'5秒内倒退段']=int((dx<-1.e-6).sum())
                q[name+'3秒内最小段位移_m']=float(dx[:,:15].min())
            pq.append(q)
        times.extend(timings(arm,steps))
    assert len(pq)==60
    write('逐组触发与倒退复核.csv',pq);write('端到端分阶段耗时.csv',times)
    info.update(groups=len(pq),frames=sum(q['控制帧'] for q in pq),manifest=sha(D/'manifest.json'))
    (D/'archive_check.json').write_text(json.dumps(info,indent=2))
    for a in head['arms']:
        print(a,{k:sum(q[k] for q in pq if q['方案']==a) for k in ['控制帧','轮胎外推提示','网络轨迹数','横向分支','低速分支','原始3秒内倒退段','发出3秒内倒退段','超25ms']})
if __name__=='__main__':
    if sys.argv[1:]==['--p2']:audit()
    else:analyse()
