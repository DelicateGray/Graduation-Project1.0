"""Read only verified trials. Cache per-run measurements with the SHA-256 of the original evidence."""
import csv,sys,json,hashlib,math,statistics,os,time
from pathlib import Path
from collections import Counter
from itertools import groupby
D=Path(__file__).resolve().parent
P=D.parent/'p2_matrix_1216'
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
from compare_loops import geo,load,sha,rows,np
from summarize import num
ROOT=D/'audit'
HEAD=load(D/'manifest.json')
INDEX=load(D/'index.json')
CASES=load(D/'cases.json')
ARMS=HEAD['arms']
SC=HEAD['scenes']
REG=SC[2:8]
FOC=[SC[0],SC[1],*SC[-2:]]
METHODS={a:v for a,v in zip(ARMS,('第三章单独','第四章单独','第五章联合'))}
COHORT={True:'原3组',False:'新3组'}
SELF=sha(Path(__file__))
def write(name,data):
    data=list(data)
    assert data,name
    with (D/name).open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,list(dict.fromkeys(k for item in data for k in item)))
        writer.writeheader();writer.writerows(data)
def key(q):
    return dict(场景=q['scene'],批次=COHORT[q['i']<=3],编号=q['run_id'],实际种子=q['seed'],方法=METHODS[q['arm']])
def status(q,trace,p):
    calls=[s.split()[1:] for s in (p/'run.log').read_text(errors='replace').splitlines() if s.startswith('[RP_QP]')]
    counts=Counter()
    retry=0;returned=0;fail=0;bad=[];n=0
    for t,group in groupby(calls,key=lambda x:x[0]):
        k=round(float(t)*40);tr=trace['solver_status'][k]
        assert tr!=-100 and abs(trace['t'][k]-float(t))<1e-7
        n+=1;sub=list(group)
        for j,(_,attempt,outer,hp,it,s1,s2) in enumerate(sub,1):
            assert j==int(attempt)
            if hp=='1':assert it=='50'
            counts[outer,hp]+=1
            if outer!='0' or hp not in ('0','1') or len(sub)>1:
                bad.append({**key(q),'时刻_s':t,'尝试':attempt,'外层':outer,'内层':hp,'内层迭代':it,'该帧最终状态':int(tr),'控制来源':int(trace['control_source'][k])})
        retry+=len(sub)-1
        if tr==0 and sub[-1][3]!='0':returned+=1
        if tr!=0:fail+=1
    assert n==np.sum(trace['solver_status']!=-100)
    return dict(qp_total=len(calls),outer0_inner0=counts['0','0'],outer0_inner1=counts['0','1'],outer4_inner2=counts['4','2'],
        inner_nonzero=sum(v for (_,h),v in counts.items() if h!='0'),outer_nonzero=sum(v for (a,_),v in counts.items() if a!='0'),
        qp_retries=retry,accepted_inner=returned,final_failed=fail,calls_by_status=' '.join('%s/%s=%s'%(a,h,v) for (a,h),v in sorted(counts.items()))),bad
def extract(q):
    s,i,a,p=q['scene'],q['run_id'],q['arm'],Path(q['path'])
    z=load(p/'verified.json');spec=load(p/'scenario.json')
    assert spec==CASES[q['case']] and spec['seed']==z['seed']==q['seed'] and spec['method']==a
    assert spec['input_profile']=='mgs_pipe_v1' and spec['oracle_fill']==spec['scheduled_oracle']==False
    assert z['checkpoint']==HEAD['model'] and z['modes'][2]==0
    if q['reuse']:assert q['archive_sha256']==sha(p/'verified.json')
    else:assert z['launcher']==HEAD['launcher']
    assert z['intervention']==('history_3s' if q['source']=='equivalent' else 'lateral_only')
    assert all(z[k]==HEAD[k] for k in ['adapter','policy','projection','service'])
    expected=('instrumented' if q['source']=='fair' else 'runner') if a=='ch3only' else (
        'original_runner' if a=='joint_k2' and q['i']<=3 else 'history_runner')
    assert z['runner']==HEAD[expected]==sha(Path(load(p/'command.json')['runner'])),q
    assert all(sha(p/f)==digest for f,digest in z['files'].items()),p
    record,=rows(p/'metrics_ch5kernel_carsim.csv')
    assert record['metrics_valid']=='1' and record['name']==q['case'] and record['error']=='0'
    met={k:num(v) for k,v in record.items()}
    g,lt,y,bg,events,br=geo.inspect(p,s,i,a)
    tr=geo.read_trace(p)
    st,bad=status(q,tr,p)
    assert not st['accepted_inner'],(q,st)
    assert st['outer0_inner0']+st['outer0_inner1']+st['outer4_inner2']==st['qp_total']
    assert float(record['t_end'])==spec['duration_s'] and int(record['stopped_early'])==0
    assert st['final_failed']==met['solver_nonzero'] and met['solver_attempts']==st['qp_total']-st['qp_retries']
    assert int(not met['collision'] and not met['offroad'] and not met['fault_stop_frames'] and met['solver_attempts'] and met['solver_nonzero']/met['solver_attempts']<.05)==met['success']
    assert met['success']==z['success'] and met['min_gap_m']==z['gap_m']
    raw=rows(p/'mgs_steps.csv')
    assert len(raw)==len(tr['t'])==z['control_steps']
    time_ms=np.asarray([float(m['e2e_ms']) for m in raw])
    assert np.isfinite(time_ms).all() and (time_ms>=0).all()
    seq=np.arange(len(raw))
    assert all(int(m['k'])==k and int(m['seq'])==k//2 and int(m['refresh'])==int(k%2==0) and int(m['status'])==int(tr['step_status'][k]) for k,m in enumerate(raw))
    assert max(z['p2_error_m'],z['p1_error_m'])<1e-7 and z['invalid_cv']==0
    cslog=(p/'carsim_tmp'/spec['case']/'out/LastRun_log.txt').read_text(errors='replace')
    tire=any('_TIRE_' in l and 'extrapolated' in l for l in cslog.splitlines())
    net=z['network_packets']
    assert sum(z['modes'])==net
    barrier=tr.get('barrier_valid',np.zeros(len(raw)))>0
    assert (a=='ch3only')==('barrier_valid' not in tr)
    r={**q,**g,**met,**st}
    r.update(frames=len(raw),tire=int(tire),replanned=int(tr['replanned'].sum()),plan6=int(np.sum((tr['plan_status']==6)&(tr['replanned']>0))),
        net=net,lat=z['modes'][1],hist_cv=z['history_cv'],invalid_cv=z['invalid_cv'],tire_lines=cslog.count('_TIRE_'),
        p12_error=max(z['p1_error_m'],z['p2_error_m']),e2e_mean=time_ms.mean(),e2e_p95=np.sort(time_ms)[math.ceil(.95*len(time_ms))-1],
        e2e_max=time_ms.max(),over25=int((time_ms>25).sum()),over50=int((time_ms>50).sum()),
        barrier_frames=int(barrier.sum()),barrier_negative=int((barrier&(tr['barrier_min_residual'] < -1e-6)).sum()) if 'barrier_min_residual' in tr else None,
        h_violation=int((met['h_neg_s'] or 0)>0),fault=int(met['fault_stop_frames']>0),min_edge=g['minimum_edge_m'])
    r.update({k:(v.item() if isinstance(v,np.generic) else v) for k,v in r.items()})
    return dict(metrics=r,qp_bad=bad,background=bg,episodes=events,br=br,times=lt,y=y.tolist(),latency_ms=time_ms.tolist(),
        collector=SELF,stamp=sha(p/'verified.json'))
def cached(q):return ROOT/(q['case']+'.json')
def asjson(obj):
    if isinstance(obj,np.generic):return obj.item()
    raise TypeError(type(obj))
def prepare():
    assert __debug__ and sha(D/'index.json')==HEAD['index'] and sha(D/'cases.json')==HEAD['cases']
    ROOT.mkdir(exist_ok=True)
    done=set()
    while True:
        for q in INDEX:
            if q['case'] in done:continue
            path=Path(q['path'])/'verified.json'
            if not path.exists():continue
            f=cached(q)
            if not f.exists() or load(f)['collector']!=SELF:
                item=extract(q)
                text=json.dumps(item,ensure_ascii=False,default=asjson,allow_nan=False)
                tmp=f.with_suffix('.tmp')
                tmp.write_text(text,encoding='utf-8');tmp.replace(f)
            assert load(f)['stamp']==sha(path)
            done.add(q['case'])
            if len(done)%15==0:print('validated',len(done),q['case'],flush=True)
        if len(done)==len(INDEX) or '--follow' not in sys.argv:break
        time.sleep(6)
    print('Done',len(done),flush=True)
if __name__=='__main__':prepare()
