"""Frozen lateral-only matrix. --prepare validates old and new cases. --run fills gaps. --verify replays packets and reads existing outcomes only."""
from pathlib import Path
import sys,json,subprocess,concurrent.futures as cf
D=Path(__file__).resolve().parent
N=D.parent/'mgs_newseed_s42'
sys.path.insert(0,str(N))
import run_new as n
from run_new import rc,b,st,a,sha,save,read,now,exe,ROOT,ENV,K,Lateral
ids=[1,2,3,*n.ids]
SC=['CI-7','BR-02','CO-01','CI-01','LC-01','DN-01','BS-01','CH-01','S1-dense','S5-mixed']
ARMS=['ch3only','ch4only','joint_k2']
WORKERS=2
def path(s,i,arm):
    if arm=='joint_k2':
        if i>3:return N/'runs'/s/str(i-3)/'lateral_only','direct'
        if s=='BR-02':return K/'ablation'/'lateral_only'/str(i),'direct'
        return K/'confirm_3s/runs'/s/str(i)/arm,'equivalent'
    if arm=='ch3only' and i>3 and s=='CI-7':return N/'controls'/s/str(i-3)/'ch3_lat','direct'
    return D/'runs'/s/str(ids[i-1])/arm,'new'
def freeze():
    original=n.frozen()
    base=read(N/'manifest.json')
    assert all(base[k]==v for k,v in original.items())
    return dict(source=sha(N/'manifest.json'),runner=sha(exe),model=rc.HASH,p2=b.P2,workers=WORKERS,
        original_runner=sha(rc.RUNNER),launcher=sha(Path(__file__)),adapter=sha(K/'ablate.py'),policy=sha(K/'policy.py'),
        projection=sha(K/'projection.py'),service=sha(st.HERE/'stream.py'),stats=sha(st.STATS),intervention='lateral_only',
        ids=ids,arms=ARMS,scenes=SC,steps='CarSim; joint_k2, ch3only and ch4only; current inputs only; external 6D MGS, 5 s at 5 Hz, resampled to 3.05 s')
def make():
    head=freeze();new=read(N/'cases.json')
    def desc(job):
        s,i,arm=job
        run_id=ids[i-1];args=b.cmd(s,run_id,arm)
        d=n.describe(args)
        prior=read(b.folder(s,(i-1)%3+1,arm)/'scenario.json')
        prior.update(prediction_mode=0,scheduled_oracle=False,input_profile='mgs_pipe_v1',oracle_fill=False)
        if i>3:
            joint=new['CH5_%s_joint_k2_run%d'%(s,run_id)]
            prior.update(case=args[3],actors=joint['actors'],seed=joint['seed'])
        assert d==prior,(job,{k:(d.get(k),prior.get(k)) for k in d if d.get(k)!=prior.get(k)})
        assert (d['planner_mode'],d['controller_mask'])==dict(ch3only=(0,1),ch4only=(2,5),joint_k2=(0,5))[arm]
        p,origin=path(s,i,arm)
        row=dict(scene=s,i=i,run_id=run_id,seed=d['seed'],arm=arm,path=str(p),reuse=origin!='new',source=origin,case=d['case'])
        if row['reuse']:
            v=read(p/'verified.json')
            assert read(p/'scenario.json')==d
            assert v['case']==d['case'] and v['seed']==d['seed'] and v['modes'][-1]==0
            assert v['intervention']==('history_3s' if origin=='equivalent' else 'lateral_only')
            assert v['checkpoint']==head['model'] and all(v[k]==head[k] for k in ['adapter','policy','projection','service'])
            assert v['runner']==head['original_runner' if i<=3 else 'runner']
            row['archive_sha256']=sha(p/'verified.json')
        return row,d
    jobs=[(s,i,m) for s in SC for i in range(1,7) for m in ARMS]
    with cf.ThreadPoolExecutor(max_workers=4) as pool:records=list(pool.map(desc,jobs))
    index=[r[0] for r in records];cases={r['case']:d for r,d in records}
    assert len(cases)==len(index)==len(set(r['path'] for r in index))==180 and sum(r['reuse'] for r in index)==63
    for j in range(0,len(records),3):
        ds=[q[1] for q in records[j:j+3]]
        assert all(all(c[k]==ds[0][k] for k in b.PAIR) for c in ds)
    save(D/'index.json',index);save(D/'cases.json',cases)
    save(D/'manifest.json',dict(head,index=sha(D/'index.json'),cases=sha(D/'cases.json')))
    print('Matched all 180 case descriptions. 36 direct, 27 equivalent candidates, 117 new.',flush=True)
def setup():
    assert __debug__
    head=freeze()
    assert read(D/'manifest.json')==dict(head,index=sha(D/'index.json'),cases=sha(D/'cases.json'))
    return head,read(D/'index.json'),read(D/'cases.json')
def verify(r,case,head):
    p=Path(r['path'])
    arg=b.cmd(r['scene'],r['run_id'],r['arm'])
    cmd=read(p/'command.json')
    assert cmd['args'][:len(arg)]==arg and cmd['env']==dict(b.TRACES,RP_MGS_PIPE='1')
    assert read(p/'finished.json')['returncode']==0
    v=a.check(p,case,'lateral_only')
    assert v['modes'][-1]==0
    if r['reuse']:
        old=read(p/'verified.json')
        assert sha(p/'verified.json')==r['archive_sha256']
        assert sha(Path(cmd['runner']))==old['runner']
        for k in v:
            if k not in ['runner','intervention']:assert v[k]==old[k],(p,k)
    else:
        assert cmd['runner']==str(exe) and cmd['intervention']==head['intervention']
        v.update(runner=head['runner'],launcher=head['launcher'],run_id=r['run_id'])
    return v
def run(mode):
    head,index,cases=setup()
    todo=[]
    for r in index:
        if mode=='--reuse' and not r['reuse']:continue
        if mode=='--run' and r['reuse']:continue
        p=Path(r['path'])
        if (p/'verified.json').exists():
            v=verify(r,cases[r['case']],head)
            if not r['reuse']:assert v==read(p/'verified.json')
        elif mode=='--run':todo.append(r)
        else:raise FileNotFoundError(p)
    if todo:
        net=st.load()
        service=st.Online;st.Online=Lateral
        def one(r):
            p=Path(r['path']);d=cases[r['case']]
            args=b.cmd(r['scene'],r['run_id'],r['arm'])+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(p)]
            p.mkdir(parents=True,exist_ok=False)
            save(p/'command.json',dict(runner=str(exe),args=args,cwd=str(ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1'),
                 started=now(),intervention='lateral_only',adapter=head['adapter'],launcher=head['launcher'],seed=d['seed'],run_id=r['run_id']))
            st.drive(net,exe,args,ENV,p)
            save(p/'finished.json',dict(ended=now(),returncode=0))
            v=verify(r,d,head)
            save(p/'verified.json',v)
            print(now(),r['case'],v['success'],v['gap_m'],v['ttc_s'],v['modes'],flush=True)
        manager=rc.license_manager()
        try:
            with cf.ThreadPoolExecutor(max_workers=WORKERS) as pool:
                list(pool.map(one,todo[:2]))
                list(pool.map(one,todo[2:]))
        finally:
            st.Online=service
            if manager and manager.poll() is None:
                manager.terminate();manager.wait(timeout=15)
    assert freeze()==head
    print(now(),mode,'checked',{'--reuse':63,'--run':117,'--verify':180}[mode],flush=True)
if __name__=='__main__':
    assert sys.argv[1:] in (['--run'],['--prepare'],['--reuse'],['--verify'])
    if sys.argv[1]=='--prepare':make()
    else:run(sys.argv[1])
