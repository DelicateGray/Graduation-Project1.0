"""Matched Chapter 3 controls for CI-7. Vary prediction source only. Not part of the 180 primary records."""
from run_six import *
T=D/'prediction_controls'
def cases_ci():
    head,index,descs=setup()
    jobs=[]
    for r in index:
        if r['scene']!='CI-7' or r['arm']!='ch3only':continue
        for label in ('native','raw'):
            old=label=='native' and r['i']<=3
            p=b.folder('CI-7',r['i'],'ch3only') if old else T/str(r['run_id'])/label
            spec=descs[r['case']].copy()
            args=b.cmd('CI-7',r['run_id'],'ch3only')
            if label=='native':
                ref=read(b.folder('CI-7',1,'ch3only')/'scenario.json')
                ref.update(case=r['case'],seed=r['seed'],actors=spec['actors'])
                spec=ref
                assert json.loads(subprocess.check_output([str(exe),*args,'--describe-case'],env=b.ENV,cwd=ROOT))==spec
            jobs.append(dict(path=str(p),label=label,old=old,desc=spec,args=args,run_id=r['run_id']))
    assert len(jobs)==12 and sum(t['old'] for t in jobs)==3
    return dict(jobs=jobs,script=sha(Path(__file__)),runner=head['runner'],parent=sha(D/'manifest.json'))
def check(j):
    p=Path(j['path']);cfg=j['desc']
    assert read(p/'scenario.json')==cfg
    if j['label']=='raw':return dict(rc.verify(p,cfg),runner=sha(exe),label='raw')
    m,=b.rows(p/'metrics_ch5kernel_carsim.csv')
    assert m['name']==cfg['case'] and m['plant']=='carsim' and m['error']=='0' and m['metrics_valid']=='1'
    tr=b.rows(p/'traj'/(m['name']+'.csv'))
    assert len(tr)==601 and all(abs(float(r['t'])-.025*k)<1e-7 for k,r in enumerate(tr))
    assert (p/'carsim_tmp'/m['name']/'out/LastRun_log.txt').stat().st_size>0
    if j['old']:
        v=read(p/'verified.json')
        assert v['exe']==b.P2 and all(sha(p/k)==h for k,h in v['hashes'].items())
        return v
    return dict(case=cfg['case'],seed=cfg['seed'],success=int(m['success']),gap_m=float(m['min_gap_m']),
        files={f.relative_to(p).as_posix():sha(f) for f in p.rglob('*') if f.is_file() and f.name!='verified.json'},runner=sha(exe),label='native')
def main():
    assert sys.argv[1:] in (['--prepare'],['--run'],['--verify'])
    info=cases_ci()
    if sys.argv[1]=='--prepare':T.mkdir(exist_ok=True);save(T/'index.json',info)
    assert read(T/'index.json')==info
    jobs=[]
    for j in info['jobs']:
        f=Path(j['path'])/'verified.json'
        if f.exists():assert check(j)==read(f)
        else:jobs.append(j)
    if sys.argv[1]=='--prepare':print(len(jobs),'missing',flush=True);return
    if jobs:
        assert sys.argv[1]=='--run' and all(not j['old'] for j in jobs)
        net=st.load()
        def one(j):
            p=Path(j['path']);p.mkdir(parents=True,exist_ok=False)
            args=j['args']+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(p)]
            native=j['label']=='native'
            save(p/'command.json',dict(runner=str(exe),args=args,cwd=str(ROOT),env=b.TRACES if native else dict(b.TRACES,RP_MGS_PIPE='1'),
                started=now(),source=j['label'],launcher=info['script']))
            if native:
                with (p/'run.log').open('wb') as log,(p/'stdout.log').open('wb') as out:
                    subprocess.run([str(exe),*args],env=b.ENV,cwd=ROOT,stderr=log,stdout=out,timeout=240,check=True)
            else:st.drive(net,exe,args,ENV,p)
            save(p/'finished.json',dict(ended=now(),returncode=0))
            v=check(j);save(p/'verified.json',v)
            print(now(),j['run_id'],j['label'],v['success'],v['gap_m'],flush=True)
        manager=rc.license_manager()
        try:
            for j in jobs:one(j)
        finally:
            if manager and manager.poll() is None:manager.terminate();manager.wait(timeout=15)
    freeze()
    print('Checked 12/12 independent reference runs')
if __name__=='__main__':main()
