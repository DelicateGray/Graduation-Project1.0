"""Confirm the 3 s stability criterion on all 27 remaining paired cases."""
from ablate import *
import ablate
ARM='history_3s'
EXTRA=D/'confirm_3s'
def folder(scene,i):
    return BASE/ARM/str(i) if scene=='BR-02' else EXTRA/'runs'/scene/str(i)/'joint_k2'
def verify(s,i,desc):
    p=folder(s,i)
    obj=ablate.check(p,desc,ARM)
    if s!='BR-02':obj['confirm']=sha(Path(__file__))
    return obj
def main():
    assert sys.argv[1:] in (['--run'],['--verify'])
    assert rc.guard()==read(D/'manifest.json')['gate']
    assert read(BASE/'manifest.json')['script']==sha(D/'ablate.py')
    old=read(D/'manifest.json')
    assert old['launcher']==sha(D/'run_adaptive.py') and old['policy']==sha(D/'policy.py')
    assert old['projection']==sha(D/'projection.py')
    jobs=[(s,i) for s in ['BR-02','CI-7','CO-01',*[q for q in b.REGULAR if q!='CO-01'],'S1-dense','S5-mixed'] for i in (1,2,3)]
    cfg={x:rc.config(*x) for x in jobs}
    card=dict(rule=ARM,parent=sha(BASE/'manifest.json'),script=sha(Path(__file__)),workers=2,
              cases=[dict(case=d['case'],seed=d['seed'],folder=folder(*k).relative_to(D).as_posix()) for k,(_,d) in cfg.items()])
    if sys.argv[1]=='--run':
        EXTRA.mkdir(exist_ok=True)
        if not (EXTRA/'manifest.json').exists():save(EXTRA/'manifest.json',card)
    assert read(EXTRA/'manifest.json')==card
    todo=[]
    for s,i in jobs:
        p=folder(s,i)
        if (p/'verified.json').exists():
            assert verify(s,i,cfg[s,i][1])==read(p/'verified.json')
        elif s!='BR-02' and sys.argv[1]=='--run':todo.append((s,i))
        else:raise ValueError(('Missing run',p))
    if todo:
        net=st.load()
        def run(job):
            s,i=job
            p=folder(s,i);args,desc=cfg[job]
            p.mkdir(parents=True,exist_ok=False)
            args=args+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(p)]
            save(p/'command.json',dict(runner=str(RUNNER),args=args,cwd=str(ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1'),
                 started=now(),intervention=ARM,adapter=sha(D/'ablate.py'),confirm=sha(Path(__file__))))
            st.drive(net,RUNNER,args,ENV,p)
            save(p/'finished.json',dict(ended=now(),returncode=0))
            v=verify(s,i,desc)
            save(p/'verified.json',v)
            print(now(),s,i,v['success'],v['gap_m'],v['ttc_s'],v['modes'],flush=True)
        manager=rc.license_manager()
        try:
            st.Online=Adaptive
            Adaptive.arm=ARM
            with cf.ThreadPoolExecutor(max_workers=2) as pool:list(pool.map(run,todo))
        finally:
            if manager and manager.poll() is None:
                manager.terminate();manager.wait(timeout=15)
    rc.guard();print('Verified 3s 30/30')
if __name__=='__main__':main()
