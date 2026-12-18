"""Paired NP40 solver experiment, driver compatible with the archived six-seed run."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from build import *
D=Path(__file__).resolve().parent
EXE=D/'fair.exe' 
import sys,concurrent.futures as cf
OLD=D.parent.parent/'mgs_lateral_6seed'
sys.path.insert(0,str(OLD))
from run_six import a,rc,st,b,Lateral,ENV,setup,ids,ROOT,save,now
SC=['CI-7','BR-02','S5-mixed','LC-01']
def plan():
    head,index,cases=setup()
    checks()
    assert all(sha(k)==v for k,v in read(D/'build.json')['hashes'].items())
    jobs=[]
    def add(s,i,arm):
        cfg='joint_k2' if arm in ('J','B','C','D') else 'ch3only'
        row,=[r for r in index if (r['scene'],r['run_id'],r['arm'])==(s,i,cfg)]
        args=b.cmd(s,i,cfg)
        old=Path(row['path'])
        expected=cases[row['case']]
        assert read(old/'scenario.json')==expected
        path=D/'runs'/s/str(i)/arm
        jobs.append(dict(arm=arm,scene=s,run_id=i,seed=row['seed'],case=row['case'],path=str(path),base=str(old),
                     archive=sha(old/'verified.json'),args=args))
    for i in ids:
        for s in SC:
            for arm in ('D','C'):add(s,i,arm)
    add('CI-7',1,'V')
    add('CI-7',1,'J')
    assert len(jobs)==50
    desc=dict(build=sha(D/'build.json'),code=sha(__file__),original=head,workers=2,jobs=jobs)
    card=D/'experiment.json'
    if not card.exists():
        def check_desc(j):
            d=json.loads(subprocess.check_output([str(EXE),*j['args'],'--describe-case'],cwd=ROOT,env=dict(ENV,FAIR_ARM=j['arm'])))
            assert d==cases[j['case']]
        with cf.ThreadPoolExecutor(max_workers=4) as pool:list(pool.map(check_desc,jobs))
        save(card,desc)
    assert read(card)==desc
    return jobs,cases
def main():
    assert sys.argv[1] in ('smoke','all','verify')
    jobs,cases=plan()
    if sys.argv[1]=='smoke':jobs=jobs[:7]
    todo=[]
    def verify(j):
        p=Path(j['path'])
        assert read(p/'finished.json')['returncode']==0
        v=a.check(p,cases[j['case']],'lateral_only')
        assert v['modes'][2]==0 and v['control_steps']==round(40*cases[j['case']]['duration_s'])+1
        v.update(arm=j['arm'],runner=sha(EXE),launcher=sha(__file__),run_id=j['run_id'])
        assert read(p/'command.json')['env']==dict(b.TRACES,RP_MGS_PIPE='1',FAIR_ARM=j['arm'])
        return v
    for j in jobs:
        p=Path(j['path'])
        if (p/'verified.json').exists():
            if sys.argv[1]=='verify':assert read(p/'verified.json')==verify(j)
            else:assert read(p/'verified.json')['runner']==sha(EXE)
        elif sys.argv[1]=='verify':raise FileNotFoundError(p)
        else:todo.append(j)
    print(now(),'checked inputs; pending',len(todo),flush=True)
    if not todo:return
    net=st.load()
    def run(j):
        p=Path(j['path'])
        if not (p/'finished.json').exists():
            p.mkdir(parents=True,exist_ok=False)
            args=j['args']+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(p)]
            save(p/'command.json',dict(runner=str(EXE),args=args,cwd=str(ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1',FAIR_ARM=j['arm']),
                started=now(),intervention='lateral_only',adapter=sha(a.FILE),launcher=sha(__file__),seed=j['seed'],run_id=j['run_id']))
            st.drive(net,EXE,args,dict(ENV,FAIR_ARM=j['arm']),p)
            save(p/'finished.json',dict(ended=now(),returncode=0))
        v=verify(j)
        save(p/'verified.json',v)
        print(now(),j['scene'],j['run_id'],j['arm'],v['success'],v['collision'],v['gap_m'],v['ttc_s'],flush=True)
    manager=rc.license_manager()
    service=st.Online
    try:
        st.Online=Lateral
        with cf.ThreadPoolExecutor(max_workers=2) as pool:
            list(pool.map(run,todo[:2]))
            list(pool.map(run,todo[2:]))
    finally:
        st.Online=service
        if manager and manager.poll() is None:manager.terminate();manager.wait(timeout=15)
    checks()
    print(now(),'verified',len(jobs),flush=True)
if __name__=='__main__':main()
