"""Blind paired CarSim evaluation. Run --prepare once, then --run. --verify never launches CarSim."""
import sys, json, subprocess
from pathlib import Path
from build_new import D,ids,exe,R
K=D.parent/'mgs_adaptive_s42'
sys.path.insert(0,str(K))
import ablate as a
from ablate import rc,b,st,sha,save,read,now,ENV,ROOT,cf
ARMS=['lateral_only','history_3s']
SC=['BR-02','CI-7','CO-01',*[s for s in b.REGULAR if s!='CO-01'],'S1-dense','S5-mixed']
class Lateral(a.Adaptive):arm='lateral_only'
class Full(a.Adaptive):arm='history_3s'
def folder(s,i,arm):return D/'runs'/s/str(i)/arm
def describe(args):
    return json.loads(subprocess.check_output([str(exe),*args,'--describe-case'],cwd=ROOT,env=ENV))
def frozen():
    assert __debug__
    build=read(R/'build.json');history=read(D/'seed_audit.json')
    assert history['run_ids']==ids==build['run_ids'] and not history['errors']
    assert all(sha(Path(k))==h for k,h in build['inputs'].items()) and sha(exe)==build['runner']
    old=read(K/'manifest.json')
    assert rc.guard()==old['gate']
    assert sha(K/'ablate.py')==read(K/'ablation/manifest.json')['script']
    assert sha(K/'run_adaptive.py')==old['launcher']
    for n in ['projection','policy']:assert sha(K/(n+'.py'))==old[n]
    assert sha(K/'confirm.py')==read(K/'confirm_3s/manifest.json')['script']
    return dict(gate=old['gate'],p2=b.P2,runner=sha(exe),launcher=sha(Path(__file__)),build=sha(R/'build.json'),
        seed_check=sha(D/'seed_audit.json'),adapter=sha(K/'ablate.py'),policy=old['policy'],projection=old['projection'],
        model=rc.HASH,stats_sha=sha(st.STATS),arms=ARMS,run_ids=ids,workers=2)
def get_jobs():
    return [(s,i) for s in SC for i in (1,2,3)]
def inputs(prepare):
    head=frozen()
    history=read(D/'seed_audit.json')
    jobs=get_jobs()
    def pair(k):
        s,i=k
        orig,prior=rc.config(s,i)
        assert describe(orig)==prior,(s,i)
        args=b.cmd(s,ids[i-1],'joint_k2')
        d=describe(args)
        changes={n for n in set(prior)|set(d) if prior.get(n)!=d.get(n)}
        assert changes<={'case','seed','actors'} and d['seed'] not in history['old_seeds'],(s,i,d['seed'],changes)
        assert d['case']==f'CH5_{s}_joint_k2_run{ids[i-1]}'
        return args,d
    with cf.ThreadPoolExecutor(max_workers=4) as pool:cfg=dict(zip(jobs,pool.map(pair,jobs)))
    cases=[dict(scene=s,i=i,run_id=ids[i-1],case=d['case'],seed=d['seed']) for (s,i),(_,d) in cfg.items()]
    assert len(set(c['seed'] for c in cases))==30
    all_cases={d['case']:d for _,d in cfg.values()}
    for s in SC:
        n=len({json.dumps(cfg[s,i][1]['actors'],sort_keys=True) for i in [1,2,3]})
        assert n==(1 if s=='S1-dense' else 3),(s,n)
    if prepare:save(D/'cases.json',all_cases)
    assert all_cases==read(D/'cases.json')
    head.update(cases=cases,describe_archive=sha(D/'cases.json'),matched_original=30)
    if prepare:save(D/'manifest.json',head)
    assert head==read(D/'manifest.json')
    return cfg,head
def verify(p,d,arm,head):
    info=a.check(p,d,arm)
    assert read(p/'command.json')['runner']==str(exe)
    assert read(p/'finished.json')['returncode']==0
    return dict(info,runner=head['runner'],build=head['build'],launcher=head['launcher'],run_id=int(d['case'].split('_run')[-1]))
def execute(cfg,head,start):
    todo=[]
    for s,i in get_jobs():
        for arm in ARMS:
            p=folder(s,i,arm)
            if (p/'verified.json').exists():
                assert verify(p,cfg[s,i][1],arm,head)==read(p/'verified.json'),p
            elif start:todo.append((s,i,arm))
            else:raise ValueError(('Missing run',p))
    if todo:
        net=st.load()
        service=st.Online
        st.Online=lambda arm: (Lateral if arm=='lateral_only' else Full)(net)
        def run(job):
            s,i,arm=job
            p=folder(*job);args,desc=cfg[s,i]
            p.mkdir(parents=True,exist_ok=False)
            args=args+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(p)]
            save(p/'command.json',dict(runner=str(exe),args=args,cwd=str(ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1'),
                started=now(),intervention=arm,adapter=head['adapter'],launcher=head['launcher'],seed=desc['seed'],run_id=ids[i-1]))
            st.drive(arm,exe,args,ENV,p)
            save(p/'finished.json',dict(ended=now(),returncode=0))
            v=verify(p,desc,arm,head)
            save(p/'verified.json',v)
            print(now(),s,i,arm,v['success'],v['gap_m'],v['ttc_s'],v['modes'],flush=True)
        manager=rc.license_manager()
        try:
            with cf.ThreadPoolExecutor(max_workers=2) as pool:
                first=[pool.submit(run,t) for t in todo[:2]]
                for f in first:f.result()
                list(pool.map(run,todo[2:]))
        finally:
            st.Online=service
            if manager and manager.poll() is None:
                manager.terminate();manager.wait(timeout=15)
    assert all(head[k]==v for k,v in frozen().items())
    print('Verified 60/60',now())
if __name__=='__main__':
    assert sys.argv[1:] in (['--prepare'],['--run'],['--verify'])
    cfg,head=inputs(sys.argv[1]=='--prepare')
    print('Frozen new cases',ids,len(cfg),'original cases reproduced',head['matched_original'],flush=True)
    if sys.argv[1]!='--prepare':execute(cfg,head,sys.argv[1]=='--run')
