"""Additional matched controls only, isolated from the 60 joint trials."""
from run_new import *
J=D.parent/'mgs_project_s42'
sys.path.insert(0,str(J))
import run_project as pj
T=D/'controls'
def controls(part):
    if part=='ci':
        return [('CI-7',i,r) for i in (1,2,3) for r in ('project','p2','ch3_lat','ch3_full')]
    assert part=='regular'
    return [(s,i,'raw') for s in b.REGULAR for i in (1,2,3)]
def view(j):return T/j[0]/str(j[1])/j[2]
def card(part,prep):
    head=frozen()
    assert all(read(D/'manifest.json')[k]==h for k,h in head.items())
    old=read(J/'manifest.json')
    assert sha(J/'projection.py')==head['projection']==old['projection']
    assert sha(J/'run_project.py')==old['launcher']
    def make(j):
        s,i,r=j
        action='ch3only' if r.startswith('ch3_') else 'joint_k2'
        args=b.cmd(s,ids[i-1],action)
        env=ENV if r!='p2' else b.ENV
        d=json.loads(subprocess.check_output([str(exe),*args,'--describe-case'],env=env,cwd=ROOT))
        ref=read(D/'cases.json')[f'CH5_{s}_joint_k2_run{ids[i-1]}']
        old=read(b.folder(s,i,action)/'scenario.json')
        if r!='p2':old.update(prediction_mode=0,scheduled_oracle=False,input_profile='mgs_pipe_v1',oracle_fill=False)
        old.update(case=args[3],actors=ref['actors'],seed=ref['seed'])
        assert old==d,(s,i,r,[k for k in old if old[k]!=d.get(k)])
        return args,d
    jobs=controls(part)
    with cf.ThreadPoolExecutor(max_workers=3) as pool:cfg=dict(zip(jobs,pool.map(make,jobs)))
    index=dict(main=sha(D/'manifest.json'),launcher=sha(Path(__file__)),project=old['launcher'],part=part,
        cases=[dict(role=j[-1],args=q[0],scenario=q[1]) for j,q in cfg.items()])
    file=T/(part+'.json')
    if prep:T.mkdir(exist_ok=True);save(file,index)
    assert read(file)==index
    return cfg
def check(j,d):
    s,i,r=j;p=view(j)
    assert read(p/'command.json')['runner']==str(exe) and read(p/'command.json')['role']==r
    assert read(p/'finished.json')['returncode']==0
    if r=='p2':
        assert read(p/'scenario.json')==d
        m,=b.rows(p/'metrics_ch5kernel_carsim.csv')
        assert m['metrics_valid']=='1' and m['plant']=='carsim' and m['name']==d['case'] and m['error']=='0'
        tr=b.rows(p/'traj'/(d['case']+'.csv'))
        assert len(tr)==round(float(m['t_end'])*40)+1 and all(abs(float(x['t'])-.025*k)<1e-7 for k,x in enumerate(tr))
        assert int(m['stopped_early']) or float(m['t_end'])==d['duration_s']
        assert (p/'carsim_tmp'/d['case']/'out/LastRun_log.txt').stat().st_size>0
        info=dict(success=int(m['success']),seed=d['seed'],case=d['case'],gap_m=float(m['min_gap_m']),
                  files={f.relative_to(p).as_posix():sha(f) for f in p.rglob('*') if f.is_file() and f.name!='verified.json'})
    elif r=='raw':info=rc.verify(p,d)
    elif r=='project':info=pj.verify(p,d)
    else:info=a.check(p,d,ARMS[int(r=='ch3_full')])
    return dict(info,role=r,runner=sha(exe),launcher=sha(Path(__file__)))
def main(part,opt):
    assert opt in ('--prepare','--verify','--run')
    cfg=card(part,opt=='--prepare')
    print(part,len(cfg),'input matches',flush=True)
    if opt=='--prepare':return
    todo=[]
    for j,(_,d) in cfg.items():
        p=view(j)
        if (p/'verified.json').exists():assert read(p/'verified.json')==check(j,d)
        elif opt=='--run':todo.append(j)
        else:raise ValueError(p)
    if not todo:return
    service=st.Online
    net=st.load()
    st.Online=lambda label:dict(raw=service,project=pj.Projected,ch3_lat=Lateral,ch3_full=Full)[label](net)
    def run(j):
        p=view(j);s,i,r=j
        args,d=cfg[j];p.mkdir(parents=True,exist_ok=False)
        args=args+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(p)]
        save(p/'command.json',dict(runner=str(exe),args=args,cwd=str(ROOT),env=b.TRACES if r=='p2' else dict(b.TRACES,RP_MGS_PIPE='1'),
             started=now(),role=r,launcher=sha(Path(__file__)),seed=d['seed'],run_id=ids[i-1]))
        if r=='p2':
            with (p/'run.log').open('wb') as log,(p/'stdout.log').open('wb') as f:
                subprocess.run([str(exe),*args],cwd=ROOT,env=b.ENV,stdout=f,stderr=log,timeout=240,check=True)
        else:st.drive(r,exe,args,ENV,p)
        save(p/'finished.json',dict(ended=now(),returncode=0))
        v=check(j,d)
        save(p/'verified.json',v)
        print(now(),j,v['success'],v['gap_m'],flush=True)
    manager=rc.license_manager()
    try:
        with cf.ThreadPoolExecutor(max_workers=2) as pool:list(pool.map(run,todo))
    finally:
        st.Online=service
        if manager and manager.poll() is None:manager.terminate();manager.wait(timeout=15)
    frozen()
if __name__=='__main__':main(*sys.argv[1:])
