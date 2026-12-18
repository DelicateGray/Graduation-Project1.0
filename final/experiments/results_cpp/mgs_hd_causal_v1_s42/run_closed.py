"""Launch the isolated MGS joint arm after all offline checks. Resume only checked outputs."""
from stream import *
import datetime, concurrent.futures as cf
sys.path.insert(0,str(PRE))
import matrix as baseline
sys.path.insert(0,str(ROOT/'scripts'))
from run_scenario_v2 import license_manager
ENV=dict(baseline.ENV,**baseline.TRACES,RP_MGS_PIPE='1')
def now():return datetime.datetime.now().astimezone().isoformat(timespec='seconds')
def guard():
    if not __debug__:raise RuntimeError('checks required')
    gate=read(HERE/'offline/offline_pipe.json')
    assert gate['verified'] and gate['runner']==sha(RUNNER) and gate['model']==sha(CHECKPOINT)==HASH
    assert gate['alignment']==sha(HERE/'offline/alignment.json')
    assert gate['runtime']==sha(HERE/'stream.py') and gate['model_loader']==sha(HERE/'mgs_model.py')
    _,b=validate()
    assert b==gate['inputs'] and digest(source_files())==b['source_sha256']
    assert gate['protocol']==sha(HERE/'runner/offline_check.json') and gate['gate_code']==sha(HERE/'offline_pipe.py')
    assert read(HERE/'offline/alignment.json')['script']==sha(HERE/'offline_check.py')
    assert sha(baseline.EXE)==sha(baseline.BIN)==baseline.P2
    assert all(sha(Path(row['path']))==row['sha256'] for row in read(PRE/'manifest.json')['car_inputs'].values())
    return gate
def location(s,i):return HERE/'runs'/s/str(i)/'joint_k2'
def config(s,i):
    args=baseline.cmd(s,i,'joint_k2')
    exp=read(baseline.folder(s,i,'joint_k2')/'scenario.json')
    exp.update(prediction_mode=0,scheduled_oracle=False,input_profile='mgs_pipe_v1',oracle_fill=False)
    desc=json.loads(subprocess.check_output([str(RUNNER),*args,'--describe-case'],cwd=ROOT,env=ENV))
    assert desc==exp
    return args,desc
def verify(path,d):
    assert read(path/'scenario.json')==d
    m,=baseline.rows(path/'metrics_ch5kernel_carsim.csv')
    assert m['metrics_valid']=='1' and m['plant']=='carsim' and m['error']=='0' and m['name']==d['case']
    v=check_packets(path)
    tr=baseline.rows(path/'traj'/(d['case']+'.csv'))
    assert v['control_steps']==len(tr)==round(float(m['t_end'])*40)+1
    assert int(m['stopped_early']) or float(m['t_end'])==d['duration_s']
    assert all(abs(float(x['t'])-.025*k)<1.e-7 for k,x in enumerate(tr))
    assert (path/'carsim_tmp'/d['case']/'out/LastRun_log.txt').stat().st_size>0
    return dict(**v,seed=d['seed'],case=d['case'],runner=sha(RUNNER),checkpoint=HASH,service=sha(HERE/'stream.py'),
                success=int(m['success']),gap_m=float(m['min_gap_m']),ttc_s=float(m['min_ttc_s']),collision=int(m['collision_obb']),
                files={f.relative_to(path).as_posix():sha(f) for f in path.rglob('*') if f.is_file() and f.name!='verified.json'})
def main():
    gate=guard()
    verify_only='--verify' in sys.argv
    jobs=[(s,i) for i in range(1,4) for s in baseline.FOCUS]+[(s,i) for i in range(1,4) for s in baseline.REGULAR]
    configs={job:config(*job) for job in jobs}
    manifest=dict(p2=baseline.P2,model=HASH,runner=sha(RUNNER),source='hd_causal_v1_s42',runtime=sha(HERE/'stream.py'),
        python=sys.version,torch=torch.__version__,cpu_threads=torch.get_num_threads(),workers=2,gate=gate,
        stats_sha=sha(STATS),launcher=sha(Path(__file__)),pipeline='synchronous, 50 ms, world centres, 25 knots, +3.05 s P2',
        seed_pairs=[v[1]['case'] for v in configs.values()])
    if not verify_only:baseline.save(HERE/'manifest.json',manifest)
    assert read(HERE/'manifest.json')==manifest
    todo=[]
    for s,i in jobs:
        path=location(s,i)
        if (path/'verified.json').is_file():
            assert verify(path,configs[s,i][1])==read(path/'verified.json')
        elif verify_only:raise RuntimeError(('incomplete',path))
        else:todo.append((s,i))
    if not todo:
        print('All 30 cases checked');return
    net=load()
    infer(net,np.zeros((1,11,15,6),np.float32),np.zeros((1,11,15),bool),stats(),True)
    def run(job):
        s,i=job
        args,d=configs[job];path=location(s,i)
        path.mkdir(parents=True,exist_ok=False)
        args=args+['--sim-template',str(baseline.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(path)]
        save(path/'command.json',dict(runner=str(RUNNER),args=args,cwd=str(ROOT),env=dict(baseline.TRACES,RP_MGS_PIPE='1'),started=now()))
        drive(net,RUNNER,args,ENV,path)
        save(path/'finished.json',dict(ended=now(),returncode=0))
        info=verify(path,d)
        save(path/'verified.json',info)
        print(now(),s,i,'success',info['success'],'gap',info['gap_m'],'TTC',info['ttc_s'],'MGS',info['network_packets'],flush=True)
    manager=license_manager()
    try:
        run(todo[0])
        with cf.ThreadPoolExecutor(max_workers=2) as pool:
            list(pool.map(run,todo[1:]))
    finally:
        if manager and manager.poll() is None:
            manager.terminate();manager.wait(timeout=15)
    guard();print('30/30 complete',now())
if __name__=='__main__':main()
