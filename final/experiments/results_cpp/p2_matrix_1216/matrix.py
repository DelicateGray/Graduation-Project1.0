"""Frozen P2, same scenario seeds across three arms. Python -B matrix.py [--run|--verify]."""
import concurrent.futures as cf
import csv, datetime, hashlib, json, os, platform, shutil, subprocess, sys
from pathlib import Path
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
PRE=OUT.parent/'s1_s5_stages_1216'
OLD=OUT.parent/'ablation_carsim_1215'
FREEZE=OUT/'frozen'
BIN=FREEZE/'rp_sim_runner.exe'
MODEL=ROOT/'MCTS_risk-based-CBF_exp'
DLL=Path('G:/Carsim2020/Programs/solvers/carsim_64.dll')
EXE=ROOT/'out/build/ch4_ci_tail_release/rp_sim_runner.exe'
P2='ffcc049761a993906e96453ab782d50c60fac5da2ece44fc2134ac22253cd652'
FOCUS={'CI-7':'cij','BR-02':'br','S1-dense':'s1','S5-mixed':'s5'}
REGULAR=['CI-01','CO-01','LC-01','DN-01','BS-01','CH-01']
SCENES=list(FOCUS)+REGULAR
ARMS=['ch3only','ch4only','joint_k2']
JOBS=[(s,i,a) for s in SCENES for i in (1,2,3) for a in ARMS]
TRACES=dict(RP_MCTS_TRACE='1',RP_CI_AMP_TRACE='1',RP_QP_TRACE='1',RP_SIDE_TRACE='1',RP_SAFETY_STAGE='3')
ENV={k:v for k,v in os.environ.items() if not k.startswith(('RP_','BR_'))}
ENV.update(TRACES)
PAIR='suite plant seed safety_stage mu duration_s ego_v0_mps desired_speed_mps mpc_sample_time_s mpc_intervals mpc_horizon_s scheduled_oracle ego_x0_m ego_y0_m prediction_mode time_tau_s mcts_iterations legacy_mean_output obstacle_risk_objective road_half_width_m road_comfort_coordinate road_comfort_half_width_m road_comfort_weight actors'.split()
PLAN='mcts_gamma w_risk w_speed w_lane mcts_use_risk'.split()
def now():return datetime.datetime.now().astimezone().isoformat(timespec='seconds')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text(encoding='utf-8-sig'))
def save(p,x):
    if p.exists():
        assert read(p)==x,('frozen file changed',p)
    else:p.write_text(json.dumps(x,indent=2,ensure_ascii=False),encoding='utf8')
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def folder(s,i,a):return OUT/'runs'/s/str(i)/a
def anchor(s,i):
    return PRE/'p2'/FOCUS[s]/str(i)/'scenario.json' if s in FOCUS else OLD/'runs'/s/str(i)/'joint_k2/scenario.json'
def freeze():
    assert __debug__
    base=read(PRE/'manifest.json')
    assert sha(EXE)==sha(PRE/'bin/p2.exe')==base['binaries']['p2.exe']==P2
    files={'simfile':MODEL/'simfile.sim','par':MODEL/'carsim_input/Run_all.par','dll':DLL}
    hashes={k:sha(v) for k,v in files.items()}
    assert all(hashes[k]==base['input_hashes'][k] for k in files)
    for rel,digest in base['sources'].items():
        if rel.startswith(('cpp_port\\src','cpp_port\\sim','cpp_port\\apps')):
            assert sha(ROOT/rel)==digest,rel
    sources=[ROOT/'cpp_port/CMakeLists.txt',ROOT/'scripts/run_scenario_v2.py']
    for tree in ['cpp_port/src','cpp_port/apps','cpp_port/include','cpp_port/sim','MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius']:
        sources.extend(p for p in (ROOT/tree).rglob('*') if p.is_file() and p.suffix in ('.cpp','.c','.h','.hpp','.inc','.inl','.json','.txt'))
    for src,dst in [(EXE,BIN)]+[(f,FREEZE/f.relative_to(ROOT)) for f in sources+[files['simfile'],files['par']]]:
        dst.parent.mkdir(exist_ok=True,parents=True)
        if not dst.exists():shutil.copyfile(src,dst)
        assert sha(src)==sha(dst),dst
    save(OUT/'manifest.json',dict(runner_sha256=P2,runner=str(BIN),template=str(MODEL),car_inputs={k:{'path':str(files[k]),'sha256':v} for k,v in hashes.items()},sources={f.relative_to(ROOT).as_posix():sha(f) for f in sources},python=sys.version,os=platform.platform(),workers=2,environment=TRACES,filtered_prefixes=['RP_','BR_'],fields=PAIR,plan_fields=PLAN,scenes=SCENES,arms=ARMS))
def cmd(s,i,a):
    args=['--suite','ch5kernel','--case',f'CH5_{s}_{a}_run{i}','--plant','carsim','--typical']
    if a!='ch3only':args+=['--ci-local-radius','2.8']
    if s=='CI-7':
        for kv in ['1.d0_m=13','1.tlc_s=3.5','1.x0_m=35.22222222222222']:args+=['--actor-param',kv]
    return args
def describe():
    locked={}; invariants={}
    for s,i,a in JOBS:
        ref=read(anchor(s,i))
        d=json.loads(subprocess.check_output([str(BIN),*cmd(s,i,a),'--describe-case'],env=ENV,cwd=ROOT))
        diff=[k for k in PAIR+([] if a=='ch4only' else PLAN) if d[k]!=ref[k]]
        assert not diff,(s,i,a,diff)
        assert d['plant']=='carsim' and d['safety_stage']==3 and d['suite']=='ch5kernel'
        assert (d['mpc_sample_time_s'],d['mpc_intervals'],d['mu'])==(.025,50,.85)
        assert d['method']==a and d['planner_mode']==(2 if a=='ch4only' else 0) and d['controller_mask']==(1 if a=='ch3only' else 5)
        assert d['mcts_iterations']==300 and d['scheduled_oracle']==(s in REGULAR+['BR-02']) and d['prediction_mode']==(2 if s.startswith('S') else 0)
        if a!='ch4only':assert [d[k] for k in PLAN]==[.6,400,10,1,1]
        if a!='ch3only':
            assert d['cutin_local_radius_m']==2.8 and d['lane_half_m']==2.2 and d['gamma_cbf']==.25 and d['r_thr']==.2
            assert d['cbf_lead_transport']=='interval_weighted_dx_dt'
        if s=='CI-7':assert [d['actors'][0][k] for k in ['x0','d0','t_lc_s']]==[35.22222222222222,13,3.5]
        if s=='S5-mixed':assert d['actors'][1]['speed_events']==[[4,40/3.6,2]]
        if s in FOCUS and a=='joint_k2':assert d==ref
        fixed={k:v for k,v in d.items() if k not in ['case','seed','duration_s','scheduled_oracle','actors','prediction_mode']}
        assert invariants.setdefault(a,fixed)==fixed,(s,i,a)
        locked[d['case']]=d
    assert len(locked)==90
    save(OUT/'parameters.json',invariants)
    save(OUT/'cases.json',locked)
    print(now(),'90 descriptions match 30 reference cases and 3 frozen arms',flush=True)
    return locked
def verify(job,expected):
    s,i,a=job
    out=folder(*job)
    d=read(out/'scenario.json')
    assert d==expected
    m,=rows(out/'metrics_ch5kernel_carsim.csv')
    assert m['error']=='0' and m['metrics_valid']=='1' and m['name']==d['case'] and m['plant']=='carsim' and m['method']==a
    path=out/'traj'/(d['case']+'.csv')
    tr=rows(path)
    assert len(tr)==round(float(m['t_end'])*40)+1 and all(abs(float(r['t'])-n*.025)<1e-6 for n,r in enumerate(tr)),job
    assert int(m['stopped_early']) or abs(float(m['t_end'])-d['duration_s'])<.001,job
    log=out/'carsim_tmp'/d['case']/'out/LastRun_log.txt'
    assert log.stat().st_size>0
    files=[out/k for k in ['command.json','scenario.json','metrics_ch5kernel_carsim.csv','run.log','stdout.log']]+[path,log]
    return dict(exe=P2,case=d['case'],seed=d['seed'],samples=len(tr),hashes={f.relative_to(out).as_posix():sha(f) for f in files},success=int(m['success']),gap=float(m['min_gap_m']))
def run(job,locked,checkonly):
    s,i,a=job
    args=cmd(*job)
    d=locked[args[3]]
    out=folder(*job)
    stamp=out/'verified.json'
    if checkonly or stamp.exists():
        assert read(stamp)==verify(job,d)
        return
    out.mkdir(exist_ok=False,parents=True)
    args+=['--sim-template',str(MODEL),'--save-traj','--keep-erd','--viewer','--out',str(out)]
    save(out/'command.json',dict(runner=str(BIN),args=args,env=TRACES,cwd=str(ROOT),started=now()))
    with (out/'run.log').open('wb') as log,(out/'stdout.log').open('wb') as stdout:
        r=subprocess.run([str(BIN),*args],cwd=ROOT,env=ENV,stdout=stdout,stderr=log,timeout=240)
    save(out/'exit.json',dict(returncode=r.returncode,finished=now()))
    info=verify(job,d)
    save(stamp,info)
    print(now(),d['case'],d['seed'],'ok',info['success'],'gap',info['gap'],flush=True)
def main():
    freeze()
    locked=describe()
    if len(sys.argv)==1:return
    assert sys.argv[1] in ['--run','--verify']
    checkonly=sys.argv[1]=='--verify'
    manager=None
    try:
        if not checkonly and any(not (folder(*j)/'verified.json').exists() for j in JOBS):
            sys.path.insert(0,str(ROOT/'scripts'))
            from run_scenario_v2 import license_manager
            manager=license_manager()
        for jobs in (JOBS[:1],JOBS[1:36],JOBS[36:]):
            with cf.ThreadPoolExecutor(max_workers=2) as pool:
                list(pool.map(lambda j:run(j,locked,checkonly),jobs))
    finally:
        if manager and manager.poll() is None:
            manager.terminate()
            manager.wait(timeout=15)
    freeze()
    print(now(),'90/90 verified',flush=True)
if __name__=='__main__':main()
