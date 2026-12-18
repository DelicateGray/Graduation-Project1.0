"""Paired CarSim-only chapter comparison, stage 3 baselines and stage 1/2 diagnostics."""
from pathlib import Path
import concurrent.futures, csv, hashlib, json, os, shutil, subprocess, sys, tempfile
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from run_scenario_v2 import license_manager
FROZEN=HERE.parent/'br_carsim_cruise_1215'
MODEL=ROOT/'MCTS_risk-based-CBF_exp'
BUILD=ROOT/'out/build'
RUNNERS={'NP40':BUILD/'ch4_ci_tail_release/rp_sim_runner.exe',
         'NP76':BUILD/'ablation_preview_1215/rp_sim_runner.exe'}
REGULAR=('CI-01','CO-01','LC-01','DN-01','BS-01','CH-01')
SPECIAL=('CI-7','BR-02')
MAIN=('ch3only','ch4only','joint_k2')
FOUR=('tracking','ellipse','full','full_rotated','full_conflict','full_preview','k2_220','full_k2')
LAYER=('tracking_s1','tracking_s2','k2_s1','k2_s2')
MATCH=('seed','mu','actors','ego_v0_mps','desired_speed_mps','duration_s','mpc_sample_time_s','mpc_intervals','mpc_horizon_s',
       'scheduled_oracle','plant','ego_x0_m','ego_y0_m','prediction_mode','time_tau_s','road_half_width_m')
ENV={k:v for k,v in os.environ.items() if not k.startswith(('RP_','BR_'))}
ENV.update(RP_MCTS_TRACE='1',RP_CI_AMP_TRACE='1')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text(encoding='utf-8-sig'))
def save(p,d):p.write_text(json.dumps(d,indent=2,ensure_ascii=False),encoding='utf8')
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def jobs(group):
    for scene in (*SPECIAL,*REGULAR):
        for i in range(1,4):
            for arm in dict(main=MAIN,four=FOUR,layer=LAYER)[group]:
                if group=='main' or scene in SPECIAL:yield scene,i,arm
def anchor(scene,i):
    if scene=='CI-7':return FROZEN/f'controls/CI-7/joint_k2/{i}/scenario.json'
    if scene=='BR-02':return FROZEN/f'final/standard/joint_k2/{i}/scenario.json'
    return HERE.parent/f'ch5_tail_transfer_20261211/carsim/{scene}/run{i}/np40_ch3/scenario.json'
def folder(scene,i,arm):return HERE/f'runs/{scene}/{i}/{arm}'
def cfg(scene,i,arm):
    stage=int(arm[-1]) if arm in LAYER else 3
    method=arm
    if arm.startswith('tracking'):method='tracking'
    if arm.startswith('k2_'):method='full_k2'
    suite='ch5kernel' if arm in MAIN else ('ch4' if scene=='CI-7' else 'v2ch4') if method=='tracking' else 'ch4kernel'
    case=f'CH{5 if arm in MAIN else 4}_{scene}_{method}_run{i}'
    args=['--suite',suite,'--case',case,'--plant','carsim']
    if suite!='ch4':args.append('--typical')
    if method in ('joint_k2','ch4only','full_k2'):
        args+=['--ci-local-radius','2.2' if arm=='k2_220' else '2.8']
    if scene=='CI-7':
        if arm in MAIN:
            args+=['--actor-param','1.d0_m=13','--actor-param','1.tlc_s=3.5','--actor-param','1.x0_m=35.22222222222222']
        else:args+=['--ci-d0','13','--ci-tlc','3.5']
    key='NP76' if method=='full_preview' else 'NP40'
    return key,args,dict(ENV,RP_SAFETY_STAGE=str(stage))
def check(scene,i,arm,d):
    ref=read(anchor(scene,i))
    keys=MATCH+ (('mcts_iterations','mcts_gamma','w_speed','w_lane','w_risk','mcts_use_risk','legacy_mean_output') if arm in ('joint_k2','ch3only') else ())
    differences=[k for k in keys if d[k]!=ref[k]]
    assert not differences, (scene,i,arm,differences)
    assert d['safety_stage']==(int(arm[-1]) if arm in LAYER else 3) and d['plant']=='carsim'
    assert d['planner_mode']==(0 if arm in ('joint_k2','ch3only') else 2)
    assert d['controller_mask']==(1 if arm.startswith('tracking') or arm=='ch3only' else 9 if arm=='ellipse' else 5)
    assert d['mpc_sample_time_s']==.025 and d['mpc_intervals']==50
    if d['method'] in ('joint_k2','ch4only','full_k2'):
        assert d['cutin_local_radius_m']==(2.2 if arm=='k2_220' else 2.8) and d['lane_half_m']==2.2
        assert d['pass_cruise_preview_s']==1.5 and d['qp_follow_refresh_speed_ratio']==.75
        assert ('cutin_tail_protection' in d)==(arm!='k2_220')
    if arm=='full_preview':assert d['barrier_mode']=='predictive_footprint'
def describe(job):
    key,args,env=cfg(*job)
    d=json.loads(subprocess.check_output([str(RUNNERS[key]),*args,'--describe-case'],env=env,cwd=ROOT))
    check(*job,d)
    return d
def run(job,tmp,hashes):
    scene,i,arm=job
    key,args,env=cfg(*job)
    out=folder(*job)
    stamp=out/'verified.json'
    if stamp.exists():
        assert read(stamp)['exe']==hashes[key]
        check(*job,read(out/'scenario.json'))
        return
    if out.exists():raise RuntimeError(f'Unverified run, retain separately before repeat {out}')
    out.mkdir(parents=True)
    exe=tmp/key/'rp_sim_runner.exe'
    args+=['--sim-template',str(MODEL),'--save-traj','--keep-erd','--out',str(out)]
    save(out/'command.json',dict(runner=str(RUNNERS[key]),args=args,stage=int(env['RP_SAFETY_STAGE'])))
    with (out/'run.log').open('wb') as log:
        proc=subprocess.run([str(exe),*args],env=env,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=240)
    actual=read(out/'scenario.json')
    check(*job,actual)
    m,=rows(next(out.glob('metrics*_carsim.csv')))
    assert m['error']=='0' and m['metrics_valid']=='1' and m['name']==actual['case'] and m['plant']=='carsim', (job,proc.returncode,m)
    tr=rows(next(out.glob('traj/*.csv')))
    assert len(tr)==round(float(m['t_end'])*40)+1 and all(abs(float(r['t'])-n*.025)<1e-6 for n,r in enumerate(tr)),job
    assert int(m['stopped_early']) or abs(float(m['t_end'])-actual['duration_s'])<.001,job
    save(stamp,dict(exe=hashes[key],model=hashes['simfile'],case=actual['case'],samples=len(tr),returncode=proc.returncode,seed=actual['seed']))
    print(scene,i,arm,'success',m['success'],'gap',m['min_gap_m'],'collision',m['collision_obb'],'fault',m['fault_stop_frames'],'speed',m['v_mean_kmh'],flush=True)
def main():
    group=sys.argv[1]
    tasks=list(jobs(group))
    keys=sorted({cfg(*j)[0] for j in tasks})
    hashes={k:sha(RUNNERS[k]) for k in keys}
    hashes.update(simfile=sha(MODEL/'simfile.sim'),par=sha(MODEL/'carsim_input/Run_all.par'),dll=sha(Path('G:/Carsim2020/Programs/solvers/carsim_64.dll')))
    former=read(FROZEN/'sha256.json')
    assert all(hashes[k] in former.values() for k in ('simfile','par','dll'))
    assert hashes['NP40']==read(HERE.parent/'viewer_br_cruise_1215/viewer_check.json')['sha256']
    stamp=HERE/(group+'_build.json')
    if stamp.exists():assert read(stamp)==hashes
    save(stamp,hashes)
    if len(sys.argv)==2:
        for job in tasks:describe(job)
        print(group,len(tasks),'paired configurations ok')
        return
    with tempfile.TemporaryDirectory(prefix='rp_abl_') as t:
        tmp=Path(t)
        for k in keys:
            (tmp/k).mkdir()
            dst=tmp/k/'rp_sim_runner.exe'
            shutil.copyfile(RUNNERS[k],dst)
            assert sha(dst)==hashes[k]
        manager=license_manager()
        try:
            with concurrent.futures.ThreadPoolExecutor(max_workers=int(sys.argv[2])) as pool:
                jobs_run=[pool.submit(run,j,tmp,hashes) for j in tasks]
                errors=[]
                for f in concurrent.futures.as_completed(jobs_run):
                    if f.exception():print(repr(f.exception()),flush=True);errors.append(f.exception())
                if errors:raise errors[0]
        finally:
            if manager and manager.poll() is None:
                manager.terminate()
                manager.wait(timeout=15)
if __name__=='__main__':main()
