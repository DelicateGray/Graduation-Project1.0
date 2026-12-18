"""CarSim-only tuning and regression runs. Independent outputs, same verified settings."""
from pathlib import Path
import sys, tempfile, shutil, subprocess, json, concurrent.futures
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(OUT.parent/'ablation_carsim_1215'))
from run import ROOT,HERE,cfg,MODEL,RUNNERS,sha,read,save,rows,folder,license_manager,REGULAR
from analyze import trace,Box,EGO_DIMENSIONS,obb_separation
PROG=OUT/'bin'
SETS={'s1':('S1-dense','joint_k2'),'s5':('S5-mixed','joint_k2'),'s1plan':('S1-dense','ch3only'),'s5plan':('S5-mixed','ch3only'),
      'ci':('CI-7','full_k2'),'br':('BR-02','joint_k2'),'cij':('CI-7','joint_k2'),'br4':('BR-02','ch4only')}
SETS.update({s[:2].lower()+'01':(s,'joint_k2') for s in REGULAR})
def loc(tag,key,i):
    s,a=SETS[key]
    if tag=='base' and not key.startswith('s'):return folder(s,i,a)
    return OUT/tag/key/str(i)
def spec(tag,key,i,exe):
    s,a=SETS[key]
    _,args,env=cfg(s,i,a)
    if tag in ('s5speed','s5both'):
        assert key=='s5'
        args+=['--actor-param','1.v0_kmh=45']
    if tag in ('long','longbase','extended'):
        assert key=='br'
        args+=['--duration-s','35']
    env['RP_QP_TRACE']='1'
    desc=json.loads(subprocess.check_output([str(exe),*args,'--describe-case'],cwd=ROOT,env=env))
    if tag!='base':
        old=read(loc('base',key,i)/'scenario.json')
        if tag in ('s5speed','s5both'):old['actors'][0]['v0']=12.5
        if tag in ('long','longbase','extended'):old['duration_s']=35
        diff=[k for k,v in old.items() if desc.get(k)!=v]
        assert not set(diff)-{'pass_lookahead_s'},(tag,key,i,diff)
    assert desc['plant']=='carsim' and desc['safety_stage']==3 and desc['mpc_sample_time_s']==.025 and desc['mpc_intervals']==50
    if a!='ch3only':assert desc['cutin_local_radius_m']==2.8 and desc['lane_half_m']==2.2
    return desc,args,env
def main(tag,*arms):
    assert tag.isidentifier() and tag not in ('bin','before','diagnose_s1','diagnose_s5')
    src=RUNNERS['NP40'] if tag in ('base','repeat','longbase','s5speed') else PROG/({'long':'final','extended':'stable','s5both':'drift'}.get(tag,tag)+'.exe')
    frozen=read(HERE/'main_build.json')
    for k,file in [('NP40',RUNNERS['NP40']),('simfile',MODEL/'simfile.sim'),('par',MODEL/'carsim_input/Run_all.par'),('dll',Path('G:/Carsim2020/Programs/solvers/carsim_64.dll'))]:
        assert sha(file)==frozen[k]
    digest=sha(src)
    dest=OUT/tag
    dest.mkdir(exist_ok=True)
    stamp=dest/'sha256.txt'
    if stamp.exists():assert stamp.read_text()==digest
    else:stamp.write_text(digest)
    tasks=[]
    for arg in arms:
        key,_,num=arg.partition(':')
        assert key in SETS and (tag!='base' or key.startswith('s'))
        for i in ([int(num)] if num else range(1,4)):
            assert 1<=i<=3
            d=loc(tag,key,i)
            if (d/'verified.json').exists():
                assert read(d/'verified.json')['sha']==digest
                continue
            tasks.append((key,i,d,*spec(tag,key,i,src)))
    def run(task):
        key,i,d,desc,args,env=task
        args+=['--sim-template',str(MODEL),'--save-traj','--keep-erd','--out',str(d)]
        if key.startswith('s'):args.append('--viewer')
        d.mkdir(parents=True,exist_ok=False)
        save(d/'cmd.json',args)
        with (d/'run.log').open('wb') as log,(d/'stdout.log').open('wb') as out:
            subprocess.run([str(exe),*args],cwd=ROOT,env=env,stdout=out,stderr=log,timeout=240,check=True)
        assert read(d/'scenario.json')==desc
        m,=rows(next(d.glob('metrics*_carsim.csv')))
        assert m['metrics_valid']=='1' and m['plant']=='carsim' and m['error']=='0'
        t=trace(d)
        assert len(t)==round(40*float(m['t_end']))+1
        save(d/'verified.json',dict(sha=digest,seed=desc['seed'],samples=len(t)))
        print(tag,key,i,*[m[k] for k in ('success','min_gap_m','min_ttc_s','max_abs_y','v_mean_kmh','v_end_kmh','ay_max','jerk_rms','solver_nonzero','fault_stop_frames')],flush=True)
    if not tasks:return
    with tempfile.TemporaryDirectory(prefix='rp_br_ci_',ignore_cleanup_errors=True) as tmp:
        exe=Path(tmp)/'rp_sim_runner.exe'
        shutil.copyfile(src,exe)
        assert sha(exe)==digest
        manager=license_manager()
        try:
            with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
                list(pool.map(run,tasks))
        finally:
            if manager and manager.poll() is None:
                manager.terminate()
                manager.wait(timeout=15)
if __name__=='__main__': main(*sys.argv[1:])
