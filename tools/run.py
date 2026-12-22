"""Thesis v1. Verify descriptions unless --simulate is requested. Never edits the published trials."""
from pathlib import Path
import argparse,os,sys,subprocess,hashlib,json,uuid,concurrent.futures,datetime
if not __debug__:raise RuntimeError('Do not disable assertions')
BASE=Path(__file__).resolve().parents[1]
E=BASE/'final/experiments'
R=E/'results_cpp'
D=R/'chapters_qp_1218'
W=BASE/'work'
def read(f):return json.loads(f.read_text('utf-8-sig'))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def save(f,x):
    with f.open('x',encoding='utf-8') as h:json.dump(x,h,indent=2,ensure_ascii=False,allow_nan=False)
def now():return datetime.datetime.now().astimezone().isoformat(timespec='seconds')
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):os.environ[k]='1'
os.environ['MGS_CPU']='3'
sys.path.insert(0,str(R/'p2_matrix_1216'))
import matrix as b
import portable
ENV=dict(b.ENV,RP_MGS_PIPE='1')
HEAD=read(D/'manifest.json')
CASES=read(D/'cases.json')
INDEX=read(D/'index.json')
assert HEAD['cases']==sha(D/'cases.json') and HEAD['index']==sha(D/'index.json')
assert len(CASES)==len(INDEX)==len({(x['scene'],x['run_id'],x['arm']) for x in INDEX})==180
def choose(rebuilt):
    exe=W/'build/rp_sim_runner.exe' if rebuilt else BASE/'runtime/rp_sim_runner.exe'
    if not exe.exists():raise FileNotFoundError('Restore private runtime assets, or use tools/build.py and --rebuilt: '+str(exe))
    stamp=read(exe.parent/'rebuild.json')['runner'] if rebuilt else read(BASE/'MANIFEST.json')['files']['runtime/rp_sim_runner.exe']['sha256']
    assert sha(exe)==stamp
    return exe
def describe(exe,q):
    cfg=CASES[q['case']]
    args=b.cmd(q['scene'],q['run_id'],q['arm'])
    desc=json.loads(subprocess.check_output([str(exe),*args,'--describe-case'],cwd=E,env=ENV,timeout=30))
    assert desc==cfg and desc['seed']==q['seed'],q['case']
    assert not cfg['oracle_fill'] and not cfg['scheduled_oracle'] and cfg['input_profile']=='mgs_pipe_v1'
    return args
def online():
    sys.path.insert(0,str(R/'mgs_adaptive_s42'))
    import ablate as a
    for k,f in [('adapter',a.FILE),('service',a.st.HERE/'stream.py'),('policy',a.D/'policy.py'),('projection',a.D/'projection.py'),('model',a.st.CHECKPOINT),('stats',a.st.STATS)]:
        assert sha(f)==HEAD[k],k
    net=a.st.load()
    class Lateral(a.Adaptive):arm='lateral_only'
    a.st.Online=Lateral
    return net,a
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('scene',nargs='?',choices=HEAD['scenes'])
    p.add_argument('run_id',nargs='?',type=int,choices=HEAD['ids'])
    p.add_argument('method',nargs='?',choices=HEAD['arms'])
    p.add_argument('--all',action='store_true',help='Select all 180 configurations')
    p.add_argument('--ch3-ch5', action='store_true',
                   help='Run the 120 chapter 3/5 cases using the compiled scheme D runner')
    p.add_argument('--sample',action='store_true',help='10 scenarios x 3 arms, one matched run ID per scenario spanning all six IDs')
    p.add_argument('--workers',type=int,choices=(1,2),default=1,help='Serial by default. Use two only when supported by the CarSim license.')
    p.add_argument('--rebuilt',action='store_true',help='Use work/build executable instead of published runner')
    p.add_argument('--simulate',action='store_true',help='Run the selected CarSim cases in a new work/replays directory')
    p.add_argument('--model',action='store_true',help='Also verify the weights and perform a CPU forward pass')
    opt=p.parse_args()
    if opt.ch3_ch5:
        if opt.all or opt.sample or any((opt.scene, opt.run_id, opt.method)):
            p.error('--ch3-ch5 selects all chapter 3/5 cases, omit other selectors')
        opt.rebuilt = True
        selected = [q for q in INDEX if q['arm'] in ('ch3only', 'joint_k2')]
        assert len(selected) == len({(q['arm'], q['scene'], q['seed']) for q in selected}) == 120
    elif opt.sample:
        if opt.all or any((opt.scene,opt.run_id,opt.method)):p.error('--sample takes no case arguments or --all')
        chosen={s:HEAD['ids'][i%len(HEAD['ids'])] for i,s in enumerate(HEAD['scenes'])}
        selected=[q for q in INDEX if chosen[q['scene']]==q['run_id']]
        assert len(selected)==30
    elif opt.all:
        if any((opt.scene,opt.run_id,opt.method)):p.error('--all takes no case arguments')
        selected=INDEX
    else:
        if not all((opt.scene,opt.run_id,opt.method)):p.error('provide SCENE RUN_ID METHOD or --all')
        selected=[q for q in INDEX if (q['scene'],q['run_id'],q['arm'])==(opt.scene,opt.run_id,opt.method)]
    exe=choose(opt.rebuilt)
    if opt.ch3_ch5 and b'[PENALTY_D]' not in exe.read_bytes():
        p.error('Scheme D is missing in work/build, rebuild using tools/build.py first')
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        cmds=list(pool.map(lambda q:describe(exe,q),selected))
    print('Checked',len(selected),'case(s) against the original descriptions.',sha(exe),flush=True)
    if len(selected)==1:print(selected[0]['case'],'seed',selected[0]['seed'],flush=True)
    if opt.model or opt.simulate:
        net,a=online()
        # run_closed.verify stamps the binary actually selected by this release.
        a.rc.RUNNER=exe
        y=a.st.infer(net,a.np.zeros((1,11,15,6)),a.np.zeros((1,11,15),bool),a.st.stats(),compact=True)
        assert y.shape==(1,25,2) and a.np.isfinite(y).all()
        print('Checked MGS',HEAD['model'],'output',y.shape,flush=True)
    if not opt.simulate:return
    dst=W/'replays'/uuid.uuid4().hex[:10]
    dst.mkdir(parents=True,exist_ok=False)
    template=portable.materialize(dst/'template')
    print('Output',dst,flush=True)
    manager=portable.manager()
    try:
        def execute(q,cmd):
            cfg=CASES[q['case']]
            folder=dst/q['case'];folder.mkdir()
            args=cmd+['--sim-template',str(template),'--save-traj','--keep-erd','--viewer','--out',str(folder)]
            save(folder/'command.json',dict(runner=str(exe),args=args,cwd=str(E),env=dict(b.TRACES,RP_MGS_PIPE='1'),
                started=now(),intervention='lateral_only',adapter=HEAD['adapter'],launcher=sha(Path(__file__)),seed=cfg['seed'],run_id=q['run_id']))
            a.st.drive(net,exe,args,ENV,folder)
            save(folder/'finished.json',dict(ended=now(),returncode=0))
            v=a.check(folder,cfg,'lateral_only')
            v.update(runner=sha(exe),launcher=sha(Path(__file__)),run_id=q['run_id'])
            assert v['modes'][2]==0 and v['control_steps']==1+round(cfg['duration_s']*40)
            save(folder/'verified.json',v)
            print(q['case'],'success',v['success'],'gap_m',v['gap_m'],'ttc_s',v['ttc_s'],'modes',v['modes'],flush=True)
        if opt.workers==1:
            for q,cmd in zip(selected,cmds):execute(q,cmd)
        else:
            with concurrent.futures.ThreadPoolExecutor(max_workers=opt.workers) as pool:
                list(pool.map(execute,selected,cmds))
    finally:
        if manager and manager.poll() is None:manager.terminate();manager.wait(timeout=15)
if __name__=='__main__':main()

