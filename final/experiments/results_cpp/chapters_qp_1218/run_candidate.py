"""Run a named thesis case using the reviewed clean controller and live MGS stream.

Default is configuration inspection only. --simulate always creates a new folder.
It never changes a control parameter, P2, the published index, or an archived result.
"""
from run_matrix import D,EXE,ENV,ROOT,a,b,rc,st,Lateral,setup,read,sha,save,now
from pathlib import Path
import argparse,subprocess,json,uuid
def main():
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument('scene',choices=read(D/'manifest.json')['scenes'])
    arg.add_argument('run_id',type=int,choices=read(D/'manifest.json')['ids'])
    arg.add_argument('method',choices=read(D/'manifest.json')['arms'])
    arg.add_argument('--simulate',action='store_true',help='Run CarSim once and store under replays/')
    opts=arg.parse_args()
    h,index,cases=setup()
    j,=[r for r in index if (r['scene'],r['run_id'],r['arm'])==(opts.scene,opts.run_id,opts.method)]
    cfg=cases[j['case']]
    cmd=b.cmd(opts.scene,opts.run_id,opts.method)
    assert json.loads(subprocess.check_output([str(EXE),*cmd,'--describe-case'],cwd=ROOT,env=ENV))==cfg
    print('Case',cfg['case'],'seed',cfg['seed'],'controller',cfg['controller_mask'],'record',j['path'])
    if not opts.simulate:return
    net=st.load()
    dst=D/'replays'/(j['case']+'_'+uuid.uuid4().hex[:10])
    dst.mkdir(parents=True,exist_ok=False)
    args=cmd+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(dst)]
    save(dst/'command.json',dict(runner=str(EXE),args=args,cwd=str(ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1'),
        started=now(),intervention='lateral_only',adapter=h['adapter'],launcher=sha(Path(__file__)),seed=cfg['seed'],run_id=j['run_id']))
    manager=rc.license_manager();normal=st.Online
    try:
        st.Online=Lateral
        st.drive(net,EXE,args,ENV,dst)
    finally:
        st.Online=normal
        if manager and manager.poll() is None:manager.terminate();manager.wait(timeout=15)
    save(dst/'finished.json',dict(ended=now(),returncode=0))
    result=a.check(dst,cfg,'lateral_only')
    result.update(runner=sha(EXE),launcher=sha(Path(__file__)),run_id=j['run_id'])
    assert result['modes'][2]==0 and result['control_steps']==1+round(cfg['duration_s']*40)
    save(dst/'verified.json',result)
    print('Result',dst,'success',result['success'],'minimum gap',result['gap_m'])
if __name__=='__main__':main()
