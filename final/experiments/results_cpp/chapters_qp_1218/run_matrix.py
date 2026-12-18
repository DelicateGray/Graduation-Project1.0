"""CarSim matrix for the clean tracking patch. --run starts only the 36 missing ch3 runs."""
from branch import D,H,Q,P,R,EXE,sha,make,save_once,read
import sys,json,concurrent.futures as cf,subprocess
from pathlib import Path
from collections import Counter
sys.path.insert(0,str(H))
import run_six as h
from run_six import a,rc,st,b,Lateral,ENV,ids,ROOT,save,now
DONE=['CI-7','BR-02','S5-mixed','LC-01']
NEW=['S1-dense','CI-01','CO-01','DN-01','BS-01','CH-01']
def setup():
    compiled=make()
    orig,old,cases=h.setup()
    fair=read(Q/'evidence.json')
    hist=read(H/'evidence.json')
    assert set(DONE+NEW)==set(orig['scenes'])
    assert orig==read(Q/'experiment.json')['original']
    out=[]
    for x in old:
        z=dict(x);s=x['scene'];i=x['run_id'];arm=x['arm']
        if arm=='ch3only':
            z.pop('archive_sha256',None)
            if s in DONE:
                path=(Q/'recheck' if i==1 else Q)/'runs'/s/str(i)/'F'
                stamp=fair['records'][str(path.relative_to(Q))]
                z.update(source='regression' if i==1 else 'fair',path=str(path),reuse=True,archive_sha256=stamp)
                assert read(path/'verified.json')['arm']=='F'
            else:
                z.update(source='patch',path=str(D/'runs'/s/str(i)/'ch3only'),reuse=False)
        else:
            z.update(source='equivalent' if x['source']=='equivalent' else 'direct',reuse=True,archive_sha256=hist['stamps'][x['case']])
        if z['reuse']:
            p=Path(z['path'])
            assert sha(p/'verified.json')==z['archive_sha256']
            v=read(p/'verified.json')
            assert v['checkpoint']==orig['model'] and v['modes'][2]==0 and v['seed']==z['seed']
            assert all(orig[k]==v[k] for k in ('adapter','projection','policy','service'))
            assert read(p/'scenario.json')==cases[z['case']]
        out.append(z)
    counts=dict(Counter(z['source'] for z in out))
    assert counts==dict(regression=4,fair=20,direct=93,equivalent=27,patch=36),counts
    assert len(out)==len(set(z['path'] for z in out))==180
    def check(z):
        args=b.cmd(z['scene'],z['run_id'],z['arm'])
        case=cases[z['case']]
        cfg=json.loads(subprocess.check_output([str(EXE),*args,'--describe-case'],cwd=ROOT,env=ENV))
        assert cfg==case,(z['case'],cfg)
    if not (D/'manifest.json').exists():
        with cf.ThreadPoolExecutor(max_workers=4) as pool:list(pool.map(check,out))
    save_once(D/'index.json',out);save_once(D/'cases.json',cases)
    card=dict(orig,launcher=sha(__file__),runner=sha(EXE),index=sha(D/'index.json'),cases=sha(D/'cases.json'),
              build=sha(R/'build.json'),counts=counts,fair_evidence=sha(Q/'evidence.json'),history_evidence=sha(H/'evidence.json'),
              history_launcher=orig['launcher'],history_runner=orig['runner'],instrumented=sha(Q/'fair.exe'),new_scenes=NEW)
    save_once(D/'manifest.json',card)
    return card,out,cases
def main(mode):
    assert mode in ('--prepare','--run','--verify')
    header,idx,cases=setup()
    print(now(),header['counts'],flush=True)
    if mode=='--prepare':return
    def verify(z):
        p=Path(z['path']);cfg=cases[z['case']]
        assert read(p/'finished.json')['returncode']==0
        cmd=read(p/'command.json')
        assert cmd['runner']==str(EXE) and cmd['env']==dict(b.TRACES,RP_MGS_PIPE='1') and cmd['launcher']==header['launcher']
        v=a.check(p,cfg,'lateral_only')
        assert v['modes'][2]==0 and v['control_steps']==round(cfg['duration_s']*40)+1
        v.update(runner=sha(EXE),launcher=header['launcher'],run_id=z['run_id'])
        return v
    def one(z):
        p=Path(z['path'])
        if not (p/'finished.json').exists():
            p.mkdir(parents=True,exist_ok=False)
            args=b.cmd(z['scene'],z['run_id'],z['arm'])+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(p)]
            save(p/'command.json',dict(runner=str(EXE),args=args,cwd=str(ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1'),
                 started=now(),intervention='lateral_only',adapter=header['adapter'],launcher=header['launcher'],seed=z['seed'],run_id=z['run_id']))
            st.drive(net,EXE,args,ENV,p)
            save(p/'finished.json',dict(ended=now(),returncode=0))
        v=verify(z);save(p/'verified.json',v)
        print(now(),z['case'],v['success'],v['gap_m'],v['ttc_s'],flush=True)
    pending=[]
    for z in idx:
        if z['reuse']:continue
        stamp=Path(z['path'])/'verified.json'
        if stamp.exists():assert read(stamp)==verify(z)
        elif mode=='--run':pending.append(z)
        else:raise FileNotFoundError(stamp)
    if pending:
        pending.sort(key=lambda z:(z['i'],NEW.index(z['scene'])))
        net=st.load()
        manager=rc.license_manager();normal=st.Online
        try:
            st.Online=Lateral
            with cf.ThreadPoolExecutor(max_workers=2) as pool:
                list(pool.map(one,pending[:2]))
                list(pool.map(one,pending[2:]))
        finally:
            st.Online=normal
            if manager and manager.poll() is None:manager.terminate();manager.wait(timeout=15)
    assert setup()[0]==header
    print(now(),'36/36 validated, 144 archived source stamps matched',flush=True)
if __name__=='__main__':main(sys.argv[1])
