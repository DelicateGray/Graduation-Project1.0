"""Isolated six-channel MGS CI-7 experiments. Never modify archived model or P2.
--offline = preflight, --run = new CarSim cases; --verify is read-only.
"""
import os,sys,time,json,subprocess,concurrent.futures
from pathlib import Path
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):os.environ[k]='1'
from projection import *
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
import stream as st
import run_closed as rc
from run_closed import baseline as b, sha, save, read, now, ROOT, ENV, RUNNER
scenarios={'base':None,'minus05':(4.5,36.4,.5),'minus10':(4.5,32.8,1.)}
arms=('raw','mono','project')
def path(sc,arm,i):
    if sc=='base' and arm=='raw':return rc.location('CI-7',i)
    return D/'runs'/sc/arm/str(i)
def config(sc,i):
    args,d=rc.config('CI-7',i)
    assert d==read(rc.location('CI-7',i)/'scenario.json') and d['seed']==6400+i
    if scenarios[sc]:
        t,w,j=scenarios[sc]
        args+=['--actor-param','1.events='+f'{t}:{w}:{j}']
        d['actors'][0]['speed_events']=[[t,w/3.6,j]]
        got=json.loads(subprocess.check_output([str(RUNNER),*args,'--describe-case'],env=ENV,cwd=ROOT))
        assert got==d,(got['actors'][0],d['actors'][0])
    return args,d
class Service(st.Online):
    def __init__(self,model):
        super().__init__(model[0]);self.arm=model[1];self.neural=[];self.acc=[]
    def respond(self,line):
        out=super().respond(line)
        tick=time.perf_counter()
        code,pred,slots=self.records[-1]
        assert code[1] in (1,2) and (code[2:]==0).all()
        self.neural.append(pred[1].copy())
        acc=np.full(25,np.nan)
        if code[1]==1 and self.arm!='raw':
            _,x,_,v=self.observations[-1][1,:4]
            d,acc=correct(self.arm,pred[1,:,0]-x,v)
            pred[1,:,0]=x+d
            z=out.split()
            assert len(z)==63 and z[3:5]==['1','1']
            z[5:55:2]=[format(q,'.16g') for q in pred[1,:,0]]
            out=' '.join(z)+'\n'
        self.acc.append(acc)
        self.timings[-1][4]+=(time.perf_counter()-tick)*1000
        return out
    def dump(self,folder):
        super().dump(folder)
        if self.records:np.savez(folder/'intervention.npz',raw_xy=np.stack(self.neural),a=np.stack(self.acc))
def audit(sc,arm,i,desc):
    folder=path(sc,arm,i)
    z=rc.verify(folder,desc)
    if sc=='base' and arm=='raw':return z
    with np.load(folder/'raw5s.npz') as r,np.load(folder/'intervention.npz') as q:
        s=r['state'];pred=r['xy'][:,0];active=r['code'][:,0]==1
        assert len(s)==301 and active.sum()==241 and active[60:].all()
        orig=q['raw_xy'];a=q['a']
        assert np.array_equal(orig[active,:,1],pred[active,:,1])
        for k in np.flatnonzero(active):
            _,x,_,v=s[k,1,:4]
            d,u=correct(arm,orig[k,:,0]-x,v)
            assert np.max(np.abs(pred[k,:,0]-x-d))<1e-8
            assert np.allclose(a[k],u,rtol=0,atol=1e-7,equal_nan=True)
        assert (s[:,1,3]>0.).all()
    return dict(**z,variant=sc,arm=arm,script=sha(Path(__file__)),projection=sha(D/'projection.py'))
def offline():
    assert np.allclose(isotonic(np.array([-2.,4.,0.,5.])),[0.,2.,2.,5.])
    assert np.max(abs(project(T*11.,11.)[0]-T*11.))<1e-8
    for i in [1,2,3]:
        with np.load(path('base','raw',i)/'raw5s.npz') as r:
            s=r['state'][:,1];p=r['xy'][:,0,:,0]
        before=(np.arange(len(s))>=83)&(np.arange(len(s))<=118)
        for arm in arms:
            z=np.asarray([correct(arm,p[k]-s[k,1],s[k,3])[0] for k in np.flatnonzero(before)])
            print(i,arm,'reverse',np.sum(z[:,0]<0),'RMSE at 200ms', np.mean((z[:,0]-(s[4:len(before)+4,1][np.flatnonzero(before)]-s[before,1]))**2)**.5)
def main():
    assert sys.argv[1:] in [['--offline'],['--run'],['--verify']]
    rc.guard()
    st.Online=Service
    configs={(sc,i):config(sc,i) for sc in scenarios for i in (1,2,3)}
    jobs=[(sc,arm,i) for sc in scenarios for arm in arms for i in (1,2,3)]
    manifest=dict(parent=sha(A/'manifest.json'),runner=sha(RUNNER),checkpoint=st.HASH,stats=sha(st.STATS),
            service=sha(A/'stream.py'),base=sha(A/'run_closed.py'),adapter=sha(Path(__file__)),
            project=sha(D/'projection.py'),variants=scenarios,methods=arms,cases=jobs,
            unchanged_base='linked archived raw MGS triplet',dt=dt,limits=[LOW,HIGH],regularization=REG)
    manifest=json.loads(json.dumps(manifest))
    if '--offline' in sys.argv:offline();print('All configs matched');return
    if '--run' in sys.argv:b.save(D/'manifest.json',manifest)
    assert read(D/'manifest.json')==manifest
    todo=[]
    for sc,arm,i in jobs:
        f=path(sc,arm,i)/'verified.json'
        if f.exists():assert read(f)==audit(sc,arm,i,configs[sc,i][1])
        elif '--run' in sys.argv and not (sc=='base' and arm=='raw'):todo.append((sc,arm,i))
        else:raise ValueError(f)
    if not todo:print('Verified 27/27 including 3 archived raw');return
    model=st.load()
    def run(job):
        sc,arm,i=job;args,d=configs[sc,i]
        f=path(sc,arm,i);f.mkdir(parents=True,exist_ok=False)
        args=args+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(f)]
        save(f/'command.json',dict(runner=str(RUNNER),args=args,env=dict(b.TRACES,RP_MGS_PIPE='1'),cwd=str(ROOT),
                                   started=now(),manifest=sha(D/'manifest.json'),variant=sc,method=arm))
        st.drive((model,arm),RUNNER,args,ENV,f)
        save(f/'finished.json',dict(ended=now(),returncode=0))
        z=audit(sc,arm,i,d);save(f/'verified.json',z)
        print(now(),sc,arm,i,'success',z['success'],'gap',z['gap_m'],'contact',z['collision'],flush=True)
    manager=rc.license_manager()
    try:
        run(todo[0])
        with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:list(pool.map(run,todo[1:]))
    finally:
        if manager and manager.poll() is None:manager.terminate();manager.wait(timeout=15)
    rc.guard()
    print('All cases complete')
if __name__=='__main__':main()
