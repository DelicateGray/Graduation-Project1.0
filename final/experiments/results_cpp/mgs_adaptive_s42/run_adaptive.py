"""Adaptive per-vehicle longitudinal kinematic projection on all ten P2 joint scenarios.
Run with --run to start fresh cases. Default / --verify never starts the simulator.
"""
import os, sys, time
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):os.environ[k]='1'
from projection import project, REG, LOW, HIGH, dt
from policy import apply, CONFIG, FIELDS
from pathlib import Path
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
import stream as st
import run_closed as rc
from run_closed import baseline as b, sha, save, read, now, ROOT, ENV, RUNNER, np
import concurrent.futures as cf
T=np.arange(1,26)*.2
LABEL='adaptive'
FILE=Path(__file__).resolve()
class Adaptive(st.Online):
    def __init__(self,net):
        super().__init__(net)
        self.neural=[];self.accel=[];self.mode=[];self.signals=[]
    def respond(self,line):
        out=super().respond(line)
        tick=time.perf_counter()
        code,pred,slots=self.records[-1]
        self.neural.append(pred[1:].copy())
        acc=np.full((5,25),np.nan)
        mode=np.zeros(5,dtype=np.int8);signals=np.full((5,len(FIELDS)),np.nan)
        if 1 in code[1:]:
            recent=np.asarray(self.observations[-CONFIG['stable_samples']:])
            vals=out.split()
            offset=3
            for j in range(1,6):
                assert int(vals[offset])==j and int(vals[offset+1])==code[j]
                offset+=2
                if code[j]==1:
                    m,xnew,a,vals1=apply(recent[:,j,:],pred[j],self.mode[-1][j-1])
                    signals[j-1]=vals1
                    mode[j-1]=m
                    if m:
                        acc[j-1]=a
                        pred[j,:,0]=xnew
                    vals[offset:offset+50:2]=[format(x,'.16g') for x in pred[j,:,0]]
                    offset+=50
            assert offset==len(vals)
            out=' '.join(vals)+'\n'
        self.accel.append(acc);self.mode.append(mode);self.signals.append(signals)
        self.timings[-1][4]+=(time.perf_counter()-tick)*1000
        return out
    def dump(self,folder):
        super().dump(folder)
        if self.records:
            np.save(folder/'neural_xy.npy',np.asarray(self.neural))
            np.save(folder/'accel.npy',np.asarray(self.accel))
            np.save(folder/'mode.npy',np.asarray(self.mode))
            np.save(folder/'signals.npy',np.asarray(self.signals))
def spot(net):
    online=Adaptive(net)
    for k in range(61):
        vals=['MGS_OBS',k,k*.05,k*.7,0.,0.,14.,0.,0.]
        for i in range(1,6):
            vals.extend([i,int(i!=3),10*i+k*.05*(9+i),1.5*(i-3),0,9+i,0,4.6,1.84])
        z=online.respond(' '.join(map(str,vals))).split()
        off=3
        for i in range(1,6):
            valid=i!=3
            typ=int(z[off+1])
            assert int(z[off])==i and typ==(0 if not valid else (1 if k==60 else 2))
            off+=2
            if typ==1:
                packet=np.asarray(z[off:off+50],float).reshape(25,2)
                x=10*i+3*(9+i)
                u=online.accel[-1][i-1]
                xx=x+np.cumsum(dt*(9+i+dt*np.cumsum(u)-dt*.5*u)) if online.mode[-1][i-1] else online.neural[-1][i-1,:,0]
                assert np.max(abs(packet[:,0]-xx))<1e-9
                assert np.max(abs(packet[:,1]-online.neural[-1][i-1,:,1]))<1e-10
                off+=50
        assert off==len(z)
def verify(path,d):
    info=rc.verify(path,d)
    with np.load(path/'raw5s.npz') as r:
        state=r['state'][:,1:]
        act=r['code']==1
        bits=r['xy']
        assert np.array_equal(r['future_s'],T)
    orig=np.load(path/'neural_xy.npy',allow_pickle=False)
    assert np.isfinite(orig[act]).all() and np.isnan(orig[~act]).all()
    assert np.array_equal(bits[act,:,1],orig[act,:,1])
    mode=np.load(path/'mode.npy',allow_pickle=False)
    signals=np.load(path/'signals.npy',allow_pickle=False)
    assert mode.shape==act.shape and np.isin(mode,[0,1,2]).all() and (mode[~act]==0).all()
    assert np.isfinite(signals[act]).all() and np.isnan(signals[~act]).all()
    same=act&(mode==0)
    assert np.array_equal(bits[same],orig[same])
    act=mode>0
    full=np.load(path/'accel.npy',allow_pickle=False)
    assert full.shape==(*act.shape,25) and np.isfinite(full[act]).all() and np.isnan(full[~act]).all()
    a=full[act]; k=state[act]
    vel=k[:,3,None]+dt*np.cumsum(a,axis=1)
    x=k[:,1,None]+np.cumsum(dt*(vel-.5*dt*a),axis=1)
    assert not act.any() or a.min()>=LOW-1e-7 and a.max()<=HIGH+1e-7 and vel.min()>=-1e-7
    assert not act.any() or np.max(abs(bits[act,:,0]-x))<1e-7
    return dict(**info,intervention=LABEL,adapter=sha(FILE),projection=sha(D/'projection.py'),
        policy=sha(D/'policy.py'),modes=[int(same.sum()),int((mode==1).sum()),int((mode==2).sum())],replaced_knots=int(act.sum())*len(T))
def location(s,i):return D/'runs'/s/str(i)/'joint_k2'
def main():
    assert sys.argv[1:] in ([],['--verify'],['--run'],['--offline'])
    launch=sys.argv[1:]==['--run']
    gate=rc.guard()
    assert sha(D/'projection.py')==read(D.parent/'mgs_ci7_forensics'/'manifest.json')['project']
    st.Online=Adaptive
    jobs=[(s,i) for s in ['BR-02','CI-7','CO-01',*[g for g in b.REGULAR if g!='CO-01'],'S1-dense','S5-mixed'] for i in (1,2,3)]
    configs={pair:rc.config(*pair) for pair in jobs}
    for (s,i),(_,d) in configs.items():
        ref=rc.location(s,i)
        assert read(ref/'scenario.json')==d and sha(ref/'scenario.json')==read(ref/'verified.json')['files']['scenario.json']
    manifest=dict(p2=b.P2,model=st.HASH,runner=sha(RUNNER),source='hd_causal_v1_s42',runtime=sha(A/'stream.py'),
        python=sys.version,torch=st.torch.__version__,cpu_threads=st.torch.get_num_threads(),workers=2,gate=gate,
        stats_sha=sha(st.STATS),launcher=sha(FILE),base_launcher=sha(A/'run_closed.py'),intervention=LABEL,
        projection=sha(D/'projection.py'),limits=[LOW,HIGH],regularization=REG,dt=dt,
        policy=sha(D/'policy.py'),thresholds=CONFIG,signal_names=FIELDS,
        pipeline='Causal target-specific lateral anomaly or stable low speed, selective longitudinal projection, original MGS y. 3 s CV warmup, +5 s knots to 3.05 s.',
        seed_pairs=[v[1]['case'] for v in configs.values()])
    if sys.argv[1:]==['--offline']:
        spot(st.load());print('Preflight: matched 30 scenarios and mixed active slots, valid and inactive.');return
    if launch and not (D/'manifest.json').exists():b.save(D/'manifest.json',manifest)
    assert read(D/'manifest.json')==manifest
    todo=[]
    for s,i in jobs:
        path=location(s,i)
        stamp=path/'verified.json'
        if stamp.exists():assert read(stamp)==verify(path,configs[s,i][1])
        elif launch:todo.append((s,i))
        else:raise RuntimeError(('Missing completed case',path))
    if not todo:print('Verified all 30 cases');return
    net=st.load();spot(net)
    def run(job):
        s,i=job
        args,d=configs[job];path=location(s,i)
        path.mkdir(parents=True,exist_ok=False)
        args=args+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(path)]
        save(path/'command.json',dict(runner=str(RUNNER),args=args,cwd=str(ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1'),
             started=now(),intervention=LABEL,adapter=sha(FILE)))
        st.drive(net,RUNNER,args,ENV,path)
        save(path/'finished.json',dict(ended=now(),returncode=0))
        v=verify(path,d)
        save(path/'verified.json',v)
        print(now(),s,i,'success',v['success'],'gap',v['gap_m'],'TTC',v['ttc_s'],'modes',v['modes'],flush=True)
    manager=rc.license_manager()
    try:
        run(todo[0])
        with cf.ThreadPoolExecutor(max_workers=2) as pool:list(pool.map(run,todo[1:]))
    finally:
        if manager and manager.poll() is None:
            manager.terminate();manager.wait(timeout=15)
    rc.guard()
    print('30/30 complete',now())
if __name__=='__main__':main()
