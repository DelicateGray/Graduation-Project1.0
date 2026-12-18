"""Secondary BR-02 ablations. Independent runs, no replacement of the 30 cases.
Run with --run to start fresh cases. Default / --verify never starts the simulator.
"""
import os, sys, time
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):os.environ[k]='1'
from projection import project, REG, LOW, HIGH, dt
from policy import apply as original, CONFIG, FIELDS, test_packet
from projection import movement
import run_adaptive as main_run
from pathlib import Path
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
import stream as st
import run_closed as rc
from run_closed import baseline as b, sha, save, read, now, ROOT, ENV, RUNNER, np
import concurrent.futures as cf
T=np.arange(1,26)*.2
ARMS=['lateral_only','history_3s','hold_steady']
BASE=D/'ablation'
def variant(arm,hist,z,last):
    short=hist[-CONFIG['stable_samples']:]
    m,info=test_packet(short,z,last)
    if info[-2]:
        return original(short,z,last)
    if arm=='lateral_only' or (arm=='history_3s' and np.ptp(hist[:,3])>CONFIG['span_mps']):
        return 0,z[:,0],None,info+[1.]
    if arm=='hold_steady' and last==2 and info[-1] and not m:
        v=short[-1,3];x=short[-1,1]
        dx,a=project(z[:,0]-x,v)
        limit=max(CONFIG['drift_min_mps'],CONFIG['drift_frac']*v)
        factor=limit/max(limit,float(abs(dt*np.cumsum(a)).max()))
        a*=factor
        return 2,x+movement(v,a),a,info+[factor]
    return original(short,z,last)
FILE=Path(__file__).resolve()
class Adaptive(st.Online):
    arm=None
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
            recent=np.asarray(self.observations[-61:])
            vals=out.split()
            offset=3
            for j in range(1,6):
                assert int(vals[offset])==j and int(vals[offset+1])==code[j]
                offset+=2
                if code[j]==1:
                    m,xnew,a,vals1=variant(self.arm,recent[:,j,:],pred[j],self.mode[-1][j-1])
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

def check(path,d,arm):
    item=main_run.verify(path,d)
    with np.load(path/'raw5s.npz') as r:
        code,xy,state=r['code'],r['xy'],r['state']
    pre,mode,sig=[np.load(path/(n+'.npy')) for n in ['neural_xy','mode','signals']]
    for k,j in zip(*np.nonzero(code==1)):
        m,x,_,info=variant(arm,state[k-60:k+1,j+1],pre[k,j],mode[k-1,j])
        assert mode[k,j]==m and np.max(abs(xy[k,j,:,0]-x))<1e-8
        assert np.allclose(info,sig[k,j],rtol=0,atol=1e-8)
    return dict(item,intervention=arm,adapter=sha(FILE))
def main():
    assert sys.argv[1:] in (['--run'],['--verify'],['--offline'])
    assert rc.guard()==read(D/'manifest.json')['gate']
    manifest=read(D/'manifest.json')
    assert manifest['launcher']==sha(D/'run_adaptive.py') and manifest['policy']==sha(D/'policy.py')
    assert manifest['projection']==sha(D/'projection.py')
    card=dict(arms=ARMS,script=sha(FILE),parent=sha(D/'manifest.json'),scene='BR-02',seeds=[1,2,3])
    cfg={i:rc.config('BR-02',i) for i in [1,2,3]}
    if sys.argv[1]=='--offline':
        for i in cfg:
            p=main_run.location('BR-02',i)
            with np.load(p/'raw5s.npz') as r: state,code=r['state'],r['code']
            pre=np.load(p/'neural_xy.npy')
            for arm in ARMS:
                mode=np.zeros_like(code)
                for k,j in zip(*np.nonzero(code==1)):
                    mode[k,j]=variant(arm,state[k-60:k+1,j+1],pre[k,j],mode[k-1,j])[0]
                print(i,arm,np.bincount(mode.flatten()))
        return
    if sys.argv[1]=='--run':
        BASE.mkdir(exist_ok=True)
        if not (BASE/'manifest.json').exists():save(BASE/'manifest.json',card)
    assert read(BASE/'manifest.json')==card
    jobs=[]
    for arm in ARMS:
        for i in cfg:
            p=BASE/arm/str(i)
            if (p/'verified.json').exists():
                assert check(p,cfg[i][1],arm)==read(p/'verified.json')
            elif sys.argv[1]=='--run':jobs.append((arm,i,p))
            else:raise ValueError(('Missing run',p))
    if jobs:
        net=st.load()
        manager=rc.license_manager()
        def run(job):
            arm,i,p=job
            args,d=cfg[i]
            p.mkdir(parents=True,exist_ok=False)
            args=args+['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(p)]
            save(p/'command.json',dict(runner=str(RUNNER),args=args,cwd=str(ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1'),
                 started=now(),intervention=arm,adapter=sha(FILE)))
            st.drive(net,RUNNER,args,ENV,p)
            save(p/'finished.json',dict(ended=now(),returncode=0))
            v=check(p,d,arm)
            save(p/'verified.json',v)
            print(now(),arm,i,v['success'],v['gap_m'],v['ttc_s'],v['modes'],flush=True)
        try:
            st.Online=Adaptive
            for arm in ARMS:
                Adaptive.arm=arm
                with cf.ThreadPoolExecutor(max_workers=2) as pool:list(pool.map(run,[job for job in jobs if job[0]==arm]))
        finally:
            if manager and manager.poll() is None:
                manager.terminate();manager.wait(timeout=15)
    rc.guard()
    print('Verified BR-02 secondary runs 9/9')
if __name__=='__main__':main()
