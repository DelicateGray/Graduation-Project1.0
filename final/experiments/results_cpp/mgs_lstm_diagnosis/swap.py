"""CI-7 closed-loop diagnostic. Original adapter, fresh online inference, replace x or y after decoding.
'prior' is a deliberately privileged ablation, never deploy it as a causal predictor.
"""
import sys, json, subprocess, csv, os
from pathlib import Path
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
import stream as st
import run_closed as run
import numpy as np
b=run.baseline
read,save,sha=st.read,st.save,st.sha
tau=np.arange(1,26)*.2
arms=['cvx_mgsy','mgsx_priory','cvx_priory']
def prior(y,sp):
    # P2 knows the quintic profile and destination once a change has begun.
    # Reconstruct phase from current position. Do not use any recorded future or trigger time.
    y0=sp['y0'];dy=sp['y_to']-y0
    f=lambda s:s**3*(10+s*(-15+6*s))
    q=(y-y0)/dy
    assert -1e-10<=q<=1+1e-10
    if q<=0:return np.full_like(tau,y0)
    if q>=1:return np.full_like(tau,y0+dy)
    lo,hi=0.,1.
    for j in range(53):
        mid=(lo+hi)/2
        if f(mid)<q:lo=mid
        else:hi=mid
    return y0+dy*f(np.minimum(1.,(lo+hi)/2+tau/sp['t_lc_s']))
class Diagnostic(st.Online):
    def __init__(self,model):
        super().__init__(model[0]);self.arm,self.sp=model[1:]
        self.full=[]
    def respond(self,line):
        out=super().respond(line)
        code,pred,slots=self.records[-1]
        self.full.append(pred[1].copy())
        assert (code[2:]==0).all() and code[1] in (1,2)
        if code[1]==2:return out
        state=self.observations[-1][1]
        if 'cvx' in self.arm:pred[1,:,0]=state[1]+tau*state[3]
        if 'priory' in self.arm:pred[1,:,1]=prior(state[2],self.sp)
        z=out.split()
        assert len(z)==63 and z[3:5]==['1','1']
        z[5:55]=[format(v,'.16g') for v in pred[1].flat]
        return ' '.join(z)+'\n'
    def dump(self,folder):
        super().dump(folder)
        np.save(folder/'unmodified_online.npy',self.full)
def audit(path,d,arm,i):
    info=run.verify(path,d)
    info.update(intervention=arm,script=sha(Path(__file__)))
    with np.load(path/'raw5s.npz') as p:
        state=p['state']; xy=p['xy'][60:,0]; orig=np.load(path/'unmodified_online.npy')[60:]
        assert np.isfinite(orig).all() and len(state)==301
        assert np.array_equal(xy[:,:,0],state[60:,1,1,None]+tau*state[60:,1,3,None] if 'cvx' in arm else orig[:,:,0])
        assert np.array_equal(xy[:,:,1],np.stack([prior(y,d['actors'][0]) for y in state[60:,1,2]]) if 'priory' in arm else orig[:,:,1])
        with np.load(run.location('CI-7',i)/'raw5s.npz') as h:
            assert np.array_equal(state[:61],h['state'][:61])
            assert np.max(abs(state[:,1:]-h['state'][:,1:]))<1e-7
        if 'priory' in arm:
            k=np.flatnonzero(state[:,1,2]<3.5)[0]
            assert np.max(abs(xy[k-60:-100,:,1]-state[np.arange(k,len(state)-100)[:,None]+np.arange(4,101,4),1,2]))<1e-7
    return info
def main():
    run.guard()
    verify='--verify' in sys.argv
    net=None
    st.Online=Diagnostic
    for arm in arms:
        for i in (1,2,3):
            args,d=run.config('CI-7',i)
            path=D/'swap'/arm/str(i)
            stamp=path/'verified.json'
            if stamp.exists():
                assert audit(path,d,arm,i)==read(stamp)
            elif verify:raise ValueError(path)
            else:
                if net is None:net=st.load()
                path.mkdir(parents=True,exist_ok=False)
                args+=['--sim-template',str(b.MODEL),'--save-traj','--keep-erd','--viewer','--out',str(path)]
                save(path/'command.json',dict(runner=str(st.RUNNER),args=args,cwd=str(st.ROOT),env=dict(b.TRACES,RP_MGS_PIPE='1'),started=run.now(),intervention=arm,script=sha(Path(__file__))))
                st.drive((net,arm,d['actors'][0]),st.RUNNER,args,run.ENV,path)
                save(path/'finished.json',dict(ended=run.now(),returncode=0))
                save(stamp,audit(path,d,arm,i))
            v=read(stamp)
            print(arm,i,v['success'],v['gap_m'],v['collision'],v['p2_error_m'],flush=True)
    run.guard()
if __name__=='__main__':main()
