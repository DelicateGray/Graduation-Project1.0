"""MGS highD synchronous inference service, 20 Hz observations, 5 Hz temporal grid.
P2 positive road x, positive left y. All forecast positions cross the pipe in metres.
"""
from mgs_model import *
import subprocess, threading, csv, math
from collections import deque
ROOT=HERE.parents[1]
RUNNER=HERE/'runner/rp_sim_runner.exe'
STEP=.05
SIGN=np.array([1,-1],dtype=np.float64)
def parse(line):
    z=line.split()
    if len(z)!=54 or z[0]!='MGS_OBS':raise RuntimeError('MGS_OBS framing')
    seq=int(z[1])
    t,x,y,yaw,vx,vy,w=map(float,z[2:9])
    if not abs(STEP*seq-t)<1e-8:raise RuntimeError('Bad observation timestamp')
    slots=np.asarray(z[9:],dtype=float).reshape(5,9)
    assert np.array_equal(slots[:,0],np.arange(1,6))
    # [valid, x, y, vx, vy, length, width]. Use the world frame for velocities.
    state=np.zeros((6,7),float)
    c,s=math.cos(yaw),math.sin(yaw)
    state[0]=[1,x,y,c*vx-s*vy,s*vx+c*vy,4.69,1.85]
    state[1:]=slots[:,[1,2,3,5,6,7,8]]
    if not np.isfinite(state[state[:,0]>0]).all():raise ValueError('non-finite current observation')
    state[state[:,0]==0]=0.
    return seq,t,state
def regions(frame):
    """At most one closest body in each of eight highD neighbourhoods."""
    ok=frame[:,0].astype(bool)
    lanes=np.floor(frame[:,2]/3.5+.5).astype(int)
    dx=frame[None,:,1]-frame[:,None,1]
    dl=lanes[None,:]-lanes[:,None]
    adj=(np.abs(dl)<=1)&ok[None,:]&ok[:,None]&(~np.eye(6,dtype=bool))
    parallel=np.abs(dx)<.5*(frame[None,:,5]+frame[:,None,5])
    sector=(1-dl)*3+np.where(parallel&(dl!=0),1,np.where(dx>0,0,2))
    codes=np.full((6,6),-1,dtype=np.int8)
    for i in np.flatnonzero(ok[1:])+1:
        for j in np.argsort(np.abs(dx[i]))[::-1]:
            if adj[i,j]:
                k=sector[i,j]
                codes[i,codes[i]==k]=-1
                codes[i,j]=k
    return codes
def make_input(hist,neighbors,targets):
    """Indices -60:4:0 provide 16 samples. First is needed only for backward acceleration."""
    sub=hist[::4]
    f=np.concatenate((sub[1:,:,1:5], np.diff(sub[:,:,3:5],axis=0)/.2),axis=-1)
    # Last contiguous segment available at this snapshot. Acceleration requires both ends.
    active=hist[:,:,0].astype(bool)
    hi=np.where(active,np.arange(61)[:,None],-1).max(axis=0)
    lo=1+np.where((~active)&(np.arange(61)[:,None]<=hi),np.arange(61)[:,None],-1).max(axis=0)
    ticks=np.arange(4,61,4)[:,None]
    v=(ticks-4>=lo)&(ticks<=hi)
    f=f.reshape(15,6,3,2)*SIGN
    x=np.zeros((len(targets),11,15,6),np.float32)
    m=np.ones((len(targets),11,15),bool)
    ids=np.full((len(targets),11),-1,np.int8)
    origins=[]
    for b,i in enumerate(targets):
        # right/down y in the positive-x highD branch, expressed relative to target centre.
        c=f[-1,i,0]
        origins.append(hist[-1,i,1:3].copy())
        # 1 s / 50 ms = 20 observed frames. Index 4 starts at t-2.8s.
        live=(np.arange(4,61)[:,None]>=lo)&(np.arange(4,61)[:,None]<=hi)
        counts=((neighbors[4:,i,:,None]==np.arange(9)[None,None,:])&live[...,None]).sum(axis=0)
        selected=[i]
        for sector in [0,1,2,3,5,6,7,8]:
            def rank(other):
                t=hi[other]
                return (-int(counts[other,sector]),abs(hist[t,i,1]-hist[t,other,1]),int(other))
            for other in sorted(np.flatnonzero(counts[:,sector]>=20),key=rank):
                if other not in selected and v[:,other].any():selected.append(other)
        for j,other in enumerate(selected):
            good=v[:,other]
            a=f[:,other].copy()
            a[:,0]-=c
            x[b,j,good]=a.reshape(15,6)[good]
            m[b,j]=~good
            ids[b,j]=other
    if m[:,0].any():raise RuntimeError('incomplete target history')
    return x,m,np.array(origins),ids

class Online:
    def __init__(self,net):
        self.net=net; self.norm=stats()
        self.hist=deque(maxlen=61);self.neighbors=deque(maxlen=61)
        self.last=-1
        self.records=[];self.observations=[];self.timings=[]
    def respond(self,line):
        start=time.perf_counter()
        seq,t,state=parse(line)
        if seq!=self.last+1:raise RuntimeError('non-sequential observation')
        self.last=seq
        self.hist.append(state);self.neighbors.append(regions(state));self.observations.append(state)
        active=np.flatnonzero(state[1:,0]>0)+1
        targets=[]
        if len(self.hist)==61:
            h=np.asarray(self.hist)
            targets=[i for i in active if h[:,i,0].all()]
        code=np.where(state[:,0]>0,2,0)
        pred=np.full((6,25,2),np.nan)
        slots=np.full((6,11),-1,dtype=np.int8)
        if targets:
            x,m,o,ids=make_input(h,np.asarray(self.neighbors),targets)
            tick=time.perf_counter()
            # Decode relative to a local origin to avoid fp32 rounding on large world coordinates.
            local=relative_xy(infer(self.net,x,m,self.norm,compact=True),self.norm)
            end=time.perf_counter()
            xy=local.astype('float64')*SIGN+o[:,None,:]
            for b,i in enumerate(targets):
                slots[i]=ids[b]
                if np.isfinite(xy[b]).all():code[i]=1;pred[i]=xy[b]
                else:code[i]=3
        else:tick=end=time.perf_counter()
        values=['MGS_PRED',str(seq),format(t,'.17g')]
        for i in range(1,6):
            values.extend([str(i),str(code[i])])
            if code[i]==1:values.extend(format(v,'.16g') for v in pred[i].flat)
        self.records.append((code,pred,slots))
        answer=' '.join(values)+'\n'
        self.timings.append([seq,t,(tick-start)*1000,(end-tick)*1000,(time.perf_counter()-start)*1000,len(targets)])
        return answer
    def dump(self,dir):
        if not self.records:return
        code,pred,ids=map(np.stack,zip(*self.records))
        np.savez(dir/'raw5s.npz',times=.05*np.arange(len(code)),state=np.stack(self.observations),
                 code=code[:,1:].astype('int8'),xy=pred[:,1:],ids=ids[:,1:],future_s=np.arange(1,26)*.2)
        with (dir/'service.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['seq','t','prepare_ms','inference_ms','service_ms','batch']);w.writerows(self.timings)

def drive(net,exe,args,env,folder,timeout=270):
    service=Online(net)
    with (folder/'run.log').open('wb') as log,(folder/'stdout.log').open('w',encoding='utf8') as stdout:
        proc=subprocess.Popen([str(exe),*map(str,args)],cwd=ROOT,env=env,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,bufsize=0)
        timer=threading.Timer(timeout,proc.kill);timer.start()
        try:
            for raw in proc.stdout:
                if raw.startswith(b'MGS_OBS '):
                    reply=service.respond(raw.decode('ascii'))
                    proc.stdin.write(reply.encode('ascii'));proc.stdin.flush()
                else:stdout.write(raw.decode('utf8',errors='replace'))
            rc=proc.wait(timeout=10)
            if rc!=0:raise RuntimeError((rc,folder))
        finally:
            timer.cancel()
            if proc.poll() is None:proc.kill();proc.wait()
            service.dump(folder)
    return service

def check_packets(folder):
    with np.load(folder/'raw5s.npz') as pkt:
        state=pkt['state'];p=pkt['xy'];codes=pkt['code'];times=pkt['times']
    assert np.isfinite(p[codes==1]).all() and np.isnan(p[codes!=1]).all()
    act=state[:,1:,0]>0
    history=np.array([np.all(act[k-60:k+1],axis=0) if k>=60 else np.zeros(5,bool) for k in range(len(act))])
    assert np.array_equal(codes,np.where(act,np.where(history,1,2),0))
    ts=np.arange(1,62)*.05
    e=0.;seen=set()
    with (folder/'mgs_p2.csv').open(newline='') as f:
        for row in csv.DictReader(f):
            i=int(row['slot']);k=int(row['seq'])
            assert (k,i) not in seen and int(row['code'])==codes[k,i-1] and abs(float(row['t'])-times[k])<1.e-8
            seen.add((k,i))
            current=state[k,i,1:3]
            if codes[k,i-1]==1:
                xy=np.vstack((current,p[k,i-1]))
                expected=np.array([np.interp(ts,np.arange(26)*.2,w) for w in xy.T]).T
            else:expected=current+ts[:,None]*state[k,i,3:5]
            actual=np.asarray([[row['x'+str(j)],row['y'+str(j)]] for j in range(1,62)],float)
            assert np.isfinite(actual).all()
            e=max(e,np.abs(expected-actual).max())
    assert len(seen)==np.count_nonzero(codes) and e<1.e-7
    with (folder/'mgs_steps.csv').open() as f:steps=list(csv.DictReader(f))
    assert len(steps) in (2*len(codes)-1,2*len(codes)) and np.count_nonzero(codes==1)>0
    e1=max(float(x['p1_max_error_m']) for x in steps)
    assert e1<1e-7
    return dict(n_obs=len(codes),p2_error_m=e,p1_error_m=e1,network_packets=int((codes==1).sum()),
                history_cv=int((codes==2).sum()),invalid_cv=int((codes==3).sum()),control_steps=len(steps))
