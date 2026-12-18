"""Causal, per-vehicle selection. No ego plan, future truth, case, seed or time input."""
import numpy as np
from projection import dt, LOW, HIGH, project, movement
CONFIG=dict(window=15,first_m=.35,envelope_floor_mps=2.,envelope_frac=.25,
            reverse_mps=.05,enter=1.,stay=.5,vy_mps=.20,incipient_vy_mps=.05,dy_m=.5,
            lateral_samples=9,stable_samples=13,low_mps=4.,span_mps=.20,steady_acc=.5,
            drift_min_mps=.25,drift_frac=.1)
FIELDS=['severity','reverse','first_residual_m','excess_mps','lateral_peak_mps','dy2_m',
        'speed_span_mps','current_acc_mps2','lateral','steady','factor']
MID=dt*(np.arange(CONFIG['window'])+.5)
def test_packet(hist,z,last,c=CONFIG):
    """Last 13 consecutive 50 ms observations, absolute world 5 s MGS, prior mode."""
    x,y,v=hist[-1,1:4]
    assert len(hist)==c['stable_samples'] and hist[:,0].all() and v>=0
    # Average velocities in 200 ms intervals, bounded by instantaneous reachable velocities.
    xv=z[:c['window'],0]; u=np.empty(len(xv))
    u[0]=(xv[0]-x)/dt;u[1:]=(xv[1:]-xv[:-1])/dt
    violation=max(0.,float((np.maximum(0.,v+LOW*MID)-u).max()),float((u-v-HIGH*MID).max()))
    reverse=u.min() < -c['reverse_mps']
    first=abs(u[0]-v)*dt
    score=max(float(reverse),first/c['first_m'],violation/max(c['envelope_floor_mps'],v*c['envelope_frac']))
    vy=np.abs(hist[-c['lateral_samples']:,4]).max()
    dy=np.abs(z[:10,1]-y).max()
    lat=vy>=c['vy_mps'] or (vy>=c['incipient_vy_mps'] and dy>=c['dy_m'])
    span=np.ptp(hist[:,3]); acc=(v-hist[-5,3])/.2
    steady=v<=c['low_mps'] and span<=c['span_mps'] and abs(acc)<=c['steady_acc']
    family=1 if lat else (2 if steady else 0)
    threshold=c['stay'] if family and last==family else c['enter']
    mode=family if score>=threshold else 0
    return mode,[score,float(reverse),first,violation,vy,dy,span,acc,float(lat),float(steady)]
def apply(hist,z,last):
    m,info=test_packet(hist,z,last)
    factor=1.
    if m:
        x,v=hist[-1,1],hist[-1,3]
        dx,a=project(z[:,0]-x,v)
        if m==2:
            # Stable low speed: retain MGS acceleration shape, shrink its maximum
            # integrated speed drift over the trajectory to a measured-speed band.
            limit=max(CONFIG['drift_min_mps'],CONFIG['drift_frac']*v)
            factor=limit/max(limit,float(abs(dt*np.cumsum(a)).max()))
            a=a*factor;dx=movement(v,a)
        pred=x+dx
    else:
        a=None;pred=z[:,0]
    return m,pred,a,info+[factor]
