"""Offline/online diagnostics for forward-flow CI-7 only. Inputs are current observation + the 25 MGS x forecasts."""
import numpy as np
from scipy.optimize import lsq_linear, minimize
dt=.2
T=dt*np.arange(1,26)
H=np.tril(np.ones((25,25)))
B=(np.arange(25)[:,None]-np.arange(25)[None,:]+.5)*(dt*dt)*H
S=H*dt
LOW=-5.
HIGH=3.
REG=.04
R=np.vstack((B,np.eye(25)*np.sqrt(REG)))
def isotonic(p):
    """Equal-weight least-squares projection onto 0 <= d1 <= ... <= d25, PAVA."""
    means=[];size=[]
    for x in p:
        means.append(float(x));size.append(1)
        while len(means)>1 and means[-2]>means[-1]:
            a,n=means.pop(),size.pop()
            means[-1]=(means[-1]*size[-1]+a*n)/(size[-1]+n)
            size[-1]+=n
    return np.maximum(np.repeat(means,size),0.)
def movement(v,a):
    return T*v+B@a
def project(p,v):
    """Minimum squared position error plus acceleration regularization.
    Variables are accelerations in each 200 ms interval, with nonnegative speed constraints.
    """
    assert p.shape==(25,) and np.isfinite(p).all() and v>=0.
    target=p-v*T
    b=np.r_[target,np.zeros(25)]
    res=lsq_linear(R,b,bounds=(LOW,HIGH),method='bvls',tol=1e-10,max_iter=150)
    if not res.success:raise ValueError(res.message)
    a=res.x
    if (v+S@a).min() < -1e-9:
        f=lambda q: .5*np.sum((R@q-b)**2)
        g=lambda q: R.T@(R@q-b)
        opt=minimize(f,np.zeros(25),jac=g,method='SLSQP',bounds=[(LOW,HIGH)]*25,
                     constraints=[dict(type='ineq',fun=lambda q:v+S@q,jac=lambda q:S)],
                     options=dict(ftol=1e-9,maxiter=200))
        if not opt.success:raise ValueError(opt.message)
        a=opt.x
    assert np.min(v+S@a)>-1e-7 and a.min()>=LOW-1e-8 and a.max()<=HIGH+1e-8
    out=movement(v,a)
    assert np.min(np.diff(np.r_[0.,out]))>-1e-7
    return out,a
def correct(kind,p,v):
    if kind=='raw':return p.copy(),np.full(25,np.nan)
    if kind=='mono':return isotonic(p),np.full(25,np.nan)
    if kind=='project':return project(p,v)
    raise KeyError(kind)
