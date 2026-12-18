"""Read-only CI-7 response audit. python -B mechanism.py [--check], no simulation or training."""
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import sys

sys.dont_write_bytecode = True
for var in ('MGS_CPU', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS','OMP_NUM_THREADS'):
    os.environ[var] = '1'

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
LIVE = HERE.parents[1]/'mgs_hd_causal_v1_s42'
sys.path.insert(0, str(LIVE))
import stream as st
from deployment.highd_io import parameters

# Every origin precedes first recorded overlap. Assess the head output itself,
# never feed future truth, future neighbor state, or synthetic labels.
TICKS = (100,110,115,118,119,120)
GRID = np.arange(81,dtype=np.float64)/40.
SEEDS = (6401,6402,6403)
STATS = st.stats()
MU,SD = parameters(STATS)
SIGMA = float(SD[0])
LOG = {'files':{},'torch':str(torch.__version__),'numpy':np.__version__,'cpu_threads':1,
       'alpha_step':.025,'target_vx_mps':40/3.6,'anchor_z':-float(MU[0])/SIGMA,
       'true_02_z':(40/3.6*.2-float(MU[0]))/SIGMA,'pos_std_ratio':SIGMA/float(SD[1])}


def save(name, rows):
    if name.endswith('.csv'):
        buf = io.StringIO(newline='')
        w = csv.DictWriter(buf, list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
        payload = buf.getvalue().encode('utf-8-sig')
    else:
        payload = (json.dumps(rows,indent=2,allow_nan=False)+'\n').encode()
    dest = HERE/name
    if '--check' in sys.argv:
        assert dest.read_bytes()==payload, name
    else:
        dest.write_bytes(payload)


def verify(p, expected):
    h = hashlib.sha256(p.read_bytes()).hexdigest()
    assert h==expected,p
    LOG['files'][p.relative_to(LIVE).as_posix()] = h


def snapshots():
    xs,ms,forecasts,keys,online = [],[],[],[],[]
    with (LIVE/'loop_runs.csv').open(encoding='utf-8-sig') as f:
        first = {int(r['seed']):float(r['first_collision_s']) for r in csv.DictReader(f)
                 if r['scene']=='CI-7' and r['source']=='MGS'}
    assert min(first.values())>max(TICKS)*.05
    for i,seed in enumerate(SEEDS,1):
        folder = LIVE/'runs'/'CI-7'/str(i)/'joint_k2'
        stamp = st.read(folder/'verified.json')
        assert stamp['seed']==seed and stamp['checkpoint']==st.HASH
        verify(folder/'raw5s.npz',stamp['files']['raw5s.npz'])
        with np.load(folder/'raw5s.npz',allow_pickle=False) as p:
            s,ids,y,c,t = (p[k] for k in ('state','ids','xy','code','times'))
        assert np.all(c[60:,0]==1) and np.all(ids[60:,0]==[1,0]+9*[-1])
        assert np.allclose(t,np.arange(len(s))*.05) and np.max(abs(s[:,1,3]-40/3.6))<1e-10
        assert np.max(abs(np.diff(s[:,1,1])/.05-40/3.6))<1e-8
        rel = np.stack([st.regions(z) for z in s])
        for k in TICKS:
            x,m,o,slot = st.make_input(s[k-60:k+1],rel[k-60:k+1],[1])
            assert not m[0,:2].any() and m[0,2:].all() and np.array_equal(ids[k,0],slot[0])
            assert x[0,0,-1,0]==x[0,0,-1,1]==0 and not x[0,0,:,4].any()
            xs.append(x[0])
            ms.append(m[0])
            keys.append({'seed':seed,'t_s':k/20})
            forecasts.append((y[k,0]-o[0])*st.SIGN)
        for k in range(60,141):
            dx = y[k,0,:,0]-s[k,1,1]
            step = np.diff(np.r_[0.,dx])
            online.append(dict(seed=seed,t_s=k/20,first_contact_s=first[seed],
                         origin_before_contact=int(k/20<first[seed]),
                         endpoint_before_contact=int((k+4)/20<first[seed]),
                         first_dx_m=dx[0],first_dy_m=y[k,0,0,1]-s[k,1,2],
                         first_reverse=int(dx[0]<0),negative_steps=int((step<0).sum()),
                         negative_slopes_125=int((step[:7]<0).sum()),
                         negative_slopes_305=int((step[:16]<0).sum()),
                         first_negative_segment=int(np.flatnonzero(step<0)[0]+1) if np.any(step<0) else None,
                         min_step_m=step.min(),max_step_m=step.max()))
    save('online.csv',online)
    x,m = np.asarray(xs),np.asarray(ms)
    assert (x[:,0,:,::2]==x[:1,0,:,::2]).all()
    return x,m,keys,np.stack(forecasts)


def sweep(model,x,m,keys,saved):
    full = st.relative_xy(st.infer(model,x,m,STATS),STATS)
    actual_err = float(np.max(np.abs(saved-full)))
    assert actual_err<.001
    LOG['full_vs_saved_max_m'] = actual_err
    a = np.repeat(x,len(GRID),axis=0)
    b = np.repeat(m,len(GRID),axis=0)
    a[:,0,:,1::2] *= np.tile(GRID,len(x))[:,None,None]
    assert np.array_equal(a[:,1:],np.repeat(x[:,1:],len(GRID),axis=0))
    assert np.array_equal(a[:,0,:,::2],np.repeat(x[:,0,:,::2],len(GRID),axis=0))
    z = st.infer(model,a,b,STATS,compact=True,batch=64)
    pred = st.relative_xy(z,STATS).reshape(len(x),len(GRID),25,2)
    assert np.isfinite(pred).all()
    LOG['compact_vs_saved_max_m'] = float(np.max(abs(pred[:,40]-saved)))
    assert LOG['compact_vs_saved_max_m']<.001
    rows,knots = [],[]
    for i,key in enumerate(keys):
        for j,alpha in enumerate(GRID):
            dx,dy = pred[i,j].T
            step = np.diff(np.r_[0.,dx])
            k = i*len(GRID)+j
            peak_v,peak_a = np.max(abs(a[k,0,:,[3,5]]),axis=1)
            rows.append(dict(**key,alpha=alpha,peak_vy_mps=peak_v,peak_ay_mps2=peak_a,
                        first_z_x=z[k,0,0],first_dx_m=dx[0],first_dy_p2_m=-dy[0],
                        first_x_minus_cv_m=dx[0]-.2*40/3.6,first_reverse=int(dx[0]<0),
                        negative_steps_5s=int((step<0).sum()),min_step_5s_m=step.min(),
                        max_step_5s_m=step.max(),dx_04_m=dx[1],dx_06_m=dx[2],dx_1_m=dx[4],
                        dx_125_m=.75*dx[5]+.25*dx[6],dx_3_m=dx[14],dx_5_m=dx[24]))
            if j==40:
                for r in range(25):
                    knots.append(dict(**key,horizon_s=(r+1)/5,dx_m=dx[r],dy_p2_m=-dy[r],
                                      step_dx_m=step[r],implied_vx_mps=5*step[r],
                                      cv_dx_m=(r+1)/5*40/3.6))
    save('scan.csv',rows)
    save('knots.csv',knots)


def integrated(model,x,m,n,base):
    """Midpoint quadrature on one physical path. Differentiate the first x only."""
    low = st.normalize(base,m,STATS)
    delta = st.normalize(x,m,STATS)-low
    assert not delta[:,1:].any() and not delta[:,0,:,::2].any()
    # Skip only fully masked temporal encodings, restore all 11 slots for interaction.
    def forward(raw):
        count = len(raw)
        valid = torch.zeros((count,2,15),dtype=torch.bool)
        hidden = model.ts_net(raw,valid)
        feature,_ = model.agg_net(hidden,valid)
        restored = torch.cat((feature,feature.new_zeros((count,9,256))),dim=1)
        missing = torch.arange(11)[None,:].expand(count,-1)>=2
        return model.decoder(model.social_net(restored,missing)[:,0])
    with torch.no_grad():
        both = np.concatenate([low,low+delta])
        mm = torch.from_numpy(np.concatenate([m,m]))
        compact = forward(torch.from_numpy(both[:,:2]))
        full = model(torch.from_numpy(both),mm)
        LOG['ig_endpoint_max_m'] = float(np.abs((compact-full).numpy()*SD[:2]).max())
        assert LOG['ig_endpoint_max_m']<.001
    acc = np.zeros_like(low[:,:2],dtype=np.float64)
    for j in range(0,n,16):
        t = ((np.arange(j,min(j+16,n))+.5)/n).astype(np.float32)
        path = low[None,:,:2]+delta[None,:,:2]*t[:,None,None,None,None]
        v = torch.from_numpy(path.reshape(-1,2,15,6)).requires_grad_(True)
        grad = torch.autograd.grad(forward(v)[:,0,0].sum(),v)[0].numpy()
        acc += grad.reshape(path.shape).sum(axis=0,dtype=float)
    return (acc*delta[:,:2]/n*SIGMA)[:,0,:,1::2]


@torch.no_grad()
def branches(model,x,m):
    """Record pooled state, each residual addition and both decoder preactivations."""
    inp = torch.from_numpy(st.normalize(x,m,STATS))
    mask = torch.from_numpy(m)
    h = model.ts_net(inp,mask)
    a,r = model.agg_net(h,mask)
    terms = [a[:,0]]
    for block in model.social_net.mh_selfatt:
        v = block.norm_1(a)
        att = block.self_att(v,v,v,att_mask=r,key_mask=r)
        tmp = a+att
        ff = block.mlp(block.norm_2(tmp))
        a = (tmp+ff).masked_fill(r[...,None],0)
        terms.extend((att[:,0],ff[:,0]))
    decoder = model.decoder.pred_net
    h1 = decoder[0](a[:,0])
    h2 = decoder[2](decoder[1](h1))
    z = decoder[4](decoder[3](h2))
    reference = model(inp,mask)
    assert torch.max((z.view(-1,25,2)-reference).abs())*SIGMA < .001
    return [v.numpy().astype(float) for v in (torch.stack(terms),h1,h2,z)]


def slope(a,b):
    return np.divide(np.maximum(0,b)-np.maximum(0,a),b-a,
                     out=(a>0).astype(float),where=a!=b)


def difference(model,left,right):
    """Sum of pooled component and the six interaction increments, in metres."""
    low,u1,u2,z0 = left
    high,v1,v2,z1 = right
    W1,W2,W3 = [model.decoder.pred_net[j].weight.detach().numpy().astype(float) for j in (0,2,4)]
    # The secant through each pair of ReLU inputs yields an exact finite-difference identity.
    w = ((W3[0]*slope(u2,v2))@W2*slope(u1,v1))@W1*SIGMA
    contribution = np.einsum('snk,nk->sn',high-low,w).T
    target = (z1[:,0]-z0[:,0])*SIGMA
    assert abs(contribution.sum(1)-target).max()<.001
    return contribution


def intervals(model,x,m,keys):
    rows = []
    start = 0.
    copy = x.copy()
    copy[:,0,:,1::2] = 0.
    left = branches(model,copy,m)
    for end in (.5,.75,1.,1.5,2.):
        copy[:,0,:,1::2] = end*x[:,0,:,1::2]
        right = branches(model,copy,m)
        contrib = difference(model,left,right)
        for i,key in enumerate(keys):
            start_dx = left[3][i,0]*SIGMA+MU[0]
            end_dx = right[3][i,0]*SIGMA+MU[0]
            rows.append(dict(**key,start_alpha=start,end_alpha=end,start_dx_m=start_dx,
                             end_dx_m=end_dx,delta_dx_m=end_dx-start_dx,pool_m=contrib[i,0],
                             social1_m=contrib[i,1:3].sum(),social2_m=contrib[i,3:5].sum(),
                             social3_m=contrib[i,5:7].sum(),
                             layer1_relu_switches=int(((left[1][i]>0)!=(right[1][i]>0)).sum()),
                             layer2_relu_switches=int(((left[2][i]>0)!=(right[2][i]>0)).sum()),
                             sum_error_m=contrib[i].sum()-end_dx+start_dx))
        left,start = right,end
    save('intervals.csv',rows)


def explain(model,x,m,keys):
    use = [i for i,key in enumerate(keys) if key['t_s']==5.95]
    x,m = x[use],m[use]
    base = x.copy()
    base[:,0,:,1::2] = 0.
    low,u1,u2,z0 = branches(model,base,m)
    high,v1,v2,z1 = branches(model,x,m)
    W3 = model.decoder.pred_net[4].weight.detach().numpy().astype(float)
    contribution = difference(model,(low,u1,u2,z0),(high,v1,v2,z1))
    unit = (np.maximum(v2,0)-np.maximum(u2,0))*W3[0]*SIGMA
    target = (z1[:,0]-z0[:,0])*SIGMA
    LOG['residual_sum_error_m'] = float(abs(contribution.sum(1)-target).max())
    LOG['unit_sum_error_m'] = float(abs(unit.sum(1)-target).max())
    assert max(LOG['residual_sum_error_m'],LOG['unit_sum_error_m'])<.001
    coarse = integrated(model,x,m,512,base)
    fine = integrated(model,x,m,2048,base)
    LOG['quadrature'] = [512,2048]
    LOG['ig_max_channel_change_m'] = float(abs(coarse.sum(1)-fine.sum(1)).max())
    LOG['ig_max_sum_error_m'] = float(abs(fine.sum((1,2))-target).max())
    assert LOG['ig_max_sum_error_m']<.025 and LOG['ig_max_channel_change_m']<.04
    summary,lag,hidden = [],[],[]
    for i,seed in enumerate(SEEDS):
        values = fine[i].sum(0)
        summary.append(dict(seed=seed,t_s=5.95,base_z=z0[i,0],measured_z=z1[i,0],
             base_dx_m=SIGMA*z0[i,0]+MU[0],measured_dx_m=SIGMA*z1[i,0]+MU[0],
             delta_dx_m=target[i],ig_y_m=values[0],ig_vy_m=values[1],ig_ay_m=values[2],
             ig_sum_error_m=values.sum()-target[i],pool_m=contribution[i,0],
             social1_att_m=contribution[i,1],social1_ff_m=contribution[i,2],
             social2_att_m=contribution[i,3],social2_ff_m=contribution[i,4],
             social3_att_m=contribution[i,5],social3_ff_m=contribution[i,6],
             residual_sum_error_m=contribution[i].sum()-target[i],
             layer1_relu_switches=int(((u1[i]>0)!=(v1[i]>0)).sum()),
             layer2_relu_switches=int(((u2[i]>0)!=(v2[i]>0)).sum()),
             last_positive_m=np.maximum(unit[i],0).sum(),last_negative_m=np.minimum(unit[i],0).sum(),
             most_negative_idx=unit[i].argmin(),most_negative_m=unit[i].min()))
        for j in range(15):
            lag.append(dict(seed=seed,t_s=5.95,lag_s=(j-14)/5,y_m=x[i,0,j,1],vy_mps=x[i,0,j,3],
                             ay_mps2=x[i,0,j,5],ig_y_m=fine[i,j,0],ig_vy_m=fine[i,j,1],
                             ig_ay_m=fine[i,j,2],ig_total_m=fine[i,j].sum()))
        for j in range(256):
            hidden.append(dict(seed=seed,t_s=5.95,unit=j,base_relu=max(0,u2[i,j]),actual_relu=max(0,v2[i,j]),
                              weight_x_02=W3[0,j],contribution_x_02_m=unit[i,j],
                              contribution_x_04_m=(max(0,v2[i,j])-max(0,u2[i,j]))*W3[2,j]*SIGMA))
    save('attribution.csv',summary)
    save('lags.csv',lag)
    save('hidden.csv',hidden)


def main():
    if not __debug__ or sys.argv[1:] not in ([],['--check']):
        raise ValueError('python -B mechanism.py [--check]')
    verify(LIVE/'stream.py','1d6490610a47a8ad9fb30bcb7abf009704a57e5049be4c9c54c25833933ab10a')
    verify(LIVE/'mgs_model.py','0aa842df8e9dce5303e38f6e109d73fd368f5884516d5e02158b29f50728305e')
    model = st.load().requires_grad_(False)
    LOG['checkpoint_sha256'] = st.HASH
    LOG['stats_sha256'] = st.sha(st.STATS)
    x,m,keys,saved = snapshots()
    sweep(model,x,m,keys,saved)
    intervals(model,x,m,keys)
    print('sweep complete',flush=True)
    explain(model,x,m,keys)
    save('checks.json',LOG)
    print(LOG, flush=True)


if __name__=='__main__':
    main()
