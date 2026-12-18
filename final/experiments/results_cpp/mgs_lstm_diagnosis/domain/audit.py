"""CI-7 offline audit. Run with python -B audit.py. No training or simulator calls."""
import csv
import hashlib
import json
import os
from pathlib import Path
import re
import sys

sys.dont_write_bytecode = True
for var in ('MGS_CPU', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ[var] = '1'
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[4]
LIVE = OUT.parents[1] / 'mgs_hd_causal_v1_s42'
RUN = ROOT / 'MGS-Traj-HighD/runs/hd_causal_v1_s42'
N = 125566
EPS = 1e-5   # Physical thresholds include ties after FP32 inverse scaling.
SOURCES = {}


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def fingerprint(path, expected=None):
    sha = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(2**20), b''):
            sha.update(chunk)
    value = sha.hexdigest()
    if expected and value != expected:
        raise ValueError(f'Unexpected input SHA256 for {path}')
    SOURCES[path.relative_to(ROOT).as_posix()] = value
    return value


def write_csv(name, rows):
    with (OUT / name).open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def mapped_train(path, steps):
    # Pinned files only. Read contiguous numeric storage, never deserialize a pickle.
    shape = (N, 11, steps)
    n = N * 11 * steps
    with path.open('rb') as f:
        head = f.read(512)
        offset = head.index((6*n).to_bytes(8, 'little')) + 8
        assert b'FloatStorage' in head[:offset] and head.count((6*n).to_bytes(8, 'little')) == 1
        f.seek(offset + 24*n)
        tail = f.read(512)
        end = tail.index(n.to_bytes(8, 'little')) + 8
        assert b'BoolStorage' in tail[:end] and tail.count(n.to_bytes(8, 'little')) == 1
    x = np.memmap(path, '<f4', 'r', offset=offset, shape=shape+(6,))
    m = np.memmap(path, '?', 'r', offset=offset+24*n+end, shape=shape)
    return x, m


def training(stats):
    root = RUN / 'cache'
    fp = fingerprint(root/'cache_manifest.json',
                     '62a39ac97d9d4c5691ddf03d126ee7fb577c51c65ad8395e7a3e8ddf724102b4')
    manifest = read(root/'cache_manifest.json')
    assert manifest['counts']['train'] == N
    for stage in ('rebuild', 'pred'):
        info = read(RUN/'logs'/stage/'inputs.json')
        assert info['cache_sha256'] == fp and info['training_samples'] == N
        for key in ('norm_sha256', 'split_sha256', 'feature_version'):
            assert info[key] == manifest[key]
        for file in ('train_loader.pkl', 'train_meta.pkl'):
            rel = f'{stage}/{file}'
            fingerprint(root/rel, manifest['files'][rel])
    assert manifest['files']['pred/train_meta.pkl'] == manifest['files']['rebuild/train_meta.pkl']
    x, m = mapped_train(root/'rebuild/train_loader.pkl', 15)
    u, w = mapped_train(root/'pred/train_loader.pkl', 40)
    mu, sd = (np.asarray([stats[f'{k}_{part}'] for k in ('pos','vel','acc')],
                         np.float32).ravel() for part in ('mean','std'))
    valid_points = 0
    all_agents = []
    for j in range(0, N, 1024):
        sl = slice(j, j+1024)
        assert np.array_equal(x[sl], u[sl, :, :15]) and np.array_equal(m[sl], w[sl, :, :15])
        assert not m[sl,0].any() and not x[sl][m[sl]].any()
        raw = x[sl]*sd + mu
        raw[m[sl]] = 0.
        valid_points += int((~m[sl]).sum())
        peaks = np.abs(raw[:,:,:,[3,5]]).max(axis=2)
        all_agents.append(peaks[(~m[sl]).any(axis=2)])
    assert valid_points == stats['valid_points']
    target = x[:,0]*sd+mu
    assert np.abs(target[:,-1,:2]).max() == 0
    vy, ax, ay = np.abs(target[:,:,3:]).max(axis=1).T
    dynamic = (vy >= .5) | (ax >= 1.5) | (ay >= .5)
    counts = [int(z.sum()) for z in (vy>=.5, ax>=1.5, ay>=.5, dynamic)]
    assert counts == [info['sampling'][k] for k in
                      ('abs_vy_ge_0p5','abs_ax_ge_1p5','abs_ay_ge_0p5','high_dynamic')]
    thresholds = [(0.,1.3),(0.,1.5),(0.,1.6),(1.5,0.),(1.8,0.),(1.8,1.5),(1.8,1.6)]
    rows = []
    for cohort, (v,a) in [('target', (vy,ay)), ('including_neighbors', np.concatenate(all_agents).T)]:
        for v0, a0 in thresholds:
            n = int(np.count_nonzero((v>=v0-EPS) & (a>=a0-EPS)))
            rows.append(dict(cohort=cohort,windows=len(v),min_peak_abs_vy_mps=v0,
                             min_peak_abs_ay_mps2=a0,count=n,share=n/len(v)))
    write_csv('coverage.csv', rows)
    q = [95,99,99.9,99.99,100]
    return (vy, ay, np.abs(target[:,-1,3])), dict(
        windows=N,valid_history_points=valid_points,history_and_masks_equal=True,
        train_metadata_files_identical=True, dynamic_windows=counts[-1],
        percentiles=q,peak_abs_vy_mps=np.percentile(vy,q).tolist(),
        peak_abs_ay_mps2=np.percentile(ay,q).tolist())


def collect(runtime, stats, train):
    vy, ay, lastvy = train
    fingerprint(LIVE/'loop_runs.csv')
    with (LIVE/'loop_runs.csv').open(encoding='utf-8-sig') as f:
        events = [r for r in csv.DictReader(f) if r['scene']=='CI-7' and r['source']=='MGS']
    assert len(events)==3 and min(float(e['first_collision_s']) for e in events)>6.1
    inputs, masks, origins, observations, truth, delta, detail, checks = ([] for _ in range(8))
    for e in events:
        path = LIVE/'runs/CI-7'/e['run']/'joint_k2'
        seed = int(e['seed'])
        assert float(e['cutin_t']) == 4.15
        trace, = (path/'traj').glob('*.csv')
        echo, = (path/'carsim_tmp').glob('*/out/LastRun_echo.par')
        for p in (trace,echo,path/'raw5s.npz'):
            fingerprint(p)
        text = echo.read_text('latin1')
        d = float(re.search(r'LX_CG_TL\s+([\d.]+)',text)[1])/1000
        assert abs(d-1.075292621)<1e-8 and 'EXPORT YO' in text and 'EXPORT VY' in text
        with np.load(path/'raw5s.npz',allow_pickle=False) as packet:
            s, ids, xy, ts, code = (packet[key] for key in ('state','ids','xy','times','code'))
        assert np.allclose(ts, np.arange(301)*.05) and (code[60:,0]==1).all()
        assert (code[:60,0]==2).all() and not code[:,1:].any()
        assert (ids[60:,0] == [1,0]+[-1]*9).all()
        logs = np.genfromtxt(trace,delimiter=',',names=True)[::2]
        assert np.allclose(logs['t'],ts)
        yaw = logs['ego_yaw']
        q = np.stack((np.cos(yaw),np.sin(yaw)),axis=1)
        perp = np.stack((-np.sin(yaw),np.cos(yaw)),axis=1)
        assert np.abs(q*logs['ego_vx'][:,None]+perp*logs['ego_vy'][:,None]-s[:,0,3:5]).max()<1e-4
        # Check that the measured velocities describe the same point as the positions.
        err = np.diff(s[:,:2,1:3],axis=0)/.05 - .5*(s[1:,:2,3:5]+s[:-1,:2,3:5])
        residual = err[83:150,0,1]
        corrected = residual - d*np.diff(q[:,1])[83:150]/.05
        rel = np.stack([runtime.regions(b) for b in s])
        max_feature = 0.
        for k in range(60,len(s)):
            x,m,o,slot = runtime.make_input(s[k-60:k+1],rel[k-60:k+1],[1])
            assert np.array_equal(slot[0],ids[k,0]) and np.array_equal(o[0],s[k,1,1:3])
            assert not m[0,:2].any() and m[0,2:].all() and not x[m].any()
            h = np.arange(k-60,k+1,4)
            for slot_id, actor in enumerate((1,0)):
                a = s[h,actor,1:5]
                b = np.hstack((a[1:,:2]-s[k,1,1:3],a[1:,2:],np.diff(a[:,2:],axis=0)*5.))
                b[:,1::2] *= -1
                diff = np.abs(x[0,slot_id]-b.astype(np.float32)).max()
                max_feature = max(max_feature,float(diff))
            if not 83<=k<=120:
                continue
            inputs.append(x[0])
            masks.append(m[0])
            origins.append(o[0])
            observations.append(xy[k,0])
            truth.append(s[k+4,1,1:3])
            dv = d*perp[h]*logs['ego_r'][h,None]
            change = np.hstack((-d*q[h[1:]],dv[1:],np.diff(dv,axis=0)*5.))
            change[:,1::2] *= -1
            delta.append(change)
            y = x[0,0]
            v, a0 = np.abs(y[:,[3,5]]).max(0)
            z = runtime.normalize(x,m,stats)[0,0]
            detail.append(dict(seed=seed,k=k,t_s=k/20,first_collision_s=float(e['first_collision_s']),
                               pooled=k<=118,peak_abs_vy_mps=v,peak_abs_ay_mps2=a0,
                               peak_abs_z_vy=np.abs(z[:,3]).max(),peak_abs_z_ay=np.abs(z[:,5]).max(),
                               train_ge_both=int(((vy>=v-EPS)&(ay>=a0-EPS)).sum()),
                               train_ge_last_vy_and_peak_ay=int(((lastvy>=abs(y[-1,3])-EPS)&(ay>=a0-EPS)).sum()),
                               truth_dx_m=s[k+4,1,1]-o[0,0],online_dx_m=xy[k,0,0,0]-o[0,0],
                               online_err_x_m=xy[k,0,0,0]-s[k+4,1,1],online_err_y_m=xy[k,0,0,1]-s[k+4,1,2]))
        assert max_feature < 2e-6
        checks.append(dict(seed=seed,network_windows=len(s)-60,slot_ids=[1,0],d_m=d,
                           max_input_diff=max_feature,
                           target_velocity_max_discrepancy_mps=np.abs(err[:,1]).max(0).tolist(),
                           ego_vy_rms_mps=float(np.mean(residual**2)**.5),
                           ego_vy_corrected_rms_mps=float(np.mean(corrected**2)**.5)))
    write_csv('ci7_windows.csv',detail)
    return (tuple(np.stack(b) for b in (inputs,masks,origins,observations,truth,delta)),
            detail,checks)


def replay(runtime, stats, data, detail):
    x,m,o,saved,truth,delta = data
    model = runtime.load()

    def predict(a,b,compact):
        z = runtime.infer(model,a,b,stats,compact=compact,batch=12)
        return runtime.relative_xy(z,stats) * [1.,-1.] + o[:,None,:]

    full = predict(x,m,False)
    full_diff = float(np.abs(full-saved).max())
    assert full_diff < .001
    pooled = np.asarray([d['pooled'] for d in detail])
    assert pooled.sum()==108
    rows = []
    for mode in ('baseline','ego_position_cg','ego_position_cg_preserve_x0','ego_velocity_origin',
                 'mask_ego','zero_ego_acc','zero_target_ay','zero_target_vy','flat_target_lateral'):
        a, b = x.copy(), m.copy()
        if mode.startswith('ego_position'):
            a[:,1,:,:2] += delta[:,:,:2]
            if mode.endswith('preserve_x0'):
                a[:,1,:,0] += 1.075292621
        elif mode=='ego_velocity_origin':
            a[:,1,:,2:] += delta[:,:,2:]
        elif mode=='mask_ego':
            b[:,1] = True
        elif mode=='zero_ego_acc':
            a[:,1,:,4:] = 0
        elif mode=='zero_target_ay':
            a[:,0,:,5] = 0
        elif mode=='zero_target_vy':
            a[:,0,:,3] = 0
        elif mode=='flat_target_lateral':
            a[:,0,:,1::2] = 0
        pred = predict(a,b,True)
        assert np.isfinite(pred).all()
        if mode=='baseline':
            base = pred
            compact_diff = float(np.abs(base-saved).max())
            assert compact_diff < .001
        for group in ('all',6401,6402,6403):
            select = pooled & np.asarray([group=='all' or d['seed']==group for d in detail])
            first = pred[select,0]
            dx,dy = np.mean((first-truth[select])**2,axis=0)**.5
            change = np.abs(first[:,0]-base[select,0,0])
            rows.append(dict(mode=mode,seed=group,n=int(select.sum()),rmse_x_m=dx,rmse_y_m=dy,
                             avg_abs_change_x_m=change.mean(),max_abs_change_x_m=change.max(),
                             reverse_count=int((first[:,0]<o[select,0]).sum())))
    write_csv('sensitivity.csv',rows)
    return dict(windows_replayed=len(x), pooled=int(pooled.sum()), full_vs_online_max_m=full_diff,
                compact_vs_online_max_m=compact_diff)


def main():
    if not __debug__:
        raise RuntimeError('Assertions are required')
    fingerprint(LIVE/'stream.py','1d6490610a47a8ad9fb30bcb7abf009704a57e5049be4c9c54c25833933ab10a')
    fingerprint(LIVE/'mgs_model.py','0aa842df8e9dce5303e38f6e109d73fd368f5884516d5e02158b29f50728305e')
    sys.path.insert(0,str(LIVE))
    import stream as runtime
    _,best = runtime.validate()
    stats = runtime.stats()
    train,coverage = training(stats)
    data,detail,checks = collect(runtime,stats,train)
    results = replay(runtime,stats,data,detail)
    audit = dict(train=coverage,ci7=checks,replay=results,source_hashes=SOURCES,
                 network=best['sha256'],norm=best['norm_sha256'],numpy=np.__version__,
                 torch=runtime.torch.__version__,python=sys.version)
    (OUT/'audit.json').write_text(json.dumps(audit,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(coverage,checks,results,sep='\n')


if __name__=='__main__':
    main()
