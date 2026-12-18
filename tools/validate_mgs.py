"""Replay the private validation-only evidence without touching training or held-out data."""
import argparse
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import uuid
import zipfile

if not __debug__:
    raise RuntimeError('Run without -O. Validation requires assertions.')
sys.dont_write_bytecode = True
for name in ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ[name] = '1'
os.environ.setdefault('MGS_CPU', '3')
ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT/'MGS-Traj-HighD'
RUN = SRC/'runs/hd_causal_v1_s42'
API = ROOT/'final/experiments/results_cpp/mgs_hd_causal_v1_s42'
ZIP = ROOT/'evidence/highd_validation.zip'
ZIP_HASH = 'bcaebe21ef41679f851f6f87c820c86121ab7e08bed7f35e28b93b2c7b691cfa'
PRED_HASH = '0e985307f7bcb2bca7fc48a338af2ef3b1c9ba5474b58d885860b7ad3d397dd4'
PRE_HASH = 'c565041e770805beec9f7b4bb1a05c5e5e6dde12ac43305adeecff0fa0ac71b8'
sys.path[:0] = [str(SRC),str(API)]
import numpy as np
from deployment.highd_io import normalize, parameters, relative_xy, resample_50ms
from metric.highd import history_groups, _summaries


def read(p):
    return json.loads(p.read_text(encoding='utf-8-sig'))


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def check(a,b,limit,field):
    assert a.shape == b.shape, field
    err = float(np.max(np.abs(a-b)))
    assert err <= limit, (field, err, limit)
    return err


def equal(a,b,field=''):
    if isinstance(b,dict):
        assert a.keys()==b.keys(),field
        for k in b:
            equal(a[k],b[k],field+'/'+k)
    elif isinstance(b,(float,int)):
        assert abs(a-b)<1e-9, (field,a,b)
    else:
        assert a==b,field


def inputs():
    if not ZIP.is_file():
        raise FileNotFoundError('Private validation attachment required: '+str(ZIP))
    manifest = read(RUN/'cache/cache_manifest.json')
    align = read(API/'offline/alignment.json')
    assert sha((RUN/'cache/pred/norm_stats.json').read_bytes())==manifest['norm_sha256']
    assert sha((RUN/'evidence/split.json').read_bytes())==manifest['split_sha256']
    assert manifest['counts']['val']==9165
    expected = {
        'cache/pred/val_history.npy':manifest['files']['pred/val_history.npy'],
        'cache/pred/val_future.npy':manifest['files']['pred/val_future.npy'],
        'cache/validation_index.csv':'8d0effadff521a8883cc44dd1506b767dc8860f22c06d1dc4f8e6e345b4dc5fb',
        'logs/pred/val/windows.npz':align['validation_archive'],
        'logs/rebuild/val/reconstruction.npz':'51e8e82665c2bf9b5796b921a7868728eeba780c670cd311def30af5235fe8cf',
    }
    with ZIP.open('rb') as f:
        assert sha(f.read())==ZIP_HASH,'Unexpected validation archive'
        f.seek(0)
        with zipfile.ZipFile(f) as z:
            assert len(z.namelist())==len(expected) and set(z.namelist())==set(expected)
            values=[]
            for name,digest in expected.items():
                raw=z.read(name)
                assert sha(raw)==digest,name
                if name.endswith('.csv'):
                    values.append(list(csv.DictReader(io.StringIO(raw.decode('utf-8-sig')))))
                elif name.endswith('.npz'):
                    with np.load(io.BytesIO(raw),allow_pickle=False) as pack:
                        values.append({k:pack[k] for k in pack.files})
                else:
                    values.append(np.load(io.BytesIO(raw),allow_pickle=False))
    return values


def validate_history(x,future,rows,w,r,norm):
    n=len(rows)
    assert n==len(x)==9165 and x.shape==(n,11,15,6) and future.shape==(n,125,2)
    assert np.isfinite(future).all() and all(row['split']=='val' for row in rows)
    keys=np.array([[int(row[k]) for k in ('recordID','trackID','f')] for row in rows])
    assert len(np.unique(keys,axis=0))==n
    assert set(keys[:,0])==set(read(RUN/'evidence/split.json')['val'])
    assert all(np.array_equal(keys,item['keys']) for item in (w,r))
    origins=np.array([[float(row[k]) for k in ('center_x','center_y')] for row in rows])
    check(w['center'],origins,1e-7,'origins')
    assert all(int(row['f'])-int(row['frame_first'])==75 for row in rows)
    assert np.array_equal(w['native_ms'],np.arange(200,5001,200))
    assert np.array_equal(w['grid_ms'],np.arange(50,5001,50))
    mask=w['mask'][:,:,:15]
    assert mask.dtype==bool and np.array_equal(mask,r['missing'])
    assert not mask[:,0].any() and int((~mask).sum())==574166 and not x[mask].any()
    assert np.array_equal((~mask.all(-1)).sum(-1),[1+len(row['neighbor_ids'].split()) for row in rows])
    mean,sd=parameters(norm)
    history=normalize(x,mask,norm)[:,0]*sd+mean
    check(history,w['history'],1e-6,'target history')
    return mask,keys,history


def measure(w,future,history,mask,keys,norm):
    # Current observation is the common anchor. Compute CV and both truth grids independently.
    center=w['center'][:,None,:]
    truth=future[:,4::5].astype(np.float64)
    truth50=resample_50ms(future,40)
    check(truth+center,w['truth_world'],1e-8,'native truth')
    check(truth50+center,w['truth_50ms_world'],1e-8,'50 ms truth')
    velocity=history[:,-1,2:4].astype(np.float64)
    cv=velocity[:,None]*(np.arange(1,26)/5.)[:,None]
    check(cv+center,w['cv_world'],1e-8,'CV')
    local=relative_xy(w['pred_z'],norm)
    check(local+center,w['pred_world'],1e-8,'decoded positions')
    check(resample_50ms(local,200)[:,:61]+center,w['p2_world'],1e-8,'61 point planner grid')
    groups=history_groups(history,mask,keys)
    ref=read(RUN/'logs/pred/val/summary.json')
    assert ref==read(RUN/'logs/pred/completed.json')['val']['metrics']
    assert ref['count']==len(keys) and set(groups)==set(ref['groups'])
    report={'count':len(keys),'groups':{g:{'count':int(val.sum())} for g,val in groups.items()}}
    for kind,p in [('model',local),('cv',cv)]:
        total,sub,first,reverse=_summaries(p,truth,resample_50ms(p,200),truth50,velocity,groups)
        equal(total,ref[kind],kind)
        for group in groups:
            report['groups'][group][kind]=sub.get(group)
        # Confirm the six native horizons without using cumulative-sum helpers.
        for horizon,row in total['native_5hz'].items():
            d=(p-truth)[:,:round(float(horizon)*5)]
            length=np.linalg.norm(d,axis=-1)
            equal(dict(rmse=np.sqrt((d*d).mean()),rmse_x=np.sqrt((d[:,:,0]**2).mean()),
                       rmse_y=np.sqrt((d[:,:,1]**2).mean()),ade=length.mean(),fde=length[:,-1].mean()),row)
        check(first,w['first_error' if kind=='model' else 'cv_first_error'],1e-8,kind+' first')
        if kind=='model':
            assert np.array_equal(reverse,w['reverse'])
        report[kind]=total
    equal(report['groups'],ref['groups'],'groups')
    return report


def reconstruct(x,w,r,mask,norm):
    # The archived reconstruction metrics are mean absolute Z errors, not metres.
    sd=parameters(norm)[1][:2].astype(float)
    ref=read(RUN/'logs/rebuild/completed.json')['val']
    eligible=np.argwhere(~mask.any(-1))
    result={}
    for name,horizon in [('RTR',7),('STR',9)]:
        index=r[name+'_sample_slot']
        times=r[name+'_times']
        assert np.array_equal(index,eligible) and times.shape==(len(eligible),horizon)
        assert (np.diff(times,axis=1)>0).all() and times.min()>=0 and times.max()<15
        if name=='STR':
            assert (times==np.arange(6,15)).all()
        j,slot=index.T
        obs=x[j[:,None],slot[:,None],times,:2]+w['center'][j,None,:]
        actual=r[name+'_truth']
        check(actual,obs,1e-4,'reconstruction labels '+name)
        result[name]=float(np.mean(np.abs((r[name+'_world']-actual)/sd)))
        assert ref['counts'][name]==len(index)*horizon
    result['Total']=sum(result.values())
    equal(result,ref['loss'],'rebuild')
    return result


def prediction(api,net,x,mask,norm,w,compact):
    z=api.infer(net,x,mask,norm,compact=compact,batch=32)
    pred=relative_xy(z,norm)
    origin=w['center'][:,None]
    world=pred+origin
    err=world-w['truth_world']
    result=dict(z_max=check(z,w['pred_z'],1e-4,'z'),
        world_max_m=check(world,w['pred_world'],1e-3,'world'),
        p2_max_m=check(resample_50ms(pred,200)[:,:61]+origin,w['p2_world'],1e-3,'P2'),
        rmse3_m=float(np.sqrt(np.mean(err[:,:15]**2))),rmse5_m=float(np.sqrt(np.mean(err**2))),
        ade5_m=float(np.linalg.norm(err,axis=-1).mean()),fde5_m=float(np.linalg.norm(err[:,-1],axis=-1).mean()))
    assert abs(result['rmse3_m']-read(RUN/'logs/pred/best.json')['val_metric'])<1e-5
    print('CPU', 'compact' if compact else 'dense', result,flush=True)
    return result


def rebuild_cpu(api,x,mask,norm,w,r,keys):
    from model.rebuild_model import RebuildNet
    torch=api.torch
    cfg,_=api.validate()
    model=RebuildNet(cfg).eval()
    # Use the same restricted numeric-tensor reader as the deployed model, only after pinning the exact bytes.
    raw=(RUN/'logs/rebuild/best_state.pt').read_bytes()
    assert sha(raw)==PRE_HASH
    with zipfile.ZipFile(io.BytesIO(raw)) as ck:
        name,=[k for k in ck.namelist() if k.endswith('/data.pkl')]
        reader=api.Reader(io.BytesIO(ck.read(name)))
        reader.z=ck
        reader.prefix=name[:-8]
        state=reader.load()
    model.load_state_dict(state,strict=True)
    max_err={'RTR':0.,'STR':0.}
    offsets={'RTR':0,'STR':0}
    sd=parameters(norm)[1][:2].astype(float)
    mu=parameters(norm)[0][:2].astype(float)
    with torch.no_grad():
        for j in range(0,len(x),32):
            k=slice(j,j+32)
            a=torch.from_numpy(normalize(x[k],mask[k],norm))
            m=torch.from_numpy(mask[k])
            result=model(a,m,a[...,:2],sample_keys=keys[k].tolist())
            for task,(z,_,pairs,ts) in result.items():
                idx=pairs.numpy().copy()
                idx[:,0]+=j
                s=slice(offsets[task],offsets[task]+len(idx))
                offsets[task]=s.stop
                assert np.array_equal(idx,r[task+'_sample_slot'][s])
                assert np.array_equal(ts.numpy(),r[task+'_times'][s]),'Validation mask generator changed'
                y=z.numpy().astype(float)*sd+mu+w['center'][idx[:,0],None]
                e=check(y,r[task+'_world'][s],1e-3,task+' CPU')
                max_err[task]=max(max_err[task],e)
    assert all(t==len(r[name+'_world']) for name,t in offsets.items())
    print('CPU reconstruction',max_err,flush=True)
    return max_err


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--archive-only',action='store_true',help='Score validation outputs, no torch/weights')
    mode.add_argument('--full',action='store_true',help='Also replay dense prediction and both reconstruction tasks')
    args=p.parse_args()
    x,future,rows,w,r=inputs()
    norm=read(RUN/'cache/pred/norm_stats.json')
    mask,keys,history=validate_history(x,future,rows,w,r,norm)
    report=dict(archive_sha256=ZIP_HASH,partition='val',numpy=np.__version__,
                prediction=measure(w,future,history,mask,keys,norm),
                rebuild=reconstruct(x,w,r,mask,norm))
    print('Verified validation windows',len(x),'rebuild',report['rebuild'],flush=True)
    if not args.archive_only:
        import mgs_model as api
        assert api.SRC==SRC and api.HASH==PRED_HASH
        net=api.load()
        report.update(torch=str(api.torch.__version__),weight_sha256=PRED_HASH,threads=api.torch.get_num_threads())
        report['compact']=prediction(api,net,x,mask,norm,w,True)
        if args.full:
            report['dense']=prediction(api,net,x,mask,norm,w,False)
            report['rebuild_cpu_max_axis_m']=rebuild_cpu(api,x,mask,norm,w,r,keys)
    folder=ROOT/'work/highd_validation'/uuid.uuid4().hex[:12]
    if ROOT not in folder.resolve().parents:
        raise ValueError('Unexpected output location')
    folder.mkdir(parents=True,exist_ok=False)
    dest=folder/'validation.json'
    with dest.open('x',encoding='utf-8') as output:
        json.dump(report,output,indent=2,allow_nan=False)
    print('Verified',dest,flush=True)


if __name__=='__main__':
    main()
