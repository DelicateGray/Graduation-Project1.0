"""Reproduce locked validation split only. No access to held-out test labels."""
from mgs_model import *
import csv
O=HERE/'offline'
def err(x,y):return float(np.max(np.abs(x.astype(float)-y)))
def main():
    net=load();cfg,b=validate()
    cache=RUN/'cache'; val=LOG/'val/windows.npz'
    files=read(cache/'cache_manifest.json')['files']
    assert all(sha(cache/k)==files[k] for k in ('sample_index.csv','pred/val_history.npy','pred/norm_stats.json'))
    x=np.load(cache/'pred/val_history.npy',allow_pickle=False)
    with np.load(val,allow_pickle=False) as w:
        m=w['mask'][:,:,:15].copy()
        z0,p0,p20,c,truth,k=[w[n] for n in ('pred_z','pred_world','p2_world','center','truth_world','keys')]
        from deployment.highd_io import parameters
        mu,sd=parameters(stats())
        assert np.array_equal(((x[:,0]-mu)/sd)*sd+mu,w['history'])
        assert np.array_equal(w['native_ms'],np.arange(1,26)*200)
    with (cache/'sample_index.csv').open(encoding='utf-8-sig',newline='') as f:
        rows=[a for a in csv.DictReader(f) if a['split']=='val']
    assert len(rows)==len(x)==9165 and (~m).sum()==574166
    assert np.array_equal(k,np.array([[int(a[f]) for f in ('recordID','trackID','f')] for a in rows]))
    assert err(c,np.array([[float(a[f]) for f in ('center_x','center_y')] for a in rows]))<1e-6
    assert np.array_equal((~m.all(-1)).sum(-1),np.array([1+len(a['neighbor_ids'].split()) for a in rows]))
    assert not np.any(x[m]) and not np.any(m[:,0])
    norm=stats()
    res=dict(inputs=b,validation_archive=sha(val),val_history=files['pred/val_history.npy'],source=sha(HERE/'mgs_model.py'),
             script=sha(Path(__file__)),count=len(x),torch=torch.__version__,features=x.shape[1:],passes={})
    for compact in (False,True):
        t=time.perf_counter()
        z=infer(net,x,m,norm,compact)
        pos=relative_xy(z,norm)
        p=pos+c[:,None,:]
        p2=resample_50ms(pos,200)[:,:61]+c[:,None,:]
        d=dict(seconds=time.perf_counter()-t,z_max=err(z,z0),world_max_m=err(p,p0),p2_max_m=err(p2,p20),
               rmse3_m=float(np.sqrt(np.mean((p[:,:15]-truth[:,:15])**2))),
               rmse5_m=float(np.sqrt(np.mean((p-truth)**2))))
        if not compact:dense=p
        else:d['dense_max_m']=err(p,dense)
        print('compact',compact,d,flush=True)
        assert d['z_max']<1e-4 and max(d['world_max_m'],d['p2_max_m'],d.get('dense_max_m',0))<1e-3
        assert abs(d['rmse3_m']-b['val_metric'])<1e-5
        res['passes']['compact' if compact else 'dense']=d
    for n in [1,2,5,77]:
        for compact in (False,True):
            y=relative_xy(infer(net,x[-n:],m[-n:],norm,compact,batch=n),norm)+c[-n:,None]
            assert err(y,p0[-n:])<.001
    res.update(verified=True,tail_checks=[1,2,5,77],date=time.strftime('%F %T') if os.name!='nt' else time.strftime('%Y-%m-%d %H:%M:%S'))
    save(O/'alignment.json',res)
if __name__=='__main__':main()
