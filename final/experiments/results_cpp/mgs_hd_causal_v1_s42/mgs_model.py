"""Isolated evaluator for the full (non-smoke) hd_causal_v1_s42 predictor, CPU."""
import os, sys, io, json, yaml, time, pickle, hashlib, collections, zipfile
from pathlib import Path
import numpy as np
import torch
HERE=Path(__file__).resolve().parent
SRC=HERE.parents[3]/'MGS-Traj-HighD'
RUN=SRC/'runs/hd_causal_v1_s42'
LOG=RUN/'logs/pred'
PRE=HERE.parent/'p2_matrix_1216'
CHECKPOINT=LOG/'best_state.pt'
STATS=RUN/'cache/pred/norm_stats.json'
HASH='0e985307f7bcb2bca7fc48a338af2ef3b1c9ba5474b58d885860b7ad3d397dd4'
torch.set_num_threads(int(os.getenv('MGS_CPU','3')))
torch.set_num_interop_threads(1)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def digest(obj):return hashlib.sha256(json.dumps(obj,sort_keys=True,allow_nan=False).encode()).hexdigest()
def read(p):return json.loads(p.read_text('utf-8-sig'))
def save(p,d):p.write_text(json.dumps(d,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
def stats():return read(STATS)
def validate():
    if not __debug__:raise RuntimeError('Use asserts')
    b=read(LOG/'best.json')
    cfg=yaml.safe_load((LOG/'config_resolved.yaml').read_text(encoding='utf-8'))
    assert b['stage']=='pred' and not b['smoke'] and b['epoch']==147
    assert sha(CHECKPOINT)==HASH==b['sha256'] and digest(cfg)==b['config_sha256']
    assert sha(RUN/'logs/rebuild/best_state.pt')==b['pretrained_sha256']==read(RUN/'logs/rebuild/best.json')['sha256']
    assert sha(STATS)==b['norm_sha256'] and sha(RUN/'cache/cache_manifest.json')==b['cache_sha256']
    assert stats()['feature_version']==b['feature_version']=='hd_center_fd_v1'
    assert sha(RUN/'evidence/split.json')==b['split_sha256']==stats()['split_sha256']
    assert [cfg['common'][k] for k in ('D','Th','Tf','N','smoke')]==[6,15,25,11,False]
    assert not cfg['pred']['multi_modal'] and stats()['feature_order']==['x','y','vx','vy','ax','ay']
    rows=(RUN/'evidence/source_train.sha256').read_text('utf-8-sig').splitlines()
    for line in rows:
        v,k=line.split(maxsplit=1)
        assert sha(SRC/k)==v,k
    return cfg,b
sys.path.insert(0,str(SRC))
from deployment.highd_io import normalize,relative_xy,resample_50ms
from model.pred_model import PredNet
from model.highd_runtime import source_files
# Windows Torch 1.10 lacks weights_only. Parse only numeric CPU tensors in the pinned archive.
def tensor(buf,offset,shape,stride,*metadata):
    if offset!=0 or np.prod(shape)!=buf.size:raise ValueError('tensor shape')
    a=buf.reshape(shape)
    if shape and tuple(x//a.itemsize for x in a.strides)!=stride:raise ValueError('stride')
    return torch.from_numpy(a)
class Reader(pickle.Unpickler):
    def find_class(self,mod,name):
        return {('collections','OrderedDict'):collections.OrderedDict,
                ('torch._utils','_rebuild_tensor_v2'):tensor,('torch','FloatStorage'):'<f4',
                ('torch','LongStorage'):'<i8'}[mod,name]
    def persistent_load(self,pid):
        tag,kind,k,device,n=pid
        assert tag=='storage' and k.isdigit() and kind in ('<f4','<i8')
        buf=np.frombuffer(self.z.read(self.prefix+'data/'+k),dtype=kind).copy()
        assert buf.size==n and np.isfinite(buf).all()
        return buf
def load():
    cfg,b=validate()
    assert digest(source_files())==b['source_sha256']
    cfg['pred'].update(pretrained_model_path=None,test_model_path=None,device_str='cpu')
    net=PredNet(cfg)
    raw=CHECKPOINT.read_bytes()
    assert hashlib.sha256(raw).hexdigest()==HASH
    with zipfile.ZipFile(io.BytesIO(raw)) as z:
        name,=[x for x in z.namelist() if x.endswith('/data.pkl')]
        r=Reader(io.BytesIO(z.read(name)));r.z=z;r.prefix=name[:-8];w=r.load()
    assert all(w[k].shape==v.shape and w[k].dtype==v.dtype for k,v in net.state_dict().items())
    net.load_state_dict(w,strict=True)
    return net.eval()
@torch.no_grad()
def infer(net,x,mask,norm,compact=False,batch=32):
    z=normalize(x,mask,norm)
    out=[]
    for i in range(0,len(x),batch):
        v=torch.from_numpy(np.ascontiguousarray(z[i:i+batch]))
        m=torch.from_numpy(np.ascontiguousarray(mask[i:i+batch]))
        if compact:
            keep=~m.all(-1)
            ix=keep.nonzero(as_tuple=True)
            mm=m[ix][:,None]
            h=net.ts_net(v[ix][:,None],mm)
            h,_=net.agg_net(h,mm)
            pooled=h.new_zeros((*m.shape[:2],h.shape[-1]))
            pooled[ix]=h[:,0]
            y=net.decoder(net.social_net(pooled,~keep)[:,0])
        else:y=net(v,m)
        out.append(y.numpy())
    return np.concatenate(out,axis=0)
if __name__=='__main__':
    model=load()
    print(len(model.state_dict()),sum(p.numel() for p in model.parameters()))
    print(infer(model,np.zeros((1,11,15,6)),np.zeros((1,11,15),bool),stats())[0,0])
