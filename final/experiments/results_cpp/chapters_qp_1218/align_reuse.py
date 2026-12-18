"""Replay the 27 legacy predictor traces with the current lateral_only policy. No CarSim launch."""
from run_matrix import *
import csv
def replay():
    head,idx,cases=h.setup()
    batch=read(D/'index.json')
    subset=[(r,q) for r,q in zip(idx,batch) if q['source']=='equivalent']
    assert len(subset)==27
    items=[]
    for r,q in subset:
        assert r==q and r['reuse'] and r['arm']=='joint_k2'
        cfg=cases[q['case']]
        p=Path(q['path'])
        v=h.verify(r,cfg,head)
        assert v['modes'][2]==0 and v['intervention']=='lateral_only' and read(p/'verified.json')['intervention']=='history_3s'
        assert v['invalid_cv']==0 and v['p2_error_m']<1e-7 and v['p1_error_m']<1e-7
        items.append(dict(场景=q['scene'],编号=q['run_id'],实际种子=q['seed'],历史策略='history_3s',复核策略='lateral_only',
                  神经轨迹=v['network_packets'],未修正=v['modes'][0],横向触发=v['modes'][1],低速触发=v['modes'][2],
                  P1最大误差_m=v['p1_error_m'],P2最大误差_m=v['p2_error_m'],逐包复算一致=1,原始指纹=q['archive_sha256']))
        if len(items)%6==0:print('rechecked',len(items),flush=True)
    dest=D/'等效复用逐包核验.csv'
    if '--verify' in sys.argv:
        with dest.open(encoding='utf-8-sig',newline='') as f:assert list(csv.DictReader(f))==[{k:str(v) for k,v in item.items()} for item in items]
    else:
        with dest.open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,items[0]);w.writeheader();w.writerows(items)
    print(len(items),sum(q['神经轨迹'] for q in items),sum(q['横向触发'] for q in items),max(q['P2最大误差_m'] for q in items))
if __name__=='__main__':replay()
