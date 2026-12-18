"""Same observations, before/after longitudinal projection. Truth only used offline."""
from pathlib import Path
import sys, csv
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent/'mgs_hd_causal_v1_s42'))
import forecast_errors as f
import numpy as np
from collections import defaultdict
def collect():
    manifest=f.read(D/'manifest.json')
    series=defaultdict(list)
    for scene in f.SCENES:
        for run in range(1,4):
            folder=D/'runs'/scene/str(run)/'joint_k2'
            verified,st,code,post,ids,cfg=f.inputs(folder,scene,run,manifest)
            def data(fn):
                assert f.sha(folder/fn)==verified['files'][fn]
                return np.load(folder/fn,allow_pickle=False)
            pre=data('neural_xy.npy')
            a=data('accel.npy')
            for slot in range(1,6):
                i=slot-1
                k=np.where(code[:,i]==1)[0]
                if not len(k):continue
                active=st[:,slot,0]>0
                miss=np.r_[0,np.cumsum(~active)]
                assert np.all(miss[k+1]==miss[k-60])
                for tick in [4,20,25,60,61,100]:
                    t=k[k+tick<len(code)]
                    t=t[miss[t+1+tick]==miss[t]]
                    if not len(t):continue
                    actual=st[t+tick,slot,1]
                    j,r=divmod(tick,4)
                    def err(x):
                        z=x[t,i,j-1,0]
                        if r:z=z+(x[t,i,j,0]-z)*(r/4)
                        return z-actual
                    z=np.column_stack([err(pre),err(post),a[t,i,0]])
                    series[scene,tick].append(z)
                    series['所有周车',tick].append(z)
                    if scene in f.REGULAR:series['常规六场景',tick].append(z)
                    if slot==1 and scene=='BR-02':
                        for title,begin,end in [('BR前车_输入一致_3至5.50s',60,110),('BR前车_稳定低速_5.70至8s',114,160),('BR前车_8s',160,160)]:
                            series[title,tick].append(z[(t>=begin)&(t<=end)])
                    if slot==1 and scene=='CI-7':
                        series['CI7切入车_4.15至7.65s',tick].append(z[(t>=83)&(t<=153)])
    rows=[]
    for (group,tick),xs in sorted(series.items()):
        raw,applied,a=np.vstack(xs).T
        assert len(raw)
        row={'场景或起报时段':group,'预测时距_s':tick*.05,'可配对起报数':len(raw)}
        for name,e in [('原始',raw),('修正',applied)]:
            row.update({name+'纵向偏差_m':np.mean(e),name+'纵向MAE_m':np.mean(abs(e)),name+'纵向RMSE_m':np.sqrt(np.mean(e**2))})
        row.update({'绝对误差减小占比':np.mean(abs(applied)<abs(raw)),'首段加速度下限占比':np.mean(a<=-5+1e-7),'首段加速度上限占比':np.mean(a>=3-1e-7)})
        rows.append(row)
        if tick in [4,25,60] and group not in f.SCENES:
            print(group,tick/20,len(raw),*(round(value,3) for value in list(row.values())[3:]))
    return rows
if __name__=='__main__':
    rows=collect()
    if '--check' not in sys.argv:
        with (D/'同输入纵向误差.csv').open('w',encoding='utf-8-sig',newline='') as out:
            w=csv.DictWriter(out,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
