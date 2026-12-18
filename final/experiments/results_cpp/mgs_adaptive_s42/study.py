"""Replay the causal policies on identical adaptive-loop inputs. Truth used only for scoring."""
import os
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):os.environ[k]='1'
from pathlib import Path
import sys, json, csv, numpy as np
from collections import defaultdict
from policy import CONFIG, apply, test_packet
from projection import project, dt, T
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
import forecast_errors as f
def replay(a,entry=1.,stay=.5,steady=True):
    family=np.where(a[:,8],1,np.where((a[:,9]>0)&steady,2,0))
    m=np.zeros(len(a),int)
    for k,t in enumerate(family):
        if t and a[k,0]>=(stay if k and m[k-1]==t else entry):m[k]=t
    return m
def run():
    assert f.sha(D/'policy.py')==f.read(D/'manifest.json')['policy']
    manifest=f.read(D/'manifest.json')
    series=defaultdict(list); counts=[];case_rows=[]
    for scene in f.SCENES:
        for i in (1,2,3):
            folder=D/'runs'/scene/str(i)/'joint_k2'
            v,state,code,post,ids,cfg=f.inputs(folder,scene,i,manifest)
            def data(name):
                fn=name+'.npy'
                assert f.sha(folder/fn)==v['files'][fn]
                return np.load(folder/fn)
            pre,sig,mode=data('neural_xy'),data('signals'),data('mode')
            for j in range(5):
                k=np.where(code[:,j]==1)[0]; n=len(k)
                if n==0:continue
                assert np.all(np.diff(k)==1)
                s=state[:,j+1];x=s[k,1];speed=s[k,3]
                a=sig[k,j]; m=mode[k,j]
                raw=pre[k,j,:,0]-x[:,None]
                out=post[k,j,:,0]-x[:,None]
                candidate=np.empty_like(raw);low=np.empty_like(raw)
                for l,t in enumerate(k):
                    y,arg=test_packet(s[t-12:t+1],pre[t,j],m[l-1] if l else 0)
                    assert m[l]==y and np.allclose(arg,a[l,:-1],rtol=0,atol=1e-10)
                    dx,acc=project(raw[l],speed[l])
                    lim=max(.25,.1*speed[l])
                    fac=lim/max(lim,abs(dt*np.cumsum(acc)).max())
                    candidate[l]=dx
                    low[l]=speed[l]*T+fac*(dx-speed[l]*T)
                    if y==2:assert abs(fac-a[l,-1])<1e-9
                on=replay(a)
                wide=a.copy()
                wide[:,9]*=np.ptp(s[k[:,None]+np.arange(-60,1),3],axis=1)<=CONFIG['span_mps']
                assert np.array_equal(on,m)
                assert np.allclose(out,np.where((on==2)[:,None],low,np.where((on==1)[:,None],candidate,raw)),atol=1e-7,rtol=0)
                arms={'原始':np.zeros(n,int),'全时段':np.ones(n,int),'仅倒退触发':(a[:,1]>0).astype(int),
                      '仅异常分触发':(a[:,0]>=1.).astype(int),'仅横向场景':replay(a,steady=False),
                      '去低速收缩':np.minimum(on,1),'无滞回':replay(a,stay=1.),
                      '进入0.75':replay(a,entry=.75),'进入1.25':replay(a,entry=1.25),'自适应':on,'完整历史稳定':replay(wide)}
                groups={'全部':np.ones(n,bool),scene:np.ones(n,bool)}
                if scene in f.REGULAR:groups['常规六场景']=np.ones(n,bool)
                if scene=='BR-02' and j==0:
                    groups['急刹车_减速段']=(k>=60)&(k<114)
                    groups['急刹车_低速初段']=(k>=126)&(k<=173)
                if scene=='CI-7' and j==0:
                    groups['切入车_横移段']=(k>=83)&(k<=153)
                if scene=='CO-01' and i==2:groups['CO-01第2组']=np.ones(n,bool)
                key={'场景':scene,'序号':i,'种子':v['seed'],'车号':j+1}
                ix=k[m>0]
                case_rows.append(dict(**key,模型包=n,异常分过线=int(sum(a[:,0]>=1.)),修正=int(sum(m>0)),横向=int(sum(m==1)),低速=int(sum(m==2)),
                             首次修正_s=ix[0]/20 if len(ix) else None,末次修正_s=ix[-1]/20 if len(ix) else None,
                             峰值分=a[:,0].max(),滞回保留=int(sum((m>0)&(a[:,0]<1))),过线未改=int(sum((m==0)&(a[:,0]>=1.)))))
                for name,r in arms.items():
                    pos=np.where((r==2)[:,None],low,np.where((r==1)[:,None],candidate,raw))
                    rev=np.diff(np.column_stack([np.zeros(n),pos]),axis=1)<-1e-6
                    starts=(r>0)&(np.r_[0,r[:-1]]==0)
                    features=[r>0,r==1,r==2,starts,rev[:,:15].sum(1),rev.sum(1),rev[:,0],(a[:,0]>=1)&(r==0)]
                    for tick in [4,25,60,61,100]:
                        u=k+tick<len(s)
                        assert (s[k[u]+tick,0]>0).all()
                        b,l=divmod(tick,4)
                        e=np.full(n,np.nan)
                        e[u]=x[u]+pos[u,b-1]*(1-l/4)+(pos[u,b]*l/4 if l else 0)-s[k[u]+tick,1]
                        features.append(e)
                    z=np.column_stack(features)
                    for group,sel in groups.items():series[group,name].append(z[sel])
    for (g,method),v in series.items():
        x=np.vstack(v)
        z=dict(分组=g,规则=method,包数=len(x),修正包数=int(sum(x[:,0])),修正百分比=x[:,0].mean()*100,
               启用次数=int(sum(x[:,3])),三秒倒退段数=int(sum(x[:,4])),五秒倒退段数=int(sum(x[:,5])),首点倒退数=int(sum(x[:,6])),过线未改=int(sum(x[:,7])))
        for t,e in zip(['0.2','1.25','3','3.05','5'],x[:,8:].T):
            z[t+'s有效数']=np.isfinite(e).sum()
            z[t+'s纵向MAE_m']=np.nanmean(abs(e))
            z[t+'s纵向RMSE_m']=np.sqrt(np.nanmean(e**2))
        counts.append(z)
        if g in ('全部','急刹车_低速初段','切入车_横移段') and method in ('原始','全时段','仅倒退触发','自适应','去低速收缩'):
            print(g,method,int(x[:,0].sum()),int(x[:,4].sum()),int(x[:,5].sum()),np.round(np.nanmean(abs(x[:,8:]),axis=0),4))
    for name,rows in [('同输入规则比较.csv',counts),('自适应逐车触发.csv',case_rows)]:
        with (D/name).open('w',encoding='utf-8-sig',newline='') as f1:
            w=csv.DictWriter(f1,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
if __name__=='__main__':run()
