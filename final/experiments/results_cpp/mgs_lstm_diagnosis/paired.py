"""Compare actual MGS outputs with frozen P2 LSTM and instantaneous CV at identical origins."""
import sys,json,hashlib
from pathlib import Path
from lstm import replay
import numpy as np
import pandas as pd
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.append(str(A))
import forecast_errors as f
S=['S1-dense','S5-mixed']
METHODS=('MGS','LSTM','CV')
def build():
    manifest=f.read(A/'manifest.json')
    v=f.read(D/'lstm/verification.json')
    assert v['verified'] and all(f.sha(D/'lstm'/k)==x for k,x in v['files'].items())
    rows=[];snap=[];raw={}; count=0
    for scene in f.SCENES:
        for run in range(1,4):
            folder=A/'runs'/scene/str(run)/'joint_k2'
            meta,s,c,p,_,_=f.inputs(folder,scene,run,manifest)
            raw[meta['case']]=meta['files']['raw5s.npz']
            l,lc=replay(s,np.arange(len(s))*.05)
            assert (lc[c==1]==1).all()
            count+=(c==1).sum()
            for slot in range(1,6):
                k=np.flatnonzero(c[:,slot-1]==1)
                if not len(k):continue
                a=s[:,slot];valid=a[:,0].astype(bool)
                assert valid[k[:,None]-np.arange(61)].all()
                knots=np.concatenate((a[k,None,1:3],p[k,slot-1]),axis=1)
                t=np.arange(1,62)
                m=knots[:,t//4]+(knots[:,(t+3)//4]-knots[:,t//4])*((t%4)*.25)[None,:,None]
                assert np.array_equal(m[:,3::4],knots[:,1:16])
                cv=a[k,None,1:3]+a[k,None,3:5]*(t*.05)[None,:,None]
                allpred=(m,l[k,slot-1],cv)
                for h in (4,10,20,25,40,60,61):
                    ix=k[:,None]+np.arange(1,h+1)
                    stay=(k+h<len(a)) & valid[ix.clip(max=len(a)-1)].all(1)
                    if not stay.any():continue
                    truth=a[ix[stay],1:3]
                    u=k[stay]
                    q=dict(scene=scene,run=run,seed=meta['seed'],slot=slot,t=u/20.,h=h/20.)
                    for name,r in zip(METHODS,allpred):
                        e=r[stay,:h]-truth
                        d=np.linalg.norm(e,axis=2)
                        for j,axis in enumerate('xy'):
                            q[name+'_'+axis]=(e[:,:,j]**2).mean(1)
                            q[name+'_d'+axis]=e[:,-1,j]
                        q[name+'_ade']=d.mean(1);q[name+'_fde']=d[:,-1]
                        q[name+'_back']=r[stay,h-1,0]<a[u,1]
                    rows.append(pd.DataFrame(q))
                    if scene=='CI-7':
                        w=(u>=80)&(u<=120)
                        snap.append(pd.DataFrame(dict(seed=meta['seed'],t=u[w]/20.,h=h/20.,
                            true_dx=truth[w,-1,0]-a[u[w],1],true_dy=truth[w,-1,1]-a[u[w],2],
                            **{n+'_'+ax+'_err':q[n+'_d'+ax][w] for n in METHODS for ax in 'xy'})))
    return pd.concat(rows,ignore_index=True),pd.concat(snap,ignore_index=True),int(count),raw
def summary(data):
    d={'n':len(data)}
    for n in METHODS:
        x,y,dx,dy,ade,fde,back=[data[n+'_'+i].values for i in ['x','y','dx','dy','ade','fde','back']]
        for key,val in dict(rmse=np.sqrt((x+y).mean()/2),ade=ade.mean(),fde=fde.mean(),x_rmse=np.sqrt(x.mean()),
                y_rmse=np.sqrt(y.mean()),end_x_rmse=np.sqrt((dx**2).mean()),end_y_rmse=np.sqrt((dy**2).mean()),
                signed_end_x=dx.mean(),signed_end_y=dy.mean(),fde_p95=np.percentile(fde,95),
                fde_max=fde.max(),backwards=back.sum()).items():
            d[n+'_'+key]=val
    d['rmse_delta_mgs_minus_lstm']=d['MGS_rmse']-d['LSTM_rmse']
    return d
def main():
    assert __debug__
    z,snap,count,raw=build()
    orig=pd.read_csv(A/'forecast_summary.csv')
    scopes={'all':z, 'S1+S5':z[z.scene.isin(S)],'regular6':z[z.scene.isin(f.REGULAR)]}
    scopes.update(dict(list(z.groupby('scene'))))
    ci=scopes['CI-7']
    period={'before_1st_emergency':ci[(ci.t>=4.15)&(ci.t<5.50)],
            'before_collision_0.2':ci[(ci.t>=4.15)&(ci.t<=5.90)&(ci.h==.2)],
            'until_6.10':ci[(ci.t>=4.15)&(ci.t+ci.h<=6.10001)],
            'plan_at_4.50':ci[ci.t==4.50],'plan_at_5.00':ci[ci.t==5.00],'plan_at_5.50':ci[ci.t==5.50]}
    out=[]
    for group,frame in {**scopes,**period}.items():
        for h,data in frame.groupby('h'):
            d=dict(group=group,h_s=h,**summary(data))
            if group in scopes and group!='S1+S5' and h in (.2,1.,1.25,3.,3.05):
                r=orig[(orig.group==group)&(orig.horizon_s==h)].iloc[0]
                assert d['n']==r.n_pairs
                for m in ['MGS','CV']:
                    for key in ['rmse','ade','fde']:
                        assert abs(d[m+'_'+key]-r[m.lower()+'_'+key+'_m'])<1e-8
            out.append(d)
    seeds=[dict(scene=s,seed=i,h_s=h,**summary(d)) for (s,i,h),d in z.groupby(['scene','seed','h'])]
    df=pd.DataFrame(out)
    for name,rr in [('compare.csv',df),('per_seed.csv',pd.DataFrame(seeds)),('ci7_points.csv',snap.sort_values(['seed','t','h']))]:
        rr.to_csv(D/name,index=False,encoding='utf-8-sig',float_format='%.12g')
    for g in ['all','S1+S5','CI-7','before_collision_0.2','before_1st_emergency','plan_at_4.50','plan_at_5.50']:
        d=df[df.group==g]
        fields=['h_s','n','MGS_rmse','LSTM_rmse','CV_rmse','MGS_end_x_rmse','LSTM_end_x_rmse','MGS_end_y_rmse','LSTM_end_y_rmse','MGS_backwards']
        print(g);print(d[fields].round(4).to_string(index=False))
    print(df[df.h_s==3][['group','n','MGS_rmse','LSTM_rmse','CV_rmse','MGS_ade','LSTM_ade','MGS_fde','LSTM_fde']].round(4).to_string(index=False))
    audit=dict(sha256={v:f.sha(D/v) for v in ['paired.py','lstm/verification.json','compare.csv','per_seed.csv','ci7_points.csv']},
        mgs=f.sha(A/'manifest.json'),lstm=f.sha(D/'lstm/build_manifest.json'),network=count,raw=raw,
        n_times=len(z),note='All MGS/CV prefix RMSE, ADE, FDE matched archived records at .2,1,1.25,3,3.05 s')
    (D/'paired.json').write_text(json.dumps(audit,indent=2),encoding='utf8')
if __name__=='__main__':main()
