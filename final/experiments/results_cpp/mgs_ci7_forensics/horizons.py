"""Single-variable comparison with fixed original network outputs, not re-simulated histories.
The scripted target is unaffected by contacts. Restrict causal failure explanations to the pre-contact period.
"""
from evidence import *
from projection import correct
def main():
    assert __debug__
    rows=[];delays=[]
    for a in ['raw','mono','project']:
        d=pd.concat([pd.read_csv(folder('base',a,i)/'mgs_steps.csv') for i in range(1,4)])
        delays.append(dict(arm=a,frames=len(d),e2e_p95_ms=np.percentile(d.e2e_ms,95),over25ms=int(sum(d.e2e_ms>25))))
        err=[]
        for i in range(1,4):
            with np.load(folder('base','raw',i)/'raw5s.npz') as r:
                s=r['state'][:,1];p=r['xy'][:,0]
            for k in range(83,119):
                x=s[k,1];v=s[k,3]
                err.append(correct(a,p[k,:,0]-x,v)[0]+x-s[k+np.arange(4,101,4),1])
        z=np.asarray(err)
        assert z.shape==(108,25)
        for h in range(1,26):
            rows.append(dict(arm=a,horizon_s=h/5,n=len(err),x_rmse_prefix=np.sqrt((z[:,:h]**2).mean()),
                x_rmse_endpoint=np.sqrt((z[:,h-1]**2).mean()),x_mae_endpoint=abs(z[:,h-1]).mean()))
    df=pd.DataFrame(rows)
    df.to_csv(D/'horizons.csv',index=False,encoding='utf-8-sig',float_format='%.12g')
    pd.DataFrame(delays).to_csv(D/'latency.csv',index=False,encoding='utf-8-sig',float_format='%.12g')
    print(df[df.horizon_s.isin([.2,1.,3.,5.])].round(4).to_string(index=False))
if __name__=='__main__':main()
