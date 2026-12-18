"""Separate raw acados, HPIPM status and the published per-frame status."""
from summarize import *
from itertools import groupby
def main():
    totals=[]; abnormal=[]
    for s,i,a in JOBS:
        d=folder(s,i,a)
        q=read(d/'scenario.json')
        trace=rows(d/'traj'/(q['case']+'.csv'))
        key=dict(scene=s,run=i,seed=q['seed'],arm=a)
        calls=[x.split()[1:] for x in (d/'run.log').read_text(errors='replace').splitlines() if x.startswith('[RP_QP]')]
        nc=Counter()
        for t,group in groupby(calls,key=lambda x:x[0]):
            ls=list(group)
            u=trace[round(float(t)*40)]
            assert abs(float(t)-float(u['t']))<1e-6 and int(u['solver_status'])!=-100
            for k,(_,attempt,ac,hp,it,v,vmin) in enumerate(ls,1):
                assert int(attempt)==k
                nc[ac,hp]+=1
                if hp=='1':assert it=='50'
                if ac!='0' or hp not in ['0','1'] or len(ls)>1:
                    abnormal.append(dict(**key,t_s=t,attempt=attempt,acados_raw=ac,hpipm_status=hp,qp_iter=it,reported_status=u['solver_status'],control_source=u['control_source']))
        assert not set(nc)-{('0','0'),('0','1'),('4','2')}
        totals.append(dict(**key,calls=len(calls),outer0_inner0=nc['0','0'],outer0_inner1_iter50=nc['0','1'],outer4_inner2=nc['4','2'],
                     retry_calls=sum(int(r[1])>1 for r in calls),nonzero_final_frames=sum(z['solver_status'] not in ('-100','0') for z in trace),
                     skipped_frames=sum(z['solver_status']=='-100' for z in trace)))
    dump('内外层求解逐次.csv',totals)
    dump('重试与外层失败明细.csv',abnormal)
    for arm in ARMS:
        print(arm, {k:sum(r[k] for r in totals if r['arm']==arm) for k in list(totals[0])[4:]})
if __name__=='__main__':main()
