"""Use archived P2 native predictions only for explicit paired historical checks."""
from collect import *
def main():
    items=[];sums=[]
    cols={'success':'成功','min_gap_m':'最小净距_m','min_ttc_s':'最低TTC_s','tet_s':'TET_s','v_mean_kmh':'均速_kmh',
        'lane_changes':'换道次数','dx_m':'行程_m','ax_max':'峰值纵加速度','ay_max':'峰值横加速度','jerk_rms':'纵向加加速度RMS','delta_max_deg':'峰值转角_deg'}
    for q in INDEX:
        if q['arm']!='joint_k2':continue
        s=q['scene'];i=q['i']
        if i<=3:p=P/'runs'/s/str(i)/'joint_k2'
        elif s=='CI-7':p=D.parent/'mgs_newseed_s42/controls/CI-7'/str(i-3)/'p2'
        else:continue
        q1=load(p/'scenario.json');q2=CASES[q['case']]
        assert q1['case']==q['case'] and q1['seed']==q['seed']
        assert all(q1[k]==q2[k] for k in ['actors','planner_mode','controller_mask','duration_s','ego_v0_mps','mu','safety_stage'])
        v=load(p/'verified.json');files=v.get('files',v.get('hashes'))
        assert files and all(sha(p/n)==h for n,h in files.items())
        prior,=rows(p/'metrics_ch5kernel_carsim.csv')
        m=load(cached(q))['metrics']
        info={**key(q),'P2预测来源':('场景切入递推' if s=='CI-7' else '内置LSTM' if s in SC[-2:] else '场景预定脚本'),'原档':str(p)}
        for k,v in cols.items():
            l=float(prior[k]);h=m[k]
            info['原P2_'+v]=l;info['主版_'+v]=h;info['差值_'+v]=h-l
        items.append(info)
    for name,z in [(s,[t for t in items if t['场景']==s]) for s in SC]+[('常规六场景原批',[t for t in items if t['场景'] in REG]),('CI-7原批',[t for t in items if t['场景']=='CI-7' and t['编号']<=3])]:
        h={'场景':name,'配对数':len(z)}
        for k in cols.values():
            for a in ('原P2_','主版_','差值_'):h[a+k]=statistics.mean(r[a+k] for r in z)
            if h['原P2_'+k]:h['均值相对差_pct_'+k]=h['差值_'+k]/h['原P2_'+k]*100
        sums.append(h)
        if name in ('CI-7','常规六场景原批','BR-02','S5-mixed'):print(name,*[round(h[k],6) for k in ['原P2_最小净距_m','主版_最小净距_m','均值相对差_pct_最小净距_m','原P2_均速_kmh','主版_均速_kmh']])
    assert len(items)==33
    write('原P2联合预测源差异.csv',items);write('原P2联合预测源汇总.csv',sums)
if __name__=='__main__':main()
