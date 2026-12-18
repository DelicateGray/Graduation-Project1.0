"""Check for common regressions versus independent, same-seed uncorrected MGS reruns."""
from audit_core import D,geo,load,rows,write,np,sha,sys
from statistics import mean
REG=['CI-01','CO-01','LC-01','DN-01','BS-01','CH-01']
ARMS=['lateral_only','history_3s']
MET='success collision_obb offroad fault_stop_frames stopped_early min_gap_m min_ttc_s tet_s min_thw_s v_mean_kmh v_end_kmh dx_m jerk_rms ax_max ay_max delta_max_deg lane_changes plan_switches plan_brake_frames lead_brake_frames h_min h_neg_s cbf_res_min risk_exposure plan_risk_exposure slack_max infeasible_ratio solver_nonzero'.split()
def main(partial):
    records=[];dif=[]
    for s in REG:
        for i,idx in enumerate(load(D/'manifest.json')['run_ids'],1):
            q=D/'controls'/s/str(i)/'raw'
            if partial and not (q/'verified.json').exists():continue
            group=[q]+[D/'runs'/s/str(i)/arm for arm in ARMS]
            cfg=load(q/'scenario.json')
            key=dict(场景=s,组号=i,编号=idx,实际种子=cfg['seed'])
            current=[]
            for p in group:
                v=load(p/'verified.json')
                assert cfg==load(p/'scenario.json')
                assert all(sha(p/n)==h for n,h in v['files'].items())
                m,=rows(p/'metrics_ch5kernel_carsim.csv')
                g=geo.inspect(p,s,idx,'joint_k2')[0]
                r={**key,'方案':p.name,'净距最近目标':g['closest_slot'],'净距时刻':g['closest_s'],'车道':g['lane_route'],
                   '车体几何复算净距_m':g['obb_gap_m'],'最小路边净距_m':g['minimum_edge_m'],'背景车相交':g['bg_hit'],**{k:float(m[k]) for k in MET}}
                records.append(r);current.append(r)
            hs=[geo.history_hashes(geo.read_trace(p)) for p in group]
            for k in (1,2):
                d={**key,'方案':ARMS[k-1],'自车运动及控制相同':int(hs[0][0]==hs[k][0]),'周车相同':int(hs[0][1]==hs[k][1]),'车道路线相同':int(current[k]['车道']==current[0]['车道'])}
                for n in MET+['车体几何复算净距_m','最小路边净距_m']:
                    d['差值_'+n]=current[k][n]-current[0][n]
                dif.append(d)
                if k==1:print(s,i,d['自车运动及控制相同'],*(round(d['差值_'+n],6) for n in ['min_gap_m','min_ttc_s','tet_s','v_mean_kmh','jerk_rms']))
    if partial:return
    assert len(records)==54 and len(dif)==36
    summ=[]
    for s in REG+['常规六场景']:
        for arm in ['raw']+ARMS:
            g=[r for r in records if (r['场景']==s or s not in REG) and r['方案']==arm]
            agg=dict(场景=s,方案=arm,组数=len(g),成功数=int(sum(r['success'] for r in g)),最差净距_m=min(r['min_gap_m'] for r in g),
                最差TTC_s=min(r['min_ttc_s'] for r in g),**{n:mean(r[n] for r in g) for n in MET})
            summ.append(agg)
            if s not in REG:print(arm,*(round(agg[n],6) for n in ['成功数','min_gap_m','min_ttc_s','tet_s','v_mean_kmh','jerk_rms']))
    write('常规原始MGS同种子明细.csv',records)
    write('常规相对原始MGS同种子差值.csv',dif)
    write('常规原始MGS同种子汇总.csv',summ)
if __name__=='__main__':main('--partial' in sys.argv)
