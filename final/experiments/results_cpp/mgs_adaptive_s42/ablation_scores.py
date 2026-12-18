"""Direct readback of supplemental BR tests, separate from the original 120-case table."""
from pathlib import Path
import sys,csv,json,numpy as np
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
from compare_loops import geo,load,sha,rows,audit_steps,ARM
def score():
    records=[]
    for i in (1,2,3):
        rel=Path('runs/BR-02')/str(i)/ARM
        main=D/rel
        scenario=load(main/'scenario.json')
        baseline=geo.history_hashes(geo.read_trace(A/rel))
        for arm,txt in [('main','主试验'),('lateral_only','关闭低速分支'),('history_3s','完整历史稳定'),('hold_steady','稳定期持续修正')]:
            folder=main if arm=='main' else D/'ablation'/arm/str(i)
            q=load(folder/'verified.json')
            assert load(folder/'scenario.json')==scenario and q['seed']==scenario['seed']
            assert q['policy']==sha(D/'policy.py') and q['adapter']==sha(D/('run_adaptive.py' if arm=='main' else 'ablate.py'))
            for name,dig in q['files'].items():assert sha(folder/name)==dig
            r,=rows(folder/'metrics_ch5kernel_carsim.csv')
            tr=geo.read_trace(folder);h=geo.history_hashes(tr)
            assert h[1]==baseline[1]
            if arm=='lateral_only':
                assert h==baseline
                with np.load(folder/'raw5s.npz') as a,np.load(A/rel/'raw5s.npz') as b:
                    assert all(np.array_equal(a[key],b[key],equal_nan=True) for key in a.files)
            summary={};audit_steps(folder,tr,summary)
            ego=geo.Vehicle(tr,'ego_',*geo.EGO);spec=scenario['actors'][0]
            car=geo.Vehicle(tr,'a1_',spec['length'],spec['width'])
            road=car.x-ego.x-car.ext_x-ego.ext_x
            t=tr['t']; closing=tr['ego_vx']*ego.c-tr['ego_vy']*ego.s-tr['a1_vx']*car.c
            valid=(t>=5.7)&(abs(ego.y)<1.75)&(road>0)&(tr['control_source']<=1)&(tr['solver_status']==0)&(abs(closing)<=.25)
            intervals=np.flatnonzero(np.diff(np.r_[0,valid.astype(int),0])).reshape(-1,2)
            span=max([(b-a-1)/40 for a,b in intervals]+[0])
            passed=car.x-ego.x<-(car.ext_x+ego.ext_x)
            k=np.flatnonzero(passed);finish=t[k[0]] if k.size else None
            if finish:assert passed[k[0]:].all()
            mode=np.load(folder/'mode.npy'); ix=np.flatnonzero(mode[:,0])
            first=ix[0]/20 if len(ix) else None
            assert not (mode[:,1:]>0).any()
            records.append({'策略':txt,'序号':i,'种子':q['seed'],'首次修正_s':first,'修正包数':int(sum(mode[:,0]>0)),
               '启用次数':int((np.diff(np.r_[0,mode[:,0]>0])>0).sum()),
               '成功':q['success'],'碰撞':q['collision'],'最低TTC_s':q['ttc_s'],'TET_s':r['tet_s'],'全车最小净距_m':q['gap_m'],
               '原前车最小净距_m':min(ego.gap(car)),'最早故障停车_s':geo.first(t,tr['control_source']==4),
               '同道纵速匹配最长_s':span,'完成超越_s':finish,'方向':('左' if ego.y[k[0]]>0 else '右') if finish else '',
               '均速_kmh':r['v_mean_kmh'],'末速_kmh':r['v_end_kmh'],'纵向加加速度RMS_mps3':r['jerk_rms'],
               '自车逐帧复现原六维':int(h==baseline),'原始数据目录':folder.relative_to(D).as_posix()})
    with (D/'低速规则补充对照.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
    for z in records:print(*list(z.values())[:10],*list(z.values())[12:-2])
if __name__=='__main__':score()
