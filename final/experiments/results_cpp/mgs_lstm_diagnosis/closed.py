"""Read-only verification of the seven sets of paired CI-7 histories. Rebuild closed.csv and source_map.csv."""
from pathlib import Path
import sys,csv,json
import pandas as pd
import numpy as np
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
P=D.parent/'p2_matrix_1216'
sys.path.insert(0,str(A))
from compare_sources import geo,load,sha,rows,paths,ARM,P2,CV,NEW
def origins():
    outcomes=[]
    lock=load(P/'manifest.json')
    for path in sorted((P/'runs').glob('*/*/*/scenario.json')):
        stamp=load(path.parent/'verified.json')
        assert sha(path)==stamp['hashes'][path.name] and stamp['exe']==lock['runner_sha256']
        d=load(path)
        assert stamp['case']==d['case'] and stamp['seed']==d['seed']
        tr,=path.parent.glob('traj/*.csv')
        assert sha(tr)==stamp['hashes']['traj/'+tr.name]
        tx=geo.read_trace(path.parent)
        s=path.parents[2].name
        expected=(2,False,'LSTM') if s in ('S1-dense','S5-mixed') else ((0,False,'已启动换道递推') if s=='CI-7' else (0,True,'预定脚本'))
        assert (d['prediction_mode'],d['scheduled_oracle'])==expected[:2]
        outcomes.append(dict(scene=s,run=path.parents[1].name,arm=d['method'],seed=d['seed'],mode=expected[0],scheduled=expected[1],source=expected[2],frames=len(tx['t']),scenario_sha256=sha(path)))
    assert len(outcomes)==90
    pd.DataFrame(outcomes).to_csv(D/'source_map.csv',index=False,encoding='utf-8-sig')
def variants(i):
    old=paths('CI-7',i)
    return {'P2':old[P2],'CV':old[CV],'LSTM':D/'native/runs/CI-7'/str(i)/ARM,'MGS':old[NEW],
            **{s:D/'swap'/s/str(i) for s in ['cvx_mgsy','mgsx_priory','cvx_priory']}}
def main():
    assert __debug__
    origins()
    out=[]
    for i in [1,2,3]:
        ref=None;refhash=None
        for arm,path in variants(i).items():
            v=load(path/'verified.json')
            assert v['seed']==6400+i
            for k,h in (v.get('hashes') or v['files']).items():assert sha(path/k)==h,k
            d=load(path/'scenario.json')
            assert not d['scheduled_oracle'] and d['prediction_mode']==(2 if arm=='LSTM' else 0)
            for key in ['prediction_mode','input_profile','oracle_fill']:d.pop(key,None)
            if ref is None:ref=d
            assert ref==d,arm
            if path.parent.parent==D/'swap':
                assert v['script']==sha(D/'swap.py') and v['intervention']==arm
                for k in ['runner','checkpoint','service']:
                    assert v[k]==load(variants(i)['MGS']/'verified.json')[k]
            g=geo.inspect(path,'CI-7',i,ARM)[0]
            if not refhash:refhash=g['actor_history_sha256']
            assert g['actor_history_sha256']==refhash and g['samples']==601
            m,=rows(path/'metrics_ch5kernel_carsim.csv')
            assert float(m['cutin_t'])==4.15 and int(m['error'])==0
            tr=geo.read_trace(path)
            def first(k,val):
                t=tr['t'][tr[k]==val]
                return t[0] if len(t) else None
            out.append(dict(arm=arm,seed=v['seed'],success=int(m['success']),gap=float(m['min_gap_m']),
                collision=int(m['collision_obb']),first_contact=g['first_collision_s'],plan6=first('plan_status',6),
                first_fault=g['first_fault_s'],solver_nonzero=int(m['solver_nonzero']),fault_frames=int(m['fault_stop_frames']),
                y_5_5=tr['ego_y'][220],y_6=tr['ego_y'][240],y_6_5=tr['ego_y'][260],velocity_kmh=float(m['v_mean_kmh']),
                actor_sha256=refhash,record_sha256=sha(path/'verified.json')))
    z=pd.DataFrame(out)
    z.to_csv(D/'closed.csv',index=False,encoding='utf-8-sig',float_format='%.9g')
    print(z.iloc[:,:11].to_string(index=False))
    print(z.groupby('arm')[['success','gap','collision','y_6','velocity_kmh']].mean())
if __name__=='__main__':main()
