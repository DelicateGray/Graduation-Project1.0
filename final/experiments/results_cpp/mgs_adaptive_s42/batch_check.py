"""Audit frozen sources, all planned 50 ms and 25 ms readbacks, CI-7 replication and latency."""
from pathlib import Path
import json,csv,sys,hashlib
import numpy as np
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
P=D.parent/'p2_matrix_1216'
sys.path.insert(0,str(A))
from compare_loops import geo,load,sha,rows,timings,audit_steps,ARM
def main():
    if not __debug__:raise ValueError('checks required')
    checks=load(P/'run_evidence.json')['files_sha256']
    for k,v in checks.items():assert sha(P/k)==v,k
    a=load(A/'manifest.json');h=load(D/'manifest.json')
    assert a['launcher']==h['base_launcher']==sha(A/'run_closed.py')
    assert a['runtime']==h['runtime']==sha(A/'stream.py')
    assert a['runner']==h['runner']==sha(A/'runner/rp_sim_runner.exe')
    assert sha(D/'run_adaptive.py')==h['launcher'] and h['intervention']=='adaptive'
    assert a['model']==h['model'] and h['gate']==a['gate']
    assert set(a['seed_pairs'])==set(h['seed_pairs'])
    records=[]; steps=[]; runs=[]; rep=[]; tire=[0,0,0,0]
    B=D.parent/'mgs_project_s42'
    for scene in geo.SCENES:
        ss=[]
        for i in [1,2,3]:
            rel=Path('runs')/scene/str(i)/ARM
            f=D/rel
            v=load(f/'verified.json')
            assert v['case'] in h['seed_pairs'] and v['adapter']==h['launcher']
            assert v['checkpoint']==a['model'] and v['service']==a['runtime'] and v['runner']==a['runner']
            assert v['intervention']=='adaptive'
            assert v['projection']==h['projection']==sha(D/'projection.py')
            assert v['policy']==h['policy']==sha(D/'policy.py')
            assert sum(v['modes'])==v['network_packets'] and v['replaced_knots']==25*sum(v['modes'][1:])
            mode=np.load(f/'mode.npy')
            assert [int((mode>0).sum()),int((mode==2).sum())]==[sum(v['modes'][1:]),v['modes'][2]]
            if scene!='BR-02':assert not v['modes'][2]
            for key,val in v['files'].items():assert sha(f/key)==val,key
            for j,parent in enumerate((P,A,B,D)):
                if parent in (A,B):
                    old=load(parent/rel/'verified.json')
                    assert [old[k] for k in ['seed','case','checkpoint','service','runner']]==[v[k] for k in ['seed','case','checkpoint','service','runner']]
                    for name,stamp in old['files'].items():assert sha(parent/rel/name)==stamp
                text=(parent/rel/'carsim_tmp'/v['case']/'out/LastRun_log.txt').read_text(errors='replace')
                tire[j]+=int(any('_TIRE_' in s and 'extrapolated' in s for s in text.splitlines()))
            tr=geo.read_trace(f)
            r={'case':v['case'],'seed':v['seed'],'control_steps':v['control_steps'],'readback_m':v['p2_error_m'],
               'passed_packets':v['modes'][0],'lateral_packets':v['modes'][1],'steady_packets':v['modes'][2],'projected_xy_knots':v['replaced_knots'],'verified_sha':sha(f/'verified.json')}
            ss.extend(audit_steps(f,tr,r))
            assert r['first_mgs_s']==3 and r['mgs_packets']==v['network_packets']
            assert r['cv_history_packets']==v['history_cv'] and r['cv_invalid_packets']==v['invalid_cv']==0
            if scene=='CI-7':
                old=B/rel
                z=load(old/'verified.json')
                assert z['seed']==v['seed'] and z['gap_m']==v['gap_m']
                for name in ['raw5s.npz','traj/'+v['case']+'.csv']:
                    assert sha(old/name)==z['files'][name]
                with np.load(f/'raw5s.npz') as j,np.load(old/'raw5s.npz') as k:
                    assert all(np.array_equal(j[key],k[key],equal_nan=True) for key in j.files if key!='xy')
                    assert np.array_equal(j['xy'][mode>0],k['xy'][mode>0])
                assert geo.history_hashes(tr)==geo.history_hashes(geo.read_trace(old))
                rep.append(v['seed'])
            runs.append(r)
        records.extend(timings(scene,ss));steps.extend(ss)
    records.extend(timings('ALL',steps))
    for name,values in [('timing.csv',records),('checks.csv',runs)]:
        with (D/name).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in values for k in r)))
            w.writeheader();w.writerows(values)
    assert len(runs)==30 and len(set(x['case'] for x in runs))==30
    info={'P2_files_verified':len(checks),'ci7_replicated':rep,'tire_warning_P2_MGS_project_adaptive':tire,
        'max_readback':max(r['readback_m'] for r in runs),'max_p1':max(r['p1_max_error_m'] for r in runs),
        'max_p2':max(r['p2_max_error_m'] for r in runs),'cases':len(runs),
        'totals':{k:sum(r[k] for r in runs) for k in ['control_steps','refreshes','active_packets','mgs_refreshes','mgs_packets','cv_history_packets','cv_invalid_packets','passed_packets','lateral_packets','steady_packets','projected_xy_knots']},
        'files':{p:sha(D/p) for p in ['run_adaptive.py','manifest.json','batch_check.py','projection.py','policy.py','timing.csv','checks.csv']}}
    print(info)
    print([(r['phase'],r['e2e_ms_p95'],r['e2e_ms_over25'],r.get('inference_ms_p95')) for r in records if r['scope']=='ALL'])
    (D/'check.json').write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding='utf-8')
if __name__=='__main__':main()
