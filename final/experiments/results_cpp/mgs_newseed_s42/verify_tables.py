"""Cross-check the independent exports and the recorded runs. No simulator starts."""
from audit_core import D,load,sha,rows,write,audit
from pathlib import Path
from statistics import mean
import re,csv,sys,json
def main():
    assert __debug__
    assert all(load(D/'archive_check.json')[k]==v for k,v in audit().items())
    cases=load(D/'manifest.json')
    pairs=rows(D/'配对逐种子差值.csv')
    runs=rows(D/'配对逐次指标.csv')
    packet=rows(D/'逐组触发与倒退复核.csv')
    assert len(runs)==len(packet)==60 and len(pairs)==30
    assert not set(cases['run_ids'])&set(load(D/'seed_audit.json')['old_run_ids'])
    assert len({c['seed'] for c in cases['cases']})==30
    assert not {c['seed'] for c in cases['cases']}&set(load(D/'seed_audit.json')['old_seeds'])
    assert len(list((D/'runs').rglob('verified.json')))==60 and len(list((D/'controls').rglob('verified.json')))==30
    assert all(q['周车逐帧一致']=='1' and all(float(q[k])==0 for k in ('最小净距_m差','最低TTC_s差','TET_s差')) for q in pairs)
    assert [(r['场景'],r['实际run_id'],r['低速修正包数']) for r in pairs if r['自车运动一致']=='0' or int(r['低速修正包数'])]==[('BR-02','70689','92')]
    evidence={}
    for item in cases['cases']:
        for arm in cases['arms']:
            p=D/'runs'/item['scene']/str(item['i'])/arm
            v=load(p/'verified.json')
            row,=[x for x in runs if x['场景标识']==v['case'] and x['预测来源']==arm]
            summary,=[x for x in packet if x['场景']==item['scene'] and x['方案']==arm and int(x['run_id'])==item['run_id']]
            assert v['seed']==item['seed']==int(row['种子'])==int(summary['seed'])
            assert v['runner']==cases['runner'] and v['checkpoint']==cases['model']
            assert v['modes']==[int(summary[k]) for k in ('不改','横向分支','低速分支')]
            assert v['case']==item['case'] and v['success']==int(row['成功'])==1
            m,=rows(p/'metrics_ch5kernel_carsim.csv')
            for name,key in zip(('min_gap_m','min_ttc_s','tet_s','jerk_rms','v_mean_kmh','ay_max','ax_max','delta_max_deg'),('最小净距_m','最低TTC_s','TET_s','纵向加加速度RMS_mps3','平均车速_kmh','横向加速度峰值_mps2','纵向加速度峰值_mps2','峰值转角_deg')):
                assert float(m[name])==float(row[key])
            assert all(m[k]=='0' for k in ('collision_obb','offroad','fault_stop_frames','stopped_early','solver_nonzero'))
    for arm in cases['arms']:
        q=[r for r in runs if r['预测来源']==arm]
        assert len(q)==30
        ag,=[r for r in rows(D/'配对平均指标.csv') if r['预测来源']==arm and r['场景']=='全部']
        for key in ('最小净距_m','最低TTC_s','TET_s','平均车速_kmh','纵向加加速度RMS_mps3','峰值转角_deg'):
            assert abs(mean(float(t[key]) for t in q)-float(ag[key]))<1e-9
    reg=rows(D/'常规相对原始MGS同种子差值.csv')
    assert len(reg)==36 and all(q['自车运动及控制相同']==q['周车相同']=='1' and all(float(v)==0 for k,v in q.items() if k.startswith('差值_')) for q in reg)
    ci=rows(D/'CI7净距增量.csv')
    assert len(ci)==6 and all(float(q['对全时段差值_m'])==0 and int(q['与全时段运动控制一致'])==1 for q in ci)
    assert sum(int(q['同源第三章碰撞']) for q in ci)==4
    for p in D.glob('*.md'):
        for link in re.findall(r'\]\(([^)]+)\)',p.read_text(encoding='utf8')):assert (D/link).is_file(),link
    files=[f for f in D.iterdir() if f.is_file() and f.name!='evidence.json']
    files+=[*(D/'runner').glob('*.*'),*(D/'controls').glob('*.json'),*D.rglob('verified.json')]
    for f in files:
        if f.suffix=='.csv':
            with f.open(encoding='utf-8-sig',newline='') as z:
                header,*vals=csv.reader(z)
            assert len(set(header))==len(header) and vals and all(len(v)==len(header) for v in vals)
        if f.name=='verified.json':
            assert all(sha(f.parent/n)==v for n,v in load(f)['files'].items())
    evidence={f.relative_to(D).as_posix():sha(f) for f in files}
    if '--record' in sys.argv:
        with (D/'evidence.json').open('x',encoding='utf8') as z:json.dump(evidence,z,indent=2,ensure_ascii=False,sort_keys=True)
    assert load(D/'evidence.json')==evidence
    print('All 60 trial and 30 reference records verified. Index:',len(evidence))
if __name__=='__main__':main()
