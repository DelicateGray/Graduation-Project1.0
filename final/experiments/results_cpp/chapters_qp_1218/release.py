"""Integrity and reconciliation of the unsampled data and released reports. Does not launch simulators."""
import csv,re,json,sys,math,zipfile
from pathlib import Path
from collections import Counter,defaultdict
from statistics import mean
from branch import D,P,H,Q,R,EXE,make,sha,read
from collect import HEAD,INDEX,CASES,SC,ARMS,METHODS,write,cached,SELF
from tables import NUM,COUNTS,FLAGS,GROUPS,BATCH
def rows(f):
    with (D/f).open(encoding='utf-8-sig',newline='') as h:return list(csv.DictReader(h))
def equal(a,b):
    if a is None:return b==''
    return math.isclose(a,float(b),abs_tol=1e-10,rel_tol=1e-10)
def audit():
    assert __debug__ and len(INDEX)==180 and HEAD['build']==sha(R/'build.json')
    assert make()['runner']==HEAD['runner'] and sha(D/'run_matrix.py')==HEAD['launcher']
    assert sha(Q/'evidence.json')==HEAD['fair_evidence'] and sha(H/'evidence.json')==HEAD['history_evidence']
    assert sha(D/'cases.json')==HEAD['cases'] and sha(D/'index.json')==HEAD['index']
    assert read(H/'cases.json')==CASES
    base=read(P/'run_evidence.json')['files_sha256']
    assert all(sha(P/k)==h for k,h in base.items())
    src=read(P/'manifest.json')
    assert HEAD['p2']==sha(src['runner'])==sha(D.parents[1]/'out/build/s1_s5_stages_np40/rp_sim_runner.exe')
    assert all(sha(x['path'])==x['sha256'] for x in src['car_inputs'].values())
    model=D.parents[3]/'MGS-Traj-HighD/runs/hd_causal_v1_s42'
    assert HEAD['model']==sha(model/'logs/pred/best_state.pt') and HEAD['stats']==sha(model/'cache/pred/norm_stats.json')
    assert HEAD['service']==sha(D.parent/'mgs_hd_causal_v1_s42/stream.py')
    for key,name in [('policy','policy'),('adapter','ablate'),('projection','projection')]:
        assert sha(D.parent/'mgs_adaptive_s42'/(name+'.py'))==HEAD[key]
    print('P2 and external inputs verified',len(src['sources']),len(base),flush=True)
    details=rows('三章逐次明细.csv');agg=rows('分层指标及离散度.csv');pairs=rows('同种子逐对差值.csv')
    assert len(details)==len(pairs)==180 and len(agg)==117
    groups=defaultdict(dict)
    assert Counter(q['source'] for q in INDEX)==HEAD['counts']
    seen={};files={}
    for q,r in zip(INDEX,details):
        name=q['case'];p=Path(q['path']);arm=q['arm'];cfg=CASES[name]
        assert name not in seen and cfg==read(p/'scenario.json')
        assert (q['seed'],q['run_id'],q['scene'],METHODS[arm])==(int(r['实际种子']),int(r['编号']),r['场景'],r['方法'])
        v=read(p/'verified.json');f=cached(q);o=read(f);m=o['metrics'];stamp=sha(p/'verified.json')
        assert name==r['用例名']==v['case'] and v['modes'][2]==0 and v['checkpoint']==HEAD['model']
        assert all(sha(p/k)==h for k,h in v['files'].items())
        assert o['collector']==SELF and o['stamp']==stamp and m['accepted_inner']==0
        assert v['runner']==sha(read(p/'command.json')['runner'])
        if q['reuse']:assert stamp==q['archive_sha256']
        if q['source']=='patch':assert v['runner']==sha(EXE) and v['launcher']==HEAD['launcher']
        assert r['归档目录']==str(p) and q['seed']==v['seed']==cfg['seed']
        assert m['success']==v['success'] and m['min_gap_m']==v['gap_m'] and m['t_end']==cfg['duration_s']
        assert m['frames']==int(40*m['t_end'])+1 and m['obb_error_mm']<.30 and m['p12_error']<1e-7
        for k,c in {**FLAGS,**NUM,**COUNTS}.items():assert equal(m[k],r[c]),(name,c,m[k],r[c])
        if arm!='ch3only':
            prior=read(H/'audit'/f.name)
            assert prior['stamp']==stamp
            for k in [*FLAGS,*NUM,*COUNTS,'motion_sha256','actor_history_sha256']:assert prior['metrics'][k]==m[k]
        seen[name]=m;files[name]={'record':stamp,'audit':sha(f)}
        groups[(q['scene'],q['run_id'])][arm]=m
    assert len(groups)==60 and len(seen)==len({m['path'] for m in seen.values()})==180
    for (_,i),g in groups.items():
        assert set(g)==set(ARMS)
        cases=[CASES[m['case']] for m in g.values()]
        for key in 'actors seed ego_x0_m ego_y0_m ego_v0_mps duration_s mu mpc_intervals mpc_sample_time_s desired_speed_mps safety_stage input_profile scheduled_oracle oracle_fill prediction_mode'.split():
            assert all(z[key]==cases[0][key] for z in cases)
    assert len(set((r['范围'],r['批次'],r['方法']) for r in agg))==117
    for r in agg:
        g=[m for m in seen.values() if m['scene'] in dict(GROUPS)[r['范围']] and m['i'] in dict(BATCH)[r['批次']] and METHODS[m['arm']]==r['方法']]
        assert int(r['试验数'])==len(g)
        for k,c in FLAGS.items():assert sum(m[k] for m in g)==int(r[c+'数'])
        for k,c in NUM.items():
            vals=[m[k] for m in g if m[k]!=None]
            assert equal(mean(vals) if vals else None,r[c]),(c,r['范围'])
        for k,c in COUNTS.items():
            vals=[m[k] for m in g if m[k]!=None]
            assert equal(sum(vals) if vals else None,r[c+'合计'])
    arm_by={v:k for k,v in METHODS.items()}
    tested=set()
    for r in pairs:
        key=(r['场景'],int(r['编号']));a=arm_by[r['基准']];b=arm_by[r['对照']]
        x,y=groups[key][a],groups[key][b]
        assert ARMS.index(a)<ARMS.index(b)
        tested.add((key,a,b))
        for k,c in {**NUM,**FLAGS}.items():
            value=y[k]-x[k] if x[k]!=None and y[k]!=None else None
            assert equal(value,r['差值_'+c])
    assert len(tested)==180
    rec=rows('等效复用逐包核验.csv')
    assert len(rec)==27 and all(v['逐包复算一致']=='1' and v['低速触发']=='0' for v in rec)
    print('Reconciled 180 records, 117 aggregate rows, 180 pairs',flush=True)
    return files
def main():
    runs=audit()
    if '--data' in sys.argv:return
    wb=D/'outputs/qp1218/三章六种子最终对照.xlsx'
    with zipfile.ZipFile(wb) as arc:
        assert arc.testzip()==None
        for file in arc.namelist():
            if re.match(r'xl/worksheets/sheet\d+.xml$',file):
                assert not re.search(rb'<c [^>]* t="e"',arc.read(file)),file
    dest=D/'evidence.json';files=[f for f in D.iterdir() if f.is_file() and f!=dest]
    files+=[wb,*[f for f in R.iterdir() if f.is_file()],D/'workbook_tools/build.mjs',D/'workbook_tools/verify.py']
    for file in files:
        if file.suffix=='.csv':
            with file.open(encoding='utf-8-sig',newline='') as h:
                keys,*data=csv.reader(h)
                assert data and len(keys)==len(set(keys)) and all(len(r)==len(keys) for r in data),file
        if file.suffix=='.md':
            for ref in re.findall(r'\]\(([^)]+)\)',file.read_text(encoding='utf-8-sig')):
                if ref=='evidence.json' and '--record' in sys.argv:continue
                assert (file.parent/ref.split('#')[0]).is_file(),(file,ref)
    evidence=dict(cases=runs,artifacts={str(f.relative_to(D)):sha(f) for f in files})
    if '--record' in sys.argv:
        with dest.open('x',encoding='utf8') as f:json.dump(evidence,f,ensure_ascii=False,sort_keys=True,indent=2)
    assert read(dest)==evidence
    print('Release verified',len(runs),len(files))
if __name__=='__main__':main()
