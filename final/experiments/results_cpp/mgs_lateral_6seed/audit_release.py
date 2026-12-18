"""Verify all primary and supplementary archived records and reconcile final tables. No solver invocation."""
import sys,json,hashlib,csv,re,zipfile,xml.etree.ElementTree as XML
from pathlib import Path
from statistics import mean
from collect import D,HEAD,P,A,INDEX,CASES,ROOT,SC,ARMS,METHODS,sha,load,rows,cached,SELF
def provenance():
    p2=load(P/'manifest.json');old=load(P/'run_evidence.json')
    assert p2['runner_sha256']==sha(Path(p2['runner']))==HEAD['p2']
    for name,h in p2['sources'].items():assert sha(P/'frozen'/name)==h
    for rel,h in old['files_sha256'].items():assert sha(P/rel)==h,rel
    for k,v in p2['car_inputs'].items():assert sha(Path(v['path']))==v['sha256'],k
    N=D.parent/'mgs_newseed_s42'
    build=load(N/'runner/build.json')
    assert sha(N/'runner/rp_sim_runner.exe')==build['runner']==HEAD['runner']
    assert all(sha(Path(k))==h for k,h in build['inputs'].items())
    k=D.parent/'mgs_adaptive_s42'
    for name,code in [('policy','policy.py'),('adapter','ablate.py'),('projection','projection.py')]:assert sha(k/code)==HEAD[name]
    h=P.parents[3]/'MGS-Traj-HighD/runs/hd_causal_v1_s42'
    assert sha(A/'stream.py')==HEAD['service']
    assert sha(h/'logs/pred/best_state.pt')==HEAD['model']
    assert sha(h/'cache/pred/norm_stats.json')==HEAD['stats']
    assert sha(D/'index.json')==HEAD['index'] and sha(D/'cases.json')==HEAD['cases']
    assert sha(D/'run_six.py')==HEAD['launcher']
    print('P2 source/input/original archive and MGS fingerprints OK',len(p2['sources']),len(old['files_sha256']),flush=True)
def attest():
    provenance()
    if '--baseline' in sys.argv:return
    stamps={};points=[];groups={}
    for r in INDEX:
        p=Path(r['path']);f=p/'verified.json';v=load(f);q=load(cached(r));m=q['metrics']
        assert sha(f)==q['stamp'] and q['collector']==SELF
        if r['reuse']:assert sha(f)==r['archive_sha256']
        assert all(sha(p/k)==h for k,h in v['files'].items())
        assert load(p/'scenario.json')==CASES[r['case']]
        assert m['success']==v['success'] and m['seed']==r['seed']==v['seed'] and v['modes'][2]==0
        assert m['name']==r['case'] and m['duration_s']==m['t_end'] and m['frames']==int(40*m['t_end'])+1
        assert m['p12_error']<1e-7 and m['obb_error_mm']<.3
        assert r['arm'] not in groups.setdefault((r['scene'],r['seed']),set())
        groups[r['scene'],r['seed']].add(r['arm'])
        stamps[r['case']]=sha(f);points.append(m)
    assert len(groups)==60 and all(s==set(ARMS) for s in groups.values()) and len(stamps)==180
    assert sum(q['source']=='equivalent' for q in INDEX)==27 and sum(q['source']=='direct' for q in INDEX)==36
    refs=load(D/'prediction_controls/index.json')['jobs']
    assert len(refs)==12 and sum(q['old'] for q in refs)==3
    for r in refs:
        p=Path(r['path']);f=p/'verified.json';v=load(f);checks=v.get('files',v.get('hashes'))
        assert all(sha(p/n)==h for n,h in checks.items())
        stamps[r['label']+'_'+r['desc']['case']]=sha(f)
    print('Primary 180/180, reference 12/12 verified',flush=True)
    details=rows(D/'三章逐次明细.csv');g=rows(D/'分层指标及离散度.csv');paired=rows(D/'同种子逐对差值.csv')
    assert len(details)==len(paired)==180 and len(g)==117
    for m,r in zip(points,details):
        assert r['用例名']==m['case']
        for k,l in [('min_gap_m','最小净距_m'),('min_ttc_s','最低TTC_s'),('tet_s','TET_s'),('v_mean_kmh','均速_kmh'),('jerk_rms','纵向加加速度RMS_mps3')]:assert float(r[l])==m[k]
    for s in ['全部',*SC]:
        for a in ARMS:
            sel=[r for r in points if r['arm']==a and s in ('全部',r['scene'])]
            agg,=[r for r in g if r['方法']==METHODS[a] and r['批次']=='全部六组' and r['范围']==s]
            assert len(sel)==int(agg['试验数']) and sum(z['success'] for z in sel)==int(agg['成功数'])
            for k,l in [('min_gap_m','最小净距_m'),('min_ttc_s','最低TTC_s'),('tet_s','TET_s'),('v_mean_kmh','均速_kmh'),('jerk_rms','纵向加加速度RMS_mps3')]:
                assert abs(mean(z[k] for z in sel)-float(agg[l]))<1e-10
    if '--data' in sys.argv:return
    for f in D.glob('*.csv'):
        with f.open(encoding='utf-8-sig',newline='') as z:
            names,*rr=csv.reader(z)
        assert rr and len(set(names))==len(names) and all(len(r)==len(names) for r in rr),f
    for p in D.glob('*.md'):
        for ref in re.findall(r'\]\(([^)]+)\)',p.read_text(encoding='utf-8-sig')):
            assert (D/ref.split('#')[0]).is_file(),(p,ref)
    book=D/'三章六种子对照.xlsx'
    with zipfile.ZipFile(book) as z:
        assert z.testzip()==None
        for n in z.namelist():
            if re.fullmatch(r'xl/worksheets/sheet\d+.xml',n):
                tree=XML.fromstring(z.read(n))
                assert not any(x.get('t')=='e' for x in tree.iter() if x.tag.endswith('}c')),n
    files=[f for f in D.iterdir() if f.is_file() and f.name!='evidence.json' and not f.name.startswith('~$')]
    files.extend([D/'prediction_controls/index.json',D/'workbook_tools/build.mjs'])
    ev=dict(stamps=stamps,artifacts={f.relative_to(D).as_posix():sha(f) for f in files})
    if '--record' in sys.argv:
        with (D/'evidence.json').open('x',encoding='utf8') as f:json.dump(ev,f,ensure_ascii=False,indent=2,sort_keys=True)
    assert ev==load(D/'evidence.json')
    print('Release evidence verified',len(stamps),len(files))
if __name__=='__main__':attest()
