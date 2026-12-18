"""Release checks, including clean-object regression. Does not invoke any simulation or rewrite the inputs."""
from build import D,sha,checks,read
from pathlib import Path
import sys,re,csv,json
sys.path.insert(0,str(D.parent/'mgs_lateral_6seed'))
import audit_release as audit
from collect import geo,rows
def verify(record):
    checks();audit.provenance()
    final={}
    for folder in (D,D/'factor',D/'budget',D/'recheck'):
        card=read(folder/'experiment.json')
        assert card['build']==sha(folder/'build.json') and card['code']==sha(folder/'run.py')
        assert all(sha(k)==h for k,h in read(folder/'build.json')['hashes'].items())
        for j in card['jobs']:
            if folder==D/'factor' and j['arm']=='V':continue # incomplete diagnostic never used
            p=Path(j['path'])
            v=read(p/'verified.json')
            assert v['runner']==sha(folder/'fair.exe') and v['checkpoint']==card['original']['model'] and v['launcher']==card['code']
            assert v['modes'][2]==0 and v['invalid_cv']==0 and v['control_steps']==1+round(40*read(p/'scenario.json')['duration_s'])
            assert read(p/'command.json')['env']['FAIR_ARM']==j['arm']==v['arm']
            assert all(sha(p/f)==h for f,h in v['files'].items())
            assert sha(Path(j['base'])/'verified.json')==j['archive']
            final[str(p.relative_to(D))]=sha(p/'verified.json')
    assert len(final)==134
    candidate=D/'candidate'
    assert all(sha(candidate/k)==h for k,h in read(candidate/'verification.json')['files_sha256'].items())
    results=[]
    for j in read(D/'recheck/experiment.json')['jobs']:
        p=Path(j['path']);q=D/p.relative_to(D/'recheck')
        assert read(p/'scenario.json')==read(q/'scenario.json')
        assert geo.history_hashes(geo.read_trace(p))==geo.history_hashes(geo.read_trace(q))
        def calls(d):return [l for l in (d/'run.log').read_text(errors='replace').splitlines() if l.startswith('[RP_QP]')]
        assert calls(p)==calls(q)
        v=read(p/'verified.json');o=read(q/'verified.json')
        assert all(v[k]==o[k] for k in ['success','seed','gap_m','ttc_s','modes','collision'])
        for n in ['mgs_p2.csv','neural_xy.npy','mode.npy']:assert sha(p/n)==sha(q/n)
        results.append(dict(场景=j['scene'],编号=j['run_id'],实际种子=j['seed'],组=j['arm'],成功=v['success'],净距_m=v['gap_m'],最低TTC_s=v['ttc_s'],
            控制帧=v['control_steps'],原生调用=len(calls(p)),自车及周车轨迹一致=1,控制记录一致=1,预测回读一致=1,QP调用记录一致=1,回归目录=str(p)))
    assert len(results)==8
    dest=D/'候选补丁回归.csv'
    if record or '--preflight' in sys.argv:
        with dest.open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,list(results[0]));w.writeheader();w.writerows(results)
    assert rows(dest)==[{k:str(v) for k,v in r.items()} for r in results]
    print('134 closed-loop records validated, 8/8 clean patch regressions matched.')
    for f in D.glob('*.csv'):
        with f.open(encoding='utf-8-sig',newline='') as h:
            keys,*data=csv.reader(h)
        assert data and len(set(keys))==len(keys) and all(len(r)==len(keys) for r in data),f
    for folder in (D,candidate):
        for md in folder.glob('*.md'):
            for path in re.findall(r'\]\(([^)]+)\)',md.read_text(encoding='utf-8-sig')):
                if path.startswith('#'):continue
                if record and path=='evidence.json' and md.parent==D:continue
                assert (md.parent/path.split('#')[0]).is_file(),(md,path)
    for name,n in [('六方案逐次指标',144),('成对差异汇总',896),('配对成功模式',24),('逐组配对差值',192),('分场景与总体指标',42),('CBF与监督贡献分解',112),('与冻结结果复核',26),('首帧与上限诊断',11)]:
        assert len(rows(D/(name+'.csv')))==n,name
    evidence=D/'evidence.json'
    items={str(p.relative_to(D)):sha(p) for d in (D,D/'factor',D/'budget',D/'recheck',candidate) for p in d.iterdir() if p.is_file() and p!=evidence and not p.name.startswith('~$')}
    stamp=dict(records=final,artifacts=items)
    if '--preflight' in sys.argv:return
    if record:
        with evidence.open('x',encoding='utf8') as f:json.dump(stamp,f,sort_keys=True,indent=2,ensure_ascii=False)
    assert stamp==read(evidence)
    print('Archive verified',len(items),'artifacts')
if __name__=='__main__':verify('--record' in sys.argv)
