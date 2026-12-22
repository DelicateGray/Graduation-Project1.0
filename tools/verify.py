"""Verify known files for the source, runtime or complete edition, without executing them."""
import argparse,hashlib,json,sys,csv,re
from pathlib import Path
root=Path(__file__).resolve().parents[1]
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda:f.read(2**20),b''):h.update(chunk)
    return h.hexdigest()
def read(p):return json.loads(p.read_text('utf-8-sig'))
def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group()
    g.add_argument('--source',action='store_true')
    g.add_argument('--runtime',action='store_true')
    a=p.parse_args()
    if not __debug__:raise RuntimeError('Enable assertions')
    card=read(root/'MANIFEST.json')
    assert card['version']==(root/'VERSION').read_text(encoding='utf-8-sig').strip()=='THESIS-1.0.1-D'
    edition=['source'] if a.source else ['source','runtime'] if a.runtime else ['source','runtime','evidence']
    missing=[];checked=0
    for k,r in card['files'].items():
        if r['layer'] not in edition:continue
        file=(root/k).resolve()
        assert root in file.parents
        if not file.is_file() or file.stat().st_size!=r['bytes'] or digest(file)!=r['sha256']:missing.append(k)
        checked+=1
    if missing:raise SystemExit('Missing or changed %d files:\n%s'%(len(missing),'\n'.join(missing[:20])))
    e=root/'final/experiments';r=e/'results_cpp';d=r/'chapters_qp_1218'
    for a1,b1 in [('src/mpc_controller.cpp','chapters_qp_1218/branch/mpc_controller.cpp'),
                  ('apps/mgs_packet.hpp','mgs_hd_causal_v1_s42/runner/mgs_packet.hpp'),
                  ('apps/mgs_pipe.hpp','mgs_hd_causal_v1_s42/runner/mgs_pipe.hpp'),
                  ('sim/scenarios/scenario_engine.cpp','mgs_newseed_s42/runner/scenario_engine.cpp'),
                  ('sim/scenarios/v2_scenarios.cpp','mgs_newseed_s42/runner/v2_scenarios.cpp')]:
        assert digest(e/'cpp_port'/a1)==digest(r/b1),a1
    hdr=read(d/'manifest.json')
    # The archived runner source contains two developer-machine defaults.
    # Resolve its prefix from the *record* as text. Never open a historical path.
    old=read(r/'p2_matrix_1216/manifest.json')['template'].replace('\\','/').rsplit('/',1)[0].encode('ascii')+b'/'
    prior=(r/'mgs_hd_causal_v1_s42/runner/rp_sim_runner.cpp').read_bytes()
    assert prior.count(old)==2
    assert (e/'cpp_port/apps/rp_sim_runner.cpp').read_bytes()==prior.replace(old+b'results_cpp',b'../../work/native').replace(old,b'')
    assert not any((root/n).is_symlink() for n in card['files'] if card['files'][n]['layer'] in edition)
    assert hdr['index']==digest(d/'index.json') and hdr['cases']==digest(d/'cases.json')
    allcases=read(d/'cases.json'); idx=read(d/'index.json')
    assert len(allcases)==len(idx)==180
    for i in range(0,180,3):
        triplet=idx[i:i+3]
        assert [q['arm'] for q in triplet]==hdr['arms']
        for q in triplet:
            cfg=allcases[q['case']]
            assert not cfg['scheduled_oracle'] and not cfg['oracle_fill']
            assert cfg['method']==q['arm'] and cfg['seed']==triplet[0]['seed']==q['seed']
            assert cfg['actors']==allcases[triplet[0]['case']]['actors']
            assert (cfg['mpc_sample_time_s'],cfg['mpc_intervals'])==(.025,50)
    with (d/'三章逐次明细.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    assert len(rows)==180 and {x['用例名'] for x in rows}==set(allcases)
    assert [sum(int(x['成功']) for x in rows if allcases[x['用例名']]['method']==m) for m in hdr['arms']]==[43,53,60]
    if 'runtime' in edition:
        from portable import templates
        templates()
        assert old not in (root/'runtime/rp_sim_runner.exe').read_bytes()
        assert digest(d/'branch/rp_sim_runner.exe')==hdr['runner']
        run=root/'MGS-Traj-HighD/runs/hd_causal_v1_s42'
        assert digest(run/'logs/pred/best_state.pt')==hdr['model']
        assert digest(run/'cache/pred/norm_stats.json')==hdr['stats']
    print(card['version'],'+'.join(edition),checked,'files OK, 180 archived baseline cases, original success counts 43 / 53 / 60.')
if __name__=='__main__':main()

