"""Compare newly simulated cases with corresponding frozen runs without replacing them."""
from pathlib import Path
import argparse,csv,json,hashlib,io,zipfile,uuid,math,collections
root=Path(__file__).resolve().parents[1]
d=root/'final/experiments/results_cpp/chapters_qp_1218'
def read(f):return json.loads(f.read_text('utf-8-sig'))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def table(data):return list(csv.DictReader(io.StringIO(data.decode('utf-8-sig'))))
def compare(folder,z,cases):
    name=folder.name
    def original(k):return z.read(name+'/'+k)
    v=read(folder/'verified.json')
    old=json.loads(original('verified.json'))
    assert read(folder/'scenario.json')==cases[name]==json.loads(original('scenario.json'))
    assert v['case']==old['case']==name and v['seed']==old['seed']==cases[name]['seed']
    assert v['modes'][2]==0 and v['intervention']=='lateral_only'
    assert all(v[k]==old[k] for k in ('checkpoint','adapter','policy','projection','service'))
    assert all(sha(folder/f)==h for f,h in v['files'].items())
    path='traj/'+name+'.csv'
    ref=table(original(path));new=table((folder/path).read_bytes())
    assert len(ref)==len(new)==v['control_steps']==old['control_steps']
    fields=set(ref[0])|set(new[0])
    changed=collections.Counter()
    for a,b in zip(new,ref):
        for k in fields-{'solve_ms','t_ctrl_ms'}:
            if a.get(k)!=b.get(k):changed[k]+=1
    fn='metrics_ch5kernel_carsim.csv'
    ar,=table(original(fn));br,=table((folder/fn).read_bytes())
    others=[k for k in ar if ar[k]!=br.get(k) and k!='wall_s' and '_ms_' not in k and not k.startswith('ctrl_over_')]
    core=('success','collision_obb','offroad','stopped_early','fault_stop_frames','min_gap_m','min_ttc_s','tet_s','v_mean_kmh','jerk_rms','ay_max','delta_max_deg')
    diff=[k for k in core if ar[k]!=br[k]]
    check_paths=[]
    for k in ('simfile.sim','Run_all.par'):
        inp=(folder/'carsim_tmp'/name/k).read_bytes().decode('latin1')
        check_paths.extend([line.split(' ',1)[1].strip() for line in inp.splitlines() if line.startswith(('SIMULINK_MODEL_FILE ','INPUT '))])
    assert len(check_paths)==2 and all(root in Path(x).resolve().parents and Path(x).is_file() for x in check_paths),check_paths
    return dict(case=name,run_id=v['run_id'],arm=cases[name]['method'],seed=v['seed'],frames=len(ref),success=v['success'],
                collision=v['collision'],gap_m=v['gap_m'],ttc_s=v['ttc_s'],modes=v['modes'],core_differences=diff,
                metric_differences=others,trace_differences=dict(changed),runner=v['runner'])
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('--sample',action='store_true',help='Require all 30 matched runs from run.py --sample')
    a=p.parse_args()
    if not __debug__:raise RuntimeError('Assertions required')
    batch=a.folder.resolve()
    cases=read(d/'cases.json');head=read(d/'manifest.json')
    paths=sorted(x.parent for x in batch.glob('*/verified.json'))
    if (batch/'verified.json').is_file():paths=[batch]
    if not paths:raise FileNotFoundError('No completed runs: '+str(batch))
    have={p.name for p in paths}
    if a.sample:
        pick={s:head['ids'][i%6] for i,s in enumerate(head['scenes'])}
        assert have=={q['case'] for q in read(d/'index.json') if pick[q['scene']]==q['run_id']}
    with zipfile.ZipFile(root/'evidence/CarSim180.zip') as z:
        rows=[compare(f,z,cases) for f in paths]
    stats=dict(cases=len(rows),frames=sum(r['frames'] for r in rows),core_exact=sum(not r['core_differences'] for r in rows),
        metrics_except_timing_exact=sum(not r['metric_differences'] for r in rows),traces_except_timing_exact=sum(not r['trace_differences'] for r in rows),
        success_by_arm={a:sum(r['success'] for r in rows if r['arm']==a) for a in head['arms']})
    out=root/'work/comparison'/uuid.uuid4().hex[:10]
    out.mkdir(parents=True)
    (out/'comparison.json').write_text(json.dumps(dict(summary=stats,records=rows),indent=2),encoding='utf8')
    print(out,stats)
    if stats['core_exact']!=len(rows):raise SystemExit('Primary metric differences, consult comparison.json')
if __name__=='__main__':main()

