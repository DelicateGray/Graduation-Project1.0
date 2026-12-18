"""Final read-only audit of the new six-channel joint comparison and P2 baseline."""
from pathlib import Path
import json,csv,hashlib,re
D=Path(__file__).resolve().parent
def data(p):return json.loads(p.read_text('utf-8-sig'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    if not __debug__:raise ValueError('assertions required')
    p=D.parent/'p2_matrix_1216'
    checks=data(p/'run_evidence.json')['files_sha256']
    for f,v in checks.items():assert sha(p/f)==v,f
    print('P2 verified hashes',len(checks),flush=True)
    a=data(D/'manifest.json');b=data(D/'loop_audit.json')
    assert b['manifest_sha256']==sha(D/'manifest.json') and b['complete'] and a['gate']['verified']
    assert a['gate']==data(D/'offline/offline_pipe.json')
    assert a['gate']['alignment']==sha(D/'offline/alignment.json')
    assert a['launcher']==sha(D/'run_closed.py')
    assert a['runner']==sha(D/'runner/rp_sim_runner.exe')
    v=data(D/'forecast_manifest.json')
    assert v['manifest']==sha(D/'manifest.json') and v['script']==sha(D/'forecast_errors.py')
    for f,h in v['output'].items():assert sha(D/f)==h,f
    z=data(D/'forecast_delta_manifest.json')
    assert z['script']==sha(D/'forecast_delta.py')
    for f,h in z['output'].items():assert sha(D/f)==h,f
    stamps=list((D/'runs').rglob('verified.json'))
    assert len(stamps)==30 and set(a['seed_pairs'])=={data(f)['case'] for f in stamps}
    for f in stamps:
        s=data(f)
        assert sha(f)==v['input'][s['case']]['verified']
        assert s['checkpoint']==a['model'] and s['runner']==a['runner']
        assert s['service']==a['runtime']==sha(D/'stream.py')
        for rel,h in s['files'].items():assert sha(f.parent/rel)==h
    for f in D.glob('*.md'):
        for target in re.findall(r'\]\(([^)]+)\)',f.read_text('utf-8-sig')):
            assert (D/target.split('#')[0]).exists(),(f,target)
    print('All matched. New cases',len(stamps),'frames',sum(data(f)['control_steps'] for f in stamps))
if __name__=='__main__':main()
