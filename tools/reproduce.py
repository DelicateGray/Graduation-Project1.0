"""Rebuild thesis comparison tables. Original files stay read-only. Run from any working directory."""
import json,sys,argparse,zipfile,tempfile,uuid
from pathlib import Path
if not __debug__:raise RuntimeError('Assertions required')
import measure as m,report_tables as t
root=Path(__file__).resolve().parents[1]
def save(path,obj):
    with path.open('x',encoding='utf8') as h:json.dump(obj,h,ensure_ascii=False,default=m.asjson,allow_nan=False)
def main():
    p=argparse.ArgumentParser(description=__doc__)
    choice=p.add_mutually_exclusive_group()
    choice.add_argument('--raw',action='store_true',help='Independently remeasure all 180 closed loops in evidence/CarSim180.zip')
    choice.add_argument('--batch',type=Path,help='Process a NEW complete work/replays/<id> generated with --all --simulate')
    args=p.parse_args()
    dest=root/'work/tables'/uuid.uuid4().hex[:10]
    dest.mkdir(parents=True)
    print('Writing',dest,flush=True)
    m.OUTPUT=dest
    stamps={q['用例']:q['归档指纹'] for q in m.rows(m.D/'对照来源索引.csv')}
    assert len(stamps)==len(m.INDEX)==len(m.CASES)==180
    assert m.sha(m.D/'index.json')==m.HEAD['index'] and m.sha(m.D/'cases.json')==m.HEAD['cases']
    if args.raw or args.batch:
        m.ROOT=dest/'audit';m.ROOT.mkdir()
    if args.raw:
        with zipfile.ZipFile(root/'evidence/CarSim180.zip') as z,tempfile.TemporaryDirectory(dir=str(root/'work')) as temp:
            assert len(z.namelist())==len(set(z.namelist()))==5044
            for k in ('runner','instrumented','history_runner','original_runner'):
                sig=m.HEAD[k]
                f=Path(temp)/(sig+'.exe')
                f.write_bytes(z.read('runners/'+sig+'.exe'))
                assert m.sha(f)==sig
                m.RUNNERS[sig]=f
            for n,q in enumerate(m.INDEX,1):
                name=q['case']
                with tempfile.TemporaryDirectory(dir=temp) as one:
                    d=Path(one)
                    (d/'verified.json').write_bytes(z.read(name+'/verified.json'))
                    assert m.sha(d/'verified.json')==stamps[name]
                    for f in m.load(d/'verified.json')['files']:
                        path=d/f
                        assert d.resolve() in path.resolve().parents
                        path.parent.mkdir(exist_ok=True,parents=True)
                        with path.open('xb') as h:h.write(z.read(name+'/'+f))
                    m.LOCATIONS[name]=d
                    info=m.extract(q)
                    assert info==m.load(m.D/'audit'/(name+'.json')),name
                    save(m.cached(q),info)
                if n%20==0:print(n,'verified from raw traces',flush=True)
    elif args.batch:
        from run import choose
        m.FRESH=True
        t.SRC['rerun']='本机重新运行'
        sigs=set()
        for q in m.INDEX:
            name=q['case']
            d=(args.batch/name).resolve()
            if not (d/'verified.json').is_file():raise FileNotFoundError(d/'verified.json')
            stamp=m.load(d/'verified.json')
            sig=stamp['runner'];sigs.add(sig)
            assert len(sigs)==1
            packaged=root/'runtime/rp_sim_runner.exe'
            m.RUNNERS[sig]=choose(not (packaged.is_file() and m.sha(packaged)==sig))
            q.update(source='rerun',path=str(d),reuse=False)
            q.pop('archive_sha256',None)
            m.LOCATIONS[name]=d
            stamps[name]=m.sha(d/'verified.json')
            save(m.cached(q),m.extract(q))
    for q in m.INDEX:
        assert m.load(m.cached(q))['stamp']==stamps[q['case']]
    t.VERIFIED.update(stamps)
    t.compile_data()
    if not args.batch:
        files=list(dest.glob('*.csv'))
        assert len(files)==10
        for f in files:
            assert m.sha(f)==m.sha(m.D/f.name),f
        print('All 10 regenerated CSV files byte-identical. 180 trials, 180 paired comparisons.')
    else:print('New tables only. They do not replace the published results.')
if __name__=='__main__':main()

