"""Link the clean candidate separately. Repeat four scenarios on both control paths."""
from build import *
R=D/'recheck'
def swap(s,a,b):
    assert s.count(a)==1
    return s.replace(a,b)
def main():
    checks()
    assert not (R/'experiment.json').exists()
    R.mkdir(exist_ok=True)
    src=D/'candidate'
    assert all(sha(src/path)==h for path,h in read(src/'verification.json')['files_sha256'].items())
    assert 'FAIR_ARM' not in (src/'mpc_controller.cpp').read_text('utf8')
    cmd=read(D/'build.json')['cmd']
    cmd[cmd.index(str(D/'mpc_controller.cpp'))]=str(src/'mpc_controller.obj')
    cmd[-1]=str(R/'fair.exe')
    cc=Path(cmd[0])
    env=dict(os.environ,PATH=str(cc.parent)+os.pathsep+os.environ['PATH'],TMP=str(R),TEMP=str(R))
    subprocess.run(cmd,cwd=R,env=env,check=True)
    s=(D/'factor/run.py').read_text('utf8')
    s=swap(s,"    for i in ids:\n        for s in SC:\n            for arm in ('D','C'):add(s,i,arm)\n    add('CI-7',1,'V')\n    add('CI-7',1,'J')\n    assert len(jobs)==50", """    for s in SC:
        for arm in ('F','J'):add(s,1,arm)
    assert len(jobs)==8""")
    (R/'run.py').write_bytes(s.encode())
    files=[__file__,D/'factor/run.py',D/'build.json',src/'verification.json',src/'mpc_controller.obj',R/'run.py',R/'fair.exe']
    (R/'build.json').write_text(json.dumps(dict(cmd=cmd,hashes={str(f):sha(f) for f in files}),indent=2))
    print('Built',sha(R/'fair.exe'))
if __name__=='__main__':main()
