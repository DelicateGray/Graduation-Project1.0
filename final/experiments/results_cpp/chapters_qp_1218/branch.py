"""Materialise the reviewed tracking-only patch without changing the frozen tree."""
import sys,os,json,subprocess,hashlib,difflib,shutil
from pathlib import Path
D=Path(__file__).resolve().parent
H=D.parent/'mgs_lateral_6seed'
Q=D.parent/'mpc_fair_1218'
P=D.parent/'p2_matrix_1216'
R=D/'branch'
EXE=R/'rp_sim_runner.exe'
def read(p):return json.loads(Path(p).read_text(encoding='utf-8-sig'))
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def save_once(p,obj):
    if not p.exists():
        with p.open('x',encoding='utf8') as h:json.dump(obj,h,ensure_ascii=False,indent=2)
    assert obj==read(p),p
def make():
    assert __debug__
    cand=Q/'candidate';meta=read(cand/'verification.json');prior=read(Q/'evidence.json')
    for k in ('candidate/verification.json','recheck/fair.exe','recheck/build.json','fair.exe','experiment.json'):
        assert sha(Q/k)==prior['artifacts'][str(Path(k))]
    assert all(sha(cand/k)==v for k,v in meta['files_sha256'].items())
    p2=read(P/'manifest.json')
    assert all(sha(P/'frozen'/k)==h for k,h in p2['sources'].items())
    cmd=meta['command']
    assert sha(cmd[0])==meta['compiler_sha256']
    R.mkdir(exist_ok=True)
    for k in ('mpc_controller.cpp','tracking_qp.diff'):
        if not (R/k).exists():shutil.copyfile(cand/k,R/k)
        assert sha(R/k)==sha(cand/k)
    obj=R/'mpc_controller.obj'
    if not obj.exists():
        env=dict(os.environ,PATH=str(Path(cmd[0]).parent)+os.pathsep+os.environ['PATH'],TMP=str(R),TEMP=str(R))
        subprocess.run(cmd,cwd=R,env=env,check=True)
    assert sha(obj)==sha(cand/obj.name)
    link=read(Q/'recheck/build.json')['cmd']
    assert str(cand/obj.name) in link and Path(link[-1])==Q/'recheck/fair.exe'
    # Keep the exact linked binary for which all eight regression records exist.
    if not EXE.exists():shutil.copyfile(Q/'recheck/fair.exe',EXE)
    assert sha(EXE)==sha(Q/'recheck/fair.exe')
    card=dict(compile=cmd,link_provenance=link,cc=meta['compiler_sha256'],object=sha(obj),controller=sha(R/'mpc_controller.cpp'),
              patch=sha(R/'tracking_qp.diff'),runner=sha(EXE),base=sha(P/'manifest.json'),script=sha(__file__))
    save_once(R/'build.json',card)
    return card
if __name__=='__main__':print(make()['runner'])
