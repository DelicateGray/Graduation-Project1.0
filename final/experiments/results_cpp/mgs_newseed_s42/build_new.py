"""Extend only run enumeration in a private MGS CarSim launcher."""
import hashlib, json, os, subprocess
from pathlib import Path
D=Path(__file__).resolve().parent
R=D/'runner'
A=D.parent/'mgs_hd_causal_v1_s42'/'runner'
P=D.parent/'p2_matrix_1216'
B=D.parents[1]/'out/build/s1_s5_stages_np40'
S=P/'frozen/cpp_port/sim/scenarios'
ids=[10000+int(hashlib.sha256(('MGS-20261217-holdout-%02d'%i).encode()).hexdigest(),16)%80000 for i in [1,2,3]]
exe=R/'rp_sim_runner.exe'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def build():
    assert __debug__ and not exe.exists()
    R.mkdir(exist_ok=True)
    m=json.loads((A/'build_manifest.json').read_text())
    orig=m['commands'][0]
    cc=Path(orig[0])
    expected={Path(p).name:h for p,h in m['sha256'].items()}
    assert sha(B/'rp_sim_runner.exe')=='ffcc049761a993906e96453ab782d50c60fac5da2ece44fc2134ac22253cd652'
    objs={Path(n).name:B/n for n in (B/'CMakeFiles/rp_sim_runner.dir/objects1.rsp').read_text().split() if '/apps/' not in n}
    objs['librisk_planner.a']=B/'librisk_planner.a'
    sources=[cc,*objs.values(),A/'rp_sim_runner.cpp',*A.glob('*.hpp'),*[Path(n) for n in orig if n.endswith('.lib')]]
    for p in sources:assert any(Path(key).name==p.name and sha(p)==h for key,h in m['sha256'].items()),p
    assert len(objs)==8
    rep={}
    changes=[]
    for name,lines in [('scenario_engine.cpp',[286,394]),('v2_scenarios.cpp',[322])]:
        src=S/name
        data=src.read_bytes().splitlines(keepends=True)
        for line in lines:
            v='r' if line!=322 else 'seed'
            enum=','.join(map(str,[1,2,3,*ids]))
            before='for (int r = 1; r <= 3; ++r)' if v=='r' else 'for (int seed = 1; seed <= (suite == "v2base" ? 5 : 3); ++seed)'
            after='for (int r : {'+enum+'})' if v=='r' else 'for (int seed : {1,2,3,4,5,'+','.join(map(str,ids))+'})'
            if v=='seed':after+=' { if (suite=="v2base" ? seed>5 : (seed==4 || seed==5)) continue;'
            if v=='seed':before+=' {'
            assert before.encode() in data[line-1],(line,data[line-1])
            data[line-1]=data[line-1].replace(before.encode(),after.encode())
            changes.append(dict(file=name,line=line,before=before,after=after))
        (R/name).write_bytes(b''.join(data))
        rep[name+'.obj']=R/name
        sources.extend([src,R/name])
    cmd=[str(cc),'-I'+str(S)]
    for n in orig[1:]:
        if n.startswith('p2_objects'):
            k=Path(n).name;n=str(rep.get(k,objs[k]))
        elif n=='rp_sim_runner.cpp':n=str(A/n)
        cmd.append(n)
    assert cmd[-1]==exe.name and len(rep)==2
    env=dict(os.environ,PATH=str(cc.parent)+os.pathsep+os.environ['PATH'],TMP=str(R),TEMP=str(R))
    subprocess.run(cmd,cwd=R,env=env,check=True)
    card=dict(run_ids=ids,cmd=cmd,changes=changes,inputs={str(p):sha(p) for p in [*sources,Path(__file__).resolve(),A/'build_manifest.json']},runner=sha(exe))
    (R/'build.json').write_text(json.dumps(card,indent=2))
    print(ids,sha(exe))
if __name__=='__main__':build()
