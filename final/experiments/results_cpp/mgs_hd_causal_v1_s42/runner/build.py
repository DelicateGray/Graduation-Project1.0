"""Build only this runner's translation unit. Original P2 build stays read-only."""
import os
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
REF = ROOT / 'results_cpp/p2_matrix_1216'
P2 = ROOT / 'out/build/s1_s5_stages_np40'
CC = Path('C:/ProgramData/MATLAB/SupportPackages/R2020b/3P.instrset/mingw_w64.instrset/bin/g++.exe')
D = P2 / 'CMakeFiles/rp_sim_runner.dir'
FLAGS = ['-O3', '-DNDEBUG', '-std=c++1z', '-static', '-static-libgcc', '-static-libstdc++']


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def build():
    assert sha(P2/'rp_sim_runner.exe') == 'ffcc049761a993906e96453ab782d50c60fac5da2ece44fc2134ac22253cd652'
    assert sha(HERE/'mgs_packet.hpp') == sha(REF/'time_adapter/mgs_packet.hpp')
    obj = [P2/n for n in (D/'objects1.rsp').read_text().split() if '/apps/' not in n]
    lib = (D/'linkLibs.rsp').read_text().split()
    assert len(obj) == 7 and lib[0] == 'librisk_planner.a'
    obj.append(P2/lib[0])
    local = HERE/'p2_objects'
    local.mkdir(exist_ok=True)
    for src in obj:
        dst = local/src.name
        if not dst.exists():
            shutil.copyfile(src,dst)
        assert sha(src) == sha(dst)
    headers = REF/'frozen/cpp_port'
    assert sha(headers/'apps/rp_sim_runner.cpp') == sha(ROOT/'cpp_port/apps/rp_sim_runner.cpp')
    includes = ['-I'+str(headers/p) for p in ('src','sim','include')]
    includes += [i for i in (D/'includes_CXX.rsp').read_text().split() if '/cpp_port/' not in i]
    env = dict(os.environ,PATH=str(CC.parent)+os.pathsep+os.environ['PATH'],TMP=str(HERE),TEMP=str(HERE))
    commands = []
    for stem in ('rp_sim_runner','offline_check'):
        if not (HERE/(stem+'.cpp')).is_file():
            continue
        cmd = [str(CC),*FLAGS,*includes,stem+'.cpp',*[str(Path('p2_objects')/p.name) for p in obj],
               *lib[1:],'-o',stem+'.exe']
        subprocess.run(cmd,cwd=HERE,env=env,check=True)
        commands.append(cmd)
    files = [*HERE.glob('*.cpp'),*HERE.glob('*.hpp'),*HERE.glob('*.exe'),*local.glob('*'),
             *[Path(s) for s in lib if s.endswith('.lib')],CC,P2/'rp_sim_runner.exe',
             headers/'apps/rp_sim_runner.cpp',HERE/'build.py']
    info = dict(headers=str(headers),p2_build=str(P2),commands=commands,
                sha256={str(p):sha(p) for p in files})
    (HERE/'build_manifest.json').write_text(json.dumps(info,indent=2),encoding='utf-8')
    print('runner sha256',sha(HERE/'rp_sim_runner.exe'))


if __name__=='__main__':
    build()
