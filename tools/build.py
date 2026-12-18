"""Build the integrated Windows runner from source only. No historical CMake cache."""
from pathlib import Path
import argparse,os,subprocess,json,hashlib,shutil
root=Path(__file__).resolve().parents[1]
exp=root/'final/experiments'
def build():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mingw',type=Path,default=Path(os.getenv('THESIS_MINGW','C:/ProgramData/MATLAB/SupportPackages/R2020b/3P.instrset/mingw_w64.instrset/bin')))
    p.add_argument('--acados',type=Path,default=root/'vendor/acados')
    p.add_argument('--common',type=Path,default=Path(os.getenv('THESIS_CARSIM_DATA','G:/CarsimDocuments/CarSim2020.0_Data'))/'Extensions/User_Tire/Common')
    p.add_argument('--jobs',type=int,default=4)
    p.add_argument('--test',action='store_true',help='Also build the full CMake default target and run all registered tests')
    a=p.parse_args()
    env=os.environ.copy()
    env['PATH']=str(a.mingw.resolve())+os.pathsep+env['PATH']
    dst=root/'work/build'
    # Never let a relocated CMake cache redirect writes to the original project.
    cache=dst/'CMakeCache.txt'
    if cache.exists():
        entries=cache.read_text('utf8',errors='replace').splitlines()
        cm={s.split(':',1)[0]:s.split('=',1)[-1] for s in entries if '=' in s}
        if (Path(cm.get('CMAKE_HOME_DIRECTORY','')).resolve()!=(exp/'cpp_port').resolve() or
            Path(cm.get('CMAKE_CACHEFILE_DIR','')).resolve()!=dst.resolve()):
            import uuid
            dst.rename(root/'work'/('build_before_move_'+uuid.uuid4().hex[:8]))
    dst.mkdir(exist_ok=True,parents=True)
    env.update(TMP=str(dst),TEMP=str(dst))
    gen=exp/'MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius'
    for f in (a.mingw/'gcc.exe',a.mingw/'g++.exe',a.mingw/'mingw32-make.exe',a.acados/'lib/acados.lib',a.acados/'lib/blasfeo.lib',a.acados/'lib/hpipm.lib',a.common/'vs_get_api.c',a.common/'vs_api.h',a.common/'vs_deftypes.h',gen/'acados_solver_cbf_mpc_model.c'):
        if not f.exists():raise FileNotFoundError(f)
    commands=[['cmake','-G','MinGW Makefiles','-S',str(exp/'cpp_port'),'-B',str(dst),
        '-DCMAKE_BUILD_TYPE=Release','-DCMAKE_MAKE_PROGRAM='+str((a.mingw/'mingw32-make.exe').resolve()),
        '-DCMAKE_C_COMPILER='+str((a.mingw/'gcc.exe').resolve()),'-DCMAKE_CXX_COMPILER='+str((a.mingw/'g++.exe').resolve()),
        '-DACADOS_GEN_DIR='+str(gen),'-DACADOS_ROOT='+str(a.acados.resolve()),'-DCARSIM_COMMON_DIR='+str(a.common.resolve())],
        ['cmake','--build',str(dst),'--target','rp_sim_runner','--parallel',str(a.jobs)]]
    if a.test:
        commands[0].append('-DPython3_EXECUTABLE='+os.path.abspath(os.sys.executable))
        commands.extend([['cmake','--build',str(dst),'--parallel',str(a.jobs)],
                         ['ctest','--test-dir',str(dst),'--output-on-failure','--no-tests=error']])
    for c in commands:subprocess.run(c,cwd=root,env=env,check=True)
    exe=dst/'rp_sim_runner.exe'
    stamp=dict(commands=commands,runner=hashlib.sha256(exe.read_bytes()).hexdigest(),source_dir=str(exp/'cpp_port'))
    (dst/'rebuild.json').write_text(json.dumps(stamp,indent=2),encoding='utf-8')
    print('Built',exe,stamp['runner'])
if __name__=='__main__':build()

