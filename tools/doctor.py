"""Inspect project-local links and runtime paths. Never starts CarSim or the license manager."""
from pathlib import Path
import os,sys,hashlib,shutil,re,json,argparse
import portable
root=Path(__file__).resolve().parents[1]
exp=root/'final/experiments'
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--local',action='store_true',help='Only inspect local artifacts. Omit external product checks.')
    opt=p.parse_args()
    if not __debug__:raise RuntimeError('Python assertions must be enabled')
    from portable import META
    old=Path(META['simfile']['path'].replace('\\','/')).parent.parent.parent
    if os.name!='nt':
        old=Path(str(old).replace('\\','/'))
    former=[old,old.parent/'MGS-Traj-HighD',old.parent/'MGS-Traj2.0-main']
    deny=[str(s).replace('\\','/').lower().encode('ascii')+b'/' for s in former]
    cpp=exp/'cpp_port'; model=exp/'MCTS_risk-based-CBF_exp'
    files=[cpp/'CMakeLists.txt',cpp/'CMakePresets.json',model/'simfile.sim',model/'carsim_input/Run_all.par',root/'runtime/rp_sim_runner.exe']
    files+=list((root/'tools').glob('*.py'))
    for tree in (cpp/'src',cpp/'include',cpp/'apps',cpp/'sim',model/'c_generated_code_5obs_footprint_rotated_local_radius'):
        files.extend(f for f in tree.rglob('*') if f.suffix in ('.c','.cpp','.h','.hpp'))
    mgs=root/'MGS-Traj-HighD'
    for line in (mgs/'runs/hd_causal_v1_s42/evidence/source_train.sha256').read_text('utf-8-sig').splitlines():
        sig,name=line.split(maxsplit=1)
        assert hashlib.sha256((mgs/name).read_bytes()).hexdigest()==sig,name
        files.append(mgs/name)
    for folder,items in [('mgs_adaptive_s42','ablate policy projection run_adaptive'),('mgs_hd_causal_v1_s42','mgs_model stream run_closed compare_loops'),('p2_matrix_1216','matrix geometry_audit summarize'),('chapters_qp_1218','collect')]:
        files.extend(exp/'results_cpp'/folder/(n+'.py') for n in items.split())
    for f in files:
        assert f.is_file() and root in f.resolve().parents,f
        text=re.sub(rb'[\\/]+',b'/',f.read_bytes().lower())
        if any(path in text for path in deny):raise ValueError('Former root in active file: '+str(f))
    portable.templates()
    for name in ['acados','blasfeo','hpipm']:
        lib=root/'vendor/acados/lib'/(name+'.lib')
        env=json.loads((root/'docs/environment.json').read_text('utf-8-sig'))
        expected,=[v for k,v in env['external_sha256'].items() if k.replace('\\','/').split('/')[-1]==lib.name]
        assert portable.sha(lib.read_bytes())==expected
    print('Local path checks passed:',len(set(files)),'active files, model identity, CarSim templates and 3 static libraries.')
    if not opt.local:
        app,data=portable.check_environment()
        print('CarSim DLL matched. No live license probe.',app,data)
        tools=Path(os.getenv('THESIS_MINGW','C:/ProgramData/MATLAB/SupportPackages/R2020b/3P.instrset/mingw_w64.instrset/bin'))
        common=data/'Extensions/User_Tire/Common'
        for f in [tools/n for n in ('gcc.exe','g++.exe','mingw32-make.exe')]+[common/n for n in ('vs_get_api.c','vs_api.h','vs_deftypes.h')]:
            if not f.is_file():raise FileNotFoundError(f)
        assert shutil.which('cmake') and shutil.which('ctest')
        print('Build dependencies found:',tools,common)
if __name__=='__main__':main()

