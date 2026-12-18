"""Controlled sensitivity check, never builds the production source or changes the UI."""
from simulate import *
def build():
    tree=OUT/'drift_src'
    shutil.copytree(OUT/'before'/'cpp_port',tree,dirs_exist_ok=True)
    shutil.copytree(ROOT/'cpp_port'/'sim',tree/'sim',dirs_exist_ok=True)
    for name in ('CMakePresets.json','CMakeLists.txt'):
        shutil.copy2(ROOT/'cpp_port'/name,tree/name)
    p=tree/'src/mpc_controller.cpp'
    s=p.read_text(encoding='utf8')
    orig='std::abs(p_all[k*NP + 4*i + 1] - a.y) > .05'
    assert s.count(orig)==1
    p.write_text(s.replace(orig,orig[:-3]+'.10'),encoding='utf8')
    bd=ROOT/'out/build/ci_br_s_diag'
    gen=ROOT/'MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius'
    subprocess.run(['cmake','--preset','ch4-ci-tail','-S',tree,'-B',bd,'-DACADOS_GEN_DIR='+gen.as_posix()],check=True)
    subprocess.run(['cmake','--build',bd,'--parallel','5','--target','rp_sim_runner'],check=True)
    assert not (PROG/'drift.exe').exists()
    shutil.copyfile(bd/'rp_sim_runner.exe',PROG/'drift.exe')
if __name__=='__main__':build()
