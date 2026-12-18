"""Same C++ as stable except one local line disabling speed moderation. Isolated build."""
from simulate import *
def build():
    tree=OUT/'nopace_src'
    for k in ('src','include','tests','apps','sim'):
        shutil.copytree(ROOT/'cpp_port'/k,tree/k,dirs_exist_ok=True)
    for name in ('CMakePresets.json','CMakeLists.txt'):
        shutil.copy2(ROOT/'cpp_port'/name,tree/name)
    p=tree/'src/mpc_controller.cpp'
    s=p.read_text(encoding='utf8')
    orig='const double pace = LeadBrakeSupervisor::pass_pacing(demand, obs.ego, N * Ts);'
    assert s.count(orig)==1
    p.write_text(s.replace(orig,'const double pace = 0.;'),encoding='utf8')
    bd=ROOT/'out/build/ci_br_nopace'
    gen=ROOT/'MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius'
    subprocess.run(['cmake','--preset','ch4-ci-tail','-S',tree,'-B',bd,'-DACADOS_GEN_DIR='+gen.as_posix()],check=True)
    subprocess.run(['cmake','--build',bd,'--parallel','5','--target','rp_sim_runner'],check=True)
    assert not (PROG/'nopace.exe').exists()
    shutil.copyfile(bd/'rp_sim_runner.exe',PROG/'nopace.exe')
if __name__=='__main__':build()
