"""Build only an isolated NP40 controller translation unit and link the frozen library after it."""
from pathlib import Path
import subprocess,os,hashlib,json,difflib
D=Path(__file__).resolve().parent
P=D.parent/'p2_matrix_1216'
F=P/'frozen'
B=D.parent/'mgs_newseed_s42/runner'
C=F/'cpp_port/src/mpc_controller.cpp'
G=F/'MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius'
EXE=D/'fair.exe'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text('utf8'))
def checks():
    assert __debug__
    src=read(P/'manifest.json')
    assert all(sha(F/p)==h for p,h in src['sources'].items())
    assert sha(src['runner'])==src['runner_sha256']
    base=read(B/'build.json')
    assert all(sha(p)==h for p,h in base['inputs'].items())
    assert sha(B/'rp_sim_runner.exe')==base['runner']
    return base
def main():
    base=checks()
    assert not (D/'experiment.json').exists()
    src=C.read_text(encoding='utf8')
    def replace(a,b):
        nonlocal src
        assert src.count(a)==1,a
        src=src.replace(a,b)
    replace('// A sentinel', '''// Test-only arms, constant throughout each process.
bool arm(const char *name) {
    const char *value=std::getenv("FAIR_ARM");
    return value && !std::strcmp(value,name);
}
bool fair_tracking() {return arm("F") || arm("strict");}
// A sentinel''')
    replace('        d_ocp_qp_set_lg_mask','''        if (!preview && (arm("F") || arm("B") || arm("mask"))) lower[2]=0.;
        d_ocp_qp_set_lg_mask''')
    replace('// The exported SQP', '#include "diagnostics.inc"\n\n// The exported SQP')
    replace('    const double OFF = -1e9;', '''    if (arm("J") || arm("B")) {
        if (cfg_.controller_mask!=5) return false;
    } else if (arm("F") || arm("old") || arm("strict") || arm("partial") || arm("mask")) {
        if (cfg_.controller_mask!=1) return false;
    } else return false;
    const double OFF = -1e9;''')
    replace('    reset();\n    return true;', '''    reset();
    if (arm("F") || arm("partial") || arm("mask")) mask_inactive_barrier_sides(cap_,false);
    return true;''')
    replace('&& after_release && uses_k2_qp() &&','&& after_release && (uses_k2_qp() || fair_tracking()) &&')
    replace('const bool strict_qp = predictive_barrier_ || uses_k2_qp();','const bool strict_qp = predictive_barrier_ || uses_k2_qp() || fair_tracking();')
    replace('auto *ipm = uses_k2_qp() && lead_limit','auto *ipm = (uses_k2_qp() || fair_tracking()) && lead_limit')
    replace('int status = cbf_mpc_model_acados_solve(cap_);','''int status = cbf_mpc_model_acados_solve(cap_);
        audit_ipm(cap_,obs.t,attempt+1,status,resumed,refresh,demand.following,lead_limit);''')
    impl=D/'mpc_controller.cpp'
    impl.write_bytes(src.encode())
    (D/'fair.diff').write_bytes(''.join(difflib.unified_diff(C.read_text(encoding='utf8').splitlines(True),src.splitlines(True),'frozen/cpp_port/src/mpc_controller.cpp','mpc_controller.cpp')).encode())
    cmd=base['cmd'][:];cc=Path(cmd[0]);ac=Path('C:/Users/Lenovo/acados/include')
    cmd[1:1]=['-I'+str(x) for x in (G,ac,ac/'acados',ac/'blasfeo/include',ac/'hpipm/include')]
    lib=next(x for x in cmd if x.endswith('librisk_planner.a'))
    cmd.insert(cmd.index(lib),str(impl))
    cmd[-1]=str(EXE)
    env=dict(os.environ,PATH=str(cc.parent)+os.pathsep+os.environ['PATH'],TMP=str(D),TEMP=str(D))
    subprocess.run(cmd,cwd=D,env=env,check=True)
    files=[C,B/'build.json',P/'manifest.json',__file__,impl,D/'diagnostics.inc',D/'fair.diff',EXE]
    (D/'build.json').write_text(json.dumps(dict(cmd=cmd,hashes={str(f):sha(f) for f in files}),indent=2))
    print('Built',sha(EXE))
if __name__=='__main__':main()
