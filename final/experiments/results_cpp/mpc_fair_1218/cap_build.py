"""Dedicated 100-iteration diagnostic. Rebuild HPIPM memory before any reset."""
from build import *
R=D/'budget'
def main():
    checks()
    assert not (R/'experiment.json').exists()
    R.mkdir(exist_ok=True)
    x=D/'factor'
    assert all(sha(f)==h for f,h in read(x/'build.json')['hashes'].items())
    src=(x/'mpc_controller.cpp').read_text('utf8')
    new=src.replace('    const double OFF = -1e9;', '''    if (!arm("V")) return false;
    auto *rti = static_cast<ocp_nlp_sqp_rti_opts *>(cap_->nlp_opts);
    const int blocks = static_cast<ocp_qp_partial_condensing_opts *>(rti->nlp_opts->qp_solver_opts->xcond_opts)->N2;
    auto *arg=ipm_args(cap_);
    arg->iter_max=100;
    arg->stat_max=101;
    if(cbf_mpc_model_acados_update_qp_solver_cond_N(cap_,blocks)!=0) return false;
    const double OFF = -1e9;''').replace('        if (arm("V")) ipm_args(cap_)->iter_max=100; // diagnostic only, no relaxation of KKT tolerances\n','')
    assert new.count('iter_max=100;')==1 and 'stat_max=101;' in new
    (R/'mpc_controller.cpp').write_bytes(new.encode())
    (R/'budget.diff').write_bytes(''.join(difflib.unified_diff(src.splitlines(True),new.splitlines(True),'factor/mpc_controller.cpp','budget/mpc_controller.cpp')).encode())
    (R/'diagnostics.inc').write_bytes((x/'diagnostics.inc').read_bytes())
    s=(x/'run.py').read_text('utf8')
    s=s[:s.index('    for i in ids:')]+"""    add('CI-7',1,'V')
    assert len(jobs)==1
"""+s[s.index('    desc=dict'):]
    (R/'run.py').write_bytes(s.encode())
    cmd=read(x/'build.json')['cmd']
    cmd[cmd.index(str(x/'mpc_controller.cpp'))]=str(R/'mpc_controller.cpp')
    cmd[-1]=str(R/'fair.exe')
    cc=Path(cmd[0])
    env=dict(os.environ,PATH=str(cc.parent)+os.pathsep+os.environ['PATH'],TMP=str(R),TEMP=str(R))
    subprocess.run(cmd,cwd=R,env=env,check=True)
    files=[__file__,x/'build.json',*[R/name for name in ['run.py','mpc_controller.cpp','diagnostics.inc','fair.exe','budget.diff']]]
    (R/'build.json').write_text(json.dumps(dict(cmd=cmd,hashes={str(f):sha(f) for f in files}),indent=2))
    print('Built',sha(R/'fair.exe'))
if __name__=='__main__':main()
