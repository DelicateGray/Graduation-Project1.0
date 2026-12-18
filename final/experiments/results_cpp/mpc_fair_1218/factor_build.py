"""Orthogonal 2 x 2 extension. Re-use paired runner, preserve archived trial locations."""
from build import *
R=D/'factor'
def edit(text,a,b):
    assert text.count(a)==1,a
    return text.replace(a,b)
def main():
    checks()
    assert not (R/'experiment.json').exists()
    R.mkdir(exist_ok=True)
    m=read(D/'build.json')
    assert all(sha(f)==h for f,h in m['hashes'].items())
    old=(D/'mpc_controller.cpp').read_text('utf8')
    src=edit(old,'arm("J") || arm("B")','arm("J") || arm("B") || arm("C") || arm("D")')
    src=edit(src,'arm("B") || arm("mask")','arm("B") || arm("D") || arm("mask")')
    src=edit(src,'N + 1}, uses_k2_qp());','N + 1}, uses_k2_qp() && !arm("C") && !arm("D"));')
    src=edit(src,'arm("F") || arm("old")','arm("F") || arm("V") || arm("old")')
    src=edit(src,'int status = cbf_mpc_model_acados_solve(cap_);','''if (arm("V")) ipm_args(cap_)->iter_max=100; // diagnostic only, no relaxation of KKT tolerances
        int status = cbf_mpc_model_acados_solve(cap_);''')
    (R/'mpc_controller.cpp').write_bytes(src.encode())
    (R/'factor.diff').write_bytes(''.join(difflib.unified_diff(old.splitlines(True),src.splitlines(True),'mpc_controller.cpp','factor/mpc_controller.cpp')).encode())
    # Read peak-row dual, slack, complementarity RHS from condensed QP. No change to solver input.
    diag=(D/'diagnostics.inc').read_text('utf8')
    diag=edit(diag,'    int active=0,guard=0,risk=0;', '''    if(kmax>=0 && (t==0 || arm("V"))) {
        auto *out=static_cast<d_ocp_qp_sol *>(qs->xcond_qp_out);
        std::fprintf(stderr,"[PEAK] %.6f %d %d %d %.16g %.16g %.16g %.16g %.16g %.16g\\n",t,attempt,kmax,imax,
             bm,cq->d_mask[kmax].pa[imax],out->lam[kmax].pa[imax],out->t[kmax].pa[imax],cq->m[kmax].pa[imax],m);
    }
    int active=0,guard=0,risk=0;''')
    (R/'diagnostics.inc').write_bytes(diag.encode())
    cmd=m['cmd'][:]
    for name in ('mpc_controller.cpp','fair.exe'):cmd[cmd.index(str(D/name))]=str(R/name)
    cc=Path(cmd[0])
    env=dict(os.environ,PATH=str(cc.parent)+os.pathsep+os.environ['PATH'],TMP=str(R),TEMP=str(R))
    subprocess.run(cmd,cwd=R,env=env,check=True)
    # Generate an independent copy of the validated driver. Never mutate runs in either matrix.
    script=(D/'run.py').read_text('utf8')
    script=edit(script,'from build import *','''import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from build import *
D=Path(__file__).resolve().parent
EXE=D/'fair.exe' ''')
    script=edit(script,"OLD=D.parent/'mgs_lateral_6seed'","OLD=D.parent.parent/'mgs_lateral_6seed'")
    script=edit(script,"arm in ('J','B')","arm in ('J','B','C','D')")
    prefix,rest=script.split("    for arm in ('F','old'")
    _,suffix=rest.split("    assert len(jobs)==76")
    script=prefix+"""    for i in ids:
        for s in SC:
            for arm in ('D','C'):add(s,i,arm)
    add('CI-7',1,'V')
    add('CI-7',1,'J')
    assert len(jobs)==50"""+suffix
    (R/'run.py').write_bytes(script.encode())
    files=[__file__,D/'build.json',D/'run.py',*[R/name for name in ['run.py','mpc_controller.cpp','diagnostics.inc','fair.exe','factor.diff']]]
    (R/'build.json').write_text(json.dumps(dict(cmd=cmd,hashes={str(f):sha(f) for f in files}),indent=2))
    print('Built',sha(R/'fair.exe'))
if __name__=='__main__':main()
