"""Run a project Python utility with a file-access audit for blocked former roots.
This is a diagnostic for Python file I/O, not a security sandbox or a native OS trace.
Usage: python -I -B -X utf8 tools/isolated.py --deny OLD_ROOT run.py --all --model
"""
from pathlib import Path
import os,sys,runpy,argparse,collections
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--deny',type=Path,action='append',required=True)
p.add_argument('command',choices=('run.py','reproduce.py','build.py','verify.py','validate_mgs.py','review_studies.py','compare.py','prepare_highd.py','doctor.py'))
p.add_argument('args',nargs=argparse.REMAINDER)
arg=p.parse_args()
tools=Path(__file__).resolve().parent
base=tools.parent
deny=[os.path.normcase(str(s.resolve())) for s in arg.deny]
def under(s,d):return s==d or s.startswith(d+os.sep)
if any(under(os.path.normcase(str(base)),d) for d in deny):raise SystemExit('Cannot block the current project.')
checks=collections.Counter()
violations=[]
def guard(event,data):
    if event not in ('open','os.listdir','os.scandir','subprocess.Popen'):return
    if not data or not isinstance(data[0],(str,bytes)):return
    value=os.path.normcase(os.path.abspath(os.fsdecode(data[0])))
    checks[event]+=1
    if any(under(value,d) for d in deny):
        violations.append(value)
        raise PermissionError('Blocked former project directory: '+value)
sys.addaudithook(guard)
sys.path.insert(0,str(tools))
sys.argv=[str(tools/arg.command),*arg.args]
try:
    runpy.run_path(sys.argv[0],run_name='__main__')
finally:
    print('Python access audit',dict(checks),'blocked',len(violations),flush=True)
    if violations:raise RuntimeError('Tried to use former project: '+repr(violations[:5]))

