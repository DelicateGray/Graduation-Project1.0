"""Use the archived factorial plan except its superseded V item. V must run via budget/run.py."""
import sys,importlib.util
from pathlib import Path
D=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('factor_driver',D/'factor/run.py')
driver=importlib.util.module_from_spec(spec)
spec.loader.exec_module(driver)
prior=driver.plan
def approved_jobs():
    jobs,cases=prior()
    remaining=[j for j in jobs if j['arm']!='V']
    assert len(remaining)==49 and all(j['arm'] in ('C','D','J') for j in remaining)
    return remaining,cases
if __name__=='__main__':
    assert sys.argv[1:] in (['verify'],['all'])
    driver.plan=approved_jobs
    driver.main()
