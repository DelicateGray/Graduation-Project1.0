from build_new import D,ids
from pathlib import Path
import os,json,re,collections,datetime,csv
def scan():
    bydir=collections.Counter()
    seeds=set();labels=set();errors=[]
    count=0;cnt_csv=0
    for root,dirs,files in os.walk(D.parent):
        if Path(root)==D:
            dirs.clear();continue
        dirs[:]=[n for n in dirs if n.lower() not in ('carsim_tmp','traj','__pycache__','.git','erd','viewer')]
        for n in files:
            f=Path(root)/n
            if n=='scenario.json' or n.endswith('.scenario.json'):
                try:
                    data=json.loads(f.read_text(encoding='utf-8-sig'))
                    if isinstance(data,dict):
                        if 'seed' in data:seeds.add(int(data['seed']))
                        labels.update(map(int,re.findall('_run([0-9]+)',str(data.get('case','')))))
                    count+=1
                except Exception as e:errors.append([str(f),str(e)])
            elif n.startswith(('metrics','scenario_manifest')) and n.endswith('.csv'):
                try:
                    with f.open(encoding='utf-8-sig',errors='replace') as z:
                        it=csv.DictReader(z)
                        if not it.fieldnames or not set(it.fieldnames)&{'name','case','planner_seed','run_id'}:continue
                        for row in it:
                            for k in ['planner_seed','seed']:
                                if (row.get(k) or '').isdigit():seeds.add(int(row[k]))
                            if (row.get('run_id') or '').isdigit():labels.add(int(row['run_id']))
                            labels.update(map(int,re.findall('_run([0-9]+)',str(row.get('name') or row.get('case') or ''))))
                    cnt_csv+=1
                except Exception as e:errors.append([str(f),str(e)])
            else:continue
            bydir[f.relative_to(D.parent).parts[0]]+=1
    record=dict(fixed_at=datetime.datetime.now().astimezone().isoformat(),run_ids=ids,algorithm='10000 + int(SHA256(ASCII("MGS-20261217-holdout-%02d" % i)),16) % 80000 for i=1,2,3',old_run_ids=sorted(labels),old_seeds=sorted(seeds),json=count,csv=cnt_csv,archive=bydir,errors=errors)
    assert not set(ids)&(seeds|labels) and {1,2,3}<=labels
    with (D/'seed_audit.json').open('x') as z:json.dump(record,z,indent=2)
    print(ids,count,cnt_csv,len(labels),len(seeds),len(errors))
if __name__=='__main__':scan()
