"""CarSim 2020 paths for the local copy. No original experiment tree is required."""
import os,json,hashlib,zipfile,time,subprocess,shutil
from pathlib import Path
BASE=Path(__file__).resolve().parents[1]
EXP=BASE/'final/experiments'
MODEL=EXP/'MCTS_risk-based-CBF_exp'
META=json.loads((EXP/'results_cpp/p2_matrix_1216/manifest.json').read_text('utf-8-sig'))['car_inputs']
def sha(data):return hashlib.sha256(data).hexdigest()
def templates():
    # The reference zip is data, never interpreted as a location to read from.
    payload={}
    with zipfile.ZipFile(BASE/'evidence/P2_template_reference.zip') as archive:
        for k,name,n in [('simfile','simfile.sim',3),('par','carsim_input/Run_all.par',1)]:
            raw=archive.read(name)
            assert sha(raw)==META[k]['sha256'],name
            old=META['simfile']['path'].rsplit('\\',1)[0].encode('ascii')+b'\\'
            assert raw.count(old)==n
            local=(MODEL/name).read_bytes()
            assert local==raw.replace(old,b'.\\'),name
            payload[k]=local
    return payload
def install_paths():
    app=Path(os.environ.get('THESIS_CARSIM_ROOT','G:/Carsim2020')).resolve()
    data=Path(os.environ.get('THESIS_CARSIM_DATA','G:/CarsimDocuments/CarSim2020.0_Data')).resolve()
    return app,data
def check_environment():
    app,data=install_paths()
    for item in (app/'Programs/solvers/carsim_64.dll',app/'Programs/cslm.exe',data,MODEL/'automatic_driving_cs.slx'):
        if not item.exists():raise FileNotFoundError(item)
    dll=app/'Programs/solvers/carsim_64.dll'
    if sha(dll.read_bytes())!=META['dll']['sha256']:
        raise RuntimeError('CarSim DLL differs from the frozen 2020.0 build: '+str(dll))
    return app,data
def materialize(directory):
    app,data=check_environment()
    inputs=templates()
    model=MODEL/'automatic_driving_cs.slx'
    directory=directory.resolve()
    try:
        for item in (directory,app,data,model):str(item).encode('ascii')
    except UnicodeEncodeError:
        raise ValueError('Use a short ASCII Windows root for CarSim 2020 (e.g. D:/Thesis).')
    lines=inputs['simfile'].decode('ascii').splitlines(keepends=True)
    baseline={line.split(' ',1)[0]:line.split(' ',1)[1].strip() for line in lines if line.startswith(('PROGDIR ','DATADIR '))}
    assert set(baseline)=={'PROGDIR','DATADIR'}
    sim=inputs['simfile'].decode('ascii').replace(baseline['PROGDIR'],str(app)+'\\').replace(baseline['DATADIR'],str(data)+'\\')
    # CarSimPlant replaces the relative input/output fields with per-case locations.
    par=inputs['par'].replace(b'SIMULINK_MODEL_FILE .\\automatic_driving_cs.slx',b'SIMULINK_MODEL_FILE '+str(model).encode('ascii'))
    assert par!=inputs['par']
    assert str(app)+'\\' in sim and str(data)+'\\' in sim
    (directory/'carsim_input').mkdir(parents=True,exist_ok=False)
    (directory/'simfile.sim').write_bytes(sim.encode('ascii'))
    (directory/'carsim_input/Run_all.par').write_bytes(par)
    (directory/'template_record.json').write_text(json.dumps(dict(program=str(app),data=str(data),slx=str(model),dll=META['dll']['sha256'],
        simfile=sha(sim.encode('ascii')),par=sha(par)),indent=2),encoding='utf-8')
    return directory
def manager():
    program=install_paths()[0]/'Programs/cslm.exe'
    existing=subprocess.check_output(['tasklist','/FI','IMAGENAME eq cslm.exe','/NH'],creationflags=subprocess.CREATE_NO_WINDOW)
    if b'cslm.exe' in existing.lower():return None
    child=subprocess.Popen([str(program),'-min'],cwd=program.parent,creationflags=subprocess.CREATE_NO_WINDOW)
    time.sleep(3)
    return child

