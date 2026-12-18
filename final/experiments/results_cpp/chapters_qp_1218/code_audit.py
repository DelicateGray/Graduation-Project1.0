"""Read-only. python -B -X utf8 code_audit.py [--partial] . No build or simulator calls."""
from pathlib import Path
from collections import Counter
from functools import lru_cache
from operator import itemgetter
from itertools import zip_longest
import argparse, csv, difflib, hashlib, json, re
import numpy as np

if not __debug__:
    raise RuntimeError('Run without -O. This audit requires assertions.')
D = Path(__file__).resolve().parent
E = D.parent
P, M, R = (E / n for n in ('p2_matrix_1216', 'mgs_lateral_6seed', 'mpc_fair_1218'))
C, K, A = R/'candidate', R/'recheck', D/'branch'
EXE = A/'rp_sim_runner.exe'
TEXT = 'mpc_controller.cpp'
BINARY = 'bf5944afddd40b5d0c3cfd7e8300807b7fecd98190cedfd2314e5a3aa1bda761'
def read(p):
    return Path(p).read_text(encoding='utf-8-sig')
def get(p):
    return json.loads(read(p))
@lru_cache(None)
def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def hashes(base, table):
    for name, expected in table.items():
        assert sha(base/name) == expected, base/name

head, cases, idx = (get(D/(f+'.json')) for f in ('manifest','cases','index'))
marks, ev = get(M/'evidence.json'), get(R/'evidence.json')
old = {j['case']:j for j in get(M/'index.json')}
fair, clean = (get(x/'experiment.json') for x in (R,K))
sj = {j['case']:j for j in fair['jobs'] if j['arm'] in ('F','J')}
ck = {j['case']:j for j in clean['jobs']}
cnt = Counter()

def builds():
    p2, card, ref = get(P/'manifest.json'), get(A/'build.json'), get(C/'verification.json')
    hashes(P/'frozen',p2['sources'])
    for x in p2['car_inputs'].values():
        assert sha(x['path']) == x['sha256']
    assert sha(p2['runner']) == head['p2'] == 'ffcc049761a993906e96453ab782d50c60fac5da2ece44fc2134ac22253cd652'
    assert re.search(r'#define\s+CBF_MPC_MODEL_NP\s+40\b',read(P/'frozen'/next(k for k in p2['sources'] if k.endswith('/acados_solver_cbf_mpc_model.h'))))
    assert sha(R/'evidence.json') == head['fair_evidence'] and sha(M/'evidence.json') == head['history_evidence']
    for f in ('manifest.json','cases.json','index.json'):
        assert sha(M/f) == marks['artifacts'][f]
    h = get(M/'manifest.json')
    assert fair['original'] == clean['original'] == {k:v for k,v in h.items() if k not in ('cases','index')}
    assert sha(D/'cases.json') == head['cases'] == sha(M/'cases.json')
    assert sha(D/'index.json') == head['index'] and sha(D/'run_matrix.py') == head['launcher']
    assert sha(A/'build.json') == head['build'] and sha(D/'branch.py') == card['script']
    assert sha(P/'manifest.json') == card['base']
    inputs = get(E/'mgs_newseed_s42/runner/build.json')['inputs']
    hashes(E,inputs)
    old_inputs=get(E/'mgs_hd_causal_v1_s42/runner/build_manifest.json')['sha256']
    hashes(E,old_inputs)
    assert head['original_runner'] in old_inputs.values()
    for item in ('librisk_planner.a','acados.lib','hpipm.lib','blasfeo.lib','carsim_plant.cpp.obj','metrics.cpp.obj','g++.exe'):
        prior={digest for k,digest in old_inputs.items() if Path(k).name==item}
        current={digest for k,digest in inputs.items() if Path(k).name==item}
        assert len(prior)==1 and prior==current,item
    assert next(h for k,h in inputs.items() if k.endswith('librisk_planner.a'))=='683e978f7b752855f6abb6df0ef7ba5182593825a66e1bc327d2de4123b55235'
    changes=get(E/'mgs_newseed_s42/runner/build.json')['changes']
    for file in ('scenario_engine.cpp','v2_scenarios.cpp'):
        original=read(P/'frozen/cpp_port/sim/scenarios'/file).splitlines()
        for d in changes:
            if d['file']==file:
                i=d['line']-1
                assert d['before'] in original[i]
                original[i]=original[i].replace(d['before'],d['after'])
        assert original==read(E/'mgs_newseed_s42/runner'/file).splitlines()
    assert head['history_runner']==get(E/'mgs_newseed_s42/runner/build.json')['runner']
    net = D.parents[3]/'MGS-Traj-HighD/runs/hd_causal_v1_s42'
    assert sha(net/'logs/pred/best_state.pt')==head['model']
    assert sha(net/'cache/pred/norm_stats.json')==head['stats']
    assert sha(E/'mgs_hd_causal_v1_s42/stream.py')==head['service']
    for key,mod in [('adapter','ablate'),('policy','policy'),('projection','projection')]:
        assert sha(E/'mgs_adaptive_s42'/(mod+'.py'))==head[key]
    for x, exp in ((R,fair),(K,clean)):
        for f in ('run.py','experiment.json','fair.exe','build.json'):
            assert sha(x/f) == ev['artifacts'][str((x/f).relative_to(R))]
        hashes(R,get(x/'build.json')['hashes'])
        assert exp['build'] == sha(x/'build.json') and exp['code'] == sha(x/'run.py')
    assert sha(C/'verification.json') == ev['artifacts'][str(Path('candidate/verification.json'))]
    hashes(C,ref['files_sha256'])
    for field, f in (('controller',TEXT),('patch','tracking_qp.diff'),('object','mpc_controller.obj')):
        assert sha(A/f) == card[field] == sha(C/f)
    assert ref['command'] == card['compile'] and sha(card['compile'][0]) == card['cc'] == ref['compiler_sha256']
    link = get(K/'build.json')['cmd']
    cmd = get(R/'build.json')['cmd']
    cmd[cmd.index(str(R/TEXT))] = str(C/'mpc_controller.obj')
    cmd[-1] = str(K/'fair.exe')
    assert link == card['link_provenance'] == cmd
    assert link.index(str(C/'mpc_controller.obj')) < next(i for i,x in enumerate(link) if x.endswith('librisk_planner.a'))
    assert sha(EXE) == head['runner'] == card['runner'] == sha(K/'fair.exe') == BINARY
    assert sha(R/'fair.exe') == head['instrumented'] != BINARY
    for token in (b'FAIR_ARM',b'FAIR_QP'):
        assert token in (R/'fair.exe').read_bytes() and token not in EXE.read_bytes()
    src = 'cpp_port/src/'+TEXT
    p, c, f = map(read,(P/'frozen'/src,C/TEXT,R/TEXT))
    diff = ''.join(difflib.unified_diff(p.splitlines(True),c.splitlines(True),'a/'+src,'b/'+src))
    assert diff == read(C/'tracking_qp.diff') and diff.count('\n@@ ') == 6
    start, stop = 'bool MpcController::uses_k2_qp()', 'const bool shared_qp_settings'
    assert c[c.index(start):c.index(stop)] == p[p.index(start):p.index('const bool resumed =')]
    ref_solver = f[f.index('const bool resumed ='):].replace('(uses_k2_qp() || fair_tracking())','shared_qp_settings')
    ref_solver = ref_solver.replace('uses_k2_qp() || fair_tracking()','shared_qp_settings')
    ref_solver = ref_solver.replace('        audit_ipm(cap_,obs.t,attempt+1,status,resumed,refresh,demand.following,lead_limit);\n','')
    assert ref_solver == c[c.index('const bool resumed ='):]
    assert len(idx) == len(cases) == len(old) == len({z['case'] for z in idx}) == len({z['path'] for z in idx}) == 180
    assert Counter(z['source'] for z in idx) == head['counts'] == dict(regression=4,direct=93,equivalent=27,fair=20,patch=36)
    for j in idx:
        a = j['arm']
        cfg = cases[j['case']]
        mode = cfg['planner_mode'],cfg['controller_mask']
        assert mode == dict(ch3only=(0,1),ch4only=(2,5),joint_k2=(0,5))[a]
        assert bool(mode==(0,1) and cfg.get('mcts_use_risk')) == (a=='ch3only')
        assert cfg['method']==a and cfg['seed']==j['seed'] and cfg['mpc_intervals']==50
        assert not cfg['oracle_fill'] and not cfg['scheduled_oracle'] and cfg['input_profile']=='mgs_pipe_v1'
        assert all(j[k] == old[j['case']][k] for k in ('arm','scene','run_id','seed','i'))
    groups = {}
    for j in idx:
        cfg = cases[j['case']]
        z = groups.setdefault((j['scene'],j['run_id']),{})
        assert j['arm'] not in z
        z[j['arm']] = cfg
    assert len(groups)==60
    for group in groups.values():
        assert set(group)==set(head['arms'])
        for key in 'seed actors ego_x0_m ego_y0_m ego_v0_mps desired_speed_mps mu duration_s safety_stage mpc_intervals mpc_sample_time_s prediction_mode'.split():
            assert all(z[key]==group['ch3only'][key] for z in group.values())
    assert len(sj)==48 and len(ck)==8
    print('P2 sources / build inputs / configurations:',len(p2['sources']),len(inputs),len(idx),'OK',flush=True)

@lru_cache(None)
def trial(p):
    v = get(p/'verified.json')
    hashes(p,v['files'])
    cfg = get(p/'scenario.json')
    assert cfg == cases[v['case']] and cfg['seed']==v['seed'] and get(p/'finished.json')['returncode']==0
    assert v['control_steps']==round(cfg['duration_s']*40)+1 and v['invalid_cv']==0
    assert all(v[k]==head[k] for k in ('adapter','projection','service','policy'))
    assert v['checkpoint']==head['model'] and not v['modes'][2] and max(v['p2_error_m'],v['p1_error_m'])<1e-7
    cmd = get(p/'command.json')
    assert v['runner']==sha(Path(cmd['runner']))
    assert cmd['env']['RP_MGS_PIPE']=='1' and cmd['env']['RP_QP_TRACE']=='1' and cmd['env']['RP_SAFETY_STAGE']=='3'
    assert v['success'] in (0,1)
    cnt['files checked']+=len(v['files'])
    cnt['hashed records'] += 1
    return v

@lru_cache(None)
def log(p):
    lines=(p/'run.log').read_text(errors='replace').splitlines()
    return [s for s in lines if s.startswith('[RP_QP]')],[s.split() for s in lines if s.startswith('[FAIR_QP]')]

def match(p,q,name):
    v,w = trial(p), trial(q)
    assert v['case']==w['case']==name
    for f in ('raw5s.npz','mgs_p2.csv','mode.npy','signals.npy','neural_xy.npy','accel.npy',name+'.jsonl'):
        assert sha(p/f)==sha(q/f),(p,q,f)
    assert log(p)[0] == log(q)[0] and log(p)[0],(p,q)
    for file in ('traj/'+name+'.csv','metrics_ch5kernel_carsim.csv','service.csv','mgs_steps.csv'):
        with (p/file).open(encoding='utf-8-sig',newline='') as a, (q/file).open(encoding='utf-8-sig',newline='') as b:
            r,s = csv.reader(a),csv.reader(b)
            header = next(r)
            assert header==next(s)
            omit = {'wall_s','ctrl_over_25ms_frames','ctrl_over_period_frames'}
            select = itemgetter(*(i for i,k in enumerate(header) if k not in omit and not k.endswith('_ms') and '_ms_' not in k))
            n=0
            for n,(u,w) in enumerate(zip_longest(r,s),1):
                assert u and w and len(u)==len(w)==len(header) and select(u)==select(w),(p,q,file,n)
            assert n>0
            if file.startswith('traj/'):
                assert n==v['control_steps']
                cnt['compared trajectory rows incl. overlap']+=n

def regression():
    for name,j in sj.items():
        a = j['arm']
        p=Path(j['path'])
        for run in ([j,ck[name]] if name in ck else [j]):
            q=Path(run['path'])
            assert sha(q/'verified.json')==ev['records'][str(q.relative_to(R))]
            v=trial(q)
            assert v['case']==name and v['arm']==a and v['intervention']=='lateral_only'
            assert get(q/'command.json')['env']['FAIR_ARM']==a
            qp,detail=log(q)
            if run is j:
                assert v['runner']==head['instrumented'] and len(qp)==len(detail)>0
                live='0' if a=='F' else '50'
                for row in detail:
                    assert (row[6],row[11],row[12],row[29])==('50',live,live,'600'),(p,row)
                cnt['diagnostic calls '+a]+=len(detail)
                cnt['success diagnostic '+a]+=int(v['success'])
            else:
                assert v['runner']==BINARY and not detail
                match(p,q,name)
                cnt['candidate vs diagnostic '+a]+=1
            if a=='J':
                base=Path(j['base'])
                assert base==Path(old[name]['path']) and sha(base/'verified.json')==marks['stamps'][name]
                match(q,base,name)
                cnt[('diagnostic' if run is j else 'candidate')+' J vs historical']+=1
    print('Cross-run comparisons OK',dict(cnt),flush=True)

def lateral(p, group):
    # Independent replay of the lateral gate, then integrate logged acceleration.
    # This does not re-run the network or re-solve the projection optimization.
    with np.load(p/'raw5s.npz',allow_pickle=False) as pack:
        state,valid,xy=pack['state'],pack['code']==1,pack['xy']
    mode,pre,acc=(np.load(p/f,allow_pickle=False) for f in ('mode.npy','neural_xy.npy','accel.npy'))
    k,j=np.where(valid)
    assert len(k)==trial(p)['network_packets'] and not (mode[~valid]>0).any()
    assert np.bincount(mode[valid].astype(int),minlength=3).tolist()==trial(p)['modes']
    if not len(k):return
    assert k.min()>=8
    x,y,v=state[k,j+1,1:4].T
    z=pre[k,j]
    u=np.diff(np.column_stack([x,z[:,:15,0]]),axis=1)/.2
    mid=.2*(np.arange(15)+.5)
    excess=np.maximum(0,np.maximum((np.maximum(0,v[:,None]-5*mid)-u).max(1),(u-v[:,None]-3*mid).max(1)))
    score=np.maximum.reduce([(u.min(1)<-.05).astype(float),.2*abs(u[:,0]-v)/.35,excess/np.maximum(2.,v*.25)])
    vy=np.maximum.reduce([abs(state[k-i,j+1,4]) for i in range(9)])
    dy=abs(z[:,:10,1]-y[:,None]).max(1)
    lat=(vy>=.2)|((vy>=.05)&(dy>=.5))
    want=lat&(score>=np.where(mode[k-1,j]==1,.5,1.))
    assert np.array_equal(mode[valid],want),p
    assert np.array_equal(xy[valid][:,:,1],z[:,:,1]) and np.array_equal(xy[valid][~want],z[~want])
    if want.any():
        a=acc[valid][want]
        vel=v[want,None]+.2*np.cumsum(a,axis=1)
        pos=x[want,None]+np.cumsum(.2*(vel-.1*a),axis=1)
        err=float(abs(pos-xy[valid][want,:,0]).max())
        assert err<1e-7,(p,err)
        cnt['max integration error m']=max(cnt['max integration error m'],err)
    cnt[group+' network packets']+=len(k)
    cnt[group+' lateral']+=int(want.sum())

def matrix(partial):
    for j in idx:
        p=Path(j['path'])
        name,src,a=j['case'],j['source'],j['arm']
        if j['reuse']:
            assert sha(p/'verified.json')==j['archive_sha256']
        else:
            assert src=='patch' and p==D/'runs'/j['scene']/str(j['run_id'])/'ch3only'
            if partial and not (p/'verified.json').exists():
                cnt['pending']+=1
                continue
        v=trial(p)
        assert v['case']==name and v['seed']==j['seed']
        assert v['intervention']==('history_3s' if src=='equivalent' else 'lateral_only')
        if a=='ch3only':
            if src=='patch':
                assert name not in sj and v['runner']==BINARY and v['launcher']==head['launcher']
                assert 'FAIR_ARM' not in get(p/'command.json')['env'] and not log(p)[1]
            else:
                assert src==('regression' if name in ck else 'fair') and p==Path(ck.get(name,sj[name])['path'])
        else:
            assert p==Path(old[name]['path']) and sha(p/'verified.json')==marks['stamps'][name]
            assert v['runner']==head['original_runner' if a=='joint_k2' and j['i']<=3 else 'history_runner']
        lateral(p,a+' '+src)
        cnt['verified '+src]+=1
        cnt['success '+a]+=int(v['success'])
    for src,n in head['counts'].items():
        assert cnt['verified '+src]+(cnt['pending'] if src=='patch' else 0)==n
    for key,val in sorted(cnt.items()):print(key,val)
    print('OK (partial)' if cnt['pending'] else 'OK (complete)')

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--partial',action='store_true',help='Allow only missing new candidate records.')
    args=ap.parse_args()
    builds()
    regression()
    matrix(args.partial)
