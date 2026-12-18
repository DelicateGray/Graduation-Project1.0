"""Offline only: frozen trace replay with a deterministic curved response and CV checks."""
import csv
import json
import os
import subprocess
from pathlib import Path
from build import HERE, ROOT, REF, sha

ENV = {k:v for k,v in os.environ.items() if not k.startswith(('RP_', 'BR_'))}
ENV['RP_SAFETY_STAGE']='3'
ON = dict(ENV,RP_MGS_PIPE='1')
EXE = HERE/'rp_sim_runner.exe'
PROBE = HERE/'offline_check.exe'


def read(p):
    return json.loads(p.read_text(encoding='utf-8-sig'))


def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as stream:
        return list(csv.DictReader(stream))


def prepare(scene, n=128):
    src=REF/'runs'/scene/'1/joint_k2'
    dest=HERE/'offline'/scene
    dest.mkdir(exist_ok=True,parents=True)
    q=read(src/'scenario.json')
    data=rows(next(src.glob('traj/*.csv')))[:n]
    with (dest/'state.txt').open('w',encoding='ascii') as f:
        for r in data:
            fields=[r[k] for k in 't ego_x ego_y ego_yaw ego_vx ego_vy ego_r'.split()]
            for i in range(1,6):
                a=q['actors'][i-1] if len(q['actors'])>=i else {}
                fields.extend(r[f'a{i}_{k}'] for k in 'valid x y yaw vx vy'.split())
                fields.extend([str(a.get('length',0)),str(a.get('width',0))])
            f.write(' '.join(fields)+'\n')
    return dest,q,data


def make_packets(data):
    expected={}
    lines=[]
    for seq,r in enumerate(data[::2]):
        line=['MGS_PRED',seq,r['t']]
        for i in range(1,6):
            a=f'a{i}_'
            if not int(r[a+'valid']):
                line.extend([i,0])
                continue
            x,y,u,v=[float(r[a+k]) for k in ('x','y','vx','vy')]
            code = (2,3,4,5)[seq] if seq<4 else 1
            line.extend([i,code])
            pts=[(x+u*j*.2+.001*j*j*i,y+v*j*.2-.0004*j*j*i) for j in range(26)]
            if code==1:
                for j,(px,py) in enumerate(pts[1:],1):
                    if seq==6 and i==1 and j==25:
                        py='nan'
                        code=3
                    line.extend([px,py])
            curve=[]
            for j in range(1,62):
                if code==1:
                    k,b=divmod(j,4)
                    curve.append(tuple((1-b/4)*pts[k][z]+(b/4)*pts[k+1][z] for z in range(2)))
                else:
                    curve.append((x+u*j*.05,y+v*j*.05))
            expected[seq,i]=code,curve
        lines.append(' '.join(map(str,line)))
    return ('\n'.join(lines)+'\n').encode('ascii'),expected


def test(scene):
    dest,q,tr=prepare(scene)
    payload,expected=make_packets(tr)
    proc=subprocess.run([str(PROBE),str(dest),q['case']],input=payload,
                        cwd=ROOT,env=ON,stdout=subprocess.PIPE,timeout=30,check=True)
    observations=[s.split() for s in proc.stdout.decode('ascii',errors='replace').splitlines() if s.startswith('MGS_OBS ')]
    assert len(observations)==len(tr[::2])
    for seq,obs in enumerate(observations):
        assert len(obs)==54 and int(obs[1])==seq and abs(float(obs[2])-seq*.05)<1.e-8
        for i in range(1,6):
            offset=9*i
            assert int(obs[offset])==i and int(obs[offset+1])==int(tr[2*seq][f'a{i}_valid'])
    steps=rows(dest/'mgs_steps.csv')
    p2=rows(dest/'mgs_p2.csv')
    assert len(steps)==len(tr) and len(p2)==len(expected)
    mx=0.
    for r in p2:
        code,xy=expected.pop((int(r['seq']),int(r['slot'])))
        assert int(r['code'])==code
        for j,(x,y) in enumerate(xy,1):
            mx=max(mx,abs(float(r['x'+str(j)])-x),abs(float(r['y'+str(j)])-y))
    assert mx<1e-8 and not expected
    assert all(int(r['seq'])==k//2 and int(r['refresh'])==(k%2==0) for k,r in enumerate(steps))
    return dict(scene=scene,steps=len(steps),requests=len(observations),rows=len(p2),max_python_error_m=mx,
                p1_max_m=max(float(r['p1_max_error_m']) for r in steps),
                p2_max_m=max(float(r['p2_max_error_m']) for r in steps),
                cases=sorted(set(r['source'] for r in p2)),state_sha256=sha(dest/'state.txt'))


def test_invalid():
    d,q,tr=prepare('S1-dense',1)
    good=make_packets(tr)[0]
    variants=[b'',good.replace(b'PRED 0',b'PRED 1'),good.replace(b'0.0000',b'0.4500'),
              good.replace(b'1 2',b'2 2'),good[:-5]+b'\n',good[:-1]+b' x\n']
    errors=[]
    for packet in variants:
        out=subprocess.run([str(PROBE),str(d),q['case']],cwd=ROOT,env=ON,input=packet,
                           stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=10)
        assert out.returncode==7 and b'MGS seq=0' in out.stderr, (out.returncode,packet)
        errors.append(out.stderr.decode('ascii',errors='replace').strip())
    return errors


def descriptions():
    count=0
    for s in sorted((REF/'runs').glob('*/*/*/scenario.json')):
        old=read(s)
        cli=read(s.parent/'command.json')['args']
        cmd=[str(EXE),*cli[:cli.index('--sim-template')],'--describe-case']
        for env,want in [(ENV,old),(ON,dict(old,input_profile='mgs_pipe_v1',oracle_fill=False,
                                          prediction_mode=0,scheduled_oracle=False))]:
            actual=json.loads(subprocess.check_output(cmd,cwd=ROOT,env=env,timeout=10))
            assert actual==want, (cmd,{k for k in actual if actual[k]!=want.get(k)})
            count+=1
    assert count==180
    return count


if __name__=='__main__':
    proof=dict(runner_sha256=sha(EXE),harness_sha256=sha(PROBE),
               kind='synthetic pipe responses, recorded observations, no plant, no neural inference',
               replay=[test(s) for s in ('DN-01','CI-7','S5-mixed')],rejected=test_invalid())
    print(proof,flush=True)
    proof['descriptions']=descriptions()
    (HERE/'offline_check.json').write_text(json.dumps(proof,indent=2),encoding='utf-8')
    print('Verified', proof['descriptions'],'descriptions')
