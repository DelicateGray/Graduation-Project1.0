"""Full time-span offline playback of five recorded P2 joint cases before live CarSim."""
from stream import *
import shutil
sys.path.insert(0,str(HERE/'runner'))
from verify import prepare
OUT=HERE/'offline'
def main():
    data=read(OUT/'alignment.json')
    _,b=validate()
    assert data['verified'] and data['inputs']==b and data['count']==9165
    assert data['source']==sha(HERE/'mgs_model.py') and data['script']==sha(HERE/'offline_check.py')
    assert data['validation_archive']==sha(LOG/'val/windows.npz')
    protocol=HERE/'runner/offline_check.json'
    v=read(protocol)
    assert v['descriptions']==180 and sha(RUNNER)==v['runner_sha256']
    exe=HERE/'runner/offline_check.exe'
    assert sha(exe)==v['harness_sha256']
    net=load();norm=stats()
    r=dict(inputs=b,reference=data['passes'],offline_cases={},runner=sha(RUNNER),model=sha(CHECKPOINT),runtime=sha(HERE/'stream.py'),
           model_loader=sha(HERE/'mgs_model.py'),alignment=sha(OUT/'alignment.json'),protocol=sha(protocol),gate_code=sha(Path(__file__)))
    for scene in ('CI-7','BR-02','S5-mixed','CO-01','DN-01'):
        path=OUT/'replay_pipe'/scene;path.mkdir(parents=True,exist_ok=True)
        dest,q,ref=prepare(scene,9999)
        shutil.copyfile(dest/'state.txt',path/'state.txt')
        service=drive(net,exe,[path,q['case']],dict(os.environ,RP_MGS_PIPE='1',RP_SAFETY_STAGE='3'),path)
        result=check_packets(path)
        assert result['control_steps']==len(ref)==round(q['duration_s']*40)+1
        result['state']=sha(path/'state.txt')
        with np.load(path/'raw5s.npz') as d:
            st=d['state'];pred=d['xy'];codes=d['code'];slots=d['ids']
            errors=[];batch=[]
            for k in range(60,len(st)):
                targs=np.flatnonzero(st[k,1:,0])+1
                history=st[k-60:k+1]
                if (k-60)%10==0 or k==len(st)-1:
                    a,m,o,ids=make_input(history,np.stack([regions(frame) for frame in history]),targs)
                    assert np.array_equal(ids,slots[k,targs-1])
                    assert np.array_equal(o,st[k,targs,1:3]) and not np.any(a[:,0,-1,:2])
                    vel=history[4::4,targs,3:5].transpose(1,0,2)*SIGN
                    assert np.max(abs(a[:,0,:,2:4]-vel))<1e-5
                    batch.append((a,m,o,pred[k,targs-1]))
            a,m,o,test=[np.concatenate(v) for v in zip(*batch)]
            dense=relative_xy(infer(net,a,m,norm),norm)*SIGN+o[:,None]
            result.update(dense_max_m=float(abs(test-dense).max()),dense_n=len(a))
            assert result['dense_max_m']<.001
        r['offline_cases'][scene]=result;print(scene,result,flush=True)
    r['verified']=True;r['date']=time.strftime('%Y-%m-%d %H:%M:%S')
    save(OUT/'offline_pipe.json',r)
if __name__=='__main__':main()
