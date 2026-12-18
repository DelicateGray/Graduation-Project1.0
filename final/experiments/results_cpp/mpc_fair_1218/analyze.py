"""Validate each trial and compute paired contrasts. No training, builds or simulations."""
from build import D,read,sha,checks
from pathlib import Path
import sys, itertools, math
import numpy as np
import pandas as pd
OLD=D.parent/'mgs_lateral_6seed'
sys.path.insert(0,str(OLD))
from collect import geo,rows,CASES
from tables import NUM,COUNTS,DETAIL,FLAGS
SC=['CI-7','BR-02','S5-mixed','LC-01']
ARM=dict(O='历史第三章', F='统一第三章', D='基础监督无CBF', C='基础监督有CBF', B='增强监督无CBF', J='完整联合')
EFFECTS={'F-O':'求解策略统一','D-F':'K2其他配置','C-D':'基础监督时CBF','J-B':'增强监督时CBF','B-D':'无CBF时增强监督','J-C':'有CBF时增强监督','J-F':'联合对统一第三章','J-O':'联合对历史第三章'}
NAMES='t n outer hp it budget resumed refresh follow limit enabled risk stat eq ineq comp gtol btol dtol mtol mu lam peak bound peak_d bound_d stage row guard nc clip'.split()
def save(name,x):
    df=pd.DataFrame(x)
    assert df.columns.is_unique and len(df)
    df.to_csv(D/(name+'.csv'),encoding='utf-8-sig',index=False,float_format='%.12g')
def qpaudit(p,tr,arm,key):
    lines=(p/'run.log').read_text(errors='replace').splitlines()
    records=[s.split()[1:] for s in lines if s.startswith('[RP_QP]')]
    calls=[dict(zip(NAMES,map(float,s.split()[1:]))) for s in lines if s.startswith('[FAIR_QP]')]
    if arm=='O':
        assert not calls
    else:assert len(records)==len(calls)>0
    errors=[];counts=dict.fromkeys(['qp_total','qp_retries','accepted_inner','final_failed','outer0_inner0','outer0_inner1','outer4_inner2','retry_ok','unretried','atcap','badkkt','compbig','bigd','minstep'],0)
    nums=[];idx=0
    for t,ls in itertools.groupby(records,lambda r:r[0]):
        ls=list(ls);k=round(float(t)*40)
        final=int(tr['solver_status'][k])
        assert final!=-100 and abs(tr['t'][k]-float(t))<1e-7 and 1<=len(ls)<=2
        counts['qp_retries']+=len(ls)-1
        counts['retry_ok']+=int(len(ls)>1 and final==0)
        counts['final_failed']+=int(final!=0)
        counts['accepted_inner']+=int(final==0 and ls[-1][3]!='0')
        for i,(_,attempt,outer,hp,it,v,vmin) in enumerate(ls,1):
            assert i==int(attempt)
            counts['qp_total']+=1;nums.append(int(it))
            label='outer'+outer+'_inner'+hp
            assert label in counts,(p,label)
            counts[label]+=1
            counts['minstep']+=int(hp=='2')
            counts['atcap']+=int(hp=='1')
            counts['unretried']+=int(len(ls)==1 and final!=0)
            if arm=='O':continue
            r=calls[idx];idx+=1
            assert [float(t),i,int(outer),int(hp),int(it)]==[r[f] for f in NAMES[:5]]
            assert r['budget']==(100 if arm=='V' else 50)
            assert [r[f] for f in ['gtol','btol','dtol','mtol','lam','clip','nc']]==[1e-6,1e-8,1e-8,1e-8,1e-16,2,5]
            assert r['guard']==600
            e=600 if arm in ('V','old','strict') else 50 if arm in ('C','J','partial') else 0
            assert r['enabled']==e and r['risk']==min(50,e)
            bad=[r[k]>r[h] for k,h in zip(NAMES[12:16],NAMES[16:20])]
            counts['badkkt']+=int(any(bad))
            counts['compbig']+=int(bad[3] and abs(r['bound'])>9e8)
            counts['bigd']+=int(bad[2] and abs(r['bound_d'])>9e8)
            if hp=='0':assert not any(bad),(p,r)
            if arm in ('F','B','J','C','D','strict'):
                assert r['mu']==(.1 if i==1 and r['limit'] and not r['follow'] else 1.),(p,r)
                if i==1:assert len(ls)==1+int((outer!='0' or hp!='0') and not r['resumed']),(p,r)
                if i==len(ls):assert (final==0)==(outer==hp=='0')
            if len(ls)>1 or hp!='0' or outer!='0':
                errors.append(dict(**key,时刻_s=float(t),尝试=i,外层=outer,内层=hp,迭代=int(it),最终状态=final,
                    释放后实测初值=int(r['resumed']),初值刷新=int(r['refresh']),跟车=int(r['follow']),前车限速=int(r['limit']),
                    车速_mps=float(v),初值最低车速_mps=float(vmin),驻点残差=r['stat'],等式残差=r['eq'],不等式残差=r['ineq'],
                    互补残差=r['comp'],互补峰值对应边界=r['bound'],不等式峰值对应边界=r['bound_d']))
    assert counts['qp_total']-counts['qp_retries']==sum(tr['solver_status']!=-100)
    return dict(**counts,avg_it=np.mean(nums),max_it=max(nums)),errors,calls
def extract(j,arm):
    p=Path(j['path'])
    v=read(p/'verified.json');cfg=read(p/'scenario.json')
    assert cfg==CASES[j['case']] and j['seed']==cfg['seed']==v['seed'] and v['modes'][2]==0
    assert all(sha(p/f)==h for f,h in v['files'].items())
    assert sha(Path(j['base'])/'verified.json')==j['archive']
    if arm!='O':
        assert v['arm']==arm and sha(p.parents[3]/'fair.exe')==v['runner']
        assert read(p/'command.json')['env']['FAIR_ARM']==arm
        assert v['intervention']=='lateral_only'
    assert v['invalid_cv']==0 and max(v['p1_error_m'],v['p2_error_m'])<1e-7
    s,i=j['scene'],j['run_id']
    g,_,_,_,_,_=geo.inspect(p,s,i,cfg['method'])
    tr=geo.read_trace(p)
    rec,=rows(p/'metrics_ch5kernel_carsim.csv')
    m={k:float(x) for k,x in rec.items() if k not in ('name','chapter','scenario','plant','method','error_message')}
    if arm in ('B','D'):
        assert np.nanmax(tr['barrier_max_lower_dual'])<1e-9
    if arm in ('D','C','F'):assert not any('[FAIR_QP]' in l and l.split()[9]=='1' for l in (p/'run.log').read_text(errors='replace').splitlines())
    key=dict(场景=s,编号=i,实际种子=j['seed'],组=arm,方案=ARM.get(arm,arm))
    solver,err,calls=qpaudit(p,tr,arm,key)
    assert m['solver_nonzero']==solver['final_failed'] and m['solver_attempts']==solver['qp_total']-solver['qp_retries']
    assert v['success']==m['success']==int(not m['collision'] and not m['offroad'] and not m['fault_stop_frames'] and m['solver_nonzero']/m['solver_attempts']<.05)
    assert m['collision']==m['collision_obb'] and m['t_end']==cfg['duration_s']
    e=np.array([float(x['e2e_ms']) for x in rows(p/'mgs_steps.csv')])
    assert len(e)==len(tr['t'])==v['control_steps'] and np.isfinite(e).all()
    raw=dict(**g);raw.update(m);raw.update(solver);raw.update(min_edge=g['minimum_edge_m'],fault=int(m['fault_stop_frames']>0),net=v['network_packets'],lat=v['modes'][1],
        e2e_mean=e.mean(),e2e_p95=np.sort(e)[math.ceil(.95*len(e))-1],e2e_max=e.max(),over25=int((e>25).sum()),frames=len(e),
        case=j['case'],path=str(p),p12_error=max(v['p1_error_m'],v['p2_error_m']),replanned=int(tr['replanned'].sum()),
        plan6=int(np.sum((tr['plan_status']==6)&(tr['replanned']>0))))
    labels={**FLAGS,**NUM,**COUNTS,**DETAIL,'atcap':'触顶','minstep':'步长过小','unretried':'未重试失败帧','retry_ok':'重试成功帧','avg_it':'QP平均迭代','max_it':'QP最多迭代'}
    data={**key,**{c:raw[k] for k,c in labels.items() if k in raw}}
    if arm!='O':
        data.update(KKT超限次数=solver['badkkt'],互补超限且峰值在大边界=solver['compbig'],不等式超限且峰值在大边界=solver['bigd'])
    return data,err,calls
def collect(partial):
    matrix=[];diagnosis=[];fault=[];replay=[]
    for folder in (D,D/'factor',D/'budget'):
        if partial and not (folder/'experiment.json').exists():continue
        spec=read(folder/'experiment.json')
        assert spec['build']==sha(folder/'build.json') and spec['code']==sha(folder/'run.py')
        assert all(sha(f)==h for f,h in read(folder/'build.json')['hashes'].items())
        for j in spec['jobs']:
            if folder==D/'factor' and j['arm']=='V':continue # interrupted probe replaced by dedicated budget build
            p=Path(j['path'])
            if not (p/'verified.json').exists() and partial:continue
            a=j['arm'];s=j['scene'];i=j['run_id']
            data,err,calls=extract(j,a)
            probe=a not in ARM or (a=='J' and folder!=D)
            if a=='F':
                o,_,_=extract(dict(j,path=j['base']),'O')
                matrix.append(o)
            if not probe:matrix.append(data);fault.extend(err)
            if a in ('old','J'):
                parent=Path(j['base'])
                cfg=read(parent/'scenario.json')
                tr=geo.read_trace(parent)
                same=geo.history_hashes(tr)
                old=read(parent/'verified.json')
                assert old['success']==data['成功'] and old['gap_m']==data['最小净距_m'] and old['ttc_s']==data['最低TTC_s']
                prev=[l for l in (parent/'run.log').read_text(errors='replace').splitlines() if l.startswith('[RP_QP]')]
                cur=[l for l in (p/'run.log').read_text(errors='replace').splitlines() if l.startswith('[RP_QP]')]
                assert same[0]==data['自车运动控制指纹'] and same[1]==data['周车运动指纹'] and prev==cur,(p,same)
                replay.append(dict(场景=s,编号=i,组=a,构建=folder.name,运动指纹一致=1,QP记录一致=1,净距及最低TTC一致=1,原目录=str(parent)))
            if s=='CI-7' and i==1:
                r=calls[0]
                diagnosis.append({**{k:data[k] for k in ['组','成功','车体碰撞','故障停车','原生QP调用','触顶','互补超限且峰值在大边界','不等式超限且峰值在大边界','步长过小','重试次数','首次故障停车_s']},
                  '构建':folder.name,'首帧迭代':r['it'],'首帧原生码':r['hp'],'首帧未屏蔽风险边数':r['enabled'],'首帧驻点':r['stat'],'首帧等式':r['eq'],'首帧不等式':r['ineq'],'首帧互补':r['comp'],'首帧互补峰值边界':r['bound'],'记录':str(p)})
                if a=='V':
                    peak=[]
                    for l in (p/'run.log').read_text(errors='replace').splitlines():
                        if not l.startswith('[PEAK]'):continue
                        t,n,k,row,bd,en,lam,slack,rhs,m=map(float,l.split()[1:])
                        assert abs(abs(lam*slack-rhs)-m)<1e-9*max(m,1e-8)
                        peak.append(dict(时刻_s=t,尝试=n,凝聚段=k,行号=row,边界=bd,有效=en,乘子=lam,内点松弛=slack,右端=rhs,互补残差=m))
                    assert len(peak)==len(calls)
                    save('百次上限互补峰值',peak)
    if partial:
        print('Available',len(matrix),len(diagnosis),len(replay))
        print(pd.DataFrame(matrix).groupby(['场景','组'])[['成功','车体碰撞','故障停车','触顶','步长过小']].sum())
        return
    assert len(matrix)==144 and len(diagnosis)==11 and len(replay)==26
    save('首帧与上限诊断',diagnosis);save('与冻结结果复核',replay);save('异常与重试明细',fault)
    analyze(pd.DataFrame(matrix))

MET=['成功','车体碰撞','故障停车','最小净距_m','最低TTC_s','TET_s','均速_kmh','行程_m','纵向加加速度RMS_mps3','峰值转角_deg','峰值横向加速度_mps2','前车制动段数','规划制动段数','规划状态6刷新帧','故障停车帧数','换道次数']
SUM=MET[:3]+['越界','周车相交','控制帧','求解帧','原生QP调用','外0内0','触顶','步长过小','最终接受但内层非零帧','未重试失败帧','重试次数','重试成功帧','最终非零帧','KKT超限次数','端到端超过25ms帧']
AVG=MET[3:]+['最小路缘余量_m','峰值纵向加速度_mps2','MPC均耗时_ms','MPC的P95_ms','端到端P95_ms']
def analyze(x):
    x['批次']=np.where(x['编号']<=3,'原三组','新增三组')
    x=x.sort_values(['场景','编号','组'])
    for (_,i),g in x.groupby(['场景','编号']):
        assert g['实际种子'].nunique()==1 and len(g)==6 and set(g['组'])==set(ARM)
        inputs=[CASES[k] for k in g['用例名']]
        for key in 'seed actors mu duration_s safety_stage ego_x0_m ego_y0_m ego_v0_mps desired_speed_mps mpc_sample_time_s mpc_intervals scheduled_oracle prediction_mode input_profile planner_mode mcts_iterations mcts_use_risk'.split():
            assert all(r[key]==inputs[0][key] for r in inputs),key
    assert not x[x.组!='O']['最终接受但内层非零帧'].sum()
    save('六方案逐次指标',x)
    stats=[];effects=[];factors=[];deltas=[];outcomes=[]
    for name in SC+['总计','原三组','新增三组']:
        sub=x if name=='总计' else x[(x.场景==name)|(x.批次==name)]
        arms={a:sub[sub.组==a].set_index(['场景','编号','实际种子']).sort_index() for a in ARM}
        assert all(t.index.equals(arms['O'].index) for t in arms.values())
        for a,t in arms.items():
            n=t['原生QP调用'].sum()
            r=dict(范围=name,组=a,方案=ARM[a],组数=len(t),成功率=t['成功'].mean())
            r.update({k:t[k].sum(min_count=1) for k in SUM})
            r.update({k:t[k].mean() for k in AVG})
            r.update(原生收敛率=t['外0内0'].sum()/n,迭代均值=(t['QP平均迭代']*t['原生QP调用']).sum()/n,
                     最差净距_m=t['最小净距_m'].min(),触顶比例=t['触顶'].sum()/n)
            r.update({'标准差_'+k:t[k].std() for k in MET[3:11]})
            stats.append(r)
        dm={}
        for contrast,title in EFFECTS.items():
            y,z=arms[contrast[0]],arms[contrast[2]]
            dm[contrast]=dy=y[MET]-z[MET]
            same=y['自车运动控制指纹']==z['自车运动控制指纹']
            if name=='总计':
                d=dy.reset_index();d['配对']=contrast;d['含义']=title;d['自车运动控制一致']=same.astype(int).values
                deltas.extend(d.to_dict('records'))
            for k in MET:
                diff=dy[k]
                effects.append(dict(范围=name,配对=contrast,含义=title,指标=k,组数=len(diff),参照均值=z[k].mean(),目标均值=y[k].mean(),
                    均值差=diff.mean(),差值之和=diff.sum(),差值标准差=diff.std(),正差=(diff>0).sum(),不变=(diff==0).sum(),负差=(diff<0).sum(),轨迹一致=same.sum()))
        for k in MET:
            val={k0:(v[k].sum() if k in MET[:3] else v[k].mean()) for k0,v in dm.items()}
            phi=(val['J-B']+val['C-D'])/2
            sup=(val['J-C']+val['B-D'])/2
            assert abs(phi+sup+val['D-F']-val['J-F'])<1e-9
            factors.append(dict(范围=name,指标=k,单位口径='次数变化' if k in MET[:3] else '逐次均值差',求解变化=val['F-O'],其他配置=val['D-F'],
               基础监督下CBF=val['C-D'],增强监督下CBF=val['J-B'],无CBF时监督=val['B-D'],有CBF时监督=val['J-C'],
               交互差=val['J-B']-val['C-D'],CBF等权分摊=phi,监督等权分摊=sup,联合减统一第三章=val['J-F'],联合减历史第三章=val['J-O']))
        if name=='总计':
            for idx in arms['O'].index:
                out=dict(场景=idx[0],编号=idx[1],实际种子=idx[2])
                for a,t in arms.items():
                    r=t.loc[idx]
                    out[a]=int(r['成功'])
                    out[a+'_结果']='通过' if r['成功'] else ('碰撞' if r['车体碰撞'] else '故障停车')
                out['CBF等权分摊']=.5*(out['J']-out['B']+out['C']-out['D'])
                out['监督等权分摊']=.5*(out['J']-out['C']+out['B']-out['D'])
                out['组合']=''.join(str(out[k]) for k in 'DCBJ')
                outcomes.append(out)
    save('分场景与总体指标',stats);save('成对差异汇总',effects);save('逐组配对差值',deltas)
    save('CBF与监督贡献分解',factors);save('配对成功模式',outcomes)
    print(pd.DataFrame(stats).iloc[:30][['范围','组','成功','车体碰撞','故障停车','最小净距_m','重试次数','原生QP调用','触顶','步长过小']].to_string(index=False))
    print('OBB max err mm',x['几何复算误差_mm'].max(),'prediction err m',x['重采样最大误差_m'].max())
if __name__=='__main__':
    checks()
    collect('--partial' in sys.argv)
