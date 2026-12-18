"""Three-arm performance, measures of spread, paired effects and numerical trace checks."""
from measure import *
VERIFIED={}
from statistics import mean,stdev,median
NUM={
'min_gap_m':'最小净距_m','min_ttc_s':'最低TTC_s','tet_s':'TET_s','min_thw_s':'最小THW_s','min_edge':'最小路缘余量_m',
'v_mean_kmh':'均速_kmh','v_end_kmh':'末速_kmh','peak_kmh':'峰速_kmh','dx_m':'行程_m','t_goal_s':'达250m用时_s',
'lane_changes':'换道次数','plan_switches':'规划切换次数','max_abs_y':'最大横移_m','jerk_rms':'纵向加加速度RMS_mps3',
'ax_max':'峰值纵向加速度_mps2','ay_max':'峰值横向加速度_mps2','delta_max_deg':'峰值转角_deg',
'h_min':'最小h','h_neg_s':'负h时长_s','cbf_res_min':'最小CBF残差','slack_max':'最大松弛','rnorm_max':'峰值归一风险',
'risk_exposure':'累计风险','plan_risk_exposure':'规划风险积分','plan_risk_mean':'规划平均风险','lead_brake_episodes':'前车制动段数',
'plan_brake_episodes':'规划制动段数','lead_speed_cap_frames':'跟车限速帧数','lead_brake_frames':'前车制动帧数','plan_brake_frames':'规划制动帧数',
'fault_stop_frames':'故障停车帧数','holding_frames':'保持停车帧数','infeasible_ratio':'最终求解非零比例',
'ctrl_ms_mean':'控制均耗时_ms','ctrl_ms_p95':'控制P95_ms','ctrl_ms_max':'控制最大耗时_ms','plan_ms_mean':'规划均耗时_ms',
'plan_ms_max':'规划最大耗时_ms','mpc_ms_mean':'MPC均耗时_ms','mpc_ms_p95':'MPC的P95_ms','mpc_ms_max':'MPC最大耗时_ms',
'pred_ms_mean':'内部预测均耗时_ms','sqp_mean':'SQP均迭代','e2e_mean':'端到端均耗时_ms','e2e_p95':'端到端P95_ms','e2e_max':'端到端最大耗时_ms',
'wall_s':'整个仿真墙钟_s','duration_s':'仿真时长_s'}
FLAGS={'success':'成功','collision_obb':'车体碰撞','fault':'故障停车','offroad':'越界','stopped_early':'提前终止','bg_hit':'周车相交','tire':'轮胎外推','h_violation':'出现负h'}
COUNTS={'frames':'控制帧','solver_attempts':'求解帧','skipped_solver_frames':'跳过求解帧','final_failed':'最终非零帧','qp_total':'原生QP调用',
'outer0_inner0':'外0内0','outer0_inner1':'外0内1','outer4_inner2':'外4内2','inner_nonzero':'内层非零','outer_nonzero':'外层非零','qp_retries':'重试次数',
'accepted_inner':'最终接受但内层非零帧','replanned':'重规划帧','plan6':'规划状态6刷新帧','net':'网络轨迹','lat':'触发轨迹','hist_cv':'未满历史包',
'invalid_cv':'网络无效回退包','over25':'端到端超过25ms帧','over50':'端到端超过50ms帧','barrier_frames':'屏障有效帧','barrier_negative':'残差低于负1e-6的有效帧'}
DETAIL={'case':'用例名','closest_slot':'最近目标槽','closest_s':'最近时刻_s','lane_route':'车道序列','lane_times_s':'越线时刻_s','first_collision_s':'首次碰撞_s',
'first_fault_s':'首次故障停车_s','obb_gap_m':'几何复算净距_m','obb_error_mm':'几何复算误差_mm','p12_error':'重采样最大误差_m','motion_sha256':'自车运动控制指纹',
'actor_history_sha256':'周车运动指纹','calls_by_status':'外内层状态计数','path':'归档目录'}
SRC={'patch':'本次补跑','regression':'候选回归','fair':'公平性复验','direct':'直接复用','equivalent':'逐包等效复用'}
GROUPS=[(s,[s]) for s in SC]+[('重点四场景',FOC),('常规六场景',REG),('全部',SC)]
BATCH=[('全部六组',list(range(1,7))),('原3组',[1,2,3]),('新3组',[4,5,6])]
def subset(d,fields):return {v:d.get(k) for k,v in fields.items()}
def vals(g,k):return [r[k] for r in g if r.get(k)!=None and math.isfinite(r[k])]
def avg(g,k):
    z=vals(g,k);return mean(z) if z else None
def div(y,x):return y/x if x and y!=None else None
def ratio(y,x):return 100*(y/x-1) if x and y!=None else None
def retrieve(partial=False):
    groups={};seen={}
    for j in range(0,len(INDEX),3):
        triplet=INDEX[j:j+3]
        if partial and not all(cached(q).is_file() for q in triplet):continue
        data=[]
        for q in triplet:
            info=load(cached(q));m=info['metrics']
            assert info['collector']==SELF and VERIFIED[q['case']]==info['stamp']
            assert all(q[k]==m[k] for k in ['scene','run_id','i','seed','case','arm','path'])
            assert m['collision']==m['collision_obb']
            data.append(info);seen[q['case']]=info
        refs=[CASES[q['case']] for q in triplet]
        for field in 'seed actors mu duration_s safety_stage ego_x0_m ego_y0_m ego_v0_mps desired_speed_mps mpc_sample_time_s mpc_intervals scheduled_oracle prediction_mode input_profile'.split():
            assert all(ref[field]==refs[0][field] for ref in refs)
        groups[(m['scene'],m['i'])]=data
    return groups,seen
def summarize(label,cohort,a,g,full):
    r=dict(范围=label,批次=cohort,方法=METHODS[a],试验数=len(g))
    if not g:return r
    r.update({v+'数':sum(z[k] for z in g) for k,v in FLAGS.items()})
    r.update(成功率_pct=r['成功数']/len(g)*100,发生最终非零组数=sum(t['final_failed']>0 for t in g),
       低TTC暴露组数=sum(t['tet_s']>0 for t in g),到250m组数=len(vals(g,'t_goal_s')),不同自车轨迹数=len(set(t['motion_sha256'] for t in g)))
    r.update({v:avg(g,k) for k,v in NUM.items()})
    for k in ['min_gap_m','min_ttc_s','tet_s','v_mean_kmh','jerk_rms','delta_max_deg','ay_max']:
        z=vals(g,k);name=NUM[k]
        r['样本标准差_'+name]=stdev(z) if len(z)>1 else None
        r['中位数_'+name]=median(z)
        r['最差_'+name]=(min if k in ('min_gap_m','min_ttc_s','v_mean_kmh') else max)(z)
    r.update({v+'合计':sum(vals(g,k)) if vals(g,k) else None for k,v in COUNTS.items()})
    times=np.array([x for t in g for x in full[t['case']]['latency_ms']]);times.sort()
    r.update(合并P95_ms=times[math.ceil(len(times)*.95)-1],合并P99_ms=times[math.ceil(len(times)*.99)-1],
        超周期率_pct=100*float(np.mean(times>25)),内层非零率_pct=100*r['内层非零合计']/r['原生QP调用合计'],
        修正占比_pct=100*r['触发轨迹合计']/r['网络轨迹合计'],净距最大复核误差_mm=max(t['obb_error_mm'] for t in g),
        重采样最大误差_m=max(t['p12_error'] for t in g))
    return r
def pair(left,right):
    a,b=left['metrics'],right['metrics']
    ev=lambda obj:(obj['metrics'],obj['times'],np.array(obj['y']))
    w=geo.compare(ev(left),ev(right))
    result=dict(场景=a['scene'],批次=COHORT[a['i']<=3],编号=a['run_id'],实际种子=a['seed'],基准=METHODS[a['arm']],对照=METHODS[b['arm']],
        基准成功=a['success'],对照成功=b['success'],挽回失败=int(b['success']>a['success']),新增失败=int(b['success']<a['success']),
        周车逐帧一致=int(a['actor_history_sha256']==b['actor_history_sha256']),自车运动与控制一致=int(a['motion_sha256']==b['motion_sha256']),
        基准车道=a['lane_route'],对照车道=b['lane_route'],横向轨迹RMS差_m=w['y_rms_m'],最大横移差_m=w['y_max_diff_m'],最大越线时差_s=w['lc_dt_max_s'])
    for f in ('t0_2','g5_2','t0_3','g5_1'):
        result[f+'_pass']=w.get(f+'_pass');result[f+'_failed']=w.get(f+'_failed')
    for k,v in {**FLAGS,**NUM}.items():
        x,y=a[k],b[k];result['基准_'+v]=x;result['对照_'+v]=y
        result['差值_'+v]=y-x if x!=None and y!=None else None
        if k in ['min_gap_m','min_ttc_s','v_mean_kmh','jerk_rms','delta_max_deg','dx_m','ay_max']:result['变化_pct_'+v]=ratio(y,x)
    return result
def delta(label,cohort,base,target,ps):
    out=dict(范围=label,批次=cohort,基准=METHODS[base],对照=METHODS[target],配对数=len(ps))
    for k in ('基准成功','对照成功','挽回失败','新增失败','周车逐帧一致','自车运动与控制一致','t0_2_pass','g5_2_pass','t0_3_pass','g5_1_pass'):
        z=vals(ps,k);out[k]=sum(z) if z else None
    for k,v in NUM.items():
        valid=[q for q in ps if q['差值_'+v]!=None]
        u=avg(valid,'基准_'+v);w=avg(valid,'对照_'+v)
        out['配对均差_'+v]=avg(valid,'差值_'+v)
        if k in ('min_gap_m','min_ttc_s','tet_s','v_mean_kmh','jerk_rms','delta_max_deg','dx_m','ay_max','min_edge','t_goal_s'):
            out['基准_'+v]=u;out['对照_'+v]=w;out['均值变化_pct_'+v]=ratio(w,u);out['有效对_'+v]=len(valid)
            out['升_'+v]=sum(q['差值_'+v]>1e-9 for q in valid);out['降_'+v]=sum(q['差值_'+v]<-1e-9 for q in valid)
    return out
def compile_data(partial=False):
    sets,full=retrieve(partial)
    allm=[h['metrics'] for h in full.values()]
    labels=[];pairs=[];deltas=[];success=[];wide=[]
    specs=[(0,2),(1,2),(0,1)]
    for group in sets.values():
        for l,r in specs:pairs.append(pair(group[l],group[r]))
    for batch,nums in BATCH:
        for name,scenes in GROUPS:
            sel=[m for m in allm if m['scene'] in scenes and m['i'] in nums]
            if not sel:continue
            table=dict(范围=name,批次=batch,各方法组数=len(sel)//3)
            for a in ARMS:
                g=[x for x in sel if x['arm']==a]
                z=summarize(name,batch,a,g,full);labels.append(z)
                success.append(summarize(name,batch,a,[x for x in g if x['success']],full))
                for k in ('成功数','车体碰撞数','故障停车数','越界数','最小净距_m','样本标准差_最小净距_m','最差_最小净距_m','最低TTC_s','TET_s','均速_kmh','纵向加加速度RMS_mps3','峰值转角_deg','合并P95_ms','超周期率_pct'):
                    table[k+'_'+METHODS[a]]=z[k]
            for l,r in specs:
                x,y=ARMS[l],ARMS[r]
                items=[z for z in pairs if z['场景'] in scenes and (batch=='全部六组' or z['批次']==batch) and z['基准']==METHODS[x] and z['对照']==METHODS[y]]
                assert len(items)==len(sel)//3
                change=delta(name,batch,x,y,items);deltas.append(change)
                if r==2:
                    for k in ['配对均差_最小净距_m','均值变化_pct_最小净距_m','配对均差_最低TTC_s','配对均差_TET_s','配对均差_均速_kmh','配对均差_纵向加加速度RMS_mps3']:
                        table['联合对'+METHODS[x]+'_'+k]=change[k]
            wide.append(table)
    for r in labels:
        if r['批次']=='全部六组' and r['范围'] in FOC+['常规六场景','全部']:print(r['范围'],r['方法'],r['成功数'],r['试验数'],*[round(r[k],5) for k in ('最小净距_m','最低TTC_s','TET_s','均速_kmh','纵向加加速度RMS_mps3')])
    if partial:return
    assert len(sets)==60 and len(full)==180 and len(labels)==len(deltas)==117 and len(pairs)==180
    write('三章对照主表.csv',wide)
    write('分层指标及离散度.csv',labels)
    write('仅成功子集.csv',success)
    write('三章逐次明细.csv',[dict(**key(m),来源=SRC[m['source']],**subset(m,{**FLAGS,**NUM,**COUNTS,**DETAIL})) for m in allm])
    write('配对变化汇总.csv',deltas)
    write('同种子逐对差值.csv',pairs)
    write('求解器逐次审计.csv',[{**key(m),**subset(m,COUNTS),'出现状态组合':m['calls_by_status']} for m in allm])
    write('重试及外层异常.csv',[r for h in full.values() for r in h['qp_bad']])
    write('车体几何与最近目标.csv',[{**key(m),**{k:m.get(k) for k in ['closest_s','closest_slot','closest_dx_m','closest_dy_m','min_gap_m','obb_gap_m','obb_error_mm','min_edge','bg_hit','bg_min_m','lane_route','lane_times_s','first_fault_s','first_collision_s',*[f'slot{i}_gap_m' for i in range(1,6)]]}} for m in allm])
    write('对照来源索引.csv',[dict(**key(q),来源=SRC[q['source']],用例=q['case'],目录=q['path'],归档指纹=full[q['case']]['stamp']) for q in INDEX])

