# -*- coding: utf-8 -*-
"""Read only verified F/B/J triplets and the archived third chapter named by F.base."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import csv,hashlib,json,argparse
from types import SimpleNamespace
import numpy as np
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent/'p2_matrix_1216'))
import geometry_audit as geo
SC=('CI-7','S5-mixed','LC-01','BR-02')
RUN=(1,2,3,70689,54101,23332)
ARMS=('H','F','B','J')
PAIRS=('HF','FB','FJ','BJ')
def read(p):
    return json.loads(p.read_text(encoding='utf-8-sig'))
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def emit(name,rows):
    with (D/('时序'+name+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for row in rows for k in row)))
        w.writeheader()
        w.writerows(rows)
def first(mask,t):
    i=np.flatnonzero(mask)
    return t[i[0]] if len(i) else None
def trdiff(x,y):
    return ~np.isclose(x,y,rtol=0,atol=0,equal_nan=True)
def load(r,arm,exp,exe):
    p=Path(r['base' if arm=='H' else 'path'])
    old=Path(r['base'])
    assert sha(old/'verified.json')==r['archive'],old
    v=read(p/'verified.json'); s=read(p/'scenario.json')
    rid=r['run_id']; scene=r['scene']; seed=r['seed']; method='ch3only' if arm in 'HF' else 'joint_k2'
    assert s['case']==v['case']==r['case'] and seed==v['seed']==s['seed']
    assert not s['scheduled_oracle'] and not s['oracle_fill'] and s['planner_mode']==0 and s['safety_stage']==3
    assert s['method']==method and s['controller_mask']==(1 if arm in 'HF' else 5)
    if arm!='H':
        assert v['arm']==arm and v['run_id']==rid and v['runner']==exe and v['launcher']==exp['code']
        assert v['intervention']=='lateral_only'
    assert max(v['p1_error_m'],v['p2_error_m'])<1e-7 and not v['invalid_cv']
    for name in ['scenario.json','metrics_ch5kernel_carsim.csv','run.log','mgs_p2.csv','traj/'+r['case']+'.csv','raw5s.npz','mode.npy']:
        assert sha(p/name)==v['files'][name],(p,name)
    m=geo.inspect(p,scene,rid,method)[0]
    assert m['success']==v['success'] and m['collision_obb']==v['collision'] and abs(m['min_gap_m']-v['gap_m'])<1e-7
    z=geo.read_trace(p);t=z['t'];src=z['control_source']
    assert len(t)==v['control_steps']==round(s['duration_s']*40)+1 and np.allclose(t,np.arange(len(t))*.025)
    e=geo.Vehicle(z,'ego_',*geo.EGO)
    act={a['slot']:geo.Vehicle(z,'a%d_'%a['slot'],a['length'],a['width']) for a in s['actors'] if a['active']}
    gaps=np.stack([e.gap(a) for a in act.values()]); gap=gaps.min(axis=0);slot=np.array(list(act))[gaps.argmin(axis=0)]
    assert abs(gap.min()-m['min_gap_m'])<.00031 and t[gap.argmin()]==m['closest_s']
    with np.load(p/'raw5s.npz') as f:
        code=f['code'];good=code>0
        assert len(code)==v['n_obs']==len(t[::2])
        np.testing.assert_allclose(f['times'],t[::2],atol=1e-8)
    mode=np.load(p/'mode.npy')
    assert set(np.unique(mode))<={0,1} and mode.shape==code.shape
    # Compare actual P2 read-back rows at each refresh in time and slot order.
    with (p/'mgs_p2.csv').open('rb') as f:
        head=f.readline()
        payload=[row.split(b',',8) for row in f]
    assert len(payload)==good.sum()==len(code)*len(act)
    assert all(int(row[2])==list(act)[i%len(act)] and abs(float(row[1])-.05*(i//len(act)))<1e-8 for i,row in enumerate(payload))
    packets=np.array([np.fromstring(row[8],sep=',') for row in payload]).reshape(len(code),len(act),61,2)
    assert np.isfinite(packets).all()
    del payload
    logs=(p/'run.log').read_text(encoding='utf-8',errors='replace').splitlines()
    actions={float(x.split()[1][2:]):x.split('actions=')[-1] for x in logs if x.startswith('[MCTS] t=')}
    rp=[x.split() for x in logs if x.startswith('[RP_QP] ')]
    actual=[x.split() for x in logs if x.startswith('[FAIR_QP] ')]
    if arm!='H':
        assert len(actual)==len(rp)>0
        for q,b in zip(rp,actual):
            assert q[1:6]==b[1:6] and b[6]=='50' and b[11:13]==(['50','50'] if arm=='J' else ['0','0']) and b[-3]=='600',(p,b)
    qp={round(float(q[1])*40):tuple(map(int,q[2:6])) for q in rp}
    assert set(qp)==set(np.flatnonzero(z['solver_status']!=-100))
    na=np.full(len(t),np.nan)
    def arr(k):return z.get(k,na)
    valid=arr('barrier_valid')==1
    dual=arr('barrier_max_lower_dual'); bind=arr('barrier_max_binding_dual')
    strong=valid&(dual>1.);bound=valid&(bind>0.)
    assert not (arm!='J' and strong.any()),p
    if arm!='J': bound[:]=False
    key={'场景':scene,'run_id':rid,'种子':seed,'组别':arm}
    ft=lambda mask:first(mask,t)
    summary={**key,'通过':m['success'],'碰撞':int((gap==0).any()),'最小净距_m':m['min_gap_m'],'最近_s':m['closest_s'],'最近槽':m['closest_slot'],'首碰_s':ft(gap==0),'碰撞帧数':int((gap==0).sum()),
        '前车制动_s':ft(src==2),'规划制动_s':ft(src==3),'释放_s':ft(src==5),'故障停车_s':ft(src==4),'规划6_s':ft(z['plan_status']==6),
        '最终求解失败_s':ft(z['solver_status']>0),'重试帧数':sum(q[0]>1 for q in qp.values()),'接受内层非零帧':sum(q[2]!=0 and z['solver_status'][i]==0 for i,q in qp.items()),
        '扩大核覆盖_s':ft(arr('cutin_widened_supported_nodes')>0),'下界乘子超1_s':ft(strong),'绑定且乘子为正_s':ft(bound),'绑定且乘子超1_s':ft(valid&(bind>1.)),
        '下界乘子超1帧数':int(strong.sum()) if arm=='J' else None,'绑定帧数':int(bound.sum()) if arm=='J' else None,
        '峰值下界乘子':np.nanmax(dual[valid]) if valid.any() else None,'最大下界松弛':np.nanmax(arr('barrier_max_lower_slack')[valid]) if valid.any() else None,
        '首次跨线_s':m['lane_times_s'].split(' | ')[0],'车道序列':m['lane_route'],'换道数':m['lane_changes'],'均速_kmh':m['v_mean_kmh'],'加加速度RMS':m['jerk_rms'],
        '观测包数':v['n_obs'],'控制帧数':len(t),'周车指纹':m['actor_history_sha256'],'自车指纹':m['motion_sha256']}
    return SimpleNamespace(**locals())
def snapshot(x,i,reason):
    z=x.z;a=x.act[x.slot[i]]
    val=lambda k:z[k][i] if k in z and np.isfinite(z[k][i]) else None
    return {**x.key,'时刻_s':x.t[i],'取样依据':reason,'最近槽':int(x.slot[i]),'净距_m':x.gap[i],'碰撞':int(x.gap[i]==0),'自车X_m':x.e.x[i],'自车Y_m':x.e.y[i],'航向_deg':np.degrees(x.e.yaw[i]),
            '目标X减自车X_m':a.x[i]-x.e.x[i],'目标Y减自车Y_m':a.y[i]-x.e.y[i],'目标航向_deg':np.degrees(a.yaw[i]),'纵速_mps':val('ego_vx'),'前轮角_deg':np.degrees(z['delta_rad'][i]),'左前轮_Nm':val('T_fl'),'右前轮_Nm':val('T_fr'),'左后轮_Nm':val('T_rl'),'右后轮_Nm':val('T_rr'),
            '控制源':geo.SOURCES[int(x.src[i])],'规划码':int(z['plan_status'][i]),'首动作':int(z['plan_a0'][i]),'刷新动作序列':x.actions.get(x.t[i]),'求解码':int(z['solver_status'][i]),'末次原生码':x.qp.get(i,(None,)*4)[2],
            '有效复评':val('barrier_valid'),'下界乘子最大值':val('barrier_max_lower_dual'),'绑定乘子最大值':val('barrier_max_binding_dual'),'最小残差':val('barrier_min_residual'),
            '最小残差节点':val('barrier_min_stage'),'下界松弛最大值':val('barrier_max_lower_slack'),'扩大核覆盖节点':val('cutin_widened_supported_nodes')}
def pair(x,y):
    t=x.t; a=x.z;b=y.z
    assert np.array_equal(t,y.t) and x.s['actors']==y.s['actors']
    assert all(x.v[k]==y.v[k] for k in ('checkpoint','policy','service','projection'))
    f=lambda mask:first(mask,t)
    diff=lambda k:trdiff(a[k],b[k])
    multiple=lambda names:np.logical_or.reduce([diff(k)for k in names])
    delta=abs(a['delta_rad']-b['delta_rad'])
    torque=np.max([abs(a[k]-b[k])for k in ('T_fl','T_fr','T_rl','T_rr')],axis=0)
    dx=abs(x.e.x-y.e.x);dy=abs(x.e.y-y.e.y)
    rs=[ti for ti in sorted(set(x.actions)|set(y.actions)) if x.actions.get(ti)!=y.actions.get(ti)]
    err=np.max(np.abs(x.packets-y.packets),axis=(1,2,3))
    row={'场景':x.scene,'run_id':x.rid,'种子':x.seed,'对照':x.arm+y.arm,'周车同轨':int(x.m['actor_history_sha256']==y.m['actor_history_sha256']),'自车同轨':int(x.m['motion_sha256']==y.m['motion_sha256']),
         '首个命令差_s':f((delta>0)|(torque>0)),'首个显著命令差_s':f((delta>.001)|(torque>1.)),'转角差超0.001rad_s':f(delta>.001),'轮矩差超1Nm_s':f(torque>1.),
         '自车状态差_s':f(multiple(['ego_'+k for k in ('x','y','yaw','vx','vy','r')])),'横向差超1cm_s':f(dy>.01),'纵向差超1cm_s':f(dx>.01),
         '控制源首差_s':f(diff('control_source')),'首动作首差_s':f(diff('plan_a0')),'动作序列首差_s':rs[0] if rs else None,'规划码首差_s':f(diff('plan_status')),
         '修正模式首差_s':first(np.any(x.mode!=y.mode,axis=1),t[::2]),'P2日志首差_s':first(err>0,t[::2]),'P2差超1mm_s':first(err>.001,t[::2]),
         '净距差_m':y.m['min_gap_m']-x.m['min_gap_m'],'成功差':y.m['success']-x.m['success'],'最大横向差_m':max(dy),'横向差RMS_m':np.sqrt(np.mean(dy**2)),
         '甲最近时刻_s':x.m['closest_s'],'甲最近时乙净距_m':y.gap[x.gap.argmin()],'甲最近时乙减甲Y_m':y.e.y[x.gap.argmin()]-x.e.y[x.gap.argmin()]}
    if x.m['collision_obb']:
        k=x.gap.argmin()+1
        row['至甲首碰帧前含本帧命令相同']=int(not ((delta[:k]>0)|(torque[:k]>0)).any())
        row['甲首碰时乙同帧接触']=int(y.gap[k-1]==0)
    if y.arm=='J':
        row['联合下界乘子超1_s']=f(y.strong);row['联合绑定_s']=f(y.bound)
        chk=row['首个显著命令差_s']
        if chk is not None:
            row['截至分叉帧P2最大差_m']=np.max(err[t[::2]<=chk])
            i=round(chk*40);row.update({'分叉时联合最大下界乘子':y.dual[i] if y.valid[i] else None,'分叉时联合最大绑定乘子':y.bind[i] if y.valid[i] else None,'分叉时联合最大松弛':y.arr('barrier_max_lower_slack')[i] if y.valid[i] else None,
                '分叉时甲控制':geo.SOURCES[int(x.src[i])],'分叉时乙控制':geo.SOURCES[int(y.src[i])],'分叉帧前P2日志相同':int(row['P2日志首差_s'] is None or row['P2日志首差_s']>=chk)})
    return row
def fmt(x):return '—' if x is None else f'{x:.3f}'
def table(z):
    return '|'+'|'.join(map(str,z))+'|'
def report(sums,pairs,acc,partial):
    lines=['# CBF 下界屏蔽与统一求解策略的闭环时序','',
        ('阶段结果仅含已核验的完整配对。' if partial else '四场景各六个种子，全部纳入。')+'每个种子取三次本批复验，另由 F 指定的基准档案读取一次历史第三章。','',
        'H 是历史第三章。F 是第三章统一求解策略，屏蔽未使用边界并启用严格检查等策略。B 沿用第五章，仅屏蔽 CBF 下界。J 是第五章完整配置。比较 CBF 下界时以 B、J 为主。F、B 之间还存在跟车、制动监督等逻辑差异。','',
        '## 同种子结果','',
        '记录格式为通过数 / 碰撞数 / 平均最小净距（m）。平均值包含失败。控制故障可导致无碰撞失败。','',
        '|场景|每组次数|H|F|B|J|B 与 J 周车同轨次数|','|---|---:|---:|---:|---:|---:|---:|']
    for s in SC:
        rows=[r for r in sums if r['场景']==s];n=len(rows)//4
        if not n:continue
        cells=[s,n]
        for a in ARMS:
            rr=[r for r in rows if r['组别']==a]
            cells.append(f"{sum(r['通过'] for r in rr)} / {sum(r['碰撞'] for r in rr)} / {np.mean([r['最小净距_m'] for r in rr]):.5f}")
        cells.append(sum(r['周车同轨'] for r in pairs if r['场景']==s and r['对照']=='BJ'))
        lines.append(table(cells))
    lines+=['','## B 与 J 首次分叉（s）','',
        '命令首差按轨迹保存精度比较前轮角和四轮扭矩。越阈时刻要求转角差超过 0.001 rad 或单轮扭矩差超过 1 N·m，只用于区分微小数值差，未做显著性检验。首动作指 MCTS 当前首段编号。P2 逐包比较 C++ 回读的 61 个未来点，列出任一坐标差超过 1 mm 的首包。空项表示未出现。','',
        '|场景|种子|命令首差|命令越阈|J 下界乘子 > 1|J 复评绑定|P2 差 > 1 mm|首动作首差|控制源首差|J 减 B 净距 / m|','|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for r in pairs:
        if r['对照']=='BJ':
            lines.append(table([r['场景'],r['种子'],*[fmt(r.get(k)) for k in ('首个命令差_s','首个显著命令差_s','联合下界乘子超1_s','联合绑定_s','P2差超1mm_s','首动作首差_s','控制源首差_s')],f"{r['净距差_m']:+.5f}"]))
    lines+=['','## 统一求解策略及第五章其余逻辑的影响（s）','',
            '比较 H 与 F 可判断统一数值策略后命令是否在接触前改变。比较 F 与 B 可判断两种配置在 CBF 下界均关闭时是否已经分叉。首碰列为该臂的首次接触。','',
            '|场景|种子|H/F 命令首差|H 首碰|F 首碰|F/B 命令首差|F/B 首动作首差|F/B 控制源首差|B 首碰|','|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for k in range(0,len(pairs),4):
        hf,fb=pairs[k:k+2];h,f,b=sums[k:k+3]
        lines.append(table([hf['场景'],hf['种子'],*[fmt(v) for v in (hf['首个命令差_s'],h['首碰_s'],f['首碰_s'],fb['首个命令差_s'],fb['首动作首差_s'],fb['控制源首差_s'],b['首碰_s'])]]))
    lines+=['','## 碰撞与控制来源（s）','',
        '按 25 ms 采样帧复算有向车身矩形，表内每行仅记该次运行的首次接触。若同帧多个目标接触，列出全部槽位。首次接触可能发生于相邻两采样点之间。','',
        '|场景|种子|组别|接触槽|前车制动|首碰|首碰时控制源|首碰时规划码|首次规划码 6|首次故障停车|首碰前一帧净距 / m|','|---|---:|---|---:|---:|---:|---|---:|---:|---:|---:|']
    for row in acc:
        lines.append(table([row['场景'],row['种子'],row['组别'],row['首碰槽'],fmt(row['前车制动_s']),fmt(row['首碰_s']),row['首碰控制源'],row['首碰规划码'],fmt(row['规划6_s']),fmt(row['故障停车_s']),fmt(row['前一帧净距_m'])]))
    lines+=['','## 各场景时序解释','']
    for s in SC:
        pp=[r for r in pairs if r['场景']==s and r['对照']=='BJ']
        if not pp:continue
        n=len(pp)
        agree=sum(r.get('联合下界乘子超1_s') is not None and r['联合下界乘子超1_s']==r['首个命令差_s'] for r in pp)
        bs=sum(r['联合绑定_s'] is not None for r in pp)
        early=sum(r['首个命令差_s'] is not None and (r['首动作首差_s'] is None or r['首动作首差_s']>r['首个命令差_s']) for r in pp)
        ndiff=sum(r['首个命令差_s'] is not None for r in pp)
        text=f"- **{s}**　B 与 J 的 {n} 对中有 {ndiff} 对命令出现差异，其中 {agree} 对与 J 下界乘子首次超过 1 同帧，{early} 对在命令首差时尚无首动作编号差。{bs}/{n} 次 J 出现复评绑定。"
        get=lambda a:[r for r in sums if r['场景']==s and r['组别']==a]
        if s=='CI-7':
            same=sum(h['首碰_s'] is not None and h['首碰_s']==f['首碰_s']==b['首碰_s'] for h,f,b in zip(get('H'),get('F'),get('B')))
            text+=f" H、F、B 同种子同帧首次接触共 {same} 组。"
            text+=f" B 的首次接触帧中，规划状态仍为 0 且为前车制动的有 {sum(r['场景']==s and r['组别']=='B' and r['首碰规划码']==0 and r['首碰控制源']=='lead_brake' for r in acc)} 组。"
        if s=='S5-mixed':
            text+=f" F 失败而 B 通过的有 {sum(f['通过']<b['通过'] for f,b in zip(get('F'),get('B')))} 组。该类通过变化应与恢复 CBF 下界的效应分开。"
            ff=[r for r in acc if r['场景']==s and r['组别']=='F']
            text+=f" F 的 {len(ff)} 次首碰中，{sum(r['规划6_s'] is not None and r['规划6_s']<r['首碰_s'] and r['首碰控制源']=='plan_brake' for r in ff)} 次在规划码 6 之后且发生于规划制动期间。"
        if s=='LC-01':
            text+=f" H、F、B 的自车运动和控制逐帧全同有 {sum(h['自车指纹']==f['自车指纹']==b['自车指纹']for h,f,b in zip(get('H'),get('F'),get('B')))}/{n} 组。J 比 B 最小净距平均变化 {np.mean([r['净距差_m']for r in pp]):+.5f} m。"
        if s=='BR-02':
            text+=f" B 未接触但未通过共 {sum(not b['通过'] and not b['碰撞'] for b in get('B'))} 组。全局净距取最近目标，目标可能为旁车。"
        hf=[r for r in pairs if r['场景']==s and r['对照']=='HF' and '至甲首碰帧前含本帧命令相同' in r]
        if hf:text+=f" H 首碰时及此前，H 与 F 的保存命令逐帧相同有 {sum(r['至甲首碰帧前含本帧命令相同'] for r in hf)}/{len(hf)} 组。"
        lines.extend([text,''])
    lines+=['## 诊断边界','',
        'NP40 在一个时域节点内使用合成 CBF 行。J 的下界乘子大于 1 用于识别明显的二次规划对偶信号，1 是分析阈值，未改求解器。复评绑定沿用 mpc_controller.cpp 的判据，即返回轨迹上任一节点 |非线性残差 + 下界松弛| ≤ 10⁻⁴ 且对应乘子为正。线性化 QP 的大乘子与非线性复评可能不同步，不能用后者缺席推断 CBF 没有影响。各列极值可能来自不同节点，不能把最小残差和最大松弛相加重构绑定。','',
        'B 仍计算几何覆盖与非线性残差，实际下界是否启用由 FAIR_QP 的逐次掩码计数核对。H 与 F 无该诊断。相同输入策略下，自车状态变化可改变后续网络输入，配对差包含闭环反馈。','',
        '[运行事件](时序运行事件.csv)记录全部通过与失败。[首碰复核](时序首碰复核.csv)保留首次接触的几何和控制信息。[配对分叉](时序配对分叉.csv)的两字母代码按后者减前者计算。[关键帧](时序关键帧.csv)以四组相同时间截取命令、状态、最近目标、QP 和 CBF 记录。','']
    (D/'时序碰撞与控制复核.md').write_text('\n'.join(lines),encoding='utf-8')
def main(partial):
    exp=read(D/'experiment.json');jobs=[x for x in exp['jobs'] if x['arm']in ('F','B','J')]
    assert exp['build']==sha(D/'build.json') and exp['code']==sha(D/'run.py')
    db={(x['scene'],x['run_id'],x['arm']):x for x in jobs}
    assert len(jobs)==len(db)==72 and set(db)=={(s,i,a) for s in SC for i in RUN for a in 'FBJ'}
    exe=sha(D/'fair.exe');sums=[];pairs=[];hits=[];frames=[]
    for s in SC:
        for rid in RUN:
            jj=[db[s,rid,a] for a in 'FBJ']
            if not all((Path(j['path'])/'verified.json').is_file() for j in jj):
                if partial:continue
                raise RuntimeError(f'Missing verified triplet {s} {rid}')
            assert len({j['seed'] for j in jj})==1 and jj[1]['base']==jj[2]['base']
            g={a:load(db[s,rid,'F' if a=='H' else a],a,exp,exe)for a in ARMS}
            assert g['J'].m['motion_sha256']==geo.history_hashes(geo.read_trace(Path(jj[2]['base'])))[0]
            markers={}
            def mark(v,k):
                if v is not None:markers.setdefault(round(v*40),[]).append(k)
            for a,x in g.items():
                sums.append(x.summary)
                for k in ('最近_s','首碰_s','前车制动_s','规划6_s','释放_s','故障停车_s','下界乘子超1_s','绑定且乘子为正_s','扩大核覆盖_s'):
                    mark(x.summary[k],a+k[:-2])
                if x.m['collision_obb']:
                    i=x.gap.argmin()
                    mark(x.t[i-1] if i else None,a+'首碰前帧')
                    hits.append({**x.key,'首碰槽':','.join(str(k) for k,z in zip(x.act,x.gaps) if z[i]==0),'首碰_s':x.t[i],'前一帧净距_m':x.gap[i-1] if i else None,
                                 '首碰控制源':geo.SOURCES[int(x.src[i])],'首碰规划码':int(x.z['plan_status'][i]),'首碰动作':int(x.z['plan_a0'][i]),'首碰求解码':int(x.z['solver_status'][i]),'前车制动_s':x.summary['前车制动_s'],'规划6_s':x.summary['规划6_s'],'故障停车_s':x.summary['故障停车_s'],
                                 '同帧J净距_m':g['J'].gap[i],'同帧J减本组横位_m':g['J'].e.y[i]-x.e.y[i],'同帧J减本组纵位_m':g['J'].e.x[i]-x.e.x[i]})
            for a,b in PAIRS:
                row=pair(g[a],g[b]);pairs.append(row)
                for k in ('首个命令差_s','首个显著命令差_s','首动作首差_s','动作序列首差_s','控制源首差_s','P2差超1mm_s'):
                    mark(row[k],a+b+k[:-2])
            for idx,why in sorted(markers.items()):
                frames.extend(snapshot(x,idx,'、'.join(why)) for x in g.values())
    assert len(sums)>0 and (partial or len(sums)==len(pairs)==96)
    emit('运行事件',sums);emit('配对分叉',pairs);emit('首碰复核',hits);emit('关键帧',frames);report(sums,pairs,hits,partial)
    print('verified',len(sums)//4,'triplets plus archived controls,',len(hits),'sampled first contacts')
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--partial',action='store_true',help='Use only complete verified triplets')
    main(parser.parse_args().partial)
