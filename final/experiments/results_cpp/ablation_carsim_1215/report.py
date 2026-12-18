"""Export the paired comparison tables and interpretation from validated runs."""
from analyze import *
data=read(HERE/'rows.json')
pairs=read(HERE/'paired.json')
M={(r['scene'],r['arm']):r for r in read(HERE/'summary.json')}
def row(s,a):return M[s,a]
def trio(s):return [row(s,a) for a in MAIN]
def inc(a,b,k='min_gap_m'):return 100*(b[k]/a[k]-1)
def sel(s,a):return [r for r in data if r['scene']==s and r['arm']==a]
def fmt(r,k):return f'{r[k]:.3f}'
def score(r):return f"{r['success']}/3"
def table(titles,lines):
    return '\n'.join(['| '+' | '.join(titles)+' |','|:--|'+'--:|'*(len(titles)-1)]+['| '+' | '.join(map(str,v))+' |' for v in lines])
P=[]
add=P.append
add('# CarSim 消融对照 · 第三章、第四章与第五章联合')
add('2026 年 12 月 15 日　·　CarSim 2020　·　当前可视化控制器　·　25 ms × 50　·　每个方法和工况各 3 次')
add('[逐帧曲线与交互表格](逐帧对比.html)　·　[分组统计](按方法汇总.csv)　·　[逐种子结果](逐种子结果.csv)　·　[联合配对变化](联合配对变化.csv)')
ci3,ci4,ci5=trio('CI-7')
br3,br4,br5=trio('BR-02')
add(f"**极限切入达到 15% 的净距改善目标。** 联合方法相对仅第三章提高 {inc(ci3,ci5):.2f}%，绝对增加 {(ci5['min_gap_m']-ci3['min_gap_m'])*100:.2f} cm。BR-02 的主要变化是三次故障停车降为零，均速由 {br3['v_mean_kmh']:.2f} 提高到 {br5['v_mean_kmh']:.2f} km/h。联合全程最小净距较仅第三章变化 {inc(br3,br5):+.2f}%，较仅第四章变化 {inc(br4,br5):+.2f}%。")
add('## 一　跨章节对照')
add('每个净距取单次仿真全程、所有周车的最小有向矩形车体净距，再对三次重复取算术平均。车体相交计 0 m。变化率用两组均值相除。成功次数按“仅第三章 / 仅第四章 / 联合”排列，每项满分为 3。')
lines=[]
for s in SCENES:
    a,b,c=trio(s)
    lines.append([s+' '+NAMES[s],*(fmt(r,'min_gap_m') for r in (a,b,c)),f'{inc(a,c):+.2f}%',f'{inc(b,c):+.2f}%',f"{a['success']} / {b['success']} / {c['success']}"])
add(table(['工况','仅第三章 m','仅第四章 m','联合 m','联合比第三章','联合比第四章','成功次数'],lines))
for subset,title in ((REGULAR,'第三章六工况'),(SCENES,'全部八工况')):
    records=[[r for r in data if r['scene'] in subset and r['arm']==a] for a in MAIN]
    gaps=[avg(t,'min_gap_m') for t in records]
    add(f"{title}按每组同权的净距均值依次为 "+'、'.join(f'{g:.3f}' for g in gaps)+f" m，联合相对仅第三章变化 {100*(gaps[2]/gaps[0]-1):+.2f}%。三种方法成功数依次为 "+'、'.join(str(sum(r['success'] for r in t))+'/'+str(len(t)) for t in records)+'。各工况时长和风险来源不同，汇总均值仅供描述。')
add('### 效率与舒适性')
add('每格依次为仅第三章 / 仅第四章 / 联合。加加速度取车体纵向加速度经三点移动平均后差分的时间加权均方根。横向加速度报告各次绝对峰值的平均。')
def triples(s,k,n=2):return ' / '.join(format(0 if abs(r[k])<.5*10**-n else r[k],f'.{n}f') for r in trio(s))
add(table(['工况','均速 km/h','末速 km/h','纵向加加速度 RMS m/s³','横向加速度峰值 m/s²'],[[s,triples(s,'v_mean_kmh'),triples(s,'v_end_kmh'),triples(s,'jerk_rms',3),triples(s,'ay_max')] for s in SCENES]))
reg=[p for p in pairs if p['scene'] in REGULAR]
add(f"六个常规场景中，联合相对仅第三章的 18 个配对有 {sum(p['ch3_delta_min_gap_m']>.001 for p in reg)} 个净距增加超过 1 mm，{sum(p['ch3_delta_min_gap_m']<-.001 for p in reg)} 个减少超过 1 mm，其余在 ±1 mm 内。三种子均值变化集中在 LC-01。常规联合共观察到 {sum(row(s,'joint_k2')['widened_frames'] for s in REGULAR)} 帧局部扩核。")
add('**LC-01 与上次对照的差异。** 与 [12 月 11 日的联合版本](../ch5_tail_transfer_20261211/carsim_summary.csv)相比，联合相对第三章净距增幅从 14.29% 变为 4.81%。最近车辆均为原车道前车。第二个种子变化最大，旧版 1.510 m，新版 1.210 m。9.250 s 时两版自车状态、幅值和风险裕度相同，CBF 残差由 −0.154856 变为 −0.028225，符合前车核平移补偿方向。前轮转角从 0.031898 变为 0.021981 rad，越过左侧车道分界线从 10.275 s 推迟到 10.700 s。这是时序诊断，多项版本改动同时存在。')
add('### 极限 CI-7 的三次配对')
add(table(['种子','仅第三章 m','仅第四章 m','联合 m','联合比第三章','联合最近时刻 s'],[[a['seed'],*(fmt(x,'min_gap_m') for x in (a,b,c)),f'{inc(a,c):+.2f}%',fmt(c,'closest_t_s')] for a,b,c in zip(*(sel('CI-7',a) for a in MAIN))]))
add(f"联合相对仅第三章的均速变化为 {ci5['v_mean_kmh']-ci3['v_mean_kmh']:+.3f} km/h，纵向加加速度 RMS 从 {ci3['jerk_rms']:.4f} 增至 {ci5['jerk_rms']:.4f} m/s³。三个重复都满足 15% 目标，结论范围限于该触发距离和时长。")
add('### 标准 BR-02 的最近车辆和故障时刻')
add('沿用前车制动事件前 0.5 s 至事件后 2.8 s 的早期窗口。左侧车辆是 2 号车，原前车是 1 号车。后段从窗口结束后算到 20 s。')
add(table(['方法','早期左车净距 m','早期横移峰值 m','后段最小净距 m','全程原前车净距 m','故障停车次数','求解非零帧'],[[LABEL[r['arm']],*(fmt(r,k) for k in ('br_early_left_m','br_early_abs_y_m','br_late_gap_m','slot1_gap_m')),r['fault_runs'],r['solver_nonzero']] for r in trio('BR-02')]))
add('仅第三章的三次故障锁停分别始于 '+'、'.join(f"{r['first_fault_time']:.3f} s" for r in sel('BR-02','ch3only'))+'。三次均在低速时记录到求解器状态 4。各次全程最小净距在锁停之前已出现，不能把净距差异直接归因于停车。第四章保持低速跟驰，联合向左变道并超过原前车，联合的最小净距出现在约 13 s。20 s 截止时联合仍在恢复车速。')
add('## 二　第四章八种控制配置')
add('统一为车道参考和 S3 安全配置。每次成功同时要求无接触、无提前结束、无道路越界、无故障停车、实际调用过求解器且最终求解非零比例低于 5%。失败试验保留在全部均值中。相交后仿真仍会继续，碰撞组的速度和平顺性不可作为优选依据。')
for s in SPECIAL:
    add('### '+s+'　'+NAMES[s])
    lines=[]
    for a in FOUR:
        r=row(s,a)
        lines.append([LABEL[a],score(r),r['collision_obb'],r['offroad'],r['fault_runs'],fmt(r,'min_gap_m'),fmt(r,'worst_gap_m'),f"{r['v_mean_kmh']:.2f}",f"{r['v_end_kmh']:.2f}",fmt(r,'jerk_rms'),fmt(r,'ay_max')])
    add(table(['方法','成功','碰撞','越界','故障停车','平均净距 m','最差净距 m','均速 km/h','末速 km/h','纵向加加速度 RMS m/s³','横向峰值 m/s²'],lines))
    if s=='CI-7':
        add('**第四章单独仍有近擦。** 2.20 m 配置三次均发生车体相交，切换到局部 2.80 m 并保留切入收尾保护后，三次均通过，最差净距约 0.210 m。前方旋转核和预测车体屏障的净距更大，平均横向加速度峰值也更高。预测车体屏障平均最大横移约 3.86 m，当前核 v2 约 2.19 m，两者避让幅度不同。')
    else:
        a,b=row(s,'ellipse'),row(s,'full_k2')
        add(f"**BR 的净距与平顺性需要并列。** 当前核 v2 较椭圆约束的平均净距变化 {inc(a,b):+.2f}%，纵向加加速度 RMS 变化 {inc(a,b,'jerk_rms'):+.2f}%。BR 中 2.20 m 和局部 2.80 m 的轨迹对比见下节。")
add('核 v2 的全程瓶颈是左侧邻车。单看原前车，核 v2 最小净距均值为 3.060 m，椭圆约束为 2.033 m。预测车体屏障在 BR-02 第三次重复的 4.000 s 与左侧 2 号车相交。冲突幅值组前两次与原前车相交，第三次触发故障停车。')
add('## 三　第四章分级保护对照')
add('S1 保留道路边界。S2 增加前车限速、制动监督和紧急制动通道。S3 在 S2 上增加求解故障锁停保护。制动后跟车、前车核平移以及低速求解初始化属于当前核 v2 配置。阶段对照可以检验整套监督通道的贡献。')
add(table(['场景与控制器','阶段','成功','碰撞','故障停车','求解非零帧','平均净距 m','末速 km/h','纵向加加速度 RMS m/s³'],[[s+' '+name,'S'+str(r['stage']),score(r),r['collision_obb'],r['fault_runs'],r['solver_nonzero'],fmt(r,'min_gap_m'),f"{r['v_end_kmh']:.2f}",fmt(r,'jerk_rms')] for s in SPECIAL for name,arms in [('跟踪',('tracking_s1','tracking_s2','tracking')),('核 v2',('k2_s1','k2_s2','full_k2'))] for a in arms for r in [row(s,a)]]))
same=sum(equal_traces(trace(folder('BR-02',i,'k2_220')),trace(folder('BR-02',i,'full_k2')),('ego_x','ego_y','ego_vx','ego_yaw','delta_rad','T_fl','T_fr','T_rl','T_rr')) for i in (1,2,3))
add(f"在 BR-02 中，核 v2 从 S1 到 S2 的碰撞次数由 {row('BR-02','k2_s1')['collision_obb']} 变为 {row('BR-02','k2_s2')['collision_obb']}，S3 为 {br4['collision_obb']}。2.20 m 与 2.80 m 之间有 {same}/3 组的自车位置、航向、纵向速度、转角和四轮扭矩逐采样点相同。")
add('CI-7 中，核 v2 在三个保护阶段均为 3/3，最小净距均值保持 0.218 m。BR-02 中，纯跟踪和核 v2 在 S1 均三次相交，S2 均无相交。因此本批急刹避碰的关键证据指向制动监督。跟踪 S2 的第二次重复出现一次求解非零，仍符合成功判据。S3 对同一次故障执行锁停并记为失败。')
add('## 四　复现与适用范围')
add(table(['场景','时长 s','种子 1','种子 2','种子 3'],[[s,read(anchor(s,1))['duration_s'],*(read(anchor(s,i))['seed'] for i in (1,2,3))] for s in SCENES]))
add('- 72 次跨章节试验、48 次第四章独立试验、24 次额外分级保护试验。第四章 S3 的跟踪、核 v2 结果在分级表中复用。跨章与第四章主方法独立重跑，两场景六对非计时轨迹全部相同。\n- 六个常规场景沿用第三章输入。CI-7 初始车速 60/40 km/h，触发中心距 13 m，变道 3.5 s，初始中心距 35.222 m。标准 BR-02 以前车减速度 5 m/s² 降至 7.2 km/h，未混入缓和 BR。CI-7 沿用原预测方式，其余工况沿用已知周车脚本预测。附着系数 0.85。\n- 跨章使用 ch5kernel 的 ch3only、ch4only、joint_k2。仅第三章使用 MCTS 和跟踪 MPC，保留基础监督。仅第四章跟踪固定车道参考。联合使用 MCTS 和当前第四章控制器。第四章大部分对照使用 ch4kernel，跟踪对照在 CI 用 ch4，在 BR 用 v2ch4，逐项匹配了周车脚本、种子、时长、车速及预测设置。\n- full 是原始 CBF，cbf_only 与它同配置，退役的 risk_cost_only 无有效入口。full_rotated 仅旋转前方车风险核，full_conflict 单独用冲突幅值。核 v2 的两个半径配置同时改变局部扩核和收尾保护。full_preview 是 NP76 预测距离约束，其他组为 NP40。不同控制配置也存在求解设置差异，无法把全部变化归因于单一 CBF 参数。')
add(f"- 全部 {len(data)} 组均有有效指标。提前结束 {sum(r['stopped_early'] for r in data)} 组。按导出的位姿独立复算全周车净距，最大差异 {1000*max(r['obb_diff_m'] for r in data):.3f} mm。控制采样间隔 25 ms，不能排除采样间事件。共 {sum(r['tire_warning'] for r in data)} 组出现轮胎侧向力或回正力矩查表外推。结果仅限仿真和本组种子，不用于实时性验收。")
add('[运行脚本](run.py)　·　[指标复核](analyze.py)　·　[控制器与模型指纹](main_build.json)　·　[第四章构建指纹](four_build.json)　·　[逐次输入、轨迹与日志](runs/)')
(HERE/'结果说明.md').write_text('\n\n'.join(P)+'\n',encoding='utf8')
