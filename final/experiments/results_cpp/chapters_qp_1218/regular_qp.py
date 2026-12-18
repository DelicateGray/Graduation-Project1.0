"""Python -B -X utf8 regular_qp.py [--partial]
Audit the 60 third-chapter pairs and 36 regular-scene triples without starting the simulator.
--partial checks completed records and renders previews in memory, without publishing files.
"""
from pathlib import Path
import argparse,csv,sys,itertools,hashlib
from collections import Counter
from statistics import mean
from functools import lru_cache
sys.dont_write_bytecode=True
D=Path(__file__).resolve().parent
OLD=D.parent/'mgs_lateral_6seed'
F=D.parent/'mpc_fair_1218'
sys.path.insert(0,str(OLD))
import regular_check as rc
from regular_check import (np,geo,check,read,sha,read_csv,fmt,ident,label,Canvas,INK,SUB,TEAL,
                           WARN,FAINT,MINT,PEACH,GRAY,RULE,POSE,CONTROLS,C3,C4,JOINT,SCENES,IDS)
H,OLD_IDX,CASES=rc.context()
SC=(*SCENES,'CI-7','BR-02','S1-dense','S5-mixed')
CODE=('原第三章','新第三章','第四章','第五章联合')
SOURCES=('常规控制','前车限速','前车制动','规划制动','故障停车','制动释放')
def write(name,data):
    check(bool(data),name)
    with (D/('常规'+name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,list(dict.fromkeys(k for r in data for k in r)))
        writer.writeheader();writer.writerows(data)
def key(r):return r['场景'],r['运行编号']
def pick(data,s=None,c=None):
    return [r for r in data if (s is None or r['场景']==s or (s=='常规' and r['场景'] in SCENES) or
        (s=='其他' and r['场景'] not in SCENES)) and (c is None or r.get('基准代码')==c)]
def new_index(partial):
    f=D/'index.json'
    if not f.exists() and partial:return {}
    card=read(D/'manifest.json')
    check(card['index']==sha(f) and card['cases']==H['cases']==sha(D/'cases.json'),'Matrix digests')
    check(card['history_runner']==H['runner'] and card['runner']==sha(F/'recheck/fair.exe') and
          card['instrumented']==sha(F/'fair.exe') and card['launcher']==sha(D/'run_matrix.py'),'Build mismatch')
    idx=read(f)
    result={(r['scene'],r['run_id'],r['arm']):r for r in idx}
    check(len(result)==len(idx)==len(set(r['path'] for r in idx)), 'Duplicate record')
    check(set(result)<=set(OLD_IDX) and (partial or len(result)==180),'Matrix dimension')
    for k,r in result.items():
        ref=OLD_IDX[k]
        check((r['seed'],r['case'])==(ref['seed'],ref['case']),k)
        if k[2]!=C3:check(Path(r['path'])==Path(ref['path']),k)
        if r.get('reuse'):check(bool(r.get('archive_sha256')),k)
    return result
@lru_cache(None)
def digest_runner(p):return sha(p)
def frame_hash(t,tr,cols):
    a=np.column_stack([t,*(tr[k] for k in cols)]).astype('<f8',copy=False)
    a[a==0.]=0.
    h=hashlib.sha256(('t,'+','.join(cols)+'\n').encode('ascii'))
    h.update(a.tobytes(order='C'))
    return h.hexdigest()
def qp_trace(log,tr,m):
    calls=[l.split()[1:] for l in log if l.startswith('[RP_QP] ')]
    tally=Counter();times=[];iters=[];rescue=[];caps=[];final=[];bad=[]
    for t0,g in itertools.groupby(calls,lambda z:z[0]):
        t=float(t0);k=round(t*40);frames=list(g)
        check(abs(tr['t'][k]-t)<1e-7 and 1<=len(frames)<=2,(k,frames))
        times.append(k)
        for no,(_,attempt,outer,inner,n,*_) in enumerate(frames,1):
            check(no==int(attempt) and 0<=int(n)<=50,frames)
            check(inner!='1' or n=='50',frames)
            tally[int(outer),int(inner)]+=1
            iters.append(int(n))
            if inner=='1':caps.append(t)
        status=int(tr['solver_status'][k])
        if len(frames)>1:rescue.append(t)
        if status==0 and frames[-1][3]!='0':bad.append(t)
        if status!=0:final.append(t)
    check(times==list(np.flatnonzero(tr['solver_status']!=-100)),'Mismatch in solver clock')
    check(len(times)==m['solver_attempts'] and len(final)==m['solver_nonzero'],'Status mismatch')
    return dict(求解帧=len(times),跳过帧=len(tr['t'])-len(times),QP调用=len(calls),原生成功=sum(n for (_,i),n in tally.items() if not i),
        触顶次数=len(caps),步长过小=sum(n for (_,i),n in tally.items() if i==2),触顶首时刻_s=caps[0] if caps else None,
        最高迭代=max(iters,default=0),平均迭代=mean(iters) if iters else None,重试次数=len(rescue),
        重试时刻_s='、'.join(f'{v:.3f}' for v in rescue),接受内层非零=len(bad),最终非零=len(final),
        最终非零首时刻_s=final[0] if final else None,外层与内层次数=' '.join(f'{a}/{b}={n}' for (a,b),n in sorted(tally.items())))
def probe(r,code):
    d=Path(r['path']);s,i,m,k=r['scene'],r['run_id'],r['arm'],r['case']
    q=read(d/'verified.json');cfg=read(d/'scenario.json');cmd=read(d/'command.json')
    check(q['case']==k and q['seed']==r['seed']==cfg['seed'] and cfg==CASES[k],d)
    check(cfg['method']==m and q['checkpoint']==H['model'] and all(q[a]==H[a] for a in ('service','adapter','policy','projection')),d)
    check(q['intervention'] in ('lateral_only','history_3s') and q['modes'][2]==0,d)
    check(cmd['env']['RP_QP_TRACE']=='1' and digest_runner(Path(cmd['runner']))==q['runner'],d)
    check(read(d/'finished.json')['returncode']==0,d)
    if r.get('archive_sha256'):check(r['archive_sha256']==sha(d/'verified.json'),d)
    build='旧归档'
    if code==1:
        check(m==C3 and q['intervention']=='lateral_only' and q['runner'] in
              (digest_runner(F/'fair.exe'),digest_runner(F/'recheck/fair.exe')),d)
        if q['runner']==digest_runner(F/'fair.exe'):
            check(cmd['env'].get('FAIR_ARM')=='F' and r['source']=='fair',d);build='F 诊断版'
        else:
            check(r['source'] in ('regression','patch'),d)
            if r['source']=='patch':check(q['launcher']==cmd['launcher']==sha(D/'run_matrix.py'),d)
            build='候选独立版'
    else:check(q['runner']==H['original_runner' if m==JOINT and i<=3 else 'runner'],d)
    for name in ('scenario.json','command.json','finished.json','raw5s.npz','run.log','metrics_ch5kernel_carsim.csv','traj/'+k+'.csv'):
        check(sha(d/name)==q['files'][name],(d,name))
    raw,=read_csv(d/'metrics_ch5kernel_carsim.csv')
    met={a:rc.num(raw[a]) for a in (*rc.FIELDS,*rc.FLAGS)}
    check(met['success']==q['success'] and q['gap_m']==met['min_gap_m'] and q['ttc_s']==met['min_ttc_s'],d)
    geo_info=geo.inspect(d,s,i,m)
    g,lane,_,bg,events,_=geo_info
    tr=geo.read_trace(d);t=tr['t']
    packets=rc.audit_packet(d,q,m)
    check(len(t)==q['control_steps'] and np.allclose(t[::2],packets['ts'],rtol=0,atol=1e-8),d)
    ttc,low=rc.ttc_audit(tr,cfg,met)
    log=(d/'run.log').read_text(errors='replace').splitlines()
    qp=qp_trace(log,tr,met)
    plans={}
    for line in log:
        if line.startswith('[MCTS] '):
            v=dict(x.split('=',1) for x in line.split()[1:])
            plans[float(v['t'])]=(v['actions'],float(v['y_end']))
    fails=(tr['replanned']>0)&(tr['plan_status']==6)
    line={**ident(s,i,cfg['seed']),'方案':CODE[code],'构建':build,'控制帧':len(t),'终点_s':t[-1],**qp,
          '求解器程序SHA256':q['runner'],'自车状态控制SHA256':g['motion_sha256'],
          '自车状态SHA256':frame_hash(t,tr,POSE),'控制SHA256':frame_hash(t,tr,CONTROLS),
          '周车SHA256':g['actor_history_sha256'],'横向触发条数':q['modes'][1],
          '实驶路线':g['lane_route'],'越线时刻_s':g['lane_times_s'],'最近目标':g['closest_slot'],'最近时刻_s':g['closest_s'],
          '复算误差_mm':g['obb_error_mm'],'首碰_s':g['first_collision_s'],'首次故障停车_s':g['first_fault_s'],
          '前车制动时段_s':rc.seq(t,tr['control_source']==2),'规划制动时段_s':rc.seq(t,tr['control_source']==3),
          '首个规划失败_s':rc.first(t,fails),'未找到可行序列':int(fails.sum()),'周车相交':g['bg_hit'],
          '核验记录SHA256':sha(d/'verified.json'),'路径':d.relative_to(D.parent).as_posix(),**ttc}
    line.update({name:met[a] for a,name in {**rc.FIELDS,**rc.FLAGS}.items()})
    # The event list excludes solver metadata and CPU timing.
    ev=[]
    def event(kind,t0,t1=None,n=1,tag=''):
        ev.append({**ident(s,i,cfg['seed']),'方案':CODE[code],'事件':kind,'起点_s':t0,'末采样_s':t0 if t1 is None else t1,'帧数':n,'对象或方向':tag})
    for a in events:event(SOURCES[a['source']],a['start_s'],a['last_sample_s'],a['frames'])
    route=g['lane_route'].split('→')
    for j,x in enumerate(lane):event('越线',x,tag='→'.join(route[j:j+2]))
    for a,b in rc.runs(low):event('TTC低于2秒',t[a],t[b],b-a+1)
    for x in t[fails]:event('规划未找到可行序列',x)
    if g['first_collision_s'] is not None:event('首碰',g['first_collision_s'])
    event('净距最小',g['closest_s'],tag=f"A{g['closest_slot']}")
    if ttc['最低TTC时刻_s'] is not None:event('TTC最低',ttc['最低TTC时刻_s'],tag=f"A{ttc['最低TTC目标']}")
    ev.sort(key=lambda z:(z['起点_s'],z['事件']))
    return dict(path=d,method=m,line=line,cfg=cfg,g=geo_info,tr=tr,t=t,m=met,plans=plans,packets=packets,events=ev)

def history(a,b):
    """Compare old and new Ch3 with the same scene/seed, preserving censored endpoints."""
    c=rc.compare(a,b)
    check(c['周车共同段相同'],('Background drift',a['path'],b['path']))
    x,y=a['line'],b['line']
    n=c['共同时刻帧数']
    def maxdiff(k):return float(np.max(np.abs(a['tr'][k][:n]-b['tr'][k][:n])))
    def event_key(z):return [(e['事件'],e['起点_s'],e['末采样_s'],e['对象或方向']) for e in z['events']]
    r={**ident(y['场景'],y['运行编号'],y['实际种子']),'新程序':y['构建'],
        '状态同':int(x['自车状态SHA256']==y['自车状态SHA256']),'控制同':int(x['控制SHA256']==y['控制SHA256']),
        '状态控制同':c['自车状态控制逐帧同'],'周车同':c['周车逐帧同'],'事件同':int(event_key(a)==event_key(b)),
        '首个控制差异_s':c['自车控制首异_s'],'首个状态差异_s':c['自车状态首异_s'],'首个预测差异_s':c['最终预测首异_s'],
        '首个动作序列差异_s':c['规划动作序列首异_s'],'共同时刻帧数':n,'等时长':c['等时长'],
        '状态差异帧':c['自车状态差异帧数'],'控制差异帧':c['自车控制差异帧数'],
        '纵向位置最大差_m':maxdiff('ego_x'),'横向位置最大差_m':maxdiff('ego_y'),
        '纵向速度最大差_mps':maxdiff('ego_vx'),'前轮转角最大差_rad':maxdiff('delta_rad'),
        '扭矩最大差_Nm':max(maxdiff(k) for k in CONTROLS if k.startswith('T_')),
        '控制来源差异帧':int((a['tr']['control_source'][:n]!=b['tr']['control_source'][:n]).sum())}
    check(r['状态控制同']==int(r['状态同'] and r['控制同']),'Motion comparison')
    for k in ['成功','触顶次数','步长过小','QP调用','最高迭代','平均迭代','重试次数','接受内层非零','最终非零',
              '控制帧','车体碰撞','首碰_s','首次故障停车_s','首个规划失败_s','实驶路线','越线时刻_s',
              '前车制动时段_s','规划制动时段_s','前车应急帧','规划应急帧','故障停车帧','周车相交',
              '最近目标','最近时刻_s','最低TTC目标','最低TTC时刻_s','低TTC采样区间_s','横向触发条数',
              '净距_m','最低TTC_s','TET_s','均速_kmh','纵向加加速度RMS_mps3','前轮转角峰值_deg','控制SHA256','自车状态SHA256','自车状态控制SHA256']:
        r['旧'+k]=x[k];r['新'+k]=y[k]
    for k in ('净距差_m','最低TTC差_s','TET差_s','均速差_kmh','纵向加加速度差_mps3','转角差_deg','横向RMS差_m',
              '最大越线时差_s','新增失败','恢复成功','横向加速度峰值差_mps2'):
        r[k]=c[k]
    return r
def audit(idx,partial):
    records=[];hist=[];pairs=[];events=[]
    for s in SC:
        for i in IDS:
            names=(C3,C4,JOINT) if s in SCENES else (C3,)
            if partial and not all((s,i,m) in idx and (Path(idx[s,i,m]['path'])/'verified.json').is_file() for m in names):
                continue
            z=[probe(OLD_IDX[s,i,C3],0)]+[probe(idx[s,i,m],j) for j,m in enumerate(names,1)]
            for trial in z:records.append(trial['line']);events+=trial['events']
            hist.append(history(*z[:2]))
            if s not in SCENES:continue
            for base in z[1:3]:
                pair=rc.compare(base,z[3])
                check(pair['周车共同段相同'],(s,i,'Target edit'))
                pair['基准']=CODE[1 if base['method']==C3 else 2]
                pair['判据用途']='验收' if base['method']==C3 else '同阈值参考'
                pair['新旧第三章状态控制同']=hist[-1]['状态控制同']
                pairs.append(pair)
    if not partial:
        check(len(records)==192 and len(hist)==60 and len(pairs)==72,'Missing evidence')
        check(sum(x['新程序']=='F 诊断版' for x in hist)==20,'Expected 20 diagnostic runs')
        check(sum(x['旧QP调用'] for x in hist)==53841 and sum(x['旧触顶次数'] for x in hist)==53824,'Legacy audit')
    return records,hist,pairs,events
def total(rr,k):return int(sum(r[k] for r in rr))
def count(rr,k):return sum(bool(r[k]) for r in rr)
def delta(rr,k,sign=1):return sum(r[k]*sign<0 for r in rr)
def avg(rr,k):return mean(r[k] for r in rr)
def pstat(rr):
    return f"{delta(rr,'净距差_m')} / {delta(rr,'最低TTC差_s')} / {delta(rr,'TET差_s',-1)}"
def timestr(t):
    return '—' if t is None else f"{t:.3f}"
def history_summary(hist):
    rows=[]
    for scene in [*SC,'常规','其他',None]:
        rs=pick(hist,scene)
        if not rs:continue
        row={'范围':scene or '全部','组数':len(rs)}
        for field in ('旧成功','新成功','恢复成功','新增失败','状态控制同','状态同','控制同','事件同','周车同',
                      '旧车体碰撞','新车体碰撞','旧触顶次数','新触顶次数','旧步长过小','新步长过小','旧QP调用','新QP调用',
                      '旧重试次数','新重试次数','旧接受内层非零','新接受内层非零','旧最终非零','新最终非零'):
            row[field]=total(rs,field)
        for k in ('旧首次故障停车_s','新首次故障停车_s','旧首个规划失败_s','新首个规划失败_s'):
            row[k.replace('_s','组数')]=sum(r[k] is not None for r in rs)
        for k,d in (('净距差_m',1),('最低TTC差_s',1),('TET差_s',-1),('均速差_kmh',1),
                    ('纵向加加速度差_mps3',-1),('转角差_deg',-1)):
            row['平均'+k]=avg(rs,k);row[k+'不利组数']=delta(rs,k,d)
        rows.append(row)
    return rows
def compact(v,n=3):
    return '·' if v==0 else fmt(v,n,True)

def regular_grid(pairs):
    lookup={(r['场景'],r['运行编号'],r['基准代码']):r for r in pairs}
    rows=pick(pairs,c=C3)
    fields=[('净距 m','净距差_m',5,1),('TTC s','最低TTC差_s',5,1),('TET s','TET差_s',3,-1),
            ('均速 km/h','均速差_kmh',4,1),('加加速度 %','纵向加加速度变化_pct',2,-1),('转角 %','转角变化_pct',2,-1)]
    labels=[('场景',130),('批次',100),('实际种子',169),('新旧三章',148),('对三章 RMS',164),('T0-2',105),('G5-2',105)]
    w=150;top=300;rh=48;left=46
    end=top+rh*len(rows)+len(set(r['场景'] for r in rows))*10
    W=2*left+sum(x[1] for x in labels)+2*len(fields)*w+20
    art=Canvas(W,end+171)
    art.left(left,61,'常规六场景    |    联合控制相对两个单独章节的变化',42,INK,True)
    art.text(W-left,62,f"联合对新第三章    T0-2    {total(rows,'T0-2通过')} / {len(rows)}       G5-2    {total(rows,'G5-2通过')} / {len(rows)}",27,INK,True,align='right')
    art.left(left,127,'数值为联合减去对应基准。新旧三章列比较相同种子的自车状态与控制。RMS 为联合对新第三章的横向轨迹差，单位 m。',25,SUB)
    for i,(v,color) in enumerate([('有利',TEAL),('不利',WARN),('相同',GRAY)]):
        x=W-530+i*160;art.box(x,117,21,21,color);art.left(x+31,127,v,23,INK,True)
    x=left
    for name,cw in labels:
        art.box(x,178,cw-2,114,INK);art.text(x+cw/2,235,name,24,'white',True,w=cw-10);x+=cw
    for name,ink in [('联合 − 新第三章单独','#245967'),('联合 − 第四章单独',INK)]:
        x+=10;art.box(x,178,w*len(fields)-2,54,ink);art.text(x+len(fields)*w/2,205,name,26,'white',True)
        for title,*_ in fields:
            art.box(x,232,w-2,60,'#E1EBF0');art.text(x+w/2,262,title,22,INK,True,w=w-12);x+=w
    y=top
    for scene in SCENES:
        part=pick(rows,scene)
        if not part:continue
        art.box(left,y,labels[0][1]-2,rh*len(part)-1,FAINT)
        art.text(left+labels[0][1]/2,y+rh*len(part)/2,scene,27,INK,True,True)
        for r in part:
            x=left+labels[0][1];neutral='#F6F9FB' if r['运行编号']<=3 else '#EDF3F6'
            vals=[r['批次'][0]+str(r['序号']),r['实际种子'],'同' if r['新旧第三章状态控制同'] else '有差异',
                  fmt(r['横向RMS差_m'],4),'通过' if r['T0-2通过'] else '未达','通过' if r['G5-2通过'] else '未达']
            for j,(value,(_,cw)) in enumerate(zip(vals,labels[1:])):
                bad=value=='未达' or (j==3 and r['横向RMS差_m']>.20)
                art.box(x,y,cw-2,rh-1,PEACH if bad else neutral)
                art.text(x+cw/2,y+rh/2,value,22,WARN if bad else TEAL if j>=4 else INK,j>=4,j in (1,3),w=cw-8)
                x+=cw
            for m in (C3,C4):
                x+=10;z=lookup[scene,r['运行编号'],m]
                for _,key,precision,direction in fields:
                    v=z[key];sense=v*direction if v is not None else 0
                    art.box(x,y,w-2,rh-1,MINT if sense>0 else PEACH if sense<0 else neutral)
                    if sense or v is None:
                        art.text(x+w/2,y+rh/2,fmt(v,precision,True),22,TEAL if sense>0 else WARN if sense<0 else SUB,True,True,w=w-9)
                    else:art.box(x+w/2-3,y+rh/2-3,6,6,'#9AAEB8')
                    x+=w
            y+=rh
        y+=10
    art.line(left,end,W-left,end,RULE)
    for j,(head,text) in enumerate([
        ('配对','原 1–3 与新 1–3 为两批运行编号，每行使用同一场景、实际种子和周车脚本。两批不交叉配对。'),
        ('指标','净距与 TTC 取全程最小值，TTC 封顶 10 s。TET 累计 TTC 低于 2 s 的时间。百分比为纵向加加速度 RMS 和前轮转角峰值相对基准的变化。'),
        ('判读','颜色仅表示单项方向。净距、TTC 和均速上升，TET、加加速度和转角下降标绿。灰点表示归档值相同。两项一致性判据只对照新第三章。')]):
        art.left(left,end+33+j*51,head,24,INK,True);art.left(left+104,end+33+j*51,text,24,SUB)
    return art.finish()
def version_grid(hist):
    table=history_summary(hist)
    table=[q for q in table if q['范围'] in SC or q['范围']=='全部']
    cols=[('场景',181),('组数',85),('成功',156),('首碰组',136),('故障组',136),('触顶调用',218),
          ('重试',133),('最终非零',144),('接受内层非零',217),('状态同',129),('控制同',129),('事件同',129),('首次控制差异 s',212)]
    width=sum(x[1] for x in cols)
    h=60;top=222;end=top+h*len(table);W=width+92
    art=Canvas(W,end+216)
    art.left(46,57,'第三章跟踪控制    |    修改求解设置后，哪些记录发生了变化',39,INK,True)
    art.left(46,114,'箭头由旧版指向新版。前三个结果列按试验组统计，求解状态按调用或帧统计。右侧逐帧核对档案，最后一列为该场景最早分歧。',24,SUB)
    x=46
    for title,cw in cols:
        art.box(x,155,cw-2,62,INK)
        art.text(x+cw/2,186,title,23,'white',True,w=cw-10);x+=cw
    y=top
    for q in table:
        s=q['范围'];rr=pick(hist,None if s=='全部' else s)
        t=min((r['首个控制差异_s'] for r in rr if r['首个控制差异_s'] is not None),default=None)
        fmt_pair=lambda key:f"{q['旧'+key]:,} → {q['新'+key]:,}"
        values=[s,q['组数'],*[fmt_pair(k) for k in ('成功','车体碰撞','首次故障停车组数','触顶次数','重试次数','最终非零','接受内层非零')],
                q['状态同'],q['控制同'],q['事件同'],timestr(t)]
        x=46
        for j,(val,(_,cw)) in enumerate(zip(values,cols)):
            bg=MINT if s=='全部' else '#F4F8FA' if s in SCENES else '#E6EFF3'
            color=INK
            if j in (5,8) and q['新触顶次数' if j==5 else '新接受内层非零']==0:color=TEAL
            if j in (9,10,11) and val!=q['组数']:bg,color='#F8EEDC','#865114'
            if j in (3,4) and q['新车体碰撞' if j==3 else '新首次故障停车组数']>0:color=WARN
            art.box(x,y,cw-2,h-2,bg)
            art.text(x+cw/2,y+h/2,val,24,color,s=='全部' or j in (0,5,8),j in (1,9,10,11,12),w=cw-10);x+=cw
        y+=h
    art.line(46,end,W-46,end,RULE)
    for j,(head,txt) in enumerate([
      ('求解','触顶为 HPIPM 状态 1 且迭代 50 次。最终非零指重试后仍未通过的求解帧。接受内层非零指执行端返回 0、该帧末次 QP 状态非零。'),
      ('轨迹','状态同、控制同、事件同为两版相同的组数。控制含前轮转角、四轮扭矩和控制来源。指纹用实测 CSV 精度且不含耗时。'),
      ('事件','比较越线、控制接管、低 TTC、规划失败、首碰和极值对应目标及时刻。两版动作略有差别时，仍可能出现相同的事件。'),
      ('解释','常规场景列于上部，其余为 CI-7、BR-02、S1 和 S5。相同组数低只表示记录改变，安全性需结合首碰、净距、TTC 等判断。')]):
        art.left(46,end+33+j*49,head,23,INK,True);art.left(146,end+33+j*49,txt,23,SUB)
    return art.finish()

def report(records,hist,pairs):
    core=pick(hist,'常规');third=pick(pairs,c=C3);fourth=pick(pairs,c=C4)
    hcount=len(hist);n=len(core)
    if not n:return '尚无常规场景三章完整对照。'
    lc=pick(third,'LC-01')
    out=['# 常规六场景与第三章求解设置核查','',
         f"**同种子第三章对照。** 常规场景 {total(core,'状态控制同')}/{n} 组的自车运动与控制逐帧相同，"
         f"{total(core,'事件同')}/{n} 组的事件记录相同。达到 QP 迭代上限的调用从 {total(core,'旧触顶次数'):,} 次变为 "
         f"{total(core,'新触顶次数'):,} 次。新增失败 {total(core,'新增失败')} 组，恢复成功 {total(core,'恢复成功')} 组。",'',
         f"**联合对新第三章。** T0-2 通过 {total(third,'T0-2通过')}/{n}，G5-2 通过 {total(third,'G5-2通过')}/{n}。"
         f"最小车体净距降低 {delta(third,'净距差_m')} 组，最低 TTC 降低 {delta(third,'最低TTC差_s')} 组，"
         f"TET 增加 {delta(third,'TET差_s',-1)} 组。纵向加加速度 RMS 增加 {delta(third,'纵向加加速度差_mps3',-1)} 组，"
         f"前轮转角峰值增加 {delta(third,'转角差_deg',-1)} 组。",'',
         f"**联合对第四章。** 净距降低 {delta(fourth,'净距差_m')}/{n} 组，最低 TTC 降低 {delta(fourth,'最低TTC差_s')}/{n} 组，"
         f"TET 增加 {delta(fourth,'TET差_s',-1)}/{n} 组。实驶车道顺序改变 {n-total(fourth,'车道顺序相同')} 组，"
         f"最小净距对应目标改变 {sum(r['基准净距目标']!=r['联合净距目标'] for r in fourth)} 组。"
         '两种控制的路线及制动过程不同，需结合事件判断单项差值。','',
         '![逐种子常规对照](常规三章逐种子对照.png)','',
         '## 新旧第三章的数值状态与闭环行为','',
         f"十个场景共核对 {hcount} 对。达到内层上限的调用从 {total(hist,'旧触顶次数'):,}/{total(hist,'旧QP调用'):,} 次变为 "
         f"{total(hist,'新触顶次数'):,}/{total(hist,'新QP调用'):,} 次，接受内层非零的帧从 {total(hist,'旧接受内层非零'):,} 变为 {total(hist,'新接受内层非零'):,}。"
         f"新版仍有 {total(hist,'新步长过小')} 次步长过小、{total(hist,'新重试次数')} 次额外求解和 {total(hist,'新最终非零')} 帧最终非零。"
         f"成功从 {total(hist,'旧成功')}/{hcount} 变为 {total(hist,'新成功')}/{hcount}，有 {total(hist,'新增失败')} 组新增失败、{total(hist,'恢复成功')} 组恢复成功。",'',
         '![第三章新旧版本对照](常规及其余场景第三章新旧对照.png)','']
    for s in ('CI-7','S5-mixed'):
        rs=pick(hist,s)
        hits=[r for r in rs if r['旧首碰_s'] is not None]
        if not rs:continue
        out+=[f"- {s} 旧版首碰 {len(hits)} 组，新版首碰 {sum(r['新首碰_s'] is not None for r in rs)} 组。"
              f"旧版发生碰撞的组中，{sum(r['旧首碰_s']==r['新首碰_s'] for r in hits)} 组首碰时刻保持，"
              f"{sum(r['首个控制差异_s'] is None or r['首个控制差异_s']>r['旧首碰_s'] for r in hits)} 组直至旧版首碰当帧控制均相同。"]
    rs=pick(hist,'BR-02')
    fault=[r for r in rs if r['旧首次故障停车_s'] is not None and r['新首次故障停车_s'] is not None]
    if fault:
        dt=lambda r:r['新首次故障停车_s']-r['旧首次故障停车_s']
        z=max(fault,key=lambda r:abs(dt(r)))
        out+=[f"- BR-02 有 {len(fault)} 组新旧版本均进入故障停车，其中提前 {sum(dt(r)<0 for r in fault)} 组，"
              f"延后 {sum(dt(r)>0 for r in fault)} 组。变化幅度最大的 {label(z)} 从 {z['旧首次故障停车_s']:.3f} s 变为 "
              f"{z['新首次故障停车_s']:.3f} s，均速变化 {z['均速差_kmh']:+.4f} km/h。"]
    rs=pick(hist,'S1-dense')
    if rs:
        out+=[f"- S1-dense 有 {sum(r['控制来源差异帧']>0 for r in rs)}/{len(rs)} 组控制来源不同，"
              f"净距平均变化 {avg(rs,'净距差_m')*1000:+.2f} mm，最低 TTC 平均变化 {avg(rs,'最低TTC差_s'):+.5f} s，"
              f"TET 平均变化 {avg(rs,'TET差_s'):+.3f} s。不同种子可产生相同交通轨迹，重复结果不宜视为独立工况。"]
    out+=['','## 联合方案在常规场景的逐组差值','',
          '每项先对单次闭环取值，再对同种子差值做算术平均。下表最后一列依次为净距下降、最低 TTC 下降、TET 上升的组数。','',
          '| 基准 | 场景 | 组数 | 净距 m | TTC s | TET s | 均速 km/h | 纵向加加速度 RMS m/s³ | 前轮转角峰值 ° | 不利组数 |',
          '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for data in (third,fourth):
        for s in (*SCENES,None):
            rs=pick(data,s)
            if not rs:continue
            out+=[f"| {rs[0]['基准']} | {s or '合计'} | {len(rs)} | "+' | '.join(fmt(avg(rs,k),n,True) for k,n in
                   [('净距差_m',5),('最低TTC差_s',5),('TET差_s',4),('均速差_kmh',4),('纵向加加速度差_mps3',6),('转角差_deg',5)])+f" | {pstat(rs)} |"]
    if lc:
        bad=[r for r in third if not r['G5-2通过']]
        out+=['','## LC-01 与其他未达项','',
              f"LC-01 共 {len(lc)} 组，新旧第三章有 {total(lc,'新旧第三章状态控制同')} 组自车运动及控制逐帧相同，"
              f"联合相对新第三章有 {sum(not r['T0-2通过'] for r in lc)} 组未通过 T0-2、{sum(not r['G5-2通过'] for r in lc)} 组未通过 G5-2。"
              f"控制首次不同的 {sum(r['自车控制首异_s'] is not None for r in lc)} 组中，"
              f"{sum(r.get('首次控制分歧前及当拍预测相同',0) for r in lc)} 组在此前及当拍的最终预测均一致。"
              f"两章都未触发预测修正的有 {sum(not (r['基准修正条数'] or r['联合修正条数']) for r in lc)} 组。"
              '对新旧第三章状态控制一致的组，原有闭环差异在调整求解设置后仍然存在。下表包括全部 LC-01 及其余未通过 G5-2 的组。','',
              '| 试验 | 控制首异 s | 预测首异 s | 净距差 m | TTC 差 s | 均速差 % | 纵向加加速度差 % | 峰值转角差 % | T0-2 未达项 | G5-2 未达项 |',
              '|---|---:|---:|---:|---:|---:|---:|---:|---|---|']
        for r in lc+[r for r in bad if r['场景']!='LC-01']:
            out+=[f"| {label(r)} | {timestr(r['自车控制首异_s'])} | {timestr(r['最终预测首异_s'])} | "+
                  ' | '.join(fmt(r[k],d,True) for k,d in [('净距差_m',5),('最低TTC差_s',5),('均速变化_pct',3),('纵向加加速度变化_pct',3),('转角变化_pct',3)])+
                  f" | {r['T0-2未达项'] or '—'} | {r['G5-2未达项'] or '—'} |"]
        if bad:
            r=max(bad,key=lambda x:x['转角变化_pct'])
            out+=['',f"未达组中转角相对增幅最大的是 {label(r)}，转角峰值 {r['基准前轮转角峰值_deg']:.5f}° → {r['联合前轮转角峰值_deg']:.5f}°，"
                  f"纵向加加速度 RMS {r['基准纵向加加速度RMS_mps3']:.5f} → {r['联合纵向加加速度RMS_mps3']:.5f} m/s³，"
                  f"越线时刻 {r['基准越线时刻_s'] or '—'} → {r['联合越线时刻_s'] or '—'} s。"
                  '速度与行程采用双向一致性阈值，增加超过上限也属于未达。']
    out+=['','## 核验范围','',
      f"- 新第三章使用 {sum(r['新程序']=='候选独立版' for r in hist)} 组独立候选版和 {sum(r['新程序']=='F 诊断版' for r in hist)} 组 F 诊断版。"
      '四、五章沿用同一种子的原六种子归档。仅配对相同场景、实际种子及周车脚本。原批运行编号为 1、2、3，新批为 70689、54101、23332。两批不交叉作差。每条闭环独立接收实时观测。',
      '- 核对程序及记录摘要、场景、权重、修正开关、预测时钟与逐帧周车状态。控制采样 25 ms，观测采样 50 ms。自车状态哈希含时间及位置、航向和速度等 6 个状态量，控制哈希含时间、转角、四轮扭矩和控制来源。归一化正负零，排除耗时与数值状态。完全相同仅适用于 CSV 记录精度。',
      f"- 按 25 ms 的有向矩形复算车体净距，最大误差 {max(r['复算误差_mm'] for r in records):.4f} mm。差值和阈值以原始指标文件为准。TTC 封顶 10 s，TET 累计 TTC 小于 2 s 的时间。各极值的目标和时刻可能不同。事件相同按类型、起止时刻及对象匹配，不表示极值数值完全一致。",
      '- QP 调用含重试。HPIPM 状态 1 且迭代 50 次记为触顶，状态 2 记为步长过小。跳过求解的 −100 不计入失败。接受内层非零按末次原生 QP 状态和该帧最终状态复核。触顶本身不能证明不可行。实际试验成败沿用原指标。',
      '- 仅联合对新第三章按项目 T0-2、G5-2 验收。T0-2 要求等时长、横向 RMS 差 ≤ 0.20 m、换道次数相同、均速相对差绝对值 ≤ 1%、纵向加加速度 RMS 增幅 ≤ 5%、规划切换次数差绝对值 ≤ 1。G5-2 另要求路线相同、越线时差 ≤ 0.50 s、到 250 m 用时相对差绝对值 ≤ 2%、行程相对差绝对值 ≤ 1%、转角峰值增幅 ≤ 5%、净距不降、碰撞不增。未到达 250 m 计不满足。第四章仅列指标比较，CSV 同阈值列供参考。','',
      '[第三章新旧逐对](常规及其余场景第三章新旧逐对.csv) · [按场景汇总](常规及其余场景第三章新旧汇总.csv) · [常规逐对](常规联合相对三四章.csv) · [逐次核验](常规及其余场景逐次核验.csv) · [事件记录](常规及其余场景事件.csv)','']
    return '\n'.join(out)
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--partial',action='store_true',help='Verify only completed pairs and render in memory')
    args=ap.parse_args()
    check(__debug__,'Run without -O to keep historical assertions active')
    rows,h,p,ev=audit(new_index(args.partial),args.partial)
    print('Third chapter pairs',len(h),'regular triples',len(p)//2,'records',len(rows),'events',len(ev))
    if not h:return
    s=history_summary(h)
    for a in s:
        print(a['范围'],a['组数'],'motion=',a['状态控制同'],'events=',a['事件同'],'caps=',a['旧触顶次数'],'->',a['新触顶次数'],'accepted=',a['新接受内层非零'])
    rc.status(p)
    fig=version_grid(h)
    g=regular_grid(p) if p else None
    md=report(rows,h,p)
    if args.partial:
        print('Partial validation only. No files saved.')
        return
    write('及其余场景第三章新旧逐对',h)
    write('及其余场景第三章新旧汇总',s)
    write('及其余场景逐次核验',rows)
    write('及其余场景事件',ev)
    write('联合相对三四章',p)
    fig.save(D/'常规及其余场景第三章新旧对照.png',dpi=(180,180))
    g.save(D/'常规三章逐种子对照.png',dpi=(180,180))
    (D/'常规六场景与第三章求解核验.md').write_text(md,encoding='utf8')
if __name__=='__main__':main()

