"""Independent planning and solver checks. Cases with contact or failure always stay in denominators."""
from collect import *
import re
def logs(q):
    item=load(cached(q));m=item['metrics'];p=Path(q['path'])
    tr=geo.read_trace(p)
    data={t:{} for t in ('BOUNDS','MCTS','UCT')}
    for line in (p/'run.log').read_text(errors='replace').splitlines():
        if not line.startswith(('[MCTS]','[UCT]','[BOUNDS]')):continue
        kind=line.split(']')[0][1:]
        v=dict(re.findall(r'(\w+)=([^ ]+)',line))
        if 't' not in v:continue
        t=float(v['t']);assert t not in data[kind]
        data[kind][t]=v
    stat=Counter();bad=[]
    for t,v in data['UCT'].items():
        i=round(t*40)
        assert tr['replanned'][i] and abs(tr['t'][i]-t)<1e-7
        assert int(v['budget'])==300 and int(v['iterations'])<=300
        stat['uct']+=1
        if v['status']=='feasible':
            stat['feasible']+=1
            choice=data['MCTS'][t]
            assert v['decision']==choice['chosen']
            bounds=data['BOUNDS'].get(t,{})
            if bounds.get('status')=='sequence_proven':
                ref=float(v['decision_J'])
                assert np.isfinite(ref)
                assert math.isclose(float(bounds['lower']),ref,rel_tol=1e-10,abs_tol=1e-8)
                assert math.isclose(float(bounds['upper']),ref,rel_tol=1e-10,abs_tol=1e-8)
                stat['bounds']+=1
        else:
            assert v['status']=='infeasible' and v['decision']=='-1' and tr['plan_status'][i]==6
            stat['unavailable']+=1
            bad.append({**key(q),'重规划时刻_s':t,'UCT迭代':v['iterations'],'可行采样':v['successful'],'源':geo.SOURCES[int(tr['control_source'][i])],
                 '规划码':int(tr['plan_status'][i]),'本组成功':m['success'],'首次接触_s':m['first_collision_s'],'首次故障停车_s':m['first_fault_s']})
    if q['arm']=='ch4only':assert not stat['uct']
    else:
        assert stat['uct']==m['replanned'] and stat['unavailable']==m['plan6'],(q['case'],m['plan6'],stat,m['replanned'])
    row=dict(**key(q),重规划刷新=m['replanned'],UCT记录=stat['uct'],找到可行序列=stat['feasible'],上下界相等且等于所选得分=stat['bounds'],
        未找到可行序列=stat['unavailable'],最终成功=m['success'],负h时长_s=m['h_neg_s'],最大松弛=m['slack_max'],原生QP调用=m['qp_total'],
        外0内0=m['outer0_inner0'],外0内1=m['outer0_inner1'],外4内2=m['outer4_inner2'],重试=m['qp_retries'],最终接受内层非零=m['accepted_inner'],
        最终失败帧=m['final_failed'],前车制动帧=m['lead_brake_frames'],规划制动帧=m['plan_brake_frames'],实际求解帧=m['solver_attempts'],
        故障停车帧=m['fault_stop_frames'],轮胎外推=m['tire'],屏障有效帧=m['barrier_frames'],有效帧残差负于阈值=m['barrier_negative'])
    return row,bad
def main():
    test='--partial' in sys.argv
    rr=[];bb=[]
    for q in INDEX:
        if test and not cached(q).is_file():continue
        r,bad=logs(q)
        rr.append(r);bb.extend(bad)
    dig=[]
    for a in ARMS:
        group=[q for q in rr if q['方法']==METHODS[a]]
        row={'方法':METHODS[a],'试验数':len(group)}
        for k in list(group[0])[5:]:
            v=[q[k] for q in group if q[k]!=None]
            row[k]=max(v) if k=='最大松弛' else sum(v) if v else None
        row['出现负h组数']=sum((q['负h时长_s'] or 0)>0 for q in group)
        row['重规划不可行试验数']=sum(q['未找到可行序列']>0 for q in group)
        print(row['方法'],row['试验数'],[row[k] for k in list(row)[2:17]])
        dig.append(row)
    if not test:
        assert len(rr)==180
        write('规划与求解审计.csv',rr);write('规划与求解汇总.csv',dig);write('未找到可行序列的重规划.csv',bb)
if __name__=='__main__':main()
