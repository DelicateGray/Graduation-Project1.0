"""Prediction-source controls, all with frozen ch3only. Diagnostic replay only."""
from collect import *
LABELS=['原P2场景预测','未修正六维MGS','横向活动触发修正']
def point(p,sid,label):
    cfg=load(p/'scenario.json')
    tr=geo.read_trace(p);g=geo.inspect(p,'CI-7',sid,'ch3only')[0]
    views=[json.loads(line) for line in (p/(cfg['case']+'.jsonl')).read_text().splitlines()]
    assert len(views)==151 and cfg['controller_mask']==1 and cfg['planner_mode']==0
    log=(p/'run.log').read_text(errors='replace').splitlines()
    act={float(s.split()[1][2:]):s.split('actions=')[-1] for s in log if s.startswith('[MCTS] t=')}
    ix=dict(编号=sid,实际种子=cfg['seed'],预测源=label)
    r=dict(**ix,成功=g['success'],碰撞=g['collision_obb'],净距_m=g['min_gap_m'],首次接触_s=g['first_collision_s'],
        首次规划不可行_s=geo.first(tr['t'],tr['plan_status']==6),首次前车制动_s=geo.first(tr['t'],tr['control_source']==2),
        首次规划制动_s=geo.first(tr['t'],tr['control_source']==3),首次故障停车_s=g['first_fault_s'],六秒右移量_m=-tr['ego_y'][240],
        四秒半计划=act.get(4.5,''),五秒计划=act.get(5.,''),五秒半计划=act.get(5.5,''),六秒计划=act.get(6.,''),
        周车指纹=g['actor_history_sha256'],目录=str(p))
    samples=[]
    for h in (40,45,50,55,60):
        view=views[h]; assert abs(view['t']-h/10)<1e-6
        pred=np.array(view['agents'][0]['pred'])
        assert len(pred)==51
        gt=np.array([tr['a1_x'][4*h:4*h+51],tr['a1_y'][4*h:4*h+51]]).T
        assert abs(pred[0]-gt[0]).max()<.0001
        err=pred-gt
        row=dict(**ix,时刻_s=h/10,事件前有效计划=int(h/10 in act),动作序列=act.get(h/10,''),自车右移_m=-tr['ego_y'][4*h],
            自车纵速_mps=tr['ego_vx'][4*h],预报末端横坐标_m=pred[-1,1],实际末端横坐标_m=gt[-1,1],
            未来1秒25纵向有符号误差_m=err[-1,0],未来1秒25横向有符号误差_m=err[-1,1],短窗纵向MAE_m=np.mean(np.abs(err[1:,0])),
            短窗横向MAE_m=np.mean(np.abs(err[1:,1])),短窗纵向倒退段数=int(np.sum(np.diff(pred[:,0])< -1e-6)))
        if len(view['plan'])==61:row['计划1秒后右移量_m']=-view['plan'][20][1]
        if len(view['mpc'])==51:row['预览1秒后右移量_m']=-view['mpc'][40][1]
        samples.append(row)
    return r,samples,tr
def main():
    index=load(D/'prediction_controls/index.json')['jobs']
    data=[];fore=[]
    for q in INDEX:
        if q['scene']!='CI-7' or q['arm']!='ch3only':continue
        sid=q['run_id'];group=[j for j in index if j['run_id']==sid]
        assert [w['label'] for w in group]==['native','raw']
        paths=[Path(w['path']) for w in group]+[Path(q['path'])]
        cases=[load(p/'scenario.json') for p in paths]
        assert all(all(z[k]==cases[-1][k] for k in ['actors','seed','ego_v0_mps','duration_s','controller_mask','safety_stage','planner_mode']) for z in cases)
        assert cases[1]==cases[2]
        group=[point(p,sid,l) for p,l in zip(paths,LABELS)]
        assert len(set(r[0]['周车指纹'] for r in group))==1
        for r,s,tr in group:
            for k,(_,_,ref) in enumerate(group[:2]):
                changed=np.logical_or.reduce([ref[f]!=tr[f] for f in ['ego_y','ego_x','ego_vx','ego_yaw']])
                r['相对'+LABELS[k]+'首次运动差异_s']=geo.first(tr['t'],changed)
            data.append(r);fore.extend(s)
    write('CI7第三章预测源对照.csv',data);write('CI7预报及规划时序.csv',fore)
    for label in LABELS:
        g=[q for q in data if q['预测源']==label]
        print(label,'passed',sum(q['成功'] for q in g),'gap',statistics.mean(q['净距_m'] for q in g),'move',statistics.mean(q['六秒右移量_m'] for q in g))
        for t in [4.5,5.]:
            f=[q for q in fore if q['预测源']==label and q['时刻_s']==t]
            print(t,*[(round(min(v),4),round(statistics.mean(v),4),round(max(v),4)) for k in ('未来1秒25横向有符号误差_m','计划1秒后右移量_m','预览1秒后右移量_m') for v in [[q[k] for q in f]]])
if __name__=='__main__':main()
