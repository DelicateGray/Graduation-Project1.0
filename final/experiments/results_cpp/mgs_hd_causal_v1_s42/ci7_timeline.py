"""Extract P1 forecasts and actual plan/vehicle state for 12 CI-7 trials."""
from compare_sources import *
import json
def csvout(name,r):
    with (HERE/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(r[0]))
        w.writeheader()
        w.writerows(r)
def main():
    result=[];details=[]
    for i in range(1,4):
        for typ,path in paths("CI-7",i).items():
            trace=geo.read_trace(path)
            m,=rows(path/'metrics_ch5kernel_carsim.csv')
            key=geo.inspect(path,'CI-7',i,ARM)[0]
            seed=load(path/'scenario.json')['seed']
            with next(path.glob('*.jsonl')).open(encoding='utf-8-sig') as f:
                view={round(z['t']*40):z for z in map(json.loads,f)}
            tb=trace['t'][trace['control_source']==3]
            ip=trace['t'][trace['plan_status']==6]
            def at(t,field):return trace[field][round(t*40)]
            hit=key['first_collision_s']
            def hitval(field):return at(hit,field) if hit is not None else None
            result.append(dict(种子=seed,来源=typ,切入触发_s=m['cutin_t'],首个规划应急状态6_s=ip[0] if len(ip) else None,
                 首次规划制动_s=tb[0] if len(tb) else None,首次故障停车_s=key['first_fault_s'],首次碰撞_s=hit,
                 最近时刻_s=key['closest_s'],最小净距_m=m['min_gap_m'],最小TTC_s=m['min_ttc_s'],
                 横移5秒_m=at(5,'ego_y'),横移5点5秒_m=at(5.5,'ego_y'),横移6秒_m=at(6,'ego_y'),
                 横移6点5秒_m=at(6.5,'ego_y'),横移7秒_m=at(7,'ego_y'),碰撞时本车横坐标_m=hitval('ego_y'),
                 碰撞时周车横坐标_m=hitval('a1_y'),碰撞时控制来源=hitval('control_source'),求解非零帧=m['solver_nonzero']))
            for k,z in view.items():
                if not 3<=z['t']<=8:continue
                a=z['agents'][0]
                p=np.asarray(a['pred'])
                assert p.shape==(51,2) and np.max(abs(p[0]-np.array([trace['a1_x'][k],trace['a1_y'][k]])))<1e-4
                y=np.stack([trace['a1_x'][k:k+51],trace['a1_y'][k:k+51]],axis=-1)
                e=p-y
                item=dict(种子=seed,来源=typ,预测起点_s=z['t'],是否重规划=int(trace['replanned'][k]),
                    规划状态=z['plan_status'],控制来源=int(trace['control_source'][k]),求解状态=int(trace['solver_status'][k]),
                    自车x_m=z['ego'][0],自车y_m=z['ego'][1],自车速_kmh=z['vx']*3.6,周车x_m=a['pose'][0],周车y_m=a['pose'][1],
                    当前规划末点y_m=z['plan'][-1][1] if z['plan'] else None)
                for j in (8,20,40,50):
                    label=f'{j*.025:g}s'
                    for idx,ax in enumerate('xy'):
                        item[label+'_'+ax+'有符号误差_m']=e[j,idx]
                    item[label+'_欧氏误差_m']=np.linalg.norm(e[j])
                details.append(item)
    csvout('CI7事件.csv',result)
    csvout('CI7逐时刻.csv',details)
    for r in result:
        print(*list(r.values())[:11])
if __name__=='__main__':main()
