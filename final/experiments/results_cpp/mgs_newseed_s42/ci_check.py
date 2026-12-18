"""Compare each joint prediction arm with matched P2, full projection and its own Chapter 3."""
from audit_core import D,geo,load,rows,write,np,sha
from statistics import mean
ARMS=['lateral_only','history_3s']
TITLES=['仅横向触发','完整3秒','全时段修正','P2联合','第三章仅横向','第三章完整3秒']
def inspect():
    checks=[];pairs=[];curves=[]
    for i,id in enumerate(load(D/'manifest.json')['run_ids'],1):
        a=[D/'runs/CI-7'/str(i)/name for name in ARMS]
        a.extend(D/'controls/CI-7'/str(i)/name for name in ['project','p2','ch3_lat','ch3_full'])
        stamp=load(a[0]/'scenario.json')
        motion=[];trajectories=[];case=[];axes={}
        for k,p in enumerate(a):
            v=load(p/'verified.json')
            assert all(sha(p/n)==h for n,h in v['files'].items())
            cfg=load(p/'scenario.json')
            assert all(stamp[j]==cfg[j] for j in ['seed','actors','duration_s','mu','ego_x0_m','ego_v0_mps'])
            met,=rows(p/'metrics_ch5kernel_carsim.csv')
            tr=geo.read_trace(p)
            z=geo.inspect(p,'CI-7',id,cfg['method'])[0]
            motion.append(geo.history_hashes(tr))
            trajectories.append(tr)
            gap=geo.Vehicle(tr,'ego_',*geo.EGO).gap(geo.Vehicle(tr,'a1_',cfg['actors'][0]['length'],cfg['actors'][0]['width']))
            axes[k]=gap
            row=dict(编号=id,实际种子=cfg['seed'],切入延迟_s=cfg['actors'][0]['delay_s'],方案=TITLES[k],
                     车道=z['lane_route'],最小净距时刻_s=z['closest_s'],首次碰撞_s=z['first_collision_s'],首次故障停车_s=z['first_fault_s'],
                     车体几何复算净距_m=z['obb_gap_m'],误差_mm=z['obb_error_mm'],与仅横向联合自车运动和控制一致=int(motion[k][0]==motion[0][0]),**met)
            case.append(row)
        checks.extend(case)
        for t,*g in zip(tr['t'],*axes.values()):
            curves.append(dict(编号=id,时刻_s=t,**{TITLES[z]:v for z,v in enumerate(g)}))
        assert motion[0]==motion[1] and motion[4]==motion[5]
        for k in [0,1]:
            h=[float(m['min_gap_m']) for m in case]
            eq=motion[k][0]==motion[2][0]
            same_controls=all(np.array_equal(trajectories[k][n],trajectories[2][n],equal_nan=True) for n in ['delta_rad','T_fl','T_fr','T_rl','T_rr','control_source'])
            m=np.load(a[k]/'mode.npy')
            pairs.append(dict(编号=id,实际种子=stamp['seed'],方案=TITLES[k],P2_m=h[3],全时段_m=h[2],同源第三章_m=h[k+4],联合_m=h[k],
                对全时段差值_m=h[k]-h[2],对P2差值_m=h[k]-h[3],对P2增益_pct=100*(h[k]/h[3]-1),对同源第三章差值_m=h[k]-h[k+4],
                对同源第三章增益_pct=100*(h[k]/h[k+4]-1) if h[k+4] else '基准为0',
                同源第三章碰撞=case[k+4]['collision_obb'],同源第三章成功=case[k+4]['success'],与全时段运动控制一致=int(eq),与全时段转向扭矩和控制来源一致=int(same_controls),
                横向分支=int((m==1).sum()),低速分支=int((m==2).sum())))
        print(i,[(c['方案'],c['min_gap_m'],c['首次碰撞_s'],c['最小净距时刻_s'],c['车道'],c['jerk_rms'],c['与仅横向联合自车运动和控制一致']) for c in case])
    write('CI7同源及参照指标.csv',checks);write('CI7净距增量.csv',pairs);write('CI7逐帧车体净距.csv',curves)
    return checks,pairs,curves
def draw(checks,curves):
    from typing import List
    import numpy.typing as npt
    if not hasattr(npt,'NDArray'):npt.NDArray=List
    import matplotlib as mpl
    mpl.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.spines.bottom':False})
    ink='#173145';teal='#007766';blue='#4761A4';red='#B34B24'
    fig,axs=plt.subplots(1,3,figsize=(12,4.8),sharey=True)
    fig.subplots_adjust(left=.066,right=.978,top=.68,bottom=.225,wspace=.145)
    fig.text(.028,.912,'CI-7   |   三组新种子下的车体净距',fontsize=17,color=ink,weight='bold')
    leg=[]
    for title,color,ls in [('联合两方案与全时段修正',teal,'-'),('原 P2 联合',blue,'--'),('第三章单独控制（同一预测源）',red,':')]:
        leg.append(Line2D([],[],lw=2.6,color=color,linestyle=ls,label=title))
    fig.legend(handles=leg,loc='upper left',bbox_to_anchor=(.022,.872),frameon=False,ncol=3,fontsize=10)
    for k,ax in enumerate(axs):
        r=checks[k*6:k*6+6]
        id=r[0]['编号']
        z=[j for j in curves if j['编号']==id]
        ts=np.array([j['时刻_s'] for j in z])
        ax.set_title(f"{id}      联合 {float(r[0]['min_gap_m']):.3f} m",x=0,ha='left',color=ink,fontsize=11,pad=9,fontweight='bold')
        for n,col,ls in [(4,red,':'),(3,blue,'--'),(0,teal,'-')]:
            gap=np.array([j[TITLES[n]] for j in z])
            ax.plot(ts,gap,lw=2.25,color=col,ls=ls)
            w=np.argmin(gap)
            ax.scatter([ts[w]],[gap[w]],c=[col],s=29,zorder=5)
            if n==4:
                note='发生碰撞' if r[n]['collision_obb']=='1' else f"最低 {gap[w]:.3f} m"
                ax.annotate(note,(ts[w],gap[w]),xytext=(ts[w]+.28,.25) if gap[w]==0 else (7.56,.125),fontsize=9,color=col,ha='left')
        ax.set(xlim=(3.6,9.25),ylim=(-.055,2.02),xticks=[4,5,6,7,8,9],yticks=[0,.5,1,1.5,2])
        ax.grid(axis='y',color='#D9E1E6',lw=.7)
        ax.tick_params(colors=ink,labelsize=9,length=0,pad=5)
        ax.set_xlabel('仿真时间 (s)',color=ink,labelpad=5)
    axs[0].set_ylabel('车体净距 (m)',color=ink)
    fig.text(.029,.047,'每 25 ms 由两车的有向包围盒复算。仅显示切入附近时段，曲线重合的方案合并绘制。第三章碰撞后净距按 0 m 计至脱离接触。',fontsize=9,color='#486074')
    fig.savefig(D/'CI7车体净距.png',dpi=165)
    plt.close(fig)
if __name__=='__main__':
    c,p,z=inspect()
    draw(c,z)
