"""Plot measured speed, signed lead offset and lane position. No inferred future motion."""
import sys
from pathlib import Path
from typing import List
import numpy as np
import numpy.typing as npt
if not hasattr(npt,'NDArray'):npt.NDArray=List
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.font_manager import FontProperties
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
from compare_loops import geo,BASE,load,ARM
ink='#18354c';muted='#576d80';green='#008478';blue='#4864b0';red='#c74928'
def fp(n):return FontProperties(fname="C:/Windows/Fonts/msyh.ttc",size=n)
def note(x,y,s,n=10,col=muted):
    fig.text(x,y,s,fontproperties=fp(n),color=col)
fig,axs=plt.subplots(3,3,figsize=(16.2,9.8),sharex=True)
fig.subplots_adjust(left=.074,bottom=.158,top=.803,right=.981,wspace=.15,hspace=.15)
note(.045,.928,'BR-02   |   低速跟车与超越',21,ink)
note(.045,.866,'每列使用相同场景与种子。灰底为前车制动期，橙色虚线为自适应方案首次故障停车指令。',11)
data=[(BASE,'冻结 P2',blue),(A,'六维 MGS',green),(D.parent/'mgs_project_s42','全时段修正','#9276ad'),(D,'自适应修正',red)]
leg=[Line2D([],[],color=q[2],lw=2.6) for q in data]+[Line2D([],[],color=muted,lw=1.35,ls='--')]
fig.legend(leg,[q[1] for q in data]+['原前车速度'],loc='upper right',bbox_to_anchor=(.99,.963),frameon=False,ncol=5,
           prop=fp(10.4),columnspacing=1.12,handlelength=2.15,handletextpad=.5)
for i in range(1,4):
    a,b,c=axs[:,i-1]
    rel=Path('runs/BR-02')/str(i)/ARM
    cfg=load(D/rel/'scenario.json')
    spec=cfg['actors'][0]
    start,v,dec=spec['speed_events'][0]
    lead=geo.read_trace(D/rel)
    start=lead['t'][np.flatnonzero(lead['a1_vx']<lead['a1_vx'][0]-1e-5)[0]]
    end=lead['t'][np.flatnonzero(lead['a1_vx']<=v+1e-5)[0]]
    a.set_title('种子 '+str(cfg['seed']),loc='left',pad=10,fontproperties=fp(12),color=ink)
    for ax in (a,b,c):
        ax.set_xlim(0,20)
        ax.set_xticks([0,5,10,15,20])
        ax.tick_params(colors=muted,labelsize=9.5,length=0,pad=5)
        ax.set_axisbelow(True)
        ax.grid(axis='y',color='#dde6ed',lw=.75)
        ax.axvspan(start,end,color='#ecf0f3',lw=0,zorder=-1)
        for edge in ax.spines.values():edge.set_visible(False)
    a.set_ylim(-3,67);a.set_yticks([0,20,40,60])
    b.set_ylim(-35,52);b.set_yticks([-30,-15,0,15,30,45])
    c.set_ylim(-4.3,4.3);c.set_yticks([-3.5,0,3.5])
    b.axhline(0,color='#95a4b1',lw=1)
    half=(spec['length']+geo.EGO[0])/2
    b.axhline(half,color=muted,linestyle=':',lw=1.2)
    for y in (-1.75,1.75):c.axhline(y,color='#91a2b0',lw=1,ls=':')
    c.set_xlabel('仿真时间 (s)',fontproperties=fp(10),color=muted)
    if i==1:
        for ax,s in zip([a,b,c],['速度 (km/h)','纵向中心差 (m)','自车横向位置 (m)']):
            ax.set_ylabel(s,fontproperties=fp(11),color=ink,labelpad=7)
    for root,label,col in data:
        path=root/rel
        assert (path/'verified.json').exists()
        tr=geo.read_trace(path)
        t=tr['t']
        if root==BASE:
            a.plot(t,tr['a1_vx']*3.6,color=muted,ls='--',lw=1.25,zorder=4)
        for ax,z in [(a,tr['ego_vx']*3.6),(b,tr['ego_x']-tr['a1_x']),(c,tr['ego_y'])]:
            ax.plot(t,z,c=col,lw=2.0 if root==D else 1.85)
        if root!=D:continue
        bad=np.flatnonzero(tr['control_source']==4)
        if len(bad):
            k=bad[0]
            for ax in [a,b,c]:ax.axvline(t[k],color=red,lw=1.25,ls='--',alpha=.8)
            a.scatter([t[k]],[3.6*tr['ego_vx'][k]],s=45,color=red,zorder=5,edgecolors='white')
            a.text(t[k]+.45,49,f'{t[k]:.3f} s',fontsize=10.5,color=red)
        else:
            a.text(9.35,49,'自适应完成左超',fontproperties=fp(10),color=red)
        print(i,'max signed dx',float((tr['ego_x']-tr['a1_x']).max()),'end dx',tr['ego_x'][-1]-tr['a1_x'][-1])
note(.046,.068,'中排为自车中心 x 减原前车中心 x，越过点线（约 +4.98 m）可近似判断车尾已过前车车头。下排正值向左，点线为车道分界。')
note(.046,.029,'P2 三次左超，六维 MGS 两次右超、一次低速跟车。全时段修正三次故障停车。自适应修正第 1、3 组左超，第 2 组故障停车。')
fig.savefig(D/'急刹闭环对照.png',dpi=135)
