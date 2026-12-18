"""Events and forecasts on the logged time grids. No filtering of the raw signals."""
from pathlib import Path
import sys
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
from compare_loops import geo,load
ink='#193950';muted='#51697d';green='#007d70';blue='#4964ae';red='#c55329';purple='#87639c'
def fp(n):return FontProperties(fname='C:/Windows/Fonts/msyh.ttc',size=n)
def note(fig,x,y,s,n=10,col=muted):fig.text(x,y,s,fontproperties=fp(n),color=col)
def axes(ax,x,y):
    ax.set_xlim(*x);ax.set_ylim(*y)
    for edge in ax.spines.values():edge.set_visible(False)
    ax.tick_params(length=0,labelsize=9.5,pad=5,colors=muted)
    ax.grid(axis='y',color='#dae4ed',lw=.8);ax.set_axisbelow(True)
def mode_lines(ax,folder,slot,col,top):
    m=np.load(folder/'mode.npy')[:,slot]
    spans=np.flatnonzero(np.diff(np.r_[0,(m>0).astype(int),0])).reshape(-1,2)
    for l,r in spans:ax.axvspan(l/20,r/20,color=col,alpha=.14,lw=0,zorder=-.2)
    a=np.load(folder/'signals.npy')[:,slot,0]
    ax.plot(np.arange(len(a))/20,np.minimum(top,a),color=ink,lw=1.35)
    ax.axhline(1,ls='--',color=red,lw=1.1)
    ax.axhline(.5,ls=':',color=muted,lw=1)
    ax.set_yticks([0,1,3,5,7])
    ax.set_ylabel('异常分',fontproperties=fp(10),color=ink)
def events():
    fig,axs=plt.subplots(4,1,figsize=(12,8.6),sharex=True)
    fig.subplots_adjust(left=.086,right=.965,top=.809,bottom=.133,hspace=.49)
    note(fig,.039,.927,'何时修正纵向预测',20,ink)
    note(fig,.039,.875,'底色为实际启用区间。虚线为进入分值 1，点线为维持分值 0.5。超过 7 的异常分统一画在 7。',10.9)
    for ax,p,title,col in zip(axs,['runs/CI-7/1/joint_k2','runs/CO-01/2/joint_k2','runs/BR-02/2/joint_k2','ablation/history_3s/2'],
        ['CI-7 第 1 组    ·    切入车横移，4.40 s 首次修正','CO-01 第 2 组    ·    1 号车结束横移，7.00 s 保留原始输出',
         'BR-02 第 2 组    ·    低速稳定 0.6 s，6.30 s 首次修正','BR-02 第 2 组    ·    低速稳定 3 s，8.80 s 首次修正'],[green,green,red,blue]):
        axes(ax,(3,12),(-.25,7.5))
        mode_lines(ax,D/p,0,col,7)
        ax.set_title(title,fontproperties=fp(11.2),color=ink,loc='left',pad=5)
    axs[-1].set_xlabel('仿真时间 (s)',fontproperties=fp(10.3),color=muted)
    note(fig,.04,.034,'同一车辆逐帧判定。达到进入分值后，还需满足横向活动或低速稳定条件。各行的异常分取该次独立闭环的原始 MGS 输出。',10)
    fig.savefig(D/'自适应触发时序.png',dpi=146)
def second():
    methods=[('冻结 P2',D.parent/'p2_matrix_1216/runs/BR-02/2/joint_k2',blue,'-'),
             ('六维 MGS',A/'runs/BR-02/2/joint_k2',ink,'--'),
             ('全时段',D.parent/'mgs_project_s42/runs/BR-02/2/joint_k2',purple,'-'),
             ('稳定 0.6 s',D/'runs/BR-02/2/joint_k2',red,'-'),
             ('稳定 3 s',D/'ablation/history_3s/2',green,'-')]
    fig,axs=plt.subplots(3,1,figsize=(12.8,8.2),sharex=True)
    fig.subplots_adjust(left=.11,right=.963,top=.805,bottom=.155,hspace=.17)
    note(fig,.035,.922,'BR-02 第 2 组    |    跟车恢复过程',17,ink)
    note(fig,.035,.856,'种子 1666374323    ·    浅绿色为 3 s 规则的连续跟车时段，竖虚线为两组故障停车指令时刻。',11)
    fig.legend([Line2D([],[],color=c,ls=ls,lw=2.4) for _,_,c,ls in methods],[k[0] for k in methods],
        bbox_to_anchor=(.989,.970),loc='upper right',ncol=5,prop=fp(10),frameon=False,columnspacing=1,handlelength=1.9,handletextpad=.35)
    for ax,lab,b in zip(axs,['自车车速 (km/h)','间距 (m)','横向位置 (m)'],[(-2,57),(-.7,25),(-1.9,4.1)]):
        axes(ax,(5,20),b)
        ax.set_ylabel(lab,fontproperties=fp(10.7),color=ink)
        ax.axvspan(10.4,20,color='#e7f4f0',zorder=-1)
        ax.set_xticks([5,7,9,11,13,15,17,19,20])
    axs[0].axhline(7.2,lw=.9,ls=':',color=muted)
    axs[1].axhline(3.6,lw=.9,ls=':',color=muted)
    for line in [-1.75,1.75]:axs[2].axhline(line,color=muted,ls=':',lw=.9)
    for label,p,col,ls in methods:
        tr=geo.read_trace(p);spec=load(p/'scenario.json')['actors'][0]
        e=geo.Vehicle(tr,'ego_',*geo.EGO);a=geo.Vehicle(tr,'a1_',spec['length'],spec['width'])
        t=tr['t']; gap=a.x-e.x-a.ext_x-e.ext_x
        gap[abs(e.y)>=1.75]=np.nan
        for ax,z in zip(axs,[tr['ego_vx']*3.6,gap,e.y]):
            ax.plot(t,z,lw=1.7 if ls=='--' else 2.15,color=col,ls=ls,zorder=4 if ls=='--' else 3)
        bad=np.flatnonzero(tr['control_source']==4)
        if len(bad):
            k=bad[0];x=t[k]
            for ax in axs:ax.axvline(x,ls='--',lw=1.05,color=col)
            axs[0].text(x+.09,39,'%.3f s'%x,color=col,fontsize=10)
    axs[2].set_xlabel('仿真时间 (s)',fontproperties=fp(10.8),color=muted)
    note(fig,.04,.069,'中排仅绘制自车中心处于中间车道时的车身纵向投影间距，P2 跨线后停止绘制。点线分别为前车稳态车速、3.6 m 参考间距和车道边界。',9.8)
    note(fig,.04,.031,'原六维 MGS 与 3 s 规则的曲线大部分重合。两组持续跟车 9.6 s，实际间距均低于参考值。',9.8)
    fig.savefig(D/'急刹第2组低速复验.png',dpi=136)
if __name__=='__main__':events();second()
