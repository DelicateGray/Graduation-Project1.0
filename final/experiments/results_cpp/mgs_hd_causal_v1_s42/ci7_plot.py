"""CI-7, observed CarSim trajectories only. No smoothing of contacts."""
from compare_sources import *
import numpy.typing as npt
from typing import List
if not hasattr(npt,'NDArray'):  # Pillow type annotation only on this NumPy 1.20 installation
    npt.NDArray = List
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
def style(obj,size):
    obj.set_fontproperties(font)
    obj.set_fontsize(size)
dark='#162d42';teal='#007a75';red='#c84927';grey='#677891'
fig,axs=plt.subplots(2,3,figsize=(13.6,6.9),sharex=True)
fig.subplots_adjust(left=.078,right=.976,bottom=.142,top=.775,wspace=.15,hspace=.19)
fig.patch.set_facecolor('#ffffff')
style(fig.text(.056,.915,'极限 CI-7   |   规划应急制动与实际碰撞',color=dark),20)
style(fig.text(.056,.855,'同一联合控制器、相同场景种子。下图按 25 ms 原始采样计算车体净距。',color=grey),11)
style(fig.text(.056,.038,'竖虚线标记新模型首次规划应急制动，红点标记首次车体相交。横向位置以中间车道中心为零，向右为负。',color=grey),10)
for i in (1,2,3):
    a,b=axs[:,i-1]
    for ax in (a,b):
        ax.grid(axis='y',color='#e4e9ef',linewidth=.8)
        ax.tick_params(colors=grey,labelsize=10,length=0,pad=5)
        ax.set_axisbelow(True)
        for edge in ax.spines.values():edge.set_visible(False)
        ax.set_xlim(4,8)
        ax.set_xticks([4,5,6,7,8])
        ax.axhline(0,color='#b3bdc6',linewidth=.85)
    a.set_ylim(-.16,3.8);b.set_ylim(-3.65,.55)
    b.set_yticks([-3,-2,-1,0])
    style(b.set_xlabel('时间 (s)',color=grey),10)
    if i==1:
        style(a.set_ylabel('最小车体间距 (m)',color=dark),11)
        style(b.set_ylabel('自车横向位置 (m)',color=dark),11)
    for label,col,ls in [(P2,teal,'-'),(OLD,grey,'--'),(NEW,red,'-')]:
        d=paths('CI-7',i)[label];q=load(d/'scenario.json');trace=geo.read_trace(d)
        act,=[ac for ac in q['actors'] if ac['active']]
        ego=geo.Vehicle(trace,'ego_',*geo.EGO)
        other=geo.Vehicle(trace,'a1_',act['length'],act['width'])
        gap=ego.gap(other);t=trace['t']
        show=(t>=4)&(t<=8)
        for ax,v in [(a,gap),(b,ego.y)]:
            ax.plot(t[show],v[show],color=col,ls=ls,lw=2.1 if label!=OLD else 1.6)
        if label==NEW:
            style(a.set_title('种子 '+str(q['seed']),loc='left',pad=12,color=dark),12)
            contact=t[gap==0][0]
            emerg=t[trace['control_source']==3][0]
            for ax in (a,b):ax.axvline(emerg,color=red,alpha=.66,ls=':',lw=1.25)
            a.scatter([contact],[0],s=54,c=red,edgecolors='white',zorder=5)
            style(a.text(contact,.53,f'{contact:.2f} s',color=red,ha='center',bbox=dict(facecolor='white',edgecolor='none',pad=1.0)),10)
            style(a.text(emerg+.035,3.19,f'{emerg:.2f} s',color=red),10)
handles=[Line2D([0],[0],color=c,ls=l,lw=2.4) for c,l in ((teal,'-'),(grey,'--'),(red,'-'))]
fig.legend(handles,['冻结 P2','旧 MGS','新六维 MGS'],loc='upper right',bbox_to_anchor=(.982,.967),ncol=3,frameon=False,prop=font)
fig.savefig(HERE/'CI7闭环对比.png',dpi=150)
