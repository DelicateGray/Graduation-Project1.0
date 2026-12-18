"""Replicate a six-seed comparison of two independently observed scenarios."""
from pathlib import Path
from typing import List
import numpy as np
import numpy.typing as npt
if not hasattr(npt,'NDArray'):npt.NDArray=List
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D
D=Path(__file__).resolve().parent
ink,muted,pre,post='#17344e','#586e84','#08796d','#c54a27'
def fp(n):return FontProperties(fname='C:/Windows/Fonts/msyh.ttc',size=n)
def label(x,y,s,n,col=muted): fig.text(x,y,s,fontproperties=fp(n),color=col)
fig,aa=plt.subplots(1,3,figsize=(14,5.15))
fig.subplots_adjust(left=.062,right=.98,top=.705,bottom=.235,wspace=.185)
label(.032,.883,'同一观测下，纵向误差如何随预测时距变化',19,ink)
label(.032,.79,'实线为三组平均，浅色带为三组极差。正值表示预测在实测之前。虚线标出控制时域末端。',10.8)
fig.legend([Line2D([],[],color=c,lw=2.6) for c in [pre,post]],['六维 MGS 原始输出','运动学修正后'],
           loc='upper right',bbox_to_anchor=(.99,.958),ncol=2,prop=fp(10.6),frameon=False)
labels=['CI-7 切入车  ·  5.95 s 起报','BR-02 前车  ·  5.50 s 起报','BR-02 前车  ·  8.00 s 起报']
x=np.arange(62)*.05
for col,(ax,(scene,k)) in enumerate(zip(aa,[('CI-7',119),('BR-02',110),('BR-02',160)])):
    arr=[]
    for seed in range(1,4):
        d=D/'runs'/scene/str(seed)/'joint_k2'
        with np.load(d/'raw5s.npz') as a:
            assert a['code'][k,0]==1
            truth=a['state'][k:k+62,1,1]
            vec=[]
            for xy in (np.load(d/'neural_xy.npy'),a['xy']):
                vec.append(np.interp(x,np.r_[0,a['future_s']],np.r_[truth[0],xy[k,0,:,0]])-truth)
        arr.append(vec)
    ax.set_title(labels[col],fontproperties=fp(11.5),loc='left',pad=10,color=ink)
    for s in ax.spines.values():s.set_visible(False)
    ax.set_xlim(0,3.05);ax.set_xticks([0,.5,1,1.5,2,2.5,3])
    ax.tick_params(length=0,labelsize=9.3,pad=5,colors=muted)
    ax.set_axisbelow(True);ax.grid(axis='y',lw=.75,color='#e0e8ef')
    ax.axhline(0,color='#7e91a0',lw=1)
    ax.axvline(1.25,color='#8493a0',lw=1.2,ls='--')
    if col==0: ax.set_ylabel('纵向位置误差 (m)',fontproperties=fp(10.6),color=ink)
    ax.set_xlabel('预测时距 (s)',fontproperties=fp(10),color=muted)
    for y,c in zip(np.array(arr).transpose(1,0,2),[pre,post]):
        ax.fill_between(x,y.min(0),y.max(0),color=c,alpha=.12,lw=0)
        ax.plot(x,y.mean(0),color=c,lw=2.1)
        ax.scatter([1.25],[y.mean(0)[25]],color=c,s=32,zorder=4,edgecolor='white')
        print(scene,k/20,c,y.mean(0)[[4,25,60]])
label(.033,.055,'各图纵轴范围不同。两条曲线均取自修正版闭环，使用同一次神经网络输出计算。实测未来仅用于事后评估。',10)
fig.savefig(D/'同输入预测误差.png',dpi=130)
