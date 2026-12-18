"""Time series for one fixed target. Only plot point errors with truth before first contact."""
from closed import *
from typing import List
import numpy.typing as npt
if not hasattr(npt,'NDArray'):npt.NDArray=List
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.font_manager import FontProperties
F='C:/Windows/Fonts/msyh.ttc'
def font(n):return FontProperties(fname=F,size=n)
blue,red,green,grey,ink='#3566a7','#c04828','#00836f','#5a6f84','#112e45'
c={'MGS':red,'LSTM':blue,'cvx_mgsy':green}
fig=plt.figure(figsize=(13.6,8.3),facecolor='white')
gs=fig.add_gridspec(2,6,top=.80,bottom=.155,left=.071,right=.975,hspace=.57,wspace=.78)
def pp(x,y,text,size=11,col=ink):
    fig.text(x,y,text,color=col,fontproperties=font(size))
pp(.047,.924,'CI-7    切入车的预测误差与闭环净距',20)
pp(.047,.866,'上图比较相同观测下的预测，阴影为三次试验的范围，实线为均值。下图记录每组独立闭环的车体间距。',11,grey)
fig.legend([Line2D([],[],lw=2.8,color=x) for x in [red,blue,green]],['六维 MGS','原生 LSTM','纵向匀速 + MGS 横向'],
    bbox_to_anchor=(.99,.973),frameon=False,loc='upper right',ncol=3,prop=font(11),handlelength=1.75,columnspacing=1.4)
def prep(a,label,title):
    for s in a.spines.values():s.set_visible(False)
    a.tick_params(colors=grey,length=0,pad=6,labelsize=10)
    a.grid(axis='y',color='#e3e9ed',linewidth=.8)
    a.axhline(0,color='#9fb1be',lw=1.)
    a.set_axisbelow(True)
    a.set_title(title,loc='left',fontproperties=font(12),color=ink,pad=11)
    a.set_ylabel(label,fontproperties=font(10),color=grey)
d=pd.read_csv(D/'ci7_points.csv')
for j,(h,ax,end) in enumerate([(.2,'x',5.90),(1.25,'y',4.85)]):
    a=fig.add_subplot(gs[0,j*3:(j+1)*3])
    prep(a,'预测值 − 实测值 (m)',['纵向    预测 0.2 s 后的位置偏差','横向    预测 1.25 s 后的位置偏差'][j])
    dd=d[(d.h==h)&(d.t>=4.15)&(d.t<=end)]
    for method in ['MGS','LSTM']:
        z=dd.pivot(index='t',columns='seed',values=method+'_'+ax+'_err')
        assert z.shape[1]==3
        x=z.index.to_numpy()
        a.fill_between(x,z.min(axis=1).to_numpy(),z.max(axis=1).to_numpy(),color=c[method],alpha=.15,lw=0)
        a.plot(x,z.mean(axis=1).to_numpy(),lw=2.2,color=c[method])
    a.set_xlim(4.15,end)
    a.set_xticks(([4.15,4.5,5,5.5,5.9],[4.15,4.3,4.45,4.6,4.75,4.85])[j])
    a.set_xlabel('预测发出时间 (s)',fontproperties=font(10),color=grey)
    a.set_ylim(*[(-4.15,.6),(-.22,1.94)][j])
for i in range(1,4):
    a=fig.add_subplot(gs[1,(i-1)*2:i*2])
    prep(a,'车体净距 (m)' if i==1 else '','种子 '+str(6400+i))
    a.set_xlim(5,8);a.set_ylim(-.15,3.05);a.set_xticks((5,5.5,6,6.5,7,7.5,8))
    a.set_xlabel('仿真时间 (s)',fontproperties=font(10),color=grey)
    for method in c:
        path=variants(i)[method];q=load(path/'scenario.json');tr=geo.read_trace(path)
        act,=[v for v in q['actors'] if v['active']]
        ego=geo.Vehicle(tr,'ego_',*geo.EGO)
        gap=ego.gap(geo.Vehicle(tr,'a1_',act['length'],act['width']))
        t=tr['t'];ii=int(np.argmin(gap))
        sel=(t>=5)&(t<=8)&((t<=t[ii])|(gap[ii]>0))
        a.plot(t[sel],gap[sel],color=c[method],lw=2.1)
        a.scatter(t[ii],gap[ii],s=40,c=c[method],edgecolor='white',zorder=6)
        if gap[ii]>0:
            a.text(t[ii],gap[ii]+.21,'%.3f m'%gap[ii],color=green,ha='center',fontsize=10.5,bbox=dict(facecolor='white',edgecolor='none',pad=.8))
pp(.05,.054,'上图两段的真值均截至 6.10 s，早于首次碰撞。纵向负偏差表示位置落后，横向正偏差表示低估切入。下图碰撞曲线止于首次相交。',10,grey)
fig.savefig(D/'CI7诊断.png',dpi=145)
