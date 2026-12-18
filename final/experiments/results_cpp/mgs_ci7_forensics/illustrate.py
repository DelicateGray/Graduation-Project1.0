"""Diagnostic figure: fixed-observation reconstruction above, independent tests below."""
from evidence import *
from projection import T,correct
import numpy.typing as npt
from typing import List
if not hasattr(npt,'NDArray'):npt.NDArray=List
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from matplotlib.lines import Line2D
ink='#183549';grey='#50687c';faint='#dfe7ed';red='#c44d2c';green='#007c73';navy='#435b9b'
def fp(n):return matplotlib.font_manager.FontProperties(fname='C:/Windows/Fonts/msyh.ttc',size=n)
def label(x,y,s,n=10,c=grey):fig.text(x,y,s,fontproperties=fp(n),color=c)
def style(a,grid=True):
    a.tick_params(length=0,pad=5,labelsize=9.5,colors=grey)
    for x in a.spines.values():x.set_visible(False)
    a.set_axisbelow(True)
    if grid:a.grid(axis='y',color=faint,lw=.8)
def oriented_box(a,degrees,color):
    ang=np.deg2rad(degrees);v=np.array([np.cos(ang),np.sin(ang)])
    rot=np.array([v,[-v[1],v[0]]])
    xy=(np.array([[1,1],[1,-1],[-1,-1],[-1,1]])*[2.635,.975])@rot
    a.add_patch(Polygon(xy,facecolor=color+'12',edgecolor=color,lw=1.8))
    a.annotate('',xy=2.35*v,xytext=(0,0),arrowprops=dict(arrowstyle='-|>',lw=2,color=color,mutation_scale=12))
def audit_same_input():
    r=[]
    for i in range(1,4):
        with np.load(folder('base','raw',i)/'raw5s.npz') as z:
            s=z['state'][:,1];fc=z['xy'][:,0]
        for k in range(83,119):
            x=s[k,1];vel=s[k,3]
            for arm in ('raw','mono','project'):
                pred=x+correct(arm,fc[k,:,0]-x,vel)[0]
                step=np.diff(np.r_[x,pred])
                r.append(dict(seed=6400+i,t=k/20,arm=arm,dx_error=pred[0]-s[k+4,1],
                     dy_error=fc[k,0,1]-s[k+4,2],first_dx=step[0],negative_3s=(step[:15]<-1e-7).sum(),
                     implied_v_min_mps=min(step[:15])/.2,implied_v_max_mps=max(step[:15])/.2,
                     dx_3s_vs_linear=pred[14]-x-3*vel))
    t=pd.DataFrame(r)
    t.to_csv(D/'matched.csv',index=False,float_format='%.12g',encoding='utf-8-sig')
    for arm,z in t.groupby('arm'):
        print(arm,len(z),np.mean(z.dx_error**2)**.5,np.mean(z.dy_error**2)**.5,
              (z.first_dx<0).sum(),(z.negative_3s>0).sum(),z.implied_v_min_mps.min(),z.implied_v_max_mps.max(),abs(z.dx_3s_vs_linear).mean())
audit_same_input()
df=pd.read_csv(D/'planner/三种子摘要.csv')
fig,axes=plt.subplots(3,3,figsize=(15,10),gridspec_kw=dict(height_ratios=[1.,1.13,1.05]))
fig.subplots_adjust(left=.076,right=.976,bottom=.118,top=.82,hspace=.37,wspace=.19)
label(.043,.937,'CI-7   |   纵向预测跳变怎样改变规划判断',20,ink)
label(.043,.884,'上两排固定首次规划失败时的观测。粉色阴影为最后一批候选动作被排除时所用的预测段。下排是原场景重新闭环的结果。',11)
leg=[Line2D([],[],color=red,lw=2.4),Line2D([],[],color=green,lw=2.4),Line2D([],[],color=grey,lw=1.5,ls='--')]
fig.legend(leg,['原六维 MGS','加速度约束修正','切入车实际纵速'],loc='upper right',bbox_to_anchor=(.99,.97),frameon=False,ncol=3,prop=fp(11))
for j,row in df.iterrows():
    a,b,c=axes[:,j];i=j+1; k=int(round(row['规划时刻_s']*20))
    style(a);style(b,False);style(c)
    with np.load(folder('base','raw',i)/'raw5s.npz') as z:
        s=z['state'][k,1];fc=z['xy'][k,0]
    p=fc[:,0]-s[1];v=s[3]
    m=int(round(row['原始段起点时域_s']*5))
    a.axvspan(m*.2,(m+1)*.2,color='#f8ded6',lw=0)
    a.axhline(v,color=grey,ls='--',lw=1.2)
    a.axhline(0,color='#8699a7',lw=.75)
    a.set_title(f"种子 {6400+i}    /    {k/20:.2f} s 发起规划",fontproperties=fp(12),color=ink,loc='left',pad=9)
    a.set_xlabel('预测时域 (s)',fontproperties=fp(9),color=grey)
    a.set_xticks([0,.5,1,1.5,2,2.5,3]);a.set_xlim(0,3)
    angles=[]
    for arm,col in (('raw',red),('project',green)):
        q=correct(arm,p,v)[0];dx=np.diff(np.r_[0.,q])/.2;dy=np.diff(np.r_[s[2],fc[:,1]])/.2
        deg=np.rad2deg(np.arctan2(dy[m],dx[m]));angles.append(deg)
        a.step(np.arange(16)*.2,np.r_[dx[:15],dx[14]],where='post',color=col,lw=1.8)
        a.scatter([(m+.5)*.2],[dx[m]],s=40,zorder=6,color=col,edgecolors='white')
        oriented_box(b,deg,col)
    assert abs(angles[0]-row['预测差分方向_deg'])<1e-6
    b.axhline(0,color=faint,lw=.9,zorder=0)
    b.scatter(0,0,s=15,color=ink,zorder=5)
    b.set_aspect('equal');b.set_xlim(-5.2,5.2);b.set_ylim(-3.28,3.28);b.set_xticks([]);b.set_yticks([])
    b.text(.5,1.02,f'车框方向    {angles[0]:.1f}°  →  {angles[1]:.1f}°',ha='center',transform=b.transAxes,fontproperties=fp(11),color=ink)
    b.text(.5,-.04,f"实测差分 {row['实际差分方向_deg']:.1f}°    |    可行首动作  0 → {int(row['project可行首动作数'])}",transform=b.transAxes,ha='center',fontproperties=fp(10),color=grey)
    for arm,col in [('raw',red),('project',green)]:
        tr=geo.read_trace(folder('base',arm,i))
        t=tr['t'];g=geo.Vehicle(tr,'ego_',*geo.EGO).gap(geo.Vehicle(tr,'a1_',5.27,1.95))
        idx=int(g.argmin())
        keep=(t>=5.4)&(t<=7.8)&((g[idx]>0)|(t<=t[idx]))
        c.plot(t[keep],g[keep],color=col,lw=2.2)
        c.scatter(t[idx],g[idx],s=45,color=col,edgecolors='white',zorder=5)
        msg=f'{g[idx]:.3f} m' if g[idx]>0 else f'碰撞 {t[idx]:.2f} s'
        c.text(t[idx],g[idx]+(.20 if g[idx]>0 else .11),msg,fontproperties=fp(10),color=col,ha='center',
               bbox=dict(facecolor='white',edgecolor='none',pad=1.1))
    c.set_ylim(-.16,2.63);c.set_xlim(5.4,7.8);c.set_xticks([5.5,6,6.5,7,7.5]);c.set_yticks([0,.5,1,1.5,2,2.5])
    c.set_xlabel('闭环仿真时间 (s)',fontproperties=fp(10),color=grey)
    if j==0:
        a.set_ylabel('分段纵速 (m/s)',fontproperties=fp(11),color=ink)
        c.set_ylabel('实测车体净距 (m)',fontproperties=fp(11),color=ink)
bot=min(x.get_ylim()[0] for x in axes[0]);top=max(x.get_ylim()[1] for x in axes[0])
for x in axes[0]:x.set_ylim(min(-4,bot),top)
label(.045,.025,'中排将两种预测的切入车中心重合，仅比较方向。箭头为相邻预测点位移方向。原始闭环净距曲线截至首次车体相交。',10)
fig.savefig(D/'CI7失效链.png',dpi=145)
