"""Visualize identical incoming histories and the two stages of Chapter 3's response."""
from collect import *
from typing import List
import numpy.typing as npt
if not hasattr(npt,'NDArray'):npt.NDArray=List
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib import font_manager as fm
F='Microsoft YaHei'
plt.rcParams.update({'font.family':F,'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.spines.bottom':False})
def main():
    z=rows(D/'CI7第三章预测源对照.csv')
    fg='#15384c';dim='#435D6C'
    colors=['#445594','#af5029','#007868']
    styles=[(0,(6,3)),(0,(2,2)),'solid']
    fig,axes=plt.subplots(1,3,figsize=(13,4.75))
    fig.subplots_adjust(left=.055,right=.98,bottom=.235,top=.65,wspace=.27)
    fig.text(.021,.901,'CI-7   |   第三章更换预测源后的避让过程',fontsize=16,weight='bold',color=fg)
    sel=[Path(r['目录']) for r in z if r['实际种子']=='6401']
    a,b,c=axes
    for idx,path in enumerate(sel):
        detail=load(path/'scenario.json')
        views=[json.loads(line) for line in (path/(detail['case']+'.jsonl')).read_text().splitlines()]
        tr=geo.read_trace(path)
        if idx==0:
            a.plot(tr['t'][180:231],tr['a1_y'][180:231],c='#d0dce4',lw=6)
        pred=np.array(views[45]['agents'][0]['pred'])
        x=np.arange(51)*.025+4.5
        a.plot(x,pred[:,1],lw=2.1,c=colors[idx],ls=styles[idx])
        forecast=views[50];mpc=np.asarray(forecast['mpc'])
        b.plot(np.arange(51)*.025+5,-mpc[:,1],lw=2.2,c=colors[idx],ls=styles[idx])
        last=int(6/.025)+1
        b.scatter([6],[-tr['ego_y'][last-1]],s=20,c=colors[idx],zorder=6)
        r=[k for k in z if k['预测源']==z[idx]['预测源']]
        c.scatter(np.arange(1,7)+.12*(idx-1),[float(h['六秒右移量_m']) for h in r],s=38,marker=['s','^','o'][idx],c=colors[idx])
    a.set(xticks=[4.5,5,5.5,5.75],xlim=(4.45,5.82),ylim=(.9,3.75),xlabel='仿真时间 (s)')
    b.set(xticks=[5,5.5,6,6.25],xlim=(4.95,6.32),ylim=(-.03,1.62),xlabel='仿真时间 (s)')
    c.set(xticks=list(range(1,7)),xlim=(.55,6.45),ylim=(0,1.24),xlabel='实际规划种子')
    c.set_xticklabels(['6401','6402','6403','77089','60501','29732'],rotation=28)
    for ax,name in zip(axes,['4.5 s 起报的切入车横向位置 (m)','5 s MPC 预览的自车右移量 (m)','6 s 自车实际右移量 (m)']):
        ax.grid(axis='y',color='#d8e4e9',lw=.8)
        ax.set_axisbelow(True);ax.set_title(name,loc='left',color=fg,fontweight='bold',fontsize=11,pad=10)
        ax.tick_params(length=0,pad=4,labelsize=9,colors=dim)
    a.text(4.55,1.15,'六维两版横向预测重合',c=dim,fontsize=9)
    labels=[q['预测源'] for q in z[:3]]
    legend=[Line2D([],[],lw=2.3,c=colors[i],ls=styles[i],marker=['s','^','o'][i],label=name) for i,name in enumerate(labels)]
    legend.append(Line2D([],[],lw=5,c='#d0dce4',label='切入车实际位置'))
    fig.legend(handles=legend,ncol=4,frameon=False,loc='upper left',bbox_to_anchor=(.016,.86),fontsize=10)
    fig.text(.022,.037,'左、中两图取 6401。中图圆点标出 6 s 实际位置。右图按同一时刻比较六个种子，原网络组出现规划接管，右移较多也未必避开碰撞。',color=dim,fontsize=9.5)
    fig.savefig(D/'CI7预测源与右移响应.png',dpi=155);plt.close(fig)
if __name__=='__main__':main()
