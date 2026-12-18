"""25 ms CO-01 check and influence of its second pair on regular averages."""
from pathlib import Path
import sys,json,csv
import numpy as np
import pandas as pd
D=Path(__file__).resolve().parent
A=D.parent/'mgs_hd_causal_v1_s42'
sys.path.insert(0,str(A))
from compare_loops import geo,BASE,load,ARM
methods=('冻结P2','六维MGS','六维MGS+运动学约束修正')
def compare():
    rows=[]
    b=pd.read_csv(D/'三源逐次明细.csv',encoding='utf-8-sig')
    b=b[b['场景'].isin(geo.REGULAR)]
    assert len(b)==54
    flds='最小净距_m 最低TTC_s TET_s 平均车速_kmh 至250米时间_s 纵向加加速度RMS_mps3 横向加速度峰值_mps2 峰值转角_deg'.split()
    q=(b['场景']=='CO-01')&(b['序号']==2)
    for group,ref in [('全部常规',b),('CO-01第2组',b[q]),('其余17组（仅敏感性分析）',b[~q])]:
        for method in methods:
            g=ref[ref['预测来源']==method]
            assert len(g)*3==len(ref) and not g[flds].isna().any().any()
            rows.append(dict(范围=group,来源=method,次数=len(g),**g[flds].mean().to_dict()))
    prev=rows[0];p=rows[2]
    for key in ['最低TTC_s','TET_s','纵向加加速度RMS_mps3']:
        print(key,'CO2 contribution',(rows[5][key]-rows[3][key])/(18*(p[key]-prev[key])))
    pd.DataFrame(rows).to_csv(D/'常规分组敏感性.csv',index=False,encoding='utf-8-sig')
def trace():
    out=[]
    for root,name in zip([BASE,A,D],methods):
        d=root/'runs/CO-01/2'/ARM
        sc=load(d/'scenario.json'); tr=geo.read_trace(d)
        assert sc['seed']==3219778376
        m=pd.read_csv(d/'metrics_ch5kernel_carsim.csv').iloc[0]
        t=tr['t'];e=geo.Vehicle(tr,'ego_',*geo.EGO)
        road=tr['ego_vx']*e.c-tr['ego_vy']*e.s
        r={'来源':name,'时刻_s':t,'自车横坐标y_m':e.y,'自车车速_kmh':tr['ego_vx']*3.6,
           '控制来源':tr['control_source'].astype(int),'规划动作':tr['plan_a0'].astype(int)}
        times=[]
        for spec in sc['actors']:
            i=spec['slot'];stem='a%d_'%i
            a=geo.Vehicle(tr,stem,spec['length'],spec['width'])
            dx=a.x-e.x
            closing=road-tr[stem+'vx']*a.c
            longitudinal=dx-e.hx-a.hx
            use=(dx>0)&(abs(a.y-e.y)<e.hy+a.hy+.3)&(closing>.01)
            ttc=np.full(len(t),np.inf)
            np.divide(np.maximum(longitudinal,0.),closing,where=use,out=ttc)
            times.append(ttc)
            r[stem+'车体净距_m']=e.gap(a);r[stem+'纵向净距_m']=longitudinal
            r[stem+'道路纵向闭合速度_mps']=closing;r[stem+'TTC_s']=np.minimum(ttc,10.)
        tt=np.min(times,axis=0);j=tt.argmin();h=np.flatnonzero(tt<2)
        assert abs(tt[j]-m.min_ttc_s)<1e-3 and abs(.025*len(h)-m.tet_s)<1.e-5
        r['最低TTC_s']=np.minimum(tt,10.)
        r['主导TTC周车槽']=np.where(tt<10,np.argmin(times,axis=0)+1,0)
        print(name,t[j],tt[j],r['主导TTC周车槽'][j],len(h))
        if root==D:
            assert np.all(r['主导TTC周车槽'][h]==2) and len(h)==53
            print(t[h[0]],t[h[-1]],r['a2_纵向净距_m'][j],r['a2_道路纵向闭合速度_mps'][j])
        out.append(pd.DataFrame(r))
    pd.concat(out,ignore_index=True).to_csv(D/'CO01第2组时序.csv',index=False,encoding='utf-8-sig')
    return out
def draw(allruns):
    from typing import List
    import numpy.typing as npt
    if not hasattr(npt,'NDArray'):npt.NDArray=List
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.font_manager import FontProperties
    def fp(n):return FontProperties(fname='C:/Windows/Fonts/msyh.ttc',size=n)
    colors=['#4864b0','#008478','#c74928']
    ink,muted='#17344e','#586e84'
    fig,axs=plt.subplots(3,1,figsize=(11.5,7.3),sharex=True)
    fig.subplots_adjust(left=.11,right=.968,bottom=.16,top=.815,hspace=.18)
    fig.text(.038,.923,'CO-01  第 2 组   |   提前回到中间车道后接近慢车',fontproperties=fp(16),color=ink)
    fig.text(.038,.857,'种子 3219778376    ·    浅橙色区间为修正版 TTC 低于 2 s 的时段，圆点标记该方案各时序中的关键时刻。',fontproperties=fp(10),color=muted)
    fig.legend([Line2D([0],[0],color=c,lw=2.6) for c in colors],['冻结 P2','六维 MGS','MGS + 约束'],
               loc='upper right',bbox_to_anchor=(.988,.975),ncol=3,prop=fp(10.3),frameon=False,columnspacing=1.2)
    for ax,field,unit,limits,ts in zip(axs,['自车横坐标y_m','最低TTC_s','自车车速_kmh'],['横向位置 (m)','TTC (s)','车速 (km/h)'],[(-.4,4.3),(0,11),(31,69)],[[7.525,15.375],[12.35],[13.725]]):
        ax.set_xlim(0,30);ax.set_ylim(*limits);ax.tick_params(length=0,pad=5,labelsize=9,colors=muted)
        for s in ax.spines.values():s.set_visible(False)
        ax.grid(axis='y',lw=.7,c='#dee8ef');ax.set_axisbelow(True)
        ax.axvspan(11.525,12.85,color='#f9dfd2',lw=0,zorder=-1)
        ax.set_ylabel(unit,fontproperties=fp(10.3),color=ink)
        for i,(df,c) in enumerate(zip(allruns,colors)):
            ax.plot(df['时刻_s'],df[field],lw=1.8,color=c)
        for t in ts:
            v=df.iloc[round(t*40)][field]
            ax.scatter([t],[v],s=36,color=c,edgecolor='white',zorder=4)
            ax.annotate(('%g s'%t) if len(ts)>1 else ('%.2f'%v),(t,v),xytext=(24,-2) if field=='最低TTC_s' else (9,6),textcoords='offset points',color=c,fontsize=10)
    axs[0].set_yticks([0,1.75,3.5]);axs[0].axhline(1.75,ls=':',color=muted,lw=1)
    axs[1].set_yticks([0,2,5,10]);axs[1].axhline(2,ls=':',color=muted,lw=1)
    axs[2].set_xlabel('仿真时间 (s)',fontproperties=fp(10),color=muted)
    fig.text(.04,.042,'y = 0 为中间车道中心，y = 3.5 m 为左车道中心。TTC 上限 10 s，按各帧最小值绘制。低 TTC 全部来自中间车道的 2 号车。',fontproperties=fp(9.8),color=muted)
    fig.savefig(D/'CO01第2组闭环.png',dpi=145)
if __name__=='__main__':
    compare();draw(trace())
