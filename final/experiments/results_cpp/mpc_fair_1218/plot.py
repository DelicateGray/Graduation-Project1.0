"""Re-create the paired outcome and first-QP residual plots from the published tables."""
from pathlib import Path
import csv
def rows(f):
    with (D/f).open(encoding='utf-8-sig',newline='') as h:return list(csv.DictReader(h))
import numpy as np
import numpy.typing as npt
import typing
# Pillow imports a typing alias added after the base environment's NumPy 1.20.
if not hasattr(npt, 'NDArray'):npt.NDArray=typing.Sequence
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import FancyBboxPatch
D=Path(__file__).resolve().parent
f=FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
fb=FontProperties(fname='C:/Windows/Fonts/msyhbd.ttc')
dark='#142f47'; secondary='#476176';blue='#295FA3'; teal='#087669';red='#aa3944';gold='#a75a12'
def txt(ax,x,y,v,size=12,c=dark,b=False,align='left'):
    ax.text(x,y,v,ha=align,va='center',fontproperties=fb if b else f,fontsize=size,color=c)
def rect(ax,x,y,w,h,color):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0,rounding_size=0.065',fc=color,lw=0))
def canvas(w,h):
    fig=plt.figure(figsize=(w,h),facecolor='white')
    ax=fig.add_axes([0,0,1,1])
    ax.axis('off');ax.set_xlim(0,w);ax.set_ylim(h,0)
    return fig,ax
def paired():
    d=rows('配对成功模式.csv')
    ids=[1,2,3,70689,54101,23332]
    sc=['CI-7','BR-02','S5-mixed','LC-01']
    fig,ax=canvas(14,8.05)
    txt(ax,.34,.44,'同一种子下，哪些配置通过了仿真？',19,dark,True)
    txt(ax,.34,.90,'每列按原三组、新三组排列。第三章已统一求解策略。末四行只切换 CBF 下界与制动后跟车监督。',11,secondary)
    cols={'通过':('#d4f1e8',teal,'✓'),'碰撞':('#f9d5d9',red,'碰'),'故障停车':('#ffe7c9',gold,'停')}
    for n,(kind,(bg,fg,mark)) in enumerate(cols.items()):
        x=.36+1.64*n;rect(ax,x,1.23,.32,.29,bg)
        txt(ax,x+.41,1.37,kind,11,fg,True)
    txt(ax,5.55,1.37,'碰撞后又故障停车的组只标为碰撞。',10,secondary)
    for j,s in enumerate(sc):
        x=3.30+2.35*j
        txt(ax,x+1.11,1.99,s,13,dark,True,'center')
        for k,i in enumerate(ids):
            text=str(i) if k<3 else '新'+str(k-2)
            txt(ax,x+.17+.367*k+.04*(k>=3),2.36,text,8,secondary,False,'center')
    txt(ax,13.25,2.15,'通过数',11,secondary,True,'center')
    for k,(a,label) in enumerate(zip('OFD CBJ'.replace(' ',''),['历史第三章','统一第三章','基础监督 · 关 CBF','基础监督 · 开 CBF','增强监督 · 关 CBF','增强监督 · 开 CBF'])):
        y=2.65+k*.66+.17*(k>=2)
        txt(ax,.37,y+.25,a,13,blue,True);txt(ax,.76,y+.25,label,12,dark,True if a in 'FJ' else False)
        for j,s in enumerate(sc):
            for h,i in enumerate(ids):
                value,=[z[a+'_结果'] for z in d if z['场景']==s and int(z['编号'])==i]
                bg,fg,mark=cols[value]
                x=3.3+2.35*j+.367*h+.04*(h>=3)
                rect(ax,x,y,.336,.49,bg)
                txt(ax,x+.168,y+.243,mark if value!='通过' else '过',10,fg,True,'center')
        txt(ax,13.25,y+.246,'%d / 24'%sum(int(z[a]) for z in d),13,teal if a=='J' else dark,True,'center')
    ax.plot([.37,13.62],[3.96,3.96],color='#C5D3DC',lw=.85)
    txt(ax,.35,7.18,'新 1、2、3 分别对应编号 70689、54101、23332。D 与 F 保留各自的障碍参数化。J 为完整第五章。',10,secondary)
    txt(ax,.35,7.58,'每个方案包含 4 个场景 × 6 组编号。结论限定在该闭环样本，未将诊断或补丁回归计入通过率。',10,secondary)
    fig.savefig(D/'配对结果图.png',dpi=150);plt.close(fig)
def qp():
    d=rows('首帧与上限诊断.csv')
    fig,ax=canvas(11.7,5.8)
    txt(ax,.32,.39,'CI-7 首次 QP 求解的互补残差',17,dark,True)
    txt(ax,.32,.88,'编号 1 同一初态，横轴为对数刻度。标注为 HPIPM 迭代次数。',11,secondary)
    def xx(k):return 3.91+(k+12)*1.27
    for k in range(-12,-5):
        x=xx(k)
        ax.plot([x,x],[1.55,4.94],ls='--' if k==-8 else '-',lw=1.65 if k==-8 else .65,color=blue if k==-8 else '#d7e4e8')
        txt(ax,x,1.30,'1e'+str(k) if k!=-8 else '阈值 1e−8',10,blue if k==-8 else secondary,k==-8,'center')
    for i,(a,label) in enumerate(zip(['old','V','partial','strict','mask','F'],['原始 50 次上限','仅增加到 100 次','漏掉第 2 行下界','仅统一验收与初值','仅完整屏蔽无效边界','完整屏蔽并统一求解'])):
        row,=[z for z in d if z['组']==a]
        y=1.84+i*.56
        txt(ax,.35,y,label,11,dark,True if a=='F' else False)
        x=xx(np.log10(float(row['首帧互补'])))
        c=teal if int(row['首帧原生码'])==0 else red
        ax.plot([xx(-12),x],[y,y],color=c,lw=3,alpha=.34)
        ax.scatter(x,y,s=68,c=c)
        txt(ax,x+.16,y,str(int(row['首帧迭代']))+' 次',10,c,True)
    txt(ax,.35,5.35,'原始边界下，单纯加预算仍触顶。屏蔽所有停用边界后，保留原容差、原预算即可收敛。',11,secondary)
    fig.savefig(D/'求解残差图.png',dpi=150);plt.close(fig)
if __name__=='__main__':paired();qp()
