"""Create the requested four-column view, keeping both original adaptive comparisons intact."""
from pathlib import Path
import csv
D=Path(__file__).resolve().parent
def read(n):
    with (D/n).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def save(n,r):
    with (D/n).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(r[0].keys()));w.writeheader();w.writerows(r)
names=['冻结P2','六维MGS','全时段修正','低速3秒复验']
groups=read('复验联合指标.csv')
runs=read('复验逐次明细.csv')
assert len(groups)==65 and len(runs)==150
out=[]
for sc in dict.fromkeys(z['场景'] for z in groups):
    g={z['预测来源']:z for z in groups if z['场景']==sc}
    for k in groups[0]:
        if k in ['场景','预测来源'] or k.startswith('相对'):continue
        row={'场景':sc,'指标':k,**{n:g[n][k] for n in names}}
        if not any(row[n] for n in names):continue
        for n in names[:-1]:
            a,b=row[names[-1]],row[n]
            row['复验减'+n]=float(a)-float(b) if a and b else ''
        out.append(row)
save('自适应3秒版四方案指标对照.csv',out)
rows=[r for r in runs if r['预测来源'] in names]
assert len(rows)==120
save('自适应3秒版四方案逐次明细.csv',rows)
for sc in ('全部','BR-02','常规六场景','CI-7','S5-mixed'):
    for z in out:
        if z['场景']==sc and z['指标'] in ('平均车速_kmh','最小净距_m','最低TTC_s','纵向加加速度RMS_mps3'):
            print(sc,z['指标'],round(float(z[names[-1]]),5),[round((float(z[names[-1]])/float(z[n])-1)*100,3) if float(z[n]) else None for n in names[:-1]])
