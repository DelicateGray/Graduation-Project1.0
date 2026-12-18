"""Build a full-rate offline viewer for the new six-feature HD causal model."""
import base64
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parent
SCENES = ('CI-7','BR-02','S1-dense','S5-mixed','CI-01','CO-01','LC-01','DN-01','BS-01','CH-01')


def encode(array):
    return base64.b64encode(array.tobytes(order='C')).decode("ascii")


def extract(d):
    stamp = json.loads((d/'verified.json').read_text(encoding='utf-8-sig'))
    manifest=json.loads((ROOT/'manifest.json').read_text(encoding='utf-8-sig'))
    assert (stamp['runner'],stamp['checkpoint'],stamp['service'])==(manifest['runner'],manifest['model'],manifest['runtime'])
    for key in ('raw5s.npz','mgs_p2.csv','scenario.json'):
        assert hashlib.sha256((d/key).read_bytes()).hexdigest()==stamp["files"][key]
    cfg=json.loads((d/'scenario.json').read_text(encoding='utf-8-sig'))
    assert cfg["seed"]==stamp["seed"] and cfg["case"]==stamp["case"] and not cfg["oracle_fill"]
    with np.load(d/'raw5s.npz',allow_pickle=False) as data:
        t,state,code,xy,grid=(data[k] for k in ('times','state','code','xy','future_s'))
    n=len(t)
    assert n==stamp['n_obs'] and np.allclose(t,np.arange(n)*.05)
    assert np.allclose(grid,np.arange(1,26)*.2) and xy.shape==(n,5,25,2)
    active=state[:,1:,0]>0
    assert np.all(active==active[:1]) and np.all(active==(code>0))
    assert np.all(np.isfinite(state)) and np.isfinite(xy[code==1]).all() and np.isnan(xy[code!=1]).all()
    assert set(np.unique(code))<={0,1,2,3,4,5}
    # Independent comparison of first MGS knot and the actual 3.05 s P2 tail.
    seen=set()
    worst=0.
    with (d/'mgs_p2.csv').open(encoding='utf-8-sig',newline='') as f:
        for r in csv.DictReader(f):
            k=int(r['seq'])
            i=int(r['slot'])-1
            assert (k,i) not in seen and int(r['code'])==code[k,i] and abs(t[k]-float(r['t']))<1e-8
            seen.add((k,i))
            for j,tau in [(4,.2),(61,3.05)]:
                p=xy[k,i]
                actual=np.array([float(r[f'x{j}']),float(r[f'y{j}'])])
                if code[k,i]==1:
                    want=p[0] if j==4 else .75*p[14]+.25*p[15]
                else:
                    want=state[k,i+1,1:3]+tau*state[k,i+1,3:5]
                assert np.isfinite(actual).all()
                worst=max(worst,float(np.max(abs(actual-want))))
    assert len(seen)==np.sum(active) and worst<1e-7 and (code==1).sum()==stamp['network_packets']
    result={}
    for i in np.flatnonzero(active[0]):
        obs=state[:,i+1,1:5]
        rel=xy[:,i]-obs[:,None,:2]
        rel[code[:,i]!=1]=0
        # Preserve all 25 forecast knots; bound quantization to 2 mm x and 0.25 mm y.
        units=np.rint(rel*[250,2000])
        packed=units.astype('<i2' if np.max(np.abs(units))<=32767 else '<i4')
        assert np.all(np.abs(packed/[250,2000]-rel)<=[.002000001,.000250001])
        result[str(i+1)]=dict(obs=encode(obs.astype('<f8')),code=encode(code[:,i].astype('u1')),
                              xy=encode(packed),width=packed.itemsize)
    return dict(seed=cfg['seed'],n=n,agents=result,success=stamp['success']),worst,int(np.sum(code==1))


HTML="""<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>六维 MGS 周车预测与实测轨迹 · HD causal v1 / s42</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f2f6f8;color:#182e40;font:14px/1.65 "Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1440px;margin:auto;padding:22px 3%}header,nav,.line,.legend{display:flex;align-items:center;gap:14px;flex-wrap:wrap}
header{justify-content:space-between}h1{font-size:24px;margin:0}small,footer{color:#536777;font-size:13px}
nav{margin:16px 0;gap:12px 24px}label{display:flex;align-items:center;gap:9px}button,select,input{font:inherit;border-radius:5px;border:1px solid #c3d0da;color:inherit;background:white;padding:5px 10px}
button,select{cursor:pointer}button:hover{background:#eff5fa}.line{gap:10px;margin:10px 0}.line input[type=range]{flex:1;min-width:100px;accent-color:#216295}
input[type=number]{width:89px}#status{border-left:3px solid #3475a2;background:#e8f0f5;padding:9px 15px;margin:15px 0;color:#21455f}
.plots{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:14px;margin-top:10px}article,.table{background:white;border:1px solid #dbe4eb;border-radius:8px;padding:12px 16px;min-width:0}
article b{font-size:16px}.legend strong{font-size:14px}.legend small{margin-left:auto}
canvas{display:block;width:100%;height:clamp(235px,32vh,360px)}.table{margin-top:14px;overflow:auto}
table{border-collapse:collapse;width:100%;white-space:nowrap}th,td{text-align:right;padding:7px;border-bottom:1px solid #e5ecf1}th:first-child,td:first-child{text-align:left}th{color:#3b5265}
.real{color:#176283}.pred{color:#b4471a}.cv{color:#537b42}td.pred{font-weight:600}footer{margin:12px 0}
@media(max-width:820px){.plots{grid-template-columns:1fr}main{padding:12px}h1{font-size:20px}.line{gap:6px}nav{gap:8px}}
</style><main>
<header><h1>六维 MGS 周车预测与实测轨迹</h1><small>HD causal v1 · s42　/　CarSim 联合运行　/　__N__ 组</small></header>
<nav><label>场景<select id="scene"></select></label><label>种子<select id="seed"></select></label>
<label>预测目标<select id="agent"></select></label><button id="reset">返回 CI-7 · 5.50 s</button></nav>
<div class="line"><label>观测时刻<input id="time" type="number" min="0" step="0.05">s</label><button id="prev">−</button>
<input id="slider" type="range" min="0" step="1" aria-label="观测时刻"><button id="next">＋</button><span id="end"></span></div>
<div id="status"></div>
<div class="legend"><strong class="real">━━ 实测未来</strong><strong class="pred">● MGS 原始点</strong><strong class="cv">┄┄ 匀速外推</strong>
<small>横轴为预测时长（秒），纵轴为目标车相对自身当前中心的位移（米）。左为横向正方向。</small></div>
<div class="plots"><article><b>纵向位移 Δx（m）</b><canvas id="x"></canvas></article><article><b>横向位移 Δy（m）</b><canvas id="y"></canvas></article></div>
<div class="table"><table><thead><tr><th>预测时长</th><th class="real">实测 Δx / Δy</th><th class="pred">MGS Δx / Δy</th><th class="cv">匀速 Δx / Δy</th><th>模型误差 m</th><th>匀速误差 m</th></tr></thead><tbody id="body"></tbody></table></div>
<footer>模型输出为 25 个未来点，间隔 0.20 s。连线从实测锚点开始。+3.05 s 是下游 P2 的最后一个未来点，由 +3.00 s 和 +3.20 s 两点插值得到。+5.00 s 保留用于诊断。误差为目标车预测中心与同期实测中心之间的欧氏距离。<br>
实测未来取自该次运行后续的 50 ms 观测，记录结束即停止，缺失值用“—”表示。历史不足时只显示匀速预测。图表保留异常点，纵轴按当前数据自动缩放。为减小文件体积，内嵌模型位移的纵向量化误差不超过 2 mm，横向不超过 0.25 mm。原始记录见各次运行的 raw5s.npz。</footer>
</main><script>
const db=__FORECAST__,get=id=>document.getElementById(id),scene=get('scene'),seed=get('seed'),agent=get('agent'),slider=get('slider'),time=get('time');
const decode=(s,T)=>new T(Uint8Array.from(atob(s),c=>c.charCodeAt(0)).buffer);
const f=v=>Math.abs(v)<.005?'0.00':v.toFixed(2),pair=p=>p?f(p[0])+' / '+f(p[1]):'—',dist=(a,b)=>a&&b?f(Math.hypot(a[0]-b[0],a[1]-b[1])):'—';
const labels=['+0.20 s　首个原始点','+3.05 s　P2 末点','+5.00 s　完整时域'],marks=[4,61,100];
let d,obs,xy,code,k=110;
function chooseScene(){
 seed.length=0;db[scene.value].forEach((v,i)=>seed.add(new Option((i+1)+'　'+v.seed,i)));
 seed.selectedIndex=0;chooseRun();
}
function chooseRun(){
 d=db[scene.value][seed.selectedIndex];agent.length=0;
 Object.keys(d.agents).forEach(s=>agent.add(new Option(s+' 号车',s)));
 agent.selectedIndex=0;slider.max=d.n-1;time.max=(d.n-1)/20;get('end').textContent='/ '+f((d.n-1)/20)+' s';chooseCar();
}
function chooseCar(){
 const p=d.agents[agent.value];obs=decode(p.obs,Float64Array);code=decode(p.code,Uint8Array);xy=decode(p.xy,p.width===4?Int32Array:Int16Array);jump(k);
}
function jump(i){
 k=Math.max(0,Math.min(d.n-1,Math.round(i)));time.value=f(k/20);slider.value=k;
 const truth=[],cv=[],model=code[k]===1?[[0,0]]:[];
 const x0=obs[4*k],y0=obs[4*k+1],vx=obs[4*k+2],vy=obs[4*k+3];
 for(let j=0;j<=100;j++){
  if(k+j<d.n)truth.push([obs[4*(k+j)]-x0,obs[4*(k+j)+1]-y0]);
  cv.push([vx*j/20,vy*j/20]);
 }
 if(code[k]===1)for(let j=0;j<25;j++){
  const b=50*k+2*j,lo=model[4*j],hi=[xy[b]/250,xy[b+1]/2000];
  for(let h=1;h<=4;h++)model.push(lo.map((v,a)=>v+(hi[a]-v)*h/4));
 }
 const why=['空槽','模型预测','历史不足，采用匀速外推','预测无效，采用匀速外推','匀速对照','其他匀速回退'];
 get('status').textContent=why[code[k]]+'　·　当前速度 (vx, vy) = ('+f(vx)+', '+f(vy)+') m/s　·　实测未来可用 '+f((truth.length-1)/20)+' s　·　该次闭环'+(d.success?'成功':'未通过');
 get('body').innerHTML=marks.map((j,i)=>'<tr><td>'+labels[i]+'</td><td class="real">'+pair(truth[j])+'</td><td class="pred">'+pair(model[j])+'</td><td class="cv">'+pair(cv[j])+'</td><td>'+dist(model[j],truth[j])+'</td><td>'+dist(cv[j],truth[j])+'</td></tr>').join('');
 [0,1].forEach(a=>draw(a,truth,cv,model));
}
function draw(a,truth,cv,model){
 const canvas=get(a?'y':'x'),W=canvas.clientWidth,H=canvas.clientHeight,D=window.devicePixelRatio||1,c=canvas.getContext('2d');
 canvas.width=W*D;canvas.height=H*D;c.scale(D,D);
 const vals=[...truth,...cv,...model].map(p=>p[a]);let lo=Math.min(...vals),hi=Math.max(...vals);
 const pad=Math.max((hi-lo)*.075,.15);lo-=pad;hi+=pad;
 const x=j=>55+(W-79)*j/100,y=v=>H-31-(v-lo)*(H-65)/(hi-lo);
 function line(points,col,width=1,dash=[]){
   c.beginPath();c.setLineDash(dash);c.lineWidth=width;c.strokeStyle=col;
   points.forEach(([u,v],i)=>i?c.lineTo(u,v):c.moveTo(u,v));c.stroke();
 }
 function dot(j,v,color,r){c.beginPath();c.arc(x(j),y(v),r,0,Math.PI*2);c.fillStyle=color;c.fill()}
 c.font='12px Arial';c.fillStyle='#4e6678';c.textAlign='right';
 for(let i=0;i<6;i++){
  const v=lo+(hi-lo)*i/5;
  line([[x(0),y(v)],[x(100),y(v)]],'#e1e8ed');
  c.fillText(v.toFixed(hi-lo<1?2:1),48,y(v)+4);
 }
 line([[x(0),y(0)],[x(100),y(0)]],'#9cabb5');
 c.textAlign='center';
 for(let j=0;j<=100;j+=20)c.fillText(String(j/20),x(j),H-9);
 marks.forEach(j=>{line([[x(j),24],[x(j),H-31]],'#8c9aa4',1,[4,4]);c.fillText(f(j/20)+' s',x(j),17)});
 line(truth.map((p,j)=>[x(j),y(p[a])]),'#176283',3.5);
 dot(truth.length-1,truth[truth.length-1][a],'#176283',3.4);
 line(cv.map((p,j)=>[x(j),y(p[a])]),'#537b42',2.2,[7,5]);
 if(model.length){
  line(model.map((p,j)=>[x(j),y(p[a])]),'#b4471a',1.7);
  for(let j=4;j<=100;j+=4)dot(j,model[j][a],'#b4471a',2.7);
  marks.forEach(j=>{dot(j,model[j][a],'#b4471a',5.2);dot(j,model[j][a],'white',2.4)});
 }
}
Object.keys(db).forEach(s=>scene.add(new Option(s,s)));scene.onchange=chooseScene;seed.onchange=chooseRun;agent.onchange=chooseCar;
slider.oninput=()=>jump(+slider.value);time.onchange=()=>jump(+time.value*20);
get('next').onclick=()=>jump(k+1);get('prev').onclick=()=>jump(k-1);get('reset').onclick=()=>{scene.value='CI-7';k=110;chooseScene()};
window.onresize=()=>jump(k);get('reset').onclick();
</script></html>"""


if __name__=='__main__':
    assert __debug__
    db={}
    bound=0.
    count=0
    for scene in SCENES:
        db[scene]=[]
        for run in range(1,4):
            item,err,num=extract(ROOT/'runs'/scene/str(run)/'joint_k2')
            db[scene].append(item)
            bound=max(bound,err)
            count+=num
    out=ROOT/'forecast_view.html'
    n=sum(map(len,db.values()))
    out.write_text(HTML.replace('__N__',str(n)).replace('__FORECAST__', json.dumps(db,separators=(',',':'),allow_nan=False)),encoding='utf8')
    print('runs=',n,'model packets=',count,'max downstream readback error (m)=',bound,'bytes=',out.stat().st_size)
