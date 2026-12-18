"""Make the self-contained, full-rate trajectory viewer from the 90 P2 runs."""
import csv
import json
from geometry_audit import ROOT, SCENES, ARMS, EGO, DT, Vehicle, read_trace, np


def data_for(scene, run):
    group = {}
    for arm in ARMS:
        d = ROOT / "runs" / scene / str(run) / arm
        q = json.loads((d / "scenario.json").read_text(encoding="utf-8-sig"))
        with (d / "metrics_ch5kernel_carsim.csv").open(encoding="utf-8-sig") as f:
            metrics, = csv.DictReader(f)
        tr = read_trace(d)
        assert (d / "verified.json").is_file() and q["method"] == arm
        assert np.allclose(tr["t"], DT*np.arange(len(tr["t"])), atol=1e-8, rtol=0.)
        car = Vehicle(tr, "ego_", *EGO)
        gaps = {}
        for a in q["actors"]:
            if a["active"]:
                s = a["slot"]
                assert np.all(tr[f"a{s}_valid"] == 1)
                gaps[s] = car.gap(Vehicle(tr, f"a{s}_", a["length"], a["width"]))
        slot = np.array(list(gaps))[np.argmin(list(gaps.values()), axis=0)]
        nearest = np.minimum.reduce(list(gaps.values()))
        assert abs(min(nearest)-float(metrics["min_gap_m"])) < .0003
        series = [nearest, 3.6*tr["ego_vx"], car.y, np.degrees(tr["delta_rad"])]
        if scene == "BR-02":
            series += [gaps[1], gaps[2]]
        assert group.setdefault("seed", q["seed"]) == q["seed"]
        assert group.setdefault("n", len(nearest)) == len(nearest)
        flags = [label for k, label in (("collision_obb","碰撞"),("fault_stop_frames","故障停车"),
                 ("offroad","越界"),("stopped_early","提前结束")) if int(metrics[k])]
        group.setdefault("arms", []).append(dict(
            series=[np.round(v, 6).tolist() for v in series], slots=slot.tolist(),
            minima=[int(np.argmin(v)) for v in series],
            ok=int(metrics["success"]), state="成功" if int(metrics["success"]) else "、".join(flags) or "失败"))
    return group


HTML = """<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>CarSim · P2 三章轨迹对比</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f3f6f8;color:#162b3a;font:14px/1.55 "Microsoft YaHei","PingFang SC",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1470px;margin:auto;padding:20px 3%}header,.controls,.line,.key{display:flex;align-items:center;flex-wrap:wrap;gap:10px}
h1{font-size:24px;letter-spacing:1px;margin:0}header{justify-content:space-between}small,footer,.sub{color:#526777;font-size:13px}
label{display:flex;align-items:center;gap:8px}select,button{font:inherit;color:inherit;background:white;border:1px solid #c5d3dd;border-radius:6px;padding:7px 11px;cursor:pointer}
button:hover,select:hover{background:#edf6fb}button:focus-visible,select:focus-visible,input:focus-visible{outline:2px solid #246da7}
.controls{margin:15px 0;gap:12px 24px}.grid,.key{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}
.key{grid-template-columns:repeat(3,minmax(0,1fr))}.key button{border-top:3px solid var(--c);text-align:left;padding:10px 14px}
.key b{color:var(--c)}.key strong{font-size:21px}.key span{font-size:12px;float:right;padding:2px 5px;border-radius:4px;background:#eef6f4;color:#286255}
.key span.fail{background:#ffefea;color:#a0391e}.key em{font-style:normal;font-size:12px;color:#536977}
.line{margin:14px 0}.line input{flex:1;min-width:120px;accent-color:#233e55}.line output{font:bold 16px monospace;min-width:90px}
article{background:white;border:1px solid #dce4ea;border-radius:8px;padding:10px 13px 5px;min-width:0}
article div{display:flex;align-items:center;flex-wrap:wrap;gap:4px 14px}article strong{font-size:15px;margin-right:auto}
article span{font-weight:600;font-size:13px}canvas{width:100%;height:clamp(174px,24vh,345px);display:block;cursor:crosshair;touch-action:pan-y}
footer{padding:11px 0}#note{margin:0 0 9px;color:#304b60}#obj[hidden]{display:none}
@media(max-width:850px){.grid,.key{grid-template-columns:1fr}main{padding:12px}.key{gap:5px}.key button{padding:5px 10px}.key strong{font-size:16px}.key br{display:none}.key b{margin-right:10px}.line{position:sticky;top:0;z-index:2;background:#f3f6f8;padding:6px 0}.line .sub{display:none}canvas{height:210px}}
</style>
<main>
<header><h1>三章轨迹对比</h1><small>P2　/　CarSim　/　90 次仿真　/　采样间隔 25 ms</small></header>
<div class="controls">
<label>场景<select id="scene"></select></label>
<label>种子<select id="seed"></select></label>
<label id="obj">净距对象<select id="target"><option value="0">全部周车的最小值</option><option value="4">1 号 · 原前车</option><option value="5">2 号 · 左侧邻车</option></select></label>
<label><input type="checkbox" id="zoom">放大最小净距附近的纵轴</label>
</div>
<div id="note"></div>
<div id="key" class="key"></div>
<div class="line"><output id="now"></output><button id="prev" aria-label="上一帧">−</button><input id="time" type="range" min="0" step="1" aria-label="所有图表的共同时间"><button id="next" aria-label="下一帧">＋</button><span class="sub">移动指针联读四图，点击上方方法跳到最近点</span></div>
<div class="grid" id="plots"></div>
<footer>四图共用时间轴，横轴单位为秒。空心圆标出各方法对所选对象的最小净距，实心圆为当前时刻。曲线重合时，虚线和点线下方为实线。横向位置以中车道为零，左正右负，灰色虚线为 ±1.75 m 车道分界。<br>
净距按逐帧车体有向矩形计算，相交记零。受轨迹存储精度影响，数值可能与汇总表有微小差异。速度为车体纵向速度，转角为控制指令。碰撞和故障停车试验保留全程记录，状态按全程判定。相同种子采用相同场景规则，切入触发可随自车状态改变。</footer>
</main>
<script>
const db=__DATA__;
const el=id=>document.getElementById(id), scene=el('scene'), seed=el('seed'), target=el('target'), slider=el('time');
const titles=['车体净距 · m','纵向速度 · km/h','横向位置 · m','转角指令 · °'];
const methods=['第三章单独','第四章单独','第五章联合'], short=['三','四','五'], colors=['#15578c','#b25210','#087264'], dash=[[],[9,4],[2,4]];
const scenarios={'LC-01':'邻道后方快车','BR-02':'标准前车急刹','CI-7':'极限切入','CI-01':'常规切入','CO-01':'前车切出','DN-01':'密集跟驰','BS-01':'双侧切入','CH-01':'连锁切入','S1-dense':'密集超车','S5-mixed':'混合切入'};
const notes={'LC-01':'重点观察第二个种子换道前后的转角峰值、越线时刻和最近点。','BR-02':'切换净距对象可分开查看前 8 秒跟车、早期左侧近擦和后段超越原前车。','CI-7':'触发中心距 13 m，变道历时 3.5 s。比较第三章和联合各自的全程最小净距。','S1-dense':'各方法在三个种子下分别重复同一条运动轨迹。','S5-mixed':'修正后的 2 号车在第 4 秒开始减速。第三章单独运行存在碰撞。'};
let run, metric, ranges, frame, pending=0;
const fmt=i=>(i/40).toFixed(3), val=(v,j)=>v.toFixed(j===1?2:3);
Object.keys(scenarios).forEach(k=>scene.add(new Option(k+' · '+scenarios[k],k)));
const canvases=titles.map((title,j)=>{
 const p=document.createElement('article');
 p.innerHTML='<div><strong>'+title+'</strong>'+colors.map((c,a)=>'<span style="color:'+c+'" id="v'+j+a+'"></span>').join('')+'</div><canvas aria-label="'+title+'"></canvas>';
 el('plots').append(p);
 const cv=p.querySelector('canvas');
 cv.onpointermove=cv.onpointerdown=e=>{let box=cv.getBoundingClientRect();jump(Math.round((e.clientX-box.left-51)/(box.width-67)*(run.n-1)))};
 return cv;
});
function choose(){
 seed.length=0;
 db[scene.value].forEach((r,i)=>seed.add(new Option((i+1)+'　'+r.seed,i)));
 seed.selectedIndex=scene.value==='LC-01'?1:0;
 el('obj').hidden=scene.value!=='BR-02'; target.value='0';update();
}
function update(){
 run=db[scene.value][seed.selectedIndex]; metric=[Number(target.value),1,2,3];
 el('note').textContent=notes[scene.value]||'按同一时刻比较三种方法的行驶轨迹和车体余量。';
 slider.max=run.n-1;el('key').innerHTML='';
 run.arms.forEach((r,a)=>{
  const k=metric[0],i=r.minima[k],s=k===0?r.slots[i]:k-3;
  const b=document.createElement('button'); b.style.setProperty('--c',colors[a]); b.onclick=()=>jump(i);
  b.innerHTML='<span class="'+(r.ok?'':'fail')+'">'+r.state+'</span><b>'+['━━','┄┄','····'][a]+' '+methods[a]+'</b><br><strong>'+r.series[k][i].toFixed(5)+' m</strong> <em> 最小值　'+fmt(i)+' s　'+s+' 号车</em>';
  el('key').append(b);
 });
 ranges=metric.map((k,j)=>{
  let lo=Infinity,hi=-Infinity;
  run.arms.forEach(r=>{lo=Math.min(lo,...r.series[k]);hi=Math.max(hi,...r.series[k])});
  if(j===0){
   lo=0;
   if(el('zoom').checked)hi=Math.max(1,1.35*Math.max(...run.arms.map(r=>r.series[k][r.minima[k]])));
  }
  if(j===2){lo=Math.min(lo,-1.8);hi=Math.max(hi,1.8)}
  const pad=Math.max((hi-lo)*.08,.02);
  return [j===0?0:lo-pad,hi+pad];
 });
 jump(run.arms[2].minima[metric[0]]);
}
function jump(i){
 frame=Math.min(run.n-1,Math.max(0,i));slider.value=frame;
 if(!pending)pending=requestAnimationFrame(draw);
}
function draw(){
 pending=0;el('now').textContent=fmt(frame)+' s';
 canvases.forEach((cv,j)=>{
  let c=cv.getContext('2d'),W=cv.clientWidth,H=cv.clientHeight,D=window.devicePixelRatio||1;
  cv.width=Math.round(W*D);cv.height=Math.round(H*D);c.scale(D,D);
  const [lo,hi]=ranges[j],x=i=>51+i*(W-67)/(run.n-1),y=v=>H-28-(v-lo)*(H-42)/(hi-lo);
  function line(x0,y0,x1,y1,color,pattern=[]){c.beginPath();c.lineWidth=1;c.setLineDash(pattern);c.strokeStyle=color;c.moveTo(x0,y0);c.lineTo(x1,y1);c.stroke()}
  function dot(xx,yy,r,col,fill){c.beginPath();c.setLineDash([]);c.arc(xx,yy,r,0,Math.PI*2);c.fillStyle=fill;c.fill();c.lineWidth=2;c.strokeStyle=col;c.stroke()}
  c.textAlign='right';c.fillStyle='#526777';c.font='12px Arial';
  for(let q=0;q<=4;q++){
   let v=lo+q*(hi-lo)/4;line(51,y(v),W-16,y(v),'#dce6ec');c.fillText(v.toFixed(hi-lo<2?2:1),44,y(v)+4);
  }
  c.textAlign='center';
  for(let i=0;i<run.n;i+=200){line(x(i),14,x(i),H-28,'#e3e9ee');c.fillText(String(i/40),x(i),H-8)}
  if(j===2)for(let v of [-1.75,1.75])line(51,y(v),W-16,y(v),'#7b8f9f',[4,4]);
  line(x(frame),10,x(frame),H-25,'#344659');
  const k=metric[j];
  c.save();c.beginPath();c.rect(50,12,W-65,H-39);c.clip();
  run.arms.forEach((r,a)=>{
   const z=r.series[k];c.beginPath();c.strokeStyle=colors[a];c.lineWidth=[2.8,2.3,2.6][a];c.setLineDash(dash[a]);
   z.forEach((v,i)=>i?c.lineTo(x(i),y(v)):c.moveTo(x(i),y(v)));c.stroke();
   el('v'+j+a).textContent=short[a]+' '+val(z[frame],j)+(k===0?' ('+r.slots[frame]+'号)':'');
  });
  c.restore();
  run.arms.forEach((r,a)=>{
   const z=r.series[k],i=r.minima[k];
   if(j===0)dot(x(i),y(z[i]),6,colors[a],'#fff');
   if(z[frame]<=hi)dot(x(frame),y(z[frame]),2.5,colors[a],colors[a]);
  });
 });
}
scene.onchange=choose;seed.onchange=target.onchange=update;slider.oninput=()=>jump(+slider.value);
el('zoom').onchange=()=>{let t=frame;update();jump(t)};
el('prev').onclick=()=>jump(frame-1);el('next').onclick=()=>jump(frame+1);
window.onresize=()=>jump(frame);choose();
</script></html>"""


if __name__ == "__main__":
    data = {s: [data_for(s, i) for i in (1, 2, 3)] for s in SCENES}
    output = ROOT / "三章轨迹对比.html"
    output.write_text(HTML.replace("__DATA__", json.dumps(data, separators=(",", ":"), allow_nan=False)),
                      encoding="utf-8")
    print("Saved 90 runs in", output.stat().st_size, "bytes")
