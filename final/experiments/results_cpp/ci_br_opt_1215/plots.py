"""Build the offline CarSim comparison from the paired 25 ms samples in series.csv."""
import argparse
import csv
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parent
FIELDS = ("gap", "y", "yaw_deg", "vx_kmh", "left_right_edge")


def paired_data(version):
    data = {group: [] for group in ("ci", "br")}
    with (ROOT / "series.csv").open(encoding="utf-8-sig", newline="") as stream:
        records = list(csv.DictReader(stream))
    for group in data:
        for run in range(1, 4):
            pair = []
            seed = None
            for tag in ("repeat", version):
                rows = [r for r in records if r["group"] == group and r["version"] == tag
                        and int(r["run"]) == run]
                if not rows:
                    raise ValueError(f"Missing {group} run {run} {tag} in series.csv")
                if seed is None:
                    seed = int(rows[0]["seed"])
                frames = []
                for i, row in enumerate(rows):
                    if int(row["seed"]) != seed or not math.isclose(float(row["t"]), i / 40, abs_tol=1e-6):
                        raise ValueError(f"Seed or time mismatch at {group} run {run} {tag} frame {i}")
                    point = [float(row[field]) for field in FIELDS]
                    if not all(map(math.isfinite, point)):
                        raise ValueError(f"Invalid value at {group} run {run} {tag} frame {i}")
                    frames.append(point)
                pair.append(frames)
            if len(pair[0]) != len(pair[1]) or len(pair[0]) < 2:
                raise ValueError(f"Unpaired traces for {group} run {run}")
            data[group].append(dict(seed=seed, pair=pair))
    return data


HTML = r"""<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>CarSim 逐帧对照 · CI-7 与 BR-02</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#eff3f5;color:#142e41;font:14px/1.45 system-ui,"Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1180px;margin:auto;padding:18px 22px 24px}
header,nav,.row,.controls,.legend,.slider,.series{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
header,nav,.row{justify-content:space-between}
h1{font-size:23px;margin:0;letter-spacing:.02em}h2{font-weight:600;font-size:14px;margin:0}
.meta,footer,small{color:#526978;font-size:12px}.meta{letter-spacing:.025em}
nav{margin:13px 0}
button,select{font:inherit;cursor:pointer;background:white;border:1px solid #cbd6de;border-radius:7px;padding:6px 12px;color:#243f52}
button:hover,select:hover{border-color:#547487}button[aria-pressed=true]{color:white;background:#173e54;border-color:#173e54}
button:focus-visible,input:focus-visible,select:focus-visible{outline:3px solid #4c9ccb;outline-offset:2px}
.controls{gap:5px}label{font-size:13px}
.metrics{display:grid;gap:12px;grid-template-columns:1fr 1fr;margin-bottom:12px}
.box{border-radius:12px;border:1px solid #dbe3e7;background:white;padding:12px 16px}
.metric .row+div{margin-top:4px}
.metric button{border:0;padding:2px 0;display:flex;gap:6px;align-items:baseline;font-size:20px;font-weight:650}
.metric button:hover{text-decoration:underline}.metric button small{font-weight:400}
.delta{font-size:14px;font-weight:600}.series{gap:12px}.series span{color:#68808f}
.a{color:#a04e09}.b{color:#00746d}.legend{font-size:13px;font-weight:600}
.sample{display:inline-block;width:25px;border-top:3px solid;vertical-align:middle;margin-right:6px}
.a .sample{border-top-style:dashed}.frame{font-size:16px;font-weight:650;min-width:75px;text-align:center}
.slider{flex-wrap:nowrap;gap:8px}.slider input{min-width:65px;flex:auto;accent-color:#173e54}
.slider button{font-size:16px;line-height:1.15;padding:4px 9px}
.charts{padding-top:10px;padding-bottom:10px}
.plot{padding-top:6px;margin-top:5px;border-top:1px solid #e1e8ec}
.plot .row{padding:0 5px;gap:3px}.readout{display:flex;gap:17px;font-weight:600}
svg{display:block;overflow:visible;width:100%;touch-action:pan-y;cursor:crosshair}
svg text{font:12px system-ui,sans-serif;fill:#506775}footer{margin-top:11px;line-height:1.8}
@media(max-width:810px){.metrics{grid-template-columns:1fr;gap:8px}main{padding:12px}.box{padding:10px}.meta{font-size:11px}.series{gap:8px}.metric button{font-size:18px}.series small{font-size:11px}.plot .row{font-size:12px}h2{font-size:13px}button,select{padding:6px 8px}}
@media(max-width:460px){.metric button{display:block;text-align:left}.metric small{display:block}.readout{gap:8px}.charts>.row{gap:6px}.slider{width:100%}}
</style>
<main>
<header><h1>CarSim 逐帧对照</h1><div class="meta">NP40　·　25 ms × 50　·　局部半径上限 2.80 m　·　__VERSION__</div></header>
<nav>
  <div class="controls"><button id="ci">CI-7　第四章独立切入</button><button id="br">BR-02　第五章联合急刹</button></div>
  <label>种子　<select id="seed"></select></label>
  <div class="controls"><button id="focus">关键时段</button><button id="all">全程</button></div>
</nav>
<div class="metrics" id="metrics"></div>
<section class="box charts">
  <div class="row">
    <div class="legend"><span class="a"><i class="sample"></i>修改前</span><span class="b"><i class="sample"></i>修改后</span></div>
    <div class="slider"><button id="prev" aria-label="上一帧">−</button><input type="range" id="frame" step="1" aria-label="仿真帧"><button id="next" aria-label="下一帧">＋</button><output id="time" class="frame"></output></div>
    <small>横轴为仿真时间（s）</small>
  </div>
  <div id="plots"></div>
</section>
<footer>
移动指针可同步读数，点击上方极值可定位对应帧。选中滑块后，方向键每次移动 25 ms。圆点和菱形标出两版各自的全程最小值。<br>
净距仅计算自车与 1 号车的车身矩形间距。道路余量取自车外缘到较近道路边界的距离。两项均以 25 ms 采样位姿重算。横向位置向左为正，原车道中心为 0 m。<br>
数据来自同一随机种子的两次 CarSim 仿真。上方差值为修改后减修改前，曲线读数按同一时刻对齐。
</footer>
</main>
<script>
"use strict";
const data=__DATA__;
const $=id=>document.getElementById(id);
const colors=["#b05b13","#007e77"], labels=["修改前","修改后"];
const names=["与 1 号车的净距","自车横向位置","自车航向角","自车纵向速度","道路余量"];
const units=["m","m","°","km/h","m"], digits=[3,3,2,2,3];
let scene="ci",run=0,full=false,pair,mins,lo,hi,current,plots=[];
const seconds=i=>(i/40).toFixed(3)+" s";
const fixed=(v,n)=>Math.abs(v)<.5*Math.pow(10,-n)?(0).toFixed(n):v.toFixed(n);
const fmt=(v,j)=>fixed(v,digits[j]);
const minAt=(points,j)=>points.reduce((best,p,i)=>p[j]<points[best][j]?i:best,0);

function loadScene(next){
  scene=next;
  $("seed").innerHTML=data[scene].map((r,i)=>'<option value="'+i+'">'+r.seed+'</option>').join("");
  $("seed").value=String(run);
  chooseRun();
}
function chooseRun(){
  run=Number($("seed").value);
  pair=data[scene][run].pair;
  mins={};
  const tiles=[];
  for(const j of [0,4]){
    const idx=pair.map(group=>minAt(group,j));
    mins[j]=idx;
    const values=pair.map((group,v)=>group[idx[v]][j]);
    const diff=values[1]-values[0];
    const title=j===0?"与 1 号车的最小净距":"最小道路余量";
    const change=(diff>0?"+":"")+fixed(diff,3)+" m";
    const buttons=values.map((val,v)=>'<button class="'+(v?"b":"a")+'" data-frame="'+idx[v]+'" aria-label="定位'+labels[v]+title+'">'+fmt(val,j)+' m <small>'+seconds(idx[v])+'</small></button>');
    tiles.push('<section class="box metric"><div class="row"><h2>'+title+'</h2><span class="delta">'+change+'</span></div><div class="series">'+buttons.join("<span>→</span>")+'</div></section>');
  }
  $("metrics").innerHTML=tiles.join("");
  $("metrics").querySelectorAll("button").forEach(b=>b.onclick=()=>seek(Number(b.dataset.frame)));
  current=mins[0][1];
  draw();
}

function stepSize(raw){
  const power=Math.pow(10,Math.floor(Math.log10(raw)));
  return power*[1,2,2.5,5,10].find(k=>k*power>=raw);
}
function draw(){
  for(const id of ["ci","br","all","focus"]){
    $(id).setAttribute("aria-pressed",String(id===scene||id===(full?"all":"focus")));
  }
  const last=pair[0].length-1;
  const extremes=[...mins[0],...mins[4]];
  const focus=scene==="ci"?[5.75,8.25]:[9.5,15.5];
  lo=full?0:Math.max(0,Math.min(focus[0]*40,Math.min(...extremes)-12));
  hi=full?last:Math.min(last,Math.max(focus[1]*40,Math.max(...extremes)+12));
  $("frame").min=lo;
  $("frame").max=hi;
  const host=$("plots"),w=Math.round(host.clientWidth);
  const left=50,right=w-20,top=9,bottom=91,height=116;
  const x=i=>left+(i-lo)/(hi-lo)*(right-left);
  const tstep=stepSize((hi-lo)/40/Math.max(3,Math.floor((right-left)/105)));
  const axes=[0,1,scene==="ci"?2:3,4];
  host.innerHTML="";
  plots=axes.map(j=>{
    const values=pair.flatMap(group=>group.slice(lo,hi+1).map(p=>p[j]));
    const a=Math.min(...values),b=Math.max(...values),pad=Math.max(.01,(b-a)*.08);
    const low=a-pad,high=b+pad,step=stepSize((high-low)/3.6);
    const y=v=>bottom-(v-low)/(high-low)*(bottom-top);
    const grid=[];
    for(let k=Math.ceil(low/step);k<=Math.floor(high/step);k++){
      const v=k*step,py=y(v);
      grid.push('<path d="M'+left+' '+py+' H'+right+'" stroke="'+(k===0?'#a9bac3':'#e5ebee')+'"/><text x="'+(left-8)+'" y="'+(py+4)+'" text-anchor="end">'+Number(v.toFixed(4))+'</text>');
    }
    for(let k=Math.ceil(lo/(tstep*40));k<=Math.floor(hi/(tstep*40));k++){
      const px=x(k*tstep*40);
      grid.push('<path d="M'+px+' '+top+' V'+bottom+'" stroke="#e5ebee"/><text x="'+px+'" y="'+(bottom+18)+'" text-anchor="middle">'+Number((k*tstep).toFixed(3))+'</text>');
    }
    // Draw the dashed baseline last so exact overlaps remain visible.
    for(const v of [1,0]){
      const points=pair[v].slice(lo,hi+1).map((p,i)=>x(i+lo).toFixed(2)+","+y(p[j]).toFixed(2)).join(" ");
      grid.push('<polyline points="'+points+'" fill="none" stroke="'+colors[v]+'" stroke-width="'+(v?2.6:2.1)+'" stroke-linejoin="round" '+(v?'':'stroke-dasharray="6 4"')+'/>');
    }
    if(mins[j]) mins[j].forEach((i,v)=>{
      const px=x(i),py=y(pair[v][i][j]);
      grid.push('<g transform="translate('+px+' '+py+')" fill="'+colors[v]+'" stroke="white" stroke-width="1.4">'+(v?'<path d="M0 -6 L6 0 L0 6 L-6 0 Z"/>':'<circle r="5"/>')+'</g>');
    });
    grid.push('<g class="cursor"><path d="M0 '+top+' V'+bottom+'" stroke="#345169" stroke-dasharray="3 3"/><circle r="3" fill="white" stroke="'+colors[0]+'" stroke-width="1.6"/><circle r="3" fill="white" stroke="'+colors[1]+'" stroke-width="1.6"/></g>');
    const plot=document.createElement("div");
    plot.className="plot";
    plot.innerHTML='<div class="row"><h2>'+names[j]+'（'+units[j]+'）</h2><div class="readout"><span class="a"></span><span class="b"></span></div></div><svg viewBox="0 0 '+w+' '+height+'" role="img" aria-label="'+names[j]+'修改前后对比">'+grid.join("")+'</svg>';
    host.appendChild(plot);
    const svg=plot.querySelector("svg"),cursor=plot.querySelector(".cursor");
    const dots=cursor.querySelectorAll("circle"),texts=plot.querySelectorAll(".readout span");
    svg.onpointermove=svg.onpointerdown=ev=>{
      const rect=svg.getBoundingClientRect();
      seek(lo+Math.round(((ev.clientX-rect.left)*w/rect.width-left)/(right-left)*(hi-lo)));
    };
    return i=>{
      cursor.setAttribute("transform","translate("+x(i)+" 0)");
      pair.forEach((group,v)=>{
        const value=group[i][j];
        dots[v].setAttribute("cy",y(value));
        texts[v].textContent=labels[v]+" "+fmt(value,j);
      });
    };
  });
  seek(current);
}
function seek(i){
  current=Math.max(lo,Math.min(hi,i));
  $("frame").value=current;
  $("time").textContent=seconds(current);
  plots.forEach(update=>update(current));
}
$("ci").onclick=()=>loadScene("ci");
$("br").onclick=()=>loadScene("br");
$("seed").onchange=chooseRun;
$("all").onclick=()=>{full=true;draw()};
$("focus").onclick=()=>{full=false;current=mins[0][1];draw()};
$("frame").oninput=ev=>seek(Number(ev.target.value));
$("prev").onclick=()=>seek(current-1);
$("next").onclick=()=>seek(current+1);
window.addEventListener("resize",draw);
loadScene("ci");
</script>
</html>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", action="store_true", help="Use provisional final data instead of stable")
    args = parser.parse_args()
    version = "final" if args.preview else "stable"
    data = paired_data(version)
    text = HTML.replace("__VERSION__", "预览版 repeat → final" if args.preview else "repeat → stable")
    text = text.replace("__DATA__", json.dumps(data, allow_nan=False, separators=(",", ":")))
    (ROOT / "plots.html").write_text(text, encoding="utf-8")
    print(f"plots.html: repeat vs {version}, {sum(len(d) for d in data.values())} pairs")


if __name__ == "__main__":
    main()
