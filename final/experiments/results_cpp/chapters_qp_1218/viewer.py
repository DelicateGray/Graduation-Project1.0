"""Offline CarSim trace comparison. Reuse the frozen archive's chart layout read-only."""
from collect import *
from plot_trajectories import HTML
def render_set(trials):
    g={'arms':[]}
    for q in trials:
        p=Path(q['path']);cfg=CASES[q['case']]
        trace=geo.read_trace(p)
        t=trace['t'];ego=geo.Vehicle(trace,'ego_',*geo.EGO)
        assert len(t)==g.setdefault('n',len(t)) and np.allclose(t,.025*np.arange(len(t)))
        assert g.setdefault('seed',q['seed'])==cfg['seed']
        g['id']=q['run_id']
        gap={};actors=[]
        for ref in cfg['actors']:
            if not ref['active']:continue
            j=ref['slot'];obj=geo.Vehicle(trace,f'a{j}_',ref['length'],ref['width'])
            assert (trace[f'a{j}_valid']==1).all()
            gap[j]=ego.gap(obj)
            actors.append([j,ref['length'],ref['width'],np.round(obj.x-ego.x,4).tolist(),np.round(obj.y,4).tolist(),np.round(obj.yaw,6).tolist()])
        nearest=np.minimum.reduce(list(gap.values()))
        slot=np.array(list(gap))[np.argmin(list(gap.values()),axis=0)]
        s=load(cached(q))['metrics']
        assert abs(min(nearest)-s['min_gap_m'])<.0003 and s['seed']==q['seed']
        extra=[gap[1],gap[2]] if q['scene']=='BR-02' else []
        series=[nearest,3.6*trace['ego_vx'],ego.y,np.degrees(trace['delta_rad']),*extra]
        flags=[name for k,name in [('collision_obb','碰撞'),('fault','故障停车'),('offroad','越界'),('stopped_early','提前结束')] if s[k]]
        ctrl=trace['control_source'].astype(int)
        g['arms'].append(dict(series=[np.round(v,6).tolist() for v in series],slots=slot.tolist(),minima=[int(np.argmin(v)) for v in series],
            ok=int(s['success']),state='通过' if int(s['success']) else '、'.join(flags) or '未通过',actors=actors,yaw=np.round(ego.yaw,6).tolist(),
            ctrl=ctrl.tolist(),first=[int(np.flatnonzero(ctrl==k)[0]) if k in ctrl else -1 for k in (2,3,4)]))
    return g
STYLE="""
.roads{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px;margin:8px 0 14px}
.road{min-width:0;border:1px solid #dce4ea;border-radius:8px;padding:7px 10px;background:white}
.road .badge{font-weight:600;display:block;margin-bottom:3px}
.road canvas{width:100%;height:120px;cursor:default}
.road button{font-size:12px;margin-right:5px;padding:2px 5px}
.road footer{padding:4px 0 0}.road footer:empty:after{content:'未触发应急制动或故障停车'}
@media(max-width:850px){.roads{grid-template-columns:1fr}}
"""
JS="""
const causes=['常规跟踪','跟车限速','前车制动','规划制动','故障停车','制动释放'];
function initRoads(){
 const root=el('roads');root.innerHTML='';
 run.arms.forEach((r,a)=>{
   const div=document.createElement('section');div.className='road';
   div.innerHTML='<span class="badge" id="label'+a+'"></span><canvas id="road'+a+'" aria-label="'+methods[a]+'车辆位置"></canvas><footer></footer>';
   root.append(div);
   r.first.forEach((k,i)=>{if(k<0)return;const b=document.createElement('button');b.innerText=causes[i+2]+' '+fmt(k)+'s';b.onclick=()=>jump(k);div.lastChild.append(b);});
 });
}
function drawRoads(){
 run.arms.forEach((r,a)=>{
   const cv=el('road'+a),c=cv.getContext('2d'),W=cv.clientWidth,H=cv.clientHeight,d=window.devicePixelRatio||1;
   cv.width=Math.round(W*d);cv.height=Math.round(H*d);c.scale(d,d);
   const s=Math.min(H/11,W/26),X=x=>W*.38+s*x,Y=y=>H/2-y*s;
   const label=el('label'+a);
   label.style.color=colors[a];
   label.textContent=methods[a]+' · '+causes[r.ctrl[frame]]+' · '+r.series[0][frame].toFixed(3)+' m';
   c.fillStyle='#e8eef2';c.fillRect(0,Y(5.25),W,10.5*s);
   for(const v of [-5.25,-1.75,1.75,5.25]){
     c.strokeStyle='#93a7b4';c.setLineDash(Math.abs(v)<2?[8,6]:[]);c.beginPath();c.moveTo(0,Y(v));c.lineTo(W,Y(v));c.stroke();
   }
   c.setLineDash([]);
   function box(x,y,yaw,l,w,col,txt){
     c.save();c.translate(X(x),Y(y));c.rotate(-yaw);
     c.fillStyle=col;c.fillRect(-l*s/2,-w*s/2,l*s,w*s);
     c.fillStyle='#ffffff';c.fillRect((l/2-.55)*s,-w*s*.33,.18*s,w*s*.66);
     c.font='bold 11px sans-serif';c.textAlign='center';c.textBaseline='middle';c.fillText(txt,0,0);c.restore();
   }
   box(0,r.series[2][frame],r.yaw[frame],4.69,1.85,colors[a],'自');
   r.actors.forEach(([j,l,w,x,y,yaw])=>box(x[frame],y[frame],yaw[frame],l,w,j===r.slots[frame]?(r.series[0][frame]===0?'#ba261d':'#525066'):'#798995','A'+j));
 });
}
"""
def render(test=False):
    db={}
    for scene in SC:
        if test and scene not in SC[:2]:continue
        db[scene]=[render_set([q for q in INDEX if q['scene']==scene and q['i']==i]) for i in range(1,7)]
    html=HTML
    start=html.index('const notes=')
    end=html.index('let run,',start)
    html=html[:start]+"""const notes={'BR-02':'净距对象可切换为原前车或左侧邻车，观察急刹和超越的间距。','CI-7':'取 4.5 至 7 秒区间核对切入、向右避让和前车制动。','S1-dense':'场景交通固定，规划种子不同。','S5-mixed':'对比同一时刻各方案的实际周车位置和车体净距。'};
"""+html[end:]
    html=html.replace('P2 三章轨迹对比','六维 MGS 三章轨迹对比').replace('P2　/　CarSim　/　90 次仿真','六维 MGS · 横向运动触发修正　/　第三章统一求解　/　CarSim · 180 次仿真')
    html=html.replace('三章轨迹对比</h1>','三章对照　·　六组种子</h1>').replace("Object.keys(scenarios)","Object.keys(db)")
    html=html.replace("(i+1)+'　'+r.seed","(i<3?'原组 ':'新组 ')+r.id+'　/　'+r.seed").replace("seed.selectedIndex=scene.value==='LC-01'?1:0;","seed.selectedIndex=0;")
    html=html.replace('</style>',STYLE+'</style>').replace('function choose(){',JS+'function choose(){')
    html=html.replace('<div class="grid" id="plots">','<div id="roads" class="roads"></div><div class="grid" id="plots">')
    html=html.replace('slider.max=run.n-1;', 'initRoads(); slider.max=run.n-1;').replace("pending=0;el('now')","pending=0;drawRoads();el('now')")
    html=html.replace('四图共用时间轴','车位图以各自自车为纵向基准，横向为道路位置，右方为行驶前方，车体按真实尺寸等比例绘制。屏幕外车辆不显示。车位图下方按钮跳至各控制来源首次触发。<br>四图共用时间轴')
    assert 'initRoads();' in html and 'drawRoads();' in html and '90 次仿真' not in html and '新组' in html
    output=(ROOT/'viewer_test.html' if test else D/'三章逐帧轨迹对照.html')
    output.write_text(html.replace('__DATA__',json.dumps(db,separators=(',',':'),allow_nan=False)),encoding='utf-8')
    print(output.name,len(db)*18,output.stat().st_size)
if __name__=='__main__':render('--test' in sys.argv)
