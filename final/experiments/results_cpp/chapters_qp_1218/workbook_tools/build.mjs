import fs from "node:fs/promises";
import {join} from "node:path";
import {fileURLToPath} from "node:url";
import {strict as A} from "node:assert";
import {createHash} from "node:crypto";
import {execFileSync} from "node:child_process";
const work=fileURLToPath(new URL(".",import.meta.url)),root=join(work,".."),archive=join(root,"..","mgs_lateral_6seed");
const template=process.argv.includes("--template"),base=template?archive:root;
const deps="C:/Users/Lenovo/.cache/codex-runtimes/codex-primary-runtime/dependencies",skill="C:/Users/Lenovo/.codex/plugins/cache/openai-primary-runtime/spreadsheets/26.1130.10127/skills/spreadsheets/container_tools";
const modules=join(work,"node_modules");
if(!await fs.stat(modules).catch(()=>false))await fs.symlink(join(deps,"node","node_modules"),modules,"junction");
const {Workbook,SpreadsheetFile}=await import('@oai/artifact-tool');
const read=p=>fs.readFile(p),sha=b=>createHash("sha256").update(b).digest("hex"),json=async p=>JSON.parse((await read(p)).toString("utf8").replace(/^\uFEFF/,""));
const partial=template||process.argv.includes("--preview"), records=[],scenes=[];
const meta=await json(join(base,"index.json")), manifest=await json(join(base,"manifest.json")),expected=await json(join(base,"cases.json"));
const labels=["第三章","第四章","第五章联合"],arms=["ch3only","ch4only","joint_k2"],rids=[1,2,3,70689,54101,23332];
const lookup={new:"上批补跑",patch:"本次补跑",regression:"候选回归",fair:"公平性复验",direct:"直接复用",equivalent:"逐包等效复用"};
const sourceCode=sha(await read(join(base,"collect.py")));
A.deepEqual(manifest.ids,rids);
A.deepEqual(manifest.arms,arms);
for(const key of ["index","cases"]) A.equal(sha(await read(join(base,key+".json"))),manifest[key]);
const oldKeys=["success","collision_obb","fault","min_gap_m","qp_total","inner_nonzero","accepted_inner","qp_retries","final_failed"];
const priorCode=sha(await read(join(archive,"collect.py")));
const oldRecords=new Map((await json(join(archive,"index.json"))).map(q=>[q.case,q]));
A.equal(oldRecords.size,180);A.equal(meta.length,180);
if(!template){
 for(const [s,count] of Object.entries(manifest.counts)) A.equal(meta.filter(r=>r.source===s).length,count);
 A.equal(sha(await read(join(archive,"cases.json"))),manifest.cases);
}
const historical=async q=>{
 const props=Object.fromEntries(oldKeys.map(k=>["old_"+k,null]));
 if(q.arm!=="ch3only")return props;
 const prior=oldRecords.get(q.case), audit=await json(join(archive,"audit",q.case+".json")),old=audit.metrics;
 A.equal(prior.case,q.case);
 A.equal(prior.path,old.path);A.equal(audit.collector,priorCode);
 A.equal(audit.stamp,sha(await read(join(prior.path,"verified.json"))));
 for(const k of ["seed","scene","run_id","i","case","arm"])A.equal(q[k],old[k]);
 A.equal(old.metrics_valid,1);A.equal(old.qp_total,old.solver_attempts+old.qp_retries);
 for(const key of oldKeys){ A.ok(Number.isFinite(old[key]),key); props["old_"+key]=old[key]; }
 return props;
};

const csvLines=[];
for(const scene of manifest.scenes){
 const sub=meta.filter(r=>r.scene===scene);
 A.equal(sub.length,18);
 const cache=r=>join(base,"audit",r.case+".json");
 if(partial&&!(await Promise.all(sub.map(r=>fs.stat(cache(r)).catch(()=>null)))).every(Boolean))continue;
 scenes.push(scene);
 for(const r of sub){
  const c=await json(cache(r)), m=c.metrics, d=r.path;
  A.equal(c.collector,sourceCode);A.equal(c.stamp,sha(await read(join(d,"verified.json"))));
  const v=await json(join(d,"verified.json"));
  for(const k of ["scenario.json","metrics_ch5kernel_carsim.csv"]) A.equal(sha(await read(join(d,k))),v.files[k]);
  const cfg=await json(join(d,"scenario.json"));A.deepEqual(cfg,expected[r.case]);
  for(const k of ["arm","i","seed","run_id","scene","source","case"])A.equal(r[k],m[k]);
  A.equal(m.run_id,rids[m.i-1]); A.equal(m.seed,v.seed);A.equal(m.method,m.arm);A.equal(m.case,v.case);A.equal(m.success,v.success);
  A.equal(m.metrics_valid,1);A.equal(m.error,0); A.ok(m.min_gap_m>=0&&Math.abs(m.min_gap_m-m.obb_gap_m)<.0003&&m.p12_error<1e-7);
  const csv=(await fs.readFile(join(d,"metrics_ch5kernel_carsim.csv"),"utf8")).trim().split(/\r?\n/);
  A.equal(csv.length,2); if(!csvLines.length)csvLines.push(csv[0]); A.equal(csv[0],csvLines[0]);csvLines.push(csv[1]);
  A.ok(lookup[m.source]);A.equal(v.checkpoint,manifest.model);A.equal(m.qp_total,m.solver_attempts+m.qp_retries);
  if(!template){A.equal(v.intervention,m.source==="equivalent"?"history_3s":"lateral_only"); if(r.reuse)A.equal(r.archive_sha256,c.stamp);}
  records.push({...m,...await historical(r),chapterName:labels[arms.indexOf(m.arm)],batch:m.i<=3?"原3组":"新3组",category:manifest.scenes.slice(2,8).includes(scene)?"常规":"重点",
   origin:lookup[m.source],policy:v.intervention,planner:cfg.planner_mode,mask:cfg.controller_mask});
 }
}
A.ok(scenes.length>=2);
if(!partial)A.equal(records.length,180);
const recs=await Workbook.fromCSV(csvLines.join("\n"),{sheetName:"CSV"});
const [fields,...values]=recs.worksheets.getItemAt(0).getUsedRange().values;
A.equal(values.length,records.length);
const textFields=new Set(["name","chapter","scenario","method","plant","error_message"]);
for(const [j,arr] of values.entries()){
 const m=records[j];
 for(const [k,name] of fields.entries()){
  const v=arr[k]; if(v===null||v===""||v==="NaN"||v==="inf"||v==="-inf"){A.ok(m[name]==null||m[name]==="");continue;}
  if(textFields.has(name))A.equal(String(v),m[name]);else A.equal(+v,m[name],m.case+" "+name);
 }
}
console.log("Checked",scenes,records.length);
const wb=Workbook.create();
const [ov,ag,pair,raw,history]=["三章对比","方法汇总","逐种配对","逐次结果","第三章复核"].map(n=>wb.worksheets.add(n));
const color="#233B50",blue="#336B87",line="#B7CED9",pale="#E4EFF4",faint="#F1F7FA",ink="#192E3E",font="Helvetica Neue";
const C=n=>n>26?C(Math.floor((n-1)/26))+String.fromCharCode(65+(n-1)%26):String.fromCharCode(64+n);
const R=(s,a)=>s.getRange(a),put=(s,a,v)=>R(s,a).values=[[v]],num=(s,a,n)=>R(s,a).setNumberFormat(n),align=(s,a,h)=>R(s,a).format.horizontalAlignment=h;
const style=(s,a,extra={})=>R(s,a).format.font={name:font,size:10,color:ink,...extra};
const tint=(s,a,cond="lessThan",v=0)=>R(s,a).conditionalFormats.add("cellIs",{operator:cond,formula:v,format:{fill:"#FCE7E0",font:{bold:true,color:"#A33F24"}}});
const pct="+0.00%;-0.00%;0.00%",gap="0.00000",delta="+0.000;-0.000;0.000",dgap="+0.00000;-0.00000;0.00000",di="+0;-0;0";
const names=[],checks=[],links=[];
const measure=s=>[...s].reduce((t,c)=>t+(c.charCodeAt(0)>255?2:1),0);
function sheet(s,title,widths,last,freeze=0){
 const end=C(widths.length+1),addr="A2:"+end+last; names.push([s.name,end]);
 s.showGridLines=false; style(s,addr);R(s,addr).format.verticalAlignment="center";R(s,addr).format.rowHeight=14;
 R(s,"A2").format.columnWidth=2.83203125;
 widths.forEach((v,i)=>R(s,C(i+2)+"2").format.columnWidth=v);
 put(s,"B2",title);put(s,"B3",s.name);style(s,"B2",{color,bold:true,size:14});style(s,"B3",{color:blue,bold:true});align(s,"B2:B3","left");
 R(s,"B2").format.rowHeight=22;R(s,"B2:"+end+"2").format.borders={bottom:{style:"thin",color:line}};R(s,"B4").format.rowHeight=7;
 if(freeze){s.freezePanes.freezeRows(8);s.freezePanes.freezeColumns(freeze);}
 return end;
}
function section(s,r,end,text){
 put(s,"A"+r,"x");style(s,"A"+r,{color:"#B8C8D2"});put(s,"B"+r,text);
 const a="B"+r+":"+end+r;R(s,a).format.fill=pale;style(s,a,{color,bold:true});align(s,a,"left");R(s,a).format.borders={preset:"outside",style:"thin",color:line};R(s,"B"+(r+1)).format.rowHeight=6;
}
function note(s,r,t){put(s,"B"+r,t);style(s,"B"+r,{color:"#486577",italic:true});align(s,"B"+r,"left");}
function head(s,r,labels){
 const a="B"+r+":"+C(labels.length+1)+r;
 R(s,a).values=[labels];R(s,a).format.fill="#F2F2F2";style(s,a,{color,bold:true});align(s,a,"center");R(s,a).format.borders={bottom:{style:"thin",color:line}};
 if(labels.some(t=>t.includes("\n"))){R(s,a).format.wrapText=true;R(s,a).format.rowHeight=31;}
 checks.push(s.name+"!"+a);
}
function bands(s,first,last,end,n=1){
 for(let r=first+n;r<=last;r+=2*n)R(s,"B"+r+":"+end+Math.min(last,r+n-1)).format.fill=faint;
 style(s,"B"+first+":B"+last,{color,bold:true});
}
function native(s,end,last,code){
 const table=s.tables.add("B8:"+end+last,true,code);table.style="TableStyleLight1";table.showFilterButton=true;
}
const columns=[
 ["场景","scene"],["实际种子","seed"],["方法","chapterName"],["run_id","run_id"],["批次","batch"],["来源","origin"],
 ["成功","success"],["车体碰撞","collision_obb"],["故障停车","fault"],["越界","offroad"],["最小净距 m","min_gap_m"],["最低 TTC s","min_ttc_s"],["TET s","tet_s"],["均速 km/h","v_mean_kmh"],["加加速度 RMS m/s³","jerk_rms"],["峰值转角 °","delta_max_deg"],["峰值横向加速度 m/s²","ay_max"],["峰值纵向加速度 m/s²","ax_max"],
 ["纵向行程 m","dx_m"],["换道数","lane_changes"],["最大横移 m","max_abs_y"],["最近时刻 s","closest_s"],["目标槽","closest_slot"],["首次碰撞 s","first_collision_s"],["首次故障停车 s","first_fault_s"],["最小路缘余量 m","min_edge"],["周车相交","bg_hit"],["提前终止","stopped_early"],["最小 THW s","min_thw_s"],["末速 km/h","v_end_kmh"],["峰速 km/h","peak_kmh"],["抵达 250 m 用时 s","t_goal_s"],["车道序列","lane_route"],["越线时刻 s","lane_times_s"],["规划切换数","plan_switches"],["切入触发 s","cutin_t"],
 ["前车制动段数","lead_brake_episodes"],["前车制动帧","lead_brake_frames"],["规划制动段数","plan_brake_episodes"],["规划制动帧","plan_brake_frames"],["限速帧","lead_speed_cap_frames"],["故障停车帧","fault_stop_frames"],["停车保持帧","holding_frames"],["制动释放帧","brake_release_frames"],["重规划帧","replanned"],["重规划状态 6 帧","plan6"],["控制帧","frames"],["求解帧","solver_attempts"],["跳过求解帧","skipped_solver_frames"],["最终非零帧","final_failed"],["最终非零率","infeasible_ratio"],
 ["原生 QP 次数","qp_total"],["QP 内层非零","inner_nonzero"],["QP 外层非零","outer_nonzero"],["QP 重试","qp_retries"],["接受但内层非零帧","accepted_inner"],["轮胎外推警告","tire"],["屏障有效帧","barrier_frames"],["屏障残差低于负 1e-6 帧","barrier_negative"],
 ["最小 h","h_min"],["负 h 时长 s","h_neg_s"],["最小 CBF 残差","cbf_res_min"],["松弛最大值","slack_max"],["峰值归一风险","rnorm_max"],["累计风险","risk_exposure"],["规划风险积分","plan_risk_exposure"],["规划平均风险","plan_risk_mean"],
 ["端到端均值 ms","e2e_mean"],["端到端 P95 ms","e2e_p95"],["端到端峰值 ms","e2e_max"],["端到端超 25 ms 帧","over25"],["端到端超 50 ms 帧","over50"],["控制均值 ms","ctrl_ms_mean"],["控制 P95 ms","ctrl_ms_p95"],["控制峰值 ms","ctrl_ms_max"],["控制超 25 ms 帧","ctrl_over_25ms_frames"],["MPC 均值 ms","mpc_ms_mean"],["MPC P95 ms","mpc_ms_p95"],["MPC 峰值 ms","mpc_ms_max"],["规划均值 ms","plan_ms_mean"],["规划峰值 ms","plan_ms_max"],["内部预测均值 ms","pred_ms_mean"],["SQP 平均迭代","sqp_mean"],["网络轨迹数","net"],["纵向修正数","lat"],["冷启动包数","hist_cv"],["无效回退包数","invalid_cv"],["回读最大误差 m","p12_error"],["OBB 复算误差 mm","obb_error_mm"],["实际时长 s","duration_s"],["墙钟用时 s","wall_s"],["场景类别","category"],["方法代码","arm"],["规划模式","planner"],["控制掩码","mask"],["归档策略","policy"],["用例名","case"],["来源代码","source"],["QP 状态组合","calls_by_status"],["旧三章成功","old_success"],["旧三章碰撞","old_collision_obb"],["旧三章故障停车","old_fault"],["旧三章净距 m","old_min_gap_m"],["旧三章 QP 次数","old_qp_total"],["旧三章内层非零","old_inner_nonzero"],["旧三章接受异常帧","old_accepted_inner"],["旧三章重试次数","old_qp_retries"],["旧三章最终非零帧","old_final_failed"]
];
const keys=columns.map(x=>x[1]),rLast=8+records.length,rawCol=k=>{A.ok(keys.includes(k),k);return C(keys.indexOf(k)+2);};
const rawEnd=sheet(raw,"CarSim 逐次结果与数据来源",columns.map(([h,k])=>Math.max(12,measure(h)+6,...records.map(r=>typeof r[k]==="string"?measure(r[k])+3:0))),rLast,4);
note(raw,5,"数据取自每个用例的 metrics_ch5kernel_carsim.csv、scenario.json、verified.json 及轨迹复算记录。按用例名对应 index.json。");
section(raw,6,rawEnd,"1 表示是，0 表示否。事件时间为空表示未发生，THW 或屏障字段留空表示不适用。原始策略 history_3s 的等效性按包核验。");
const rawHeads=columns.map(x=>x[0]);head(raw,8,rawHeads);
R(raw,"B9:"+rawEnd+rLast).values=records.map(x=>keys.map(k=>{A.ok(k in x,k);return x[k]??null;}));
native(raw,rawEnd,rLast,"RunData");
bands(raw,9,rLast,rawEnd,3);
for(const k of keys){
 const a=rawCol(k)+9+":"+rawCol(k)+rLast;
 if(records.some(q=>typeof q[k]==="string"))align(raw,a,"left");
 else{
  align(raw,a,"right");
  num(raw,a,["slack_max","p12_error"].includes(k)?"0.00E+00":k==="infeasible_ratio"?"0.000%":records.every(q=>q[k]==null||Number.isInteger(q[k]))?"0":"0.000000");
 }
}
tint(raw,"H9:H"+rLast,"equal");tint(raw,"I9:K"+rLast,"greaterThan");
const source=k=>"'"+raw.name+"'!$"+rawCol(k)+"$9:$"+rawCol(k)+"$"+rLast;
const categories=["全部","常规","重点","原3组","新3组",...scenes];
const agColumns=[
 ["样本数","n","count"],["成功数","success","sum"],["成功率","rate","rate"],["碰撞数","collision_obb","sum"],["故障停车数","fault","sum"],["越界数","offroad","sum"],["净距 m","min_gap_m"],["最低 TTC s","min_ttc_s"],["TET s","tet_s"],["均速 km/h","v_mean_kmh"],["加加速度 RMS m/s³","jerk_rms"],["峰值转角 °","delta_max_deg"],["峰值横向加速度 m/s²","ay_max"],["峰值纵向加速度 m/s²","ax_max"],["换道数","lane_changes"],["最大横移 m","max_abs_y"],["行程 m","dx_m"],["末速 km/h","v_end_kmh"],["峰速 km/h","peak_kmh"],["路缘余量 m","min_edge"],["规划切换数","plan_switches"],
 ["周车相交次数","bg_hit","sum"],["提前终止次数","stopped_early","sum"],["前车制动段数","lead_brake_episodes"],["规划制动段数","plan_brake_episodes"],["前车制动总帧","lead_brake_frames","sum"],["规划制动总帧","plan_brake_frames","sum"],["限速总帧","lead_speed_cap_frames","sum"],["停车保持总帧","holding_frames","sum"],["故障停车总帧","fault_stop_frames","sum"],["规划码 6 刷新总帧","plan6","sum"],
 ["最小 h","h_min"],["负 h 时长 s","h_neg_s"],["最小 CBF 残差","cbf_res_min"],["最大松弛量","slack_max"],["峰值归一风险","rnorm_max"],["累计风险","risk_exposure"],["规划风险积分","plan_risk_exposure"],["规划平均风险","plan_risk_mean"],
 ["求解总帧","solver_attempts","sum"],["跳过求解总帧","skipped_solver_frames","sum"],["最终非零总帧","final_failed","sum"],["最终非零率","infeasible_ratio"],["原生 QP 总次数","qp_total","sum"],["内层非零总次","inner_nonzero","sum"],["外层非零总次","outer_nonzero","sum"],["QP 重试总次","qp_retries","sum"],["轮胎外推试验数","tire","sum"],
 ["端到端均值 ms","e2e_mean"],["各次端到端 P95 均值 ms","e2e_p95"],["端到端超 25 ms 总帧","over25","sum"],["端到端超 50 ms 总帧","over50","sum"],["控制均时 ms","ctrl_ms_mean"],["MPC 均时 ms","mpc_ms_mean"],["规划均时 ms","plan_ms_mean"],["内部预测均时 ms","pred_ms_mean"],["SQP 平均迭代","sqp_mean"],["网络轨迹总数","net","sum"],["纵向修正总数","lat","sum"],["冷启动包总数","hist_cv","sum"],["无效回退总数","invalid_cv","sum"],["总帧数","frames","sum"],["接受异常总帧","accepted_inner","sum"]
];
const agHeads=["范围","方法",...agColumns.map(a=>a[0])],agLast=8+categories.length*3;
const agEnd=sheet(ag,"三章安全、通行与控制指标",agHeads.map(h=>Math.max(14,measure(h)+4)),agLast,3);
note(ag,5,"每场景、每种方法六次。指标含失败，按每次试验等权平均。成功率按试验数计算，事件次数与总帧列按组累加。计时列列出每次统计量的均值。");
section(ag,6,agEnd,"第三章 ch3only 采用 MCTS 和跟踪 MPC。第四章 ch4only 采用车道参考和屏障 MPC。第五章联合 joint_k2 采用 MCTS 和屏障 MPC。");
head(ag,8,agHeads);
const agCol=k=>{const i=agColumns.findIndex(x=>x[1]===k);A.ok(i>=0,k);return C(i+4)};
const agData=categories.flatMap(g=>labels.map(a=>[g,a]));
R(ag,"B9:C"+agLast).values=agData;
const criteria=g=>g==="全部"?null:["常规","重点"].includes(g)?"category":g.endsWith("3组")?"batch":"scene";
const agForm=agData.map(([g],i)=>{
 const row=9+i,key=criteria(g), cond=source("chapterName")+",$C"+row+(key?","+source(key)+",$B"+row:"");
 return agColumns.map(([h,k,type])=>type==="count"?"=COUNTIFS("+cond+")":type==="rate"?'=IFERROR(E'+row+'/D'+row+',"n.a.")':"="+(type==="sum"?"SUMIFS":"AVERAGEIFS")+"("+source(k)+","+cond+")");
});
R(ag,"D9:"+agEnd+agLast).formulas=agForm;
bands(ag,9,agLast,agEnd,3);align(ag,"D9:"+agEnd+agLast,"right");
for(const [,k,op] of agColumns){
 const col=agCol(k);num(ag,col+"9:"+col+agLast,op==="count"||op==="sum"?"0":k==="rate"?"0.0%":k==="infeasible_ratio"?"0.0000%":k==="slack_max"?"0.00E+00":k==="min_gap_m"?gap:"0.000");
}
tint(ag,"G9:I"+agLast,"greaterThan");tint(ag,"F9:F"+agLast,"lessThan",1);
const matched=[];
for(const s of scenes)for(const id of rids){
 const group=arms.map(a=>records.find(r=>r.scene===s&&r.run_id===id&&r.arm===a));
 A.ok(group.every(Boolean));A.equal(new Set(group.map(x=>x.seed)).size,1);
 for(const [l,h] of [[0,2],[1,2],[0,1]])matched.push([group[l],group[h]]);
}
A.equal(matched.length,records.length);A.equal(new Set(records.map(r=>r.case)).size,records.length);
const pLast=8+matched.length;
const deltas=[
 ["最低 TTC 差 s","min_ttc_s"],["TET 差 s","tet_s"],["均速差 km/h","v_mean_kmh"],["加加速度 RMS 差 m/s³","jerk_rms"],["峰值转角差 °","delta_max_deg"],["峰值横向加速度差 m/s²","ay_max"],["峰值纵向加速度差 m/s²","ax_max"],["行程差 m","dx_m"],["换道差","lane_changes"],["最大横移差 m","max_abs_y"],["路缘余量差 m","min_edge"],["前车制动帧差","lead_brake_frames"],["规划制动帧差","plan_brake_frames"],["故障停车帧差","fault_stop_frames"],["端到端均时差 ms","e2e_mean"],["碰撞差","collision_obb"],["故障停车差","fault"],["QP 内层非零次数差","inner_nonzero"],["最终非零帧差","final_failed"]
];
const pairHeads=["场景","实际种子","基准","对照","run_id","批次","周车同轨","自车同轨","基准成功","对照成功","成功差","基准净距 m","对照净距 m","净距差 m","净距变化",...deltas.map(a=>a[0]),"基准用例","对照用例","基准行序","对照行序"];
const pEnd=sheet(pair,"同场景、同种子的三组配对差值",pairHeads.map((h,i)=>Math.max(13,measure(h)+6,[1,2,3].includes(i)?15:h.endsWith("用例")?40:0)),pLast,5);
note(pair,5,"差值为对照减基准。成功差 +1 表示恢复通过，−1 表示新增失败。净距变化以基准为分母，基准为零时显示 n.a.。");
section(pair,6,pEnd,"周车同轨按含有效标记的逐帧位置、航向和速度比较。自车同轨同时比较运动和控制。1 表示一致。两项都排除计算耗时。");
head(pair,8,pairHeads);
const L=C(pairHeads.length-2),H=C(pairHeads.length-1),ia=C(pairHeads.length),ib=pEnd;
R(pair,"B9:I"+pLast).values=matched.map(([a,b])=>[a.scene,a.seed,a.chapterName,b.chapterName,a.run_id,a.batch,+(a.actor_history_sha256===b.actor_history_sha256),+(a.motion_sha256===b.motion_sha256)]);
R(pair,L+"9:"+H+pLast).values=matched.map(([a,b])=>[a.case,b.case]);
R(pair,ia+"9:"+ib+pLast).formulas=matched.map((_,i)=>[L,H].map(c=>"=MATCH($"+c+(i+9)+","+source("case")+",0)"));
const pData=matched.map((_,i)=>{
 const n=i+9,x=(k,j)=>"INDEX("+source(k)+",$"+j+n+")";
 return ["="+x("success",ia),"="+x("success",ib),"=K"+n+"-J"+n,"="+x("min_gap_m",ia),"="+x("min_gap_m",ib),"=N"+n+"-M"+n,'=IFERROR(O'+n+'/M'+n+',"n.a.")',...deltas.map(([,k])=>"="+x(k,ib)+"-"+x(k,ia))];
});
const lastDiff=C(pairHeads.length-3);
R(pair,"J9:"+lastDiff+pLast).formulas=pData;
native(pair,pEnd,pLast,"PairedRuns");bands(pair,9,pLast,pEnd,3);
align(pair,"H9:"+lastDiff+pLast,"right");
for(const [start,end,fmt] of [["C","C","0"],["F","F","0"],["H","K","0"],["L","L",di],["M","N",gap],["O","O",dgap],["P","P",pct],["Q",lastDiff,delta],[ia,ib,"0"]])num(pair,start+"9:"+end+pLast,fmt);
tint(pair,"L9:L"+pLast);tint(pair,"O9:O"+pLast);tint(pair,"J9:K"+pLast,"equal",0);
const n=c=>categories.indexOf(c)*3+9;
const shown=["全部","常规","重点",...scenes],last=8+shown.length,start=last+6,end=start+shown.length-1;
const sumEnd=sheet(ov,"CarSim 三章对比与跟踪 MPC 修正结果",[16,13,12,12,12,14,14,14,15,15,12,12,12],end+4,0);
note(ov,5,"每个场景六个种子，三章均采用六维 MGS 横向触发修正。第三章采用修正后的跟踪 MPC。全部失败均计入汇总。");
section(ov,6,sumEnd,"各方法的成功次数与安全指标。净距和 TTC 均为逐次最小值的平均值。净距差为联合减去单章。");
head(ov,8,["范围","每种方法\n试验数","第三章\n成功次数","第四章\n成功次数","联合\n成功次数","第三章\n净距 (m)","第四章\n净距 (m)","联合\n净距 (m)","联合减三章\n净距差 (m)","联合减四章\n净距差 (m)","第三章\nTTC (s)","第四章\nTTC (s)","联合\nTTC (s)"]);
const agg=(k,r)=>"'"+ag.name+"'!"+agCol(k)+r;
const first=shown.map((g,i)=>{
 const row=i+9,id=n(g),triple=k=>[id,id+1,id+2].map(t=>"="+agg(k,t));
 return ["='"+ag.name+"'!B"+id,"="+agg("n",id),...triple("success"),...triple("min_gap_m"),"=I"+row+"-G"+row,"=I"+row+"-H"+row,...triple("min_ttc_s")];
});
R(ov,"B9:N"+last).formulas=first;bands(ov,9,last,sumEnd);align(ov,"C9:N"+last,"right");
links.push("B9:I"+last,"L9:N"+last); 
num(ov,"C9:F"+last,"0");num(ov,"G9:I"+last,gap);num(ov,"J9:K"+last,dgap);num(ov,"L9:N"+last,"0.000");
tint(ov,"J9:K"+last);
R(ov,"D9:F"+last).conditionalFormats.addCustom("D9<$C9",{fill:"#FCE7E0",font:{bold:true,color:"#A33F24"}});
note(ov,last+1,"有向车身矩形接触时净距记 0。TTC 上限为 10 s，TET 统计 TTC 低于 2 s 的累计时长。基准为零时不计算相对变化。");
section(ov,start-3,sumEnd,"联合相对第三章和第四章的变化。净距变化按两组均值之比减 1 计算。成功差按次数，其他差值按均值。");
head(ov,start-1,["范围","对第三章\n成功差","对第四章\n成功差","对第三章\n净距变化","对第四章\n净距变化","对第三章\nTTC 差 (s)","对第四章\nTTC 差 (s)","对第三章\nTET 差 (s)","对第四章\nTET 差 (s)","对第三章\n均速差 (km/h)","对第四章\n均速差 (km/h)","对第三章\n加加速度差","对第四章\n加加速度差"]);
const second=shown.map((g,i)=>{
 const row=i+9,id=n(g),twice=(a,b)=>[a,b].map(k=>"="+k),diff=k=>twice(...[0,1].map(x=>agg(k,id+2)+"-"+agg(k,id+x)));
 return ["=B"+row,...twice("F"+row+"-D"+row,"F"+row+"-E"+row),...["G","H"].map(k=>'=IFERROR(I'+row+'/'+k+row+'-1,"n.a.")'),...twice("N"+row+"-L"+row,"N"+row+"-M"+row),...diff("tet_s"),...diff("v_mean_kmh"),...diff("jerk_rms")];
});
R(ov,"B"+start+":N"+end).formulas=second;links.push("B"+start+":B"+end);
bands(ov,start,end,sumEnd);align(ov,"C"+start+":N"+end,"right");num(ov,"C"+start+":D"+end,di);num(ov,"E"+start+":F"+end,pct);num(ov,"G"+start+":N"+end,delta);tint(ov,"C"+start+":D"+end);
note(ov,end+1,"加加速度差指纵向加加速度均方根之差，单位 m/s³。TET 与加加速度均方根下降通常更有利。");
note(ov,end+2,"同一种子约束初始场景和切入延迟。距离触发型周车可随自车轨迹改变切入时刻，请对照逐种配对表中的周车同轨标记。");
note(ov,end+3,"基准净距接近零时，百分比容易放大差异。请同时查看成功次数和净距绝对差。第三章修正前后的结果见第三章复核表。");
note(ov,end+4,"成功要求无车体碰撞、无越界、无故障停车，且至少有一帧求解，最终状态非零的求解帧占比低于 5%。");
align(raw,"C9:C"+rLast,"center");align(pair,"C9:C"+pLast,"center");align(raw,"E9:E"+rLast,"center");align(pair,"F9:F"+pLast,"center");
const histCols=["n","success","collision_obb","fault","min_gap_m","qp_total","inner_nonzero","inner_rate","accepted_inner","qp_retries","final_failed"];
const hLast=8+2*shown.length,hEnd=sheet(history,"第三章跟踪 MPC 修正前后的安全与 QP 求解结果",[16,12,10,10,10,11,14,13,12,13,14,11,12],hLast+3,3);
note(history,5,"两版逐一配对。新版屏蔽无效约束边界，制动释放时按实测状态初始化，并检查内层求解状态。两版均不启用 CBF。");
section(history,6,hEnd,"内层为 HPIPM。调用次数包含重试。接受异常帧指内层状态非零而控制器最终接受的帧。故障停车与碰撞可能重合。");
head(history,8,["范围","跟踪 MPC","试验数","成功数","碰撞数","故障停车\n次数","最小净距\n均值 (m)","QP 调用\n次数","内层非零\n次数","内层零\n占比","接受异常\n帧数","重试\n次数","最终非零\n帧数"]);
const hRows=shown.flatMap(g=>[[g,"旧版"],[g,"新版"]]);
R(history,"B9:C"+hLast).values=hRows;
const hForms=hRows.map(([g,ver],i)=>{
 const j=i+9,idx=n(g),key=criteria(g),cond=source("chapterName")+",'"+ag.name+"'!$C$9"+(key?","+source(key)+",$B"+j:"");
 return histCols.map(k=>{
  if(k==="inner_rate")return '=IFERROR((I'+j+'-J'+j+')/I'+j+',"n.a.")';
  if(ver==="新版")return "="+agg(k,idx);
  if(k==="n")return "=COUNTIFS("+cond+","+source("old_qp_total")+",\">0\")";
  return "=SUMIFS("+source("old_"+k)+","+cond+")"+(k==="min_gap_m"?"/D"+j:"");
 });
});
R(history,"D9:N"+hLast).formulas=hForms;
bands(history,9,hLast,hEnd,2);align(history,"D9:N"+hLast,"right");
num(history,"D9:N"+hLast,"#,##0");num(history,"H9:H"+hLast,gap);num(history,"K9:K"+hLast,"0.000%");
tint(history,"F9:G"+hLast,"greaterThan");tint(history,"L9:L"+hLast,"greaterThan");tint(history,"N9:N"+hLast,"greaterThan");
style(history,"B9:N10",{bold:true,color});
note(history,hLast+1,"旧版数据来自上一批相同种子的六维 MGS 横向触发修正试验，逐次值列在逐次结果表最右侧。");
note(history,hLast+2,"内层零占比按所有 QP 调用统计。控制器最终非零按控制帧统计。重试成功仍计入重试次数。");
note(history,hLast+3,"不同来源的用例在不同批次运行。计算耗时受负载及日志配置影响，不能据此单独归因于修正。");
for(const row of [9,start])style(ov,"B"+row+":N"+row,{bold:true,color});
wb.recalculate();
const check=await wb.inspect({kind:"table",range:ov.name+"!B8:N13",include:"values,formulas",tableMaxRows:6,tableMaxCols:13,maxChars:1250});console.log(check.ndjson);
const errors=await wb.inspect({kind:"match",searchTerm:"#REF!|#DIV/0!|#VALUE!|#NAME\\?|#N/A|#NUM!|#NULL!|#SPILL!|#CALC!",options:{useRegex:true,maxResults:30},maxChars:600});console.log(errors.ndjson);
const preview=async(s,name,range)=>{
 const result=await wb.render({sheetName:s.name,range,format:"png",scale:1});
 await fs.writeFile(join(work,name+".png"),new Uint8Array(await result.arrayBuffer()));
};
for(const [s,k,addr] of [[ov,"summary","A1:N"+(end+4)],[ag,"groups","A1:N16"],[pair,"pairs","A1:Q15"],[raw,"raw","A1:P15"],[history,"history","A1:N"+(hLast+3)]]) await preview(s,k,addr);
const saved=[];
for(const [s,e,row] of [[ov,sumEnd,end],[ag,agEnd,agLast],[pair,pEnd,pLast],[raw,rawEnd,rLast],[history,hEnd,hLast]]){
 const values=R(s,"B8:"+e+row).values, packed={};
 values.forEach((a,i)=>a.forEach((x,j)=>{if(x!==null&&x!==undefined)packed[C(j+2)+(8+i)]=x;}));
 saved.push(packed);
}
function eq(x,y,msg){
 if(typeof y==="number")A.ok(typeof x==="number"&&Math.abs(x-y)<1e-8,JSON.stringify([msg,x,y]));
 else A.equal(x,y,msg);
}
function testSheet(){
 const val=(s,a)=>R(s,a).values[0][0];
 const ga=R(ag,"B9:"+agEnd+agLast).values;
 for(const [i,[g,a]] of agData.entries()){
  const group=records.filter(r=>r.chapterName===a&&(!criteria(g)||r[criteria(g)]===g));
  A.ok(group.length>0);
  for(const [j,[,k,type]] of agColumns.entries()){
   const n=group.length;
   const values=group.map(r=>r[k==="rate"?"success":k]);const result=type==="count"?n:values.reduce((tot,t)=>tot+t,0)/(type==="sum"?1:n);
   eq(ga[i][j+2],result,g+" "+a+" "+k);
  }
 }
 const hv=R(history,"D9:N"+hLast).values;
 for(const [i,[g,version]] of hRows.entries()){
  const group=records.filter(r=>r.arm==="ch3only"&&(!criteria(g)||r[criteria(g)]===g));
  const tot=k=>group.reduce((n,r)=>n+r[(version==="旧版"?"old_":"")+k],0);
  for(const [j,k] of histCols.entries()){
   const expect=k==="n"?group.length:k==="inner_rate"?1-tot("inner_nonzero")/tot("qp_total"):k==="min_gap_m"?tot(k)/group.length:tot(k);
   eq(hv[i][j],expect,version+" "+g+" "+k);
  }
 }
 const paired=R(pair,"J9:"+lastDiff+pLast).values;
 for(const [i,[a,b]] of matched.entries()){
  const x=a.min_gap_m,y=b.min_gap_m;
  const exp=[a.success,b.success,b.success-a.success,x,y,y-x,x?(y-x)/x:"n.a.",...deltas.map(([,k])=>b[k]-a[k])];
  for(const [j,w] of exp.entries())eq(paired[i][j],w,i+" "+j);
 }
 for(const [i,g] of shown.entries()){
  const row=i+9,s=i+start;
  for(let a=0;a<3;a++){
   const values=records.filter(r=>(!criteria(g)||r[criteria(g)]===g)&&r.chapterName===labels[a]);
   const tot=k=>values.reduce((n,r)=>n+r[k],0);
   eq(val(ov,C(4+a)+row),tot("success"),g+" success");
   eq(val(ov,C(7+a)+row),tot("min_gap_m")/values.length,g+" gap");
   if(a<2){
    const diff=val(ov,"I"+row)-val(ov,C(7+a)+row);
    eq(val(ov,C(10+a)+row),diff,"gap delta");const denom=val(ov,C(7+a)+row);
    eq(val(ov,C(5+a)+s),denom?diff/denom:"n.a.","gap growth");
   }
  }
 }
}
testSheet();
if(partial){
 const value=(s,a)=>R(s,a).values[0][0], untouched=value(ov,"I13"), actual=value(ov,"I12");
 const cells=records.map((r,i)=>[r,i+9]).filter(([r])=>r.scene==="CI-7"&&r.arm==="ch3only");
 for(const [v,w] of [[0,"n.a."],[actual,0],[actual*2,-.5]]){
  for(const [,i] of cells)put(raw,"L"+i,v);
  wb.recalculate();eq(value(ov,"E"+(start+3)),w,"zero denominator");eq(value(ov,"I13"),untouched,"independent BR");
 }
 for(const [r,i] of cells)put(raw,"L"+i,r.min_gap_m);
 wb.recalculate();testSheet();
 console.log("Validated original, zero-base, unchanged, decrease and restored inputs.");process.exit(0);
}
const out=join(root,"outputs","qp1218");await fs.mkdir(out,{recursive:true});
const file=join(out,"三章六种子最终对照.xlsx");
await fs.writeFile(join(work,"checks.json"),JSON.stringify(saved),"utf8");
const xlsx=await SpreadsheetFile.exportXlsx(wb);
await xlsx.save(file);
await fs.rename(file+".inspect.ndjson",join(work,"export.inspect.ndjson")).catch(()=>{});
const runtime=join(deps,"python","python.exe"), opts={stdio:"inherit",env:{...process.env,PYTHONUTF8:"1"}};
const winrun="import os,sys,runpy;sys.argv=sys.argv[1:];sys.path.insert(0,os.path.dirname(sys.argv[0]));os.fchmod=getattr(os,'fchmod',lambda fd,mask:None);runpy.run_path(sys.argv[0],run_name='__main__')";
const py=(name,args)=>execFileSync(runtime,["-B","-c",winrun,join(skill,name+".py"),file,...args],opts);
const roles=["--middle","--print-output",ov.name,"--print-input",ag.name,"--print-input",pair.name,"--print-input",raw.name,"--print-output",history.name];
execFileSync(runtime,["-B",join(work,"verify.py"),file,"--panes-only"],opts);
py("set_default_font",roles);
// A second pass places defined names for print areas and repeated rows in sheet order.
py("set_default_font",roles);
execFileSync(runtime,["-B",join(work,"verify.py"),file],opts);
py("check_style",[...roles,...names.flatMap(([s,e])=>["--title",s+"!B2:"+e+"2","--gutter",s+"!A"]),...checks.flatMap(a=>["--neutral-header",a]),"--result-body",ov.name+"!C9:N"+last,"--result-body",ov.name+"!C"+start+":N"+end,"--result-body",pair.name+"!J9:P"+pLast]);
py("check_formulas",[...links.flatMap(a=>["--direct-link",ov.name+"!"+a]),...shown.flatMap((_,i)=>{const r=10+i*2;return ["--direct-link",history.name+"!D"+r+":J"+r,"--direct-link",history.name+"!L"+r+":N"+r];})]);
py("check_worksheet_order",[]);
console.log("Saved",file);
