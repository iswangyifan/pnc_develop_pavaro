import { defaultObject, defaultAction } from "./library.js";
import { Stage, poseAt, actionEnd } from "./preview.js";
import { renderObjectPanel } from "./editor.js";
const state={list:[],active:null,activeName:null,checked:new Set(),t:0,playing:true,speed:1,selObj:null,results:{},running:false,done:0,total:0};
const $=id=>document.getElementById(id);
const stage=new Stage($("cv"));
const esc=s=>String(s).replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/"/g,"&quot;");
const api=(p,o)=>fetch(p,o).then(r=>r.json());
async function loadList(){state.list=await api("/api/scenarios");renderLib();}
function renderLib(){
  const q=($("lib-search").value||"").toLowerCase();
  const items=state.list.filter(s=>!q||s.name.toLowerCase().includes(q));
  $("lib-count").textContent=state.list.length;
  $("lib-list").innerHTML=items.map(s=>`<div class="lib-item ${s.name===state.activeName?"active":""}" data-name="${esc(s.name)}">
    <input type="checkbox" data-check="${esc(s.name)}" ${state.checked.has(s.name)?"checked":""}>
    <div style="flex:1;min-width:0"><div class="lib-name">${esc(s.name)}</div><div class="lib-cat">${esc(s.category||"未分类")}</div></div>
    ${s.status?`<span class="pill ${s.status}">${s.status}</span>`:""}</div>`).join("")||`<div class="empty">暂无场景<br>点「新建场景」</div>`;
}
$("lib-list").onclick=e=>{const c=e.target.dataset.check;if(c!==undefined){e.target.checked?state.checked.add(c):state.checked.delete(c);return;}const it=e.target.closest(".lib-item");if(it)open(it.dataset.name);};
$("lib-search").oninput=renderLib;
async function open(name){const sc=await api("/api/scenario?name="+encodeURIComponent(name));if(!sc)return;state.active=sc;state.activeName=name;state.selObj=null;state.t=0;renderMeta();renderObjects();renderLib();}
function renderMeta(){const s=state.active;if(!s)return;$("meta-panel").innerHTML=`<div class="sec-head" style="margin-top:10px">场景属性</div>
  <label class="fld">名称<input data-m="name" value="${esc(s.name)}"></label>
  <label class="fld">大类<input data-m="category" value="${esc(s.category||"")}"></label>
  <div class="grid2"><label class="fld">自车 m/s<input data-m="egoSpeed" type="number" step="0.5" value="${s.egoSpeed??10}"></label>
  <label class="fld">时长 s<input data-m="duration" type="number" value="${s.duration??15}"></label></div>
  <div class="grid2"><label class="fld">对向车道<input data-m="rl" type="number" value="${s.road?.left??1}"></label>
  <label class="fld">同向车道<input data-m="rr" type="number" value="${s.road?.right??2}"></label></div>
  <div class="grid2"><label class="fld">领航车<select data-m="lead"><option value="0" ${!s.lead?.enable?"selected":""}>无</option><option value="1" ${s.lead?.enable?"selected":""}>有</option></select></label>
  <label class="fld">间距 m<input data-m="gap" type="number" value="${s.lead?.gap??40}"></label></div>`;
  $("meta-panel").onchange=e=>{const k=e.target.dataset.m;if(!k)return;const v=e.target.value,s=state.active;
    if(k==="name")s.name=v;else if(k==="category")s.category=v;else if(k==="egoSpeed"){s.egoSpeed=+v;$("pb-ego").value=v;}else if(k==="duration")s.duration=+v;
    else if(k==="rl"){s.road=s.road||{};s.road.left=+v;}else if(k==="rr"){s.road=s.road||{};s.road.right=+v;}
    else if(k==="lead"){s.lead=s.lead||{};s.lead.enable=v==="1";}else if(k==="gap"){s.lead=s.lead||{};s.lead.gap=+v;}};
}
function renderObjects(){const s=state.active;if(!s)return;renderObjectPanel($("object-panel"),s,objCb,state.selObj);renderLegend();}
function objCb(m){const s=state.active;if(!s)return;
  if(m.type==="addobj"){const id=Math.max(0,...s.objects.map(o=>o.id))+1;s.objects.push(defaultObject(id));state.selObj=s.objects.length-1;}
  else if(m.type==="delobj"){s.objects.splice(m.oi,1);state.selObj=null;}
  else if(m.type==="obj")Object.assign(s.objects[m.oi],m.patch);
  else if(m.type==="addact")s.objects[m.oi].actions.push(defaultAction());
  else if(m.type==="delact")s.objects[m.oi].actions.splice(m.ai,1);
  else if(m.type==="act")Object.assign(s.objects[m.oi].actions[m.ai],m.patch);
  renderObjects();}
function renderLegend(){const s=state.active;
  $("legend").innerHTML=`<span class="lg"><i style="background:#2563eb"></i>自车</span>`+(s?s.objects.map(o=>`<span class="lg"><i style="background:#e6a23c"></i>#${o.id}</span>`).join(""):"");
  const o=s&&state.selObj!=null?s.objects[state.selObj]:null;
  $("target-readout").textContent=o?`目标 #${o.id}  x ${poseAt(o,state.t,s.egoSpeed).x.toFixed(1)} m  y ${poseAt(o,state.t,s.egoSpeed).y.toFixed(1)} m  v ${(o.speed?.absolute_mps??0).toFixed(1)} m/s`:"";}
$("btn-new").onclick=async()=>{const sc={name:"场景_"+(state.list.length+1),category:"默认",road:{left:1,right:2},egoSpeed:10,duration:15,lead:{enable:false,gap:40},objects:[defaultObject(1)]};await api("/api/scenarios",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(sc)});await loadList();open(sc.name);};
$("btn-save").onclick=async()=>{if(!state.active)return;await api("/api/scenarios",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(state.active)});await loadList();};
// tabs
function tab(which){$("tab-edit").classList.toggle("active",which==="edit");$("tab-run").classList.toggle("active",which==="run");$("pane-obj").hidden=which!=="edit";$("pane-run").hidden=which!=="run";}
$("tab-edit").onclick=()=>tab("edit");$("tab-run").onclick=()=>tab("run");
// zoom
const zp=()=>{$("z-pct").textContent=Math.round(stage.scale/6*100)+"%";};
$("z-in").onclick=()=>{stage.scale=Math.min(40,stage.scale*1.25);zp();};
$("z-out").onclick=()=>{stage.scale=Math.max(1.5,stage.scale/1.25);zp();};
$("z-reset").onclick=()=>{stage.scale=6;stage.pan={x:0,y:0};zp();};
$("z-fit").onclick=()=>{stage.scale=6;stage.pan={x:0,y:0};zp();};
// layers
document.querySelector(".pv-layers").onchange=e=>{const k=e.target.dataset.l;if(k)stage.layers[k]=e.target.checked;};
// playback
$("pb-play").onclick=()=>{state.playing=!state.playing;$("pb-play").textContent=state.playing?"❚❚":"▶";};
$("pb-reset").onclick=()=>state.t=0;
$("pb-time").oninput=e=>state.t=+e.target.value;
$("pb-speed").onchange=e=>state.speed=+e.target.value;
$("pb-ego").onchange=e=>{if(state.active)state.active.egoSpeed=+e.target.value;};
// run
async function run(names){if(!names.length)return;for(const n of names){const sc=await api("/api/scenario?name="+encodeURIComponent(n));if(sc){await api("/api/scenarios",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(sc)});}}
  await api("/api/run",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({names})});state.total=names.length;state.done=0;tab("run");poll();}
$("btn-run-current").onclick=()=>run(state.activeName?[state.activeName]:[]);
$("btn-run-all").onclick=()=>run(state.list.map(s=>s.name));
$("btn-stop").onclick=()=>api("/api/stop",{method:"POST"});
$("btn-exec-list").onclick=()=>{const el=$("exec-list");el.hidden=!el.hidden;$("btn-exec-list").textContent=(el.hidden?"▶":"▼")+" 查看执行清单";};
async function poll(){const st=await api("/api/run/status");state.running=st.running;state.results=st.results;
  const done=Object.values(st.results).filter(r=>r.status!=="RUNNING").length;
  $("batch-pill").className="pill "+(st.running?"running":"idle");$("batch-pill").textContent=st.running?`批跑中 ${done}/${state.total||Object.keys(st.results).length}`:(done?`批跑已完成 · ${done}/${Object.keys(st.results).length} 例`:"批跑空闲");
  $("exec-status").textContent=st.running?`批量执行 · 运行中 ${done}/${Object.keys(st.results).length}`:(done?`批量执行 · 已完成 ${done}/${Object.keys(st.results).length} 例`:"批量执行 · 未运行");
  $("run-status").textContent=st.running?`队列: ${st.queue.join(", ")||"…"}`:"完成/空闲";
  $("exec-list").innerHTML=Object.entries(st.results).map(([n,r])=>`<div class="exec-row"><span>${esc(n)}</span><span class="pill ${r.status}">${r.status}</span></div>`).join("");
  $("results").innerHTML=Object.entries(st.results).map(([n,r])=>`<div class="res"><div class="res-head"><span class="res-name">${esc(n)}</span><span class="pill ${r.status}">${r.status}</span></div><div class="res-metrics">${esc(JSON.stringify(r.metrics||{}))}${r.note?"\n"+esc(r.note):""}</div></div>`).join("")||`<div class="empty">暂无结果</div>`;
  $("runlog").textContent=(st.log||[]).join("\n");
  renderLib();
  if(st.running)setTimeout(poll,1200);}
// preview interactions
stage.onPick=oi=>{state.selObj=oi;renderObjects();};
stage.onPlace=(x,y)=>{const s=state.active;if(!s)return;const id=Math.max(0,...s.objects.map(o=>o.id))+1;const o=defaultObject(id);o.spawn.x_m=Math.round(x*10)/10;o.spawn.y_m=Math.round(y*10)/10;s.objects.push(o);state.selObj=s.objects.length-1;renderObjects();};
stage.onMove=(oi,x,y)=>{const o=state.active?.objects[oi];if(!o)return;o.spawn.x_m=Math.round(x*10)/10;o.spawn.y_m=Math.round(y*10)/10;renderObjects();};
let last=performance.now();
function loop(now){const dt=(now-last)/1000;last=now;const s=state.active;const ego=s?.egoSpeed??10;
  const maxT=s?Math.max(5,...s.objects.map(actionEnd),s.duration??15):20;
  if(state.playing){state.t+=dt*state.speed;if(state.t>maxT)state.t=0;$("pb-time").value=state.t;$("pb-time").max=maxT;}
  $("pb-t").textContent=state.t.toFixed(1)+" / "+maxT.toFixed(1)+" s";
  stage.resize();stage.draw(s,state.t,ego,state.selObj);zp();renderLegend();
  let tel=`ego 0.0,0.0  `;if(s)for(const o of s.objects){const p=poseAt(o,state.t,ego);tel+=`#${o.id} ${p.x.toFixed(1)},${p.y.toFixed(1)}  `;}
  $("telemetry").textContent=tel;requestAnimationFrame(loop);}
window.addEventListener("resize",()=>stage.resize());
loadList().then(()=>{if(state.list[0])open(state.list[0].name);});
poll();requestAnimationFrame(loop);
