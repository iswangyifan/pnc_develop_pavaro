// SG 虚拟场景全套编辑能力：左=大类/case/路面参照；右=对象全参数+动作线
import { MOTIONS, MOTION_LABEL, TYPES, FUSION_BITS, defaultObject, defaultAction } from "./library.js";
const esc = (s)=>String(s).replace(/&/g,"&amp;").replace(/</g,"&lt;").replace(/"/g,"&quot;");
const opts = (list,cur)=>list.map(v=>`<option value="${esc(v)}" ${v===cur?"selected":""}>${esc(v)}</option>`).join("");

export function renderCasePanel(el, lib, scen, cb) {
  const cats = lib.categories;
  el.innerHTML = `
  <section class="sec"><h2 class="sec-head">场景 / case</h2>
    <label class="fld">场景大类<select data-a="cat">${opts(cats,scen.category)}</select></label>
    <div class="btnrow"><button data-a="addcat">+大类</button><button data-a="delcat">-大类</button></div>
    <label class="fld">case id<input data-a="sid" type="number" value="${scen.id}"></label>
    <label class="fld">具体 case<select data-a="case">${lib.scenarios.map(s=>`<option value="${s.id}" ${s.id===scen.id?"selected":""}>${esc(s.name)}</option>`).join("")}</select></label>
    <div class="btnrow"><button data-a="addcase">+case</button><button data-a="delcase">-case</button></div>
    <label class="fld">case 名称<input data-a="name" value="${esc(scen.name)}"></label>
  </section>
  <section class="sec"><h2 class="sec-head">路面参照</h2>
    <label class="fld">左侧车道数(对向)<input data-a="rl" type="number" min="0" max="6" value="${scen.road.left}"></label>
    <label class="fld">右侧车道数(同向含自车)<input data-a="rr" type="number" min="1" max="6" value="${scen.road.right}"></label>
    <label class="chk"><input data-a="nm" type="checkbox" ${scen.road.non_motor?"checked":""}> 非机动车道</label>
  </section>`;
  el.onchange = (e)=>{ const a=e.target.dataset.a; if(!a)return; const v=e.target.value;
    if(a==="cat") cb({type:"scen",patch:{category:v}});
    else if(a==="sid") cb({type:"scen",patch:{id:+v}});
    else if(a==="case") cb({type:"switch",id:+v});
    else if(a==="name") cb({type:"scen",patch:{name:v}});
    else if(a==="rl") cb({type:"road",patch:{left:+v}});
    else if(a==="rr") cb({type:"road",patch:{right:+v}});
    else if(a==="nm") cb({type:"road",patch:{non_motor:e.target.checked}});
  };
  el.onclick = (e)=>{ const a=e.target.dataset.a; if(!a)return; cb({type:a}); };
}

function actionCard(o,oi,ai,a){
  return `<div class="act" data-oi="${oi}" data-ai="${ai}">
    <div class="acthead"><b>动作 ${ai+1}</b><button data-a="delact" data-oi="${oi}" data-ai="${ai}">删</button></div>
    <label class="fld">类型<select data-a="atype" data-oi="${oi}" data-ai="${ai}">${MOTIONS.map(m=>`<option value="${m}" ${m===a.type?"selected":""}>${MOTION_LABEL[m]} ${m}</option>`).join("")}</select></label>
    <label class="fld">坐标系<select data-a="aframe" data-oi="${oi}" data-ai="${ai}">${opts(["VEHICLE","WORLD"],a.frame)}</select></label>
    <div class="grid3">
      <label class="fld">目标x前<input data-a="atx" data-oi="${oi}" data-ai="${ai}" type="number" step="0.5" value="${a.target_x_m}"></label>
      <label class="fld">目标y左<input data-a="aty" data-oi="${oi}" data-ai="${ai}" type="number" step="0.5" value="${a.target_y_m}"></label>
      <label class="fld">时长s<input data-a="adur" data-oi="${oi}" data-ai="${ai}" type="number" step="0.5" value="${a.duration_sec}"></label>
    </div>
    <div class="grid3">
      <label class="fld">减速度<input data-a="adec" data-oi="${oi}" data-ai="${ai}" type="number" step="0.1" value="${a.decelerate_mps2}"></label>
      <label class="fld">加速度<input data-a="aacc" data-oi="${oi}" data-ai="${ai}" type="number" step="0.1" value="${a.accel_mps2}"></label>
      <label class="fld">末速度<input data-a="ats" data-oi="${oi}" data-ai="${ai}" type="number" step="0.5" value="${a.target_speed_mps}"></label>
    </div>
  </div>`;
}
function objectCard(o,oi,selected){
  const tp = TYPES.findIndex(t=>t.type===o.type&&t.sub===o.sub_type);
  return `<div class="obj${selected===oi?" selected":""}" data-oi="${oi}">
    <div class="objhead"><b>目标 ${oi+1} · id ${o.id} (${o.kind})</b><button data-a="delobj" data-oi="${oi}">删除</button></div>
    <div class="grid2">
      <label class="fld">来源<select data-a="kind" data-oi="${oi}">${opts(["PREDICTION","OCC"],o.kind)}</select></label>
      <label class="fld">id<input data-a="oid" data-oi="${oi}" type="number" value="${o.id}"></label>
    </div>
    <div class="block perception"><div class="blockhead">感知属性</div>
      <div class="grid2">
        <label class="fld">type/sub<select data-a="otype" data-oi="${oi}">${TYPES.map((t,i)=>`<option value="${i}" ${i===tp?"selected":""}>${t.label}</option>`).join("")}</select></label>
        <label class="fld">fusion_state<input data-a="ofus" data-oi="${oi}" type="number" value="${o.fusion_state}"></label>
      </div>
      <div class="grid3">
        <label class="fld">长m<input data-a="olen" data-oi="${oi}" type="number" step="0.1" value="${o.length}"></label>
        <label class="fld">宽m<input data-a="owid" data-oi="${oi}" type="number" step="0.1" value="${o.width}"></label>
        <label class="fld">高m<input data-a="ohei" data-oi="${oi}" type="number" step="0.1" value="${o.height}"></label>
      </div>
      <div class="bits">${FUSION_BITS.map(([b,l])=>`<label class="chk"><input type="checkbox" data-a="obit" data-oi="${oi}" data-bit="${b}" ${o.fusion_state&b?"checked":""}>${b} ${l}</label>`).join("")}</div>
      <div class="grid2">
        <label class="fld">is_debug<select data-a="odebug" data-oi="${oi}">${opts([0,1,2],o.is_debug_obstacle)}</select></label>
        <label class="fld">is_static<select data-a="ostatic" data-oi="${oi}"><option value="" ${o.is_static==null?"selected":""}>按速度自动</option><option value="true" ${o.is_static===true?"selected":""}>static</option><option value="false" ${o.is_static===false?"selected":""}>dynamic</option></select></label>
      </div>
    </div>
    <div class="block spawn"><div class="blockhead">出生点(相对自车)</div>
      <div class="grid3">
        <label class="fld">x前m<input data-a="osx" data-oi="${oi}" type="number" step="0.5" value="${o.spawn.x_m}"></label>
        <label class="fld">y左m<input data-a="osy" data-oi="${oi}" type="number" step="0.5" value="${o.spawn.y_m}"></label>
        <label class="fld">航向deg<input data-a="osh" data-oi="${oi}" type="number" step="1" value="${(o.spawn.heading_offset_rad*180/Math.PI).toFixed(1)}"></label>
      </div>
    </div>
    <div class="block speed"><div class="blockhead">速度</div>
      <div class="grid2">
        <label class="fld">模式<select data-a="osmode" data-oi="${oi}">${opts(["ABSOLUTE","EGO_PLUS_DELTA"],o.speed.mode)}</select></label>
        <label class="fld">${o.speed.mode==="ABSOLUTE"?"绝对m/s":"Δm/s"}<input data-a="osval" data-oi="${oi}" type="number" step="0.5" value="${o.speed.mode==="ABSOLUTE"?o.speed.absolute_mps:o.speed.delta_mps}"></label>
      </div>
    </div>
    <div class="block motion"><div class="blockhead">动作线</div>
      ${o.actions.map((a,ai)=>actionCard(o,oi,ai,a)).join("")}
      <button data-a="addact" data-oi="${oi}" class="wide">+ 添加动作</button>
    </div>
    <label class="fld">存活 lifetime s<input data-a="olife" data-oi="${oi}" type="number" step="1" value="${o.lifetime_sec}"></label>
  </div>`;
}
export function renderObjectPanel(el, scen, cb, selected){
  el.innerHTML = `<div class="btnrow top"><button data-a="addobj" class="primary wide">+ 添加障碍物</button></div>` + scen.objects.map((o,i)=>objectCard(o,i,selected)).join("");
  el.onchange = (e)=>{ const t=e.target; const a=t.dataset.a; if(!a)return; const oi=+t.dataset.oi; const ai=+t.dataset.ai; const o=scen.objects[oi]; if(!o && a!=="addobj")return; const v=t.value;
    const patch=(p)=>cb({type:"obj",oi,patch:p});
    const apatch=(p)=>cb({type:"act",oi,ai,patch:p});
    switch(a){
      case "kind": patch({kind:v}); break;
      case "oid": patch({id:+v}); break;
      case "otype": { const tp=TYPES[+v]; patch({type:tp.type,sub_type:tp.sub,length:tp.len,width:tp.wid,height:tp.hei}); break; }
      case "ofus": patch({fusion_state:+v}); break;
      case "obit": { const b=+t.dataset.bit; patch({fusion_state: t.checked? (o.fusion_state|b) : (o.fusion_state&~b)}); break; }
      case "olen": patch({length:+v}); break; case "owid": patch({width:+v}); break; case "ohei": patch({height:+v}); break;
      case "odebug": patch({is_debug_obstacle:+v}); break;
      case "ostatic": patch({is_static: v===""?null:(v==="true")}); break;
      case "osx": patch({spawn:{...o.spawn,x_m:+v}}); break;
      case "osy": patch({spawn:{...o.spawn,y_m:+v}}); break;
      case "osh": patch({spawn:{...o.spawn,heading_offset_rad:+v*Math.PI/180}}); break;
      case "osmode": patch({speed:{...o.speed,mode:v}}); break;
      case "osval": patch({speed: o.speed.mode==="ABSOLUTE"? {...o.speed,absolute_mps:+v} : {...o.speed,delta_mps:+v}}); break;
      case "olife": patch({lifetime_sec:+v}); break;
      case "atype": apatch({type:v}); break;
      case "aframe": apatch({frame:v}); break;
      case "atx": apatch({target_x_m:+v}); break; case "aty": apatch({target_y_m:+v}); break; case "adur": apatch({duration_sec:+v}); break;
      case "adec": apatch({decelerate_mps2:+v}); break; case "aacc": apatch({accel_mps2:+v}); break; case "ats": apatch({target_speed_mps:+v}); break;
    }
  };
  el.onclick = (e)=>{ const a=e.target.dataset.a; if(!a)return; const oi=+e.target.dataset.oi; const ai=+e.target.dataset.ai;
    cb({type:a,oi,ai}); };
}
