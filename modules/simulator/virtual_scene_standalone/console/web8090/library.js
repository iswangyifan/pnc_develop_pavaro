// 完整 virtual_scene 库 schema 解析/序列化（与 virtual_scene.proto 对齐）
export const MOTIONS = ["CONSTANT_VELOCITY","CUT_IN","CUT_OUT","DECELERATE","REAR_APPROACH","STATIC_WORLD","MOVE_TO","ACCELERATE","BRAKE","CRUISE"];
export const MOTION_LABEL = {CONSTANT_VELOCITY:"匀速",CUT_IN:"切入",CUT_OUT:"切出",DECELERATE:"减速",REAR_APPROACH:"后方逼近",STATIC_WORLD:"世界静止",MOVE_TO:"移动到",ACCELERATE:"加速",BRAKE:"刹车",CRUISE:"巡航"};
export const TYPES = [
  {type:1,sub:1,label:"车辆 VEHICLE / 小汽车",len:4.5,wid:1.8,hei:1.5},
  {type:1,sub:5,label:"货运挂车 FREIGHT",len:12,wid:2.5,hei:3.5},
  {type:1,sub:4,label:"挂车头 TRAILER",len:8,wid:2.5,hei:3.5},
  {type:2,sub:9,label:"两轮 BICYCLE / 摩托",len:2,wid:0.8,hei:1.6},
  {type:2,sub:10,label:"三轮 TRICYCLE",len:2.5,wid:1,hei:1.6},
  {type:5,sub:19,label:"行人 PEDESTRIAN",len:0.6,wid:0.6,hei:1.7},
  {type:3,sub:11,label:"隔离物 BARRIER / 锥桶",len:1,wid:0.5,hei:1},
  {type:4,sub:17,label:"标志牌 SIGN",len:1,wid:0.3,hei:1.6},
  {type:12,sub:11,label:"静态障碍 GENERAL_STATIC",len:0.5,wid:0.5,hei:1},
];
export const FUSION_BITS = [[1,"fuod"],[2,"radar"],[4,"lod"],[8,"occ"],[16,"v2v"],[32,"camera"]];

// 通用 proto-text 解析 → 嵌套对象（repeated 同名字段→数组）
export function parsePb(text) {
  let i = 0; const n = text.length;
  function ws() { while (i < n) { const c = text[i]; if (c === "#") { while (i < n && text[i] !== "\n") i++; } else if (/\s/.test(c)) i++; else break; } }
  function ident() { ws(); let s = ""; while (i < n && /[A-Za-z0-9_]/.test(text[i])) s += text[i++]; return s; }
  function value() {
    ws(); const c = text[i];
    if (c === '"') { i++; let s = ""; while (i < n && text[i] !== '"') { if (text[i] === "\\") i++; s += text[i++]; } i++; return s; }
    if (c === "{") return message();
    let s = ""; while (i < n && !/[\s{}:]/.test(text[i])) s += text[i++];
    if (s === "true") return true; if (s === "false") return false;
    const num = Number(s); return isNaN(num) ? s : num;
  }
  function message() {
    ws(); i++; // {
    const obj = {};
    for (;;) {
      ws(); if (i >= n) break;
      if (text[i] === "}") { i++; break; }
      const key = ident(); ws();
      if (text[i] === ":") { i++; const v = value(); if (key in obj) { if (!Array.isArray(obj[key])) obj[key] = [obj[key]]; obj[key].push(v); } else obj[key] = v; }
      else if (text[i] === "{") { const v = message(); if (key in obj) { if (!Array.isArray(obj[key])) obj[key] = [obj[key]]; obj[key].push(v); } else obj[key] = v; }
      else { // bare ident value (enum)
        const v = ident(); if (key in obj) { if (!Array.isArray(obj[key])) obj[key]=[obj[key]]; obj[key].push(v);} else obj[key]=v; }
      ws(); if (text[i] === ":" ) continue;
    }
    return obj;
  }
  const root = {};
  for (;;) {
    ws(); if (i >= n) break;
    const key = ident(); ws();
    if (text[i] === ":") { i++; const v = value(); if (key in root) { if (!Array.isArray(root[key])) root[key]=[root[key]]; root[key].push(v);} else root[key]=v; }
    else if (text[i] === "{") { const v = message(); if (key in root) { if (!Array.isArray(root[key])) root[key]=[root[key]]; root[key].push(v);} else root[key]=v; }
    else break;
  }
  return root;
}
const arr = (v) => v == null ? [] : (Array.isArray(v) ? v : [v]);
const num = (v, d) => (typeof v === "number" && isFinite(v) ? v : d);

export function defaultAction() { return { type:"CUT_IN", target_x_m:40, target_y_m:0, duration_sec:3, decelerate_mps2:1.5, accel_mps2:1.5, target_speed_mps:0, frame:"VEHICLE", speed:null }; }
export function defaultObject(id) {
  return { id, kind:"PREDICTION", type:1, sub_type:1, length:4.5, width:1.8, height:1.5, is_debug_obstacle:1, fusion_state:5,
    spawn:{x_m:30,y_m:3.5,heading_offset_rad:0}, speed:{mode:"ABSOLUTE",absolute_mps:15,delta_mps:0},
    actions:[defaultAction()], lifetime_sec:20, is_static:null };
}
export function defaultLibrary() {
  return { categories:["front","cut_in","rear"], scenarios:[{ id:1, name:"cut_in_1", category:"cut_in", road:{left:1,right:2,non_motor:false}, objects:[defaultObject(1)] }] };
}
export function fromPb(text) {
  const root = parsePb(text);
  const lib = { categories: arr(root.category).map(String), scenarios: [] };
  for (const s of arr(root.scenario)) {
    const scen = { id:num(s.id,1), name:String(s.name??""), category:String(s.category??""), road:{left:1,right:2,non_motor:false}, objects:[] };
    for (const o of arr(s.object)) {
      const sh = o.shape||{}; const sp=o.spawn||{}; const spd=o.speed||{};
      const acts = arr(o.action).length ? arr(o.action) : (o.motion ? [o.motion] : []);
      scen.objects.push({
        id:num(o.id,0), kind:String(sh.kind??"PREDICTION"), type:num(sh.type,1), sub_type:num(sh.sub_type,1),
        length:num(sh.length,4.5), width:num(sh.width,1.8), height:num(sh.height,1.5),
        is_debug_obstacle:num(sh.is_debug_obstacle,1), fusion_state:num(sh.fusion_state,5),
        spawn:{x_m:num(sp.x_m,30),y_m:num(sp.y_m,3.5),heading_offset_rad:num(sp.heading_offset_rad,0)},
        speed:{mode:String(spd.mode??"ABSOLUTE"),absolute_mps:num(spd.absolute_mps,15),delta_mps:num(spd.delta_mps,0)},
        actions: acts.map(a=>({ type:String(a.type??"CONSTANT_VELOCITY"), target_x_m:num(a.target_x_m,40), target_y_m:num(a.target_y_m,0), duration_sec:num(a.duration_sec,3), decelerate_mps2:num(a.decelerate_mps2,1.5), accel_mps2:num(a.accel_mps2,1.5), target_speed_mps:num(a.target_speed_mps,0), frame:String(a.frame??"VEHICLE"), speed:a.speed||null })),
        lifetime_sec:num(o.lifetime_sec,20), is_static:o.is_static==null?null:!!o.is_static,
      });
    }
    lib.scenarios.push(scen);
  }
  if (!lib.scenarios.length) return defaultLibrary();
  return lib;
}
const f = (x)=>String(Number.isFinite(x)?x:0);
export function toPb(lib) {
  const L=[];
  for (const s of lib.scenarios) {
    L.push("scenario {"); L.push(`  id: ${s.id}`); L.push(`  name: "${s.name}"`); if(s.category) L.push(`  category: "${s.category}"`);
    for (const o of s.objects) {
      L.push("  object {"); L.push(`    id: ${o.id}`);
      L.push(`    shape { kind: ${o.kind} type: ${o.type} sub_type: ${o.sub_type} length: ${f(o.length)} width: ${f(o.width)} height: ${f(o.height)} is_debug_obstacle: ${o.is_debug_obstacle} fusion_state: ${o.fusion_state} }`);
      L.push(`    spawn { x_m: ${f(o.spawn.x_m)} y_m: ${f(o.spawn.y_m)} heading_offset_rad: ${f(o.spawn.heading_offset_rad)} }`);
      L.push(o.speed.mode==="ABSOLUTE" ? `    speed { mode: ABSOLUTE absolute_mps: ${f(o.speed.absolute_mps)} }` : `    speed { mode: EGO_PLUS_DELTA delta_mps: ${f(o.speed.delta_mps)} }`);
      for (const a of o.actions) {
        L.push(`    action { type: ${a.type} target_x_m: ${f(a.target_x_m)} target_y_m: ${f(a.target_y_m)} duration_sec: ${f(a.duration_sec)} decelerate_mps2: ${f(a.decelerate_mps2)} accel_mps2: ${f(a.accel_mps2)} target_speed_mps: ${f(a.target_speed_mps)} frame: ${a.frame} }`);
      }
      L.push(`    lifetime_sec: ${f(o.lifetime_sec)}`);
      if (o.is_static!=null) L.push(`    is_static: ${o.is_static}`);
      L.push("  }");
    }
    L.push("}");
  }
  for (const c of lib.categories) L.push(`category: "${c}"`);
  return L.join("\n")+"\n";
}
