// 8090 式 stage 渲染器：zoom/pan + 道路/车道/树 + ego + 目标OBB + 动作序列路径 + 图层 + 坐标网格
const LANE = 3.75, NON_MOTOR = 3.0;
const clamp = (v,a,b)=>Math.max(a,Math.min(b,v));
const lerp = (a,b,t)=>a+(b-a)*t;

// 动作序列在 age 时刻的自车系位姿（对齐引擎语义的近似）
export function poseAt(o, age, egoSpeed) {
  let x=o.spawn.x_m, y=o.spawn.y_m, heading=o.spawn.heading_offset_rad;
  let v = o.speed.mode==="ABSOLUTE" ? o.speed.absolute_mps : egoSpeed + o.speed.delta_mps;
  let t0=0;
  const acts = o.actions && o.actions.length ? o.actions : [{type:"CONSTANT_VELOCITY",duration_sec:o.lifetime_sec}];
  for (const a of acts) {
    const dur = Math.max(0.05, a.duration_sec||3);
    const local = clamp(age - t0, 0, dur);
    const k = local/dur;
    const rel = (a.speed ? (a.speed.mode==="ABSOLUTE"? a.speed.absolute_mps : egoSpeed+a.speed.delta_mps) : v) - egoSpeed;
    const sx=x, sy=y;
    switch (a.type) {
      case "CUT_IN": case "CUT_OUT":
        y = lerp(sy, a.target_y_m, k); x = sx + rel*local; break;
      case "MOVE_TO":
        x = lerp(sx, a.target_x_m, k); y = lerp(sy, a.target_y_m, k); break;
      case "DECELERATE": case "BRAKE": {
        const vv = Math.max(0, v - (a.decelerate_mps2||1.5)*local); x = sx + (vv-egoSpeed)*local; v=vv; break; }
      case "ACCELERATE": {
        const vv = v + (a.accel_mps2||1.5)*local; x = sx + (vv-egoSpeed)*local; v=vv; break; }
      case "STATIC_WORLD":
        x = sx - egoSpeed*local; break;
      default:
        x = sx + rel*local;
    }
    if (age <= t0+dur) { return {x,y,heading,v}; }
    t0 += dur;
  }
  return {x,y,heading,v};
}
export function actionEnd(o){ return (o.actions||[]).reduce((s,a)=>s+Math.max(0.05,a.duration_sec||3),0) || o.lifetime_sec; }

export class Stage {
  constructor(canvas){ this.cv=canvas; this.ctx=canvas.getContext("2d"); this.scale=6; this.cx=0; this.cy=0; this.pan={x:0,y:0};
    this.layers={grid:true,lanes:true,egopath:true,predpath:true,occbox:true,velarrow:false,trees:true};
    this._bind(); }
  _bind(){
    const cv=this.cv;
    cv.addEventListener("wheel",(e)=>{ e.preventDefault(); const ns=clamp(this.scale*Math.exp(-e.deltaY*0.0018),1.5,40); const r=cv.getBoundingClientRect(); const mx=e.clientX-r.left, my=e.clientY-r.top; const k=this.scale/ns; this.pan.x = mx-(mx-this.pan.x)*k; this.pan.y = my-(my-this.pan.y)*k; this.scale=ns; },{passive:false});
    let drag=null;
    const world=(e)=>{ const r=cv.getBoundingClientRect(); return this.worldFromScreen(e.clientX-r.left, e.clientY-r.top); };
    cv.addEventListener("pointerdown",(e)=>{ const w=world(e); const hit=this.hitTest(w.x,w.y); drag={sx:e.clientX,sy:e.clientY,px:this.pan.x,py:this.pan.y,obj:hit,wx:w.x,wy:w.y,moved:false}; cv.setPointerCapture(e.pointerId); if(hit!=null&&this.onPick)this.onPick(hit); });
    cv.addEventListener("pointermove",(e)=>{ if(!drag)return; const dx=e.clientX-drag.sx, dy=e.clientY-drag.sy; if(Math.abs(dx)+Math.abs(dy)>3)drag.moved=true;
      if(drag.obj!=null&&drag.moved&&this.onMove){ const w=world(e); this.onMove(drag.obj,w.x,w.y); }
      else if(drag.obj==null){ this.pan.x=drag.px+dx; this.pan.y=drag.py+dy; } });
    cv.addEventListener("pointerup",(e)=>{ if(drag&&!drag.moved&&drag.obj==null&&this.onPlace){ this.onPlace(drag.wx,drag.wy); } drag=null; });
  }
  worldFromScreen(px,py){ return { x:(px - this.W*0.35 - this.pan.x)/this.scale, y:(this.H*0.5 + this.pan.y - py)/this.scale }; }
  hitTest(x,y){
    const scen=this._scen; if(!scen)return null;
    for(let i=scen.objects.length-1;i>=0;i--){ const o=scen.objects[i]; const p=poseAt(o,this._t||0,this._ego||10);
      const dx=x-p.x, dy=y-p.y; const c=Math.cos(-p.heading), s=Math.sin(-p.heading);
      const lx=dx*c-dy*s, ly=dx*s+dy*c;
      if(Math.abs(lx)<=o.length/2+0.5 && Math.abs(ly)<=o.width/2+0.5) return i; }
    return null;
  }
  resize(){ const r=this.cv.getBoundingClientRect(); const dpr=window.devicePixelRatio||1; this.cv.width=r.width*dpr; this.cv.height=r.height*dpr; this.ctx.setTransform(dpr,0,0,dpr,0,0); this.W=r.width; this.H=r.height; }
  // 世界(自车系 x前 y左) → 屏幕：右=前, 上=左
  _idx(scen,o){ return scen.objects.indexOf(o); }
  sx(x){ return this.W*0.35 + this.pan.x + x*this.scale; }
  sy(y){ return this.H*0.5 + this.pan.y - y*this.scale; }
  draw(scen, t, egoSpeed, selected){
    this._scen=scen; this._t=t; this._ego=egoSpeed;
    const ctx=this.ctx, W=this.W, H=this.H; if(!W) this.resize();
    ctx.clearRect(0,0,W,H);
    const road = scen?.road || {left:1,right:2,non_motor:false};
    const yTop = road.left*LANE + (road.non_motor?NON_MOTOR:0);
    const yBot = -road.right*LANE;
    // 草地
    ctx.fillStyle="#e8f0e4"; ctx.fillRect(0,0,W,H);
    // 路面
    ctx.fillStyle="#9aa2ab"; ctx.fillRect(0,this.sy(yTop),W,this.sy(yBot)-this.sy(yTop));
    // 树
    if(this.layers.trees){ ctx.fillStyle="#7fb069"; for(let x=-40;x<200;x+=20){ const px=this.sx(x); if(px<-20||px>W+20)continue; ctx.beginPath(); ctx.arc(px,this.sy(yTop+2.4),5,0,7); ctx.fill(); ctx.beginPath(); ctx.arc(px,this.sy(yBot-2.4),5,0,7); ctx.fill(); } }
    // 车道线
    if(this.layers.lanes){
      ctx.strokeStyle="#f5f7fa"; ctx.lineWidth=2;
      for(let i=1;i<road.right;i++){ const y=-i*LANE; ctx.setLineDash([4*this.scale/6,8*this.scale/6]); ctx.beginPath(); ctx.moveTo(0,this.sy(y)); ctx.lineTo(W,this.sy(y)); ctx.stroke(); }
      ctx.setLineDash([]);
      ctx.strokeStyle="#e6c84a"; ctx.beginPath(); ctx.moveTo(0,this.sy(0)); ctx.lineTo(W,this.sy(0)); ctx.stroke(); // 自车车道中心参考
      ctx.strokeStyle="#f5f7fa"; ctx.beginPath(); ctx.moveTo(0,this.sy(yTop)); ctx.lineTo(W,this.sy(yTop)); ctx.stroke(); ctx.beginPath(); ctx.moveTo(0,this.sy(yBot)); ctx.lineTo(W,this.sy(yBot)); ctx.stroke();
    }
    // 车道标注
    ctx.fillStyle="#667085"; ctx.font="10px Inter,sans-serif";
    ctx.fillText("对向1 y=3.75", 6, this.sy(3.75)-4);
    ctx.fillText("本车道 y=0", 6, this.sy(0)-4);
    ctx.fillText("同向2 y=-3.75", 6, this.sy(-3.75)-4);
    // 比例尺 20m
    const sb=20*this.scale; ctx.strokeStyle="#475467"; ctx.lineWidth=1.5;
    ctx.beginPath(); ctx.moveTo(W-sb-16,H-14); ctx.lineTo(W-16,H-14); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(W-sb-16,H-18); ctx.lineTo(W-sb-16,H-10); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(W-16,H-18); ctx.lineTo(W-16,H-10); ctx.stroke();
    ctx.fillStyle="#475467"; ctx.fillText("20 m", W-sb/2-14, H-20);
    // 坐标网格
    if(this.layers.grid){ ctx.strokeStyle="rgba(23,32,51,.08)"; ctx.fillStyle="#667085"; ctx.font="10px ui-monospace,Menlo,monospace";
      for(let d=0;d<=200;d+=20){ const px=this.sx(d); ctx.beginPath(); ctx.moveTo(px,0); ctx.lineTo(px,H); ctx.stroke(); ctx.fillText(d+"m",px+2,12); }
      for(let y=-12;y<=12;y+=4){ const py=this.sy(y); ctx.beginPath(); ctx.moveTo(0,py); ctx.lineTo(W,py); ctx.stroke(); ctx.fillText("y"+y,2,py-2); } }
    // ego 历史轨迹
    if(this.layers.egopath){ ctx.strokeStyle="#2563eb"; ctx.lineWidth=2; ctx.beginPath(); ctx.moveTo(this.sx(-40),this.sy(0)); ctx.lineTo(this.sx(0),this.sy(0)); ctx.stroke(); }
    // 目标
    if(scen) for(const o of scen.objects){
      const end=actionEnd(o);
      if(this.layers.predpath){ ctx.strokeStyle="#e6a23c"; ctx.lineWidth=1.5; ctx.beginPath(); for(let tt=0;tt<=end;tt+=end/24){ const p=poseAt(o,tt,egoSpeed); const px=this.sx(p.x),py=this.sy(p.y); tt===0?ctx.moveTo(px,py):ctx.lineTo(px,py);} ctx.stroke(); }
      const p=poseAt(o,t,egoSpeed); const px=this.sx(p.x), py=this.sy(p.y);
      ctx.save(); ctx.translate(px,py); ctx.rotate(-p.heading);
      const w=o.width*this.scale, l=o.length*this.scale;
      if(this.layers.occbox){ ctx.strokeStyle="#475467"; ctx.lineWidth=1; ctx.strokeRect(-w/2,-l/2,w,l); }
      if(selected===this._idx(scen,o)){ ctx.strokeStyle="#2563eb"; ctx.lineWidth=2; ctx.strokeRect(-w/2-2,-l/2-2,w+4,l+4); }
      ctx.fillStyle = o.kind==="OCC" ? "rgba(120,130,140,.5)" : "#f0c040"; ctx.fillRect(-w/2,-l/2,w,l);
      ctx.restore();
      if(this.layers.velarrow){ ctx.strokeStyle="#4da3ff"; ctx.beginPath(); ctx.moveTo(px,py); ctx.lineTo(px+10,py); ctx.stroke(); }
      ctx.fillStyle="#172033"; ctx.font="10px ui-monospace,Menlo,monospace"; ctx.fillText("#"+o.id,px+6,py-6);
    }
    // ego
    const ex=this.sx(0), ey=this.sy(0);
    ctx.fillStyle="#2563eb"; ctx.strokeStyle="#1d4ed8"; const ew=2.5*this.scale, el=6*this.scale;
    ctx.fillRect(ex-el/2,ey-ew/2,el,ew); ctx.strokeRect(ex-el/2,ey-ew/2,el,ew);
    ctx.fillStyle="#172033"; ctx.font="11px ui-monospace,Menlo,monospace"; ctx.fillText("ego "+egoSpeed.toFixed(1)+" m/s",ex+8,ey-8);
  }
}
