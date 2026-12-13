'use strict';
// 只采集当前浏览器收到的真实状态；没有离线数据时不填示例曲线。
(() => {
  const app=document.getElementById('app'),stage=document.getElementById('stage');
  const left=document.getElementById('panel-left'),right=document.getElementById('panel-right');
  if(managedRun)app.classList.add('managed-runtime');
  const trial=managedRun&&new URLSearchParams(location.search).get('trial')==='1';
  const trace=document.createElement('div');
  if(trial){
    app.classList.add('runtime-right-hidden');
    if(window.parent!==window)app.classList.add('trial-runtime');
    trace.className='trial-trace';
    app.insertBefore(trace,document.getElementById('telemetry'));
  }
  const selectedEdits=document.getElementById('sel-edit');
  const platoon=document.getElementById('platoon-section');
  const selectedSection=document.getElementById('sel-section') || document.getElementById('sel-controls')?.closest('section');
  if(selectedSection)right.prepend(selectedSection);
  // 普通查看只保留对象与图层，临时修改由用户显式展开。
  left.inert=true;
  const tools=document.createElement('div');tools.className='runtime-tools scene-float';
  tools.innerHTML='<button data-tool="zoom-in" aria-label="放大运行画面"><svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.6"><path d="M5 12h14M12 5v14"/></svg></button><button data-tool="zoom-out" aria-label="缩小运行画面"><svg width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.6"><path d="M5 12h14"/></svg></button><button data-tool="center">跟随自车</button><button data-tool="measure" aria-pressed="false">测距</button><button data-tool="clear-measure">清除</button><label><input id="runtime-grid" type="checkbox" checked>网格</label>';
  stage.append(tools);
  const hud=document.createElement('div');hud.className='runtime-hud scene-float';hud.setAttribute('role','status');stage.append(hud);
  const list=document.createElement('div');list.className='runtime-object-list scene-float';list.setAttribute('aria-label','运行目标列表');stage.append(list);
  const hint=document.createElement('div');hint.className='runtime-coordinates';stage.append(hint);
  const timeline=document.createElement('section');timeline.id='runtime-analysis';timeline.setAttribute('aria-label','真实运行分析');
  timeline.innerHTML='<div class="analysis-toolbar"><strong>运行时间分析</strong><span id="runtime-mode">实时</span><button id="runtime-live">返回实时</button><span id="runtime-history-info">等待真实状态采样</span><input id="runtime-history" aria-label="运行历史帧" type="range" min="0" max="0" value="0" disabled><button id="runtime-play" aria-pressed="false" disabled>播放</button><select id="runtime-rate" aria-label="回放倍速"><option value="0.25">0.25×</option><option value="0.5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option></select><button id="runtime-details">详细遥测</button><a id="runtime-back" href="/?panel=case-runs">运行记录</a></div><div id="runtime-target-banner" class="analysis-banner" hidden></div><div class="runtime-charts"><div><header><span>自车速度</span><b id="chart-speed-value">—</b></header><svg id="chart-speed" viewBox="0 0 800 80" preserveAspectRatio="none" aria-label="真实车速趋势"></svg></div><div><header><span>自车加速度</span><b id="chart-acc-value">—</b></header><svg id="chart-acc" viewBox="0 0 800 80" preserveAspectRatio="none" aria-label="真实加速度趋势"></svg></div><div><header><span id="chart-gap-label">纵向间距</span><b id="chart-gap-value">—</b></header><svg id="chart-gap" viewBox="0 0 800 80" preserveAspectRatio="none" aria-label="目标纵向间距趋势"></svg></div><div><header><span id="chart-lat-label">横向偏移</span><b id="chart-lat-value">—</b></header><svg id="chart-lat" viewBox="0 0 800 80" preserveAspectRatio="none" aria-label="目标横向偏移趋势"></svg></div></div><p>当前浏览器采样 · 最近 60 秒 · 点击曲线/拖动时间条固定帧 · 历史帧只读，不暂停仿真器</p>';
  app.insertBefore(timeline,document.getElementById('telemetry'));
  const history=document.getElementById('runtime-history'),mode=document.getElementById('runtime-mode'),info=document.getElementById('runtime-history-info');
  let frames=[],lastSample=-Infinity,lastWall=0,offline=true,selected=null,measuring=false,segments=[],start=null,hover=null,lastChart=0;
  let archived=false,archiveAttempted=false;
  let windows=[],events=[],playing=false,playRate=1,playLast=0,playT=0,playSync=null;
  const SERIES=[
    {id:'chart-speed',color:'#2563eb',get:f=>f.ego?.v},
    {id:'chart-acc',color:'#b45309',get:f=>f.ego?.a},
    {id:'chart-gap',color:'#0e7490',get:f=>offset(f,false)},
    {id:'chart-lat',color:'#7e22ce',get:f=>offset(f,true)},
  ];
  let trialTarget=null;
  function offset(frame,lateral){
    const target=analysisTarget(frame),ego=frame.ego;
    if(!target||!ego)return null;
    const dx=target.x-ego.x,dy=target.y-ego.y,a=trial?(ego.theta||0):0;
    return lateral?dy*Math.cos(a)-dx*Math.sin(a):dx*Math.cos(a)+dy*Math.sin(a);
  }
  function analysisTarget(frame){
    const obs=frame?.obstacle||[];
    if(trial)return obs.find(o=>o.id===trialTarget)||null;
    return obs.find(o=>o.id===ui.selectedId)||obs.find(o=>o.id>=1000000)||obs[0]||null;
  }
  function setPlaying(v){playing=v;const b=document.getElementById('runtime-play');b.textContent=v?'暂停':'播放';b.setAttribute('aria-pressed',String(v));}
  function tickPlay(wall){
    if(playing&&archived&&frames.length>1){
      const dt=Math.min(.25,(wall-playLast)/1000);playLast=wall;
      if(selected!==playSync){playT=selected?selected.elapsed_sec:0;playSync=selected;}
      playT+=dt*playRate;
      if(playT>=frames.at(-1).elapsed_sec){inspect(frames.at(-1));setPlaying(false);}
      else{let idx=0,best=Infinity;frames.forEach((f,i)=>{const d=Math.abs(f.elapsed_sec-playT);if(d<best){best=d;idx=i;}});if(frames[idx]!==selected){inspect(frames[idx]);playSync=frames[idx];}}
    }else playLast=wall;
    requestAnimationFrame(tickPlay);
  }
  requestAnimationFrame(tickPlay);
  const escape=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  function paintState() {
    const state=selected || world.state;
    const managed=!!world.state?.read_only_run;
    const stale=offline?' · 连接断开':'';
    window.simWorkbenchOffline=offline;
    mode.textContent=(archived?'记录回放 · 只读':selected?'历史回看 · 只读':managed?(world.state.run_completed?'结束快照 · 只读':'独立运行 · 只读'):offline?'最后状态':'实时')+stale;
    mode.classList.toggle('history-mode',!!selected);
    const readOnly=!!selected||offline||managed;
    const editing=app.classList.contains('runtime-editing')&&!readOnly;
    left.inert=!editing;
    selectedEdits.inert=!editing;
    platoon.inert=!editing;
    document.getElementById('btn-pause').disabled=!!selected||offline||managed;
    document.getElementById('stop-library').disabled=!!selected||offline||managed;
    document.querySelector('#topbar [data-act="reset"]').disabled=!!selected||offline||managed;
    if(!state){hud.innerHTML='<strong>真实闭环 · 未连接</strong><span>等待仿真器状态，不显示示例数据</span>';return;}
    const ego=state.ego;
    const viewLabel=archived?'回放画面':selected?'历史画面':managed?(state.run_completed?'结束快照':'独立运行'):'实时画面';
    hud.innerHTML=`<strong>${viewLabel}${stale}</strong><dl><div><dt>车速</dt><dd>${Number(ego?.v??0).toFixed(2)} <small>m/s</small></dd></div><div><dt>加速度</dt><dd>${Number(ego?.a??0).toFixed(2)} <small>m/s²</small></dd></div></dl><span>仿真时间 ${Number(state.elapsed_sec).toFixed(2)} s · ${(state.obstacle||[]).length} 个目标</span>`;
    if(trial){
      if(ui.selectedId)trialTarget=ui.selectedId;
      else if(trialTarget==null||trialTarget<1000000){
        const targets=state.obstacle||[];
        trialTarget=targets.find(o=>o.id>=1000000)?.id??trialTarget??targets[0]?.id;
      }
      const kinds={fire:'触发',spawn:'生成',segment_done:'动作完成',line_done:'动作线结束',rearm:'重新等待'};
      const actual=state.scene_event||[];
      trace.textContent='引擎事件 · '+(actual.slice(-5).map(ev=>
        Number(ev.elapsed_sec).toFixed(2)+' s  #'+ev.object_id+' '+(ev.kind==='segment_done'?'动作 '+(Number(ev.segment_index)+1)+' 完成':kinds[ev.kind]||ev.kind)
      ).join('   /   ')||'当前帧暂无事件上报');
    }
    const targets=state.obstacle||[];
    const signature=targets.map(o=>`${o.id}:${o.id===ui.selectedId}`).join(',');
    list.hidden=!targets.length;
    if(list.dataset.signature!==signature){list.dataset.signature=signature;list.innerHTML='<strong>目标检查</strong>'+targets.map(o=>`<button data-target="${o.id}" aria-pressed="${o.id===ui.selectedId}">#${o.id} <span>${escape(o.type)}</span></button>`).join('');}
    document.getElementById('chart-speed-value').textContent=Number(ego?.v??0).toFixed(2)+' m/s';
    document.getElementById('chart-acc-value').textContent=Number(ego?.a??0).toFixed(2)+' m/s²';
    const tgt=analysisTarget(state);
    document.getElementById('chart-gap-label').textContent='纵向间距'+(tgt?` · #${tgt.id}`:'');
    document.getElementById('chart-lat-label').textContent='横向偏移'+(tgt?` · #${tgt.id}`:'');
    document.getElementById('chart-gap-value').textContent=tgt&&ego?offset(state,false).toFixed(2)+' m':'—';
    document.getElementById('chart-lat-value').textContent=tgt&&ego?offset(state,true).toFixed(2)+' m':'—';
    document.getElementById('runtime-play').disabled=!archived;
    const banner=document.getElementById('runtime-target-banner');
    const anyVirtual=frames.some(f=>(f.obstacle||[]).some(o=>o.id>=1000000));
    const hasVirtual=(state.obstacle||[]).some(o=>o.id>=1000000);
    const showBanner=archived&&anyVirtual&&!hasVirtual;
    banner.hidden=!showBanner;
    if(showBanner){const alive=[...frames].reverse().find(f=>(f.obstacle||[]).some(o=>o.id>=1000000));banner.innerHTML=`虚拟目标已于 ${alive.elapsed_sec.toFixed(1)} s 结束（动作线走完），当前帧无虚拟目标。<button id="runtime-jump-alive">跳到最后目标帧</button>`;}
    history.max=Math.max(0,frames.length-1);history.disabled=frames.length<2;
    const index=selected?frames.indexOf(selected):frames.length-1;
    history.value=String(Math.max(0,index));
    info.textContent=archived?`落盘回放 ${Math.max(0,index)+1}/${frames.length} · ${Number(state.elapsed_sec).toFixed(2)} s`:selected?`回看 ${Number(state.elapsed_sec).toFixed(2)} s${index<0?'（超出当前缓存）':''}`:`已采样 ${frames.length} 帧${frames.length?' · '+frames[0].elapsed_sec.toFixed(1)+'–'+frames.at(-1).elapsed_sec.toFixed(1)+' s':''}`;
  }
  function drawCharts() {
    const first=frames[0]?.elapsed_sec??0,span=Math.max(.1,(frames.at(-1)?.elapsed_sec??0)-first);
    const x=t=>42+(t-first)/span*(Math.max(120,document.getElementById('chart-speed').clientWidth)-54);
    for(const series of SERIES){
      const svg=document.getElementById(series.id);
      const width=Math.max(120,svg.clientWidth),plotWidth=width-54;
      svg.setAttribute('viewBox',`0 0 ${width} 80`);
      if(frames.length<2){svg.innerHTML='<text x="20" y="43" fill="#667085" font-size="13">等待真实状态采样…</text>';continue;}
      const values=frames.map(series.get),finite=values.filter(Number.isFinite);
      if(!finite.length){svg.innerHTML='<text x="20" y="43" fill="#667085" font-size="13">本轮无该量（无目标或未启用）</text>';continue;}
      let min=Math.min(...finite),max=Math.max(...finite);if(max-min<.1){min-=.5;max+=.5;}
      const X=f=>42+(f.elapsed_sec-first)/span*plotWidth,y=v=>64-(v-min)/(max-min)*54;
      const runs=[];let cur=[];
      values.forEach((v,i)=>{if(Number.isFinite(v))cur.push(X(frames[i])+','+y(v));else if(cur.length){runs.push(cur);cur=[];}});
      if(cur.length)runs.push(cur);
      const bands=windows.filter(w=>w.type==='CUT_IN'||w.type==='CUT_OUT').map(w=>`<rect x="${X({elapsed_sec:w.start})}" y="6" width="${Math.max(1,X({elapsed_sec:w.end})-X({elapsed_sec:w.start}))}" height="62" fill="#fde68a" opacity=".45"><title>${w.type} 目标#${w.objectId} ${w.start.toFixed(1)}–${w.end.toFixed(1)} s</title></rect>`).join('');
      const ticks=events.map(e=>`<line x1="${X({elapsed_sec:e.t})}" x2="${X({elapsed_sec:e.t})}" y1="6" y2="68" stroke="${e.color}" stroke-dasharray="2 3"><title>${escape(e.label)}</title></line>`).join('');
      const marker=selected&&frames.includes(selected)&&Number.isFinite(series.get(selected))?`<line x1="${X(selected)}" x2="${X(selected)}" y1="5" y2="69" stroke="#64748b" stroke-dasharray="3 3"/><circle cx="${X(selected)}" cy="${y(series.get(selected))}" r="3" fill="${series.color}" stroke="#fff"/>`:'';
      svg.innerHTML=`<path d="M42 10H${width-12}M42 37H${width-12}M42 64H${width-12}" fill="none" stroke="#e4e7ec"/>${bands}${ticks}<text x="2" y="14" fill="#475467" font-size="11">${max.toFixed(1)}</text><text x="2" y="66" fill="#475467" font-size="11">${min.toFixed(1)}</text>${runs.map(r=>`<polyline points="${r.join(' ')}" fill="none" stroke="${series.color}" stroke-width="1.8" vector-effect="non-scaling-stroke"/>`).join('')}${marker}<text x="42" y="79" fill="#475467" font-size="10">${first.toFixed(1)} s</text><text x="${width-12}" y="79" text-anchor="end" fill="#475467" font-size="10">${frames.at(-1).elapsed_sec.toFixed(1)} s</text>`;
    }
  }
  function inspect(frame) {
    selected=frame;window.simInspectionState=frame;
    ui.placingLead=false;ui.drawingOcc=false;ui.placeFrom=null;drag.active=false;
    if(frame?.ego&&view.follow){const bias=FORWARD_BIAS*canvas.width/view.scale;view.cx=frame.ego.x+bias*Math.cos(frame.ego.theta)+view.offX;view.cy=frame.ego.y+bias*Math.sin(frame.ego.theta)+view.offY;}
    updatePanel();paintState();drawCharts();
  }
  async function loadArchive(){
    if(!managedRun||archiveAttempted)return;archiveAttempted=true;
    try{
      const response=await fetch(`/api/case-runs/${encodeURIComponent(managedRun)}/files/truth.jsonl`);
      if(!response.ok)throw new Error('尚无落盘真值记录');
      const text=await response.text(),unique=new Map();
      for(const line of text.split('\n').filter(line=>line.trim())){
        const record=JSON.parse(line),frame=record.message;
        if(!frame?.ego||!Number.isFinite(frame.elapsed_sec))throw new Error('真值记录格式不完整');
        unique.set(frame.elapsed_sec,frame);
      }
      const stored=[...unique.values()].sort((a,b)=>a.elapsed_sec-b.elapsed_sec);
      if(!stored.length)throw new Error('本轮没有可回放的真值帧');
      frames=stored;archived=true;lastSample=frames.at(-1).elapsed_sec;
      document.getElementById('runtime-live').textContent='返回结束帧';
      timeline.querySelector('p').textContent='本轮落盘世界真值回放 · 播放/倍速/拖帧联动 · 黄带=切入/切出窗口 · 虚线=运行事件 · 不是高频原始消息评测';
      if(trial){
        timeline.querySelector('p').textContent='试运行真值回看 · 仅展示引擎实际记录的事件';
        events=(stored.at(-1).scene_event||[]).map(ev=>({t:ev.elapsed_sec,label:'#'+ev.object_id+' '+ev.kind,color:'#096c61'}));
        inspect(stored.find(f=>f.obstacle?.some(o=>o.id>=1000000))??stored[0]);
        return;
      }
      try{
        const caseResponse=await fetch(`/api/case-runs/${encodeURIComponent(managedRun)}/files/case.json`);
        if(caseResponse.ok){
          const pb=(await caseResponse.json()).library_pbtxt||'';
          windows=[];
          for(const chunk of pb.split(/\bobject\s*{/).slice(1)){
            const objectId=Number((chunk.match(/\bid:\s*(\d+)/)||[])[1]||0);
            let t=0;
            for(const m of chunk.matchAll(/\baction\s*{([^}]*)}/g)){
              const type=(m[1].match(/\btype:\s*(\w+)/)||[])[1]||'';
              const dur=Number((m[1].match(/\bduration_sec:\s*([\d.]+)/)||[])[1]||0);
              windows.push({objectId,type,start:t,end:t+dur});t+=dur;
            }
          }
        }
      }catch{}
      try{
        const eventResponse=await fetch(`/api/case-runs/${encodeURIComponent(managedRun)}/files/events.jsonl`);
        if(eventResponse.ok){
          events=[];
          for(const line of (await eventResponse.text()).split('\n').filter(l=>l.trim())){
            const e=JSON.parse(line);
            if(e.type==='run_started')events.push({t:Number(e.simulation_time??0),label:'正式运行开始',color:'#067647'});
            if(e.type==='run_finished')events.push({t:Number(e.elapsed_sec??0),label:'运行结束 '+e.status,color:'#64748b'});
          }
        }
      }catch{}
      const lastAlive=[...stored].reverse().find(f=>(f.obstacle||[]).some(o=>o.id>=1000000));
      inspect(lastAlive??stored.at(-1));
    }catch(error){timeline.querySelector('p').textContent='记录回放未加载：'+error.message+'；当前仅显示结束快照，请查看原始记录与完整性检查。';}
  }
  window.addEventListener('sim-frame',event=>{
    const state=event.detail,t=state.elapsed_sec,wall=performance.now();
    if(!Number.isFinite(t)||!state.ego)return;
    if(managedRun&&state.run_completed)void loadArchive();
    if(archived){offline=false;lastWall=wall;paintState();return;}
    if(t<lastSample-.01||(lastWall&&wall-lastWall>4000)){frames=[];lastSample=-Infinity;segments=[];start=null;}
    offline=false;lastWall=wall;
    if(t-lastSample>=.095){frames.push(structuredClone(state));lastSample=t;while(frames.length>600||(frames.length>1&&t-frames[0].elapsed_sec>60))frames.shift();}
    paintState();if(wall-lastChart>180){drawCharts();lastChart=wall;}
  });
  window.addEventListener('sim-disconnected',()=>{offline=true;paintState();});
  document.getElementById('runtime-live').onclick=()=>{setPlaying(false);inspect(archived?frames.at(-1):null);};
  document.getElementById('runtime-play').onclick=()=>{
    if(!archived)return;
    if(!playing&&selected&&frames.indexOf(selected)>=frames.length-1)inspect(frames[0]);
    setPlaying(!playing);
  };
  document.getElementById('runtime-rate').onchange=event=>{playRate=Number(event.target.value)||1;};
  document.getElementById('runtime-target-banner').onclick=event=>{
    if(event.target.id!=='runtime-jump-alive')return;
    const alive=[...frames].reverse().find(f=>(f.obstacle||[]).some(o=>o.id>=1000000));
    if(alive){setPlaying(false);inspect(alive);}
  };
  window.addEventListener('keydown',event=>{
    if(event.code!=='Space'||!archived||event.repeat||event.ctrlKey||event.metaKey||event.altKey)return;
    const t=event.target;
    if(t&&t.closest&&t.closest('input,textarea,select,[contenteditable="true"]'))return;
    event.preventDefault();
    document.getElementById('runtime-play').click();
  });
  history.oninput=()=>{const frame=frames[Number(history.value)];if(frame)inspect(frame);};
  for(const id of ['chart-speed','chart-acc','chart-gap','chart-lat'])document.getElementById(id).onclick=event=>{
    if(!frames.length)return;const r=event.currentTarget.getBoundingClientRect();
    const width=event.currentTarget.viewBox.baseVal.width;
    const ratio=Math.max(0,Math.min(1,((event.clientX-r.left)/r.width*width-42)/(width-54)));
    const time=frames[0].elapsed_sec+ratio*(frames.at(-1).elapsed_sec-frames[0].elapsed_sec);
    inspect(frames.reduce((a,b)=>Math.abs(a.elapsed_sec-time)<Math.abs(b.elapsed_sec-time)?a:b));
  };
  function syncPanels(){
    const mobile=matchMedia('(max-width:850px)').matches;
    document.getElementById('toggle-runtime-left').setAttribute('aria-pressed',String(app.classList.contains('runtime-editing')));
    document.getElementById('toggle-runtime-right').setAttribute('aria-pressed',String(mobile?app.classList.contains('runtime-mobile-right-open'):!app.classList.contains('runtime-right-hidden')));
  }
  function showInspector(){app.classList.remove('runtime-right-hidden');if(matchMedia('(max-width:850px)').matches){app.classList.add('runtime-mobile-right-open');app.classList.remove('runtime-mobile-left-open');}syncPanels();resize();}
  window.addEventListener('sim-select-target',showInspector);
  list.onclick=event=>{const button=event.target.closest('[data-target]');if(button){ui.selectedId=Number(button.dataset.target);showInspector();updatePanel();paintState();}};
  for(const [button,cl,mobileCl,other] of [['toggle-runtime-left','runtime-left-hidden','runtime-mobile-left-open','runtime-mobile-right-open'],['toggle-runtime-right','runtime-right-hidden','runtime-mobile-right-open','runtime-mobile-left-open']])document.getElementById(button).onclick=()=>{
    if(button==='toggle-runtime-left'){
      app.classList.toggle('runtime-editing');
      app.classList.toggle('runtime-mobile-left-open',app.classList.contains('runtime-editing'));
      app.classList.remove('runtime-mobile-right-open');
      syncPanels();paintState();resize();return;
    }
    if(matchMedia('(max-width:850px)').matches){app.classList.toggle(mobileCl);app.classList.remove(other);}else app.classList.toggle(cl);
    syncPanels();resize();
  };
  window.addEventListener('resize',syncPanels);syncPanels();
  document.getElementById('runtime-details').onclick=()=>{app.classList.toggle('telemetry-open');resize();};
  tools.onclick=event=>{
    const tool=event.target.closest('[data-tool]')?.dataset.tool;
    if(tool==='zoom-in')view.scale=Math.min(100,view.scale*1.25);
    if(tool==='zoom-out')view.scale=Math.max(.25,view.scale/1.25);
    if(tool==='center'){view.follow=true;view.offX=0;view.offY=0;view.rot=0;const ego=displayState()?.ego;if(ego){view.cx=ego.x;view.cy=ego.y;}}
    if(tool==='measure'){measuring=!measuring;start=null;tools.querySelector('[data-tool="measure"]').setAttribute('aria-pressed',String(measuring));}
    if(tool==='clear-measure'){segments=[];start=null;}
  };
  canvas.addEventListener('mousedown',event=>{if(measuring){event.preventDefault();event.stopImmediatePropagation();if(event.button!==0)return;const p=mousePos(event),w=toWorld(p.x,p.y);if(start){segments.push([start,w]);start=null;}else start=w;}},true);
  canvas.addEventListener('mousemove',event=>{const p=mousePos(event);hover=toWorld(p.x,p.y);hint.textContent=measuring?'测距：点选两点，长度以当前地图坐标计算':`local x ${hover.x.toFixed(2)} m · y ${hover.y.toFixed(2)} m`;});
  window.sceneWorkbench={
    live(){inspect(null);},
    drawGrid(context){
      if(!document.getElementById('runtime-grid').checked)return;
      const corners=[[0,0],[canvas.width,0],[0,canvas.height],[canvas.width,canvas.height]].map(([x,y])=>toWorld(x,y));
      const minX=Math.min(...corners.map(p=>p.x)),maxX=Math.max(...corners.map(p=>p.x)),minY=Math.min(...corners.map(p=>p.y)),maxY=Math.max(...corners.map(p=>p.y));
      const step=view.scale>5?10:view.scale>1?20:100;
      context.save();context.strokeStyle='#dce3ed';context.lineWidth=.7*devicePixelRatio;
      for(let x=Math.ceil(minX/step)*step,count=0;x<maxX&&count<250;x+=step,count++){const a=toScreen(x,minY),b=toScreen(x,maxY);context.beginPath();context.moveTo(a.x,a.y);context.lineTo(b.x,b.y);context.stroke();}
      for(let y=Math.ceil(minY/step)*step,count=0;y<maxY&&count<250;y+=step,count++){const a=toScreen(minX,y),b=toScreen(maxX,y);context.beginPath();context.moveTo(a.x,a.y);context.lineTo(b.x,b.y);context.stroke();}
      context.restore();
    },
    drawOverlay(context){
      context.save();context.strokeStyle='#344054';context.fillStyle='#344054';context.lineWidth=1.4*devicePixelRatio;context.font=`${11*devicePixelRatio}px system-ui`;
      const lines=[...segments];if(start&&hover)lines.push([start,hover]);
      for(const [a,b] of lines){const p=toScreen(a.x,a.y),q=toScreen(b.x,b.y);context.beginPath();context.moveTo(p.x,p.y);context.lineTo(q.x,q.y);context.stroke();context.fillText(Math.hypot(b.x-a.x,b.y-a.y).toFixed(2)+' m',(p.x+q.x)/2,(p.y+q.y)/2-8);}
      context.restore();
    }
  };
  new ResizeObserver(()=>resize()).observe(stage);
  paintState();drawCharts();
})();
