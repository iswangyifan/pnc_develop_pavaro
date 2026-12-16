'use strict';
const $=id=>document.getElementById(id);
const {FMEA_TEMPLATES:templates,defaultTemplateParams,buildSceneFromTemplate,buildStoryboard,simulateVirtualScene,objectActions,buildLeadPreview,sampleLeadPreview,storyboardEventTimes}=Engine;
const {keyActionTimes,nextKeyTime}=QuickStartUtils;
const blue='#3777ff',orange='#f29428',green='#06a88f';
const groups=['全部','车辆交互','编队领航','道路与障碍物'];
const cards=[
 [2,1,'左侧邻车切入，或保持邻道做对照','PLNTC-09-011-02 913 914'],
 [7,2,'设置前后车间距、降速与恢复时刻'],
 [3,1,'模拟前车制动，调整减速度和目标速度'],
 [0,2,'改变领航车所在车道与前后车间隙'],
 [1,2,'编排领航换道和侧后车汇入的先后关系'],
 [4,3,'布置锥桶，选择借道方向与相邻车辆'],
 [5,3,'用锥桶限定通道净宽'],
 [6,1,'模拟并排行驶、侧向靠近与驶离'],
 [8,3,'设置匝道等待和汇入时间'],
 [9,1,'前车变道后露出静止障碍物'],
 [10,3,'调整前方障碍物的距离和偏移'],
 [11,3,'设置行人横穿时机与速度'],
 [12,1,'组合前方慢车和邻车切入']
].map(([i,g,hint,keywords=''])=>({...templates[i],i,g,hint,keywords}));
function vehicle(x,y,c,truck=false,scale=1,angle=0,opacity=1){
  return `<g transform="translate(${x} ${y}) rotate(${angle}) scale(${scale} ${truck?scale*.72:scale})" opacity="${opacity}">
  <rect x="-21" y="-8" width="43" height="19" rx="5" fill="#102439" opacity=".32"/>
  <rect x="-21" y="-9" width="42" height="18" rx="4" fill="${c}" stroke="#fff" stroke-width="1.4"/>
  <path d="M-15 -7h26l5 2V5l-5 2h-26l-3-2V-5Z" fill="#20344d"/>
  <rect x="${truck?-20:-11}" y="-7" width="${truck?28:18}" height="14" rx="2" fill="${truck?'#e1ecfa':c}"/>
  <path d="M-16 -5h20M-16 5h20" stroke="#fff" opacity=".32"/>
  <path d="M19 -6v4m0 4v4" stroke="#ffffd0" stroke-width="2.5"/></g>`;
}
function mini(i){
  const paths=['M185 69C224 69 213 32 267 32','M83 105Q153 105 199 69','M139 32C194 32 189 69 251 69','M150 69H254','M83 69C143 69 100 32 168 32H289','M93 69H295','M145 32L267 47','M92 69H236','M147 126Q182 69 284 69','M153 69C208 69 195 32 274 32','','M207 19V119','M119 32C189 32 162 69 228 69'];
  const path=paths[i],color=[0,4,5,7].includes(i)?'#66e1d2':'#ffbe66';
  let shape=vehicle(63,69,blue,true,1.15);
  if([0,1,2,4,6,7,12].includes(i))shape+=vehicle(i===0?180:303,69,green,true,1.14);
  if([2,6,12].includes(i))shape+=vehicle(i===12?118:139,32,orange);
  if([0,1].includes(i))shape+=vehicle(i===0?103:85,i===0?32:105,orange);
  if([3,9,10,12].includes(i))shape+=vehicle([3,9].includes(i)?153:258,69,orange);
  if(i===3)shape+='<path d="M240 59v20m7-20v20" stroke="#ff897d" stroke-width="4"/>';
  if(i===11)shape+='<circle cx="207" cy="23" r="9" fill="#ffb449" stroke="white" stroke-width="2"/>';
  if(i===8)shape+=vehicle(161,109,orange,false,.9,-32);
  if(i===4||i===5)for(let j=0;j<6;j++)for(const y of i===4?[69]:[46+j*2,92-j*2])shape+=`<circle cx="${158+j*22}" cy="${y}" r="6" fill="#fa8829" stroke="white" stroke-width="2"/>`;
  return `<svg viewBox="0 0 360 138" aria-hidden="true">
  <rect width="360" height="138" fill="#d2dfdd"/><rect y="11" width="360" height="116" fill="#46576a"/>
  <path d="M0 14H360M0 124H360" stroke="#fffbdb" stroke-width="2"/>
  <path d="M0 51H360M0 87H360" stroke="#dce5ef" stroke-width="1.6" stroke-dasharray="19 15"/>
  ${i===8?'<path d="M116 146Q157 87 234 87" fill="none" stroke="#45576a" stroke-width="35"/>':''}
  <path d="M32 32h18l-6-5m6 5-6 5m256 68h18l-6-5m6 5-6 5" stroke="#97a9b8" fill="none"/>
  ${path?`<defs><marker id="ar${i}" markerWidth="5" markerHeight="5" refX="4" refY="2.5" orient="auto"><path d="M0 0L5 2.5 0 5Z" fill="${color}"/></marker></defs><path d="${path}" fill="none" stroke="${color}" stroke-width="3" stroke-dasharray="6 3" marker-end="url(#ar${i})"/>`:''}${shape}</svg>`;
}
let lastSent='';
window.addEventListener('message',event=>{
  if(event.origin!==location.origin||event.source!==parent)return;
  if(event.data?.type==='quick-show'){
    const draft=event.data.draft;
    if(!draft){
      if(lastSent&&template)$('save').textContent='专业编辑已保留 · 此处显示快速草稿';
      return;
    }
    const next=cards.find(c=>c.id===draft.id);
    if(!next||JSON.stringify(draft)===lastSent)return;
    // 专业侧仅回传仍可用模板表达的参数。手工编辑的动作链不会被重新生成。
    if(template&&(!valid||JSON.stringify({id:template.id,params})!==lastSent))return;
    template=next;
    params=draft.params;
    lastSent=JSON.stringify(draft);
    history.replaceState(null,'','#'+template.id);
    $('home').hidden=true;$('edit').hidden=false;$('title').textContent=template.name+' · '+template.fmeaTag;
    form();update();
    parent.postMessage({type:'quick-route',id:template.id},location.origin);
    return;
  }
  if(event.data?.type!=='quick-hide')return;
  pause();$('dialog').close();
  if(!event.data.transfer||!template||!valid)return;
  const draft={id:template.id,params};
  const key=JSON.stringify(draft);
  if(key===lastSent)return;
  parent.postMessage({type:'quick-draft',draft},location.origin);
  lastSent=key;
});
document.addEventListener('click',event=>{
  const a=event.target.closest('a[href^="/?panel="]');
  if(!a||window===parent)return;
  event.preventDefault();
  parent.postMessage({type:'quick-switch',panel:new URL(a.href).searchParams.get('panel')},location.origin);
});
$('map').addEventListener('click',e=>{
  if(e.target.closest('g[data-car]')&&parent!==window)parent.postMessage({type:'quick-switch',panel:'virtual-scene'},location.origin);
});
let group=0,template,params,scene,env,board,lead,keyTimes=[],t=0,zoom=1,playing=false,last=0,frame,valid=false;
const storage='pnc.quick.v2.';
function drafts(){try{return JSON.parse(localStorage.getItem(storage+'drafts')||'{}')}catch{return {}}}
function library(){
  const q=$('search').value.toLowerCase().trim();
  const items=cards.filter(c=>(!group||group===c.g)&&[c.name,c.fmeaTag,c.description,c.keywords,c.hint].join(' ').toLowerCase().includes(q));
  $('tabs').innerHTML=groups.map((g,i)=>`<button aria-pressed="${group===i}" data-group="${i}">${g}</button>`).join('')+`<small>${items.length} 个模板</small>`;
  $('cards').innerHTML=items.map(c=>`<button class="card" data-id="${c.id}">${mini(c.i)}<div class="caption"><strong>${c.name}</strong><i>${c.fmeaTag}</i><b>→</b></div><p>${c.hint}</p></button>`).join('')||'<p>没有匹配项，试试“切入”或“跟车”。</p>';
  const recent=Object.keys(drafts()).reverse().map(id=>cards.find(c=>c.id===id)).filter(Boolean).slice(0,4);
  $('recent').innerHTML=recent.length?'继续上次'+recent.map(c=>`<a href="#${c.id}">${c.name} →</a>`).join(''):'';
}
$('tabs').onclick=e=>{if(e.target.dataset.group){group=+e.target.dataset.group;library()}};
$('search').oninput=()=>{group=0;library()};
$('cards').onclick=e=>{const card=e.target.closest('button');if(card)location.hash=card.dataset.id};
function shown(k){
  if(params.lead_enabled===false&&['lead_gap_m','lead_speed_kph','platoon_speed_kph'].includes(k))return false;
  if(['lead_slow_at_sec','lead_slow_speed_kph','lead_recovery_enabled'].includes(k))return params.lead_speed_change_enabled;
  if(k==='lead_recovery_at_sec')return params.lead_speed_change_enabled&&params.lead_recovery_enabled;
  if(k==='post_cut_in_speed_kph')return params.behavior_mode==='cut_in';
  if(k==='cut_in_start_sec'||k==='cut_in_duration_sec')return params.behavior_mode!=='keep_lane';
  if(k==='neighbor_speed_kph')return params.neighbor_vehicle_count!=='0';
  if(k==='front_vehicle_speed_kph')return params.front_vehicle_enabled;
  if(k==='drift_angle_deg')return params.interaction_mode==='slow_drift_away';
  if(k==='static_distance_m')return params.reveal_static_enabled;
  return true;
}
function field(d){
  const v=params[d.key],key='data-key="'+d.key+'"';
  let label=d.label;
  if(params.behavior_mode==='drift_away')label=label.replace('切入','驶离');
  let input=d.kind==='select'?`<select ${key}>${d.options.map(o=>`<option value="${o.value}" ${v===o.value?'selected':''}>${o.label}</option>`).join('')}</select>`:d.kind==='boolean'?`<input type="checkbox" ${key} ${v?'checked':''}>`:`<span><input type="number" ${key} value="${Number(v)}" min="${d.min}" max="${d.max}" step="${d.step}" required>${d.unit||''}</span>`;
  return `<label>${label}${input}</label>`;
}
function form(){
  const opened=$('form').querySelector('details')?.open;
  const fields=template.parameters.filter(d=>shown(d.key));
  const part=(title,filter)=>{const list=fields.filter(d=>!d.advanced&&filter(d.key));return list.length?'<h3>'+title+'</h3>'+list.map(field).join(''):''};
  const fleet=k=>k.startsWith('lead_')||k.startsWith('platoon_');
  $('form').innerHTML=part('自车',k=>k==='ego_speed_kph')+part('编队领航',fleet)+part('场景动作',k=>!fleet(k)&&k!=='ego_speed_kph')+`<details ${opened?'open':''}><summary>更多设置 · 道路与时长</summary>${fields.filter(d=>d.advanced).map(field).join('')}</details>`;
}
$('form').oninput=e=>{
  const el=e.target,k=el.dataset.key;
  params[k]=el.type==='checkbox'?el.checked:el.type==='number'?el.valueAsNumber:el.value;
  if(el.type!=='number')form();
  update();
};
function update(){
  pause();valid=false;t=0;
  try{
    const bad=$('form').querySelector(':invalid');
    if(bad)throw Error(template.parameters.find(d=>d.key===bad.dataset.key).label+' 请输入 '+bad.min+' 至 '+bad.max+' 之间的有效值，步长 '+bad.step);
    const data=buildSceneFromTemplate(template.id,params);
    scene=data.scene;env=data.environmentPatch;
    board=buildStoryboard(scene,env.ego_speed_mps);
    lead=env.lead_enabled?buildLeadPreview(env,env.lead_actions,storyboardEventTimes(board,scene),{allowUnresolved:true}):null;
    keyTimes=keyActionTimes(board,lead,env.duration_sec);
    $('summary').textContent=data.summary;
    $('road').textContent=env.road==='ramp'?'匝道 · 局部直道示意':env.lane_count+' 车道 · '+env.lane_width_m+' m';
    $('seek').max=env.duration_sec;
    $('error').textContent='';
    tracks();valid=true;draw();
    try{
      const saved=drafts();delete saved[template.id];saved[template.id]=params;
      localStorage.setItem(storage+'drafts',JSON.stringify(saved));$('save').textContent='已存本地 · 每模板一份草稿';
    }catch{$('save').textContent='浏览器未保存'}
  }catch(err){valid=false;keyTimes=[];$('save').textContent='未保存';$('error').textContent=err.message;$('map').innerHTML=$('tracks').innerHTML='';$('summary').textContent='修正下方参数后恢复预览。'}
  for(const id of ['play','run','seek'])$(id).disabled=!valid;
  updateJumpKey();
}
function tracks(){
  function strip(name,blocks,kind=''){
    return '<div class="track"><span>'+name+'</span><div>'+blocks.filter(b=>b.at<env.duration_sec).map(b=>{
      const label=b.label+' · '+Number(b.at.toFixed(2))+' s';
      return `<button class="${kind}" data-t="${b.at}" title="${label}" style="left:${100*b.at/env.duration_sec}%;width:${100*(Math.min(b.end,env.duration_sec)-b.at)/env.duration_sec}%">${label}</button>`;
    }).join('')+'</div></div>';
  }
  let html=strip('自车',[{at:0,end:env.duration_sec,label:'匀速参照 '+params.ego_speed_kph+' km/h'}],'ego');
  if(lead)html+=strip('领航车',lead.sections,'lead');
  for(const row of board.rows){
    const actions=objectActions(scene.objects.find(o=>o.id===row.objectId));
    html+=strip('目标 '+row.objectId,row.clips.map(c=>({at:c.start,end:c.end,label:actions[c.index]?.name||({wait:'等待',coast:'滑行',absent:'待生成'}[c.kind]||'行驶')})));
  }
  $('tracks').innerHTML=html;
}
function draw(){
  if(!valid)return;
  $('time').textContent=t.toFixed(2)+' / '+env.duration_sec+' s';$('seek').value=t;
  updateJumpKey();
  $('tracks').style.setProperty('--at',100*t/env.duration_sec+'%');
  const lane=env.lane_width_m,n=env.lane_count;
  const base=[0,...scene.objects.map(o=>o.x_m),lead?env.lead_gap_m:0];
  const min=Math.min(...base)-20,max=Math.max(...base)+20;
  const scale=Math.min(12,1100/(max-min),255/(n*lane))*zoom;
  const ox=550-(min+max)*scale/2,oy=200+((n+1)/2-env.ego_lane)*lane*scale;
  const X=x=>ox+x*scale,Y=y=>oy-y*scale,top=200-n*lane*scale/2,h=n*lane*scale;
  let html=`<rect x="0" width="1100" y="${top-8}" height="${h+16}" fill="#bccac9"/><rect width="1100" height="${h}" y="${top}" fill="#405166"/>`;
  for(let i=0;i<=n;i++)html+=`<path d="M0 ${top+i*lane*scale}h1100" stroke="#f3f7ff" stroke-width="2" stroke-dasharray="${i&&i<n?'28 40':'none'}" stroke-dashoffset="${t*env.ego_speed_mps*scale}"/>`;
  for(let i=-40;i<65;i++){
    const x=X(i*10);
    if(x<18||x>1082||scale<5&&i%2)continue;
    html+=`<path d="M${x} ${top+h+3}v7" stroke="#607a88"/><text x="${x}" y="${top+h+27}" text-anchor="middle" fill="#466071" font-size="13">${i*10} m</text>`;
  }
  const poses=at=>{
    const a=simulateVirtualScene(scene,env.ego_speed_mps,at).objects.map((o,i)=>({...o,type:scene.objects[i].type,color:orange,name:'#'+o.id}));
    if(lead)a.push({...sampleLeadPreview(lead,at),alive:true,color:green,name:'领航车'});
    return a;
  };
  const now=poses(t),future=[];
  if($('ghost').checked)for(let j=0;j<=24&&t+j/4<=env.duration_sec;j++)future.push(poses(t+j/4));
  const tag=(x,y,label,c)=>`<text x="${x}" y="${y}" text-anchor="middle" font-size="15" font-weight="650" stroke="#fff" stroke-width="4" paint-order="stroke" fill="${c}">${label}</text>`;
  function box(o,ghost=false){
    const x=X(o.x),y=Y(o.y),truck=o.color!==orange;
    if(o.type===3||o.type===5)return `<circle cx="${x}" cy="${y}" r="6" fill="${o.color}" stroke="white" stroke-width="2" opacity="${ghost?.4:1}"/>`;
    return vehicle(x,y,o.color,truck,Math.max(.42,scale*(truck?8:o.length||4.5)/42),-o.heading*180/Math.PI,ghost?.32:1);
  }
  now.forEach((o,i)=>{
    let d='',pen=false;
    future.forEach((all,j)=>{
      const a=all[i];
      if(a.alive){
        d+=(pen?'L':'M')+X(a.x)+' '+Y(a.y)+' ';
        if(j&&j%12===0&&Math.hypot(a.x-o.x,a.y-o.y)>4)html+=box(a,true)+tag(X(a.x),Y(a.y)+24,'+'+j/4+' s','#344963');
      }
      pen=a.alive;
    });
    html+=`<path d="${d}" fill="none" stroke="${o.color}" stroke-width="3" stroke-dasharray="6 4"/>`;
  });
  for(const o of [{alive:true,x:0,y:0,heading:0,name:'自车',color:blue,speed:env.ego_speed_mps},...now]){
    if(!o.alive)continue;
    html+='<g data-car style="cursor:pointer"><title>进入专业编排</title>'+box(o)+'</g>';
    if(o.type!==3)html+=tag(X(o.x),Y(o.y)-Math.max(18,scale*2.7),o.name+' · '+Math.round(o.speed*3.6)+' km/h',o.color===blue?'#1751bb':o.color===green?'#007768':'#aa5300');
  }
  $('map').innerHTML=html;
}
function updateJumpKey(){
  const next=valid?nextKeyTime(keyTimes,t):undefined;
  $('jumpKey').disabled=!Number.isFinite(next);
  const hint=Number.isFinite(next)?'跳至关键动作 ('+next.toFixed(1)+' s)':'当前场景无 t > 0 的关键动作';
  $('jumpKey').textContent=Number.isFinite(next)?hint:'跳至关键动作';
  $('jumpKey').title=hint+'（K，连续点击循环）';
}
function pause(){playing=false;cancelAnimationFrame(frame);$('play').textContent='▶ 播放预览'}
function seekTo(at){
  if(!valid)return;
  pause();t=Math.max(0,Math.min(env.duration_sec,at));draw();
}
function tick(stamp){
  if(!playing)return;
  t=Math.min(env.duration_sec,t+(stamp-last)*Number($('rate').value)/1000);last=stamp;draw();
  if(t>=env.duration_sec)pause();else frame=requestAnimationFrame(tick);
}
function togglePlay(){
  if(!valid)return;
  if(playing)return pause();
  if(t>=env.duration_sec)t=0;
  playing=true;$('play').textContent='Ⅱ 暂停';last=performance.now();frame=requestAnimationFrame(tick);
}
$('play').onclick=togglePlay;
$('tracks').onclick=e=>{
  const block=e.target.closest('[data-t]');
  if(block&&$('tracks').contains(block)){seekTo(Number(block.dataset.t));return;}
  const rail=e.target.closest('.track>div');
  if(!rail)return;
  const rect=rail.getBoundingClientRect();
  if(rect.width>0)seekTo((e.clientX-rect.left)/rect.width*env.duration_sec);
};
$('jumpKey').onclick=()=>{const next=nextKeyTime(keyTimes,t);if(Number.isFinite(next))seekTo(next)};
$('seek').oninput=e=>seekTo(Number(e.target.value));
$('start').onclick=()=>seekTo(0);
$('ghost').onchange=draw;
$('fit').onclick=()=>{zoom=1;draw()};
$('in').onclick=()=>{zoom=Math.min(3,zoom*1.2);draw()};
$('out').onclick=()=>{zoom=Math.max(.2,zoom/1.2);draw()};
$('reset').onclick=()=>{if(confirm('恢复本模板默认参数？当前本地草稿会被替换。')){params=defaultTemplateParams(template.id);form();update()}};
const content=$('content'), dialog=$('dialog');
const states={preparing:'准备环境',running:'正在运行',finalizing:'整理证据',completed:'执行完成',stopped:'已停止',incomplete:'证据不完整',failed:'执行失败',interrupted:'运行中断'};
const active=job=>['preparing','running','finalizing','stopping'].includes(job.status);
let submitting=false, latestId='', timer, view=0;
try{latestId=sessionStorage.getItem('quick-last-run')||''}catch{}
$('latest').hidden=!latestId;

async function request(path,body){
  const res=await fetch('/api/'+path,body===undefined?{}:{
    method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)
  });
  if(path==='case-quick-defaults'&&res.status===404)throw Error('当前服务仍是预览版，需启动闭环运行服务');
  const data=await res.json();
  if(!res.ok||data.ok===false)throw Error(data.message||'任务服务请求失败');
  return data;
}
function show(html){
  clearTimeout(timer);
  content.innerHTML=html;
  if(!dialog.open)dialog.showModal();
  return ++view;
}
const records='<a href="/?panel=case-runs">查看运行记录 →</a>';
function evidenceLine(parent,text,className=''){
  const line=document.createElement('p');line.textContent=text;line.className=className;parent.append(line);return line;
}
function showTopicObservation(job,data){
  const result=$('bagObservation');result.replaceChildren();result.hidden=false;
  const counts=data.counts??{};
  evidenceLine(result,'三通道帧数 · 预测 '+(counts.prediction??0)+' · 普通障碍物 '+(counts.obstacles??0)+' · 安全障碍物 '+(counts.safety_related_obstacles??0));
  const targets=Object.entries(data.targets??{}).filter(([id])=>id!=='0');
  const abnormal=targets.filter(([,item])=>item.only>0||item.missing_normal>0);
  for(const [id,item] of targets)evidenceLine(result,'目标 #'+id+' · only='+(item.only??0)+' · missing_normal='+(item.missing_normal??0)+' · missing_safety='+(item.missing_safety??0),item.only||item.missing_normal?'warning':'');
  if(!targets.length){
    const expected=job.scene_check?.targets?.length??0;
    evidenceLine(result,expected?'异常：ebag 中未核对到普通目标 ID':'三通道核对完成；本任务未观测到普通目标',expected?'warning':'success');
  }else evidenceLine(result,abnormal.length?'异常：存在预测轨迹与障碍物通道缺失，请检查上方目标':'普通目标核对正常：only=0、missing_normal=0',abnormal.length?'warning':'success');
}
function showEvidenceSummary(job){
  const summary=$('evidenceSummary');summary.replaceChildren();summary.hidden=false;
  const check=job.scene_check;
  if(check){
    const targets=check.targets??[];
    evidenceLine(summary,'场景抽样 '+(check.samples??0)+' 帧 · 普通目标 '+targets.length+' 个'+(targets.length?'（ID '+targets.join('、')+'）':''));
    evidenceLine(summary,'领航车抽样 '+(check.lead_samples??0)+' 帧 · 已下发动作 '+(check.commands??0)+' 个');
    if(check.untriggered_lead_actions?.count>0){
      const reasons=(check.untriggered_lead_actions.items??[]).map(item=>'#'+(item.action_index+1)+' '+item.reason).join('；');
      evidenceLine(summary,'未触发领航动作 '+check.untriggered_lead_actions.count+' 个 · '+reasons,'warning');
    }
  }else evidenceLine(summary,'场景抽样：本任务暂无观测摘要','warning');
  evidenceLine(summary,'执行完成仅表示仿真与录包状态，不代表算法 PASS，算法表现由算法团队评判','boundary');
  if(job.ebag?.status==='ready'){
    const button=document.createElement('button');button.id='checkBag';button.className='bag-check';button.textContent='核对 ebag 通道';
    const result=document.createElement('div');result.id='bagObservation';result.className='bag-observation';result.hidden=true;result.setAttribute('aria-live','polite');
    summary.append(button,result);
    button.onclick=async()=>{
      const token=view;
      button.disabled=true;button.textContent='正在核对…';result.hidden=false;result.replaceChildren();
      evidenceLine(result,'正在读取三通道，请稍候…');
      try{
        const data=await request('case-runs/'+encodeURIComponent(job.id)+'/topic-observations');
        if(token!==view||!dialog.open)return;
        showTopicObservation(job,data);button.textContent='重新核对 ebag 通道';
      }catch(err){
        if(token!==view||!dialog.open)return;
        result.replaceChildren();evidenceLine(result,'核对失败：'+err.message,'warning');button.textContent='重试核对 ebag 通道';
      }finally{button.disabled=false}
    };
  }
}
function showTask(job){
  const token=show(`<h2></h2><p id="runName"></p><progress></progress>
    <p id="elapsed"></p><div id="evidenceSummary" class="evidence-summary" hidden></div><div id="evidence"></div><p id="issue" role="alert"></p>
    <div id="actions"></div>${records}`);
  content.querySelector('h2').textContent=job.stop_requested&&active(job)?'正在停止':states[job.status]||job.status;
  $('runName').textContent=(job.trial?'试运行':'正式运行')+' · '+job.name+' · '+job.id.slice(0,8);
  const progress=content.querySelector('progress');
  progress.max=job.requested_duration_sec;
  progress.value=job.elapsed_sec;
  $('elapsed').textContent=Number(job.elapsed_sec).toFixed(1)+' / '+progress.max+' s';
  $('issue').textContent=[job.error,job.cleanup_error,job.data_error,job.ebag?.error,...(job.data_checks?.errors||[])].filter(Boolean).join(' · ');
  $('evidenceSummary').hidden=true;$('evidenceSummary').replaceChildren();
  if(!active(job)&&(!job.trial||job.status==='completed'))showEvidenceSummary(job);
  if(!active(job)&&job.ebag?.status==='ready'){
    for(const file of job.ebag.files){
      const a=document.createElement('a');
      a.href='/api/case-runs/'+job.id+'/files/'+encodeURIComponent(file.name);
      a.textContent='下载 ebag · '+(file.size_bytes/1048576).toFixed(2)+' MB';
      a.className='primary';a.download=file.name;
      $('evidence').append(a);
    }
    if(job.status==='completed'){
      const a=document.createElement('a');a.href='/api/case-runs/'+encodeURIComponent(job.id)+'/delivery-bundle';
      a.textContent='📦 导出交付包';a.className='primary delivery-link';a.download='';
      $('evidence').append(a);
    }
  }else $('evidence').textContent=job.trial?'试运行不录制 ebag':active(job)?'任务结束并封包后可下载 ebag':'暂无可下载的 ebag';
  if(active(job)){
    if(!job.stop_requested&&job.status!=='finalizing'){
      $('actions').innerHTML='<button>停止任务</button>';
      $('actions').firstChild.onclick=async e=>{
        if(!confirm('停止本次任务并收尾？'))return;
        clearTimeout(timer);
        e.target.disabled=true;
        await refreshTask(++view,true);
      };
    }
    timer=setTimeout(()=>refreshTask(token),1200);
  }else if(job.files?.includes('truth.jsonl')){
    const a=document.createElement('a');
    a.href=job.monitor_url;a.target='_blank';a.rel='noopener';a.textContent='打开回放 ↗';
    $('actions').append(a);
  }
}
async function refreshTask(token,stop=false){
  if(token!==view||!dialog.open)return;
  try{
    const path='case-runs/'+encodeURIComponent(latestId);
    const job=stop?(await request(path+'/stop',{})).run:await request(path);
    if(token===view&&dialog.open)showTask(job);
  }catch(err){
    if(token!==view||!dialog.open)return;
    show('<h2>无法更新任务</h2><p id="issue"></p><button id="retry">重新查询</button>'+records);
    $('issue').textContent=err.message;
    $('retry').onclick=$('latest').onclick;
  }
}
$('latest').onclick=()=>{pause();refreshTask(show('<h2>正在查询最近任务…</h2>'))};
$('run').onclick=()=>{
  if(!valid||submitting)return;
  pause();
  const token=show(`<h2>运行 PNC 闭环</h2>
    <p>${template.name} · ${env.duration_sec} 秒 · ${scene.objects.length} 个目标 · ${lead?'含领航车':'无领航车'}</p>
    <label><input name="mode" type="radio" checked> 正式运行 · 录制并下载 ebag</label>
    <label><input name="mode" type="radio"> 试运行 · 仅保留回放</label>
    <p>使用当前快速草稿，独立冷启动。专业编排中的额外修改不参与本次运行。</p>
    <p id="issue" role="alert"></p>
    <button id="submitRun" class="primary">确认并启动</button>${records}`);
  $('submitRun').onclick=async()=>{
    if(submitting||!valid)return;
    const record=content.querySelector('input').checked;
    submitting=true;
    $('submitRun').disabled=true;
    $('submitRun').textContent='正在提交…';
    content.querySelectorAll('input').forEach(el=>el.disabled=true);
    try{
      const defaults=await request('case-quick-defaults');
      if(token!==view||!dialog.open)return;
      const snapshot=Engine.quickSnapshot({scene,environmentPatch:env},defaults,record,template.name);
      const {run}=await request(record?'case-runs':'case-trials',snapshot);
      latestId=run.id;
      try{sessionStorage.setItem('quick-last-run',latestId)}catch{}
      $('latest').hidden=false;
      if(token===view&&dialog.open)showTask(run);
    }catch(err){
      if(token!==view||!dialog.open)return;
      $('issue').textContent=err.message+'。请先查看运行记录，确认任务状态。';
      $('submitRun').disabled=false;
      $('submitRun').textContent='重新提交';
      content.querySelectorAll('input').forEach(el=>el.disabled=false);
    }finally{submitting=false}
  };
};
function showGuide(){
  pause();show(`<h2>4 步拿 ebag 指南</h2>
    <ol class="guide-steps"><li>选 FMEA 模板</li><li>左侧改业务参数并看预览</li><li>点「运行 PNC →」选择正式录包或试运行</li><li>核对摘要后下载 ebag 或导出交付包</li></ol>
    <h3>常用快捷键</h3><table class="shortcut-table"><tbody>
    <tr><td><kbd>Space</kbd></td><td>播放 / 暂停预览</td></tr><tr><td><kbd>Home</kbd></td><td>回到起点</td></tr>
    <tr><td><kbd>K</kbd></td><td>跳至关键动作</td></tr><tr><td><kbd>?</kbd></td><td>打开本指南</td></tr><tr><td><kbd>Esc</kbd></td><td>关闭弹窗</td></tr>
    </tbody></table><p>输入框、下拉框和可编辑区域聚焦时，快捷键不会拦截输入。</p>`);
}
document.querySelectorAll('[data-guide]').forEach(button=>button.onclick=showGuide);
document.addEventListener('keydown',event=>{
  if(event.defaultPrevented||event.repeat||event.ctrlKey||event.metaKey||event.altKey)return;
  if(event.target?.closest?.('input,textarea,select,[contenteditable]'))return;
  if(event.key==='Escape'){
    if(dialog.open){event.preventDefault();dialog.close();}
    return;
  }
  if(event.key==='?'||event.key==='/'&&event.shiftKey){event.preventDefault();showGuide();return;}
  if($('edit').hidden||dialog.open)return;
  if(event.code==='Space'){event.preventDefault();togglePlay();}
  else if(event.key==='Home'){event.preventDefault();seekTo(0);}
  else if(event.key.toLowerCase()==='k'){event.preventDefault();$('jumpKey').click();}
});
function route(){
  pause();$('dialog').close();
  template=cards.find(c=>c.id===location.hash.slice(1));
  $('edit').hidden=!template;$('home').hidden=!!template;
  if(!template)library();
  else{
    params={...defaultTemplateParams(template.id),...drafts()[template.id]};
    $('title').textContent=template.name+' · '+template.fmeaTag;
    $('form').innerHTML='';zoom=1;form();update();
    document.querySelector('aside').scrollTop=0;
  }
  if(parent!==window)parent.postMessage({type:'quick-route',id:template?.id},location.origin);
  window.scrollTo(0,0);
}
window.onhashchange=route;route();
