import {useEffect,useLayoutEffect,useRef,useState} from 'react';
import {createPortal} from 'react-dom';
import {objectActions,type VirtualSceneConfig,type VirtualSceneObjectConfig as Target} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import type {Environment} from './CaseExecution';
import {formatKph} from './EgoInspector';
import {roadSummaryText} from './RoadInspector';
import {findInvalidLeadActionDependencies} from './lead-actions.mjs';

const TARGET_COLORS=['#b45309','#0e7490','#7e22ce','#be185d','#15803d'];

function duplicate(source:Target,objects:Target[]){
  const copy=structuredClone(source);
  copy.id=Math.max(0,...objects.map(o=>o.id))+1;
  copy.x_m+=Math.max(10,Math.ceil(copy.length+3));
  const triggers=[copy.circle_trigger,...copy.actions.map(a=>a.trigger),...(copy.action_lines??[]).flatMap(l=>l.actions.map(a=>a.trigger))];
  for(const t of triggers)if(t){
    for(const key of ['after_object_id','subject_object_id','follow_object_id','spawn_object_id'] as const)
      if(t[key]===source.id)t[key]=copy.id;
  }
  return copy;
}

export function sceneWarnings(objects:Target[],e:Environment){
  const notes:string[]=[];
  if(!objects.length&&!e.lead_enabled)notes.push('场景中只有自车');
  if(e.lead_actions?.some(a=>(a.at??0)>e.duration_sec-.5))notes.push('领航调速超出运行时间，请调整时长');
  for(const item of findInvalidLeadActionDependencies(e.lead_actions,{objects}))notes.push(item.reason);
  const initial=objects.filter(o=>o.circle_trigger?.effect!=='SPAWN');
  for(const [i,o] of initial.entries()){
    const lane=e.ego_lane+o.y_m/e.lane_width_m;
    if(e.road==='straight'&&(lane<.5||lane>e.lane_count+.5))notes.push('#'+o.id+' 初始中心在车道外');
    for(const other of initial.slice(0,i))
      if(Math.abs(o.x_m-other.x_m)<(o.length+other.length)/2&&Math.abs(o.y_m-other.y_m)<(o.width+other.width)/2)
        notes.push('#'+other.id+' 与 #'+o.id+' 初始包围框可能重叠');
  }
  for(const o of objects){
    if(o.circle_trigger?.condition==='TIME'&&o.circle_trigger.has_at_sec&&o.circle_trigger.at_sec>=e.duration_sec)
      notes.push('#'+o.id+' 启动时刻超出运行窗口');
    if(objectActions(o).some(a=>a.trigger?.condition==='TIME'&&a.trigger.has_at_sec&&a.trigger.at_sec>=e.duration_sec))
      notes.push('#'+o.id+' 有动作晚于运行窗口');
  }
  return notes;
}

type Props={scene:VirtualSceneConfig;env:Environment;selected:number|null;egoSelected?:boolean;roadSelected?:boolean;select:(id:number)=>void;selectEgo?:()=>void;selectRoad?:()=>void;
  snap:boolean;canSnap:boolean;setSnap:(on:boolean)=>void;editLead:()=>void;
  replace:(objects:Target[])=>void;dragging:{current:unknown}};

export function ObjectPanel({scene,env,selected,egoSelected=false,roadSelected=false,select,selectEgo,selectRoad,snap,canSnap,setSnap,editLead,replace,dragging}:Props){
  const {objects}=scene;
  const current=objects.find(o=>o.id===selected);
  const history=useRef({past:[] as Target[][],future:[] as Target[][],last:objects,drag:null as unknown});
  const h=history.current;
  const [,refresh]=useState(0);
  useEffect(()=>{
    if(h.last===objects||JSON.stringify(h.last)===JSON.stringify(objects))return;
    if(!dragging.current||dragging.current!==h.drag){
      h.past.push(h.last);
      if(h.past.length>50)h.past.shift();
    }
    h.drag=dragging.current;
    h.future=[];
    h.last=objects;
    refresh(v=>v+1);
  },[objects]);
  function restore(back:boolean){
    const next=(back?h.past:h.future).pop();
    if(!next)return;
    (back?h.future:h.past).push(objects);
    h.last=next;
    replace(next);
    if(next.length&&!next.some(o=>o.id===selected))select(next[0].id);
  }
  function copy(){
    if(!current)return;
    const item=duplicate(current,objects);
    replace([...objects,item]);
    select(item.id);
  }
  useEffect(()=>{
    const key=(event:KeyboardEvent)=>{
      if(!(event.ctrlKey||event.metaKey)||event.altKey||event.defaultPrevented||document.querySelector('dialog[open]')||
        (event.target as HTMLElement)?.closest?.('input,textarea,select,[contenteditable]'))return;
      const k=event.key.toLowerCase();
      if(!['z','y','d'].includes(k))return;
      event.preventDefault();
      if(k==='d')copy();else restore(k==='z'&&!event.shiftKey);
    };
    window.addEventListener('keydown',key);
    return ()=>window.removeEventListener('keydown',key);
  });
  const [slot,setSlot]=useState<HTMLElement|null>(null);
  const [collapsed,setCollapsed]=useState(false);
  useLayoutEffect(()=>{
    setSlot(document.getElementById('scene-outliner-slot'));
  },[]);
  const targetSlot=slot??(typeof document!=='undefined'?document.getElementById('scene-outliner-slot'):null);
  const notes=sceneWarnings(objects,env);
  return targetSlot&&createPortal(<section className={`object-panel ${collapsed?'is-collapsed':''}`} aria-label="场景对象大纲">
    <header>
      <strong>场景对象</strong>
      <div className="object-head-right">
        <span>{objects.length} 个目标</span>
        <button type="button" className="object-collapse-btn" aria-expanded={!collapsed} onClick={()=>setCollapsed(v=>!v)}>{collapsed?'展开':'收起'}</button>
      </div>
    </header>
    {!collapsed&&<>
      <div className="object-rows">
        <button type="button" className="object-road" aria-pressed={roadSelected} onClick={selectRoad}><span className="obj-row-name"><i className="obj-dot dot-road"/>道路</span><span>{roadSummaryText(env)}</span></button>
        <button type="button" className="object-ego" aria-pressed={egoSelected} onClick={selectEgo}><span className="obj-row-name"><i className="obj-dot dot-ego"/>自车</span><span>{formatKph(env.ego_speed_mps)} km/h · {env.with_trailer?'带挂':'无挂'}</span></button>
        <button type="button" className="object-lead" onClick={editLead}><span className="obj-row-name"><i className="obj-dot dot-lead"/>领航车</span><span>{env.lead_enabled?env.lead_gap_m+' m · '+(env.lead_actions?.length??0)+' 次调速':'＋ 添加'}</span></button>
        {objects.map((o,oi)=><button key={o.id} aria-pressed={!egoSelected&&!roadSelected&&selected===o.id} onClick={()=>select(o.id)}>
          <span className="obj-row-name"><i className="obj-dot dot-target" style={{background:TARGET_COLORS[oi%TARGET_COLORS.length]}}/>目标 #{o.id}</span><span>{o.x_m.toFixed(1)} m · {objectActions(o).length} 段</span>
        </button>)}
      </div>
      <div className="object-edits">
        <button type="button" disabled={!current} title="复制选中目标 Ctrl+D" onClick={copy}>复制</button>
        <button type="button" disabled={!h.past.length} title="撤销目标编辑 Ctrl+Z" onClick={()=>restore(true)}>撤销</button>
        <button type="button" disabled={!h.future.length} title="重做目标编辑 Ctrl+Y" onClick={()=>restore(false)}>重做</button>
      </div>
      {canSnap&&<label className="object-snap"><input type="checkbox" checked={snap} onChange={e=>setSnap(e.target.checked)}/>拖动吸附直道中心线</label>}
    </>}
    {notes.length>0&&<div className="scene-notes" role="status"><b>搭建提醒</b>{notes.map(n=><div key={n}>{n}</div>)}</div>}
  </section>,targetSlot);
}
