import {useEffect, useMemo, useRef, useState, type CSSProperties, type PointerEvent} from 'react';
import type {VirtualScenePreviewProps} from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import {buildStoryboard, objectActions, stopDefaults, type VirtualSceneActionConfig, type StoryboardClip, type VirtualSceneCircleTriggerConfig, type RelativeCondition} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import './timeline.css';
import { useWorkbenchTrial } from './WorkbenchTrialContext';

const colors=['#b45309','#0e7490','#7e22ce','#be185d','#15803d'];
const names:Record<string,string>={MOVE_TO:'移动到',STATIC_WORLD:'世界静止',CUT_IN:'切入',CUT_OUT:'切出',CONSTANT_VELOCITY:'匀速',DECELERATE:'减速',ACCELERATE:'加速',BRAKE:'制动',CRUISE:'巡航',REAR_APPROACH:'后方接近'};
const labelWidth=132;
const seconds=(value:number)=>`${Number(value.toFixed(2))} s`;
const metrics={LONGITUDINAL_GAP:'净距',LATERAL_DISTANCE:'横向中心距',RELATIVE_SPEED:'相对速度',TTC:'TTC',THW:'THW'};
function relativeCaption(row:RelativeCondition){
  const direction=row.metric==='RELATIVE_SPEED'?'':{FRONT:'前方',REAR:'后方',LEFT:'左侧',RIGHT:'右侧'}[row.direction];
  const unit=row.metric==='RELATIVE_SPEED'?'m/s':row.metric==='TTC'||row.metric==='THW'?'s':'m';
  return `${direction}${metrics[row.metric]} ${row.op==='LTE'?'≤':'≥'} ${row.value} ${unit}`;
}
function trigBadge(t?:VirtualSceneCircleTriggerConfig){
  if(!t)return null;
  if(t.relative?.length||t.interrupt_prev){
    const count=(t.relative?.length??0)+(t.condition==='RELATIVE'?0:1);
    const label=count>1?(t.match_any?'任一':'全部')+count:t.relative?.length?metrics[t.relative[0].metric]:'';
    return <em className="sb-tg sb-relative-badge">{t.interrupt_prev?'可打断':label}</em>;
  }
  if(t.condition==='TIME')return <em className="sb-tg t">⏱{t.has_at_sec?`@${t.at_sec}`:`+${t.delay_sec}s`}</em>;
  if(t.condition==='AFTER')return <em className="sb-tg t">⚡{t.after_kind}+{t.after_delay_sec}s</em>;
  return <em className="sb-tg">⊙R{t.radius_m}</em>;
}
function Icon({type}:{type:'play'|'pause'|'reset'|'plus'|'minus'|'previous'|'next'}){
  const paths={play:'M8 5l11 7-11 7z',pause:'M8 5v14M16 5v14',reset:'M4 10a8 8 0 1 1 1 8M4 4v6h6',plus:'M5 12h14M12 5v14',minus:'M5 12h14',previous:'M6 5v14M18 5l-9 7 9 7',next:'M18 5v14M6 5l9 7-9 7'};
  return <svg viewBox="0 0 24 24" width="15" height="15" fill="none" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><path d={paths[type]}/></svg>;
}
function ActionGlyph({motion}:{motion:string}){
  const lane=motion==='CUT_IN'||motion==='CUT_OUT';
  const speed=['CRUISE','CONSTANT_VELOCITY','ACCELERATE','BRAKE','DECELERATE','REAR_APPROACH'].includes(motion);
  return <svg className="event-action-glyph" viewBox="0 0 24 24" width="18" height="18" fill="none" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true">
    {lane?<><path d="M4 3v18M20 3v18" strokeDasharray="2 3" opacity=".6"/><path d="M8 20v-4c0-4 8-4 8-8V4M12 7l4-4 4 4"/></>:speed?<><path d="M3.5 18a9 9 0 1 1 17 0M6 15l-1-.5M8 7l1 1M16 7l-1 1M18 15l1-.5"/><path d={motion==='BRAKE'||motion==='DECELERATE'?'M12 15l-5-3':'M12 15l5-5'}/><circle cx="12" cy="15" r="1.4" fill="currentColor" stroke="none"/></>:motion==='STATIC_WORLD'?<><rect x="5" y="5" width="14" height="14" rx="3"/><path d="M9 9h6v6H9z" fill="currentColor" stroke="none"/></>:<><circle cx="5" cy="18" r="2"/><path d="M7 18h5a4 4 0 0 0 0-8h-1a3 3 0 0 1 0-6h7M15 1l3 3-3 3"/></>}
  </svg>;
}
function actionCaption(a:VirtualSceneActionConfig){
  const n=(v:number)=>Number(v.toFixed(2));
  const speed=a.has_speed?(a.speed_mode==='ABSOLUTE'?n(a.absolute_mps)+' m/s':'自车 '+(a.delta_mps>=0?'+':'')+n(a.delta_mps)+' m/s'):'继承速度';
  if(a.motion==='CUT_IN'||a.motion==='CUT_OUT')return 'y → '+n(a.target_y_m)+' m · '+seconds(a.duration_sec);
  if(a.motion==='ACCELERATE')return (a.has_target_speed?n(a.target_speed_mps)+' m/s':'不限目标速度')+' · @'+n(a.accel_mps2)+' m/s²';
  if(a.motion==='BRAKE'||a.motion==='DECELERATE')return (a.has_target_speed?n(a.target_speed_mps)+' m/s':'未设目标速度')+' · @−'+n(a.decelerate_mps2)+' m/s²';
  if(a.motion==='STATIC_WORLD')return '世界系静止 · '+seconds(a.duration_sec);
  if(a.motion==='MOVE_TO')return '('+n(a.target_x_m)+', '+n(a.target_y_m)+') m · '+seconds(a.duration_sec);
  return speed+' · '+seconds(a.duration_sec);
}
type ClipDrag={kind:'move'|'resize';objectId:number;index:number;pointerId:number;startX:number;origDuration:number;duration:number;insert:number;moved:boolean};
export function SceneTimeline({overlayStale,leader,onEditLeader,egoSelected=false,onSelectEgo,onEgoSpeedKph,scene,timeSec,durationSec,egoSpeedMps,playing,onTime,onTogglePlay,onReset,onSpeed,selectedId,onSelect,onActionSelect,onActionDuration,onActionReorder,editLocked,onStop,activeActionIndex,onActionAdd,onDeriveControl,hoverTimeSec,onHoverTime}:VirtualScenePreviewProps & {overlayStale?:boolean;leader?:{speed:number;gap:number;initial:number;actions:{at?:number;speed_kph?:number}[];sections?:{at:number;end:number;kind:string;label:string;action_index:number}[]};onEditLeader?:()=>void;egoSelected?:boolean;onSelectEgo?:()=>void;onEgoSpeedKph?:(kph:number)=>void;selectedId:number|null;onSelect:(id:number)=>void;onActionSelect:(id:number,index:number)=>void;hoverTimeSec?:number|null;onHoverTime?:(t:number|null)=>void}){
  const viewport=useRef<HTMLDivElement>(null);
  const { activeOverlay, isOverlayStale } = useWorkbenchTrial();
  const cmbTrial = activeOverlay(scene?.id);
  const checkFor = (id:number) => cmbTrial?.object_checks?.find(c=>c.object_id===id)
    ?? (scene?.objects[0]?.id===id ? cmbTrial : null);
  const cmbStale = overlayStale ?? isOverlayStale(scene);
  const dragPointer=useRef<number|null>(null);
  const [width,setWidth]=useState(600),[zoom,setZoom]=useState(1),[expanded,setExpanded]=useState(false);
  const [selection,setSelection]=useState<{id:number;index:number}|null>(null);
  const [dragging,setDragging]=useState(false);
  const [drag,setDrag]=useState<ClipDrag|null>(null);
  const dragRef=useRef<ClipDrag|null>(null);dragRef.current=drag;
  const suppressClick=useRef(false);
  const editable=!!onActionDuration&&!!onActionReorder&&!editLocked;
  const duration=Math.max(.1,Number.isFinite(durationSec)?durationSec:.1);
  const end=Number.isFinite(timeSec)?Math.max(0,Math.min(timeSec,duration)):0;
  const hoverEnd=hoverTimeSec!=null&&Number.isFinite(hoverTimeSec)?Math.max(0,Math.min(hoverTimeSec,duration)):null;
  const scale=Math.min(120000,Math.max(120,width-labelWidth-20)*zoom)/duration;
  const trackWidth=duration*scale;
  const story=useMemo(()=>scene?buildStoryboard(scene,egoSpeedMps):null,[scene,egoSpeedMps]);
  const rows=useMemo(()=>(story?.rows??[]).map((row,i)=>({
    object:scene!.objects.find(o=>o.id===row.objectId)!,
    color:colors[i%colors.length],
    clips:row.clips,
    spawnT:row.spawnT,
  })),[story,scene]);
  const selected=rows.find(row=>row.object.id===selection?.id)?.clips.find(clip=>clip.index===selection?.index&&clip.kind==='run');
  const idealStep=70/scale,power=10**Math.floor(Math.log10(idealStep));
  const step=([1,2,5,10].find(value=>value*power>=idealStep)??10)*power;
  const ticks=Array.from({length:Math.min(2000,Math.floor(duration/step)+1)},(_,i)=>i*step);
  useEffect(()=>{const node=viewport.current;if(!node)return;const observer=new ResizeObserver(()=>setWidth(w=>w===node.clientWidth?w:node.clientWidth));observer.observe(node);setWidth(node.clientWidth);return()=>observer.disconnect();},[]);
  useEffect(()=>{setSelection(null);setZoom(1);if(viewport.current)viewport.current.scrollLeft=0;},[scene?.id]);
  useEffect(()=>{if(selectedId!=null&&activeActionIndex!=null)setSelection({id:selectedId,index:activeActionIndex});},[selectedId,activeActionIndex]);
  useEffect(()=>{if(!playing||!viewport.current||dragging)return;const node=viewport.current;if(trackWidth<=node.clientWidth-labelWidth-8)return;const x=end*scale;if(x<node.scrollLeft||x>node.scrollLeft+node.clientWidth-labelWidth-24)node.scrollLeft=Math.max(0,x-40);},[playing,end,scale,dragging,trackWidth]);
  useEffect(()=>{
    if(!dragging)return;
    const move=(event:globalThis.PointerEvent)=>{if(dragPointer.current!==event.pointerId)return;const node=viewport.current;if(node)onTime(Math.max(0,Math.min(duration,(event.clientX-node.getBoundingClientRect().left+node.scrollLeft-labelWidth)/scale)));};
    const stop=(event:globalThis.PointerEvent)=>{if(dragPointer.current!==event.pointerId)return;if(event.type!=='pointercancel')move(event);dragPointer.current=null;setDragging(false);};
    const blur=()=>{dragPointer.current=null;setDragging(false);};
    window.addEventListener('pointermove',move);window.addEventListener('pointerup',stop);window.addEventListener('pointercancel',stop);window.addEventListener('blur',blur);
    return()=>{window.removeEventListener('pointermove',move);window.removeEventListener('pointerup',stop);window.removeEventListener('pointercancel',stop);window.removeEventListener('blur',blur);};
  },[dragging,duration,scale,onTime]);
  useEffect(()=>{
    const onKey=(event:KeyboardEvent)=>{
      if(document.querySelector('dialog[open]')||event.code!=='Space'||event.repeat||event.ctrlKey||event.metaKey||event.altKey||event.shiftKey)return;
      const target=event.target as HTMLElement|null;
      if(target?.closest('input,textarea,select,[contenteditable="true"]'))return;
      event.preventDefault();
      onTogglePlay();
    };
    window.addEventListener('keydown',onKey);
    return()=>window.removeEventListener('keydown',onKey);
  },[onTogglePlay]);
  function beginClipDrag(event:PointerEvent<HTMLElement>,kind:'move'|'resize',objectId:number,index:number,origDuration:number){
    if(!editable||event.button!==0)return;
    event.preventDefault();
    if(playing)onTogglePlay();
    suppressClick.current=false;
    setDrag({kind,objectId,index,pointerId:event.pointerId,startX:event.clientX,origDuration,duration:origDuration,insert:index,moved:false});
  }
  useEffect(()=>{
    if(!drag)return;
    const move=(event:globalThis.PointerEvent)=>{
      const d=dragRef.current,node=viewport.current;
      if(!d||d.pointerId!==event.pointerId||!node)return;
      const dx=event.clientX-d.startX,moved=d.moved||Math.abs(dx)>4;
      if(d.kind==='resize'){
        const duration=Math.max(.1,Math.min(600,Math.round((d.origDuration+dx/scale)*100)/100));
        setDrag({...d,moved,duration});
      }else{
        const t=(event.clientX-node.getBoundingClientRect().left+node.scrollLeft-labelWidth)/scale;
        const others=(rows.find(row=>row.object.id===d.objectId)?.clips??[]).filter(clip=>clip.kind==='run'&&clip.index!==d.index);
        setDrag({...d,moved,insert:others.filter(clip=>(clip.start+clip.end)/2<t).length});
      }
    };
    const up=(event:globalThis.PointerEvent)=>{
      const d=dragRef.current;
      if(!d||d.pointerId!==event.pointerId)return;
      if(d.moved&&event.type!=='pointercancel'){
        suppressClick.current=true;
        if(d.kind==='resize'){onActionDuration?.(d.objectId,d.index,d.duration);onActionSelect(d.objectId,d.index);}
        else{onActionReorder?.(d.objectId,d.index,d.insert);setSelection({id:d.objectId,index:d.insert});onSelect(d.objectId);onActionSelect(d.objectId,d.insert);}
      }
      setDrag(null);
    };
    window.addEventListener('pointermove',move);window.addEventListener('pointerup',up);window.addEventListener('pointercancel',up);
    return()=>{window.removeEventListener('pointermove',move);window.removeEventListener('pointerup',up);window.removeEventListener('pointercancel',up);};
  },[drag?.pointerId,drag?.kind,scale,rows,onActionDuration,onActionReorder,onSelect,onActionSelect,playing,onTogglePlay]);
  function pointerTime(event:PointerEvent<HTMLElement>){const node=viewport.current;if(!node)return 0;const x=event.clientX-node.getBoundingClientRect().left+node.scrollLeft-labelWidth;return Math.max(0,Math.min(duration,x/scale));}
  function seek(event:PointerEvent<HTMLElement>){onTime(pointerTime(event));}
  function hoverSeek(event:PointerEvent<HTMLElement>){moveSeek(event);onHoverTime?.(pointerTime(event));}
  function startSeek(event:PointerEvent<HTMLElement>){if(event.button!==0)return;event.preventDefault();dragPointer.current=event.pointerId;event.currentTarget.setPointerCapture(event.pointerId);setDragging(true);seek(event);}
  function moveSeek(event:PointerEvent<HTMLElement>){if(dragPointer.current===event.pointerId)seek(event);}
  function stopSeek(event:PointerEvent<HTMLElement>){if(dragPointer.current===event.pointerId&&event.type!=='pointercancel')seek(event);dragPointer.current=null;if(event.currentTarget.hasPointerCapture(event.pointerId))event.currentTarget.releasePointerCapture(event.pointerId);setDragging(false);}
  function changeZoom(next:number){const node=viewport.current;const current=zoom;setZoom(Math.max(1,Math.min(16,next)));if(node){const bounded=Math.max(1,Math.min(16,next));node.scrollLeft=node.scrollLeft*bounded/current;}}
  function stepTime(delta:number){if(playing)onTogglePlay();onTime(Math.max(0,Math.min(duration,end+delta)));}
  function chooseEvent(id:number,index:number){
    setSelection({id,index});onSelect(id);onActionSelect(id,index);
    const clip=rows.find(r=>r.object.id===id)?.clips.find(c=>c.kind==='run'&&c.index===index);
    if(clip)onTime(Math.min(duration,clip.start));
  }
  function dependency(id:number,index:number){
    const object=scene?.objects.find(o=>o.id===id);if(!object)return '';
    const trigger=index===0?object.circle_trigger:objectActions(object)[index]?.trigger;
    if(!trigger)return index===0?'随场景启动':'上一事件完成后';
    const parts:string[]=[];
    if(trigger.condition==='TIME'){
      const base=index===0?'场景启动':trigger.interrupt_prev?'上段启动':'上段完成';
      parts.push(trigger.has_at_sec?'仿真时刻 '+seconds(trigger.at_sec):base+'后 +'+seconds(trigger.delay_sec));
    }
    if(trigger.condition==='AFTER'){
      const source=trigger.after_object_id||id;
      const event=trigger.after_kind==='segment_done'?(trigger.after_segment<0?'任意段':objectActions(scene!.objects.find(o=>o.id===source)??object)[trigger.after_segment]?.name||'事件 '+(trigger.after_segment+1))+' 完成':trigger.after_kind==='line_done'?'动作线完成':trigger.after_kind==='spawn'?'生成':trigger.after_kind;
      parts.push('目标 #'+source+' · '+event+' 后 +'+seconds(trigger.after_delay_sec));
    }
    if(trigger.condition==='CIRCLE')parts.push('进入空间圆 · 半径 '+trigger.radius_m+' m');
    parts.push(...(trigger.relative??[]).map(relativeCaption));
    const mode=trigger.interrupt_prev?'可打断上段 · ':index>0&&trigger.relative?.length?'上段完成后 · ':'';
    return mode+parts.join(trigger.match_any?' 或 ':' 且 ');
  }
  const runCount=rows.reduce((sum,row)=>sum+row.clips.filter(c=>c.kind==='run').length,0);
  return <section className={`clip-timeline ${expanded?'expanded':''}`} style={{'--track-label-width':`${labelWidth}px`} as CSSProperties} aria-label="行为故事板">
    <div className="clip-toolbar">
      <strong>事件与时间</strong>
      {onDeriveControl&&<button disabled={editLocked} onClick={onDeriveControl}>派生邻道保持对照</button>}
      <div className="clip-transport"><button aria-label="复位预览" title="回到起点" onClick={onReset}><Icon type="reset"/></button><button aria-label="后退 0.1 秒" disabled={end<=0} onClick={()=>stepTime(-.1)}><Icon type="previous"/></button><button className="clip-play" aria-label={playing?'暂停预览':'播放预览'} aria-keyshortcuts="Space" title="播放/暂停（空格）" onClick={onTogglePlay}><Icon type={playing?'pause':'play'}/></button><button aria-label="前进 0.1 秒" disabled={end>=duration} onClick={()=>stepTime(.1)}><Icon type="next"/></button><output aria-label="当前预览时间">{end.toFixed(2)} <span>/ {duration.toFixed(2)} s</span></output></div>
      <div className="clip-zoom"><button aria-label="缩小时间轴" disabled={zoom<=1} onClick={()=>changeZoom(zoom/1.5)}><Icon type="minus"/></button><span>{Math.round(zoom*100)}%</span><button aria-label="放大时间轴" disabled={zoom>=16} onClick={()=>changeZoom(zoom*1.5)}><Icon type="plus"/></button><button onClick={()=>{changeZoom(1);if(viewport.current)viewport.current.scrollLeft=0;}}>适应全程</button></div>
      <button aria-expanded={expanded} onClick={()=>setExpanded(value=>!value)}>{expanded?'收起时间轨道':'展开时间轨道'}</button>
      {onEgoSpeedKph
        ? <label className="clip-speed" title="修改自车初速，同步画布预览与闭环运行">自车初速 <input aria-label="自车初速 (km/h)" type="number" min="0" max="100" step="1" value={Number((egoSpeedMps*3.6).toFixed(2))} onChange={event=>{const value=Number(event.target.value);if(Number.isFinite(value))onEgoSpeedKph(Math.max(0,Math.min(100,value)));}}/> km/h</label>
        : <label className="clip-speed">预览车速 <input aria-label="预览自车速度" type="number" min="0" step=".5" value={egoSpeedMps} onChange={event=>{const value=Number(event.target.value);if(Number.isFinite(value))onSpeed(Math.max(0,value));}}/> m/s</label>}
    </div>
    <div className="clip-viewport" ref={viewport}>
      <div className="clip-content" style={{width:labelWidth+trackWidth+20}}>
        <div className="clip-ruler">
          <div className="clip-track-label clip-ruler-label">{rows.length} 个目标 · {runCount} 段</div>
          <div className="clip-ruler-scale" style={{width:trackWidth}} role="slider" aria-label="预览时间" aria-valuemin={0} aria-valuemax={duration} aria-valuenow={end} aria-valuetext={seconds(end)} tabIndex={0}
            onPointerDown={startSeek} onPointerMove={hoverSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek} onPointerLeave={()=>onHoverTime?.(null)}
            onKeyDown={event=>{const delta=event.shiftKey?1:.1;const value=event.key==='Home'?0:event.key==='End'?duration:event.key==='ArrowRight'?end+delta:event.key==='ArrowLeft'?end-delta:null;if(value!==null){event.preventDefault();onTime(Math.max(0,Math.min(duration,value)));}}}>
            {ticks.map(tick=><span className="clip-tick" key={tick} style={{left:tick*scale}}>{seconds(tick)}</span>)}
            <span className="clip-playhead-cap" style={{left:end*scale}}/>
            {hoverEnd!=null&&<span className="clip-hover-cap" style={{left:hoverEnd*scale}}>{hoverEnd.toFixed(1)}s</span>}
          </div>
        </div>
        <div className="clip-rows" style={{position:'relative'}}>
          <div className="sb-phase" style={{marginLeft:labelWidth-132,width:trackWidth+132}}>
          <div className="sb-phase-head">
            <strong>场景动作</strong><em className="sb-tg t">场景启动时武装</em><span>按触发依赖执行 · 点击段块编辑</span>
          </div>
          <div className={`clip-row clip-ego-row ${egoSelected?'selected-track':''}`}>
            {onSelectEgo
              ? <button type="button" className="clip-track-label" aria-pressed={egoSelected} onClick={onSelectEgo}><strong>自车 · PNC</strong><span>点击编辑自车属性</span></button>
              : <div className="clip-track-label"><strong>自车参照</strong><span>恒定参考速度</span></div>}
            <div className="clip-lane" data-row="ego" style={{width:trackWidth,backgroundSize:`${step*scale}px 100%`}} onPointerDown={startSeek} onPointerMove={hoverSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek} onPointerLeave={()=>onHoverTime?.(null)}><div className="clip-ego-strip" onClick={()=>{if(onSelectEgo)onSelectEgo();}}>初速 {Number((egoSpeedMps*3.6).toFixed(1))} km/h <span>· {egoSpeedMps.toFixed(1)} m/s · 启动后由 PNC 接管</span></div>
              {cmbTrial?.brake_window && <span className="cmb-tl-brake-span" style={{left: cmbTrial.brake_window[0]*scale, width: Math.max(8, (Math.min(duration, cmbTrial.brake_window[1]) - cmbTrial.brake_window[0])*scale)}} title={`真实 PNC 减速窗 ${cmbTrial.brake_window[0]}–${cmbTrial.brake_window[1]}s · 最低 ${cmbTrial.min_ego_kph.v} km/h`} />}
            </div>
          </div>
          {leader&&<div className="clip-row clip-ego-row leader-track">
            <button type="button" className="clip-track-label" disabled={!onEditLeader} onClick={onEditLeader}><strong>领航车 · {leader.actions.length?'行为编排':'巡航'}</strong><span>{leader.actions.length} 个动作 · 运动学预览</span></button>
            <div className="clip-lane" data-row="leader" style={{width:trackWidth}} onPointerDown={startSeek} onPointerMove={hoverSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek} onPointerLeave={()=>onHoverTime?.(null)}>
              {(leader.sections??[{at:0,end:duration,kind:'cruise',label:Number((leader.initial*3.6).toFixed(1))+' km/h',action_index:-1}]).filter(section=>section.at<duration).map((section,i)=><div key={i} data-kind={section.kind} className="clip-ego-strip lead-section" style={{left:section.at*scale,width:Math.max(2,(Math.min(duration,section.end)-section.at)*scale-2)}} title={section.at.toFixed(2)+'–'+Math.min(duration,section.end).toFixed(2)+' s · '+section.label}><strong>{section.label}</strong><small>{Number(section.at.toFixed(1))} s</small></div>)}
            </div>
          </div>}
          {rows.map(row=>{
            const result = checkFor(row.object.id);
            return <div key={row.object.id} className={`clip-row ${selectedId===row.object.id?'selected-track':''}`} style={{'--track-color':row.color} as CSSProperties}>
            <button className="clip-track-label" onClick={()=>onSelect(row.object.id)} aria-pressed={selectedId===row.object.id}><strong><i style={{background:row.color}}/>目标 #{row.object.id}</strong><span>{row.clips.filter(c=>c.kind==='run').length} 段 · {seconds(row.clips.at(-1)?.end??0)}</span></button>
            <div className="clip-lane" data-row={row.object.id} style={{width:trackWidth,backgroundSize:`${step*scale}px 100%`}} onPointerDown={startSeek} onPointerMove={hoverSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek} onPointerLeave={()=>onHoverTime?.(null)}>
              {row.spawnT!=null&&<span className="sb-spawn" style={{left:row.spawnT*scale}} title={`spawn ${seconds(row.spawnT)}`}><i/></span>}
              {result && result.trigger_t != null && (
                <span className={`cmb-tl-real-pin ${cmbStale ? 'stale' : ''}`} style={{left: result.trigger_t * scale}} data-label={cmbStale ? `旧实跑 ${result.trigger_t.toFixed(2)}s` : `实跑 ${result.trigger_t.toFixed(2)}s`} />
              )}
              {result && result.untriggered > 0 && (
                <span className={`cmb-tl-real-pin miss ${cmbStale ? 'stale' : ''}`} style={{left: Math.min(duration - 1, 5) * scale}} data-label={`实跑未触发 (${result.untriggered}段)`} />
              )}
              {row.clips.map((clip,ci)=>{
                const isRun=clip.kind==='run';
                const name=isRun?(names[clip.motion??'']??clip.motion):clip.kind==='coast'?'滑行待触发':clip.kind==='absent'?'待生成':'待命';
                const chosen=selection?.id===row.object.id&&selection.index===clip.index&&isRun;
                const active=end>=clip.start&&end<clip.end;
                const gesturing=drag?.objectId===row.object.id&&drag.index===clip.index&&drag.moved&&isRun;
                const dur=gesturing&&drag?.kind==='resize'?drag.duration:clip.end-clip.start;
                const nextRun=row.clips.find(c=>c.kind==='run'&&c.start>=clip.end-1e-9);
                const triggerSummary=isRun&&clip.trigger?dependency(row.object.id,clip.index):'';
                const interruption=clip.interrupted?' · 预览中被打断':'';
                return <button key={ci} data-clip={`${row.object.id}:${isRun?clip.index:'enter'}`} className={`behavior-clip sb-${clip.kind} ${chosen?'selected-clip':''} ${active?'active-clip':''} ${isRun&&editable?'editable-clip':''} ${gesturing&&drag?.kind==='move'?'dragging':''}`} aria-pressed={chosen} aria-label={`目标 ${row.object.id} ${name}${interruption} ${seconds(clip.start)}至${seconds(clip.start+dur)}`} title={`目标 #${row.object.id} · ${name}${interruption}\n${seconds(clip.start)}–${seconds(clip.start+dur)}${triggerSummary?'\n'+triggerSummary:''}${isRun&&editable?'\n拖动本体重排 · 拖右缘改时长':''}`} style={{left:clip.start*scale,width:Math.max(2,dur*scale-2)}} onPointerDown={event=>{if(!isRun)return;event.stopPropagation();beginClipDrag(event,'move',row.object.id,clip.index,clip.end-clip.start);}} onClick={()=>{if(suppressClick.current){suppressClick.current=false;return;}setSelection({id:row.object.id,index:isRun?clip.index:(nextRun?.index??-1)});onSelect(row.object.id);onTime(clip.start);if(isRun||nextRun)onActionSelect(row.object.id,isRun?clip.index:nextRun!.index);}}>
                  {dur*scale>=130&&isRun&&trigBadge(clip.trigger)}<strong className={dur*scale<90?'clip-compact':''}>{dur*scale<130&&dur*scale>=26&&isRun&&clip.trigger&&(clip.trigger.interrupt_prev||clip.trigger.relative?.length)?(clip.trigger.interrupt_prev?'⚡':'⇄'):''}{dur*scale<32&&isRun?clip.index+1:dur*scale<90&&!isRun?'等待':name}{dur*scale>=90&&<em>{seconds(dur)}</em>}</strong>
                  {isRun&&editable&&<span className="clip-grip" title="拖动改时长" onPointerDown={event=>{event.stopPropagation();beginClipDrag(event,'resize',row.object.id,clip.index,clip.end-clip.start);}}/>}
                </button>;
              })}
              {drag?.moved&&drag.kind==='move'&&drag.objectId===row.object.id&&(()=>{const others=row.clips.filter(clip=>clip.kind==='run'&&clip.index!==drag.index);const boundary=others.slice(0,drag.insert).reduce((sum,clip)=>sum+clip.end-clip.start,0);return <span className="clip-drop" style={{left:boundary*scale}}/>;})()}
            </div>
          </div>;})}
          {!rows.length&&<p className="clip-empty">添加目标与动作后，故事板将在这里按触发因果展开。</p>}
          </div>
          <div className="clip-playhead" style={{left:labelWidth+end*scale}}/>
          {hoverEnd!=null&&<div className="clip-hover-line" style={{left:labelWidth+hoverEnd*scale}}/>}
        </div>
      </div>
    </div>

    <div className="event-graph" aria-label="事件逻辑编排">
      <div className="logic-init"><span className="logic-node"><Icon type="play"/></span><strong>场景初态</strong><small>目标属性与出生点</small></div>
      <section className="logic-phase" aria-label="场景动作阶段">
        <div className="logic-phase-title"><strong>场景动作</strong><span>单阶段 · 目标按各自条件启动</span></div>
        <div className="logic-actors">
          {(scene?.objects??[]).map((object,ri)=><div className="logic-actor" key={object.id} style={{'--track-color':colors[ri%colors.length]} as CSSProperties}>
            <button className="logic-actor-name" onClick={()=>onSelect(object.id)}>目标 #{object.id}<small>{objectActions(object).length} 个事件</small></button>
            <div className="logic-event-list">
              {objectActions(object).map((action,index)=>{
                const clip=rows.find(r=>r.object.id===object.id)?.clips.find(c=>c.kind==='run'&&c.index===index);
                const chosen=selection?.id===object.id&&selection.index===index;
                const triggerSummary=dependency(object.id,index);
                const state=!clip?'预计时刻待定':end<clip.start?'示意待触发':end<clip.end?'示意执行中':clip.interrupted?'示意已打断':'示意已完成';
                return <button className="logic-event" key={index} data-event={object.id+':'+index} aria-pressed={chosen} onClick={()=>chooseEvent(object.id,index)} title={triggerSummary}>
                  <span className="logic-event-clock" title={triggerSummary}><svg viewBox="0 0 20 20" width="12" height="12" fill="none" stroke="currentColor" strokeWidth="1.4" aria-hidden="true"><circle cx="10" cy="10" r="7"/><path d="M10 5.5V10l3 2"/></svg></span>
                  <span className="logic-event-heading"><strong title={action.name||names[action.motion]||action.motion}>{action.name||names[action.motion]||action.motion}</strong><span className="logic-event-time" title="预计触发时刻，非实跑记录">{clip?'t≈'+Number(clip.start.toFixed(2))+'s':'t 待定'}</span></span>
                  <span className="logic-action-summary" title={actionCaption(action)}><ActionGlyph motion={action.motion}/><span>{actionCaption(action)}</span></span>
                  <span className="logic-trigger">{triggerSummary}</span>
                  <small>{state}</small>
                  {(() => {
                    const seg = checkFor(object.id)?.segments[index];
                    if (!seg) return null;
                    const txt = seg.status === 'untriggered'
                      ? '✕ 实跑未触发'
                      : seg.status === 'interrupted'
                        ? `⚡ 实跑 ${seg.end_t?.toFixed(2)}s 打断`
                        : `✓ 实跑 ${seg.real_t?.toFixed(2)}s`;
                    return <span className={`cmb-ev-pill ${seg.status} ${cmbStale ? 'stale' : ''}`}>{txt}{cmbStale ? '·过期' : ''}</span>;
                  })()}
                </button>;
              })}
              {onActionAdd&&<button className="logic-add-event" disabled={editLocked} onClick={()=>{const index=objectActions(object).length;onActionAdd(object.id);setSelection({id:object.id,index});onSelect(object.id);onActionSelect(object.id,index);}}>+ 添加事件</button>}
              {!objectActions(object).length&&<p className="logic-empty">尚无事件，请在目标属性中添加动作。</p>}
            </div>
          </div>)}
          {!scene?.objects.length&&<p className="logic-empty">先添加目标，再编辑它的行为事件。</p>}
        </div>
      </section>
      <div className="logic-end"><span className="logic-node"><Icon type="reset"/></span><strong>预览结束条件</strong><small>真实任务仍按配置时长结束</small><details><summary>编辑条件</summary>          {story?.stop
            ? <div className="sb-end" style={{marginLeft:labelWidth,width:trackWidth}}>
                <strong>预览停止条件：</strong>
                <select aria-label="停止条件类型" value={scene?.stop?.kind ?? 'after'} onChange={e=>onStop?.(stopDefaults({...scene?.stop, kind: e.target.value as 'after'|'time'}))}>
                  <option value="after">事件后</option><option value="time">绝对时刻</option>
                </select>
                {(scene?.stop?.kind ?? 'after')==='after'
                  ? <><input aria-label="事件目标" type="number" value={scene?.stop?.after_object_id ?? 0} onChange={e=>onStop?.(stopDefaults({...scene?.stop, after_object_id:Number(e.target.value)}))}/>
                      <select aria-label="事件类型" value={scene?.stop?.after_kind ?? 'line_done'} onChange={e=>onStop?.(stopDefaults({...scene?.stop, after_kind:e.target.value}))}>
                        <option value="line_done">line_done</option><option value="spawn">spawn</option><option value="segment_done">segment_done</option>
                      </select>
                      <input aria-label="事件后延时" type="number" step="0.5" value={scene?.stop?.after_delay_sec ?? 5} onChange={e=>onStop?.(stopDefaults({...scene?.stop, after_delay_sec:Number(e.target.value)}))}/>s</>
                  : <><input aria-label="停止时刻" type="number" step="1" value={scene?.stop?.at_sec ?? 60} onChange={e=>onStop?.(stopDefaults({...scene?.stop, at_sec:Number(e.target.value)}))}/>s</>}
                <em className="sb-tg stop">仅预览</em>
                <button aria-label="移除停止条件" onClick={()=>onStop?.(undefined)}>×</button>
              </div>
            : <button className="sb-end-add" style={{marginLeft:labelWidth}} onClick={()=>onStop?.(stopDefaults({}))}>+ 预览停止条件</button>}
</details></div>
    </div>
    <p className="sb-stop-note">停止条件仅用于编排预览；真实任务仍按「用例配置 → 仿真时长」结束。</p>
    <div className="sb-legend">
      <span><i style={{background:'#fff'}}/>执行段</span>
      <span><i className="lg-coast"/>武装等待（世界系滑行）</span>
      <span><i style={{background:'#fdf8ec',borderColor:'#e7d9be'}}/>⊙ 空间圆</span>
      <span><i style={{background:'#eff4ff',borderColor:'#cfe0f7'}}/>⏱ 时间 / ⚡ 事件链</span>
      <span style={{color:'#157347'}}>┃ spawn/进圆标记</span>
      <span style={{color:'#1d4ed8'}}>→ 事件依赖（谁等谁）</span>
    </div>
    <div className="clip-footer" role="status">{selected&&selection?<span>目标 #{selection.id} · 段 {selected.index+1} {names[selected.motion??'']??selected.motion} · {seconds(selected.start)}–{seconds(selected.end)}{selected.interrupted?' · 预览已打断':''}</span>:<span>{editLocked?'用例抽屉展开：拖拽已锁定':'点击段块编辑 · 拖右缘改时长 · 空格播放/暂停'}</span>}<span>短段显示动作名或段序号 · 悬停查看完整信息</span></div>
  </section>;
}
