import {useEffect, useLayoutEffect, useMemo, useRef, useState, type CSSProperties, type PointerEvent} from 'react';
import type {VirtualScenePreviewProps} from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import {buildStoryboard, stopDefaults, type StoryboardClip} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import './timeline.css';

const colors=['#b45309','#0e7490','#7e22ce','#be185d','#15803d'];
const names:Record<string,string>={MOVE_TO:'移动到',STATIC_WORLD:'世界静止',CUT_IN:'切入',CUT_OUT:'切出',CONSTANT_VELOCITY:'匀速',DECELERATE:'减速',ACCELERATE:'加速',BRAKE:'制动',CRUISE:'巡航',REAR_APPROACH:'后方接近'};
const labelWidth=132;
const seconds=(value:number)=>`${Number(value.toFixed(2))} s`;
function trigBadge(t?:{condition:string;radius_m:number;delay_sec:number;has_at_sec:boolean;at_sec:number;after_kind:string;after_delay_sec:number}){
  if(!t)return null;
  if(t.condition==='TIME')return <em className="sb-tg t">⏱{t.has_at_sec?`@${t.at_sec}`:`+${t.delay_sec}s`}</em>;
  if(t.condition==='AFTER')return <em className="sb-tg t">⚡{t.after_kind}+{t.after_delay_sec}s</em>;
  return <em className="sb-tg">⊙R{t.radius_m}</em>;
}
function Icon({type}:{type:'play'|'pause'|'reset'|'plus'|'minus'|'previous'|'next'}){
  const paths={play:'M8 5l11 7-11 7z',pause:'M8 5v14M16 5v14',reset:'M4 10a8 8 0 1 1 1 8M4 4v6h6',plus:'M5 12h14M12 5v14',minus:'M5 12h14',previous:'M6 5v14M18 5l-9 7 9 7',next:'M18 5v14M6 5l9 7-9 7'};
  return <svg viewBox="0 0 24 24" width="15" height="15" fill="none" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><path d={paths[type]}/></svg>;
}
type ClipDrag={kind:'move'|'resize';objectId:number;index:number;pointerId:number;startX:number;origDuration:number;duration:number;insert:number;moved:boolean};
export function SceneTimeline({scene,timeSec,durationSec,egoSpeedMps,playing,onTime,onTogglePlay,onReset,onSpeed,selectedId,onSelect,onActionSelect,onActionDuration,onActionReorder,editLocked,onStop}:VirtualScenePreviewProps & {selectedId:number|null;onSelect:(id:number)=>void;onActionSelect:(id:number,index:number)=>void}){
  const viewport=useRef<HTMLDivElement>(null);
  const rowsBox=useRef<HTMLDivElement>(null);
  const dragPointer=useRef<number|null>(null);
  const [width,setWidth]=useState(600),[zoom,setZoom]=useState(1),[expanded,setExpanded]=useState(false);
  const [selection,setSelection]=useState<{id:number;index:number}|null>(null);
  const [dragging,setDragging]=useState(false);
  const [drag,setDrag]=useState<ClipDrag|null>(null);
  const [arrows,setArrows]=useState<{d:string;label:string;x:number;y:number}[]>([]);
  const dragRef=useRef<ClipDrag|null>(null);dragRef.current=drag;
  const suppressClick=useRef(false);
  const editable=!!onActionDuration&&!!onActionReorder&&!editLocked;
  const duration=Math.max(.1,Number.isFinite(durationSec)?durationSec:.1);
  const end=Number.isFinite(timeSec)?Math.max(0,Math.min(timeSec,duration)):0;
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
      if(event.code!=='Space'||event.repeat||event.ctrlKey||event.metaKey||event.altKey||event.shiftKey)return;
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
  // 依赖箭头：测量段块位置后画 SVG 连线
  useLayoutEffect(()=>{
    const box=rowsBox.current;if(!box||!story){setArrows([]);return;}
    const base=box.getBoundingClientRect();
    const pos=(obj:number,seg:number,kind:string,at:number)=>{
      if(obj===0){const lane=box.querySelector('[data-row="ego"]') as HTMLElement|null;if(!lane)return null;const r=lane.getBoundingClientRect();return{x:at*scale,y:r.top-base.top+r.height/2};}
      const row=story.rows.find(r=>r.objectId===obj);if(!row)return null;
      let t=at;
      if(kind==='spawn')t=row.spawnT??at;
      else if(kind==='segment_done'){const c=row.clips.find(c=>c.kind==='run'&&c.index===seg);t=c?c.end:at;}
      else if(kind==='line_done'){const runs=row.clips.filter(c=>c.kind==='run');t=runs.length?runs[runs.length-1].end:at;}
      const el=box.querySelector(`[data-clip="${obj}:${kind==='enter'?'enter':seg}"]`) as HTMLElement|null;
      const lane=box.querySelector(`[data-row="${obj}"]`) as HTMLElement|null;
      if(!lane)return null;
      const r=lane.getBoundingClientRect();
      return{x:t*scale,y:r.top-base.top+r.height/2};
    };
    const out:{d:string;label:string;x:number;y:number}[]=[];
    for(const dep of story.deps){
      const a=pos(dep.fromObject,dep.fromSeg,dep.fromKind,dep.at);
      const toEl=box.querySelector(`[data-clip="${dep.toObject}:${dep.toSeg}"]`) as HTMLElement|null;
      if(!a||!toEl)continue;
      const b=toEl.getBoundingClientRect();
      const bx=b.left-base.left,by=b.top-base.top+b.height/2;
      out.push({d:`M ${a.x} ${a.y} C ${a.x+16} ${a.y}, ${bx-16} ${by}, ${bx-2} ${by}`,label:dep.label,x:(a.x+bx)/2,y:(a.y+by)/2-6});
    }
    setArrows(out);
  },[story,scale,width,expanded]);
  function seek(event:PointerEvent<HTMLElement>){const node=viewport.current;if(!node)return;const x=event.clientX-node.getBoundingClientRect().left+node.scrollLeft-labelWidth;onTime(Math.max(0,Math.min(duration,x/scale)));}
  function startSeek(event:PointerEvent<HTMLElement>){if(event.button!==0)return;event.preventDefault();dragPointer.current=event.pointerId;event.currentTarget.setPointerCapture(event.pointerId);setDragging(true);seek(event);}
  function moveSeek(event:PointerEvent<HTMLElement>){if(dragPointer.current===event.pointerId)seek(event);}
  function stopSeek(event:PointerEvent<HTMLElement>){if(dragPointer.current===event.pointerId&&event.type!=='pointercancel')seek(event);dragPointer.current=null;if(event.currentTarget.hasPointerCapture(event.pointerId))event.currentTarget.releasePointerCapture(event.pointerId);setDragging(false);}
  function changeZoom(next:number){const node=viewport.current;const current=zoom;setZoom(Math.max(1,Math.min(16,next)));if(node){const bounded=Math.max(1,Math.min(16,next));node.scrollLeft=node.scrollLeft*bounded/current;}}
  function stepTime(delta:number){if(playing)onTogglePlay();onTime(Math.max(0,Math.min(duration,end+delta)));}
  const runCount=rows.reduce((sum,row)=>sum+row.clips.filter(c=>c.kind==='run').length,0);
  return <section className={`clip-timeline ${expanded?'expanded':''}`} style={{'--track-label-width':`${labelWidth}px`} as CSSProperties} aria-label="行为故事板">
    <div className="clip-toolbar">
      <strong>行为故事板</strong>
      <div className="clip-transport"><button aria-label="复位预览" title="回到起点" onClick={onReset}><Icon type="reset"/></button><button aria-label="后退 0.1 秒" disabled={end<=0} onClick={()=>stepTime(-.1)}><Icon type="previous"/></button><button className="clip-play" aria-label={playing?'暂停预览':'播放预览'} aria-keyshortcuts="Space" title="播放/暂停（空格）" onClick={onTogglePlay}><Icon type={playing?'pause':'play'}/></button><button aria-label="前进 0.1 秒" disabled={end>=duration} onClick={()=>stepTime(.1)}><Icon type="next"/></button><output aria-label="当前预览时间">{end.toFixed(2)} <span>/ {duration.toFixed(2)} s</span></output></div>
      <div className="clip-zoom"><button aria-label="缩小时间轴" disabled={zoom<=1} onClick={()=>changeZoom(zoom/1.5)}><Icon type="minus"/></button><span>{Math.round(zoom*100)}%</span><button aria-label="放大时间轴" disabled={zoom>=16} onClick={()=>changeZoom(zoom*1.5)}><Icon type="plus"/></button><button onClick={()=>{changeZoom(1);if(viewport.current)viewport.current.scrollLeft=0;}}>适应全程</button></div>
      <button aria-expanded={expanded} onClick={()=>setExpanded(value=>!value)}>{expanded?'收起轨道':'展开轨道'}</button>
      <label className="clip-speed">预览车速 <input aria-label="预览自车速度" type="number" min="0" step=".5" value={egoSpeedMps} onChange={event=>{const value=Number(event.target.value);if(Number.isFinite(value))onSpeed(Math.max(0,value));}}/> m/s</label>
    </div>
    <div className="clip-viewport" ref={viewport}>
      <div className="clip-content" style={{width:labelWidth+trackWidth+20}}>
        <div className="clip-ruler">
          <div className="clip-track-label clip-ruler-label">{rows.length} 个目标 · {runCount} 段</div>
          <div className="clip-ruler-scale" style={{width:trackWidth}} role="slider" aria-label="预览时间" aria-valuemin={0} aria-valuemax={duration} aria-valuenow={end} aria-valuetext={seconds(end)} tabIndex={0}
            onPointerDown={startSeek} onPointerMove={moveSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek}
            onKeyDown={event=>{const delta=event.shiftKey?1:.1;const value=event.key==='Home'?0:event.key==='End'?duration:event.key==='ArrowRight'?end+delta:event.key==='ArrowLeft'?end-delta:null;if(value!==null){event.preventDefault();onTime(Math.max(0,Math.min(duration,value)));}}}>
            {ticks.map(tick=><span className="clip-tick" key={tick} style={{left:tick*scale}}>{seconds(tick)}</span>)}
            <span className="clip-playhead-cap" style={{left:end*scale}}/>
          </div>
        </div>
        <div className="clip-rows" ref={rowsBox} style={{position:'relative'}}>
          <div className="sb-phase" style={{marginLeft:labelWidth-132,width:trackWidth+132}}>
          <div className="sb-phase-head">
            <strong>Phase · 场景</strong><em className="sb-tg t">Start: 场景启动时</em><span>顺序由触发条件决定，不是泳道上下顺序 · 点击段块编辑</span>
          </div>
          <div className="clip-row clip-ego-row">
            <div className="clip-track-label"><strong>自车参照</strong><span>恒定参考速度</span></div>
            <div className="clip-lane" data-row="ego" style={{width:trackWidth,backgroundSize:`${step*scale}px 100%`}} onPointerDown={startSeek} onPointerMove={moveSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek}><div className="clip-ego-strip">{egoSpeedMps.toFixed(1)} m/s <span>· {(egoSpeedMps*3.6).toFixed(0)} km/h</span></div></div>
          </div>
          {rows.map(row=><div key={row.object.id} className={`clip-row ${selectedId===row.object.id?'selected-track':''}`} style={{'--track-color':row.color} as CSSProperties}>
            <button className="clip-track-label" onClick={()=>onSelect(row.object.id)} aria-pressed={selectedId===row.object.id}><strong><i style={{background:row.color}}/>目标 #{row.object.id}</strong><span>{row.clips.filter(c=>c.kind==='run').length} 段 · {seconds(row.clips.at(-1)?.end??0)}</span></button>
            <div className="clip-lane" data-row={row.object.id} style={{width:trackWidth,backgroundSize:`${step*scale}px 100%`}} onPointerDown={startSeek} onPointerMove={moveSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek}>
              {row.spawnT!=null&&<span className="sb-spawn" style={{left:row.spawnT*scale}} title={`spawn ${seconds(row.spawnT)}`}><i/></span>}
              {row.clips.map((clip,ci)=>{
                const isRun=clip.kind==='run';
                const name=isRun?(names[clip.motion??'']??clip.motion):clip.kind==='coast'?'滑行待触发':clip.kind==='absent'?'待生成':'待命';
                const chosen=selection?.id===row.object.id&&selection.index===clip.index&&isRun;
                const active=end>=clip.start&&end<clip.end;
                const gesturing=drag?.objectId===row.object.id&&drag.index===clip.index&&drag.moved&&isRun;
                const dur=gesturing&&drag?.kind==='resize'?drag.duration:clip.end-clip.start;
                const nextRun=row.clips.find(c=>c.kind==='run'&&c.start>=clip.end-1e-9);
                return <button key={ci} data-clip={`${row.object.id}:${isRun?clip.index:'enter'}`} className={`behavior-clip sb-${clip.kind} ${chosen?'selected-clip':''} ${active?'active-clip':''} ${isRun&&editable?'editable-clip':''} ${gesturing&&drag?.kind==='move'?'dragging':''}`} aria-pressed={chosen} aria-label={`目标 ${row.object.id} ${name} ${seconds(clip.start)}至${seconds(clip.start+dur)}`} title={`目标 #${row.object.id} · ${name}\n${seconds(clip.start)}–${seconds(clip.start+dur)}${isRun&&editable?'\n拖动本体重排 · 拖右缘改时长':''}`} style={{left:clip.start*scale,width:Math.max(2,dur*scale-2)}} onPointerDown={event=>{if(!isRun)return;event.stopPropagation();beginClipDrag(event,'move',row.object.id,clip.index,clip.end-clip.start);}} onClick={()=>{if(suppressClick.current){suppressClick.current=false;return;}setSelection({id:row.object.id,index:isRun?clip.index:(nextRun?.index??-1)});onSelect(row.object.id);onTime(clip.start);if(isRun||nextRun)onActionSelect(row.object.id,isRun?clip.index:nextRun!.index);}}>
                  {isRun&&trigBadge(clip.trigger)}<strong>{name}<em>{seconds(dur)}</em></strong>
                  {isRun&&editable&&<span className="clip-grip" title="拖动改时长" onPointerDown={event=>{event.stopPropagation();beginClipDrag(event,'resize',row.object.id,clip.index,clip.end-clip.start);}}/>}
                </button>;
              })}
              {drag?.moved&&drag.kind==='move'&&drag.objectId===row.object.id&&(()=>{const others=row.clips.filter(clip=>clip.kind==='run'&&clip.index!==drag.index);const boundary=others.slice(0,drag.insert).reduce((sum,clip)=>sum+clip.end-clip.start,0);return <span className="clip-drop" style={{left:boundary*scale}}/>;})()}
            </div>
          </div>)}
          {!rows.length&&<p className="clip-empty">添加目标与动作后，故事板将在这里按触发因果展开。</p>}
          </div>
          {story?.stop
            ? <div className="sb-end" style={{marginLeft:labelWidth,width:trackWidth}}>
                <strong>⛔ END CONDITIONS · 停止：</strong>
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
                <em className="sb-tg stop">StopTrigger</em>
                <button aria-label="移除停止条件" onClick={()=>onStop?.(undefined)}>×</button>
              </div>
            : <button className="sb-end-add" style={{marginLeft:labelWidth}} onClick={()=>onStop?.(stopDefaults({}))}>+ END CONDITIONS（显式停止条件）</button>}
          <svg className="sb-arrows" width={labelWidth+trackWidth+20} height={rowsBox.current?.offsetHeight??200} aria-hidden="true">
            <defs><marker id="sb-ah" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="6" markerHeight="6" orient="auto"><path d="M0 0L8 4L0 8z" fill="#2563eb"/></marker></defs>
            {arrows.map((a,i)=><g key={i}><path d={a.d} fill="none" stroke="#2563eb" strokeWidth="1.3" markerEnd="url(#sb-ah)"/><text x={a.x} y={a.y} fontSize="9" fill="#1d4ed8">{a.label}</text></g>)}
          </svg>
          <div className="clip-playhead" style={{left:labelWidth+end*scale}}/>
        </div>
      </div>
    </div>
    <div className="sb-bottom"><span>播放头</span><input aria-label="播放头" type="range" min={0} max={duration} step={0.5} value={end} onChange={e=>onTime(Number(e.target.value))}/><span>t = {end.toFixed(1)} s</span></div>
    <div className="sb-legend">
      <span><i style={{background:'#fff'}}/>执行段</span>
      <span><i className="lg-coast"/>武装等待（世界系滑行）</span>
      <span><i style={{background:'#fdf8ec',borderColor:'#e7d9be'}}/>⊙ 空间圆</span>
      <span><i style={{background:'#eff4ff',borderColor:'#cfe0f7'}}/>⏱ 时间 / ⚡ 事件链</span>
      <span style={{color:'#157347'}}>┃ spawn/进圆标记</span>
      <span style={{color:'#1d4ed8'}}>→ 事件依赖（谁等谁）</span>
    </div>
    <div className="clip-footer" role="status">{selected&&selection?<span>目标 #{selection.id} · 段 {selected.index+1} {names[selected.motion??'']??selected.motion} · {seconds(selected.start)}–{seconds(selected.end)}</span>:<span>{editLocked?'用例抽屉展开：拖拽已锁定':'点击段块编辑触发与动作 · 斜纹=武装等待滑行 · 拖右缘改时长 · 空格播放/暂停'}</span>}<span>⊙空间圆 ⏱时间 事件链 · 蓝箭头=事件依赖 · 编排预览非运行记录</span></div>
  </section>;
}
