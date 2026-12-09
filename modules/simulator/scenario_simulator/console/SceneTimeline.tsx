import {useEffect, useMemo, useRef, useState, type CSSProperties, type PointerEvent} from 'react';
import type {VirtualScenePreviewProps} from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import {objectActions} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import './timeline.css';

const colors=['#b45309','#0e7490','#7e22ce','#be185d','#15803d'];
const names:Record<string,string>={MOVE_TO:'移动到',STATIC_WORLD:'世界静止',CUT_IN:'切入',CUT_OUT:'切出',CONSTANT_VELOCITY:'匀速',DECELERATE:'减速',ACCELERATE:'加速',BRAKE:'制动',CRUISE:'巡航',REAR_APPROACH:'后方接近'};
const labelWidth=132;
const seconds=(value:number)=>`${Number(value.toFixed(2))} s`;
function Icon({type}:{type:'play'|'pause'|'reset'|'plus'|'minus'|'previous'|'next'}){
  const paths={play:'M8 5l11 7-11 7z',pause:'M8 5v14M16 5v14',reset:'M4 10a8 8 0 1 1 1 8M4 4v6h6',plus:'M5 12h14M12 5v14',minus:'M5 12h14',previous:'M6 5v14M18 5l-9 7 9 7',next:'M18 5v14M6 5l9 7-9 7'};
  return <svg viewBox="0 0 24 24" width="15" height="15" fill="none" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><path d={paths[type]}/></svg>;
}

type ClipDrag={kind:'move'|'resize';objectId:number;index:number;pointerId:number;startX:number;origDuration:number;duration:number;insert:number;moved:boolean};
export function SceneTimeline({scene,timeSec,durationSec,egoSpeedMps,playing,onTime,onTogglePlay,onReset,onSpeed,selectedId,onSelect,onActionSelect,onActionDuration,onActionReorder,editLocked}:VirtualScenePreviewProps & {selectedId:number|null;onSelect:(id:number)=>void;onActionSelect:(id:number,index:number)=>void}){
  const viewport=useRef<HTMLDivElement>(null);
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
  const scale=Math.min(120000,Math.max(120,width-labelWidth-20)*zoom)/duration;
  const trackWidth=duration*scale;
  const rows=useMemo(()=>scene?.objects.map((object,i)=>{
    let begin=0;
    return {object,color:colors[i%colors.length],clips:objectActions(object).map((action,index)=>{
      const start=begin;begin+=Math.max(0,action.duration_sec);
      return {action,index,start,end:begin};
    })};
  })??[],[scene]);
  const selected=rows.find(row=>row.object.id===selection?.id)?.clips.find(clip=>clip.index===selection?.index);
  // 使用 1/2/5 刻度，缩放后仍保持可读；刻度数受可视宽度限制。
  const idealStep=70/scale,power=10**Math.floor(Math.log10(idealStep));
  const step=([1,2,5,10].find(value=>value*power>=idealStep)??10)*power;
  const ticks=Array.from({length:Math.min(2000,Math.floor(duration/step)+1)},(_,i)=>i*step);
  useEffect(()=>{const node=viewport.current;if(!node)return;const observer=new ResizeObserver(()=>setWidth(node.clientWidth));observer.observe(node);setWidth(node.clientWidth);return()=>observer.disconnect();},[]);
  useEffect(()=>{setSelection(null);setZoom(1);if(viewport.current)viewport.current.scrollLeft=0;},[scene?.id]);
  useEffect(()=>{if(!playing||!viewport.current||dragging)return;const node=viewport.current,x=end*scale;if(x<node.scrollLeft||x>node.scrollLeft+node.clientWidth-labelWidth-24)node.scrollLeft=Math.max(0,x-40);},[playing,end,scale,dragging]);
  useEffect(()=>{
    if(!dragging)return;
    // 部分浏览器在重绘期间会释放捕获；在轨道外仍能结束本次定位。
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
        const others=(rows.find(row=>row.object.id===d.objectId)?.clips??[]).filter(clip=>clip.index!==d.index);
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
  function seek(event:PointerEvent<HTMLElement>){const node=viewport.current;if(!node)return;const x=event.clientX-node.getBoundingClientRect().left+node.scrollLeft-labelWidth;onTime(Math.max(0,Math.min(duration,x/scale)));}
  function startSeek(event:PointerEvent<HTMLElement>){if(event.button!==0)return;event.preventDefault();dragPointer.current=event.pointerId;event.currentTarget.setPointerCapture(event.pointerId);setDragging(true);seek(event);}
  function moveSeek(event:PointerEvent<HTMLElement>){if(dragPointer.current===event.pointerId)seek(event);}
  function stopSeek(event:PointerEvent<HTMLElement>){if(dragPointer.current===event.pointerId&&event.type!=='pointercancel')seek(event);dragPointer.current=null;if(event.currentTarget.hasPointerCapture(event.pointerId))event.currentTarget.releasePointerCapture(event.pointerId);setDragging(false);}
  function changeZoom(next:number){const node=viewport.current;const current=zoom;setZoom(Math.max(1,Math.min(16,next)));if(node){const bounded=Math.max(1,Math.min(16,next));node.scrollLeft=node.scrollLeft*bounded/current;}}
  function stepTime(delta:number){if(playing)onTogglePlay();onTime(Math.max(0,Math.min(duration,end+delta)));}
  return <section className={`clip-timeline ${expanded?'expanded':''}`} style={{'--track-label-width':`${labelWidth}px`} as CSSProperties} aria-label="多轨行为时间轴">
    <div className="clip-toolbar">
      <strong>行为时间轴</strong>
      <div className="clip-transport"><button aria-label="复位预览" title="回到起点" onClick={onReset}><Icon type="reset"/></button><button aria-label="后退 0.1 秒" disabled={end<=0} onClick={()=>stepTime(-.1)}><Icon type="previous"/></button><button className="clip-play" aria-label={playing?'暂停预览':'播放预览'} aria-keyshortcuts="Space" title="播放/暂停（空格）" onClick={onTogglePlay}><Icon type={playing?'pause':'play'}/></button><button aria-label="前进 0.1 秒" disabled={end>=duration} onClick={()=>stepTime(.1)}><Icon type="next"/></button><output aria-label="当前预览时间">{end.toFixed(2)} <span>/ {duration.toFixed(2)} s</span></output></div>
      <div className="clip-zoom"><button aria-label="缩小时间轴" disabled={zoom<=1} onClick={()=>changeZoom(zoom/1.5)}><Icon type="minus"/></button><span>{Math.round(zoom*100)}%</span><button aria-label="放大时间轴" disabled={zoom>=16} onClick={()=>changeZoom(zoom*1.5)}><Icon type="plus"/></button><button onClick={()=>{changeZoom(1);if(viewport.current)viewport.current.scrollLeft=0;}}>适应全程</button></div>
      <button aria-expanded={expanded} onClick={()=>setExpanded(value=>!value)}>{expanded?'收起轨道':'展开轨道'}</button>
      <label className="clip-speed">预览车速 <input aria-label="预览自车速度" type="number" min="0" step=".5" value={egoSpeedMps} onChange={event=>{const value=Number(event.target.value);if(Number.isFinite(value))onSpeed(Math.max(0,value));}}/> m/s</label>
    </div>
    <div className="clip-viewport" ref={viewport}>
      <div className="clip-content" style={{width:labelWidth+trackWidth+20}}>
        <div className="clip-ruler">
          <div className="clip-track-label clip-ruler-label">{rows.length} 个目标 · {rows.reduce((sum,row)=>sum+row.clips.length,0)} 段</div>
          <div className="clip-ruler-scale" style={{width:trackWidth}} role="slider" aria-label="预览时间" aria-valuemin={0} aria-valuemax={duration} aria-valuenow={end} aria-valuetext={seconds(end)} tabIndex={0}
            onPointerDown={startSeek} onPointerMove={moveSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek}
            onKeyDown={event=>{const delta=event.shiftKey?1:.1;const value=event.key==='Home'?0:event.key==='End'?duration:event.key==='ArrowRight'?end+delta:event.key==='ArrowLeft'?end-delta:null;if(value!==null){event.preventDefault();onTime(Math.max(0,Math.min(duration,value)));}}}>
            {ticks.map(tick=><span className="clip-tick" key={tick} style={{left:tick*scale}}>{seconds(tick)}</span>)}
            <span className="clip-playhead-cap" style={{left:end*scale}}/>
          </div>
        </div>
        <div className="clip-rows">
          <div className="clip-row clip-ego-row">
            <div className="clip-track-label"><strong>自车参照</strong><span>恒定参考速度</span></div>
            <div className="clip-lane" style={{width:trackWidth,backgroundSize:`${step*scale}px 100%`}} onPointerDown={startSeek} onPointerMove={moveSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek}><div className="clip-ego-strip">{egoSpeedMps.toFixed(1)} m/s <span>· {(egoSpeedMps*3.6).toFixed(0)} km/h</span></div></div>
          </div>
          {rows.map(row=><div key={row.object.id} className={`clip-row ${selectedId===row.object.id?'selected-track':''}`} style={{'--track-color':row.color} as CSSProperties}>
            <button className="clip-track-label" onClick={()=>onSelect(row.object.id)} aria-pressed={selectedId===row.object.id}><strong><i style={{background:row.color}}/>目标 #{row.object.id}</strong><span>{row.clips.length} 段 · {seconds(row.clips.at(-1)?.end??0)}</span></button>
            <div className="clip-lane" style={{width:trackWidth,backgroundSize:`${step*scale}px 100%`}} onPointerDown={startSeek} onPointerMove={moveSeek} onPointerUp={stopSeek} onPointerCancel={stopSeek}>
              {row.clips.map(clip=>{const name=names[clip.action.motion]??clip.action.motion,chosen=selection?.id===row.object.id&&selection.index===clip.index;const active=end>=clip.start&&end<clip.end;const details=clip.action.motion==='MOVE_TO'?`→ (${clip.action.target_x_m}, ${clip.action.target_y_m}) m`:clip.action.motion==='STATIC_WORLD'?'固定世界位置':clip.action.frame==='WORLD'?'世界坐标系':'自车相对坐标';
                const gesturing=drag?.objectId===row.object.id&&drag.index===clip.index&&drag.moved;
                const dur=gesturing&&drag?.kind==='resize'?drag.duration:clip.end-clip.start;
                return <button key={clip.index} className={`behavior-clip ${chosen?'selected-clip':''} ${active?'active-clip':''} ${clip.action.motion==='STATIC_WORLD'?'static-clip':''} ${editable?'editable-clip':''} ${gesturing&&drag?.kind==='move'?'dragging':''}`} aria-pressed={chosen} aria-label={`目标 ${row.object.id} 动作 ${clip.index+1} ${name} ${seconds(clip.start)}至${seconds(clip.start+dur)}`} title={`目标 #${row.object.id} · 动作 ${clip.index+1} ${name}\n${seconds(clip.start)}–${seconds(clip.start+dur)} · 时长 ${seconds(dur)}\n${details}${editable?'\n拖动本体重排 · 拖右缘改时长':''}`} style={{left:clip.start*scale,width:Math.max(2,dur*scale-2)}} onPointerDown={event=>{event.stopPropagation();beginClipDrag(event,'move',row.object.id,clip.index,clip.end-clip.start);}} onClick={()=>{if(suppressClick.current){suppressClick.current=false;return;}setSelection({id:row.object.id,index:clip.index});onSelect(row.object.id);onTime(clip.start);onActionSelect(row.object.id,clip.index);}}>
                  <strong>{name}<em>{seconds(dur)}</em></strong><span>{seconds(clip.start)} – {seconds(clip.start+dur)}</span><small>{details}</small>
                  {editable&&<span className="clip-grip" title="拖动改时长" onPointerDown={event=>{event.stopPropagation();beginClipDrag(event,'resize',row.object.id,clip.index,clip.end-clip.start);}}/>}
                </button>;
              })}
              {drag?.moved&&drag.kind==='move'&&drag.objectId===row.object.id&&(()=>{const others=row.clips.filter(clip=>clip.index!==drag.index);const boundary=others.slice(0,drag.insert).reduce((sum,clip)=>sum+clip.end-clip.start,0);return <span className="clip-drop" style={{left:boundary*scale}}/>;})()}
            </div>
          </div>)}
          {!rows.length&&<p className="clip-empty">添加目标与动作后，多段行为将在这里按时间顺序展开。</p>}
          <div className="clip-playhead" style={{left:labelWidth+end*scale}}/>
        </div>
      </div>
    </div>
    <div className="clip-footer" role="status">{selected&&selection?<span>目标 #{selection.id} · 动作 {selected.index+1} {names[selected.action.motion]??selected.action.motion} · {seconds(selected.start)}–{seconds(selected.end)} · 时长 {seconds(selected.end-selected.start)}</span>:<span>{editLocked?'用例抽屉展开：拖拽已锁定，返回场景编辑后可拖':editable?'点击行为段查看属性 · 拖片段重排 · 拖右缘改时长 · 拖动刻度定位 · 空格播放/暂停':'点击行为段查看属性 · 拖动刻度定位 · 空格播放/暂停'}</span>}<span>编排预览，非运行记录</span></div>
  </section>;
}
