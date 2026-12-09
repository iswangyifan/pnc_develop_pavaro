import { useEffect, useId, useMemo, useRef, useState } from 'react';
import type { VirtualScenePreviewProps } from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import { simulateVirtualScene, virtualObjectPathInVehicle } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import { buildRoadLayout } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneScenery';
import './ego-preview.css';

const COLORS = ['#b45309', '#0e7490', '#7e22ce', '#be185d'];
function Icon({name}: {name: 'play'|'pause'|'reset'|'fit'|'plus'|'minus'}) {
  const paths = {play:'M8 5l11 7-11 7z',pause:'M8 5v14M16 5v14',reset:'M4 10a8 8 0 1 1 1 8M4 4v6h6',fit:'M8 3H3v5M16 3h5v5M3 16v5h5M21 16v5h-5',plus:'M5 12h14M12 5v14',minus:'M5 12h14'};
  return <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.7" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><path d={paths[name]}/></svg>;
}

function Vehicle({x,y,length,width,heading,color,selected,ego,onSelect,scale}: {
  x:number;y:number;length:number;width:number;heading:number;color:string;selected:boolean;ego?:boolean;onSelect?:()=>void;scale:number;
}) {
  const l=length*scale,w=width*scale;
  return <g transform={`translate(${x} ${y}) rotate(${-heading*180/Math.PI})`} onPointerDown={event=>{event.stopPropagation();onSelect?.();}} className="ego-vehicle">
    {selected && <rect x={-l/2-4} y={-w/2-4} width={l+8} height={w+8} rx="5" fill="none" stroke={color} strokeDasharray="3 3" opacity=".65"/>}
    <rect x={-l/2} y={-w/2} width={l} height={w} rx={Math.min(4,w*.16)} fill={color} stroke="#fff" strokeWidth="1.4"/>
    <rect x={l*.15} y={-w*.35} width={l*.19} height={w*.7} rx="1.3" fill="#fff" opacity=".82"/>
    <path d={`M${-l*.3},${-w*.32}H${l*.05}V${w*.32}H${-l*.3}Z`} fill="#fff" opacity=".17"/>
    {[-1,1].map(side=><g key={side} stroke="#344054" strokeWidth="2.2" strokeLinecap="round"><path d={`M${-l*.29} ${side*w*.5}h${l*.13}M${l*.25} ${side*w*.5}h${l*.13}`}/></g>)}
    <path d={`M${l/2-2} ${-w*.25}v${w*.5}`} stroke="#fff" strokeWidth="1.7"/>
    {ego && <circle cx={-2.8*scale} r="2" fill="#fff"/>}
  </g>;
}

export function EgoPreview(props: VirtualScenePreviewProps) {
  const {scene,road,egoSpeedMps,timeSec,durationSec,playing,onSpeed,onTime,onTogglePlay,onReset}=props;
  const svg=useRef<SVGSVGElement>(null);
  const uid=useId().replace(/:/g,'');
  const [size,setSize]=useState({w:900,h:300});
  const [camera,setCamera]=useState<{zoom:number;x?:number;y?:number}>({zoom:1});
  const [fitAll,setFitAll]=useState(false);
  const [grid,setGrid]=useState(true), [pathsVisible,setPathsVisible]=useState(true);
  const [selectedId,setSelectedId]=useState<number|null>(null);
  const [cursor,setCursor]=useState<{x:number;y:number}|null>(null);
  const [dragging,setDragging]=useState(false);
  const [legendOpen,setLegendOpen]=useState(true);
  const drag=useRef<{id:number;x:number;y:number;cx:number;cy:number}|null>(null);
  const layout=useMemo(()=>buildRoadLayout(road),[road]);
  const paths=useMemo(()=>scene?.objects.map(o=>virtualObjectPathInVehicle(o,egoSpeedMps))??[],[scene,egoSpeedMps]);
  const objects=useMemo(()=>scene?simulateVirtualScene(scene,egoSpeedMps,timeSec).objects:[],[scene,egoSpeedMps,timeSec]);
  const selected=objects.find(o=>o.id===selectedId)??objects[0];
  const extent=useMemo(()=>{
    const spawn=scene?simulateVirtualScene(scene,egoSpeedMps,0).objects:[];
    const pts=fitAll?paths.flat():spawn.filter(p=>p.x>-30&&p.x<140&&Math.abs(p.y)<30);
    return {minX:Math.min(-16,...pts.map(p=>p.x))-6,maxX:Math.max(65,...pts.map(p=>p.x))+10,
      minY:Math.min(-layout.rightEdge,...pts.map(p=>p.y))-2,maxY:Math.max(layout.leftEdge,...pts.map(p=>p.y))+2};
  },[paths,layout,fitAll,scene,egoSpeedMps]);
  const fit=Math.max(.1,Math.min((size.w-80)/(extent.maxX-extent.minX),(size.h-64)/(extent.maxY-extent.minY)));
  const scale=fit*camera.zoom;
  const center={x:camera.x??(extent.minX+extent.maxX)/2,y:camera.y??(extent.minY+extent.maxY)/2};
  const px=(x:number)=>size.w/2+(x-center.x)*scale;
  const py=(y:number)=>size.h/2-(y-center.y)*scale;
  const current=useRef({scale,center,size,fit,camera});
  current.current={scale,center,size,fit,camera};
  const bounds={minX:center.x-size.w/(2*scale),maxX:center.x+size.w/(2*scale),minY:center.y-size.h/(2*scale),maxY:center.y+size.h/(2*scale)};
  const tickStep=scale>5?10:scale>2?20:50;
  const ticks=Array.from({length:Math.min(200,Math.ceil((bounds.maxX-bounds.minX)/tickStep)+1)},(_,i)=>(Math.ceil(bounds.minX/tickStep)+i)*tickStep).filter(x=>x<bounds.maxX);
  useEffect(()=>{setCamera({zoom:1});setFitAll(false);setSelectedId(null);setCursor(null);},[scene?.id]);
  useEffect(()=>{
    if(!svg.current)return;
    const el=svg.current;
    const resize=()=>setSize({w:Math.max(1,el.clientWidth),h:Math.max(1,el.clientHeight)});
    resize();const observer=new ResizeObserver(resize);observer.observe(el);
    const wheel=(event:WheelEvent)=>{
      event.preventDefault();const v=current.current,r=el.getBoundingClientRect();
      const sx=(event.clientX-r.left)/r.width*v.size.w,sy=(event.clientY-r.top)/r.height*v.size.h;
      const x=v.center.x+(sx-v.size.w/2)/v.scale,y=v.center.y-(sy-v.size.h/2)/v.scale;
      const zoom=Math.min(10,Math.max(.4,v.camera.zoom*Math.exp(-event.deltaY*.0015)));
      const s=v.fit*zoom;
      setCamera({zoom,x:x-(sx-v.size.w/2)/s,y:y+(sy-v.size.h/2)/s});
    };
    el.addEventListener('wheel',wheel,{passive:false});
    return()=>{observer.disconnect();el.removeEventListener('wheel',wheel);};
  },[]);
  const endDrag=(event:React.PointerEvent<SVGSVGElement>)=>{
    drag.current=null;setDragging(false);
    if(event.currentTarget.hasPointerCapture(event.pointerId))event.currentTarget.releasePointerCapture(event.pointerId);
  };
  const zoomBy=(factor:number)=>setCamera(v=>({...v,zoom:Math.max(.4,Math.min(10,v.zoom*factor))}));
  const scaleLength=scale>6?10:20;
  return <section className="ego-preview" aria-label="自车系工程预览">
    <header className="ego-preview-head"><div><strong>自车系预览</strong><span>二维俯视 · 场景编排</span></div><div className="ego-preview-tools">
      <button type="button" aria-label="缩小预览" onClick={()=>zoomBy(.8)}><Icon name="minus"/></button>
      <span className="ego-preview-zoom">{Math.round(camera.zoom*100)}%</span>
      <button type="button" aria-label="放大预览" onClick={()=>zoomBy(1.25)}><Icon name="plus"/></button>
      <button type="button" aria-label="回到自车" title="回到自车" onClick={()=>{setFitAll(false);setCamera({zoom:1});}}><Icon name="reset"/></button>
      <button type="button" aria-label="适应全部轨迹" title="适应全部轨迹" onClick={()=>{setFitAll(true);setCamera({zoom:1});}}><Icon name="fit"/></button>
    </div></header>
    <div className="ego-preview-plot">
      <svg ref={svg} viewBox={`0 0 ${size.w} ${size.h}`} role="img" aria-label="自车、目标与动作轨迹俯视图" className={dragging?'is-dragging':''}
        onPointerDown={event=>{if(event.button!==0)return;const r=event.currentTarget.getBoundingClientRect();drag.current={id:event.pointerId,x:event.clientX,y:event.clientY,cx:center.x,cy:center.y};event.currentTarget.setPointerCapture(event.pointerId);setDragging(true);event.preventDefault();}}
        onPointerMove={event=>{
          const r=event.currentTarget.getBoundingClientRect();
          const x=(event.clientX-r.left)/r.width*size.w,y=(event.clientY-r.top)/r.height*size.h;
          setCursor({x:center.x+(x-size.w/2)/scale,y:center.y-(y-size.h/2)/scale});
          if(drag.current?.id===event.pointerId){
            const d=drag.current;
            setCamera(v=>({...v,x:d.cx-(event.clientX-d.x)/r.width*size.w/scale,y:d.cy+(event.clientY-d.y)/r.height*size.h/scale}));
          }
        }} onPointerUp={endDrag} onPointerCancel={endDrag} onPointerLeave={()=>{if(!drag.current)setCursor(null);}}>
        <defs>{COLORS.map((color,i)=><marker key={i} id={`${uid}-arrow-${i}`} viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M1 1l8 4-8 4" fill="none" stroke={color} strokeWidth="1.7"/></marker>)}</defs>
        <rect width={size.w} height={size.h} fill="#f8fafc"/>
        {layout.motorRects.map((r,i)=><rect key={i} x="0" y={py(r.y+r.height)} width={size.w} height={r.height*scale} fill={i?'#e2e8f0':'#edf1f6'}/>)}
        {layout.nonMotorRects.map((r,i)=><rect key={i} x="0" y={py(r.y+r.height)} width={size.w} height={r.height*scale} fill="#e8f0ed"/>)}
        {grid && <g stroke="#cbd5e1" strokeWidth=".6" opacity=".7">{ticks.map(x=><line key={x} x1={px(x)} x2={px(x)} y1="28" y2={size.h-28} strokeDasharray="2 5"/>)}</g>}
        {layout.solidLines.map((l,i)=><line key={i} x1="0" x2={size.w} y1={py(l.y)} y2={py(l.y)} stroke="#94a3b8" strokeWidth="1.1"/>)}
        {layout.yellowLines.map((l,i)=><line key={i} x1="0" x2={size.w} y1={py(l.y)} y2={py(l.y)} stroke="#b7974b" strokeWidth="1.1"/>)}
        {layout.dashedYs.map(y=><line key={y} x1={px(bounds.minX)-(egoSpeedMps*timeSec*scale)%(12*scale)} x2={size.w+12*scale} y1={py(y)} y2={py(y)} stroke="#94a3b8" strokeWidth="1" strokeDasharray={`${4*scale} ${8*scale}`}/>)}
        {3.75*scale>=21 ? layout.labels.filter(l=>py(l.y)>42&&py(l.y)<size.h-38).map((l,i)=><g key={i} opacity=".8"><rect x="8" y={py(l.y)-9} width="81" height="18" rx="3" fill="#fff"/><text x="15" y={py(l.y)+3} fill="#475467" fontSize="10">{l.text.replace('自车','本车道')}</text></g>) :
          <g className="ego-lane-summary"><rect x="9" y="33" width="170" height="20" rx="4" fill="#fff" stroke="#d6dce5"/><text x="17" y="47" fontSize="10" fill="#475467">车道参照　对向 {layout.leftLaneCount} / 同向 {layout.rightLaneCount}（含自车）</text></g>}
        <line x1={px(0)} x2={px(0)} y1="28" y2={size.h-28} stroke="#2563eb" strokeWidth="1" strokeDasharray="3 5" opacity=".3"/>
        {pathsVisible && paths.map((path,i)=><g key={i} opacity={!selected||selected.id===scene?.objects[i].id?1:.45}>
          <polyline points={path.map(p=>`${px(p.x)},${py(p.y)}`).join(' ')} stroke={COLORS[i%COLORS.length]} fill="none" strokeWidth="1.7" strokeDasharray="5 4" markerEnd={`url(#${uid}-arrow-${i%COLORS.length})`}/>
          {path.length>0 && <circle cx={px(path[0].x)} cy={py(path[0].y)} r="3" fill="#fff" stroke={COLORS[i%COLORS.length]}/>}</g>)}
        <Vehicle x={px(2.8)} y={py(0)} length={8} width={2.55} heading={0} color="#2563eb" selected={false} ego scale={scale}/>
        <g><rect x={px(2.8)-38} y={py(0)-2.55*scale/2-24} width="76" height="18" rx="4" fill="#fff" stroke="#d6dce5"/><text x={px(2.8)} y={py(0)-2.55*scale/2-11} textAnchor="middle" fontSize="10" fill="#1d4ed8">自车 · {egoSpeedMps.toFixed(1)} m/s</text></g>
        {objects.map((o,i)=>o.alive?<g key={o.id}>
          <Vehicle x={px(o.x)} y={py(o.y)} length={o.length} width={o.width} heading={o.heading} color={COLORS[i%COLORS.length]} selected={selected?.id===o.id} scale={scale} onSelect={()=>setSelectedId(o.id)}/>
          <g transform={`translate(${px(o.x)} ${py(o.y)-(o.length*Math.abs(Math.sin(o.heading))+o.width*Math.abs(Math.cos(o.heading)))*scale/2-23})`}><rect x="-38" width="76" height="18" rx="4" fill="#fff" stroke="#d6dce5"/><text y="12" textAnchor="middle" fontSize="10" fill={COLORS[i%COLORS.length]}>目标 #{o.id}</text></g>
        </g>:null)}
        <rect width={size.w} height="26" fill="#f8fafc" opacity=".96"/>
        {ticks.map(x=><g key={x}><line x1={px(x)} x2={px(x)} y1="21" y2="26" stroke="#94a3b8"/><text x={px(x)} y="15" textAnchor="middle" fontSize="10" fill="#667085">{x} m</text></g>)}
        <g transform={`translate(${size.w-28-scaleLength*scale} ${size.h-17})`} fill="#475467" stroke="#475467"><path d={`M0 -4v4h${scaleLength*scale}v-4`} fill="none"/><text x={scaleLength*scale/2} y="-7" textAnchor="middle" stroke="none" fontSize="10">{scaleLength} m</text></g>
        <text x="14" y={size.h-14} fontSize="10" fill="#667085">+X 前向 →　+Y 左侧 ↑</text>
      </svg>
      <div className={"ego-legend-panel"+(legendOpen?"":" collapsed")}>
        <button type="button" className="ego-legend-toggle" onClick={()=>setLegendOpen(v=>!v)} aria-label="折叠图例">{legendOpen?'▾':'▸'} 图例 / 参照</button>
        {legendOpen&&<div className="ego-legend-body">
          <div className="ego-legend-row"><span className="ego-legend-dot" style={{background:'#2563eb'}}/>自车（本车道 y=0）</div>
          <div className="ego-legend-row">车道参照　对向 {layout.leftLaneCount} / 同向 {layout.rightLaneCount}（含自车）</div>
          <div className="ego-legend-row">+X 前向 · +Y 左倒 · 比例尺见右下</div>
          {objects.map((o,i)=><div className="ego-legend-row" key={o.id}><span className="ego-legend-dot" style={{background:COLORS[i%COLORS.length]}}/>目标 #{o.id}{!o.alive?' · 已结束':''}</div>)}
        </div>}
      </div>
      {!scene?.objects.length && <div className="ego-preview-empty">添加目标后，在此查看位置与运动轨迹</div>}
    </div>
    <div className="ego-preview-readout"><div className="ego-targets"><span className="ego-legend-dot" style={{background:'#2563eb'}}/>自车{objects.map((o,i)=><button key={o.id} aria-pressed={selected?.id===o.id} onClick={()=>setSelectedId(o.id)}><span className="ego-legend-dot" style={{background:COLORS[i%COLORS.length]}}/>#{o.id}{!o.alive?' · 已结束':''}</button>)}</div>
      <span className="ego-coordinates">{selected?.alive?`目标 #${selected.id}　x ${selected.x.toFixed(1)} m　y ${selected.y.toFixed(1)} m　v ${selected.speed.toFixed(1)} m/s`:'当前无活动目标'}</span>
    </div>
    <div className="ego-preview-playback"><button className="ego-play" onClick={onTogglePlay} aria-label={playing?'暂停预览':'播放预览'}><Icon name={playing?'pause':'play'}/></button><button onClick={onReset} aria-label="复位预览"><Icon name="reset"/></button><span className="ego-time">{timeSec.toFixed(1)} <small>/ {durationSec.toFixed(1)} s</small></span>
      <input type="range" aria-label="预览时间" min="0" max={durationSec} step="0.05" value={Math.min(timeSec,durationSec)} onChange={event=>onTime(Number(event.target.value))}/>
      <label className="ego-speed">自车 <input aria-label="预览自车速度" type="number" min="0" step="0.5" value={egoSpeedMps} onChange={event=>{const v=Number(event.target.value);if(Number.isFinite(v))onSpeed(Math.max(0,v));}}/> m/s</label>
    </div>
    <footer className="ego-preview-footer"><div><label><input type="checkbox" checked={grid} onChange={event=>setGrid(event.target.checked)}/>坐标网格</label><label><input type="checkbox" checked={pathsVisible} onChange={event=>setPathsVisible(event.target.checked)}/>动作轨迹</label></div><span>{cursor?`x ${cursor.x.toFixed(1)} · y ${cursor.y.toFixed(1)} m`:'滚轮缩放 · 拖动平移 · 点击目标查看'}</span></footer>
  </section>;
}
