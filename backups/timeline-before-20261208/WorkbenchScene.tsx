import { useEffect, useId, useMemo, useRef, useState } from 'react';
import type { VirtualScenePreviewProps } from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import { objectActions, simulateVirtualScene, virtualObjectPathInVehicle } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import { buildRoadLayout } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneScenery';
import { worldToEgoLocal } from '../../../safety_guardian/tools/visualizer/web/src/scene/egoViewTransform';
import type { Environment } from './CaseExecution';

const palette=['#b45309','#0e7490','#7e22ce','#be185d','#15803d'];
const actionNames:Record<string,string>={MOVE_TO:'移动到',STATIC_WORLD:'世界静止',CUT_IN:'切入',CUT_OUT:'切出',CONSTANT_VELOCITY:'匀速',DECELERATE:'减速',ACCELERATE:'加速',BRAKE:'制动',CRUISE:'巡航',REAR_APPROACH:'后方接近'};
type Point={x:number;y:number};
function ToolIcon({kind}:{kind:'play'|'pause'|'reset'|'fit'|'measure'|'home'|'plus'|'minus'}) {
  const d={play:'M8 5l11 7-11 7z',pause:'M8 5v14M16 5v14',reset:'M4 10a8 8 0 1 1 1 8M4 4v6h6',fit:'M8 3H3v5M16 3h5v5M3 16v5h5M21 16v5h-5',measure:'M3 17L17 3l4 4L7 21zM8 12l3 3M12 8l3 3',home:'M3 12l9-9 9 9M6 10v10h12V10',plus:'M5 12h14M12 5v14',minus:'M5 12h14'}[kind];
  return <svg viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><path d={d}/></svg>;
}

export function WorkbenchScene({selectedId,onSelect,caseEnvironment,...props}:VirtualScenePreviewProps & {selectedId:number|null;onSelect:(id:number)=>void;caseEnvironment?:Environment|null}) {
  const {scene,road,timeSec,durationSec,egoSpeedMps,playing,onTime,onTogglePlay,onReset,onSpeed}=props;
  const [size,setSize]=useState({w:900,h:500});
  const [camera,setCamera]=useState({zoom:1,x:25,y:0,follow:true});
  const [grid,setGrid]=useState(true),[pathsOn,setPathsOn]=useState(true),[boxesOn,setBoxesOn]=useState(false);
  const [measuring,setMeasuring]=useState(false),[measure,setMeasure]=useState<Point[]>([]);
  const [hover,setHover]=useState<Point|null>(null);
  const plot=useRef<SVGSVGElement>(null), drag=useRef<{id:number;start:Point;center:Point}|null>(null);
  const id=useId().replace(/:/g,'');
  const layout=useMemo(()=>{
    if(!caseEnvironment)return buildRoadLayout(road);
    const e=caseEnvironment,w=e.lane_width_m;
    const left=(e.lane_count-e.ego_lane+.5)*w,right=(e.ego_lane-.5)*w;
    return {...buildRoadLayout({left_lane_count:0,right_lane_count:e.lane_count}),leftEdge:left,rightEdge:right,solidLines:[{y:left,color:'#74849b',width:.16},{y:-right,color:'#74849b',width:.16}],yellowLines:[],dashedYs:Array.from({length:Math.max(0,Math.min(5,e.lane_count-1))},(_,i)=>(i+1-e.ego_lane+.5)*w)};
  },[road,caseEnvironment]);
  const poses=useMemo(()=>scene?simulateVirtualScene(scene,egoSpeedMps,timeSec).objects:[],[scene,egoSpeedMps,timeSec]);
  const paths=useMemo(()=>scene?.objects.map(o=>virtualObjectPathInVehicle(o,egoSpeedMps))??[],[scene,egoSpeedMps]);
  const current=poses.find(o=>o.id===selectedId);
  const scale=Math.max(1,size.w/110)*camera.zoom;
  const origin={x:size.w/2-camera.x*scale,y:size.h/2+camera.y*scale};
  const point=(p:Point)=>({x:origin.x+p.x*scale,y:origin.y-p.y*scale});
  const view=useRef({camera,size,scale,origin});view.current={camera,size,scale,origin};
  const minX=-origin.x/scale,maxX=(size.w-origin.x)/scale,minY=(origin.y-size.h)/scale,maxY=origin.y/scale;
  const step=scale>7?5:scale>3?10:20;
  const xs=Array.from({length:Math.min(250,Math.ceil((maxX-minX)/step)+1)},(_,i)=>(Math.ceil(minX/step)+i)*step);
  const ys=Array.from({length:Math.min(200,Math.ceil((maxY-minY)/step)+1)},(_,i)=>(Math.ceil(minY/step)+i)*step);
  const pointer=(event:{clientX:number;clientY:number})=>{
    const r=plot.current!.getBoundingClientRect(),v=view.current;
    return {x:((event.clientX-r.left)/r.width*v.size.w-v.origin.x)/v.scale,y:(v.origin.y-(event.clientY-r.top)/r.height*v.size.h)/v.scale};
  };
  useEffect(()=>{setCamera({zoom:1,x:25,y:0,follow:true});setMeasure([]);},[scene?.id]);
  useEffect(()=>{
    const element=plot.current;if(!element)return;
    const resize=()=>setSize({w:element.clientWidth,h:element.clientHeight});
    resize();const observer=new ResizeObserver(resize);observer.observe(element);
    const wheel=(event:WheelEvent)=>{
      event.preventDefault();const p=pointer(event),v=view.current;
      const zoom=Math.max(.25,Math.min(12,v.camera.zoom*Math.exp(-event.deltaY*.0015))),ratio=v.camera.zoom/zoom;
      setCamera({zoom,x:p.x+(v.camera.x-p.x)*ratio,y:p.y+(v.camera.y-p.y)*ratio,follow:false});
    };
    element.addEventListener('wheel',wheel,{passive:false});
    return()=>{observer.disconnect();element.removeEventListener('wheel',wheel);};
  },[]);
  const zoom=(factor:number)=>setCamera(v=>({...v,zoom:Math.max(.25,Math.min(12,v.zoom*factor))}));
  const fit=()=>{
    const pts=[{x:-12,y:-layout.rightEdge-2},{x:12,y:layout.leftEdge+2},...paths.flat()];
    const x0=Math.min(...pts.map(p=>p.x))-8,x1=Math.max(...pts.map(p=>p.x))+8,y0=Math.min(...pts.map(p=>p.y))-3,y1=Math.max(...pts.map(p=>p.y))+3;
    setCamera({zoom:Math.max(.25,Math.min(12,Math.min((size.w-100)/(x1-x0),(size.h-100)/(y1-y0))/(size.w/110))),x:(x0+x1)/2,y:(y0+y1)/2,follow:false});
  };
  const box=(x:number,y:number,heading:number,length:number,width:number,color:string,opacity=1)=>{
    // 与 SG 相同的世界→自车变换用于保持轮廓坐标语义；当前预览自车锚点为原点。
    const p=point(worldToEgoLocal({x,y},{x:0,y:0,heading:0})),l=length*scale,w=width*scale;
    return <g transform={`translate(${p.x} ${p.y}) rotate(${-heading*180/Math.PI})`} opacity={opacity}>
      <rect x={-l/2} y={-w/2} width={l} height={w} fill={color} fillOpacity=".09" stroke={color} strokeWidth="1.7"/>
      <path d={`M${l/2-l*.24} ${-w/2}v${w}M${l/2-l*.24} 0h${l*.2}m-${l*.09} -${w*.18}l${l*.09} ${w*.18}-${l*.09} ${w*.18}`} fill="none" stroke={color} strokeWidth="1.1"/>
    </g>;
  };
  const distance=measure.length===2?Math.hypot(measure[1].x-measure[0].x,measure[1].y-measure[0].y):null;
  const rulerLength=[10,5,2,1,.5,.2,.1].find(length=>length*scale<=85)??.1;
  return <section className="workbench-scene" aria-label="场景主视图">
    <div className="scene-stage">
      <svg ref={plot} viewBox={`0 0 ${size.w} ${size.h}`} role="img" aria-label="场景编排俯视图" className={measuring?'measure-mode':''}
        onPointerDownCapture={e=>{if(measuring&&e.button===0){e.preventDefault();e.stopPropagation();const p=pointer(e);setMeasure(old=>old.length===1?[old[0],p]:[p]);}}}
        onPointerDown={e=>{if(e.button!==0||measuring)return;drag.current={id:e.pointerId,start:pointer(e),center:{x:camera.x,y:camera.y}};e.currentTarget.setPointerCapture(e.pointerId);}}
        onPointerMove={e=>{const p=pointer(e);setHover(p);if(drag.current?.id===e.pointerId){const d=drag.current;setCamera(v=>({...v,x:v.x+d.start.x-p.x,y:v.y+d.start.y-p.y,follow:false}));}}}
        onPointerUp={e=>{drag.current=null;if(e.currentTarget.hasPointerCapture(e.pointerId))e.currentTarget.releasePointerCapture(e.pointerId);}}
        onPointerCancel={()=>{drag.current=null;}} onPointerLeave={()=>setHover(null)}>
        <defs>{palette.map((color,i)=><marker key={i} id={`${id}-${i}`} viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5" markerHeight="5" orient="auto"><path d="M1 1l8 4-8 4" fill="none" stroke={color} strokeWidth="1.6"/></marker>)}</defs>
        <rect width={size.w} height={size.h} fill="#f5f7fb"/>
        {grid&&<g stroke="#dce3ed" strokeWidth=".7">{xs.map(x=><line key={`x${x}`} x1={point({x,y:0}).x} x2={point({x,y:0}).x} y1="0" y2={size.h}/>)}{ys.map(y=><line key={`y${y}`} x1="0" x2={size.w} y1={point({x:0,y}).y} y2={point({x:0,y}).y}/>)}</g>}
        {layout.solidLines.map((l,i)=><line key={`s${i}`} x1="0" x2={size.w} y1={point({x:0,y:l.y}).y} y2={point({x:0,y:l.y}).y} stroke="#74849b" strokeWidth="1.4"/>)}
        {layout.yellowLines.map((l,i)=><line key={`y${i}`} x1="0" x2={size.w} y1={point({x:0,y:l.y}).y} y2={point({x:0,y:l.y}).y} stroke="#ae965b" strokeWidth="1"/>)}
        {layout.dashedYs.map(y=><line key={y} x1={-(egoSpeedMps*timeSec*scale)%(12*scale)} x2={size.w+12*scale} y1={point({x:0,y}).y} y2={point({x:0,y}).y} stroke="#9aa8ba" strokeDasharray={`${4*scale} ${8*scale}`} strokeWidth="1"/>)}
        {pathsOn&&paths.map((path,i)=><polyline key={i} points={path.map(p=>{const q=point(p);return `${q.x},${q.y}`;}).join(' ')} fill="none" stroke={palette[i%palette.length]} strokeWidth={selectedId===scene?.objects[i].id?2:1.2} strokeDasharray="4 4" opacity={selectedId===scene?.objects[i].id?1:.45} markerEnd={`url(#${id}-${i%palette.length})`}/>)}
        {boxesOn&&scene?.objects.map((o,i)=>[1,2,3,4].map(dt=>{
          const p=simulateVirtualScene({...scene,objects:[o]},egoSpeedMps,timeSec+dt).objects[0];
          return p.alive?<g key={`${o.id}-${dt}`}>{box(p.x,p.y,p.heading,p.length,p.width,palette[i%palette.length],.18)}</g>:null;
        }))}
        {box(2.8,0,0,8,2.55,'#2563eb')}
        <text x={point({x:2.8,y:0}).x} y={point({x:0,y:0}).y-2.55*scale/2-9} textAnchor="middle" fill="#1d4ed8" fontSize="11">自车 · {egoSpeedMps.toFixed(1)} m/s</text>
        {poses.map((o,i)=>o.alive?<g key={o.id} onPointerDown={e=>{if(!measuring){e.stopPropagation();onSelect(o.id);}}} className="scene-object">
          {box(o.x,o.y,o.heading,o.length,o.width,palette[i%palette.length])}
          {selectedId===o.id&&<circle cx={point(o).x} cy={point(o).y} r={Math.hypot(o.length,o.width)*scale/2+5} fill="none" stroke={palette[i%palette.length]} strokeDasharray="3 4" opacity=".5"/>}
          <text x={point(o).x} y={point(o).y-(o.length*Math.abs(Math.sin(o.heading))+o.width*Math.abs(Math.cos(o.heading)))*scale/2-10} textAnchor="middle" fill={palette[i%palette.length]} fontSize="11">#{o.id} · {o.speed.toFixed(1)} m/s</text>
        </g>:null)}
        {measure.map((p,i)=><circle key={i} cx={point(p).x} cy={point(p).y} r="4" fill="#172033" stroke="#fff"/>)}
        {measure.length===2&&<g><line x1={point(measure[0]).x} y1={point(measure[0]).y} x2={point(measure[1]).x} y2={point(measure[1]).y} stroke="#172033" strokeWidth="1.4"/><text x={(point(measure[0]).x+point(measure[1]).x)/2} y={(point(measure[0]).y+point(measure[1]).y)/2-8} fill="#172033" fontSize="12">{distance!.toFixed(2)} m</text></g>}
        <g transform={`translate(${size.w-110} ${size.h-26})`} stroke="#667085" fill="#667085"><path d={`M0 -4v4h${rulerLength*scale}v-4`} fill="none"/><text x={rulerLength*scale/2} y="-8" textAnchor="middle" stroke="none" fontSize="10">{rulerLength} m</text></g>
      </svg>
      <div className="scene-floating scene-state"><strong>场景编排预览</strong><span>相对自车 · +X 向前 / +Y 向左</span><div><b>{timeSec.toFixed(2)} s</b><span>{caseEnvironment?'独立初速':'预览车速'} {egoSpeedMps.toFixed(1)} m/s</span></div>{caseEnvironment&&<p>局部车道/车速与完整用例同步；实际尺寸与地图见独立运行</p>}{current&&<p>目标 #{current.id}　{current.alive?`x ${current.x.toFixed(1)} · y ${current.y.toFixed(1)} m`:'动作已结束'}</p>}</div>
      <div className="scene-floating scene-tools">
        <button aria-label="放大场景" onClick={()=>zoom(1.25)}><ToolIcon kind="plus"/></button><span>{Math.round(camera.zoom*100)}%</span><button aria-label="缩小场景" onClick={()=>zoom(.8)}><ToolIcon kind="minus"/></button>
        <button aria-label="回到自车" onClick={()=>setCamera({zoom:1,x:25,y:0,follow:true})}><ToolIcon kind="home"/></button><button aria-label="适应全部轨迹" onClick={fit}><ToolIcon kind="fit"/></button>
        <button aria-label="测距" aria-pressed={measuring} onClick={()=>setMeasuring(v=>!v)}><ToolIcon kind="measure"/></button><button onClick={()=>setMeasure([])} disabled={!measure.length}>清除测距</button>
      </div>
      <div className="scene-floating scene-layers"><strong>图层</strong><label><input type="checkbox" checked={grid} onChange={e=>setGrid(e.target.checked)}/>坐标网格</label><label><input type="checkbox" checked={pathsOn} onChange={e=>setPathsOn(e.target.checked)}/>配置动作轨迹</label><label><input type="checkbox" checked={boxesOn} onChange={e=>setBoxesOn(e.target.checked)}/>未来占用示意</label></div>
      <div className="scene-coordinate">{measuring?'在画面上点选两点测量距离':hover?`x ${hover.x.toFixed(2)} m　y ${hover.y.toFixed(2)} m`:'滚轮缩放 · 拖动画布 · 点击目标检查属性'}</div>
    </div>
    <div className="scene-timeline">
      <div className="timeline-toolbar"><strong>动作时间轴</strong><button aria-label={playing?'暂停预览':'播放预览'} onClick={onTogglePlay}><ToolIcon kind={playing?'pause':'play'}/></button><button aria-label="复位预览" onClick={onReset}><ToolIcon kind="reset"/></button><span>{timeSec.toFixed(1)} / {durationSec.toFixed(1)} s</span><input aria-label="预览时间" type="range" min="0" max={durationSec} step=".05" value={Math.min(timeSec,durationSec)} onChange={e=>onTime(Number(e.target.value))}/><label>预览车速 <input aria-label="预览自车速度" type="number" min="0" step=".5" value={egoSpeedMps} onChange={e=>{const v=Number(e.target.value);if(Number.isFinite(v))onSpeed(Math.max(0,v));}}/> m/s</label></div>
      <div className="timeline-tracks">{scene?.objects.map((o,i)=>{
        let start=0;
        return <div className={`timeline-row ${selectedId===o.id?'selected':''}`} key={o.id}><button onClick={()=>onSelect(o.id)} style={{color:palette[i%palette.length]}}>目标 #{o.id}</button><div className="timeline-track"><i className="timeline-cursor" style={{left:`${timeSec/durationSec*100}%`}}/>{objectActions(o).map((action,j)=>{
          const begin=start;start+=Math.max(0,action.duration_sec);
          return <button key={j} title={`${actionNames[action.motion]??action.motion} ${begin.toFixed(1)}–${start.toFixed(1)}s`} style={{left:`${begin/durationSec*100}%`,width:`${Math.max(0,action.duration_sec)/durationSec*100}%`,color:palette[i%palette.length]}} onClick={()=>{onSelect(o.id);onTime(begin);}}>{j+1} {actionNames[action.motion]??action.motion}</button>;
        })}</div></div>;
      })}{!scene?.objects.length&&<p className="scene-empty">从右侧添加目标，开始编排场景。</p>}</div>
    </div>
  </section>;
}
