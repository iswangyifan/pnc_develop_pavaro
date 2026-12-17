import {useId, type PointerEvent, type KeyboardEvent} from 'react';
import type {buildSpatioTemporalSeries} from './future-trajectory.mjs';

type Series=ReturnType<typeof buildSpatioTemporalSeries>;
type Sample=Series['samples'][number];
type ChartKind='gap'|'lateral';
type SharedProps={
  series:Series;
  timeSec:number;
  durationSec:number;
  hoverTimeSec:number|null;
  onTime:(t:number)=>void;
  onHoverTime:(t:number|null)=>void;
};
const W=360,H=158,pad={l:40,r:12,t:17,b:24};
const clamp=(value:number,min:number,max:number)=>Math.max(min,Math.min(max,value));
const fmt=(value:number,digits=1)=>Number(value.toFixed(digits)).toString();

function sampleAt(samples:Sample[],t:number):Sample|null{
  if(!samples.length)return null;
  let right=samples.findIndex(sample=>sample.t>=t);
  if(right<0)right=samples.length-1;
  const left=Math.max(0,right-1),a=samples[left],b=samples[right];
  if(left===right||b.t-a.t<1e-9)return a;
  const ratio=clamp((t-a.t)/(b.t-a.t),0,1);
  return {
    t,alive:ratio<.5?a.alive:b.alive,
    gapM:a.gapM+(b.gapM-a.gapM)*ratio,yM:a.yM+(b.yM-a.yM)*ratio,
    speedMps:a.speedMps+(b.speedMps-a.speedMps)*ratio,
    relSpeedMps:a.relSpeedMps+(b.relSpeedMps-a.relSpeedMps)*ratio,
  };
}

function curvePath(samples:Sample[],key:'gapM'|'yM',xOf:(t:number)=>number,yOf:(value:number)=>number){
  let path='',drawing=false;
  for(const sample of samples){
    if(!sample.alive||!Number.isFinite(sample[key])){drawing=false;continue;}
    path+=`${drawing?'L':'M'}${xOf(sample.t).toFixed(2)} ${yOf(sample[key]).toFixed(2)}`;
    drawing=true;
  }
  return path;
}

function Chart({kind,...props}:SharedProps&{kind:ChartKind}){
  const {series,timeSec,durationSec,hoverTimeSec,onTime,onHoverTime}=props;
  const id=useId().replace(/:/g,'');
  const duration=Math.max(.0001,durationSec),xOf=(t:number)=>pad.l+clamp(t/duration,0,1)*(W-pad.l-pad.r);
  const range=kind==='gap'?series.gapRange:series.yRange;
  const low=range[0],high=range[1],span=Math.max(.0001,high-low);
  const yOf=(value:number)=>pad.t+(high-value)/span*(H-pad.t-pad.b);
  const key=kind==='gap'?'gapM':'yM';
  const color=kind==='gap'?'#2563eb':'#d97706';
  const activeT=clamp(hoverTimeSec??timeSec,0,durationSec),active=sampleAt(series.samples,activeT);
  const timeTicks=Array.from({length:5},(_,index)=>durationSec*index/4);
  const valueTicks=Array.from({length:4},(_,index)=>low+(high-low)*index/3);
  const path=curvePath(series.samples,key,xOf,yOf);
  const activeValue=active?.alive?active[key]:null;
  function timeFromPointer(event:PointerEvent<SVGSVGElement>){
    const rect=event.currentTarget.getBoundingClientRect();
    const x=(event.clientX-rect.left)/Math.max(1,rect.width)*W;
    return clamp((x-pad.l)/(W-pad.l-pad.r)*durationSec,0,durationSec);
  }
  function keySeek(event:KeyboardEvent<SVGSVGElement>){
    const step=event.shiftKey?1:.1;
    const value=event.key==='Home'?0:event.key==='End'?durationSec:event.key==='ArrowLeft'?timeSec-step:event.key==='ArrowRight'?timeSec+step:null;
    if(value==null)return;
    event.preventDefault();onTime(clamp(value,0,durationSec));
  }
  return <figure className={`st-chart st-chart-${kind}`}>
    <figcaption><strong>{kind==='gap'?'纵向间距 Δx(t)':'横向位置 y(t)'}</strong><span>{kind==='gap'?'m · 相对自车':'m · 自车道中心为 0'}</span></figcaption>
    <svg viewBox={`0 0 ${W} ${H}`} preserveAspectRatio="none" role="slider" tabIndex={0} aria-label={`${kind==='gap'?'纵向间距':'横向位置'}时间曲线，方向键跳转预览`} aria-valuemin={0} aria-valuemax={durationSec} aria-valuenow={activeT}
      onPointerMove={event=>onHoverTime(timeFromPointer(event))} onPointerLeave={()=>onHoverTime(null)}
      onClick={event=>onTime(timeFromPointer(event))} onKeyDown={keySeek}>
      <defs><clipPath id={`${id}-plot`}><rect x={pad.l} y={pad.t} width={W-pad.l-pad.r} height={H-pad.t-pad.b}/></clipPath></defs>
      <rect className="st-plot-bg" x={pad.l} y={pad.t} width={W-pad.l-pad.r} height={H-pad.t-pad.b}/>
      {kind==='lateral'&&<rect x={pad.l} y={yOf(series.laneHalfWidth)} width={W-pad.l-pad.r} height={Math.max(0,yOf(-series.laneHalfWidth)-yOf(series.laneHalfWidth))} fill="#2563eb" opacity=".055" pointerEvents="none"/>}
      <g clipPath={`url(#${id}-plot)`}>
        {series.cutWindows.map((window,index)=><g key={`${window.start}-${index}`}>
          <rect x={xOf(window.start)} y={pad.t} width={Math.max(1,xOf(window.end)-xOf(window.start))} height={H-pad.t-pad.b} fill="#f59e0b" opacity=".16"/>
          <text className="st-window-label" x={(xOf(window.start)+xOf(window.end))/2} y={pad.t+10} textAnchor="middle">{window.label}</text>
        </g>)}
      </g>
      <g className="st-grid-lines">
        {valueTicks.map((value,index)=><g key={index}><line x1={pad.l} x2={W-pad.r} y1={yOf(value)} y2={yOf(value)}/><text x={pad.l-5} y={yOf(value)+3} textAnchor="end">{fmt(value,Math.abs(high-low)<10?1:0)}</text></g>)}
        {timeTicks.map((value,index)=><g key={index}><line x1={xOf(value)} x2={xOf(value)} y1={H-pad.b} y2={H-pad.b+3}/><text x={xOf(value)} y={H-7} textAnchor="middle">{fmt(value)}s</text></g>)}
      </g>
      {kind==='lateral'&&<g className="st-lane-guides" clipPath={`url(#${id}-plot)`}>
        {[-series.laneHalfWidth,series.laneHalfWidth].map(value=><g key={value}><line x1={pad.l} x2={W-pad.r} y1={yOf(value)} y2={yOf(value)}/><text x={pad.l+4} y={yOf(value)-3}>车道线 {value>0?'+':''}{value.toFixed(2)}m</text></g>)}
        <line className="st-zero-line" x1={pad.l} x2={W-pad.r} y1={yOf(0)} y2={yOf(0)}/><text x={W-pad.r-4} y={yOf(0)-4} textAnchor="end">自车道中心 y=0</text>
      </g>}
      {path&&<path d={path} fill="none" stroke={color} strokeWidth="2.3" strokeLinecap="round" strokeLinejoin="round" clipPath={`url(#${id}-plot)`} pointerEvents="none"/>}
      {kind==='gap'&&series.minGap&&<g className="st-min-gap" pointerEvents="none">
        <circle cx={xOf(series.minGap.t)} cy={yOf(series.minGap.gapM)} r="3.4"/>
        <text x={clamp(xOf(series.minGap.t)+6,pad.l+4,W-pad.r-64)} y={clamp(yOf(series.minGap.gapM)-7,pad.t+10,H-pad.b-4)}>最小 {series.minGap.gapM.toFixed(1)}m</text>
      </g>}
      {timeSec>=0&&timeSec<=durationSec&&<g className="st-current-cursor" pointerEvents="none"><line x1={xOf(timeSec)} x2={xOf(timeSec)} y1={pad.t} y2={H-pad.b}/></g>}
      {hoverTimeSec!=null&&hoverTimeSec>=0&&hoverTimeSec<=durationSec&&<g className="st-hover-cursor" pointerEvents="none"><line x1={xOf(hoverTimeSec)} x2={xOf(hoverTimeSec)} y1={pad.t} y2={H-pad.b}/></g>}
      {activeValue!=null&&<g className="st-active-value" pointerEvents="none">
        <circle cx={xOf(activeT)} cy={yOf(activeValue)} r="4" fill={color}/>
        <rect x={clamp(xOf(activeT)-37,pad.l,W-pad.r-76)} y={clamp(yOf(activeValue)-23,pad.t+1,H-pad.b-18)} width="76" height="17" rx="4"/>
        <text x={clamp(xOf(activeT),pad.l+38,W-pad.r-38)} y={clamp(yOf(activeValue)-11.5,pad.t+12.5,H-pad.b-6.5)} textAnchor="middle">{kind==='gap'?activeValue.toFixed(1)+' m':'y='+activeValue.toFixed(2)+'m'}</text>
      </g>}
    </svg>
  </figure>;
}

export function SpatioTemporalPanel({series,onClose,...props}:SharedProps&{series:Series|null;onClose:()=>void}){
  return <section className="spatio-panel" aria-label="规控时空双图">
    <header><div><strong>规控时空曲线</strong>{series?.targetId!=null&&<span>目标 {series.targetName} · 悬停联动主画布与时间轴，点击曲线跳转</span>}</div><div className="st-legend"><span><i className="current"/>当前 {props.timeSec.toFixed(2)}s</span>{props.hoverTimeSec!=null&&<span><i className="hover"/>悬停 {props.hoverTimeSec.toFixed(2)}s</span>}<button aria-label="收起时空曲线" onClick={onClose}>收起 ×</button></div></header>
    {series?.targetId!=null&&series.samples.some(sample=>sample.alive)?<div className="st-grid"><Chart kind="gap" {...props} series={series}/><Chart kind="lateral" {...props} series={series}/></div>:<div className="st-empty">当前没有可用的目标轨迹。请先添加并选中目标车辆；若目标设置了生成条件，请确认它在预览时段内实际出现。</div>}
  </section>;
}
