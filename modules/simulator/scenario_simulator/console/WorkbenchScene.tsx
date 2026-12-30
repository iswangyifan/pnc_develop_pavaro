import { useEffect, useId, useMemo, useRef, useState } from 'react';
import type { VirtualScenePreviewProps } from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import { objectPathInScene, simulateVirtualScene, type VirtualSceneConfig, type VirtualSceneObjectConfig, type VirtualSimPose } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import { buildRoadLayout } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneScenery';
import { buildStoryboard, objectActions, previewLongitudinalGap, setPreviewEgoGeometry } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import { buildLeadPreview,sampleLeadPreview,storyboardEventTimes } from './lead-actions.mjs';
import {RoadPicker, LeaderSetup, type SceneSetup} from './SceneSetup';
import {formatKph} from './EgoInspector';
import {ObjectPanel} from './ObjectPanel';
import './trial.css';
import { SceneTimeline } from './SceneTimeline';
import { useWorkbenchTrial } from './WorkbenchTrialContext';
import { RealTrialCharts } from './RealTrialCharts';
import { TemplatePanel, type TemplateWorkflowProps } from './TemplatePanel';
import {TEMPLATE_BLOCKED_MESSAGE} from './run-blockers.mjs';
import {sampleGroundFuture,extractTrajectoryMilestones,sampleSyncSnapshot,buildSpatioTemporalSeries} from './future-trajectory.mjs';
import {SpatioTemporalPanel} from './SpatioTemporalPanel';
import {transitionError,transitionMap} from './lane-transition.mjs';
import {buildProceduralPreviewMap,isCurvedProceduralRoad,isOsmRoad,resolveOsmRoadConfig} from './road-models.mjs';

const palette=['#b45309','#0e7490','#7e22ce','#be185d','#15803d'];
const visibleRangeM=100;
const trajectoryDeps={simulateVirtualScene,buildStoryboard,objectActions};
// 预览瞬时运动学：模型 pose.speed 仅纵向自身速度，切入横移与航向不在其中。
// 用世界系位置有限差分求瞬时速度矢量，速度大小与航向由它导出，画面与标签才自洽。
function kinematicsAt(scene:VirtualSceneConfig,object:VirtualSceneObjectConfig,egoSpeedMps:number,t:number):VirtualSimPose{
  // 整场景模拟：跟随圆心/主体引用需要其他目标的实时位姿
  const pick=(sim:{objects:VirtualSimPose[]})=>sim.objects.find(o=>o.id===object.id)??sim.objects[0];
  const pose=pick(simulateVirtualScene(scene,egoSpeedMps,t));
  const eps=0.05;
  const next=pick(simulateVirtualScene(scene,egoSpeedMps,t+eps));
  const vx=(next.x-pose.x)/eps+egoSpeedMps,vy=(next.y-pose.y)/eps;
  const speed=Math.hypot(vx,vy);
  return {...pose,speed,heading:speed>1e-6?Math.atan2(vy,vx):pose.heading};
}
type Point={x:number;y:number};
type MapLine={id:number;kind:string;pts:Point[]};
type MapMarking={id:number;kind:'edge'|'divider'|'opposite';pts:Point[];distance:number};
function nearestOnLine(p:Point,points:Point[]){
  let nearest={x:0,y:0,dx:0,dy:0,distance:Infinity};
  for(let i=1;i<points.length;i++){
    const a=points[i-1],b=points[i],dx=b.x-a.x,dy=b.y-a.y;
    const lengthSquared=dx*dx+dy*dy;
    if(lengthSquared===0)continue;
    const t=Math.max(0,Math.min(1,((p.x-a.x)*dx+(p.y-a.y)*dy)/lengthSquared));
    const x=a.x+t*dx,y=a.y+t*dy,distance=Math.hypot(p.x-x,p.y-y);
    if(distance<nearest.distance)nearest={x,y,dx,dy,distance};
  }
  return nearest;
}
function ToolIcon({kind}:{kind:'play'|'pause'|'reset'|'fit'|'measure'|'home'|'plus'|'minus'}) {
  const d={play:'M8 5l11 7-11 7z',pause:'M8 5v14M16 5v14',reset:'M4 10a8 8 0 1 1 1 8M4 4v6h6',fit:'M8 3H3v5M16 3h5v5M3 16v5h5M21 16v5h-5',measure:'M3 17L17 3l4 4L7 21zM8 12l3 3M12 8l3 3',home:'M3 12l9-9 9 9M6 10v10h12V10',plus:'M5 12h14M12 5v14',minus:'M5 12h14'}[kind];
  return <svg viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><path d={d}/></svg>;
}

export function WorkbenchScene({selectedId,egoSelected=false,roadSelected=false,onSelect,onSelectEgo,onSelectRoad,setup,configuring,templateWorkflow,templateBlocked=false,onObjectMove,...props}:VirtualScenePreviewProps & {selectedId:number|null;egoSelected?:boolean;roadSelected?:boolean;onSelect:(id:number)=>void;onSelectEgo?:()=>void;onSelectRoad?:()=>void;setup:SceneSetup|null;configuring:boolean;templateWorkflow?:TemplateWorkflowProps;templateBlocked?:boolean}) {
  const {road,timeSec,egoSpeedMps}=props;
  const {
    expandedEventIndex,
    showRealOverlay,
    setShowRealOverlay,
    showTriggerZone,
    setShowTriggerZone,
    showRealCharts,
    setShowRealCharts,
    activeOverlay,
    isOverlayStale,
    runningTrial,
    trialError,
    clearTrialError,
    trialBusy,
    startTrial,
    controlTrial,
    setRightTab,
    jumpToRule,
    replayModal,
    openReplayModal,
    seekRef,
  } = useWorkbenchTrial();
  const replayDialogRef = useRef<HTMLDialogElement>(null);
  useEffect(() => {
    seekRef.current = props.onTime;
    return () => { if (seekRef.current === props.onTime) seekRef.current = null; };
  }, [props.onTime, seekRef]);
  useEffect(() => {
    const dlg = replayDialogRef.current;
    if (!dlg) return;
    if (replayModal && !dlg.open) dlg.showModal();
    if (!replayModal && dlg.open) dlg.close();
  }, [replayModal]);
  const [egoGeometry,setEgoGeometry]=useState<{length:number;width:number;center:number}|null>(null);
  // 车型异步到达后，让画布与时间轴都重新计算依赖车身净距的触发时刻。
  const scene=useMemo(()=>props.scene&&egoGeometry?{...props.scene}:props.scene,[props.scene,egoGeometry]);
  const env=setup?.environment;
  const caseEnvironment=env;
  useEffect(()=>{
    if(env&&Math.abs(egoSpeedMps-env.ego_speed_mps)>.001)props.onSpeed(env.ego_speed_mps);
  },[env?.ego_speed_mps]);
  const [leadSize,setLeadSize]=useState({length:16.5,width:2.5});
  const leadEventTimes=useMemo(()=>scene?storyboardEventTimes(buildStoryboard(scene,egoSpeedMps),scene):{},[scene,egoSpeedMps]);
  const leadPreview=useMemo(()=>env?.lead_enabled?buildLeadPreview({...env,ego_speed_mps:egoSpeedMps},env.lead_actions??[],leadEventTimes,{duration_sec:Math.max(env.duration_sec,props.durationSec),allowUnresolved:true}):null,[env,egoSpeedMps,leadEventTimes,props.durationSec]);
  function leadAt(t:number){
    if(!env?.lead_enabled||!leadPreview)return;
    return {...sampleLeadPreview(leadPreview,t),gap:env.lead_gap_m,initial:env.lead_speed_mps,actions:env.lead_actions??[],sections:leadPreview.sections};
  }
  const leader=leadAt(timeSec);
  const editLeader=()=>{
    if(!configuring)plot.current?.closest('.workbench-scene')?.querySelector<HTMLButtonElement>('.lead-toggle')?.click();
  };
  const [horizon,setHorizon]=useState(9);
  const [large,setLarge]=useState(false);
  const [trailer,setTrailer]=useState<{length:number;width:number;center:number}|null>(null);
  useEffect(()=>{
    if(!large)return;
    const exit=(e:KeyboardEvent)=>{if(e.key==='Escape'&&!document.querySelector('dialog[open]'))setLarge(false);};
    window.addEventListener('keydown',exit);
    return()=>window.removeEventListener('keydown',exit);
  },[large]);
  const [size,setSize]=useState({w:900,h:500});
  const [camera,setCamera]=useState({zoom:1,x:30,y:0,follow:true});
  const [grid,setGrid]=useState(true),[pathsOn,setPathsOn]=useState(true),[boxesOn,setBoxesOn]=useState(true);
  const [viewMode,setViewMode]=useState<'ground'|'ego'>(()=>{
    try{return localStorage.getItem('pnc-preview-traj-view')==='ego'?'ego':'ground';}catch{return 'ground';}
  });
  const [spatioOpen,setSpatioOpen]=useState(false);
  const [hoverTimeSec,setHoverTimeSec]=useState<number|null>(null);
  useEffect(()=>{try{localStorage.setItem('pnc-preview-traj-view',viewMode);}catch{/* 隐私模式下仅保持本次会话状态 */}},[viewMode]);
  const [measuring,setMeasuring]=useState(false),[measure,setMeasure]=useState<Point[]>([]);
  const [hover,setHover]=useState<Point|null>(null);
  const [focusedAction,setFocusedAction]=useState<{id:number;index:number}|null>(null);
  function selectVehicle(id:number){setLarge(false);setFocusedAction(null);props.onFocusAction?.(null,null);onSelect(id);}
  const isOsm=caseEnvironment?isOsmRoad(caseEnvironment.road):false;
  const tapered=!!caseEnvironment?.lane_transition&&!transitionError(caseEnvironment);
  const isCurvedProcedural=tapered||!!caseEnvironment&&isCurvedProceduralRoad(caseEnvironment.road);
  const useRealMap=caseEnvironment?(isOsm||isCurvedProcedural):road?.kind==='sim';
  const osmCfg=useMemo(()=>caseEnvironment&&isOsm?resolveOsmRoadConfig(caseEnvironment):null,[caseEnvironment,isOsm]);
  const proceduralMap=useMemo(()=>caseEnvironment&&isCurvedProcedural?(tapered?transitionMap(caseEnvironment):buildProceduralPreviewMap(caseEnvironment)):null,[caseEnvironment,isCurvedProcedural]);
  const [fetchedMapLines,setFetchedMapLines]=useState<MapLine[]|null>(null);
  const [fetchedMapLaneWidth,setFetchedMapLaneWidth]=useState<number|null>(null);
  useEffect(()=>{
    if(!useRealMap||isCurvedProcedural){setFetchedMapLines(null);setFetchedMapLaneWidth(null);return;}
    setFetchedMapLines(null);
    const controller=new AbortController();
    const url=osmCfg
      ? `/api/road-map?osm=${encodeURIComponent(osmCfg.file)}&x=${osmCfg.init_x}&y=${osmCfg.init_y}&heading=${osmCfg.init_heading}&range=550`
      : '/api/map';
    void fetch(url,{signal:controller.signal,cache:'no-store'}).then(async r=>{
      if(!r.ok)return;
      const m=await r.json();
      setFetchedMapLines((m.line??[]).map((l:{id:number;kind:string;point:{x:number;y:number}[]})=>({id:l.id,kind:l.kind,pts:l.point??[]})));
      setFetchedMapLaneWidth(Number.isFinite(m.lane_width)&&m.lane_width>0?m.lane_width:null);
    }).catch(()=>{});
    return()=>controller.abort();
  },[useRealMap,isCurvedProcedural,osmCfg?.file,osmCfg?.init_x,osmCfg?.init_y,osmCfg?.init_heading]);
  const mapLines=useMemo<MapLine[]|null>(()=>{
    if(proceduralMap)return proceduralMap.line.map((l:{id:number;kind:string;point:Point[]})=>({id:l.id,kind:l.kind,pts:l.point}));
    return fetchedMapLines;
  },[proceduralMap,fetchedMapLines]);
  const mapLaneWidth=proceduralMap?proceduralMap.lane_width:fetchedMapLaneWidth;
  // 本地 /api/road-map 与程序化弯道已统一对齐到自车初始系（起点即 (0,0)、车头朝 +X）
  const mapAnchor={x:0,y:0};
  const mapDecorations=useMemo(()=>{
    const markings:MapMarking[]=[],arrows:{id:number;point:Point;angle:number}[]=[];
    const centers=(mapLines??[]).filter(line=>line.kind==='center'&&line.pts.length>1);
    for(const center of centers){
      let distance=0,next=15;
      for(let i=1;i<center.pts.length;i++){
        const a=center.pts[i-1],b=center.pts[i],length=Math.hypot(b.x-a.x,b.y-a.y);
        if(length===0)continue;
        while(next<=distance+length){
          const t=(next-distance)/length;
          arrows.push({id:center.id,point:{x:a.x+(b.x-a.x)*t,y:a.y+(b.y-a.y)*t},angle:-Math.atan2(b.y-a.y,b.x-a.x)*180/Math.PI});
          next+=30;
        }
        distance+=length;
      }
    }
    for(const line of mapLines??[]){
      if(line.kind==='center'||line.pts.length<2)continue;
      const own=centers.find(center=>center.id===line.id);
      let distance=0;
      for(let i=1;i<line.pts.length;i++){
        const a=line.pts[i-1],b=line.pts[i],middle={x:(a.x+b.x)/2,y:(a.y+b.y)/2};
        let kind:MapMarking['kind']='edge';
        if(own&&mapLaneWidth){
          const ownPoint=nearestOnLine(middle,own.pts);
          for(const other of centers){
            if(other.id===line.id)continue;
            const candidate=nearestOnLine(middle,other.pts);
            const across=(candidate.x-middle.x)*(ownPoint.x-middle.x)+(candidate.y-middle.y)*(ownPoint.y-middle.y)<0;
            if(across&&candidate.distance<=mapLaneWidth*.55){
              kind=ownPoint.dx*candidate.dx+ownPoint.dy*candidate.dy<0?'opposite':'divider';
              break;
            }
          }
        }
        const previous=markings[markings.length-1];
        if(i>1&&previous?.id===line.id&&previous.kind===kind)previous.pts.push(b);
        else markings.push({id:line.id,kind,pts:[a,b],distance});
        distance+=Math.hypot(b.x-a.x,b.y-a.y);
      }
    }
    return {markings,arrows};
  },[mapLines,mapLaneWidth]);
  const mapLanes=useMemo(()=>{
    const lanes=new Map<number,{id:number;left?:Point[];right?:Point[];center?:Point[]}>();
    for(const line of mapLines??[]){
      if(!['left','right','center'].includes(line.kind)||line.pts.length<2)continue;
      const lane=lanes.get(line.id)??{id:line.id};
      if(line.kind==='left')lane.left=line.pts;
      if(line.kind==='right')lane.right=line.pts;
      if(line.kind==='center')lane.center=line.pts;
      lanes.set(line.id,lane);
    }
    return [...lanes.values()].map(lane=>{
      if(!lane.left||!lane.right)return {...lane,outline:null};
      // 两侧边界可能采用不同采样数和点序，只对齐端点方向，不改地图坐标。
      const leftEnd=lane.left[lane.left.length-1];
      const rightStart=lane.right[0],rightEnd=lane.right[lane.right.length-1];
      const sameDirection=Math.hypot(leftEnd.x-rightEnd.x,leftEnd.y-rightEnd.y)<=Math.hypot(leftEnd.x-rightStart.x,leftEnd.y-rightStart.y);
      return {...lane,outline:[...lane.left,...(sameDirection?[...lane.right].reverse():lane.right)]};
    });
  },[mapLines]);
  const plot=useRef<SVGSVGElement>(null), drag=useRef<{id:number;start:Point;center:Point}|null>(null);
  const id=useId().replace(/:/g,'');
  const layout=useMemo(()=>{
    if(!caseEnvironment)return buildRoadLayout(road);
    const e=caseEnvironment,w=e.lane_width_m;
    const left=(e.lane_count-e.ego_lane+.5)*w,right=(e.ego_lane-.5)*w;
    return {...buildRoadLayout({left_lane_count:0,right_lane_count:e.lane_count}),leftEdge:left,rightEdge:right,motorLeftEdge:left,motorRightEdge:right,hasNonMotor:false,nonMotorRects:[],labels:Array.from({length:e.lane_count},(_,i)=>({y:(i+1-e.ego_lane)*w,text:`同向车道 ${i+1}`})),solidLines:[{y:left,color:'#fff',width:.16},{y:-right,color:'#fff',width:.16}],yellowLines:[],dashedYs:Array.from({length:Math.max(0,Math.min(5,e.lane_count-1))},(_,i)=>(i+1-e.ego_lane+.5)*w)};
  },[road,caseEnvironment]);
  const poses=useMemo(()=>scene?scene.objects.map(o=>kinematicsAt(scene,o,egoSpeedMps,timeSec)):[],[scene,egoSpeedMps,timeSec]);
  const paths=useMemo(()=>scene?.objects.map(o=>objectPathInScene(scene,o,egoSpeedMps))??[],[scene,egoSpeedMps]);
  const triggerViews=useMemo(()=>scene?simulateVirtualScene(scene,egoSpeedMps,timeSec).triggers:[],[scene,egoSpeedMps,timeSec]);
  const future=useMemo(()=>{
    if(!scene||!boxesOn||viewMode==='ground')return [];
    const span=Math.min(horizon,Math.max(0,props.durationSec-timeSec));
    const frames=Array.from({length:Math.ceil(span*4)+1},(_,i)=>{
      const dt=Math.min(i/4,span);
      return {dt,objects:simulateVirtualScene(scene,egoSpeedMps,timeSec+dt).objects};
    });
    return scene.objects.map((o,i)=>{
      let path='';
      const ghosts: (VirtualSimPose & {dt:number})[]=[];
      let last:Point|undefined;
      frames.forEach(({dt,objects},j)=>{
        const p=objects[i];
        if(!p.alive){last=undefined;return;}
        path+=(last?'L':'M')+p.x+' '+(-p.y);
        if(j===0){last=p;return;}
        if(j%Math.round(horizon*4/3)!==0&&j!==frames.length-1)return;
        if(last&&Math.hypot(last.x-p.x,last.y-p.y)<Math.min(2,p.length*.42))return;
        const prev=frames[j-1].objects[i];
        const dx=p.x-prev.x+egoSpeedMps*(dt-frames[j-1].dt),dy=p.y-prev.y;
        const heading=prev.alive&&Math.hypot(dx,dy)>1e-5?Math.atan2(dy,dx):p.heading;
        ghosts.push({...p,heading,dt});
        last=p;
      });
      return {id:o.id,path,ghosts,type:o.type};
    });
  },[scene,egoSpeedMps,timeSec,horizon,boxesOn,viewMode,props.durationSec]);
  const groundFuture=useMemo(()=>scene&&boxesOn&&viewMode==='ground'?sampleGroundFuture(scene,egoSpeedMps,timeSec,horizon,props.durationSec,trajectoryDeps):{span:0,egoPath:[],tracks:[]},[scene,egoSpeedMps,timeSec,horizon,boxesOn,viewMode,props.durationSec]);
  const milestones=useMemo(()=>scene&&boxesOn&&viewMode==='ground'?extractTrajectoryMilestones(scene,egoSpeedMps,timeSec,horizon,props.durationSec,selectedId,trajectoryDeps):[],[scene,egoSpeedMps,timeSec,horizon,boxesOn,viewMode,props.durationSec,selectedId]);
  const syncSnapshot=useMemo(()=>scene&&hoverTimeSec!=null?sampleSyncSnapshot(scene,egoSpeedMps,hoverTimeSec,timeSec,viewMode,selectedId,trajectoryDeps):null,[scene,egoSpeedMps,hoverTimeSec,timeSec,viewMode,selectedId]);
  const spatioSeries=useMemo(()=>spatioOpen?buildSpatioTemporalSeries(scene,egoSpeedMps,props.durationSec,selectedId,caseEnvironment?.lane_width_m??mapLaneWidth??3.75,trajectoryDeps):null,[scene,egoSpeedMps,props.durationSec,selectedId,caseEnvironment?.lane_width_m,mapLaneWidth,spatioOpen]);
  const current=poses.find(o=>o.id===selectedId);
  const selectedObject=scene?.objects.find(o=>o.id===selectedId);
  const usesRelative=selectedObject&&(selectedObject.circle_trigger?.relative?.length||
    objectActions(selectedObject).some(action=>action.trigger?.relative?.length));
  const clearance=usesRelative&&current?.alive
    ?previewLongitudinalGap(current.x,current.heading,current.length,current.width):null;
  const scale=Math.max(1,size.w/visibleRangeM)*camera.zoom;
  const origin={x:size.w/2-camera.x*scale,y:size.h/2+camera.y*scale};
  const point=(p:Point)=>({x:origin.x+p.x*scale,y:origin.y-p.y*scale});
  const screenPath=(points:Array<Point&{alive?:boolean}>)=>{
    let d='',drawing=false;
    for(const p of points){
      if(p.alive===false){drawing=false;continue;}
      const q=point(p);d+=`${drawing?'L':'M'}${q.x.toFixed(2)} ${q.y.toFixed(2)}`;drawing=true;
    }
    return d;
  };
  const mapPoints=(points:Point[])=>points.map(p=>{
    const q=point({x:p.x-mapAnchor.x-egoSpeedMps*timeSec,y:p.y-mapAnchor.y});
    return `${q.x},${q.y}`;
  }).join(' ');
  const view=useRef({camera,size,scale,origin});view.current={camera,size,scale,origin};
  const [snap,setSnap]=useState(false);
  const snapWidth=snap&&caseEnvironment?.road==='straight'?caseEnvironment.lane_width_m:0;
  function lateral(y:number){
    if(!snapWidth||!caseEnvironment)return Math.round(y*100)/100;
    return Math.min(caseEnvironment.lane_count-caseEnvironment.ego_lane,Math.max(1-caseEnvironment.ego_lane,Math.round(y/snapWidth)))*snapWidth;
  }
  const objDrag=useRef<{id:number;pointerId:number;startX:number;startY:number;origX:number;origY:number;moved:boolean}|null>(null);
  const minX=-origin.x/scale,maxX=(size.w-origin.x)/scale,minY=(origin.y-size.h)/scale,maxY=origin.y/scale;
  const step=scale>7?5:scale>3?10:20;
  const xs=Array.from({length:Math.min(250,Math.ceil((maxX-minX)/step)+1)},(_,i)=>(Math.ceil(minX/step)+i)*step);
  const ys=Array.from({length:Math.min(200,Math.ceil((maxY-minY)/step)+1)},(_,i)=>(Math.ceil(minY/step)+i)*step);
  const pointer=(event:{clientX:number;clientY:number})=>{
    const r=plot.current!.getBoundingClientRect(),v=view.current;
    return {x:((event.clientX-r.left)/r.width*v.size.w-v.origin.x)/v.scale,y:(v.origin.y-(event.clientY-r.top)/r.height*v.size.h)/v.scale};
  };
  const homeX=Math.max(30,(leader?.gap??0)/2);
  const home={zoom:Math.min(1,visibleRangeM/(2*homeX+40)),x:homeX,y:0,follow:true};
  useEffect(()=>{setCamera(home);},[scene?.id,leader?.gap,viewMode]);
  useEffect(()=>{setMeasure([]);setFocusedAction(null);setHoverTimeSec(null);},[scene?.id]);
  useEffect(()=>{
    const controller=new AbortController();
    void fetch('/api/case-defaults',{signal:controller.signal}).then(async response=>{
      if(!response.ok)return;
      const data=await response.json(),tractor=data.truck?.tractor_config;
      const t=data.truck?.trailer_config,hitch=data.truck?.tractor_rear_axle_to_hitch;
      if(t?.length>0&&t.width>0&&Number.isFinite(hitch)&&Number.isFinite(t.wheel_base)){
        // 和 SimConsole 一致，直线初态以牵引点及挂车轴距计算车身中心。
        setTrailer({length:t.length,width:t.width,center:-hitch-t.wheel_base+t.length/2});
      }
      const lead=data.scenario?.lead_vehicle;
      if(lead?.length>0&&lead?.width>0)setLeadSize({length:lead.length,width:lead.width});
      if(tractor&&[tractor.length,tractor.width,tractor.rear_axle_to_center].every(Number.isFinite)&&tractor.length>0&&tractor.width>0){
        const back=tractor.back_overhang_length??(tractor.length/2-tractor.rear_axle_to_center);
        setPreviewEgoGeometry(tractor.length,back);
        setEgoGeometry({length:tractor.length,width:tractor.width,center:tractor.length/2-back});
      }
    }).catch(()=>{});
    return()=>controller.abort();
  },[]);
  useEffect(()=>{
    if(!focusedAction||focusedAction.id!==selectedId)return;
    const handle=requestAnimationFrame(()=>{
      const panel=plot.current?.closest('.scenario-workbench')?.querySelector('.virtual-scene-objects');
      const card=panel?.querySelector('.sb-event-editor');
      if(card&&card.getClientRects().length){card.classList.add('timeline-focused-action');card.scrollIntoView({block:'nearest'});}
    });
    return()=>{cancelAnimationFrame(handle);plot.current?.closest('.scenario-workbench')?.querySelectorAll('.timeline-focused-action').forEach(card=>card.classList.remove('timeline-focused-action'));};
  },[focusedAction,selectedId]);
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
    const groundPoints=viewMode==='ground'&&boxesOn?[
      ...groundFuture.egoPath.map(p=>({x:p.x+ego.center,y:0})),
      ...groundFuture.tracks.flatMap(track=>track.points.filter(p=>p.alive).map(p=>({x:p.worldX,y:p.y}))),
    ]:[];
    const pts=[{x:-12,y:-layout.rightEdge-2},{x:12,y:layout.leftEdge+2},...paths.flat(),...groundPoints,...(leader?[{x:leader.x+leadSize.length/2,y:leader.y},{x:leader.x-leadSize.length/2,y:leader.y}]:[])];
    const x0=Math.min(...pts.map(p=>p.x))-8,x1=Math.max(...pts.map(p=>p.x))+8,y0=Math.min(...pts.map(p=>p.y))-3,y1=Math.max(...pts.map(p=>p.y))+3;
    setCamera({zoom:Math.max(.25,Math.min(12,Math.min((size.w-100)/(x1-x0),(size.h-100)/(y1-y0))/(size.w/visibleRangeM))),x:(x0+x1)/2,y:(y0+y1)/2,follow:false});
  };
  const box=(x:number,y:number,heading:number,length:number,width:number,color:string,opacity=1,type=1)=>{
    const p=point({x,y}),l=length*scale,w=width*scale;
    const vehicle=type===1;
    return <g transform={`translate(${p.x} ${p.y}) rotate(${-heading*180/Math.PI})`} opacity={opacity}>
      <rect x={-l/2} y={-w/2} width={l} height={w} rx={vehicle?Math.min(w*.16,l*.08):Math.min(w*.3,l*.3)} fill={vehicle?'#f5f7fa':color} stroke={color} strokeWidth="1.7"/>
      {vehicle&&length>6?<>
        <rect x={-l*.45} y={-w*.39} width={l*.61} height={w*.78} rx={w*.06} fill="#dbe4ec" stroke={color} strokeWidth="1"/>
        <path d={`M${-l*.35} ${-w*.28}h${l*.4}M${-l*.35} ${w*.28}h${l*.4}`} stroke="#a7bacb" strokeWidth=".7"/>
        <rect x={l*.21} y={-w*.4} width={l*.24} height={w*.8} rx={w*.09} fill={color}/>
        <path d={`M${l*.34} ${-w*.3}h${l*.07}v${w*.6}h-${l*.07}z`} fill="#293f53" stroke="#a3c6e6" strokeWidth=".8"/>
        {[-1,1].flatMap(side=>[-.31,-.18,.3].map(axle=><rect key={`${side}-${axle}`} x={axle*l-l*.04} y={side<0?-w/2:w*.38} width={l*.08} height={w*.12} rx="1" fill="#172534"/>))}
      </>:vehicle&&<>
        {[-1,1].flatMap(side=>[-1,1].map(axle=><rect key={`${side}-${axle}`} x={axle*l*.29-l*.07} y={side<0?-w/2:w*.37} width={l*.14} height={w*.13} rx="1" fill="#172534"/>))}
        <rect x={-l*.27} y={-w*.3} width={l*.46} height={w*.6} rx={w*.12} fill={color} fillOpacity=".34"/>
        <path d={`M${l*.15} ${-w*.31}L${l*.28} ${-w*.24}v${w*.48}l-${l*.13} ${w*.07}z`} fill="#334b5e" stroke="#d4e6ed" strokeWidth=".8"/>
        <path d={`M${-l*.28} ${-w*.27}h${l*.09}v${w*.54}h-${l*.09}z`} fill="#334b5e"/>
        <path d={`M${-l*.03} ${-w*.3}v${w*.6}`} stroke={color} strokeWidth=".7" opacity=".6"/>
        {[-1,1].map(side=><g key={side}><rect x={l*.46} y={side<0?-w*.36:w*.2} width={l*.035} height={w*.16} rx="1" fill="#fbe6a5"/><rect x={-l*.495} y={side<0?-w*.36:w*.2} width={l*.035} height={w*.16} rx="1" fill="#b93d44"/></g>)}
      </>}
    </g>;
  };
  const ghostBox=(x:number,y:number,heading:number,length:number,width:number,color:string,opacity=.45,type=1)=>{
    const q=point({x,y});
    return <g>
      {box(x,y,heading,length,width,color,opacity,type)}
      <rect x={q.x-length*scale/2} y={q.y-width*scale/2} width={length*scale} height={width*scale} rx="3" transform={`rotate(${-heading*180/Math.PI} ${q.x} ${q.y})`} fill={color} fillOpacity={opacity*.08} stroke={color} strokeWidth="1.5" strokeDasharray="5 3" opacity={Math.min(1,opacity+.25)}/>
    </g>;
  };
  const roadTop=point({x:0,y:layout.leftEdge}).y;
  const roadBottom=point({x:0,y:-layout.rightEdge}).y;
  const ego=egoGeometry??{length:7.975,width:2.55,center:2.5335};
  const routeMarks=Array.from({length:Math.min(40,Math.ceil((maxX-minX)/30)+2)},(_,i)=>(Math.floor((minX+egoSpeedMps*timeSec)/30)+i)*30-egoSpeedMps*timeSec);
  const mapDistanceTicks=useMemo(()=>xs.filter(x=>x%10===0).flatMap(x=>{
    const worldX=x+mapAnchor.x+egoSpeedMps*timeSec;
    let lowest=Infinity;
    for(const line of mapLines??[]){
      if(line.kind==='center')continue;
      for(let i=1;i<line.pts.length;i++){
        const a=line.pts[i-1],b=line.pts[i];
        if(worldX<Math.min(a.x,b.x)||worldX>Math.max(a.x,b.x))continue;
        const t=b.x===a.x?0:(worldX-a.x)/(b.x-a.x);
        lowest=Math.min(lowest,a.y+(b.y-a.y)*t);
      }
    }
    return Number.isFinite(lowest)?[{x,y:lowest-mapAnchor.y}]:[];
  }),[mapLines,mapAnchor.x,mapAnchor.y,egoSpeedMps,timeSec,minX,maxX,step]);
  const distance=measure.length===2?Math.hypot(measure[1].x-measure[0].x,measure[1].y-measure[0].y):null;
  const rulerLength=[10,5,2,1,.5,.2,.1].find(length=>length*scale<=85)??.1;
  const cmbTrial = activeOverlay(scene?.id);
  const cmbStale = isOverlayStale(scene,env);
  const cmbRunning = runningTrial && runningTrial.sceneId === scene?.id ? runningTrial : null;
  const otherRunning = runningTrial && runningTrial.sceneId !== scene?.id ? runningTrial : null;

  const activeTrigMeta = useMemo(() => {
    if (!selectedObject) return null;
    const acts = objectActions(selectedObject);
    const idx = expandedEventIndex != null && acts[expandedEventIndex] ? expandedEventIndex : (acts.length > 1 ? 1 : 0);
    const trig = idx === 0 ? selectedObject.circle_trigger : acts[idx]?.trigger;
    const rels = trig?.relative ?? [];
    const gapRule = rels.find(r => r.metric === 'LONGITUDINAL_GAP');
    const latRule = rels.find(r => r.metric === 'LATERAL_DISTANCE');
    return { idx, name: acts[idx]?.name || `事件 ${idx + 1}`, gapRule, latRule };
  }, [selectedObject, expandedEventIndex]);

  const realAtNow = useMemo(() => {
    if (!cmbTrial || !cmbTrial.samples.length) return null;
    const s = cmbTrial.samples;
    let i = 0;
    while (i < s.length - 1 && s[i + 1][0] < timeSec) i++;
    const a = s[i], b = s[Math.min(s.length - 1, i + 1)];
    const span = Math.max(1e-6, b[0] - a[0]);
    const frac = Math.max(0, Math.min(1, (timeSec - a[0]) / span));
    const lerp = (x: number, y: number) => x + (y - x) * frac;
    const realEgoX = lerp(a[1], b[1]);
    const realEgoV = lerp(a[2], b[2]);
    const estEgoX = egoSpeedMps * timeSec;
    const relShiftX = realEgoX - estEgoX;
    const realObjX = a[3] != null && b[3] != null ? lerp(a[3], b[3]) - estEgoX : null;
    const realObjY = a[4] != null && b[4] != null ? lerp(a[4], b[4]) : null;
    const realGap = a[6] != null && b[6] != null ? lerp(a[6], b[6]) : null;
    return { realEgoX, realEgoV, relShiftX, realObjX, realObjY, realGap };
  }, [cmbTrial, timeSec, egoSpeedMps]);

  const selectedObjCheck = useMemo(() => {
    if (!cmbTrial) return null;
    const targetId = selectedObject?.id ?? scene?.objects[0]?.id;
    return cmbTrial.object_checks?.find((c) => c.object_id === targetId) ?? null;
  }, [cmbTrial, selectedObject?.id, scene?.objects]);

  const realTriggerPin = useMemo(() => {
    const activeSamples = selectedObjCheck?.samples?.length ? selectedObjCheck.samples : cmbTrial?.samples;
    const activeTriggerT = selectedObjCheck ? selectedObjCheck.trigger_t : cmbTrial?.trigger_t;
    if (!cmbTrial || activeTriggerT == null || !activeSamples?.length) return null;
    const tt = activeTriggerT;
    let best = activeSamples[0];
    for (const row of activeSamples) {
      if (Math.abs(row[0] - tt) < Math.abs(best[0] - tt)) best = row;
    }
    if (best[3] == null || best[4] == null) return null;
    const estEgoX = egoSpeedMps * timeSec;
    return {
      t: tt,
      objectId: selectedObjCheck?.object_id ?? selectedObject?.id ?? scene?.objects[0]?.id ?? 1,
      x: viewMode === 'ground' ? best[3] - estEgoX : best[3] - best[1],
      y: best[4],
      gap: best[6],
    };
  }, [cmbTrial, selectedObjCheck, selectedObject?.id, scene?.objects, egoSpeedMps, timeSec, viewMode]);

  const realEgoHorizonPath = useMemo(() => {
    if (!cmbTrial || !cmbTrial.samples.length || viewMode !== 'ground') return '';
    const estEgoX = egoSpeedMps * timeSec;
    const pts = cmbTrial.samples
      .filter(row => row[0] >= timeSec - 0.1 && row[0] <= timeSec + horizon + 0.1)
      .map(row => ({ x: row[1] - estEgoX + ego.center, y: 0 }));
    return pts.length >= 2 ? screenPath(pts) : '';
  }, [cmbTrial, egoSpeedMps, timeSec, horizon, viewMode, ego.center, origin.x, origin.y, scale]);

  const runStatusLabel: Record<string, string> = {
    preparing: '正在冷启动独立 PNC',
    running: '真实 PNC 闭环运行中',
    finalizing: '正在汇总核对数据',
  };
  const runningPct = cmbRunning
    ? cmbRunning.status === 'preparing'
      ? Math.min(28, Math.round(8 + cmbRunning.waitSec * 3.5))
      : cmbRunning.status === 'finalizing'
        ? 95
        : Math.max(30, Math.min(92, Math.round(30 + (cmbRunning.elapsedSec / Math.max(1, cmbRunning.durationSec)) * 62)))
    : 0;

  return <section className={`workbench-scene${large?' scene-large':''}${spatioOpen?' spatio-open':''}${showRealCharts&&cmbTrial?' real-charts-open':''}`} aria-label="场景主视图">
    {scene&&setup&&props.onReplaceObjects&&!configuring&&<>
      {templateWorkflow&&<TemplatePanel {...templateWorkflow}/>}
      <ObjectPanel key={scene.id} scene={scene} env={setup.environment}
        snap={snap} canSnap={caseEnvironment?.road==='straight'} setSnap={setSnap} dragging={objDrag}
        selected={selectedId} egoSelected={egoSelected} roadSelected={roadSelected} select={selectVehicle} selectEgo={()=>{setLarge(false);onSelectEgo?.();}} selectRoad={()=>{setLarge(false);onSelectRoad?.();}} editLead={editLeader} replace={props.onReplaceObjects}/>
    </>}
    <header className="scene-heading">
      <div><strong>快速编排</strong><span>{caseEnvironment?.road==='oval'?'环道局部直线示意':useRealMap&&!mapLines?'地图不可用 · 仅显示目标':viewMode==='ground'?'地面前进视角 · 非实时 PNC':'自车相对视角 · 非实时 PNC'}</span></div>
      {setup&&!configuring&&<div className="setup-tools">
        <label>运行道路 <RoadPicker setup={setup}/></label>
        <button type="button" className={`road-toggle ${roadSelected?'is-selected':''}`} aria-pressed={roadSelected} onClick={()=>{setLarge(false);onSelectRoad?.();}}>道路设置</button>
        <button type="button" className={`ego-toggle ${egoSelected?'is-selected':''}`} aria-pressed={egoSelected} onClick={()=>{setLarge(false);onSelectEgo?.();}}>
          自车 · {formatKph(setup.environment.ego_speed_mps)} km/h · {setup.environment.with_trailer?'带挂':'无挂'}
        </button>
        <LeaderSetup key={scene?.id} setup={setup}/>
        <button
          type="button"
          className="trial-open"
          disabled={templateBlocked || trialBusy || !!runningTrial}
          title={templateBlocked ? TEMPLATE_BLOCKED_MESSAGE : otherRunning ? `场景 #${otherRunning.sceneId} 正在试运行` : '非模态启动独立冷启动 PNC 闭环试运行（不遮挡画布，不录 ebag）'}
          onClick={() => {
            if (props.playing) props.onTogglePlay();
            void startTrial(setup);
          }}
        >
          {cmbRunning ? `试运行中 ${runningPct}%` : '▷ PNC 闭环试运行'}
        </button>
      </div>}
    </header>
    {!configuring && scene && (
      cmbRunning ? (
        <div className="cmb-trial-strip is-running" role="status">
          <div className="cmb-strip-left">
            <span className="cmb-strip-dot" />
            <strong>{cmbRunning.offline ? '状态断开 · 重连中' : cmbRunning.stopRequested ? '正在停止试运行' : cmbRunning.paused ? '试运行已暂停' : runStatusLabel[cmbRunning.status] ?? '试运行中'}</strong>
            <span>
              {cmbRunning.status === 'preparing'
                ? `冷启动隔离实例（已等待 ${cmbRunning.waitSec.toFixed(1)} s）`
                : `${cmbRunning.elapsedSec.toFixed(1)} / ${cmbRunning.durationSec} s · 画布可继续查看`}
            </span>
            <span className="cmb-prog"><i style={{ width: `${runningPct}%` }} /></span>
          </div>
          <div className="cmb-strip-right">
            {cmbRunning.hasView && (
              <button
                type="button"
                className="cmb-chip-btn blue"
                onClick={() => openReplayModal({ runId: cmbRunning.id, sceneId: cmbRunning.sceneId, leadGapM: cmbRunning.leadGapM, title: `#${cmbRunning.sceneId} · 实时独立画面` })}
              >
                实时画面 ↗
              </button>
            )}
            {cmbRunning.status === 'running' && !cmbRunning.stopRequested && (
              <button type="button" className="cmb-chip-btn blue" disabled={trialBusy} onClick={() => void controlTrial(cmbRunning.paused ? 'resume' : 'pause')}>
                {cmbRunning.paused ? '继续' : '暂停'}
              </button>
            )}
            <button type="button" className="cmb-chip-btn blue" disabled={trialBusy || cmbRunning.stopRequested || cmbRunning.status === 'finalizing'} onClick={() => void controlTrial('stop')}>
              停止试跑
            </button>
          </div>
        </div>
      ) : trialError ? (
        <div className="cmb-trial-strip is-invalid" role="alert">
          <div className="cmb-strip-left">
            <span className="cmb-strip-dot" />
            <span><b>试运行提示</b> · {trialError}</span>
          </div>
          <div className="cmb-strip-right">
            <button type="button" className="cmb-chip-btn err" onClick={clearTrialError}>关闭提示</button>
          </div>
        </div>
      ) : cmbTrial ? (
        <div className={`cmb-trial-strip ${cmbStale ? 'is-stale' : cmbTrial.valid ? '' : 'is-invalid'}`} role="status">
          <div className="cmb-strip-left">
            <span className="cmb-strip-dot" />
            {cmbStale ? (
              <span><b>编排已修改 · 叠画参考过期</b>（上次 run {cmbTrial.run_id}，建议重新试运行复核）</span>
            ) : cmbTrial.valid ? (
              <span>
                <b>真实 PNC 闭环已核对</b> · run {cmbTrial.run_id} · {cmbTrial.total_segments ?? cmbTrial.segments.length}/{cmbTrial.total_segments ?? cmbTrial.segments.length} 段命中 · 目标 #{selectedObjCheck?.object_id ?? selectedObject?.id ?? scene?.objects[0]?.id}
                {(selectedObjCheck ? selectedObjCheck.trigger_t : cmbTrial.trigger_t) != null ? ` · 触发 ${(selectedObjCheck ? selectedObjCheck.trigger_t : cmbTrial.trigger_t)!.toFixed(2)}s` : ''} · 最小净距 {(selectedObjCheck?.min_gap ?? cmbTrial.min_gap).gap.toFixed(1)}m · PNC 最低 {cmbTrial.min_ego_kph.v.toFixed(1)} km/h
              </span>
            ) : (
              <span>
                <b>场景未演到位</b> · run {cmbTrial.run_id} · {cmbTrial.failures?.join('，') || cmbTrial.untriggered+' 段未触发'}{cmbTrial.diag?.summary ? ` · ${cmbTrial.diag.summary}` : ''}
              </span>
            )}
          </div>
          <div className="cmb-strip-right">
            {cmbStale && setup && (
              <button type="button" className="cmb-chip-btn warn" disabled={templateBlocked || trialBusy || !!runningTrial} onClick={() => void startTrial(setup)}>
                立即重新试跑
              </button>
            )}
            {!cmbStale && !cmbTrial.valid && cmbTrial.diag && (
              <button type="button" className="cmb-chip-btn err" onClick={() => jumpToRule(cmbTrial.diag!.eventIndex, cmbTrial.diag!.ruleIndex, cmbTrial.diag!.objectId)}>
                定位未触发条件 →
              </button>
            )}
            <button type="button" className={`cmb-chip-btn ${showRealCharts ? 'active' : ''}`} onClick={() => setShowRealCharts(v => !v)}>
              {showRealCharts ? '收起曲线' : '实跑曲线'}
            </button>
            <button type="button" className="cmb-chip-btn" onClick={() => setRightTab('verify')}>
              核对详情
            </button>
          </div>
        </div>
      ) : null
    )}
    {templateBlocked&&!configuring&&<p className="case-blocked template-run-blocked" role="alert">{TEMPLATE_BLOCKED_MESSAGE}</p>}
    <div className="scene-stage">
      <svg ref={plot} viewBox={`0 0 ${size.w} ${size.h}`} role="img" aria-label="场景编排俯视图" className={measuring?'measure-mode':''}
        onPointerDownCapture={e=>{if(measuring&&e.button===0){e.preventDefault();e.stopPropagation();const p=pointer(e);setMeasure(old=>old.length===1?[old[0],p]:[p]);}}}
        onPointerDown={e=>{if(e.button!==0||measuring)return;drag.current={id:e.pointerId,start:pointer(e),center:{x:camera.x,y:camera.y}};e.currentTarget.setPointerCapture(e.pointerId);}}
        onPointerMove={e=>{const p=pointer(e);setHover(p);if(drag.current?.id===e.pointerId){const d=drag.current;setCamera(v=>({...v,x:v.x+d.start.x-p.x,y:v.y+d.start.y-p.y,follow:false}));}}}
        onPointerUp={e=>{drag.current=null;if(e.currentTarget.hasPointerCapture(e.pointerId))e.currentTarget.releasePointerCapture(e.pointerId);}}
        onPointerCancel={()=>{drag.current=null;}} onPointerLeave={()=>setHover(null)}>
        <defs>{palette.map((color,i)=><marker key={i} id={`${id}-${i}`} viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5" markerHeight="5" orient="auto"><path d="M1 1l8 4-8 4" fill="none" stroke={color} strokeWidth="1.6"/></marker>)}
          <pattern id={`${id}-surface`} width="7" height="7" patternUnits="userSpaceOnUse"><rect width="7" height="7" fill="#384654"/><circle cx="1" cy="2" r=".45" fill="#76838e" opacity=".28"/><circle cx="5" cy="6" r=".5" fill="#263543" opacity=".3"/></pattern>
        </defs>
        <rect width={size.w} height={size.h} fill="#dee9e2"/>
        {grid&&<g stroke="#c7d3cc" strokeWidth=".6" opacity=".6">{xs.map(x=><line key={`x${x}`} x1={point({x,y:0}).x} x2={point({x,y:0}).x} y1="0" y2={size.h}/>)}{ys.map(y=><line key={`y${y}`} x1="0" x2={size.w} y1={point({x:0,y}).y} y2={point({x:0,y}).y}/>)}</g>}
        {!useRealMap&&<>
        <rect x="0" y={roadTop-.8*scale} width={size.w} height={roadBottom-roadTop+1.6*scale} fill="#bcc5c2"/>
        <rect className="scene-road-surface" x="0" y={roadTop} width={size.w} height={roadBottom-roadTop} fill={`url(#${id}-surface)`}/>
        <g pointerEvents="none">
          {[roadTop-.48*scale,roadBottom+.48*scale].map((y,i)=><g key={i}>
            <rect x="0" y={y-.26*scale} width={size.w} height={.52*scale} fill="#94a39e"/>
            <path d={`M0 ${y}H${size.w}`} stroke="#e7edeb" strokeWidth={.16*scale}/>
            <path d={`M0 ${y}H${size.w}`} stroke="#6d7d7a" strokeWidth={.44*scale} strokeDasharray={`2 ${4*scale}`} strokeDashoffset={egoSpeedMps*timeSec*scale}/>
          </g>)}
          {layout.labels.map((lane,i)=><path key={i} d={`M0 ${point({x:0,y:lane.y+.9}).y}H${size.w}M0 ${point({x:0,y:lane.y-.9}).y}H${size.w}`} stroke="#182734" strokeWidth={.46*scale} opacity=".16"/>)}
        </g>
        {layout.nonMotorRects.map((lane,i)=><rect key={i} x="0" y={point({x:0,y:lane.y+lane.height}).y} width={size.w} height={lane.height*scale} fill="#647d71"/>)}
        {layout.solidLines.map((l,i)=><line key={`s${i}`} x1="0" x2={size.w} y1={point({x:0,y:l.y}).y} y2={point({x:0,y:l.y}).y} stroke="#f5f4e9" strokeWidth={Math.max(1,l.width*scale)}/>)}
        {layout.yellowLines.map((l,i)=><line key={`y${i}`} x1="0" x2={size.w} y1={point({x:0,y:l.y}).y} y2={point({x:0,y:l.y}).y} stroke="#edcb67" strokeWidth={Math.max(1,l.width*scale)}/>)}
        {layout.dashedYs.map(y=><line key={y} x1="0" x2={size.w} y1={point({x:0,y}).y} y2={point({x:0,y}).y} stroke="#e6e9e9" strokeDasharray={`${3*scale} ${6*scale}`} strokeDashoffset={egoSpeedMps*timeSec*scale} strokeWidth={Math.max(1,.14*scale)}/>)}
        {layout.labels.filter(l=>!l.text.startsWith('非机')).map((lane,i)=><g key={i}>
          {routeMarks.map(x=><path key={x} d="M-10 0H10M4-5l6 5-6 5" transform={`translate(${point({x,y:lane.y}).x} ${point({x,y:lane.y}).y}) rotate(${!caseEnvironment&&lane.y>0?180:0})`} fill="none" stroke="#dce4e8" strokeWidth="1.5" opacity=".28"/>)}
        </g>)}
        <g className="scene-distance-ticks">{xs.filter(x=>x%10===0).map(x=><g key={x}><line x1={point({x,y:0}).x} x2={point({x,y:0}).x} y1={roadBottom+6} y2={roadBottom+11} stroke="#77877e"/><text x={point({x,y:0}).x} y={roadBottom+24} textAnchor="middle" fill="#475467">{x} m</text></g>)}</g>
        </>}
        {useRealMap&&mapLines&&<g className="scene-real-map" pointerEvents="none">
          <g className="scene-map-shoulders" fill="#bcc5c2" stroke="#bcc5c2" strokeLinejoin="round">
            {mapLanes.map(lane=>lane.outline?<polygon key={lane.id} points={mapPoints(lane.outline)} strokeWidth={1.6*scale}/>:lane.center&&mapLaneWidth?<polyline key={lane.id} points={mapPoints(lane.center)} fill="none" strokeWidth={(mapLaneWidth+1.6)*scale}/>:null)}
          </g>
          <g className="scene-map-surfaces" fill={`url(#${id}-surface)`} strokeLinejoin="round">
            {mapLanes.map(lane=>lane.outline?<polygon key={lane.id} data-lane-id={lane.id} points={mapPoints(lane.outline)}/>:lane.center&&mapLaneWidth?<polyline key={lane.id} data-lane-id={lane.id} points={mapPoints(lane.center)} fill="none" stroke={`url(#${id}-surface)`} strokeWidth={mapLaneWidth*scale}/>:null)}
          </g>
          <g className="scene-map-markings" fill="none" aria-label="车道标线示意">
            <title>按相邻车道几何和行驶方向绘制的标线示意，不改变真实地图边界。</title>
            {mapDecorations.markings.map((line,i)=><g key={i}>
              <polyline data-line-id={line.id} data-kind={line.kind} points={mapPoints(line.pts)} stroke={line.kind==='opposite'?'#edcb67':line.kind==='divider'?'#e6e9e9':'#f5f4e9'} strokeWidth={line.kind==='opposite'?2*Math.max(1,.12*scale)+.16*scale:Math.max(1,(line.kind==='divider'?.14:.16)*scale)} strokeDasharray={line.kind==='divider'?`${3*scale} ${6*scale}`:undefined} strokeDashoffset={line.distance*scale}/>
              {line.kind==='opposite'&&<polyline points={mapPoints(line.pts)} stroke="#465462" strokeWidth={.16*scale}/>}
            </g>)}
          </g>
          <g className="scene-map-directions" fill="none" stroke="#dce4e8" strokeWidth="1.5" opacity=".28">
            {mapDecorations.arrows.map((arrow,i)=>{
              const p=point({x:arrow.point.x-mapAnchor.x-egoSpeedMps*timeSec,y:arrow.point.y-mapAnchor.y});
              return <path key={i} data-lane-id={arrow.id} d="M-10 0H10M4-5l6 5-6 5" transform={`translate(${p.x} ${p.y}) rotate(${arrow.angle})`}/>;
            })}
          </g>
          <g className="scene-distance-ticks">
            {mapDistanceTicks.map(p=><g key={p.x}><line x1={point(p).x} x2={point(p).x} y1={point(p).y+6} y2={point(p).y+11} stroke="#77877e"/><text x={point(p).x} y={point(p).y+24} textAnchor="middle" fill="#475467">{p.x} m</text></g>)}
          </g>
        </g>}
        {viewMode==='ego'&&pathsOn&&paths.map((path,i)=><g key={i} opacity={boxesOn ? .45 : 1} className="scene-action-path" pointerEvents="none">
          <polyline points={path.map(p=>{const q=point(p);return `${q.x},${q.y}`;}).join(' ')} fill="none" stroke="#fff" strokeWidth={selectedId===scene?.objects[i].id?5:3} opacity=".65"/>
          <polyline points={path.map(p=>{const q=point(p);return `${q.x},${q.y}`;}).join(' ')} fill="none" stroke={palette[i%palette.length]} strokeWidth={selectedId===scene?.objects[i].id?2.2:1.4} opacity={selectedId===scene?.objects[i].id?1:.65} markerEnd={`url(#${id}-${i%palette.length})`}/>
        </g>)}
        {triggerViews.map(tv=>{const c=point({x:tv.center_x,y:tv.center_y});const color=tv.state==="waiting"?"#d97706":tv.state==="running"?"#15803d":"#98a2b3";return <g key={`trig-${tv.id}`} opacity={tv.state==="done"?0.35:0.9} pointerEvents="none">
          <circle cx={c.x} cy={c.y} r={Math.max(1,tv.radius_m*scale)} fill={color} fillOpacity="0.06" stroke={color} strokeWidth="1.4" strokeDasharray={tv.state==="waiting"?"6 4":undefined}/>
          <text x={c.x} y={c.y-Math.max(1,tv.radius_m*scale)-6} textAnchor="middle" fill={color} fontSize="11">#{tv.id} 触发 R={tv.radius_m}m · {tv.state==="waiting"?"待命":tv.state==="running"?"已触发":"已结束"}</text>
        </g>;})}
        {viewMode==='ground'&&boxesOn&&scene&&<g className="ground-future" pointerEvents="none">
          {groundFuture.egoPath.length>0&&(()=>{
            const d=screenPath(groundFuture.egoPath.map(p=>({x:p.x+ego.center,y:p.y})));
            return <g className="ego-flow-ribbon">
              <path d={d} fill="none" stroke="#3b82f6" strokeWidth={Math.max(4,ego.width*scale)} strokeLinecap="round" opacity=".2"/>
              <path d={d} fill="none" stroke="#60a5fa" strokeWidth="2.4" strokeLinecap="round" opacity=".85"/>
              <path className="scene-flow-line" d={d} fill="none" stroke="#dbeafe" strokeWidth="2.8" strokeDasharray="7 11" strokeLinecap="round"/>
            </g>;
          })()}
          {groundFuture.tracks.map((track,i)=>{
            const d=screenPath(track.points.map(p=>({x:p.worldX,y:p.y,alive:p.alive})));
            const color=palette[i%palette.length],config=scene.objects[i];
            const endpoint=[...track.points].reverse().find(p=>p.alive);
            return <g key={track.id} opacity={selectedId===track.id?1:.62}>
              {d&&<><path d={d} fill="none" stroke={color} strokeWidth={Math.max(3,config.width*scale)} strokeLinecap="round" opacity=".23"/>
                <path d={d} fill="none" stroke={color} strokeWidth={selectedId===track.id?2.8:2} strokeLinecap="round" opacity=".9"/>
                <path className="scene-flow-line" d={d} fill="none" stroke="#fef3c7" strokeWidth={selectedId===track.id?3:2.3} strokeDasharray="7 11" strokeLinecap="round"/>
              </>}
              {endpoint&&endpoint.dt>.25&&<g>
                {ghostBox(endpoint.worldX,endpoint.y,endpoint.heading,config.length,config.width,color,.24,track.type)}
                {track.id===selectedId&&<text className="future-label" x={point({x:endpoint.worldX,y:endpoint.y}).x} y={point({x:endpoint.worldX,y:endpoint.y}).y+Math.max(18,config.width*scale/2+13)} textAnchor="middle">+{endpoint.dt.toFixed(1)}s · {endpoint.relX.toFixed(1)}m</text>}
              </g>}
            </g>;
          })}
          {groundFuture.span>.25&&groundFuture.egoPath.length>0&&(()=>{
            const end=groundFuture.egoPath.at(-1)!,q=point({x:end.x+ego.center,y:0});
            return <g>{ghostBox(end.x+ego.center,0,0,ego.length,ego.width,'#2563eb',.28)}<text className="ground-ego-end-label" x={q.x} y={q.y-ego.width*scale/2-11} textAnchor="middle">自车 +{end.dt.toFixed(1)}s</text></g>;
          })()}
          {milestones.map((m,index)=>{
            const target=scene.objects.find(o=>o.id===(selectedId??scene.objects[0]?.id))??scene.objects[0];
            if(!target)return null;
            const targetIndex=scene.objects.findIndex(o=>o.id===target.id),color=palette[Math.max(0,targetIndex)%palette.length];
            const q=point({x:m.worldX,y:m.worldY}),flagW=112,flagX=Math.min(size.w-flagW-6,Math.max(6,q.x-flagW/2));
            const flagY=Math.max(48,roadTop-22-m.tier*42);
            return <g key={`${m.t}-${index}`} className="trajectory-milestone" data-milestone-time={m.t} opacity={syncSnapshot?.selected?.alive?0.22:1} role="button" tabIndex={measuring?-1:0} aria-label={`跳到 ${m.t.toFixed(1)} 秒，${m.label}`}
              pointerEvents={measuring?'none':'visiblePainted'} style={{cursor:'pointer'}}
              onPointerDown={e=>{if(!measuring)e.stopPropagation();}} onClick={()=>{if(!measuring)props.onTime(m.t);}}
              onKeyDown={e=>{if(e.key==='Enter'&&!measuring){props.onTime(m.t);e.preventDefault();}}}>
              <title>{m.label} · {m.subLabel} · 点击跳转</title>
              {ghostBox(m.egoWorldX+ego.center,0,0,ego.length,ego.width,'#2563eb',.22)}
              {ghostBox(m.worldX,m.worldY,m.heading,target.length,target.width,color,.42,target.type)}
              <line x1={q.x} y1={q.y-target.width*scale/2-3} x2={q.x} y2={flagY+16} stroke={color} strokeWidth="1.3" strokeDasharray="3 3"/>
              <circle cx={q.x} cy={q.y} r="3.4" fill={color} stroke="#fff" strokeWidth="1"/>
              <rect x={flagX} y={flagY-18} width={flagW} height="34" rx="5" fill="#fffaf2" stroke={color} strokeWidth="1.1"/>
              <text className="milestone-title" x={flagX+flagW/2} y={flagY-3} textAnchor="middle">{m.label}</text>
              <text className="milestone-sub" x={flagX+flagW/2} y={flagY+10} textAnchor="middle">{m.subLabel}</text>
            </g>;
          })}
        </g>}
        {viewMode==='ego'&&<g pointerEvents="none" className="future-occupancy">
          {future.map((track,i)=><g key={track.id} opacity={selectedId===track.id?1:.55}>
            <path d={track.path} transform={`translate(${origin.x} ${origin.y}) scale(${scale})`} stroke={track.id===selectedId?'#ffca73':'#c6e7ff'} strokeWidth={5/scale} opacity=".85" strokeLinecap="round" fill="none" strokeDasharray={(poses.find(p=>p.id===track.id)?.speed??egoSpeedMps)-egoSpeedMps<-.2?`${7/scale} ${5/scale}`:undefined}/>
            {track.ghosts.map((p,j)=>{
              const q=point(p),slow=(poses.find(pose=>pose.id===track.id)?.speed??egoSpeedMps)-egoSpeedMps<-.2;
              const nextGhost=j<track.ghosts.length-1?point(track.ghosts[j+1]):null;
              const showLabel=track.id===selectedId&&(!nextGhost||Math.hypot(q.x-nextGhost.x,q.y-nextGhost.y)>=64);
              return <g key={j} data-future={p.dt} pointerEvents={measuring?'none':'visiblePainted'} style={{cursor:'pointer'}}
                onPointerDown={e=>{if(!measuring)e.stopPropagation();}}
                onClick={()=>{if(!measuring)props.onTime(timeSec+p.dt);}}>
                <title>跳到 {(timeSec+p.dt).toFixed(2)} 秒 · 目标 #{track.id}{slow?' · 慢车相对自车后退':''}</title>
                <rect x={q.x-p.length*scale/2} y={q.y-p.width*scale/2} width={p.length*scale} height={p.width*scale+10} fill="transparent"/>
                {box(p.x,p.y,p.heading,p.length,p.width,palette[i%palette.length],.42,track.type)}
                <rect x={q.x-p.length*scale/2} y={q.y-p.width*scale/2} width={p.length*scale} height={p.width*scale} rx="3" transform={`rotate(${-p.heading*180/Math.PI} ${q.x} ${q.y})`} stroke="#ffcf85" strokeWidth="1.4" strokeDasharray="4 2" fill="none"/>
                {showLabel&&<text className="future-label" x={q.x} y={q.y+Math.max(18,p.width*scale/2+13)} textAnchor="middle">+{Number(p.dt.toFixed(1))}s · {p.x.toFixed(1)}m</text>}
                {track.id===selectedId&&slow&&j===track.ghosts.length-1&&<text className="future-label future-relative-speed" x={q.x} y={q.y+Math.max(31,p.width*scale/2+26)} textAnchor="middle">慢车 · Δv {((poses.find(pose=>pose.id===track.id)?.speed??egoSpeedMps)-egoSpeedMps).toFixed(1)}m/s</text>}
              </g>;
            })}
          </g>)}
          {leader&&boxesOn&&(()=>{
            const dt=Math.min(horizon,props.durationSec-timeSec),futureLeader=leadAt(timeSec+dt)!;
            return Math.hypot(futureLeader.x-leader.x,futureLeader.y-leader.y)>leadSize.length*.5&&<g>
              {box(futureLeader.x,futureLeader.y,futureLeader.heading,leadSize.length,leadSize.width,'#0f9687',.42)}
              <text className="future-label" x={point(futureLeader).x} y={point(futureLeader).y+leadSize.width*scale/2+14} textAnchor="middle">+{Number(dt.toFixed(1))} s</text>
            </g>;
          })()}
        </g>}
        {viewMode==='ego'&&leader&&pathsOn&&<polyline className="leader-motion-path" pointerEvents="none" points={leadPreview!.samples.filter((_,index)=>index%5===0).map(p=>{const q=point(p);return `${q.x},${q.y}`;}).join(' ')} fill="none" stroke="#49c8b8" strokeWidth="2" strokeDasharray="7 5" opacity=".8"/>}
        {leader&&<g className="leader-vehicle" data-gap={leader.x} data-lane={leader.lane}>
          <g role={configuring?undefined:'button'} tabIndex={configuring?undefined:0} aria-label="编辑领航车"
            style={{cursor:configuring?'default':'pointer'}} onKeyDown={e=>{if(e.key==='Enter')editLeader();}}
            onPointerDown={e=>{if(!measuring)e.stopPropagation();}} onClick={()=>{if(!measuring)editLeader();}}>
          <rect x={point({x:leader.x-leadSize.length/2,y:leader.y}).x-3} y={point({x:leader.x,y:leader.y}).y-leadSize.width*scale/2-12} width={leadSize.length*scale+6} height={leadSize.width*scale+16} fill="transparent"/>
          {box(leader.x,leader.y,leader.heading,leadSize.length,leadSize.width,'#079887')}
          <text className="scene-vehicle-label" x={point(leader).x} y={point(leader).y-leadSize.width*scale/2-10} textAnchor="middle" fill="#05685f">领航 · {(leader.speed*3.6).toFixed(0)} km/h{leader.lane_change_direction?` · ${leader.lane_change_direction>0?'左':'右'}变道`:''}</text>
          </g>
          {leader.x*scale>120&&<g transform={`translate(${origin.x} ${origin.y+leadSize.width*scale/2+30})`}>
            <path d={`M0 -4v8m0 -4H${leader.x*scale}m0 -4v8`} stroke="#81ecdc" strokeWidth="1.4"/>
            <text className="gap-label" x={leader.x*scale/2} y="4" textAnchor="middle">纵距 {leader.x.toFixed(1)} m</text>
          </g>}
        </g>}
        {showTriggerZone && activeTrigMeta && (activeTrigMeta.gapRule || activeTrigMeta.latRule) && (() => {
          const objLen = selectedObject?.length ?? 4.5;
          const egoFront = ego.center + ego.length / 2;
          const egoBack = ego.center - ego.length / 2;
          const gr = activeTrigMeta.gapRule;
          const lr = activeTrigMeta.latRule;
          const items: React.ReactNode[] = [];
          if (gr) {
            const isFront = gr.direction !== 'REAR';
            const lineX = isFront ? egoFront + gr.value + objLen / 2 : egoBack - gr.value - objLen / 2;
            const xStart = point({ x: isFront ? egoFront : lineX, y: 0 }).x;
            const xEnd = point({ x: isFront ? lineX : egoBack, y: 0 }).x;
            const pLine = point({ x: lineX, y: 0 });
            const bandX = Math.min(xStart, xEnd);
            const bandW = Math.max(2, Math.abs(xEnd - xStart));
            const opStr = gr.op === 'LTE' ? '≤' : '≥';
            items.push(
              <g key="gap-zone" className="cmb-trigger-zone" pointerEvents="none">
                {gr.op === 'LTE' && (
                  <rect x={bandX} y={roadTop} width={bandW} height={Math.max(10, roadBottom - roadTop)} fill="#f59e0b" fillOpacity="0.11" />
                )}
                <line x1={pLine.x} x2={pLine.x} y1={roadTop - 6} y2={roadBottom + 28} stroke="#d97706" strokeWidth="1.8" strokeDasharray="6 4" />
                <rect x={pLine.x - 68} y={roadBottom + 26} width="136" height="19" rx="4" fill="#fffbeb" stroke="#f59e0b" strokeWidth="1.1" />
                <text x={pLine.x} y={roadBottom + 39} textAnchor="middle" fill="#92400e" fontSize="10.5" fontWeight="650">
                  触发线 · {isFront ? '前方' : '后方'}净距 {opStr} {Number(gr.value.toFixed(1))} m
                </text>
              </g>
            );
          }
          if (lr) {
            const ly = lr.direction === 'RIGHT' ? -lr.value : lr.value;
            const py = point({ x: 0, y: ly }).y;
            items.push(
              <g key="lat-zone" pointerEvents="none">
                <line x1={0} x2={size.w} y1={py} y2={py} stroke="#d97706" strokeWidth="1.4" strokeDasharray="5 4" opacity="0.85" />
                <text x={size.w - 110} y={py - 4} fill="#92400e" fontSize="10" fontWeight="600">
                  {lr.direction === 'RIGHT' ? '右侧' : '左侧'}横距 {lr.op === 'LTE' ? '≤' : '≥'} {lr.value} m
                </text>
              </g>
            );
          }
          return <g className="cmb-trigger-zones-root">{items}</g>;
        })()}
        {showRealOverlay && cmbTrial && realAtNow && (
          <g className="cmb-real-pnc-overlay" opacity={cmbStale ? 0.52 : 0.94} pointerEvents="none">
            {realEgoHorizonPath && (
              <path d={realEgoHorizonPath} fill="none" stroke="#0d9488" strokeWidth="2.6" strokeDasharray="7 4" />
            )}
            {(() => {
              const rx = viewMode === 'ground' ? realAtNow.relShiftX + ego.center : ego.center;
              const q = point({ x: rx, y: 0 });
              const lag = realAtNow.relShiftX;
              return (
                <g>
                  {ghostBox(rx, 0, 0, ego.length, ego.width, '#0d9488', 0.42)}
                  {Math.abs(lag) >= 0.4 && viewMode === 'ground' && (
                    <line x1={point({ x: ego.center, y: 0 }).x} y1={q.y + ego.width * scale / 2 + 12} x2={q.x} y2={q.y + ego.width * scale / 2 + 12} stroke="#0d9488" strokeWidth="1.6" strokeDasharray="3 2" />
                  )}
                  <rect x={q.x - 64} y={q.y + ego.width * scale / 2 + 15} width="128" height="18" rx="4" fill="#ecfdf5" stroke="#0d9488" strokeWidth="1" />
                  <text x={q.x} y={q.y + ego.width * scale / 2 + 27} textAnchor="middle" fill="#065f46" fontSize="10" fontWeight="650">
                    真实 PNC · {(realAtNow.realEgoV * 3.6).toFixed(1)} km/h{Math.abs(lag) >= 0.5 && viewMode === 'ground' ? ` (${lag > 0 ? '+' : ''}${lag.toFixed(1)}m)` : ''}
                  </text>
                </g>
              );
            })()}
            {realTriggerPin && (() => {
              const qp = point({ x: realTriggerPin.x, y: realTriggerPin.y });
              return (
                <g>
                  <line x1={qp.x} y1={qp.y} x2={qp.x} y2={roadTop - 22} stroke="#0d9488" strokeWidth="1.6" />
                  <circle cx={qp.x} cy={qp.y} r="4.5" fill="#0d9488" stroke="#fff" strokeWidth="1.5" />
                  <rect x={qp.x - 74} y={roadTop - 40} width="148" height="19" rx="4" fill="#ecfdf5" stroke="#0d9488" strokeWidth="1.1" />
                  <text x={qp.x} y={roadTop - 27} textAnchor="middle" fill="#065f46" fontSize="10" fontWeight="700">
                    #{realTriggerPin.objectId} 实跑触发 {realTriggerPin.t.toFixed(2)}s{realTriggerPin.gap != null ? ` · ${realTriggerPin.gap.toFixed(1)}m` : ''}
                  </text>
                </g>
              );
            })()}
          </g>
        )}
        <g className={`ego-vehicle ${egoSelected?'is-selected':''}`} role={configuring?undefined:'button'} tabIndex={configuring?undefined:0} aria-label="编辑自车属性" aria-pressed={egoSelected}
          style={{cursor:configuring||measuring?'default':'pointer'}}
          onKeyDown={e=>{if(e.key==='Enter'&&!configuring&&!measuring){setLarge(false);onSelectEgo?.();e.preventDefault();}}}
          onPointerDown={e=>{if(!measuring&&!configuring)e.stopPropagation();}}
          onClick={()=>{if(!measuring&&!configuring){setLarge(false);onSelectEgo?.();}}}>
          {(()=>{
            const minX=env?.with_trailer&&trailer?trailer.center-trailer.length/2:ego.center-ego.length/2;
            const maxX=ego.center+ego.length/2;
            const x=point({x:minX,y:0}).x-5;
            const y=point({x:0,y:0}).y-ego.width*scale/2-5;
            const w=(maxX-minX)*scale+10;
            const h=ego.width*scale+10;
            return <rect x={x} y={y-12} width={w} height={h+12} rx="5" fill="transparent" stroke={egoSelected?'#3b82f6':'none'} strokeWidth="2"/>;
          })()}
          {box(ego.center,0,0,ego.length,ego.width,'#2563eb')}
          {env?.with_trailer&&trailer&&<g className="ego-trailer" transform={`translate(${origin.x+trailer.center*scale} ${origin.y}) scale(${scale})`}>
            <rect x={-trailer.length/2} y={-trailer.width/2} width={trailer.length} height={trailer.width} fill="#d6e5f9" stroke="#3265ca" strokeWidth=".15" rx=".14"/>
            <path d={`M${-trailer.length/2+.3} -.92h${trailer.length-.6}M${-trailer.length/2+.3} .92h${trailer.length-.6}`} stroke="#90aed5" strokeWidth=".12"/>
            {[-1,1].map(side=><rect key={side} x={-trailer.length/2} y={side*.85-.22} width=".18" height=".44" fill="#bd4348"/>)}
          </g>}
          <text className="scene-vehicle-label" x={point({x:ego.center,y:0}).x} y={point({x:0,y:0}).y-ego.width*scale/2-12} textAnchor="middle" fill="#1747a8">自车 · {formatKph(egoSpeedMps)} km/h</text>
        </g>
        {poses.map((o,i)=>!o.alive&&o.trigger_state==="waiting"?(()=>{const p=point(o);const l=o.length*scale,w=o.width*scale;const color=palette[i%palette.length];return <g key={`ghost-${o.id}`} opacity=".6" pointerEvents="none">
          <g transform={`translate(${p.x} ${p.y}) rotate(${-o.heading*180/Math.PI})`}>
            <rect x={-l/2} y={-w/2} width={l} height={w} rx="3" fill={color} fillOpacity=".08" stroke={color} strokeWidth="1.4" strokeDasharray="5 4"/>
          </g>
          <text x={p.x} y={p.y-w/2-8} textAnchor="middle" fill={color} fontSize="11">#{o.id} 待生成</text>
        </g>;})():null)}
        {poses.map((o,i)=>o.alive?<g key={o.id} data-object-id={o.id} data-x-m={o.x} data-y-m={o.y} data-length-m={o.length} data-width-m={o.width} role="button" tabIndex={0} aria-label={`选择目标 ${o.id}`} aria-pressed={selectedId===o.id} onKeyDown={e=>{if(e.key==='Enter'){selectVehicle(o.id);e.preventDefault();}}} onPointerDown={e=>{if(measuring||e.button!==0)return;e.stopPropagation();selectVehicle(o.id);const src=scene?.objects[i];if(!src||!onObjectMove)return;objDrag.current={id:o.id,pointerId:e.pointerId,startX:e.clientX,startY:e.clientY,origX:src.x_m,origY:src.y_m,moved:false};e.currentTarget.setPointerCapture(e.pointerId);}}
          onPointerMove={e=>{const d=objDrag.current;if(!d||d.id!==o.id||d.pointerId!==e.pointerId)return;const dx=e.clientX-d.startX,dy=e.clientY-d.startY;if(!d.moved&&Math.hypot(dx,dy)<4)return;d.moved=true;onObjectMove?.(o.id,Math.round((d.origX+dx/scale)*100)/100,lateral(d.origY-dy/scale));}}
          onPointerUp={e=>{const d=objDrag.current;if(d&&d.pointerId===e.pointerId){objDrag.current=null;if(e.currentTarget.hasPointerCapture(e.pointerId))e.currentTarget.releasePointerCapture(e.pointerId);}}}
          onPointerCancel={()=>{objDrag.current=null;}}
          className="scene-object">
          <rect x={point(o).x-o.length*scale/2-5} y={point(o).y-o.width*scale/2-5} width={o.length*scale+10} height={o.width*scale+10} rx="5" transform={`rotate(${-o.heading*180/Math.PI} ${point(o).x} ${point(o).y})`} fill="transparent" stroke={selectedId===o.id?"#f2bf66":"none"} strokeWidth="1.5"/>
          <rect x={point(o).x-Math.max(14,o.length*scale/2)} y={point(o).y-15} width={Math.max(28,o.length*scale)} height={30} fill="transparent"/>
          {box(o.x,o.y,o.heading,o.length,o.width,palette[i%palette.length],1,scene?.objects[i].type)}
          <text className="scene-vehicle-label" x={point(o).x} y={point(o).y-(o.length*Math.abs(Math.sin(o.heading))+o.width*Math.abs(Math.cos(o.heading)))*scale/2-12} textAnchor="middle" fill={palette[i%palette.length]}>#{o.id} · {(o.speed*3.6).toFixed(0)} km/h</text>
        </g>:null)}
        {syncSnapshot?.selected?.alive&&(()=>{
          const target=syncSnapshot.selected!,egoPoint={x:syncSnapshot.ego.x+ego.center,y:0};
          const a=point(egoPoint),b=point(target),midX=(a.x+b.x)/2;
          const pillY=Math.min(size.h-56,Math.max(roadBottom+14,Math.max(a.y,b.y)+18));
          const caption=`t=${syncSnapshot.t.toFixed(1)}s · 纵距 ${target.gapM.toFixed(1)}m · y=${target.yM.toFixed(1)}m`;
          return <g className="time-sync-overlay" pointerEvents="none">
            {ghostBox(egoPoint.x,0,0,ego.length,ego.width,'#2563eb',.52)}
            {ghostBox(target.x,target.y,target.heading,target.length,target.width,'#f59e0b',.78,target.type)}
            <line x1={a.x} y1={a.y} x2={a.x} y2={pillY} stroke="#10b981" strokeWidth="1.2" strokeDasharray="3 2" opacity=".8"/>
            <line x1={b.x} y1={b.y} x2={b.x} y2={pillY} stroke="#10b981" strokeWidth="1.2" strokeDasharray="3 2" opacity=".8"/>
            <line x1={a.x} y1={pillY} x2={b.x} y2={pillY} stroke="#10b981" strokeWidth="2"/>
            <circle cx={a.x} cy={a.y} r="3" fill="#10b981"/><circle cx={b.x} cy={b.y} r="3" fill="#10b981"/>
            <rect x={Math.min(size.w-202,Math.max(6,midX-98))} y={pillY-11} width="196" height="22" rx="11" fill="#ecfdf5" stroke="#10b981"/>
            <text className="sync-gap-label" x={Math.min(size.w-104,Math.max(104,midX))} y={pillY+3.5} textAnchor="middle">{caption}</text>
            <text className="sync-phase-label" x={b.x} y={b.y-target.width*scale/2-12} textAnchor="middle">#{target.id} · {target.phase}</text>
          </g>;
        })()}
        {measure.map((p,i)=><circle key={i} cx={point(p).x} cy={point(p).y} r="4" fill="#172033" stroke="#fff"/>)}
        {measure.length===2&&<g><line x1={point(measure[0]).x} y1={point(measure[0]).y} x2={point(measure[1]).x} y2={point(measure[1]).y} stroke="#172033" strokeWidth="1.4"/><text x={(point(measure[0]).x+point(measure[1]).x)/2} y={(point(measure[0]).y+point(measure[1]).y)/2-8} fill="#172033" fontSize="12">{distance!.toFixed(2)} m</text></g>}
        <g transform={`translate(${size.w-110} ${size.h-26})`} stroke="#667085" fill="#667085"><path d={`M0 -4v4h${rulerLength*scale}v-4`} fill="none"/><text x={rulerLength*scale/2} y="-8" textAnchor="middle" stroke="none" fontSize="10">{rulerLength} m</text></g>
      </svg>
      <div className="scene-floating scene-state">
        <strong>{egoSelected?'自车（受测主角）':current?`目标 #${current.id}`:'自车参照'}{!egoSelected&&clearance&&` · ${clearance.front?'前方':'后方'}净距 ${clearance.gap.toFixed(1)} m`}</strong>
        {egoSelected&&env&&<span>初速 {formatKph(env.ego_speed_mps)} km/h · {env.road==='ramp'?'匝道起点':`车道 ${env.ego_lane}`} · {env.with_trailer?'带挂':'无挂'} {Number(env.mass_ton.toFixed(1))}t</span>}
        {!egoSelected&&current&&<span>{current.trigger_state==='waiting'?(current.alive?'待触发 · 目标已存在':'待生成 · 触发后出现'):current.alive?`${clearance?'后轴纵距':'纵向'} ${current.x.toFixed(1)} m / 横向 ${current.y.toFixed(1)} m`:'动作已结束 · 目标已消失'}</span>}
        {leader&&<span>领航纵距 {leader.x.toFixed(1)} m · 横向 {leader.y.toFixed(1)} m · 运动学估算</span>}
        {syncSnapshot?.selected&&<span>悬停 {syncSnapshot.t.toFixed(1)}s · {syncSnapshot.selected.phase} · 目标 {(syncSnapshot.selected.speedMps*3.6).toFixed(1)} km/h</span>}
      </div>
      <div className="scene-floating scene-tools">
        <button type="button" aria-pressed={large} onClick={()=>setLarge(v=>!v)}>{large?'退出大图':'大图'}</button>
        <button aria-label="放大场景" onClick={()=>zoom(1.25)}><ToolIcon kind="plus"/></button><span>{Math.round(camera.zoom*100)}%</span><button aria-label="缩小场景" onClick={()=>zoom(.8)}><ToolIcon kind="minus"/></button>
        <button aria-label="回到自车" onClick={()=>setCamera(home)}><ToolIcon kind="home"/></button><button aria-label="适应全部轨迹" onClick={fit}><ToolIcon kind="fit"/></button>
        <button aria-label="测距" aria-pressed={measuring} onClick={()=>setMeasuring(v=>!v)}><ToolIcon kind="measure"/></button><button onClick={()=>setMeasure([])} disabled={!measure.length}>清除测距</button>
      </div>
      <div className="scene-floating scene-layers"><div className="scene-view-switch" role="group" aria-label="未来轨迹视角"><button type="button" aria-pressed={viewMode==='ground'} onClick={()=>setViewMode('ground')}>地面前进</button><button type="button" aria-pressed={viewMode==='ego'} onClick={()=>setViewMode('ego')}>自车相对</button></div><button type="button" className="spatio-toggle" aria-expanded={spatioOpen} onClick={()=>setSpatioOpen(value=>!value)}>时空曲线</button>
        <span className="cmb-layer-sep" />
        <button type="button" className="cmb-layer-toggle amber" aria-pressed={showTriggerZone} onClick={() => setShowTriggerZone(v => !v)}>触发热区</button>
        {cmbTrial && <button type="button" className="cmb-layer-toggle" aria-pressed={showRealOverlay} onClick={() => setShowRealOverlay(v => !v)}>真实 PNC 叠画</button>}
        {cmbTrial && <button type="button" className="cmb-layer-toggle" aria-pressed={showRealCharts} onClick={() => setShowRealCharts(v => !v)}>实跑曲线</button>}<label><input type="checkbox" checked={grid} onChange={e=>setGrid(e.target.checked)}/>坐标网格</label><label><input type="checkbox" checked={pathsOn} onChange={e=>setPathsOn(e.target.checked)}/>动作轨迹</label><label><input type="checkbox" checked={boxesOn} onChange={e=>setBoxesOn(e.target.checked)}/>未来占用</label>
        {boxesOn&&<select aria-label="未来占用时长" value={horizon} onChange={e=>setHorizon(Number(e.target.value))}>
          {[3,6,9,12].map(n=><option key={n} value={n}>{n} 秒</option>)}
        </select>}
        {boxesOn&&<button title="也可直接点选目标车残影跳到对应时刻" type="button" disabled={timeSec>=props.durationSec} onClick={()=>props.onTime(Math.min(props.durationSec,timeSec+horizon))}>跳至 +{horizon}s →</button>}
      </div>
      <div className="scene-coordinate">{measuring?'在画面上点选两点测量距离':hover?`x ${hover.x.toFixed(2)} m　y ${hover.y.toFixed(2)} m`:boxesOn?(viewMode==='ground'?'点击旗标/残影跳转 · 悬停时间轴或时空曲线联动':'点击残影跳转时间 · 慢车虚线为相对后退'):'滚轮缩放 · 拖动画布 · 点击车辆编辑'}</div>
    </div>
    {spatioOpen&&<SpatioTemporalPanel series={spatioSeries} timeSec={timeSec} durationSec={props.durationSec} hoverTimeSec={hoverTimeSec} onTime={props.onTime} onHoverTime={setHoverTimeSec} onClose={()=>setSpatioOpen(false)}/>}
    {showRealCharts && cmbTrial && scene && (
      <RealTrialCharts
        scene={scene}
        egoSpeedMps={egoSpeedMps}
        trial={cmbTrial}
        selectedObjectId={selectedObject?.id ?? null}
        stale={cmbStale}
        timeSec={timeSec}
        gapThresholdM={activeTrigMeta?.gapRule?.value ?? null}
        onTime={props.onTime}
        onClose={() => setShowRealCharts(false)}
      />
    )}
    <dialog ref={replayDialogRef} className="cmb-replay-dialog" aria-label="独立 PNC 运行画面回放" onClose={() => openReplayModal(null)}>
      {replayModal && (
        <div className="cmb-replay-body">
          <header>
            <strong>独立 PNC 运行画面 · {replayModal.title}</strong>
            <button type="button" onClick={() => openReplayModal(null)}>关闭回放</button>
          </header>
          <iframe title="独立 PNC 运行画面" key={replayModal.runId} src={`/?run=${encodeURIComponent(replayModal.runId)}&trial=1&gap=${replayModal.leadGapM}`} />
        </div>
      )}
    </dialog>
    <SceneTimeline overlayStale={cmbStale} {...props} scene={scene} hoverTimeSec={hoverTimeSec} onHoverTime={setHoverTimeSec} leader={leader} onEditLeader={configuring?undefined:editLeader} egoSelected={egoSelected} onSelectEgo={configuring?undefined:()=>{setLarge(false);onSelectEgo?.();}} onEgoSpeedKph={setup?kph=>{const clamped=Math.max(0,Math.min(100,kph));setup.change({ego_speed_mps:clamped/3.6});props.onSpeed(clamped/3.6);}:undefined} activeActionIndex={!egoSelected&&focusedAction&&focusedAction.id===selectedId?focusedAction.index:null} selectedId={egoSelected?null:selectedId} onSelect={onSelect} onActionSelect={(id,index)=>{setLarge(false);setFocusedAction({id,index});props.onFocusAction?.(id,index);}}/>
  </section>;
}
