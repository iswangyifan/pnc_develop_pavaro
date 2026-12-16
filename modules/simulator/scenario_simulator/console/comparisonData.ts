import {buildStoryboard,objectActions,parseVirtualSceneLibraryPbTxt,simulateVirtualScene,type VirtualSceneConfig} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import type {Environment,Package} from './CaseExecution';
import {buildLeadPreview,egoRearAxleLongitudinalGap,sampleLeadPreview,storyboardEventTimes} from './lead-actions.mjs';

type Point={x:number;y:number};
type Event={elapsed_sec:number;object_id:number;kind:string;segment_index:number};
type State={elapsed_sec:number;paused:boolean;ego:Point&{theta:number};obstacle?:Array<Point&{id:number;is_lead?:boolean}>;scene_event?:Event[]};
type Tractor={length:number;back_overhang_length:number};
export type Sample={t:number;actual?:Point;expected?:Point};
export type Comparison={targets:{id:number;label:string;lead:boolean}[];compare:(id:number)=>Sample[];events:Event[];names:Map<number,string[]>;curved:boolean};

export function relative(ego:State['ego'],o:Point,offset:number){
  const dx=o.x-ego.x,dy=o.y-ego.y,c=Math.cos(ego.theta??0),s=Math.sin(ego.theta??0);
  return {x:egoRearAxleLongitudinalGap(ego,o,offset),y:dy*c-dx*s};
}

export function buildLeadComparisonPreview(scene:VirtualSceneConfig,e:Environment){
  const eventTimes=storyboardEventTimes(buildStoryboard(scene,e.ego_speed_mps),scene);
  return buildLeadPreview(e,e.lead_actions??[],eventTimes,{allowUnresolved:true});
}

export function expectedLeadPosition(preview:ReturnType<typeof buildLeadPreview>,t:number):Point{
  const sample=sampleLeadPreview(preview,t);
  return {x:sample.x,y:sample.y};
}

export async function loadComparison(url:string,signal:AbortSignal):Promise<Comparison>{
  const file=async(name:string)=>{
    const r=await fetch(url+'/files/'+name,{signal});
    if(!r.ok)throw Error('缺少运行快照 '+name);
    return r;
  };
  const [snapshot,config]=await Promise.all(['case.json','effective-config.json'].map(async name=>(await file(name)).json()));
  const {environment:e,id,library_pbtxt}=snapshot as Package;
  const scene=parseVirtualSceneLibraryPbTxt(library_pbtxt).scenarios.find(s=>s.id===id);
  if(!scene)throw Error('快照中没有对应场景');
  const truck:Tractor=config.truck?.tractor_config;
  const offset=truck?.length/2-truck?.back_overhang_length;
  if(!Number.isFinite(offset))throw Error('缺少后轴偏移，无法对齐坐标');
  const names=new Map(scene.objects.map(o=>[o.id,objectActions(o).map((a,i)=>a.name||'动作 '+(i+1))]));
  const leadPreview=e.lead_enabled?buildLeadComparisonPreview(scene,e):null;
  const targets=scene.objects.map(o=>({id:o.id+1000000,label:'目标 #'+o.id,lead:false}));
  const rows:{t:number;points:Map<number,Point>}[]=[];
  let events:Event[]=[],leadId:number|undefined;
  const reader=(await file('truth.jsonl')).body!.pipeThrough(new TextDecoderStream()).getReader();
  let buffer='';
  // scene_event 是引擎累计列表。只留相对位置，避免长期持有规划点和预测点。
  function consume(line:string){
    if(!line.trim())return;
    const s:State=JSON.parse(line).message;
    if(s.scene_event?.length)events=s.scene_event;
    if(s.paused||!s.ego||!Number.isFinite(s.elapsed_sec)||s.elapsed_sec<=(rows.at(-1)?.t??-1))return;
    const points=new Map<number,Point>();
    for(const o of s.obstacle??[]){
      if(o.is_lead)leadId=o.id;
      points.set(o.id,relative(s.ego,o,offset));
    }
    rows.push({t:s.elapsed_sec,points});
  }
  try{
    while(true){
      const {value,done}=await reader.read();
      if(done)break;
      const lines=(buffer+value).split('\n');
      buffer=lines.pop()!;
      for(const line of lines)consume(line);
    }
    consume(buffer);
  }finally{await reader.cancel();}
  if(!rows.length)throw Error('缺少有效运行帧');
  if(leadId!==undefined&&e.lead_enabled)targets.push({id:leadId,label:'领航车',lead:true});
  const compare=(target:number)=>rows.map(({t,points})=>{
    const actual=points.get(target);
    if(target===leadId)return {t,actual,expected:leadPreview?expectedLeadPosition(leadPreview,t):undefined};
    const pose=simulateVirtualScene(scene,e.ego_speed_mps,t).objects.find(o=>o.id===target-1000000);
    return {t,actual,expected:pose?.alive?{x:pose.x,y:pose.y}:undefined};
  });
  return {targets,compare,events,names,curved:e.road!=='straight'};
}
