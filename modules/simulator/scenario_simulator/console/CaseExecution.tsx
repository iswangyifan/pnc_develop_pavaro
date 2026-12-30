import {RunComparison} from './RunComparison';
import { useEffect, useLayoutEffect, useMemo, useRef, useState, type MouseEvent } from 'react';
import type { VirtualSceneConfig, VirtualSceneLibraryConfig } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import { parseVirtualSceneLibraryPbTxt, virtualSceneToPbTxt, objectActions, validateRelativeTriggers, virtualSceneLibraryToPbTxt } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import { LeaderSetup, type SceneSetup } from './SceneSetup';
import { EgoInspector, formatKph } from './EgoInspector';
import { RoadInspector, roadSummaryText } from './RoadInspector';
import './case-execution.css';
import './run-center.css';
import { QueuePanel, QueueHistory, useQueues } from './CaseQueue';
function navigateWorkspace(event:MouseEvent<HTMLAnchorElement>,panel:string){
  if(window.parent===window||event.ctrlKey||event.metaKey||event.shiftKey||event.altKey)return;
  event.preventDefault();
  window.parent.postMessage({type:'synthetic-workspace',panel},location.origin);
}
function openRun(event:MouseEvent<HTMLAnchorElement>,url:string){
  if(window.parent===window||event.ctrlKey||event.metaKey||event.shiftKey||event.altKey)return;
  event.preventDefault();
  window.parent.location.assign(url);
}

export type LeadAction={at?:number;speed_kph?:number;type?:'speed'|'emergency_brake'|'lane_change';accel_mps2?:number;trigger?:'time'|'ego_gap'|'after_object_event';direction?:'left'|'right';gap_op?:'lte'|'gte';gap_m?:number;min_at?:number;object_id?:number;event_name?:'spawn'|'fire'|'segment_start'|'segment_done'|'line_done';action_index?:number;delay_sec?:number};
export type Environment={road:string;lane_transition?:{side:'left'|'right';start_m:number;length_m:number;end_width_m:number};road_length_m:number;lane_count:number;lane_width_m:number;max_speed_limit_kph?:number;ego_lane:number;ego_s_m:number;ego_speed_mps:number;with_trailer:boolean;mass_ton:number;control_mode:string;lead_enabled:boolean;lead_actions?:LeadAction[];lead_gap_m:number;lead_speed_mps:number;platoon_speed_kph:number;duration_sec:number;initialization:string;algorithm_profile:string;control:boolean;safety:boolean;safety_monitor:boolean;record_ebag?:boolean;osm_map?:string;ego_init_x?:number;ego_init_y?:number;ego_init_heading?:number;curve_entry_m?:number;curve_radius_m?:number;curve_angle_deg?:number;curve_direction?:'left'|'right';curve_mid_m?:number;curve_exit_m?:number};
export type EnvironmentUpdate={token:number;id:number;patch:Partial<Environment>;sourceEnvironment?:Environment};
import {sceneWarnings} from './ObjectPanel';
import {runEvidence,type SceneCheck,type TopicObservationReport} from './Observation';
import {TEMPLATE_BLOCKED_MESSAGE} from './run-blockers.mjs';
type Draft={source_case_id:string;parameters_confirmed:boolean;notes:string;revision:number;environment:Environment};
export type Package=Draft & {schema_version:number;id:number;name:string;library_pbtxt:string};
type Run={scene_check?:SceneCheck;id:string;trial?:boolean;scene_id:number;name:string;source_case_id?:string;status:string;stop_requested?:boolean;elapsed_sec:number;requested_duration_sec:number;error?:string;cleanup_error?:string;data_error?:string;cleaned?:boolean;legacy_evidence?:boolean;created_at:string;finished_at?:string;monitor_url:string;recording?:Record<string,number|string|boolean>;files:string[];environment?:Environment;case_revision?:number;queue_id?:string;ebag?:{enabled:boolean;status:string;error?:string;files:{name:string;size_bytes:number;sha256:string}[]}};
const labels:Record<string,string>={preparing:'初始化',running:'运行中',stopping:'停止中',finalizing:'收尾中',completed:'执行完成',stopped:'已停止',failed:'执行失败',incomplete:'留证或清理不完整',interrupted:'服务中断'};
const activeStatuses=['preparing','running','stopping','finalizing'];
const abnormalStatuses=['failed','incomplete','interrupted'];
const runDate=new Intl.DateTimeFormat('zh-CN',{year:'numeric',month:'2-digit',day:'2-digit',hour:'2-digit',minute:'2-digit',second:'2-digit',hourCycle:'h23'});
const formatDate=(value:string)=>Number.isFinite(Date.parse(value))?runDate.format(new Date(value)):'—';
const formatSeconds=(value:number)=>Number.isFinite(value)?value.toFixed(2):'—';
const request=async(path:string,options?:RequestInit)=>{const r=await fetch(path,options);const d=await r.json();if(!r.ok||d.ok===false)throw new Error(d.message||`请求失败 ${r.status}`);return d;};
function useRuns(){
  const [runs,setRuns]=useState<Run[]>([]);
  const [error,setError]=useState('');
  const [loading,setLoading]=useState(true);
  const [revision,setRevision]=useState(0);
  useEffect(()=>{
    const controller=new AbortController();
    let timer:ReturnType<typeof setTimeout>;
    async function poll(){
      try{
        const data=await request('/api/case-runs',{signal:controller.signal,cache:'no-store'});
        if(!controller.signal.aborted){setRuns(data);setError('');}
      }catch(error){
        if(!controller.signal.aborted)setError(error instanceof Error?error.message:'读取失败');
      }finally{
        if(!controller.signal.aborted){
          setLoading(false);
          timer=setTimeout(poll,1000);
        }
      }
    }
    void poll();
    return()=>{controller.abort();clearTimeout(timer);};
  },[revision]);
  return {runs,error,loading,refresh:()=>setRevision(value=>value+1)};
}

function RunStatus({status}:{status:string}){
  return <span className="run-status" data-status={status}>{labels[status]??status}</span>;
}

function RunDetail({run,refresh}:{run:Run;refresh:()=>void}){
  const [pending,setPending]=useState('');
  const [actionError,setActionError]=useState('');
  const [stopRequested,setStopRequested]=useState(false);
  const [topicReport,setTopicReport]=useState<TopicObservationReport>();
  const [topicError,setTopicError]=useState('');
  const [topicChecking,setTopicChecking]=useState(false);
  const active=activeStatuses.includes(run.status);
  const canStop=['preparing','running'].includes(run.status);
  const showReplay=run.files.includes('truth.jsonl');
  const evidenceFiles=run.files.filter(name=>!name.startsWith('ebag/'));
  const evidence=runEvidence(run,{report:topicReport,error:topicError,checking:topicChecking});
  async function act(action:'stop'|'cleanup'){
    setPending(action);
    setActionError('');
    try{
      await request(`/api/case-runs/${encodeURIComponent(run.id)}/${action}`,{method:'POST'});
      if(action==='stop')setStopRequested(true);
      refresh();
    }catch(error){
      setActionError(error instanceof Error?error.message:'操作失败');
    }finally{
      setPending('');
    }
  }
  async function checkTopics(){
    setTopicChecking(true);setTopicError('');
    try{setTopicReport(await request(`/api/case-runs/${encodeURIComponent(run.id)}/topic-observations`));}
    catch(error){setTopicError(error instanceof Error?error.message:'核对失败');}
    finally{setTopicChecking(false);}
  }
  return <article className="run-detail" aria-labelledby="run-detail-title">
    <header className="run-detail-heading">
      <div>
        <div className="run-detail-title"><h2 id="run-detail-title">{run.trial?"[试运行] ":""}{run.name}</h2><RunStatus status={run.status}/></div>
        <p>场景 #{run.scene_id}{run.source_case_id&&` · 来源 ${run.source_case_id}`}</p>
      </div>
      <div className="run-detail-actions">
        {!active&&<a className="run-button run-delivery" href={`/api/case-runs/${encodeURIComponent(run.id)}/delivery-bundle`}>📦 导出交付包</a>}
        <a className="run-button run-primary" href={run.monitor_url} onClick={event=>openRun(event,run.monitor_url)}>{active?'查看独立监控':showReplay?'打开回放':'查看结束快照'}</a>
      </div>
    </header>
    <section className="run-delivery-summary" aria-label="四态交付证据摘要">
      {evidence.map(card=><article key={card.id} className="run-delivery-card" data-tone={card.tone}>
        <h3>{card.title}</h3>{card.lines.map((line,index)=><p key={index}>{line}</p>)}
        {card.id==='ebag'&&run.ebag?.status==='ready'&&!active&&<button className="run-evidence-check" disabled={topicChecking} onClick={()=>void checkTopics()}>{topicChecking?'正在核对…':topicReport?'重新核对 ebag 通道':'核对 ebag 通道'}</button>}
      </article>)}
    </section>
    <dl className="run-facts">
      <div><dt>仿真时长</dt><dd>{formatSeconds(run.elapsed_sec)} <small>/ {run.requested_duration_sec} s</small></dd></div>
      <div><dt>创建时间</dt><dd><time dateTime={run.created_at}>{formatDate(run.created_at)}</time></dd></div>
      {run.finished_at&&<div><dt>结束时间</dt><dd><time dateTime={run.finished_at}>{formatDate(run.finished_at)}</time></dd></div>}
    </dl>
    {run.environment&&<div className="run-env-chips" aria-label="用例环境摘要">
      <span>{(run.environment.ego_speed_mps*3.6).toFixed(0)} km/h</span>
      <span>{run.environment.mass_ton} t</span>
      <span>{run.environment.with_trailer?'带挂':'无挂'}</span>
      <span>{run.environment.lead_enabled?'领航':'无领航'}</span>
      <span>{run.environment.control_mode} 模型</span>
      <span>{run.environment.duration_sec} s</span>
      {run.environment.record_ebag&&<span>ebag</span>}
      {run.case_revision!=null&&<span>修订 {run.case_revision}</span>}
      {run.queue_id&&<span title={run.queue_id}>队列 {run.queue_id.slice(0,8)}</span>}
    </div>}
    {(run.legacy_evidence||run.error||run.cleanup_error||run.data_error||actionError)&&<div className="run-notices">
      {run.legacy_evidence&&<p>早期实验记录，未按当前版本的留证标准校验。</p>}
      {[run.error,run.cleanup_error,run.data_error,actionError].filter(Boolean).map((message,index)=><p key={index} role="alert">{message}</p>)}
    </div>}
    {(canStop||(!active&&run.cleanup_error&&!run.cleaned))&&<div className="run-actions">
      {canStop&&<button className="run-button" disabled={!!pending||!!run.stop_requested||stopRequested} onClick={()=>void act('stop')}>{run.stop_requested||stopRequested?'已请求停止':pending==='stop'?'正在提交…':'停止此任务'}</button>}
      {!active&&run.cleanup_error&&!run.cleaned&&<button className="run-button" disabled={!!pending} onClick={()=>void act('cleanup')}>{pending==='cleanup'?'正在清理…':'重试清理归属进程'}</button>}
    </div>}
    {!active&&showReplay&&<RunComparison id={run.id} ready={run.ebag?.status==="ready"}/>}
    <section className="run-ebag" aria-label="ebag 录包">
      <h3>ebag 录包</h3>
      {!run.ebag?.enabled?<p>{run.trial?'试运行仅保留回看。如需交付 ebag，请返回场景搭建，选择「配置并运行」并勾选录制。':'本次未启用 ebag 录制。'}</p>:run.ebag.status==='ready'?<>
        <p>已生成本次仿真环境的 Topic 录包，包含初始化与收尾阶段。</p>
        <ul>{run.ebag.files.map(file=><li key={file.name}>
          <a className="run-button" href={`/api/case-runs/${encodeURIComponent(run.id)}/files/${encodeURIComponent(file.name)}`}>下载 ebag · {(file.size_bytes/1024/1024).toFixed(2)} MB</a>
          <small>{file.name.slice(5)}</small>
        </li>)}</ul>
      </>:run.ebag.status==='failed'?<p role="alert">{run.ebag.error||'ebag 未完成落盘'}</p>:<p>{active?'录包随任务进行，任务结束并完成落盘后可下载。':'录包尚未完成落盘，请检查任务错误与进程清理状态。'}</p>}
    </section>
    <section className="run-evidence" aria-labelledby="run-evidence-title">
      <h3 id="run-evidence-title">{run.ebag?.enabled?'其他证据文件':'证据文件'} <small>{evidenceFiles.length} 个</small>{evidenceFiles.length>0&&<a className="run-button run-bundle" href={`/api/case-runs/${encodeURIComponent(run.id)}/bundle`}>打包下载 zip</a>}</h3>
      {evidenceFiles.length?<ul>{evidenceFiles.map(name=><li key={name}>
        <a href={`/api/case-runs/${encodeURIComponent(run.id)}/files/${encodeURIComponent(name)}`}>{name}</a>
      </li>)}</ul>:<p>{active?'本次运行尚未生成证据文件。':'本次运行没有可用的证据文件。'}</p>}
      {run.recording&&<details><summary>查看记录器数据</summary><pre>{JSON.stringify(run.recording,null,2)}</pre></details>}
    </section>
  </article>;
}

export function RunCenter(){
  const {runs,error,loading,refresh}=useRuns();
  const {queues,error:queueError}=useQueues();
  const [query,setQuery]=useState('');
  const [filter,setFilter]=useState('all');
  const [selectedId,setSelectedId]=useState<string>();
  useEffect(()=>{
    function selectRun(event:MessageEvent){
      if(event.origin!==location.origin||event.source!==window.parent||event.data?.type!=='synthetic-select-run'||typeof event.data.id!=='string')return;
      setSelectedId(event.data.id);setQuery('');setFilter('all');
    }
    window.addEventListener('message',selectRun);
    return()=>window.removeEventListener('message',selectRun);
  },[]);
  const keyword=query.trim().toLowerCase();
  const visible=runs.filter(run=>{
    const matchesStatus=filter==='all'||(filter==='active'?activeStatuses.includes(run.status):filter==='abnormal'?abnormalStatuses.includes(run.status):run.status===filter);
    return matchesStatus&&[`#${run.scene_id}`,run.name,run.source_case_id,run.id].some(value=>value?.toLowerCase().includes(keyword));
  });
  const selected=visible.find(run=>run.id===selectedId)??visible[0];
  return <main className="run-center">
    <header className="run-center-heading">
      <div><h1>运行记录</h1><p>独立用例的回放、执行状态与留证。执行完成不代表算法通过。</p></div>
      <button className="run-button" onClick={refresh}>刷新</button>
    </header>
    {error&&<p className="run-load-error" role="alert">无法更新运行记录：{error}{runs.length?'。下方为上次获取的记录。':''}</p>}
    <details className="run-queue-history"><summary>批量队列历史 · {queues.length} 个{queueError?' · 读取异常':''}</summary><QueueHistory queues={queues} error={queueError} onSelectRun={id=>{setSelectedId(id);setQuery('');setFilter('all');}}/></details>
    <div className="run-layout">
      <section className="run-browser" aria-label="检索运行记录">
        <div className="run-filters">
          <input type="search" aria-label="搜索运行记录" placeholder="搜索名称、场景 ID、来源用例" value={query} onChange={event=>setQuery(event.target.value)}/>
          <div>
            <select aria-label="执行状态" value={filter} onChange={event=>setFilter(event.target.value)}>
              <option value="all">全部状态</option><option value="active">执行中</option><option value="completed">执行完成</option><option value="abnormal">异常</option><option value="stopped">已停止</option>
            </select>
            {!loading&&(!error||runs.length>0)&&<span>{visible.length} / {runs.length} 条</span>}
          </div>
        </div>
        <ul className="run-results">{visible.map(run=><li key={run.id}>
          <button className="run-result" aria-current={run.id===selected?.id?'true':undefined} onClick={()=>setSelectedId(run.id)}>
            <strong>{run.trial?"[试运行] ":""}{run.source_case_id||run.name}</strong>
            {run.source_case_id&&<small className="run-source-name">{run.name}</small>}
            <span>#{run.scene_id} · <time dateTime={run.created_at}>{formatDate(run.created_at)}</time></span>
            <span className="run-result-status"><RunStatus status={run.status}/>{run.ebag?.enabled&&<small className="run-ebag-badge">{run.ebag.status==='ready'?'ebag 可下载':run.ebag.status==='failed'?'录包失败':'录包处理中'}</small>}</span>
          </button>
        </li>)}</ul>
      </section>
      {selected?<RunDetail key={selected.id} run={selected} refresh={refresh}/>:<div className="run-empty" role="status">
        <h2>{loading?'正在读取运行记录…':error&&!runs.length?'暂时无法读取记录':runs.length?'没有匹配的记录':'还没有独立运行记录'}</h2>
        {!loading&&!runs.length&&!error&&<a href="/?panel=virtual-scene" onClick={event=>navigateWorkspace(event,'virtual-scene')}>前往场景搭建</a>}
        {!!runs.length&&<button className="run-button" onClick={()=>{setQuery('');setFilter('all');}}>清除筛选</button>}
      </div>}
    </div>
  </main>;
}

export function CaseExecution({selection,onEnvironment,onLoad,onClose,onJumpToScene,derivedScene,environmentUpdate,onSavedIds,templateBlocked=false}:{onSavedIds?:(ids:number[])=>void;derivedScene?:{from:number;to:number;token:number};environmentUpdate?:EnvironmentUpdate;selection?:{library:VirtualSceneLibraryConfig;scene?:VirtualSceneConfig;loaded:boolean};onEnvironment:(e:SceneSetup|null)=>void;onLoad:(p:Package)=>void;onClose?:()=>void;onJumpToScene?:(target:'road'|'ego'|'lead'|'object')=>void;templateBlocked?:boolean}) {
  const [defaults,setDefaults]=useState<Environment|null>(null),[error,setError]=useState(''),[message,setMessage]=useState('');
  const [saved,setSaved]=useState<Package[]>([]),[busy,setBusy]=useState(false);
  const [savedLoaded,setSavedLoaded]=useState(false);
  const [queueSel,setQueueSel]=useState<number[]>([]);
  const [inlineEdit,setInlineEdit]=useState<'road'|'ego'|'object'|null>(null);
  const leadWrapRef=useRef<HTMLSpanElement>(null);
  const [drafts,setDrafts]=useState<Record<string,Draft>>(()=>{try{return JSON.parse(localStorage.getItem('pnc-complete-case-drafts')??'{}');}catch{return {};}});
  const {runs,error:runError,refresh}=useRuns();
  const {queues,error:queueError,active:activeQueue,refresh:refreshQueues}=useQueues();
  const activeIndependent=runs.some(r=>activeStatuses.includes(r.status)||!!r.cleanup_error&&!r.cleaned);
  useEffect(()=>{void request('/api/case-defaults').then(d=>{
    const e=d.scenario.ego??{},p=d.scenario.platoon??{},l=d.scenario.lead_vehicle??{},road=d.scenario.lane_source??{};
    setDefaults({road:'straight',road_length_m:3000,lane_count:road.lane_num??3,lane_width_m:road.lane_width??3.75,ego_lane:e.init_lane_order??1,ego_s_m:e.init_s??20,ego_speed_mps:e.init_speed??0,with_trailer:e.with_trailer??false,mass_ton:d.truck.default_mass,control_mode:e.control_mode??'k',lead_enabled:false,lead_gap_m:l.init_gap??40,lead_speed_mps:l.cruise_speed??20,platoon_speed_kph:p.target_speed_kph??72,duration_sec:30,initialization:'cold_start',algorithm_profile:'current_frozen',control:true,safety:true,safety_monitor:true,record_ebag:true});
  }).catch(error=>setError(error.message));void request('/api/case-packages').then((data:Package[])=>{
    setSaved(data);
    setDrafts(current=>{
      let changed=false;
      const next={...current};
      for(const pkg of data){
        const local=next[pkg.id];
        if(local&&(local.revision??0)<(pkg.revision??0)){delete next[pkg.id];changed=true;}
      }
      if(changed)localStorage.setItem('pnc-complete-case-drafts',JSON.stringify(next));
      return changed?next:current;
    });
    setSavedLoaded(true);
  }).catch(error=>setError(error.message));},[]);
  const id=selection?.scene?.id;
  const draft=useMemo(()=>id!=null?(drafts[id]??saved.find(p=>p.id===id)??(defaults?{source_case_id:'',parameters_confirmed:false,notes:'',revision:0,environment:defaults}:null)):null,[id,drafts,saved,defaults]);

  useEffect(()=>{if(defaults&&savedLoaded)onSavedIds?.([...new Set([...saved.map(p=>p.id),...Object.keys(drafts).map(Number)])]);},[saved,drafts,defaults,savedLoaded,onSavedIds]);
  const appliedClone=useRef<number>();
  useEffect(()=>{
    if(!derivedScene||!defaults||appliedClone.current===derivedScene.token)return;
    const source=drafts[derivedScene.from]??saved.find(p=>p.id===derivedScene.from)??{source_case_id:'',parameters_confirmed:false,notes:'',revision:0,environment:defaults};
    appliedClone.current=derivedScene.token;
    setDrafts(current=>{const next={...current,[derivedScene.to]:{...source,revision:0,notes:source.notes+'\n邻道保持对照：从场景 #'+derivedScene.from+' 复制环境与初态，仅替换切入横向动作。',environment:{...source.environment}}};localStorage.setItem('pnc-complete-case-drafts',JSON.stringify(next));return next;});
    setMessage('对照场景已派生，运行环境已复制；请复核并分别保存两组用例快照。');
  },[derivedScene,defaults,saved,drafts]);
  const appliedEnvironmentUpdate=useRef<number>();
  useEffect(()=>{
    if(!environmentUpdate||!defaults||!savedLoaded||appliedEnvironmentUpdate.current===environmentUpdate.token)return;
    appliedEnvironmentUpdate.current=environmentUpdate.token;
    const request=environmentUpdate;
    setDrafts(current=>{
      const existing=current[request.id]??saved.find(p=>p.id===request.id);
      const base:Draft=existing??{source_case_id:'',parameters_confirmed:false,notes:'',revision:0,environment:request.sourceEnvironment??defaults};
      const next={...current,[request.id]:{...base,environment:{...base.environment,...request.patch}}};
      localStorage.setItem('pnc-complete-case-drafts',JSON.stringify(next));
      return next;
    });
  },[environmentUpdate,defaults,saved,savedLoaded]);
  const update=(patch:Partial<Draft>)=>{if(id==null||!draft)return;setDrafts(current=>{const next={...current,[id]:{...draft,...patch}};localStorage.setItem('pnc-complete-case-drafts',JSON.stringify(next));return next;});};
  const patch=(key:keyof Environment,value:number|string|boolean)=>{if(draft)update({environment:{...draft.environment,[key]:value}});};
  const payload=():Package=>{
    if(!selection?.scene||!draft)throw new Error('场景尚未加载');
    selection.library.scenarios.forEach(validateRelativeTriggers);
    return {schema_version:1,id:selection.scene.id,name:selection.scene.name,source_case_id:draft.source_case_id,parameters_confirmed:draft.parameters_confirmed,notes:draft.notes,revision:draft.revision,environment:draft.environment,library_pbtxt:virtualSceneLibraryToPbTxt(selection.library)};
  };
  const setup=useMemo<SceneSetup|null>(()=>draft&&savedLoaded&&selection?.loaded?{
    warnings:sceneWarnings(selection.scene?.objects??[],draft.environment),
    buildCase:payload,
    environment:draft.environment,
    scene:selection.scene,
    change:values=>update({environment:{...draft.environment,...(values.road && values.road!=='straight'?{lane_transition:undefined}:{}),...values}})
  }:null,[draft,id,savedLoaded,selection]);
  useLayoutEffect(()=>onEnvironment(setup),[setup,onEnvironment]);
  async function action(run:boolean){
    if(templateBlocked){setError(TEMPLATE_BLOCKED_MESSAGE);return;}
    setBusy(true);setError('');
    try{
      const p=payload();
      const data=await request(run?'/api/case-runs':'/api/case-packages',{
        method:run?'POST':'PUT',headers:{'Content-Type':'application/json'},body:JSON.stringify(p),
      });
      if(run){
        setMessage('独立任务已创建，正在打开运行记录。');
        refresh();
        if(window.parent!==window)window.parent.postMessage({type:'synthetic-run-created',id:data.run.id},location.origin);
        else location.assign('/?panel=case-runs');
      }else{
        setSaved(current=>[...current.filter(c=>c.id!==p.id),data.case]);
        update({revision:data.case.revision});
        setMessage('完整用例已保存：环境与场景快照一并持久保留。');
      }
    }catch(error){
      setError(error instanceof Error?error.message:'操作失败');
    }finally{setBusy(false);}
  }
  function loadSaved(p:Package){try{if(selection)localStorage.setItem('pnc-case-before-import',virtualSceneLibraryToPbTxt(selection.library));onLoad(p);setDrafts(current=>({...current,[p.id]:p}));setMessage('已载入完整用例；磁盘目标场景库未覆盖，原编辑稿保存在本地导入备份。');}catch(error){setError(error instanceof Error?error.message:'载入失败');}}
  const number=(key:keyof Environment,label:string,options:{factor?:number;step?:number;digits?:number}={})=>{const factor=options.factor??1;const digits=options.digits??(factor===3.6?2:4);return <label><span>{label}</span><input type="number" step={options.step??.5} value={draft?Number((Number(draft.environment[key])*factor).toFixed(digits)):''} onChange={e=>patch(key,Number(e.target.value)/factor)}/></label>;};
  return <section className="case-execution" aria-label="完整用例配置与执行"><header><strong>配置并运行当前场景</strong><span className="case-header-actions"><a href="/?panel=case-runs" onClick={event=>navigateWorkspace(event,'case-runs')}>全部运行记录</a>{onClose&&<button className="case-close" aria-label="关闭用例配置" title="关闭（返回场景编辑）" onClick={onClose}>×</button>}</span></header><p className="case-current-snapshot">场景：<b>{selection?.scene?.name??'尚未选择'}</b>。本次使用当前编辑稿和下方环境创建独立任务；无需先保存场景库。</p>
    {templateBlocked&&<p role="alert" className="case-blocked">{TEMPLATE_BLOCKED_MESSAGE}</p>}
    {!draft&&<p>{error||'正在读取模板与车型默认配置…'}</p>}
    {draft&&!savedLoaded&&<p>{error||"正在读取已保存的用例环境…"}</p>}
    {draft&&setup&&(()=>{
      const env=draft.environment;
      const roadDesc=roadSummaryText(env);
      const egoDesc=`${formatKph(env.ego_speed_mps)} km/h · ${(env.road==='ramp'||env.road==='osm')?'OSM 起点':`车道 ${env.ego_lane}`} · ${env.with_trailer?'带挂':'无挂'} ${Number(env.mass_ton.toFixed(1))}t · ${env.control_mode}`;
      const leadDesc=env.lead_enabled?`纵距 ${env.lead_gap_m}m · ${formatKph(env.lead_speed_mps)} km/h · ${env.lead_actions?.length??0} 动作`:'单车无领航';
      const objs=selection?.scene?.objects??[];
      const segTotal=objs.reduce((sum,o)=>sum+objectActions(o).length,0);
      const objDesc=`${objs.length} 个目标 · ${segTotal} 段动作`;
      const jump=(target:'road'|'ego'|'lead'|'object')=>{if(onJumpToScene)onJumpToScene(target);else onClose?.();};
      const toggleInline=(target:'road'|'ego'|'object')=>setInlineEdit(cur=>cur===target?null:target);
      const openLeadDialog=()=>leadWrapRef.current?.querySelector<HTMLButtonElement>('.lead-toggle')?.click();
      return <>
        <section className="case-summary-card" aria-label="本次运行的场景核对">
          <div className="case-summary-top">
            <strong>本次运行的场景核对</strong>
            <small>点任意项原地核对或微调，无需反复退出抽屉</small>
          </div>
          <span ref={leadWrapRef} className="case-lead-host" aria-hidden="true"><LeaderSetup key={id} setup={setup}/></span>
          <div className="case-summary-grid">
            <button type="button" className={`case-summary-pill ${inlineEdit==='road'?'is-open':''}`} aria-expanded={inlineEdit==='road'} data-jump="road" onClick={()=>toggleInline('road')}>
              <span className="pill-main"><i className="obj-dot dot-road"/><span><b>道路</b> · {roadDesc}</span></span>
              <span className="pill-go">{inlineEdit==='road'?'收起 ▴':'微调 ▾'}</span>
            </button>
            <button type="button" className={`case-summary-pill ${inlineEdit==='ego'?'is-open':''}`} aria-expanded={inlineEdit==='ego'} data-jump="ego" onClick={()=>toggleInline('ego')}>
              <span className="pill-main"><i className="obj-dot dot-ego"/><span><b>自车</b> · {egoDesc}</span></span>
              <span className="pill-go">{inlineEdit==='ego'?'收起 ▴':'微调 ▾'}</span>
            </button>
            <button type="button" className="case-summary-pill" data-jump="lead" onClick={openLeadDialog}>
              <span className="pill-main"><i className="obj-dot dot-lead"/><span><b>领航车</b> · {leadDesc}</span></span>
              <span className="pill-go">弹窗改 ↗</span>
            </button>
            <button type="button" className={`case-summary-pill ${inlineEdit==='object'?'is-open':''}`} aria-expanded={inlineEdit==='object'} data-jump="object" onClick={()=>toggleInline('object')}>
              <span className="pill-main"><i className="obj-dot dot-target"/><span><b>障碍物</b> · {objDesc}</span></span>
              <span className="pill-go">{inlineEdit==='object'?'收起 ▴':'核对 ▾'}</span>
            </button>
          </div>
          {inlineEdit&&(
            <div className="case-inline-editor" data-inline-editor={inlineEdit}>
              <div className="case-inline-head">
                <strong>{inlineEdit==='road'?'原地微调 · 道路设置':inlineEdit==='ego'?'原地微调 · 自车属性':'障碍物动作概览'}</strong>
                <div className="case-inline-actions">
                  {inlineEdit==='object'&&<button type="button" className="case-inline-jump" onClick={()=>jump('object')}>返回画布编排动作 →</button>}
                  <button type="button" onClick={()=>setInlineEdit(null)}>收起</button>
                </div>
              </div>
              {inlineEdit==='road'&&<RoadInspector setup={setup}/>}
              {inlineEdit==='ego'&&<EgoInspector setup={setup}/>}
              {inlineEdit==='object'&&(
                <div className="case-inline-objects">
                  {objs.length===0?<p className="case-inline-empty">当前场景暂无障碍物，可点击上方「返回画布编排动作」添加。</p>:objs.map(o=>(
                    <div key={o.id} className="case-inline-obj-row">
                      <strong>目标 #{o.id}</strong>
                      <span>出生 ({o.x_m.toFixed(1)}m, {o.y_m.toFixed(1)}m) · {objectActions(o).map(a=>`${a.name||a.motion} ${Number(a.duration_sec.toFixed(1))}s`).join(' → ')}</span>
                    </div>
                  ))}
                </div>
              )}
            </div>
          )}
        </section>
        {!!setup.warnings.length&&<div className="scene-notes" role="status">搭建提醒 · {setup.warnings.join('，')}</div>}

        <div className="case-section-title">运行与交付设置</div>
        <div className="case-fields case-basic-fields">
          {number('duration_sec','运行时长 (s，1–600)',{step:1})}
          <label><span>来源用例 ID（选填，留空作为平台样例）</span><input value={draft.source_case_id} placeholder="如 PLNTC-09-011-02" onChange={e=>update({source_case_id:e.target.value,parameters_confirmed:false})}/></label>
        </div>
        {!!draft.source_case_id&&<label className={`case-confirm-source ${draft.parameters_confirmed?'is-confirmed':''}`}><input type="checkbox" checked={draft.parameters_confirmed} onChange={e=>update({parameters_confirmed:e.target.checked})}/>已核对来源用例 {draft.source_case_id} 的场景参数（运行前必选）</label>}
        <label className="case-ebag"><input type="checkbox" checked={!!env.record_ebag} onChange={e=>patch('record_ebag',e.target.checked)}/><span>录制 ebag（交付算法团队核对用）<small>记录本次独立容器的完整 Topic；任务结束后在「运行与回放」自动核对三通道并支持一键导出 .tar.gz 交付包。同时保留 JSONL 留证。</small></span></label>
        <div className="case-module-bar">
          <div className="case-checks">{(['control','safety','safety_monitor'] as const).map(key=><label key={key}><input type="checkbox" checked={env[key]} onChange={e=>patch(key,e.target.checked)}/>{key}</label>)}</div>
          <div className="case-meta-tags"><span>新进程冷启动</span><span>当前已安装算法快照</span></div>
        </div>
        <details className="case-more"><summary>场景备注与模型说明</summary><label className="case-notes">场景假设 / 待确认项<textarea value={draft.notes} onChange={e=>update({notes:e.target.value})}/></label>
        <p>车型几何沿用当前模型配置并记录哈希；质量在 p/k 模式不代表载荷动力学已验证。直道/车道参照与自车初速同步，真实挂车尺寸和弯道以独立运行的初态/地图记录为准。</p>
        </details><p className="case-save-hint">运行会冻结当前场景和环境作为本次任务快照。可选「保存用例快照」用于以后载入或批跑；隔离模式会同步当前场景到磁盘场景库。执行完成仅代表场景跑通，不代表算法 PASS。</p>
        <div className="case-actions"><button disabled={busy||templateBlocked||!selection?.loaded} title={templateBlocked?TEMPLATE_BLOCKED_MESSAGE:"保存场景、环境与修订版本，隔离模式同步当前场景。"} onClick={()=>void action(false)}>保存用例快照</button><button className="case-primary" disabled={busy||templateBlocked||!selection?.loaded||activeIndependent||!!activeQueue||(!!draft.source_case_id&&!draft.parameters_confirmed)} title={templateBlocked?TEMPLATE_BLOCKED_MESSAGE:undefined} onClick={()=>void action(true)}>{busy?'正在提交…':'运行当前编辑稿'}</button></div>
      </>;
    })()}
    <details className="case-more"><summary>已保存用例、导入导出与批量运行队列{saved.length?`（${saved.length} 个已保存用例）`:''}</summary>
    {!!saved.length&&<section className="case-saved" aria-label="已保存完整用例"><strong>已保存完整用例 <small>{saved.length} 个 · 载入替换编辑稿 / 排队加入批量队列</small></strong><ul>{saved.map(p=><li key={p.id}>
      <span>{p.name}<small>#{p.id} · 修订 {p.revision} · {(p.environment.ego_speed_mps*3.6).toFixed(0)}km/h · {p.environment.mass_ton}t · {p.environment.with_trailer?'带挂':'无挂'} · {p.environment.lead_enabled?'领航':'无领航'} · {p.environment.control_mode} · {p.environment.duration_sec}s{p.source_case_id?` · ${p.source_case_id}`:''}</small></span>
      <span className="case-saved-actions"><button disabled={!selection?.loaded} onClick={()=>loadSaved(p)}>载入</button><button aria-pressed={queueSel.includes(p.id)} disabled={templateBlocked||!!activeQueue} title={templateBlocked?TEMPLATE_BLOCKED_MESSAGE:undefined} onClick={()=>setQueueSel(current=>current.includes(p.id)?current.filter(v=>v!==p.id):[...current,p.id])}>{queueSel.includes(p.id)?'已排队':'排队'}</button></span>
    </li>)}</ul></section>}
    <div className="case-actions"><button disabled={!selection?.loaded} onClick={()=>{try{const blob=new Blob([JSON.stringify(payload(),null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download=`scene-case-${id}.json`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}catch(error){setError(error instanceof Error?error.message:'导出失败');}}}>导出完整用例</button><label>导入完整用例<input aria-label="导入完整用例" type="file" accept="application/json,.json" disabled={!selection?.loaded} onChange={event=>{const file=event.target.files?.[0];if(!file)return;void(async()=>{try{if(file.size>1024*1024)throw new Error('完整用例超过 1 MiB');const data=await request('/api/case-validate',{method:'POST',headers:{'Content-Type':'application/json'},body:await file.text()});const p:Package=data.case;onLoad(p);setDrafts(current=>({...current,[p.id]:p}));setMessage('完整用例已载入，尚未覆盖磁盘场景库。');}catch(error){setError(error instanceof Error?error.message:'导入失败');}})();}}/></label></div>
    <QueuePanel saved={saved} checkSelection={ids=>{
      for(const c of saved.filter(c=>ids.includes(c.id))){
        const scene=selection?.library.scenarios.find(s=>s.id===c.id);
        const snapshot=parseVirtualSceneLibraryPbTxt(c.library_pbtxt).scenarios.find(s=>s.id===c.id);
        const local=drafts[c.id];
        if(!scene||!snapshot||virtualSceneToPbTxt(scene)!==virtualSceneToPbTxt(snapshot)||
           (local && JSON.stringify(local.environment)!==JSON.stringify(c.environment))){
          throw new Error('场景 #'+c.id+' 与完整用例不同，请核对编排和环境，点击「保存用例快照」后再入队。');
        }
      }
    }} blocked={activeIndependent||templateBlocked} blockedReason={templateBlocked?TEMPLATE_BLOCKED_MESSAGE:undefined} queues={queues} error={queueError} refresh={refreshQueues} selected={queueSel} onSelectedChange={setQueueSel}/>
    </details>
    {draft&&(activeIndependent||activeQueue||!!draft.source_case_id&&!draft.parameters_confirmed)&&<p role="status" className="case-blocked">{activeIndependent?'已有任务执行中或尚未完成清理，请先到运行记录处理。':activeQueue?'批量队列正在执行，请等待队列结束。':'请核对并确认来源用例参数后运行。'}</p>}
    {error&&<p role="alert" className="case-error">{error}</p>}{message&&<p role="status">{message}</p>}
    {runError&&<p role="alert" className="case-error">无法读取独立任务状态：{runError}</p>}
  </section>;
}
