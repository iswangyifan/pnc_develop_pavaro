import React, { useCallback, useEffect, useRef, useState } from 'react';
import { createRoot } from 'react-dom/client';
import { VirtualSceneWindow } from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import { createVirtualScene, nextVirtualSceneId, virtualSceneLibraryToPbTxt, virtualSceneToPbTxt, parseVirtualSceneLibraryPbTxt, type VirtualSceneConfig, type VirtualSceneLibraryConfig } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import type {SceneSetup} from './SceneSetup';
import { CaseExecution, RunCenter, type Environment, type EnvironmentUpdate } from './CaseExecution';
import { useQueues } from './CaseQueue';
import { HelpTour } from './HelpTour';
import '../../../safety_guardian/tools/visualizer/web/src/styles.css';
import './style.css';
import { WorkbenchScene } from './WorkbenchScene';
import { EgoInspector } from './EgoInspector';
import { RoadInspector } from './RoadInspector';
import { SceneExplorer } from './SceneExplorer';
import './workbench.css';
import './event-inspector.css';
import { WorkbenchTrialProvider, useWorkbenchTrial } from './WorkbenchTrialContext';
import { EventInspector } from './EventInspector';
import { buildSceneFromTemplate, defaultTemplateParams, validateTemplateParams, type FmeaTemplateId, type TemplateParams } from './fmeaTemplates';
import type { TemplateSessionView, TemplateWorkflowProps } from './TemplatePanel';

function Editor() {
  const { refreshSceneOverlay, selectObjectRef } = useWorkbenchTrial();
  const [selection, setSelection] = useState<{library: VirtualSceneLibraryConfig; scene?: VirtualSceneConfig; loaded: boolean}>();
  const [editing,setEditing]=useState(false);
  const [reservedSceneIds,setReservedSceneIds]=useState<number[]>();
  const [derivedScene,setDerivedScene]=useState<{from:number;to:number;token:number}>();
  const [selectedId, setSelectedId] = useState<number | null>(null);
  const [inspectMode, setInspectMode] = useState<'object'|'ego'|'road'>('object');
  const [leftHidden, setLeftHidden] = useState(false);
  const [rightHidden, setRightHidden] = useState(false);
  const [showCase, setShowCase] = useState(false);
  const [drawerWidth, setDrawerWidth] = useState<number>(() => {
    try {
      const saved = Number(localStorage.getItem('pnc-case-drawer-width'));
      return Number.isFinite(saved) && saved >= 380 && saved <= 920 ? saved : 520;
    } catch { return 520; }
  });
  const [resizingDrawer, setResizingDrawer] = useState(false);
  const [helpOpen, setHelpOpen] = useState(false);
  const [setup, setSetup] = useState<SceneSetup|null>(null);
  const [environmentUpdate,setEnvironmentUpdate]=useState<EnvironmentUpdate>();
  const [templateSession,setTemplateSession]=useState<TemplateSessionView>();
  const [templateError,setTemplateError]=useState('');
  const templateBlocked = Boolean(templateSession && templateError);
  const environment=setup?.environment;
  const [imported, setImported] = useState<{token:number;text:string}>();
  const previousScene = useRef<VirtualSceneConfig | undefined>();
  const selectionRef = useRef<VirtualSceneLibraryConfig | undefined>();
  const generatedTemplateScene=useRef('');
  const operationToken=useRef(0);
  const [baseline,setBaseline]=useState<{text:string;source:string}|null>(null);
  const canon=(lib:VirtualSceneLibraryConfig)=>virtualSceneLibraryToPbTxt({...lib,active_scenario_id:0});
  const {active:activeQueue}=useQueues();
  function publishScene(scene:VirtualSceneConfig,environmentPatch?:Partial<Environment>,sourceEnvironment?:Environment){
    const current=selectionRef.current;
    if(!current)throw new Error('场景库尚未载入');
    const exists=current.scenarios.some(item=>item.id===scene.id);
    const next:VirtualSceneLibraryConfig={
      ...current,
      categories:[...new Set([...(current.categories??[]),scene.category])],
      scenarios:exists?current.scenarios.map(item=>item.id===scene.id?scene:item):[...current.scenarios,scene],
      active_scenario_id:scene.id,
    };
    selectionRef.current=next;
    setImported({token:++operationToken.current,text:virtualSceneLibraryToPbTxt(next)});
    if(environmentPatch)setEnvironmentUpdate({token:++operationToken.current,id:scene.id,patch:environmentPatch,sourceEnvironment});
  }
  function prepareNewDraft(){
    setTemplateSession(undefined);generatedTemplateScene.current='';setTemplateError('');setShowCase(false);setLeftHidden(false);
  }
  function createBlank(){
    if(!selection?.loaded||!setup||!reservedSceneIds)return;
    try{
      const current=selectionRef.current??selection.library;
      const existing=[...current.scenarios,...reservedSceneIds.map(id=>({id}))];
      const id=nextVirtualSceneId(existing);
      const scene=createVirtualScene(existing,{id,name:`case_${id}`,category:selection.scene?.category??'uncategorized'});
      prepareNewDraft();
      publishScene(scene,{...setup.environment,lead_enabled:false,lead_actions:[]});
    }catch(error){setTemplateError(error instanceof Error?error.message:'空白场景创建失败');}
  }
  function duplicateCurrent(){
    if(!selection?.scene||!selection.loaded||!setup||!reservedSceneIds)return;
    try{
      const id=nextVirtualSceneId([...selection.library.scenarios,...reservedSceneIds.map(id=>({id}))]);
      const scene=structuredClone(selection.scene);
      scene.id=id;scene.name=`${selection.scene.name}_copy_${id}`;
      prepareNewDraft();
      publishScene(scene,{...setup.environment});
    }catch(error){setTemplateError(error instanceof Error?error.message:'场景复制失败');}
  }
  function applyTemplate(templateId:FmeaTemplateId,params:TemplateParams,replaceSceneId?:number){
    if(!selection?.loaded||!setup||!reservedSceneIds)return;
    const errors=validateTemplateParams(templateId,params);
    if(errors.length){setTemplateError(errors.join('；'));return;}
    try{
      const current=selectionRef.current??selection.library;
      const result=buildSceneFromTemplate(templateId,params,replaceSceneId==null?{
        existingScenes:current.scenarios,reservedSceneIds,
      }:{replaceSceneId});
      if(replaceSceneId==null)prepareNewDraft();
      generatedTemplateScene.current=virtualSceneToPbTxt(result.scene);
      setTemplateSession({templateId,sceneId:result.scene.id,params,summary:result.summary});
      setTemplateError('');setShowCase(false);setLeftHidden(false);
      publishScene(result.scene,result.environmentPatch,replaceSceneId==null?setup.environment:undefined);
    }catch(error){setTemplateError(error instanceof Error?error.message:'模板场景生成失败');}
  }
  // 保持编辑器挂载。只有快速参数实际改变时才生成新草稿，避免覆盖手工编辑。
  const ready=!!selection?.loaded&&!!setup&&!!reservedSceneIds;
  useEffect(()=>{
    if(window.parent===window||!ready)return;
    function receive(event:MessageEvent){
      if(event.origin!==location.origin||event.source!==window.parent||event.data?.type!=='quick-open')return;
      const draft=event.data.draft;
      if(!draft?.params||typeof draft.id!=='string')return;
      applyTemplate(draft.id,draft.params);
      setRightHidden(false);
      setEditing(true);
    }
    window.addEventListener('message',receive);
    window.parent.postMessage({type:'professional-ready'},location.origin);
    return ()=>window.removeEventListener('message',receive);
  },[ready,selection,setup,reservedSceneIds]);
  useEffect(()=>{
    if(window.parent===window||!ready)return;
    const linked=templateSession&&selection?.scene?.id===templateSession.sceneId&&!templateBlocked;
    const draft=linked?{id:templateSession.templateId,params:templateSession.params}:null;
    window.parent.postMessage({type:'professional-template',draft},location.origin);
  },[ready,templateSession,selection?.scene?.id,templateBlocked]);
  const templateWorkflow:TemplateWorkflowProps={
    enabled:!!selection?.loaded&&!!setup&&!!reservedSceneIds,
    hasScene:!!selection?.scene,
    session:templateSession,
    error:templateError,
    onBlank:createBlank,
    onDuplicate:duplicateCurrent,
    onSelect:templateId=>applyTemplate(templateId,defaultTemplateParams(templateId)),
    onParams:patch=>{if(templateSession){const params={...templateSession.params,...patch};setTemplateSession({...templateSession,params});applyTemplate(templateSession.templateId,params,templateSession.sceneId);}},
    onReset:()=>{if(templateSession)applyTemplate(templateSession.templateId,defaultTemplateParams(templateSession.templateId),templateSession.sceneId);},
    onEdit:()=>{setShowCase(false);setEditing(true);setRightHidden(false);},
  };
  useEffect(()=>{
    if(!templateSession||!selection?.scene)return;
    if(selection.scene.id!==templateSession.sceneId){setTemplateSession(undefined);setTemplateError('');generatedTemplateScene.current='';return;}
    if(generatedTemplateScene.current&&virtualSceneToPbTxt(selection.scene)!==generatedTemplateScene.current){
      setTemplateSession(undefined);setTemplateError('');generatedTemplateScene.current='';
    }
  },[selection?.scene]);
  const select = useCallback((library: VirtualSceneLibraryConfig, scene: VirtualSceneConfig | undefined, loaded: boolean) => {
    setSelection({library, scene, loaded});
    selectionRef.current=library;
    if(loaded)setBaseline(current=>current??{text:canon(library),source:'磁盘场景库'});
    const previous=previousScene.current;
    if(previous?.id!==scene?.id){
      setEditing(false);
      setInspectMode(!scene?.objects.length?'ego':'object');
      if(scene?.id)refreshSceneOverlay(scene.id);
    }
    const added=previous?.id===scene?.id ? scene?.objects.find(o=>!previous?.objects.some(old=>old.id===o.id)) : undefined;
    if(added){setEditing(true);setRightHidden(false);setInspectMode('object');}
    setSelectedId(current => added?.id ?? (scene?.objects.some(o => o.id === current) ? current : scene?.objects[0]?.id ?? null));
    previousScene.current=scene;
  }, [refreshSceneOverlay]);
  const dirty=!!selection?.loaded&&!!baseline&&canon(selection.library)!==baseline.text;
  function beginDrawerResize(event: React.PointerEvent<HTMLDivElement>) {
    if (event.button !== 0) return;
    event.preventDefault();
    const startX = event.clientX;
    const startW = drawerWidth;
    setResizingDrawer(true);
    const onMove = (e: PointerEvent) => {
      const maxW = Math.min(920, Math.max(420, Math.round(window.innerWidth * 0.72)));
      const next = Math.max(380, Math.min(maxW, Math.round(startW + (startX - e.clientX))));
      setDrawerWidth(next);
    };
    const onUp = () => {
      setResizingDrawer(false);
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerup', onUp);
      window.removeEventListener('pointercancel', onUp);
    };
    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', onUp);
    window.addEventListener('pointercancel', onUp);
  }
  useEffect(() => {
    try { localStorage.setItem('pnc-case-drawer-width', String(drawerWidth)); } catch {}
  }, [drawerWidth]);
  const selectTargetObject = useCallback((id: number) => {
    setInspectMode('object');
    setSelectedId(id);
    setEditing(true);
    setRightHidden(false);
  }, []);
  useEffect(() => {
    selectObjectRef.current = selectTargetObject;
    return () => {
      if (selectObjectRef.current === selectTargetObject) selectObjectRef.current = null;
    };
  }, [selectObjectRef, selectTargetObject]);
  return <div className={`scenario-workbench has-scene-explorer ${leftHidden ? 'left-hidden' : ''} ${rightHidden ? 'right-hidden' : ''} ${showCase ? 'case-open' : ''} ${resizingDrawer ? 'is-resizing-drawer' : ''}`} style={{ '--case-drawer-width': `${drawerWidth}px` } as React.CSSProperties}>
    <div className="synthetic-runbar">
      <div className="runbar-context"><div className="runbar-title-slot" id="scene-meta-slot">{!selection?.scene&&<><strong>场景搭建</strong><span role="status">{selection?.loaded?`${baseline?.source??'磁盘场景库'}${dirty?' · ● 未保存修改':''}`:'场景库尚未载入，连接恢复后请点「重载 pb.txt」。'}</span></>}</div></div>
      <div className="synthetic-run-actions">
        {!showCase&&<span className="view-toggles"><button className="secondary" aria-pressed={!leftHidden} onClick={() => setLeftHidden(v => !v)}>场景库</button>
        <button className="secondary" aria-pressed={!rightHidden} onClick={() => setRightHidden(v => !v)}>属性</button></span>}
        {activeQueue&&<button className="secondary run-chip chip-queue" title="查看批量队列进度与留证" onClick={()=>window.parent.postMessage({type:'synthetic-workspace',panel:'case-runs'},window.location.origin)}>队列 {activeQueue.items.filter(i=>!['pending','running'].includes(i.status)).length}/{activeQueue.total}</button>}
        <button className="workflow-primary" aria-pressed={showCase} aria-expanded={showCase} aria-controls="case-drawer" onClick={() => setShowCase(v=>!v)}>{showCase?'返回编排':'配置并运行 →'}</button>
        <button className="secondary" aria-expanded={helpOpen} onClick={() => setHelpOpen(v=>!v)} title="如何读这个页面">? 帮助</button>
      </div>
    </div>
    <nav className="workflow-nav" aria-label="场景任务流程">
      <button aria-current={!showCase&&!editing?'step':undefined} onClick={()=>{setShowCase(false);setEditing(false);setLeftHidden(false);requestAnimationFrame(()=>document.querySelector<HTMLInputElement>(".scene-finder input")?.focus());}}><b>1</b> 选择场景</button><span aria-hidden="true">→</span>
      <button aria-current={editing&&!showCase?"step":undefined} onClick={()=>{setShowCase(false);setEditing(true);setRightHidden(false);requestAnimationFrame(()=>document.querySelector(".clip-timeline")?.scrollIntoView({block:"nearest"}));}}><b>2</b> 编排动作</button><span aria-hidden="true">→</span>
      <button aria-current={showCase?'step':undefined} onClick={()=>setShowCase(true)}><b>3</b> 配置并运行</button><span aria-hidden="true">→</span>
      <button onClick={()=>window.parent===window?location.assign('/?panel=case-runs'):window.parent.postMessage({type:'synthetic-workspace',panel:'case-runs'},location.origin)}><b>4</b> 查看结果</button>
      <span className="workflow-hint">{showCase?'运行使用当前编辑稿快照，不会自动覆盖已保存场景。':'点击车辆编辑属性，点击时间轴片段编辑事件。'}</span>
    </nav>
    <div id="case-drawer" className="case-drawer">
      <div className="case-drawer-resizer" role="separator" aria-orientation="vertical" aria-label="拖动调整配置并运行面板宽度" title="左右拖动调整宽度 · 双击恢复默认 (520px)" onPointerDown={beginDrawerResize} onDoubleClick={()=>setDrawerWidth(520)}/>
      <div className="case-drawer-scroll">
        <CaseExecution templateBlocked={templateBlocked} onSavedIds={setReservedSceneIds} derivedScene={derivedScene} environmentUpdate={environmentUpdate} selection={selection} onEnvironment={setSetup} onClose={()=>setShowCase(false)} onJumpToScene={target=>{setShowCase(false);setEditing(true);setRightHidden(false);if(target==='lead'){setInspectMode('object');requestAnimationFrame(()=>document.querySelector<HTMLButtonElement>('.setup-tools .lead-toggle')?.click());}else{setInspectMode(target);}}} onLoad={p=>{const library=parseVirtualSceneLibraryPbTxt(p.library_pbtxt);if(!library.scenarios.some(scene=>scene.id===p.id))throw new Error('完整用例 ID 与场景库不匹配');setBaseline({text:canon(library),source:`已保存用例 #${p.id}`});setImported({token:Date.now(),text:virtualSceneLibraryToPbTxt({...library,active_scenario_id:p.id})});}}/>
      </div>
    </div>
    <HelpTour open={helpOpen} onClose={()=>setHelpOpen(false)}/>
    <VirtualSceneWindow reservedSceneIds={reservedSceneIds} onSceneDerived={(from,to)=>setDerivedScene({from,to,token:Date.now()})} workspace lockSceneControls={false} sceneStatusText={selection?.loaded?`${baseline?.source??'磁盘场景库'}${dirty?' · ● 未保存修改':''}`:'场景库尚未载入，连接恢复后请点「重载 pb.txt」。'} onLibraryReloaded={library=>{setBaseline({text:canon(library),source:"磁盘场景库"});setEditing(false);}} onLibrarySaved={()=>{if(selectionRef.current)setBaseline({text:canon(selectionRef.current),source:'磁盘场景库（已保存）'});}} activeObjectId={selectedId} inspectorOverride={setup?(inspectMode==='ego'?<EgoInspector setup={setup}/>:inspectMode==='road'?<RoadInspector setup={setup}/>:undefined):undefined} renderObjectInspector={inspProps => <EventInspector {...inspProps} setup={setup} templateBlocked={templateBlocked} onSelectObject={selectTargetObject} />} previewSpeed={environment?.ego_speed_mps} minimumPreviewSec={templateSession&&selection?.scene?.id===templateSession.sceneId?environment?.duration_sec:environment?.lead_enabled&&environment.lead_actions?.length?environment.duration_sec:0} externalLibrary={imported} onSelectionChange={select} renderSidebar={sidebarProps =>
      <SceneExplorer {...sidebarProps} reservedSceneIds={reservedSceneIds} onSceneCreated={(sceneId, mode) => {
        prepareNewDraft();
        if (setup) {
          setEnvironmentUpdate({
            token: ++operationToken.current,
            id: sceneId,
            patch: mode === 'blank' ? { ...setup.environment, lead_enabled: false, lead_actions: [] } : { ...setup.environment },
          });
        }
      }} />
    } renderPreview={props =>
      <WorkbenchScene {...props} setup={setup} configuring={showCase} templateWorkflow={templateWorkflow} templateBlocked={templateBlocked} selectedId={selectedId} egoSelected={inspectMode==='ego'} roadSelected={inspectMode==='road'} onSelectEgo={()=>{setInspectMode('ego');setEditing(true);setRightHidden(false);}} onSelectRoad={()=>{setInspectMode('road');setEditing(true);setRightHidden(false);}} onSelect={id => {setInspectMode('object');setSelectedId(id);setEditing(true);setRightHidden(false);}} />
    } />
  </div>;
}
createRoot(document.getElementById('root')!).render(new URLSearchParams(location.search).get('panel')==='case-runs'?<RunCenter/>:<WorkbenchTrialProvider><Editor /></WorkbenchTrialProvider>);
