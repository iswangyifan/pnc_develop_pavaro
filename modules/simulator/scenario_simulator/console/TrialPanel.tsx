import {useEffect,useRef,useState} from 'react';
import type {SceneSetup} from './SceneSetup';
import './trial.css';

import {Observation,type SceneCheck} from './Observation';
import {roadSummaryText} from './RoadInspector';
import {TEMPLATE_BLOCKED_MESSAGE} from './run-blockers.mjs';
type Trial={scene_check?:SceneCheck;id:string;status:string;elapsed_sec:number;paused?:boolean;stop_requested:boolean;error?:string;cleanup_error?:string;data_error?:string;trial:boolean;files:string[]};
const statusNames:Record<string,string>={preparing:'正在启动独立 PNC',running:'运行中',finalizing:'正在收尾',completed:'试运行结束',stopped:'已停止',failed:'启动或执行失败',incomplete:'记录不完整',interrupted:'已中断'};
async function api(path:string,options?:RequestInit){
  const response=await fetch(path,{cache:'no-store',...options});
  const data=await response.json();
  if(!response.ok||data.ok===false)throw Error(data.message||'请求失败');
  return data;
}
const message=(e:unknown)=>e instanceof Error?e.message:'请求失败';

export function TrialPanel({setup,onOpen,blocked=false}:{setup:SceneSetup;onOpen:()=>void;blocked?:boolean}){
  const dialog=useRef<HTMLDialogElement>(null);
  const [run,setRun]=useState<Trial|null>(null);
  const [busy,setBusy]=useState(false);
  const [error,setError]=useState('');
  const [offline,setOffline]=useState(false);
  const [waitSec,setWaitSec]=useState(0);
  const [snapshot,setSnapshot]=useState<ReturnType<SceneSetup['buildCase']>>();
  const active=!!run&&['preparing','running','finalizing'].includes(run.status);
  const starting=busy||run?.status==='preparing';
  const id=run?.id;
  useEffect(()=>{
    if(!starting){setWaitSec(0);return;}
    const startedAt=Date.now();
    setWaitSec(0);
    const timer=setInterval(()=>setWaitSec((Date.now()-startedAt)/1000),200);
    return()=>clearInterval(timer);
  },[starting]);
  useEffect(()=>{
    if(!active||!id)return;
    const controller=new AbortController();
    let timer:ReturnType<typeof setTimeout>;
    async function poll(){
      try{
        const state=await api('/api/case-runs/'+id,{signal:controller.signal});
        if(!controller.signal.aborted){setRun(state);setOffline(false);}
      }catch{if(!controller.signal.aborted)setOffline(true);}
      if(!controller.signal.aborted)timer=setTimeout(poll,450);
    }
    void poll();
    return()=>{controller.abort();clearTimeout(timer);};
  },[active,id]);

  async function start(target=snapshot){
    if(busy||active||!target||blocked)return;
    setError('');setBusy(true);setOffline(false);setRun(null);
    try{
      const data=await api('/api/case-trials',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(target)});
      if(!data.run?.trial)throw Error('未获得独立试运行编号，请检查运行记录');
      setRun(data.run);
    }catch(e){setError(message(e));}finally{setBusy(false);}
  }
  async function control(action:string){
    if(busy||!id)return;
    setError('');setBusy(true);
    try{await api('/api/case-runs/'+id+'/'+action,{method:'POST'});}
    catch(e){setError(message(e));}finally{setBusy(false);}
  }
  const e=snapshot?.environment;
  const hasView=run&&(run.status==='running'||run.files.includes('truth.jsonl'));
  return <>
    <button className="trial-open" type="button" disabled={blocked||busy} title={blocked?TEMPLATE_BLOCKED_MESSAGE:undefined} onClick={()=>{
      if(blocked||busy)return;
      onOpen();
      let current:ReturnType<SceneSetup['buildCase']>;
      try{current=setup.buildCase();}
      catch(err){setError(message(err));dialog.current?.showModal();return;}
      const nextSnapshot={...current,environment:{...current.environment,record_ebag:false}};
      setSnapshot(nextSnapshot);
      setRun(null);setError('');setOffline(false);
      dialog.current?.showModal();
      void start(nextSnapshot);
    }}>▷ PNC 闭环试运行</button>
    <dialog className="trial-dialog" ref={dialog} aria-label="PNC 闭环试运行" onCancel={ev=>{if(active||busy)ev.preventDefault();}} onClose={()=>{setSnapshot(undefined);setRun(null);setError('');setOffline(false);setWaitSec(0);}}>
      {!snapshot&&error&&<div className="trial-body">
        <header><strong>触发条件需要调整</strong><button onClick={()=>dialog.current?.close()}>返回编排</button></header>
        <p role="alert">{error}</p>
      </div>}
      {snapshot&&e&&<div className="trial-body">
        <header><div><strong>PNC 闭环试运行</strong><span title={snapshot.name}>#{snapshot.id} · {snapshot.name}</span></div>
          <div>
            {(run||busy)&&<b role="status">{offline?'状态断开 · 重连中':run?.stop_requested&&active?'正在停止':run?.paused&&run?.status==='running'?'已暂停':run?statusNames[run.status]:'正在提交试运行'}{run?` · ${run.elapsed_sec.toFixed(1)} / ${e.duration_sec} s`:''}</b>}
            {run?.status==='running'&&!run.stop_requested&&<button disabled={busy||offline} onClick={()=>control(run.paused?'resume':'pause')}>{run.paused?'继续仿真':'暂停仿真'}</button>}
            {active&&<button disabled={busy||run.stop_requested||run?.status==='finalizing'} onClick={()=>control('stop')}>停止试运行</button>}
            {!active&&!busy&&<button onClick={()=>dialog.current?.close()}>返回编排</button>}
            {!active&&!busy&&<button className="trial-start" disabled={blocked||!!run?.cleanup_error} title={blocked?TEMPLATE_BLOCKED_MESSAGE:undefined} onClick={()=>void start()}>{run||error?'重新试运行':'开始试运行'}</button>}
          </div>
        </header>
        <div className="trial-facts">
          <span>{roadSummaryText(e)}</span>
          <span>自车初速 {(e.ego_speed_mps*3.6).toFixed(1)} km/h · {e.with_trailer?'带挂':'无挂'}</span>
          <span>{e.lead_enabled?'领航车 '+e.lead_gap_m+' m · '+(e.lead_speed_mps*3.6).toFixed(1)+' km/h':'无领航车'}</span>
          <span>{e.duration_sec} s · {({p:'理想轨迹跟随',k:'运动学',t:'轮扭矩动力学'} as Record<string,string>)[e.control_mode]}</span>
          <span>保留回看 · 不录 ebag</span>
        </div>
        {blocked&&<p role="alert" className="case-blocked">{TEMPLATE_BLOCKED_MESSAGE}</p>}
        {!run&&!busy&&!!setup.warnings.length&&<div className="scene-notes" role="status">搭建提醒 · {setup.warnings.join('，')}</div>}
        {(error||run?.error||run?.cleanup_error||run?.data_error)&&<p role="alert">{error||run?.cleanup_error||run?.error||run?.data_error}</p>}
        {run?.scene_check&&!active&&<Observation check={run.scene_check} environment={e}/>}
        {hasView?<iframe title="独立 PNC 运行画面" key={id} src={'/?run='+id+'&trial=1&gap='+(e.lead_enabled?e.lead_gap_m:0)}/>:
          <div className="trial-empty">
            {starting&&<div className="trial-spinner" aria-hidden="true"/>}
            <strong>{starting?'正在启动独立 PNC 闭环实例…':run?statusNames[run.status]:'试运行未启动'}</strong>
            <p>{starting
              ? `正在加载独立仿真容器与真实算法模块并校验初态（已等待 ${waitSec.toFixed(1)} s，通常 4–6 s）。就绪后将自动切入实时俯视画面。`
              : '返回编排可修改场景，或点击右上角「重新试运行」再次启动；正式留证请用「配置并运行」。'}</p>
          </div>}
        <footer>{active?'拖动回看不会暂停仿真。单次暂停满 60 秒自动停止。':'执行状态仅反映任务进度，算法表现由测试人员判断。'} {id&&<span>试运行 ID · {id}</span>}</footer>
      </div>}
    </dialog>
  </>;
}
