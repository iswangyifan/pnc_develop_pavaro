import { useEffect, useState } from 'react';
import './case-queue.css';

export type QueueItem={index:number;scene_id:number;name:string;source_case_id:string;revision:number;duration_sec:number;run_id:string|null;status:string;error:string|null;run_status:string|null;elapsed_sec:number|null};
export type Queue={id:string;created_at:string;finished_at:string|null;status:string;stop_requested:boolean;error:string|null;total:number;counts:Record<string,number>;items:QueueItem[]};
type SavedCase={id:number;name:string;revision:number;source_case_id:string;environment:{duration_sec:number}};

const queueLabels:Record<string,string>={running:'执行中',completed:'执行完成',stopped:'已停止',interrupted:'服务中断',incomplete:'已阻断'};
const itemLabels:Record<string,string>={pending:'待运行',preparing:'初始化',running:'运行中',finalizing:'收尾中',completed:'执行完成',stopped:'已停止',failed:'执行失败',incomplete:'留证或清理不完整',interrupted:'服务中断',skipped:'已跳过'};
const itemLabel=(item:QueueItem)=>item.status==='running'&&item.run_status?itemLabels[item.run_status]??item.run_status:itemLabels[item.status]??item.status;
const doneCount=(queue:Queue)=>queue.items.filter(item=>!['pending','running'].includes(item.status)).length;
const request=async(path:string,options?:RequestInit)=>{const r=await fetch(path,options);const d=await r.json();if(!r.ok||d.ok===false)throw new Error(d.message||`请求失败 ${r.status}`);return d;};
const queueDate=new Intl.DateTimeFormat('zh-CN',{month:'2-digit',day:'2-digit',hour:'2-digit',minute:'2-digit',second:'2-digit',hourCycle:'h23'});
const formatDate=(value:string|null)=>value&&Number.isFinite(Date.parse(value))?queueDate.format(new Date(value)):'—';

export function useQueues(){
  const [queues,setQueues]=useState<Queue[]>([]);
  const [error,setError]=useState('');
  const [revision,setRevision]=useState(0);
  useEffect(()=>{
    const controller=new AbortController();
    let timer:ReturnType<typeof setTimeout>;
    async function poll(){
      try{
        const data=await request('/api/case-queues',{signal:controller.signal,cache:'no-store'});
        if(!controller.signal.aborted){setQueues(data);setError('');}
      }catch(error){
        if(!controller.signal.aborted)setError(error instanceof Error?error.message:'读取失败');
      }finally{
        if(!controller.signal.aborted)timer=setTimeout(poll,1000);
      }
    }
    void poll();
    return()=>{controller.abort();clearTimeout(timer);};
  },[revision]);
  return {queues,error,active:queues.find(queue=>queue.status==='running'),refresh:()=>setRevision(value=>value+1)};
}

function QueueItems({queue,onSelectRun}:{queue:Queue;onSelectRun?:(id:string)=>void}){
  return <div className="queue-table"><table className="queue-items"><thead><tr><th>#</th><th>用例</th><th>状态</th><th>仿真时间</th><th>留证</th></tr></thead>
    <tbody>{queue.items.map(item=><tr key={item.index} aria-current={item.status==='running'?'step':undefined}>
      <td>{item.index+1}</td>
      <td>{item.name}<small>#{item.scene_id} · 修订 {item.revision}{item.source_case_id?` · ${item.source_case_id}`:''}</small></td>
      <td><span className="queue-status" data-status={item.status==='running'&&item.run_status?item.run_status:item.status}>{itemLabel(item)}</span>{item.error&&<small className="queue-item-error">{item.error}</small>}</td>
      <td>{item.elapsed_sec!=null?item.elapsed_sec.toFixed(1):'—'} / {item.duration_sec} s</td>
      <td>{item.run_id?<>{onSelectRun&&<button className="queue-link" onClick={()=>onSelectRun(item.run_id!)}>查看记录</button>}<a href={`/?run=${item.run_id}`} target="_blank" rel="noreferrer">监控/回放</a></>:'—'}</td>
    </tr>)}</tbody></table></div>;
}

export function QueuePanel({saved,checkSelection,blocked,blockedReason,queues,error,refresh,selected,onSelectedChange}:{saved:SavedCase[];checkSelection:(ids:number[])=>void;blocked:boolean;blockedReason?:string;queues:Queue[];error:string;refresh:()=>void;selected:number[];onSelectedChange:(ids:number[])=>void}){
  const [busy,setBusy]=useState(false);
  const [message,setMessage]=useState('');
  const [actionError,setActionError]=useState('');
  const active=queues.find(queue=>queue.status==='running');
  const shown=active??queues[0];
  const toggle=(id:number)=>onSelectedChange(selected.includes(id)?selected.filter(value=>value!==id):[...selected,id]);
  async function create(){
    if(blocked)return;
    setBusy(true);setActionError('');
    try{
      checkSelection(selected);
      await request('/api/case-queues',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({package_ids:selected})});
      setMessage('批量队列已创建：逐例独立冷启动并留证，进度见下方与运行记录。');
      onSelectedChange([]);
      refresh();
    }catch(error){setActionError(error instanceof Error?error.message:'创建失败');}
    finally{setBusy(false);}
  }
  async function stop(){
    if(!active)return;
    setBusy(true);setActionError('');
    try{await request(`/api/case-queues/${active.id}/stop`,{method:'POST'});}
    catch(error){setActionError(error instanceof Error?error.message:'停止失败');}
    finally{setBusy(false);}
  }
  return <section className="queue-panel" aria-label="完整用例批量队列">
    <header><strong>批量回归队列 · 每例独立环境与留证</strong>{shown&&<span className="queue-status" data-status={shown.status}>{queueLabels[shown.status]??shown.status}</span>}</header>
    <p>按勾选顺序逐例冷启动执行，使用各用例保存时的环境与目标快照；区别于“快速批跑”。单例失败继续后续例；执行完成不是算法 PASS。</p>
    {saved.length?<ul className="queue-picks">{saved.map(p=><li key={p.id}>
      <label><input type="checkbox" checked={selected.includes(p.id)} disabled={busy||blocked||!!active} onChange={()=>toggle(p.id)}/><span>{p.name} <small>#{p.id} · 修订 {p.revision} · {p.environment.duration_sec}s{p.source_case_id?` · ${p.source_case_id}`:''}</small></span></label>
    </li>)}</ul>:<p>还没有已保存的完整用例；先在上方保存后再建队列。</p>}
    <div className="queue-actions">
      <button className="queue-primary" disabled={busy||blocked||!!active||!selected.length} title={blocked?blockedReason:undefined} onClick={()=>void create()}>{busy?'提交中…':`创建批量队列（${selected.length} 例）`}</button>
      {active&&<button disabled={busy||active.stop_requested} onClick={()=>void stop()}>{active.stop_requested?'已请求停止':'停止队列'}</button>}
      {!!selected.length&&!active&&<button disabled={busy} onClick={()=>onSelectedChange([])}>清空选择</button>}
    </div>
    {blocked&&!active&&<p className="queue-note">{blockedReason??'当前有独立任务或待清理进程，处理完成后才能创建队列。'}</p>}
    {(actionError||error)&&<p role="alert" className="queue-error">{actionError||error}</p>}
    {message&&<p role="status">{message}</p>}
    {shown&&<div className="queue-progress">
      <p>{formatDate(shown.created_at)} 创建 · 已出结果 {doneCount(shown)}/{shown.total} 例{shown.error?` · ${shown.error}`:''}</p>
      <QueueItems queue={shown}/>
    </div>}
  </section>;
}

export function QueueHistory({queues,error,onSelectRun}:{queues:Queue[];error:string;onSelectRun:(id:string)=>void}){
  const [open,setOpen]=useState<string|null>(null);
  if(!queues.length&&!error)return null;
  return <section className="queue-history" aria-label="批量队列历史">
    <h2>批量队列 <small>{queues.length} 个 · 每例独立环境与留证</small></h2>
    {error&&<p role="alert" className="queue-error">无法更新队列状态：{error}</p>}
    <ul>{queues.map(queue=><li key={queue.id}>
      <button className="queue-history-row" aria-expanded={open===queue.id} onClick={()=>setOpen(current=>current===queue.id?null:queue.id)}>
        <span className="queue-status" data-status={queue.status}>{queueLabels[queue.status]??queue.status}</span>
        <time dateTime={queue.created_at}>{formatDate(queue.created_at)}</time>
        <span>{doneCount(queue)}/{queue.total} 例</span>
        <span className="queue-history-names">{queue.items.slice(0,3).map(item=>item.name).join('、')}{queue.total>3?'…':''}</span>
      </button>
      {open===queue.id&&<div className="queue-history-detail">
        {queue.error&&<p role="alert" className="queue-error">{queue.error}</p>}
        <QueueItems queue={queue} onSelectRun={onSelectRun}/>
      </div>}
    </li>)}</ul>
  </section>;
}
