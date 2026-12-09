import React, { useCallback, useEffect, useState } from 'react';
import { createRoot } from 'react-dom/client';
import { VirtualSceneWindow } from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import { virtualSceneLibraryToPbTxt, type VirtualSceneConfig, type VirtualSceneLibraryConfig } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import '../../../safety_guardian/tools/visualizer/web/src/styles.css';
import './style.css';
import { EgoPreview } from './EgoPreview';

type BatchCase = { id: number; name: string; status: string; duration_sec: number; elapsed_sec: number };
type Batch = { active: boolean; status: string; paused: boolean; total: number; completed: number; current_index: number; error: string; cases: BatchCase[] };
const labels: Record<string, string> = {idle: '未开始', pending: '待运行', preparing: '复位准备中', running: '运行中', completed: '已完成', stopped: '已停止', skipped: '未运行', failed: '执行失败'};

function Editor() {
  const [selection, setSelection] = useState<{library: VirtualSceneLibraryConfig; scene?: VirtualSceneConfig; loaded: boolean}>();
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState('预览速度、路面仅作参照；运行将使用真实闭环的自车状态和路网。');
  const [batch, setBatch] = useState<Batch | null>(null);
  const [batchError, setBatchError] = useState('');
  useEffect(() => {
    const controller = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    async function poll() {
      try {
        const response = await fetch('/api/virtual-scene/batch', {cache: 'no-store', signal: controller.signal});
        if (!response.ok) throw new Error('暂时无法获取批跑状态，请检查仿真连接');
        const data: Batch = await response.json();
        if (!controller.signal.aborted) { setBatch(data); setBatchError(''); }
      } catch (error) {
        if (!controller.signal.aborted) setBatchError(error instanceof Error ? error.message : '批跑状态读取失败');
      } finally {
        if (!controller.signal.aborted) timer = setTimeout(poll, 750);
      }
    }
    void poll();
    return () => { controller.abort(); clearTimeout(timer); };
  }, []);
  const select = useCallback((library: VirtualSceneLibraryConfig, scene: VirtualSceneConfig | undefined, loaded: boolean) => setSelection({library, scene, loaded}), []);
  async function run() {
    if (!selection?.scene || !selection.loaded || busy || batch?.active) return;
    setBusy(true);
    setMessage('正在将当前场景提交给合成闭环…');
    try {
      const response = await fetch(`/api/virtual-scene/run/${selection.scene.id}`, {
        method: 'POST', headers: {'Content-Type': 'text/plain; charset=utf-8'},
        body: virtualSceneLibraryToPbTxt(selection.library),
      });
      const data = await response.json();
      if (!response.ok || !data.ok) throw new Error(data.message || `运行失败 (${response.status})`);
      setMessage('场景已运行。当前编辑已用于本次运行；需保存 pb.txt 才能持久保留。');
      window.parent.postMessage({type: 'synthetic-scene-running'}, window.location.origin);
    } catch (error) {
      setMessage(error instanceof Error ? error.message : '运行失败，请检查仿真连接后重试。');
    } finally { setBusy(false); }
  }
  async function batchAction(stop = false) {
    if (busy || (!stop && (!selection?.loaded || !batch || batch.active || batchError))) return;
    setBusy(true);
    try {
      const response = await fetch(stop ? '/api/virtual-scene/batch/stop' : '/api/virtual-scene/batch', {
        method: 'POST', headers: {'Content-Type': 'text/plain; charset=utf-8'},
        body: stop ? undefined : virtualSceneLibraryToPbTxt(selection!.library),
      });
      const data = await response.json();
      if (!response.ok || !data.ok) throw new Error(data.message || '批量操作失败');
      setBatch(data);
      setMessage(stop ? '批跑已停止；当前世界已暂停。' : '已按当前整库快照开始批跑，后续编辑不影响本批任务。');
    } catch (error) { setMessage(error instanceof Error ? error.message : '批量操作失败'); }
    finally { setBusy(false); }
  }
  return <>
    <div className="synthetic-runbar">
      <div><strong>场景编辑与运行</strong><span className="runbar-meta">库 {selection?.library.scenarios.length??0} 例 · 合成闭环</span><span role="status">{selection?.loaded ? message : '正在读取合成闭环场景库；若加载失败，请连接仿真后刷新重试。'}</span></div>
      <div className="synthetic-run-actions">
        <button className="secondary" disabled={!selection?.loaded || !selection.scene || busy || batch?.active} onClick={() => void run()}>{`运行当前场景${selection?.scene ? ` #${selection.scene.id}` : ''}`}</button>
        <button disabled={!selection?.loaded || !batch || !!batchError || busy || batch.active || selection.library.scenarios.length === 0} onClick={() => void batchAction()}>{busy ? '提交中…' : `一键运行整库（${selection?.library.scenarios.length ?? 0} 例）`}</button>
      </div>
    </div>
    <section className="synthetic-batch" aria-label="批量执行进度">
      <div className="synthetic-batch-heading">
        <strong>批量执行 · {batch?.active && batch.paused && batch.status === 'running' ? '已暂停' : labels[batch?.status ?? 'idle']}</strong>
        <span role="status">{batchError || batch?.error || `已完成 ${batch?.completed ?? 0} / ${batch?.total ?? 0} 例`}</span>
        {batch?.active && <button disabled={busy} onClick={() => void batchAction(true)}>停止批跑</button>}
      </div>
      <p>按库中顺序执行；每例自动复位，运行最长动作时长 + 2 秒。刷新页面不中断；“已完成”仅表示执行结束，不是算法 PASS。</p>
      {!!batch?.cases.length && <details open={batch.active}>
        <summary>查看执行清单</summary>
        <div className="synthetic-batch-table"><table><thead><tr><th>Case</th><th>名称</th><th>状态</th><th>仿真时间</th></tr></thead>
          <tbody>{batch.cases.map(item => <tr key={item.id} aria-current={item.status === 'running' || item.status === 'preparing' ? 'step' : undefined}>
            <td>#{item.id}</td><td>{item.name}</td><td>{item.status === 'running' && batch.paused ? '已暂停' : labels[item.status] ?? item.status}</td><td>{item.elapsed_sec.toFixed(1)} / {item.duration_sec.toFixed(1)} s</td>
          </tr>)}</tbody></table></div>
      </details>}
    </section>
    {batch?.active&&<div className="synthetic-progress"><i style={{width:`${(batch.completed/Math.max(1,batch.total)*100).toFixed(0)}%`}}/></div>}
    <div className="synthetic-body">
      <VirtualSceneWindow onSelectionChange={select} renderPreview={props=><EgoPreview {...props}/>}/>
      <Monitor batch={batch}/>
    </div>
    <Timeline batch={batch} busy={busy} onStop={()=>void batchAction(true)}/>
  </>;
}

const STATUS_COLOR: Record<string,string> = {completed:'#16a34a',running:'#2563eb',preparing:'#2563eb',failed:'#dc2626',stopped:'#d97706',pending:'#94a3b8',skipped:'#cbd5e1',idle:'#cbd5e1'};
function Monitor({batch}:{batch:Batch|null}){
  const cases=batch?.cases??[];
  const done=cases.filter(c=>c.status==='completed').length;
  const failed=cases.filter(c=>c.status==='failed').length;
  const avg=cases.length?cases.reduce((s,c)=>s+c.duration_sec,0)/cases.length:0;
  const maxD=Math.max(1,...cases.map(c=>c.duration_sec));
  const cur=cases.find(c=>c.status==='running'||c.status==='preparing');
  const pct=cur?Math.min(100,cur.elapsed_sec/Math.max(.1,cur.duration_sec)*100):0;
  const CIRC=2*Math.PI*15;
  return <aside className="synthetic-monitor">
    <div className="mon-card"><div className="mon-title">执行统计</div>
      <div className="mon-stats">
        <div><b>{cases.length}</b><span>总例</span></div>
        <div><b style={{color:'#16a34a'}}>{done}</b><span>完成</span></div>
        <div><b style={{color:'#dc2626'}}>{failed}</b><span>失败</span></div>
        <div><b>{avg.toFixed(1)}</b><span>均时长s</span></div>
      </div></div>
    {cur&&<div className="mon-card mon-current"><div className="mon-title">当前例</div>
      <div className="mon-cur">
        <svg width="44" height="44" viewBox="0 0 44 44"><circle cx="22" cy="22" r="15" fill="none" stroke="#eef1f6" strokeWidth="5"/><circle cx="22" cy="22" r="15" fill="none" stroke="#2563eb" strokeWidth="5" strokeLinecap="round" strokeDasharray={`${CIRC*pct/100} ${CIRC}`} transform="rotate(-90 22 22)"/></svg>
        <div><b>#{cur.id} {cur.name}</b><span>{cur.elapsed_sec.toFixed(1)} / {cur.duration_sec.toFixed(1)} s · {Math.round(pct)}%</span></div>
      </div></div>}
    <div className="mon-card"><div className="mon-title">单例时长</div>
      {cases.length?cases.map(c=><div className="mon-row" key={c.id}>
        <span className="mon-name">#{c.id} {c.name}</span>
        <div className="mon-bar"><i style={{width:`${(c.duration_sec/maxD*100).toFixed(0)}%`,background:STATUS_COLOR[c.status]??'#cbd5e1'}}/></div>
        <span className="mon-val">{c.duration_sec.toFixed(0)}s</span>
      </div>):<div className="mon-empty">暂无批跑</div>}
    </div>
  </aside>;
}
function Timeline({batch,onStop,busy}:{batch:Batch|null;onStop:()=>void;busy:boolean}){
  const cases=batch?.cases??[];
  const total=cases.reduce((s,c)=>s+c.duration_sec,0)||1;
  return <section className="synthetic-timeline">
    <div className="tl-head"><strong>批跑时间轴</strong>
      <span className="tl-legend">{Object.entries({completed:'完成',running:'运行中',failed:'失败',pending:'待运行'}).map(([k,v])=><span key={k}><i style={{background:STATUS_COLOR[k]}}/>{v}</span>)}</span>
      {batch?.active&&<button className="tl-stop" disabled={busy} onClick={onStop}>停止批跑</button>}
    </div>
    <div className="tl-track">{cases.map(c=><div key={c.id} className="tl-seg" title={`#${c.id} ${c.name} ${c.status}`} style={{flexGrow:c.duration_sec/total*100,background:STATUS_COLOR[c.status]??'#cbd5e1'}}>
      <i className="tl-progress" style={{width:`${Math.min(100,c.elapsed_sec/Math.max(0.1,c.duration_sec)*100).toFixed(0)}%`}}/>
    </div>)}</div>
    <div className="tl-axis"><span>0s</span><span>{total.toFixed(0)}s</span></div>
  </section>;
}
createRoot(document.getElementById('root')!).render(<Editor />);
