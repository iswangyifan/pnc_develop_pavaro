import {useRef,useState} from 'react';
import type {Environment,Package} from './CaseExecution';

export type SceneSetup = {warnings:string[];buildCase:()=>Package;environment:Environment; change:(patch:Partial<Environment>)=>void};

const roads = [
  {name:'单车道 · 3.5 m', lanes:1, width:3.5, lane:1},
  {name:'双车道 · 3.75 m', lanes:2, width:3.75, lane:1},
  {name:'三车道 · 3.75 m', lanes:3, width:3.75, lane:2},
  {name:'四车道 · 3.75 m', lanes:4, width:3.75, lane:2},
  {name:'窄路双车道 · 3 m', lanes:2, width:3, lane:1},
];

export function RoadPicker({setup,reference,onReference}:{setup:SceneSetup;reference?:boolean;onReference?:(v:boolean)=>void}){
  const {environment:e,change}=setup;
  const preset=roads.find(r=>r.lanes===e.lane_count&&r.width===e.lane_width_m);
  const value=reference?'reference':e.road==='straight'?preset?.name??'straight':e.road;
  return <select aria-label="道路预设" value={value} onChange={event=>{
    const next=event.target.value;
    onReference?.(next==='reference');
    if(next==='reference')return;
    const r=roads.find(item=>item.name===next);
    change(r?{road:'straight',lane_count:r.lanes,lane_width_m:r.width,ego_lane:r.lane}:{road:next});
  }}>
    {onReference&&<option value="reference">仅预览 · 左侧道路参照</option>}
    <optgroup label="运行道路 · 同向直道">
      {!preset&&<option value="straight">自定义 · {e.lane_count} 车道 / {e.lane_width_m} m</option>}
      {roads.map(r=><option key={r.name}>{r.name}</option>)}
    </optgroup>
    <option value="oval">标准环道</option><option value="ramp">匝道汇入 · OSM</option>
  </select>;
}

export function LeaderSetup({setup}:{setup:SceneSetup}){
  const {environment:e,change}=setup;
  const [rows,setRows]=useState<{at:string;speed:string}[]>([]);
  const actions=rows.map(r=>({at:Number(r.at),speed_kph:Number(r.speed)}));
  const invalid=actions.some((a,i)=>a.at-(actions[i-1]?.at??0)<.5||a.at>e.duration_sec-.5);
  const dialog=useRef<HTMLDialogElement>(null);
  return <>
    <button type="button" className="lead-toggle" aria-haspopup="dialog" onClick={()=>{setRows((e.lead_actions??[]).map(a=>({at:String(a.at),speed:String(a.speed_kph)})));dialog.current?.querySelector("form")?.reset();dialog.current?.showModal();}}>
      <svg width="18" height="16" viewBox="0 0 24 20" fill="none" stroke="currentColor" strokeWidth="1.7" aria-hidden="true"><path d="M2 15V4h12v11H7m7-8h4l4 5v3h-2m-4 0h-2"/><circle cx="5" cy="15" r="2"/><circle cx="18" cy="15" r="2"/></svg>
      {e.lead_enabled?'领航车 · '+e.lead_gap_m+' m':'添加领航车'}
    </button>
    <dialog className="lead-dialog" ref={dialog} aria-label="编队领航车">
      <form key={[e.lead_enabled,e.lead_gap_m,e.lead_speed_mps,e.platoon_speed_kph].join('/')} onSubmit={event=>{
        event.preventDefault();
        const data=new FormData(event.currentTarget);
        if(invalid)return;
        change({lead_enabled:true,lead_actions:actions,lead_gap_m:Number(data.get('gap')),lead_speed_mps:Number(data.get('speed'))/3.6,platoon_speed_kph:Number(data.get('target'))});
        dialog.current?.close();
      }}>
        <h3>编队领航车</h3>
        <p>前车有人驾驶，后车由 PNC 跟随。预览按目标速度分段估算，运行时由仿真器控制领航车。</p>
        <label>初始纵向间距 (m)<input name="gap" type="number" min="8" max="200" step="any" required defaultValue={e.lead_gap_m}/></label>
        <label>领航初始速度 (km/h)<input name="speed" type="number" min="0" max="100" step="any" required defaultValue={Number((e.lead_speed_mps*3.6).toFixed(5))}/></label>
        <label>编队目标速度 (km/h)<input name="target" type="number" min="0" max="100" step="any" required defaultValue={e.platoon_speed_kph}/></label>
        <section className="lead-actions">
          <strong>领航调速 · {e.duration_sec} s</strong>
          <button type="button" disabled={rows.length>=32||(actions.at(-1)?.at??0)+1>e.duration_sec} onClick={()=>setRows([...rows,{at:String(Math.min(e.duration_sec-.5,(actions.at(-1)?.at??0)+5)),speed:'0'}])}>＋ 添加调速</button>
          {rows.map((r,i)=><div key={i}>
            <input aria-label={'第'+(i+1)+'次调速时间'} type="number" step="any" min=".5" max={e.duration_sec-.5} required value={r.at} onChange={ev=>setRows(rows.map(v=>v===r?{...v,at:ev.target.value}:v))}/>秒
            <input aria-label={'第'+(i+1)+'次目标速度'} type="number" step="any" min="0" max="100" required value={r.speed} onChange={ev=>setRows(rows.map(v=>v===r?{...v,speed:ev.target.value}:v))}/>km/h
            <button type="button" aria-label={'删除第'+(i+1)+'次调速'} onClick={()=>setRows(rows.filter(v=>v!==r))}>×</button>
          </div>)}
          {invalid?<p role="alert">按时间递增排列，与起止和相邻动作间隔至少 0.5 秒。</p>:<p>填 0 停车，下一次调速可恢复行驶。按仿真时间轮询下发。</p>}
        </section>
        <p>自车初速 {(e.ego_speed_mps*3.6).toFixed(1)} km/h · 保存用例快照可保留编队和道路配置。</p>
        <footer>{e.lead_enabled&&<button type="button" onClick={()=>{change({lead_enabled:false,lead_actions:[]});dialog.current?.close()}}>移除领航车</button>}
          <button type="button" onClick={()=>dialog.current?.close()}>取消</button>
          <button type="submit" disabled={invalid}>{e.lead_enabled?'应用修改':'添加到场景'}</button>
        </footer>
      </form>
    </dialog>
  </>;
}
