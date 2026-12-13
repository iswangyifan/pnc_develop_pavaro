import {useRef} from 'react';
import type {Environment,Package} from './CaseExecution';

export type SceneSetup = {buildCase:()=>Package;environment:Environment; change:(patch:Partial<Environment>)=>void};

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
  const dialog=useRef<HTMLDialogElement>(null);
  return <>
    <button type="button" className="lead-toggle" aria-haspopup="dialog" onClick={()=>{dialog.current?.querySelector("form")?.reset();dialog.current?.showModal();}}>
      <svg width="18" height="16" viewBox="0 0 24 20" fill="none" stroke="currentColor" strokeWidth="1.7" aria-hidden="true"><path d="M2 15V4h12v11H7m7-8h4l4 5v3h-2m-4 0h-2"/><circle cx="5" cy="15" r="2"/><circle cx="18" cy="15" r="2"/></svg>
      {e.lead_enabled?'领航车 · '+e.lead_gap_m+' m':'添加领航车'}
    </button>
    <dialog className="lead-dialog" ref={dialog} aria-label="编队领航车">
      <form key={[e.lead_enabled,e.lead_gap_m,e.lead_speed_mps,e.platoon_speed_kph].join('/')} onSubmit={event=>{
        event.preventDefault();
        const data=new FormData(event.currentTarget);
        change({lead_enabled:true,lead_gap_m:Number(data.get('gap')),lead_speed_mps:Number(data.get('speed'))/3.6,platoon_speed_kph:Number(data.get('target'))});
        dialog.current?.close();
      }}>
        <h3>编队领航车</h3>
        <p>前车有人驾驶，后车由 PNC 跟随。预览按初速估算，运行时由仿真器控制领航车。</p>
        <label>初始纵向间距 (m)<input name="gap" type="number" min="8" max="200" step="any" required defaultValue={e.lead_gap_m}/></label>
        <label>领航巡航速度 (km/h)<input name="speed" type="number" min="0" max="100" step="any" required defaultValue={Number((e.lead_speed_mps*3.6).toFixed(5))}/></label>
        <label>编队目标速度 (km/h)<input name="target" type="number" min="0" max="100" step="any" required defaultValue={e.platoon_speed_kph}/></label>
        <p>自车初速 {(e.ego_speed_mps*3.6).toFixed(1)} km/h · 保存用例快照可保留编队和道路配置。</p>
        <footer>{e.lead_enabled&&<button type="button" onClick={()=>{change({lead_enabled:false});dialog.current?.close()}}>移除领航车</button>}
          <button type="button" onClick={()=>dialog.current?.close()}>取消</button>
          <button type="submit">{e.lead_enabled?'应用修改':'添加到场景'}</button>
        </footer>
      </form>
    </dialog>
  </>;
}
