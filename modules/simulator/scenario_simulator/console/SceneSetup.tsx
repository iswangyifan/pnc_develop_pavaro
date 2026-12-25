import {useMemo,useRef,useState} from 'react';
import type {Environment,Package,LeadAction} from './CaseExecution';
import type {VirtualSceneConfig} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import {objectActions} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import {findInvalidLeadActionDependencies,normalizeLeadAction,validateLeadActions} from './lead-actions.mjs';
import {OSM_MAP_CATALOG,isOsmRoad,resolveOsmRoadConfig} from './road-models.mjs';

export type SceneSetup = {warnings:string[];buildCase:()=>Package;environment:Environment;change:(patch:Partial<Environment>)=>void;scene?:VirtualSceneConfig};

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
  const osmCfg=isOsmRoad(e.road)?resolveOsmRoadConfig(e):null;
  const value=reference?'reference':e.road==='straight'?(preset?.name??'straight'):osmCfg?`osm:${osmCfg.file}`:e.road;
  return <select aria-label="道路预设" value={value} onChange={event=>{
    const next=event.target.value;
    onReference?.(next==='reference');
    if(next==='reference')return;
    if(next.startsWith('osm:')){
      const file=next.slice(4);
      const info=OSM_MAP_CATALOG.find(item=>item.file===file)??OSM_MAP_CATALOG[0];
      const sp=info.spawns[0];
      change({road:file==='synthetic_ramp.osm'?'ramp':'osm',osm_map:info.file,ego_init_x:sp.x,ego_init_y:sp.y,ego_init_heading:sp.heading,max_speed_limit_kph:undefined});
      return;
    }
    if(next==='curve'||next==='s_curve'){
      change({road:next,curve_entry_m:e.curve_entry_m??120,curve_radius_m:e.curve_radius_m??100,curve_angle_deg:next==='s_curve'?60:90,curve_direction:e.curve_direction??'left',curve_mid_m:e.curve_mid_m??80,curve_exit_m:e.curve_exit_m??400});
      return;
    }
    const r=roads.find(item=>item.name===next);
    change(r?{road:'straight',lane_count:r.lanes,lane_width_m:r.width,ego_lane:r.lane}:{road:next});
  }}>
    {onReference&&<option value="reference">仅预览 · 左侧道路参照</option>}
    <optgroup label="程序化道路 · 同向直道">
      {!preset&&e.road==='straight'&&<option value="straight">自定义 · {e.lane_count} 车道 / {e.lane_width_m} m</option>}
      {roads.map(r=><option key={r.name}>{r.name}</option>)}
    </optgroup>
    <optgroup label="程序化道路 · 弯道与环道">
      <option value="curve">单弯道 · R{Math.round(e.curve_radius_m??100)}</option>
      <option value="s_curve">连续 S 弯 · R{Math.round(e.curve_radius_m??100)}</option>
      <option value="oval">标准环道 · R500</option>
    </optgroup>
    <optgroup label="OSM 拓扑地图">
      {OSM_MAP_CATALOG.map(m=><option key={m.file} value={`osm:${m.file}`}>{m.label}</option>)}
    </optgroup>
  </select>;
}

type Row={type:'speed'|'emergency_brake'|'lane_change';trigger:'time'|'ego_gap'|'after_object_event';direction:'left'|'right';at:string;speed:string;accel:string;gapOp:'lte'|'gte';gap:string;minAt:string;objectId:string;eventName:string;actionIndex:string;delay:string};
const toRow=(input:LeadAction):Row=>{
  const a=normalizeLeadAction(input);
  return {type:a.type,trigger:a.trigger,direction:a.direction??'left',at:String(a.at??5),speed:String(a.speed_kph??0),accel:a.accel_mps2==null?'':String(a.accel_mps2),gapOp:a.gap_op??'lte',gap:String(a.gap_m??40),minAt:String(a.min_at??.5),objectId:String(a.object_id??1),eventName:a.event_name??'segment_done',actionIndex:String(a.action_index??0),delay:String(a.delay_sec??0)};
};
const newRow=(rows:Row[],duration:number):Row=>({type:'speed',trigger:'time',direction:'left',at:String(Math.min(duration-.5,Math.max(.5,(Number(rows.at(-1)?.at??0)||0)+5))),speed:'0',accel:'',gapOp:'lte',gap:'40',minAt:'.5',objectId:'1',eventName:'segment_done',actionIndex:'0',delay:'0'});

export function LeaderSetup({setup}:{setup:SceneSetup}){
  const {environment:e,change}=setup;
  const [rows,setRows]=useState<Row[]>([]);
  const dialog=useRef<HTMLDialogElement>(null);
  const actions=useMemo(()=>rows.map(row=>{
    const action:LeadAction={type:row.type,trigger:row.trigger};
    if(row.type==='lane_change')action.direction=row.direction;
    else{
      action.speed_kph=Number(row.speed);
      if(row.accel.trim())action.accel_mps2=Number(row.accel);
    }
    if(row.trigger==='time')action.at=Number(row.at);
    else if(row.trigger==='ego_gap')Object.assign(action,{gap_op:row.gapOp,gap_m:Number(row.gap),min_at:Number(row.minAt)});
    else{
      Object.assign(action,{object_id:Number(row.objectId),event_name:row.eventName,delay_sec:Number(row.delay)});
      if(['segment_start','segment_done'].includes(row.eventName))action.action_index=Number(row.actionIndex);
    }
    return action;
  }),[rows]);
  const objects=setup.scene?.objects??[];
  const invalidDependencies=useMemo(()=>findInvalidLeadActionDependencies(actions,{objects}),[actions,objects]);
  const invalid=useMemo(()=>{try{validateLeadActions(actions,e.duration_sec,true);return '';}catch(error){return error instanceof Error?error.message:'动作参数无效';}},[actions,e.duration_sec]);
  const invalidDependencyIndexes=new Set(invalidDependencies.map(item=>item.index));
  const open=()=>{setRows((e.lead_actions??[]).map(toRow));dialog.current?.showModal();};
  const update=(index:number,patch:Partial<Row>)=>setRows(current=>current.map((row,i)=>i===index?{...row,...patch}:row));
  return <>
    <button type="button" className="lead-toggle" aria-haspopup="dialog" onClick={open}>
      <svg width="18" height="16" viewBox="0 0 24 20" fill="none" stroke="currentColor" strokeWidth="1.7" aria-hidden="true"><path d="M2 15V4h12v11H7m7-8h4l4 5v3h-2m-4 0h-2"/><circle cx="5" cy="15" r="2"/><circle cx="18" cy="15" r="2"/></svg>
      {e.lead_enabled?'领航车 · '+e.lead_gap_m+' m':'添加领航车'}
    </button>
    <dialog className="lead-dialog" ref={dialog} aria-label="编队领航车">
      <form onSubmit={event=>{
        event.preventDefault();
        const data=new FormData(event.currentTarget);
        if(invalid||invalidDependencies.length)return;
        change({lead_enabled:true,lead_actions:actions,lead_gap_m:Number(data.get('gap')),lead_speed_mps:Number(data.get('speed'))/3.6,platoon_speed_kph:Number(data.get('target'))});
        dialog.current?.close();
      }}>
        <h3>编队领航车与行为编排</h3>
        <p>前车有人驾驶，后车由 PNC 跟随。预览按加速度与 3.5 s 变道过渡估算，运行时按相同动作语义下发。</p>
        <div className="lead-initial-fields">
          <label>初始自车后轴纵距 (m)<input name="gap" type="number" min="8" max="200" step="any" required defaultValue={e.lead_gap_m}/></label>
          <label>领航初始速度 (km/h)<input name="speed" type="number" min="0" max="100" step="any" required defaultValue={Number((e.lead_speed_mps*3.6).toFixed(5))}/></label>
          <label>编队目标速度 (km/h)<input name="target" type="number" min="0" max="100" step="any" required defaultValue={e.platoon_speed_kph}/></label>
        </div>
        <section className="lead-actions">
          <div className="lead-actions-heading"><strong>领航动作 · {e.duration_sec} s</strong><button type="button" disabled={rows.length>=32} onClick={()=>setRows(current=>[...current,newRow(current,e.duration_sec)])}>＋ 添加动作</button></div>
          {!!invalidDependencies.length&&<div className="scene-notes" role="alert"><b>失效依赖 · 保存/运行前必须处理</b>{invalidDependencies.map(item=><div key={item.index}>{item.reason}</div>)}<button type="button" onClick={()=>setRows(current=>current.filter((_,index)=>!invalidDependencyIndexes.has(index)))}>移除全部失效动作（{invalidDependencies.length}）</button></div>}
          {!rows.length&&<p>尚无后续动作，领航车保持初始速度巡航。点击「添加动作」可从定时停车开始。</p>}
          {rows.map((row,i)=><article className={invalidDependencyIndexes.has(i)?'lead-action-row lead-action-invalid':'lead-action-row'} key={i}>
            <header><strong>动作 {i+1}</strong><button type="button" aria-label={'删除第'+(i+1)+'个领航动作'} onClick={()=>setRows(current=>current.filter((_,index)=>index!==i))}>×</button></header>
            <div className="lead-action-selects">
              <label>动作类型<select aria-label={`动作 ${i+1} 类型`} value={row.type==='lane_change'?(row.direction==='left'?'lane_left':'lane_right'):row.type} onChange={event=>{
                const value=event.target.value;
                if(value==='lane_left'||value==='lane_right')update(i,{type:'lane_change',direction:value==='lane_left'?'left':'right'});
                else update(i,{type:value as Row['type'],...(value==='emergency_brake'?{speed:'0',accel:'6'}:{})});
              }}><option value="speed">调速 / 停车 / 起步</option><option value="emergency_brake">紧急制动</option><option value="lane_left">向左变道</option><option value="lane_right">向右变道</option></select></label>
              <label>触发方式<select aria-label={`动作 ${i+1} 触发方式`} value={row.trigger} onChange={event=>update(i,{trigger:event.target.value as Row['trigger']})}><option value="time">定时</option><option value="ego_gap">与自车间距</option><option value="after_object_event">目标事件后</option></select></label>
            </div>
            <div className="lead-action-params">
              {row.trigger==='time'&&<label>触发时刻 (s)<input aria-label={`动作 ${i+1} 触发时刻`} type="number" step="any" min=".5" max={e.duration_sec-.5} required value={row.at} onChange={event=>update(i,{at:event.target.value})}/></label>}
              {row.type!=='lane_change'&&<label>目标速度 (km/h)<input aria-label={`动作 ${i+1} 目标速度`} type="number" step="any" min="0" max="100" required value={row.speed} onChange={event=>update(i,{speed:event.target.value})}/></label>}
              {row.type!=='lane_change'&&<label>{row.type==='emergency_brake'?'制动减速度':'加/减速度'} (m/s²)<input aria-label={`动作 ${i+1} 加减速度`} type="number" step="any" min={row.type==='emergency_brake'?3:.2} max="10" placeholder="默认 2 / 3" value={row.accel} onChange={event=>update(i,{accel:event.target.value})}/></label>}
              {row.trigger==='ego_gap'&&<>
                <label>自车后轴纵距条件<select value={row.gapOp} onChange={event=>update(i,{gapOp:event.target.value as Row['gapOp']})}><option value="lte">后轴纵距 ≤ 阈值</option><option value="gte">后轴纵距 ≥ 阈值</option></select></label>
                <label>自车后轴纵距阈值 (m)<input type="number" min="5" max="200" step="any" required value={row.gap} onChange={event=>update(i,{gap:event.target.value})}/></label>
                <label>最早生效 (s)<input type="number" min=".5" max={e.duration_sec-.5} step="any" required value={row.minAt} onChange={event=>update(i,{minAt:event.target.value})}/></label>
              </>}
              {row.trigger==='after_object_event'&&<>
                <label>事件目标{objects.length?<select aria-label={`动作 ${i+1} 事件目标`} value={row.objectId} onChange={event=>update(i,{objectId:event.target.value})}>{!objects.some(object=>String(object.id)===row.objectId)&&<option value={row.objectId} disabled>#{row.objectId}（已删除）</option>}{objects.map(object=><option key={object.id} value={object.id}>#{object.id}</option>)}</select>:<input type="number" min="1" step="1" required value={row.objectId} onChange={event=>update(i,{objectId:event.target.value})}/>}</label>
                <label>事件<select value={row.eventName} onChange={event=>update(i,{eventName:event.target.value})}><option value="segment_done">动作段完成</option>{row.eventName==='segment_start'&&<option value="segment_start">动作段开始（历史配置，运行时映射真实事件）</option>}<option value="line_done">动作线完成</option><option value="spawn">目标生成</option><option value="fire">目标启动</option></select></label>
                {['segment_start','segment_done'].includes(row.eventName)&&<label>目标动作段{objects.length?<select value={row.actionIndex} onChange={event=>update(i,{actionIndex:event.target.value})}>{(()=>{const selected=objects.find(object=>String(object.id)===row.objectId);const available=selected?objectActions(selected):[];return <>{selected&&Number(row.actionIndex)>=available.length&&<option value={row.actionIndex} disabled>段 {Number(row.actionIndex)+1}（已删除）</option>}{available.map((action,index)=><option key={index} value={index}>{index+1} · {action.name||action.motion}</option>)}</>;})()}</select>:<input type="number" min="0" step="1" value={row.actionIndex} onChange={event=>update(i,{actionIndex:event.target.value})}/>}</label>}
                <label>事件后延时 (s)<input type="number" min="0" max="600" step="any" required value={row.delay} onChange={event=>update(i,{delay:event.target.value})}/></label>
              </>}
            </div>
          </article>)}
          {invalid?<p role="alert">{invalid}</p>:invalidDependencies.length?<p role="alert">存在失效依赖，当前修改不会作为有效领航动作保存；请重新选择、切换为定时触发或移除失效动作。</p>:<p>速度填 0 停车，后续正速度恢复起步；变道途中下发反向动作即可折返。预览使用估算事件时刻，真实运行只按引擎 scene_event 触发。</p>}
        </section>
        <p>自车初速 {(e.ego_speed_mps*3.6).toFixed(1)} km/h · 保存用例快照可保留编队、动作和道路配置。</p>
        <footer>{e.lead_enabled&&<button type="button" onClick={()=>{change({lead_enabled:false,lead_actions:[]});dialog.current?.close()}}>移除领航车</button>}
          <button type="button" onClick={()=>dialog.current?.close()}>取消</button>
          <button type="submit" disabled={!!invalid||!!invalidDependencies.length}>{e.lead_enabled?'应用修改':'添加到场景'}</button>
        </footer>
      </form>
    </dialog>
  </>;
}
