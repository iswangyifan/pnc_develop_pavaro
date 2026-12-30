import type {Environment} from './CaseExecution';

export type PlanningTimingSummary={frames:number;latency_ms:{mean:number;p95:number;max:number;over_100ms:number}|null;publish_gap_ms:{mean:number;p95:number;max:number;over_150ms:number;monotonic_ok:boolean}|null;fallback_frames:number;estop_frames:number};
export type ObjectSceneCheck={valid:boolean;total_segments:number;triggered_segments:number;untriggered_segments:number;trigger_t:number|null;min_gap:{gap:number;t:number;ego_kph:number}|null;min_ego_kph:{v:number;t:number}|null;diag_summary:string|null;planning_stats?:PlanningTimingSummary|null};
export type SceneCheck={samples:number;lead_samples:number;targets:number[];commands:number;untriggered_lead_actions?:{count:number;items:{action_index:number;action_type:string;trigger:string;reason:string}[]};object_check?:ObjectSceneCheck};
export type TopicObservationReport={counts:Record<string,number>;targets:Record<string,{only:number;missing_normal:number;missing_safety:number;trajectory:number}>};
type EvidenceRun={status:string;cleaned?:boolean;trial?:boolean;scene_check?:SceneCheck;environment?:Environment;ebag?:{enabled:boolean;status:string;error?:string;files:{name:string;size_bytes:number}[]}};
export type EvidenceCard={id:'execution'|'scene'|'ebag'|'algorithm';title:string;tone:'success'|'warning'|'error'|'active'|'neutral';lines:string[]};
const statusLabels:Record<string,string>={preparing:'准备中',running:'运行中',stopping:'停止中',finalizing:'收尾中',completed:'已完成',stopped:'已停止',failed:'失败',incomplete:'不完整',interrupted:'服务中断'};
export function runEvidence(run:EvidenceRun,check:{report?:TopicObservationReport;error?:string;checking?:boolean}={}):EvidenceCard[]{
  const active=['preparing','running','stopping','finalizing'].includes(run.status);
  const executionTone:EvidenceCard['tone']=run.status==='completed'?'success':active?'active':['failed','incomplete','interrupted'].includes(run.status)?'error':run.status==='stopped'?'warning':'neutral';
  const scene=run.scene_check,targets=scene?.targets??[],untriggered=scene?.untriggered_lead_actions,objCheck=scene?.object_check;
  const sceneLines=scene?[
    `观测普通目标 ${targets.length} 个${targets.length?` · ID ${targets.join('、')}`:''}`,
    `领航车抽样 ${scene.lead_samples}/${scene.samples} 帧 · 已下发动作 ${scene.commands}/${run.environment?.lead_actions?.length??scene.commands} 个`,
  ]:['暂无场景抽样，无法确认目标与领航动作执行情况'];
  if(objCheck&&(objCheck.total_segments>0||!objCheck.valid)){
    sceneLines.push(objCheck.valid
      ? `目标事件段 ${objCheck.triggered_segments}/${objCheck.total_segments} 命中${objCheck.trigger_t!=null?` · 触发 ${objCheck.trigger_t.toFixed(2)}s`:''}${objCheck.min_gap?` · 最小净距 ${objCheck.min_gap.gap.toFixed(1)}m`:''}`
      : `场景核对未通过 · ${objCheck.triggered_segments}/${objCheck.total_segments} 段命中${objCheck.diag_summary?`（${objCheck.diag_summary}）`:''}`);
  }
  const ps=objCheck?.planning_stats;
  if(ps?.latency_ms){
    const gapPart=ps.publish_gap_ms?` · 发布间隔 P95 ${ps.publish_gap_ms.p95} / 最大 ${ps.publish_gap_ms.max} ms（>150ms: ${ps.publish_gap_ms.over_150ms}）`:'';
    sceneLines.push(`Planning 观测 ${ps.frames} 帧 · 耗时均值 ${ps.latency_ms.mean} / P95 ${ps.latency_ms.p95} / 最大 ${ps.latency_ms.max} ms（>100ms: ${ps.latency_ms.over_100ms}）${gapPart}`);
  }
  if(untriggered?.count)sceneLines.push(`未触发领航动作 ${untriggered.count} 个 · ${untriggered.items.map(item=>'#'+(item.action_index+1)+' '+item.reason).join('；')}`);
  const files=run.ebag?.files??[],bytes=files.reduce((sum,file)=>sum+file.size_bytes,0);
  const ebagLines:string[]=[];
  let ebagTone:EvidenceCard['tone']='neutral';
  if(!run.ebag?.enabled||run.ebag.status==='disabled')ebagLines.push(run.trial?'试运行不录包':'本次未启用 ebag 录制');
  else if(run.ebag.status==='ready'){
    ebagTone='success';ebagLines.push(`封包 ready · ${files.length} 个文件 · ${(bytes/1048576).toFixed(2)} MB`);
    if(check.checking)ebagLines.push('正在核对三通道…');
    if(check.error){ebagTone='warning';ebagLines.push('核对失败：'+check.error);}
    if(check.report){
      const observed=Object.entries(check.report.targets??{}).filter(([id])=>id!=='0');
      const abnormal=observed.filter(([,item])=>item.only>0||item.missing_normal>0);
      const counts=check.report.counts??{};
      ebagLines.push(`三通道帧数 · 预测 ${counts.prediction??0} / 普通 ${counts.obstacles??0} / 安全 ${counts.safety_related_obstacles??0}`);
      if(abnormal.length){
        ebagTone='warning';
        ebagLines.push(...abnormal.map(([id,item])=>`目标 #${id} 核对异常 · only=${item.only} / missing_normal=${item.missing_normal} / missing_safety=${item.missing_safety}`));
      }else if(observed.length)ebagLines.push('通道核对正常 · only=0、missing_normal=0');
      else{
        ebagLines.push('通道核对完成 · 未发现目标 ID');
        if(targets.length)ebagTone='warning';
      }
    }
  }else if(run.ebag.status==='failed'){
    ebagTone='error';ebagLines.push('封包 failed · '+(run.ebag.error||'ebag 未完成落盘'));
  }else{
    ebagTone=active?'active':'warning';ebagLines.push(`封包状态 ${run.ebag.status||'未知'} · ${active?'任务结束后核对落盘结果':'录包尚未完成落盘'}`);
  }
  return [
    {id:'execution',title:'任务执行',tone:executionTone,lines:[`运行状态：${statusLabels[run.status]??run.status}`,run.cleaned?'容器已清理':'待清理']},
    {id:'scene',title:'场景有效性',tone:(untriggered?.count||objCheck?.valid===false)?'warning':scene?'success':active?'active':'warning',lines:sceneLines},
    {id:'ebag',title:'ebag 完整性',tone:ebagTone,lines:ebagLines},
    {id:'algorithm',title:'算法评价',tone:'neutral',lines:['交由算法团队判断（本平台不自动判定 PASS/FAIL）']},
  ];
}
export function Observation({check:c,environment:e}:{check?:SceneCheck;environment?:Environment}){
  if(!c)return null;
  return <div className="run-env-chips" aria-label="仿真状态抽样">
    <strong>运行抽样 · {c.samples} 帧</strong>
    <span>{c.targets.length?'观测到目标 ID '+c.targets.join('、'):'未观测到普通目标'}</span>
    {e?.lead_enabled&&<span>领航车出现 {c.lead_samples}/{c.samples} 帧 · 调速已下发 {c.commands}/{e.lead_actions?.length??0}</span>}
    {!!c.object_check&&c.object_check.total_segments>0&&<span>{c.object_check.valid?`目标事件 ${c.object_check.triggered_segments}/${c.object_check.total_segments} 命中`:`场景核对未通过 · ${c.object_check.diag_summary || "请核对运行记录"}`}</span>}
    {!!c.object_check?.planning_stats?.latency_ms&&<span>Planning 耗时 均值 {c.object_check.planning_stats.latency_ms.mean} / P95 {c.object_check.planning_stats.latency_ms.p95} / 最大 {c.object_check.planning_stats.latency_ms.max} ms{c.object_check.planning_stats.publish_gap_ms?` · 间隔最大 ${c.object_check.planning_stats.publish_gap_ms.max} ms`:''}</span>}
    {!!c.untriggered_lead_actions?.count&&<span role="alert">未触发领航动作 {c.untriggered_lead_actions.count} 个 · {c.untriggered_lead_actions.items.map(item=>'#'+(item.action_index+1)+' '+item.reason).join('；')}</span>}
    <span>仅统计仿真状态，不代表 ebag 完整性或算法结论</span>
  </div>;
}
