import type {Environment} from './CaseExecution';

export type SceneCheck={samples:number;lead_samples:number;targets:number[];commands:number};
export function Observation({check:c,environment:e}:{check?:SceneCheck;environment?:Environment}){
  if(!c)return null;
  return <div className="run-env-chips" aria-label="仿真状态抽样">
    <strong>运行抽样 · {c.samples} 帧</strong>
    <span>{c.targets.length?'观测到目标 ID '+c.targets.join('、'):'未观测到普通目标'}</span>
    {e?.lead_enabled&&<span>领航车出现 {c.lead_samples}/{c.samples} 帧 · 调速已下发 {c.commands}/{e.lead_actions?.length??0}</span>}
    <span>仅统计仿真状态，不代表 ebag 完整性或算法结论</span>
  </div>;
}
