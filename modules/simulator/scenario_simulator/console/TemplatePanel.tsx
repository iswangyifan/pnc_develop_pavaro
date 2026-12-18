import { useEffect, useState } from 'react';
import { createPortal } from 'react-dom';
import {
  FMEA_TEMPLATES,
  getFmeaTemplate,
  type FmeaTemplateId,
  type TemplateParameterDefinition,
  type TemplateParams,
} from './fmeaTemplates';
import { TemplateDiagram } from './TemplateDiagram';
import './templates.css';
import {TEMPLATE_BLOCKED_MESSAGE} from './run-blockers.mjs';

export interface TemplateSessionView {
  templateId: FmeaTemplateId;
  sceneId: number;
  params: TemplateParams;
  summary: string;
}

export interface TemplateWorkflowProps {
  enabled: boolean;
  hasScene: boolean;
  session?: TemplateSessionView;
  error: string;
  onBlank: () => void;
  onDuplicate: () => void;
  onSelect: (templateId: FmeaTemplateId) => void;
  onParams: (patch: Partial<TemplateParams>) => void;
  onReset: () => void;
  onEdit: () => void;
}

function TemplateIcon({ id }: { id: FmeaTemplateId | 'blank' | 'copy' }) {
  const paths: Record<FmeaTemplateId | 'blank' | 'copy', string> = {
    blank: 'M7 3h8l4 4v14H7zM15 3v5h4M12 11v7M8.5 14.5h7',
    copy: 'M8 8h12v13H8zM4 17V3h12M11 12h6M11 15h6',
    platoon_follow: 'M3 16V9h7v7M14 7V3h7v4M5 19h3M16 10h3M10 12h4M6 9V6h3M17 3V1h2',
    adjacent_cut_in: 'M4 20V4M20 20V4M12 20v-4M12 12V8M12 4V2M7 15h7l3-5M14 10l3-3 2 4',
    lead_hard_brake: 'M3 17V9h11l4 4v4M6 19h2M16 19h2M7 9V6h5l2 3M18 3l3 3M21 3l-3 3M4 4h5',
    workzone_borrow: 'M3 20V4M21 20V4M8 17l2-6h4l2 6M10 14h4M7 7h4l2-3M11 4l3 1-1 3',
    workzone_narrow_corridor: 'M5 21L9 3M19 21L15 3M3 18l2-5h3l1 5M15 13h3l3 5M7 8h3M14 8h3',
    trailer_side_interaction: 'M2 17V9h8v8M14 12V4h8v8M4 20h3M16 15h3M3 9V6h5l2 3M15 4V1h5l2 3M12 7h-2M12 10H9',
    lead_cut_out: 'M3 17V9h11l4 4v4M6 19h2M16 19h2M7 9V6h5l2 3M12 3h7M16 1l3 2-3 2',
    static_obstacle: 'M4 19h16M6 16l2-9h8l2 9M9 10h6M12 3v4M8 4l2 2M16 4l-2 2',
    pedestrian_crossing: 'M12 3a2 2 0 1 0 0 .01M10 8l4 1 2 4M10 8l-2 5-3 2M11 12l-1 5-3 4M12 13l4 4 1 4M3 21h18',
    ramp_merge: 'M4 21V3M20 21V3M12 21v-4M12 13V9M12 5V3M7 16c0-5 8-4 8-10M12 7l3-3 3 3',
    multi_vehicle_interaction: 'M2 18v-6h8v6M14 8V2h8v6M5 20h2M17 10h2M6 12V9h2M17 2V0M11 15l4-5M12 10l3 1 1 3',
    platoon_lead_lane_change: 'M3 18v-7h8v7M14 8V2h7v6M5 20h2M16 10h2M6 11V8h3M4 3v4M4 3l3 2-3 2M12 16c1-5 7-4 8-9M17 8l3-3 2 3',
    platoon_lane_change_merge: 'M3 19v-7h8v7M15 8V2h6v6M5 21h2M17 10h2M6 12V9h3M3 4h6M6 2l3 2-3 2M22 20v-5c0-4-8-3-9-9M10 8l3-3 2 3',
  };
  return <svg viewBox="0 0 24 24" width="25" height="25" fill="none" stroke="currentColor" strokeWidth="1.55" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><path d={paths[id]} /></svg>;
}

const TEMPLATE_GROUPS: Array<{ key: string; label: string; ids?: FmeaTemplateId[] }> = [
  { key: 'all', label: '全部' },
  { key: 'platoon', label: '编队', ids: ['platoon_lead_lane_change', 'platoon_lane_change_merge', 'platoon_follow'] },
  { key: 'cut', label: '切入 / 变道', ids: ['adjacent_cut_in', 'trailer_side_interaction', 'lead_cut_out'] },
  { key: 'workzone', label: '施工 / 制动', ids: ['lead_hard_brake', 'workzone_borrow', 'workzone_narrow_corridor', 'static_obstacle'] },
  { key: 'extra', label: '匝道 / 交互', ids: ['ramp_merge', 'pedestrian_crossing', 'multi_vehicle_interaction'] },
];

export function TemplatePanel(props: TemplateWorkflowProps) {
  const slot = document.getElementById('scene-object-slot');
  const [, refresh] = useState(0);
  const [modalOpen, setModalOpen] = useState(false);
  const [groupKey, setGroupKey] = useState('all');
  const [query, setQuery] = useState('');
  useEffect(() => refresh(value => value + 1), []);
  useEffect(() => setModalOpen(false), [props.session?.templateId, props.session?.sceneId]);
  useEffect(() => {
    if (!modalOpen) return;
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.key === 'Escape') setModalOpen(false);
    };
    document.addEventListener('keydown', onKeyDown);
    return () => document.removeEventListener('keydown', onKeyDown);
  }, [modalOpen]);
  if (!slot) return null;
  const session = props.session;
  const template = session ? getFmeaTemplate(session.templateId) : undefined;

  const activeGroup = TEMPLATE_GROUPS.find(g => g.key === groupKey) ?? TEMPLATE_GROUPS[0];
  const normalizedQuery = query.trim().toLowerCase();
  const filteredTemplates = FMEA_TEMPLATES.filter(item => {
    if (activeGroup.ids && !activeGroup.ids.includes(item.id)) return false;
    if (!normalizedQuery) return true;
    return [item.name, item.fmeaTag, item.description, item.id].some(text => text.toLowerCase().includes(normalizedQuery));
  });

  const visible = (param: TemplateParameterDefinition): boolean => {
    if (!session) return false;
    const p = session.params;
    if (['lead_slow_at_sec', 'lead_slow_speed_kph', 'lead_recovery_enabled'].includes(param.key)) return p.lead_speed_change_enabled === true;
    if (param.key === 'lead_recovery_at_sec') return p.lead_speed_change_enabled === true && p.lead_recovery_enabled === true;
    if (template?.parameters.some(item => item.key === 'lead_enabled') && ['lead_gap_m', 'lead_speed_kph', 'platoon_speed_kph'].includes(param.key)) return p.lead_enabled === true;
    if (session.templateId === 'adjacent_cut_in') {
      if (param.key === 'post_cut_in_speed_kph') return p.behavior_mode === 'cut_in';
      if (['cut_in_start_sec', 'cut_in_duration_sec'].includes(param.key)) return p.behavior_mode !== 'keep_lane';
    }
    if (param.key === 'neighbor_speed_kph') return p.neighbor_vehicle_count !== '0';
    if (param.key === 'front_vehicle_speed_kph') return p.front_vehicle_enabled === true;
    if (param.key === 'drift_angle_deg') return p.interaction_mode === 'slow_drift_away';
    if (param.key === 'static_distance_m') return p.reveal_static_enabled === true;
    return true;
  };
  const field = (param: TemplateParameterDefinition) => {
    if (!session) return null;
    const value = session.params[param.key];
    const dynamicLabel = session.templateId === 'adjacent_cut_in' && session.params.behavior_mode === 'drift_away'
      ? ({ cut_in_start_sec: '驶离开始时间', cut_in_duration_sec: '驶离持续时间' } as Record<string, string>)[param.key] ?? param.label
      : param.label;
    const label = <span>{dynamicLabel}</span>;
    if (param.kind === 'boolean') return <label key={param.key} className="template-check"><input type="checkbox" checked={Boolean(value)} onChange={event => props.onParams({ [param.key]: event.target.checked })} /><span>{param.label}</span></label>;
    if (param.kind === 'select') return <label key={param.key} className="template-field">{label}<select value={String(value)} onChange={event => props.onParams({ [param.key]: event.target.value })}>{param.options!.map(option => <option key={option.value} value={option.value}>{option.label}</option>)}</select></label>;
    return <label key={param.key} className="template-field">{label}<span className="template-number"><input type="number" value={Number.isFinite(Number(value))?Number(value):''} min={param.min} max={param.max} step={param.step ?? 0.1} onChange={event => props.onParams({ [param.key]: event.target.valueAsNumber })} /><small>{param.unit}</small></span></label>;
  };
  const core = template?.parameters.filter(param => !param.advanced && visible(param)) ?? [];
  const advanced = template?.parameters.filter(param => param.advanced && visible(param)) ?? [];

  return <>
    {createPortal(<section className="template-panel" aria-label="FMEA 场景模板工作流">
      <header><strong>新建场景</strong><span>草稿 / 模板</span></header>
      <div className="template-create-actions">
        <button type="button" disabled={!props.enabled} onClick={props.onBlank}><TemplateIcon id="blank" />空白场景</button>
        <button type="button" disabled={!props.enabled || !props.hasScene} onClick={props.onDuplicate}><TemplateIcon id="copy" />复制当前</button>
      </div>
      <button
        type="button"
        className="template-modal-trigger"
        disabled={!props.enabled}
        aria-haspopup="dialog"
        aria-expanded={modalOpen}
        onClick={() => { setQuery(''); setModalOpen(true); }}
      >
        <span className="template-modal-trigger-main">
          <svg viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor" strokeWidth="1.8" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><rect x="3" y="3" width="7" height="7" rx="1.2" /><rect x="14" y="3" width="7" height="7" rx="1.2" /><rect x="3" y="14" width="7" height="7" rx="1.2" /><rect x="14" y="14" width="7" height="7" rx="1.2" /></svg>
          <strong>从模板库新建</strong>
        </span>
        <span className="template-modal-trigger-badge">{FMEA_TEMPLATES.length} 套 FMEA</span>
      </button>
      {session && template && <div className="template-editor">
        <div className="template-current"><TemplateIcon id={template.id} /><div><span className="template-title-line"><strong>{template.name}</strong><em className="template-fmea-tag">{template.fmeaTag}</em></span><small>草稿 #{session.sceneId} · 参数即时联动</small></div><button type="button" title="选择其他模板" onClick={() => setModalOpen(true)}>更换</button></div>
        <p className="template-description">{template.description}</p>
        <div className="template-fields">{core.map(field)}</div>
        {advanced.length > 0 && <details className="template-advanced"><summary>高级技术参数</summary><div className="template-fields">{advanced.map(field)}</div></details>}
        {props.error ? <p className="template-error" role="alert">{props.error}{session&&<><br/>{TEMPLATE_BLOCKED_MESSAGE}</>}</p> : <p className="template-summary" role="status">{session.summary}</p>}
        <div className="template-editor-actions"><button type="button" onClick={props.onReset}>恢复默认</button><button type="button" className="template-standard-edit" onClick={props.onEdit}>标准事件编辑 →</button></div>
        <p className="template-note">修改参数会重生成模板事件；进入标准编辑后的人工改动不会被模板自动覆盖。</p>
      </div>}
    </section>, slot)}
    {modalOpen && createPortal(
      <div className="template-modal-backdrop" onClick={() => setModalOpen(false)}>
        <div className="template-modal" role="dialog" aria-modal="true" aria-labelledby="template-modal-title" onClick={event => event.stopPropagation()}>
          <header className="template-modal-head">
            <div>
              <h2 id="template-modal-title">从 FMEA 模板新建场景</h2>
              <p className="template-modal-legend">
                <span>共 {FMEA_TEMPLATES.length} 套参数化模板 · 选中即生成草稿</span>
                <span className="legend-dot dot-ego"><i></i>自车</span>
                <span className="legend-dot dot-lead"><i></i>领航车</span>
                <span className="legend-dot dot-obj"><i></i>目标车 / 锥桶</span>
                <span className="legend-dot dot-warn"><i></i>制动 / 静止风险</span>
              </p>
            </div>
            <button type="button" className="template-modal-close" aria-label="关闭模板库" onClick={() => setModalOpen(false)}>关闭 ✕</button>
          </header>
          <div className="template-modal-toolbar">
            <div className="template-modal-chips" role="tablist" aria-label="模板分类筛选">
              {TEMPLATE_GROUPS.map(group => {
                const count = group.ids ? group.ids.length : FMEA_TEMPLATES.length;
                return (
                  <button
                    type="button"
                    key={group.key}
                    role="tab"
                    aria-selected={groupKey === group.key}
                    className={`template-modal-chip${groupKey === group.key ? ' is-active' : ''}`}
                    onClick={() => setGroupKey(group.key)}
                  >
                    {group.label}<span>{count}</span>
                  </button>
                );
              })}
            </div>
            <label className="template-modal-search">
              <svg viewBox="0 0 24 24" width="14" height="14" fill="none" stroke="currentColor" strokeWidth="2" aria-hidden="true"><circle cx="10.5" cy="10.5" r="6.5" /><path d="m15.5 15.5 5.5 5.5" /></svg>
              <input
                type="search"
                aria-label="搜索模板"
                placeholder="搜索名称、编号（如 S04）或描述"
                value={query}
                onChange={event => setQuery(event.target.value)}
              />
            </label>
          </div>
          <div className="template-modal-body">
            {filteredTemplates.length > 0 ? (
              <div className="template-modal-grid">
                {filteredTemplates.map(item => (
                  <button
                    type="button"
                    key={item.id}
                    className={`template-modal-card${item.id === 'platoon_lead_lane_change' || item.id === 'platoon_lane_change_merge' ? ' is-featured' : ''}`}
                    disabled={!props.enabled}
                    onClick={() => {
                      props.onSelect(item.id);
                      setModalOpen(false);
                    }}
                  >
                    <span className="template-modal-diagram"><TemplateDiagram id={item.id} /></span>
                    <span className="template-modal-info">
                      <span className="template-title-line">
                        <strong>{item.name}</strong>
                        <em className="template-fmea-tag">{item.fmeaTag}</em>
                      </span>
                      <small>{item.description}</small>
                    </span>
                  </button>
                ))}
              </div>
            ) : (
              <p className="template-modal-empty">没有匹配的模板，可清空搜索词查看全部 {FMEA_TEMPLATES.length} 套模板。</p>
            )}
          </div>
        </div>
      </div>,
      document.body,
    )}
  </>;
}
