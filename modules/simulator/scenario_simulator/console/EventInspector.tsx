import React, { useEffect, useMemo, useRef, useState } from 'react';
import {
  buildStoryboard,
  circleTriggerDefaults,
  clampFusionState,
  createNextAction,
  DEBUG_OBSTACLE_OPTIONS,
  FRAME_OPTIONS,
  FUSION_STATE_BITS,
  MOTION_OPTIONS,
  objectActions,
  patchForKind,
  patchForPerceptionSubType,
  patchForPerceptionType,
  relativeConditionDefaults,
  subTypeOptionsForKind,
  typeOptionsForKind,
  usesSpeedOverride,
  withActions,
  withNamedOption,
  type RelativeCondition,
  type VirtualMotion,
  type VirtualSceneActionConfig,
  type VirtualSceneCircleTriggerConfig,
  type VirtualSceneConfig,
  type VirtualSceneObjectConfig,
  type VirtualStaticMode,
} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import { fusionStateLabel } from '../../../safety_guardian/tools/visualizer/web/src/analysis/rawObjectFields';
import type { SceneSetup } from './SceneSetup';
import { useWorkbenchTrial } from './WorkbenchTrialContext';

const TARGET_COLORS = ['#b45309', '#0e7490', '#7e22ce', '#be185d', '#15803d'];

const METRIC_LABELS: Record<string, string> = {
  LONGITUDINAL_GAP: '纵向净距',
  RELATIVE_SPEED: '相对速度',
  LATERAL_DISTANCE: '横向中心距',
  TTC: '纵向 TTC',
  THW: '车头时距',
};

const MOTION_SHORT_NAMES: Record<string, string> = {
  CUT_IN: '切入自车道',
  CUT_OUT: '切出车道',
  CRUISE: '匀速行驶',
  CONSTANT_VELOCITY: '恒速直行',
  BRAKE: '制动',
  DECELERATE: '减速',
  ACCELERATE: '加速',
  MOVE_TO: '移动到指定点',
  STATIC_WORLD: '原地静止',
  REAR_APPROACH: '后方接近',
};

function makeRelRule(
  metric: RelativeCondition['metric'] = 'LONGITUDINAL_GAP',
  patch: Partial<RelativeCondition> = {},
): RelativeCondition {
  return { ...relativeConditionDefaults(metric), ...patch };
}

const FMEA_PRESETS: Array<{
  id: string;
  label: string;
  desc: string;
  interrupt: boolean;
  matchAny: boolean;
  rules: RelativeCondition[];
}> = [
  {
    id: 'cutin_gap_slow',
    label: '前距切入（净距 ≤ 30 m 且 邻车更慢）',
    desc: '经典高速旁车切入，防止过早或超速切空气',
    interrupt: true,
    matchAny: false,
    rules: [
      makeRelRule('LONGITUDINAL_GAP', { direction: 'FRONT', op: 'LTE', value: 30 }),
      makeRelRule('RELATIVE_SPEED', { direction: 'FRONT', op: 'LTE', value: -1 }),
    ],
  },
  {
    id: 'ttc_urgent',
    label: '紧急 TTC 切入 / 急刹（前方 TTC ≤ 3.0 s）',
    desc: '按碰撞时间自适应自车车速，高风险 FMEA 常用',
    interrupt: true,
    matchAny: false,
    rules: [makeRelRule('TTC', { direction: 'FRONT', op: 'LTE', value: 3.0 })],
  },
  {
    id: 'close_brake',
    label: '近距急刹（前方净距 ≤ 20 m）',
    desc: '前车逼近临界间距立刻触发制动段',
    interrupt: true,
    matchAny: false,
    rules: [makeRelRule('LONGITUDINAL_GAP', { direction: 'FRONT', op: 'LTE', value: 20 })],
  },
  {
    id: 'gap_or_thw',
    label: '净距或时距双保险（净距 ≤ 25 m 或 THW ≤ 1.5 s）',
    desc: '任一满足即触发，避免低速或高速漏触发',
    interrupt: true,
    matchAny: true,
    rules: [
      makeRelRule('LONGITUDINAL_GAP', { direction: 'FRONT', op: 'LTE', value: 25 }),
      makeRelRule('THW', { direction: 'FRONT', op: 'LTE', value: 1.5 }),
    ],
  },
];

const round2 = (v: number) => (Number.isFinite(v) ? Number(v.toFixed(2)) : 0);
const metricUnit = (metric: string) => (metric === 'RELATIVE_SPEED' ? 'm/s' : metric === 'TTC' || metric === 'THW' ? 's' : 'm');
const pad2 = (i: number) => String(i + 1).padStart(2, '0');

function NumUnit({
  value,
  unit,
  label,
  min = -500,
  max = 500,
  step = 0.1,
  onChange,
}: {
  value: number;
  unit: string;
  label: string;
  min?: number;
  max?: number;
  step?: number;
  onChange: (v: number) => void;
}) {
  const [draft, setDraft] = useState(String(round2(value)));
  useEffect(() => setDraft(String(round2(value))), [value]);
  return (
    <label className="nu">
      <input
        aria-label={label}
        type="number"
        step={step}
        min={min}
        max={max}
        value={draft}
        onChange={(e) => {
          const raw = e.target.value;
          setDraft(raw);
          const n = Number(raw);
          if (raw !== '' && Number.isFinite(n) && n >= min && n <= max) {
            onChange(n);
          }
        }}
        onBlur={() => setDraft(String(round2(value)))}
      />
      <span>{unit}</span>
    </label>
  );
}

function formatRuleChinese(r: RelativeCondition): string {
  if (r.metric === 'RELATIVE_SPEED') {
    if (r.op === 'LTE' && r.value < 0) return `邻车比自车慢 ≥ ${round2(-r.value)} m/s`;
    if (r.op === 'GTE' && r.value > 0) return `邻车比自车快 ≥ ${round2(r.value)} m/s`;
    return `相对速度 ${r.op === 'LTE' ? '≤' : '≥'} ${round2(r.value)} m/s`;
  }
  const dir = ({ FRONT: '前方', REAR: '后方', LEFT: '左侧', RIGHT: '右侧' } as Record<string, string>)[r.direction] ?? '';
  const m = r.metric === 'LONGITUDINAL_GAP' ? '净距' : r.metric === 'LATERAL_DISTANCE' ? '横距' : r.metric;
  return `${dir}${m} ${r.op === 'LTE' ? '≤' : '≥'} ${round2(r.value)} ${metricUnit(r.metric)}`;
}

export interface EventInspectorProps {
  scene: VirtualSceneConfig;
  egoSpeedMps: number;
  object: VirtualSceneObjectConfig;
  index: number;
  siblings: VirtualSceneObjectConfig[];
  eventIndex: number | null;
  setup: SceneSetup | null;
  templateBlocked?: boolean;
  onSelectObject?: (id: number) => void;
  onFocusAction: (id: number | null, idx: number | null) => void;
  onSeek: (t: number) => void;
  onPatch: (index: number, patch: Partial<VirtualSceneObjectConfig>) => void;
  onRemove: (index: number) => void;
  onPatchAction: (objectIndex: number, actionIndex: number, patch: Partial<VirtualSceneActionConfig>) => void;
  onRemoveAction: (objectIndex: number, actionIndex: number) => void;
}

export function EventInspector({
  scene,
  egoSpeedMps,
  object,
  index,
  siblings,
  eventIndex,
  setup,
  templateBlocked = false,
  onSelectObject,
  onFocusAction,
  onSeek,
  onPatch,
  onRemove,
  onPatchAction,
  onRemoveAction,
}: EventInspectorProps) {
  const {
    rightTab,
    setRightTab,
    expandedEventIndex,
    setExpandedEventIndex,
    highlightTarget,
    jumpToRule,
    activeOverlay,
    isOverlayStale,
    startTrial,
    runningTrial,
    trialBusy,
    openReplayModal,
  } = useWorkbenchTrial();

  const actions = objectActions(object);
  const firstIsPlainCruise = actions[0]?.motion === 'CRUISE' && !object.circle_trigger;
  const defaultIdx = firstIsPlainCruise && actions.length > 1 ? 1 : 0;

  const [collapsed, setCollapsed] = useState(false);
  const [addOpen, setAddOpen] = useState(false);
  const [presetOpen, setPresetOpen] = useState(false);
  const [infoOpen, setInfoOpen] = useState(false);
  const [customAfter, setCustomAfter] = useState(false);
  const [extraOpenIdx, setExtraOpenIdx] = useState<number | null>(null);
  const expandedRef = useRef<HTMLDivElement>(null);

  const activeIdx =
    expandedEventIndex != null && actions[expandedEventIndex]
      ? expandedEventIndex
      : eventIndex != null && actions[eventIndex]
        ? eventIndex
        : defaultIdx;

  useEffect(() => {
    if (eventIndex != null && actions[eventIndex]) {
      setExpandedEventIndex(eventIndex);
      setCollapsed(false);
      setAddOpen(false);
    }
  }, [eventIndex, actions.length, setExpandedEventIndex]);

  useEffect(() => {
    setExpandedEventIndex(defaultIdx);
    setCollapsed(false);
    setAddOpen(false);
    setPresetOpen(false);
    setInfoOpen(false);
    setExtraOpenIdx(null);
  }, [scene.id, object.id]);

  useEffect(() => {
    setCustomAfter(false);
    setPresetOpen(false);
  }, [activeIdx]);

  const [pulseKey, setPulseKey] = useState<string | null>(null);
  useEffect(() => {
    if (!highlightTarget) return;
    setCollapsed(false);
    setPulseKey(`${highlightTarget.eventIndex}:${highlightTarget.ruleIndex}:${highlightTarget.token}`);
    requestAnimationFrame(() => {
      expandedRef.current?.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
    });
    const t = window.setTimeout(() => setPulseKey(null), 2600);
    return () => window.clearTimeout(t);
  }, [highlightTarget]);

  const storyboard = useMemo(() => buildStoryboard(scene, egoSpeedMps), [scene, egoSpeedMps]);
  const runClips = useMemo(
    () => storyboard.rows.find((r) => r.objectId === object.id)?.clips.filter((c) => c.kind === 'run') ?? [],
    [storyboard, object.id],
  );
  const clipStart = (idx: number) => runClips.find((c) => c.index === idx)?.start;

  const overlay = activeOverlay(scene.id);
  const check = overlay?.object_checks?.find(c=>c.object_id===object.id);
  const trial = overlay && check ? {...overlay,...check} : object.id===scene.objects[0]?.id ? overlay : null;
  const stale = isOverlayStale(scene,setup?.environment);
  const isRunning = runningTrial?.sceneId === scene.id;

  const actionTitle = (a: VirtualSceneActionConfig, idx: number) =>
    a.name || MOTION_SHORT_NAMES[a.motion] || MOTION_OPTIONS.find((m) => m.value === a.motion)?.label.split('（')[0] || `事件 ${idx + 1}`;

  const effectiveSpeedMps = (a: VirtualSceneActionConfig) =>
    a.has_speed
      ? a.speed_mode === 'ABSOLUTE'
        ? a.absolute_mps
        : egoSpeedMps + a.delta_mps
      : object.speed_mode === 'ABSOLUTE'
        ? object.absolute_mps
        : egoSpeedMps + object.delta_mps;

  function triggerSummary(idx: number): string {
    const trig = idx === 0 ? object.circle_trigger : actions[idx]?.trigger;
    if (!trig) return idx === 0 ? '场景开始立即执行' : '上一段完成后';
    const rels = trig.relative ?? [];
    const relStr = rels.map(formatRuleChinese).join(trig.match_any ? ' 或 ' : ' 且 ');
    let base = '';
    if (trig.condition === 'TIME') {
      base = trig.has_at_sec ? `时刻 ${round2(trig.at_sec)} s` : `延迟 ${round2(trig.delay_sec)} s`;
    } else if (trig.condition === 'CIRCLE') {
      base = `进入区域 R=${round2(trig.radius_m)} m`;
    } else if (trig.condition === 'AFTER') {
      if (trig.after_kind === 'segment_done' && (!trig.after_object_id || trig.after_object_id === object.id) && actions[trig.after_segment]) {
        base = `${actionTitle(actions[trig.after_segment], trig.after_segment)}完成后${trig.after_delay_sec ? ` +${round2(trig.after_delay_sec)} s` : ''}`;
      } else {
        base = `${trig.after_object_id ? `#${trig.after_object_id} ` : ''}事件后${trig.after_delay_sec ? ` +${round2(trig.after_delay_sec)} s` : ''}`;
      }
    }
    return [base, relStr].filter(Boolean).join(trig.match_any ? ' 或 ' : ' 且 ') || (idx === 0 ? '场景开始' : '上段完成');
  }

  function collapsedSummary(a: VirtualSceneActionConfig, idx: number): string {
    const trig = triggerSummary(idx);
    const act =
      a.motion === 'CRUISE' || a.motion === 'CONSTANT_VELOCITY' || a.motion === 'REAR_APPROACH'
        ? `${round2(effectiveSpeedMps(a) * 3.6)} km/h · ${round2(a.duration_sec)} s`
        : a.motion === 'CUT_IN' || a.motion === 'CUT_OUT'
          ? `y→${round2(a.target_y_m)} m · ${round2(a.duration_sec)} s`
          : a.has_target_speed
            ? `至 ${round2(a.target_speed_mps * 3.6)} km/h`
            : `${round2(a.duration_sec)} s`;
    return `${trig} · ${act}`;
  }

  function locateSegment(idx: number) {
    setExpandedEventIndex(idx);
    setCollapsed(false);
    onFocusAction(object.id, idx);
    const t = clipStart(idx);
    if (t != null) onSeek(t);
  }

  const laneW = round2(setup?.environment.lane_width_m ?? 3.75);
  const defaultCutOutY = object.y_m < -0.5 ? -laneW : object.y_m > 0.5 ? laneW : laneW;

  function addSegmentWithMotion(motion: VirtualMotion) {
    const nextAction: VirtualSceneActionConfig = {
      ...createNextAction(actions.at(-1), object),
      motion,
      name: MOTION_SHORT_NAMES[motion] || MOTION_OPTIONS.find((o) => o.value === motion)?.label.split('（')[0],
      duration_sec: motion === 'CUT_IN' || motion === 'CUT_OUT' ? 3.5 : 4,
      frame: 'VEHICLE',
      has_target_speed: motion === 'ACCELERATE' || motion === 'BRAKE' || motion === 'DECELERATE',
      target_speed_mps: motion === 'BRAKE' || motion === 'DECELERATE' ? 0 : 16.667,
      target_y_m: motion === 'CUT_OUT' ? defaultCutOutY : 0,
      accel_mps2: 1,
      decelerate_mps2: 2.5,
      has_speed: usesSpeedOverride(motion),
      speed_mode: 'ABSOLUTE',
      absolute_mps: effectiveSpeedMps(actions.at(-1) ?? actions[0]),
    };
    const nextIdx = actions.length;
    onPatch(index, withActions(object, [...actions, nextAction]));
    setAddOpen(false);
    setExpandedEventIndex(nextIdx);
    setCollapsed(false);
    setTimeout(() => onFocusAction(object.id, nextIdx), 40);
  }

  function duplicateSegment(idx: number) {
    const src = actions[idx];
    if (!src) return;
    const copy: VirtualSceneActionConfig = {
      ...structuredClone(src),
      name: `${actionTitle(src, idx)} 副本`,
    };
    const nextIdx = actions.length;
    onPatch(index, withActions(object, [...actions, copy]));
    setExpandedEventIndex(nextIdx);
    setCollapsed(false);
    setTimeout(() => onFocusAction(object.id, nextIdx), 40);
  }

  function patchTriggerFor(idx: number, patch: Partial<VirtualSceneCircleTriggerConfig> | null) {
    const cur = idx === 0 ? object.circle_trigger : actions[idx]?.trigger;
    const next = patch ? circleTriggerDefaults({ ...cur, ...patch }) : undefined;
    if (idx === 0) {
      onPatch(index, { circle_trigger: next });
    } else {
      onPatchAction(index, idx, { trigger: next });
    }
  }

  function changeTriggerMode(idx: number, modeVal: string) {
    setCustomAfter(modeVal === 'AFTER');
    if (modeVal === 'NONE') {
      patchTriggerFor(idx, null);
      return;
    }
    if (modeVal.startsWith('prev:')) {
      const seg = Number(modeVal.slice(5));
      patchTriggerFor(idx, {
        ...circleTriggerDefaults({}),
        condition: 'AFTER',
        after_object_id: object.id,
        after_kind: 'segment_done',
        after_segment: seg,
        relative: [],
        interrupt_prev: false,
      });
      return;
    }
    const cur = idx === 0 ? object.circle_trigger : actions[idx]?.trigger;
    const curRel = cur?.relative ?? [];
    const cond = modeVal as VirtualSceneCircleTriggerConfig['condition'];
    patchTriggerFor(idx, {
      ...circleTriggerDefaults({}),
      condition: cond,
      center_x_m: object.x_m,
      center_y_m: object.y_m,
      interrupt_prev: idx > 0 && cond === 'RELATIVE',
      has_at_sec: cond === 'TIME',
      at_sec: 5,
      delay_sec: 2,
      after_kind: idx > 0 ? 'segment_done' : 'fire',
      after_segment: Math.max(0, idx - 1),
      after_object_id: idx > 0 ? object.id : siblings.find((s) => s.id !== object.id && s.kind === 'PREDICTION')?.id ?? 0,
      relative: cond === 'RELATIVE' ? (curRel.length ? curRel : [relativeConditionDefaults()]) : [],
    });
  }

  function changeMotionFor(idx: number, nextMotion: VirtualMotion) {
    const cur = actions[idx];
    const autoName = MOTION_SHORT_NAMES[nextMotion] || MOTION_OPTIONS.find((m) => m.value === nextMotion)?.label.split('（')[0] || nextMotion;
    const isDefaultName =
      !cur.name ||
      Object.values(MOTION_SHORT_NAMES).includes(cur.name) ||
      ['稳态行驶', '加速稳定', '邻道保持'].includes(cur.name) ||
      MOTION_OPTIONS.some((m) => m.label.split('（')[0] === cur.name);
    onPatchAction(index, idx, {
      motion: nextMotion,
      name: isDefaultName ? autoName : cur.name,
      ...(usesSpeedOverride(nextMotion) && !cur.has_speed
        ? { has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: effectiveSpeedMps(cur) }
        : {}),
      ...(nextMotion === 'CUT_IN' ? { target_y_m: 0 } : nextMotion === 'CUT_OUT' ? { target_y_m: defaultCutOutY } : {}),
    });
  }

  const verifyDotClass = !trial ? 'muted' : stale ? 'warn' : trial.valid ? 'ok' : 'err';
  const verifyTabBadge = !trial ? '' : stale ? '过期' : trial.valid ? `${trial.segments.length}/${trial.segments.length}` : `缺${trial.untriggered}`;

  const typeOpts = withNamedOption(typeOptionsForKind(object.kind), object.type);
  const subTypeOpts = withNamedOption(subTypeOptionsForKind(object.kind), object.sub_type);

  return (
    <div className="cmb-inspector" data-object-id={object.id}>
      <div className="cmb-obj-head">
        <div className="cmb-obj-title">
          <span className="cmb-obj-dot" style={{ background: TARGET_COLORS[index % TARGET_COLORS.length] }} />
          <strong>目标 #{object.id}</strong>
          <small>
            ({round2(object.x_m)}m, y {round2(object.y_m)}m) · {round2((object.speed_mode === 'ABSOLUTE' ? object.absolute_mps : egoSpeedMps + object.delta_mps) * 3.6)} km/h
          </small>
        </div>
      </div>

      <div className="cmb-tabs" role="tablist" aria-label="目标检查器分页">
        <button
          type="button"
          role="tab"
          aria-selected={rightTab === 'events'}
          className={rightTab === 'events' ? 'active' : ''}
          onClick={() => setRightTab('events')}
        >
          事件编排 <em className="cmb-tab-pill muted">{actions.length}</em>
        </button>
        <button
          type="button"
          role="tab"
          aria-selected={rightTab === 'props'}
          className={rightTab === 'props' ? 'active' : ''}
          onClick={() => setRightTab('props')}
        >
          目标初态
        </button>
        <button
          type="button"
          role="tab"
          aria-selected={rightTab === 'verify'}
          className={rightTab === 'verify' ? 'active' : ''}
          onClick={() => setRightTab('verify')}
        >
          实跑核对
          {verifyTabBadge && <em className={`cmb-tab-pill ${verifyDotClass}`}>{verifyTabBadge}</em>}
        </button>
      </div>

      {/* ================= TAB 1: 事件编排 ================= */}
      {rightTab === 'events' && (
        <div className="cmb-pane evlist">
          <div className="evbar">
            <span className="evbar-title">
              按序执行链 <span>{actions.length} 段</span>
            </span>
            <button type="button" className="plus" onClick={() => setAddOpen((v) => !v)}>
              {addOpen ? '取消' : '＋ 添加事件'}
            </button>
          </div>

          {addOpen && (
            <div className="addmenu" role="menu" aria-label="添加动作类型">
              {MOTION_OPTIONS.map((m) => (
                <button type="button" key={m.value} onClick={() => addSegmentWithMotion(m.value)}>
                  {MOTION_SHORT_NAMES[m.value] || m.label.split('（')[0]}
                </button>
              ))}
            </div>
          )}

          <div className="evchain">
            {actions.map((action, idx) => {
              const isExpanded = idx === activeIdx && !collapsed;
              const trig = idx === 0 ? object.circle_trigger : action.trigger;
              const cond = trig?.condition ?? 'NONE';
              const rels = trig?.relative ?? [];
              const startT = clipStart(idx);
              const realSeg = trial?.segments[idx];

              const isSimplePrev =
                idx > 0 &&
                cond === 'AFTER' &&
                trig?.after_kind === 'segment_done' &&
                (!trig.after_object_id || trig.after_object_id === object.id) &&
                trig.after_segment < idx &&
                !trig.after_delay_sec &&
                !trig.interrupt_prev &&
                !rels.length &&
                !customAfter;

              const triggerDropdownOptions: Array<{ value: string; label: string; disabled?: boolean }> =
                idx === 0
                  ? [
                      { value: 'NONE', label: '场景开始立即执行' },
                      { value: 'RELATIVE', label: '相对自车条件', disabled: trig?.effect === 'SPAWN' || object.kind !== 'PREDICTION' },
                      { value: 'TIME', label: '仿真时间（延迟 / 时刻）' },
                      { value: 'CIRCLE', label: '进入空间圆区域' },
                      { value: 'AFTER', label: '等待其他目标事件' },
                    ]
                  : [
                      { value: 'NONE', label: '上一段完成后' },
                      ...actions.slice(0, idx).map((prevA, pi) => ({
                        value: `prev:${pi}`,
                        label: `${pad2(pi)} ${actionTitle(prevA, pi)}完成后`,
                      })),
                      ...(object.kind === 'PREDICTION' ? [{ value: 'RELATIVE', label: '相对自车条件' }] : []),
                      { value: 'TIME', label: '仿真时间（延迟 / 时刻）' },
                      { value: 'CIRCLE', label: '进入空间圆区域' },
                      { value: 'AFTER', label: '其他事件或延时…' },
                    ];

              const dropdownVal = isSimplePrev && trig ? `prev:${trig.after_segment}` : cond;
              const isCut = action.motion === 'CUT_IN' || action.motion === 'CUT_OUT';
              const isAccel = action.motion === 'ACCELERATE';
              const isDecel = action.motion === 'BRAKE' || action.motion === 'DECELERATE';
              const isMoveTo = action.motion === 'MOVE_TO';
              const isSpeedMotion = !isCut && !isAccel && !isDecel && !isMoveTo && usesSpeedOverride(action.motion);
              const showExtra = extraOpenIdx === idx;

              const semanticText = (() => {
                if (!trig) return idx === 0 ? '场景第 0 s 立即开始执行本动作。' : `等「${pad2(idx - 1)} ${actionTitle(actions[idx - 1], idx - 1)}」自然结束后无缝衔接。`;
                const scope =
                  idx === 0
                    ? trig.effect === 'SPAWN'
                      ? '触发前目标未生成，满足条件后在锚点生成并执行'
                      : `触发前在出生点${trig.wait_mode === 'STATIC' ? '静止待命' : '按初速巡航'}，满足条件后启动`
                    : trig.interrupt_prev
                      ? `从「${pad2(idx - 1)} ${actionTitle(actions[idx - 1], idx - 1)}」开始全程监听，满足条件立即打断并切换`
                      : '等上一段完成后开始监听，等待期间沿原速度滑行';
                return `${scope}：${triggerSummary(idx)}。`;
              })();

              return (
                <div
                  key={idx}
                  ref={isExpanded ? expandedRef : null}
                  className={`evnode ${isExpanded ? 'expanded' : ''}`}
                  data-ev-node={idx}
                >
                  <button
                    type="button"
                    className="evhead"
                    aria-expanded={isExpanded}
                    onClick={() => {
                      setAddOpen(false);
                      if (idx === activeIdx && !collapsed) {
                        setCollapsed(true);
                      } else {
                        setCollapsed(false);
                        setExpandedEventIndex(idx);
                        onFocusAction(object.id, idx);
                      }
                    }}
                  >
                    <strong>{idx + 1}</strong>
                    <b>
                      {actionTitle(action, idx)}
                      {realSeg && (
                        <i
                          className={`ev-real-dot ${stale ? 'stale' : realSeg.status}`}
                          title={
                            stale
                              ? '编排参数已改，实跑参考已过期'
                              : realSeg.status === 'untriggered'
                                ? '上次实跑未触发'
                                : realSeg.status === 'interrupted'
                                  ? `上次实跑在 ${realSeg.end_t}s 被提前打断`
                                  : `上次实跑 ${realSeg.real_t}s 命中`
                          }
                        />
                      )}
                    </b>
                    <time title="运动学预计开始时刻（非真实 PNC）">
                      {startT == null ? '待触发' : `约 ${startT.toFixed(2)} s`}
                    </time>
                    <i className="ev-chev" />
                    {!isExpanded && <span className="ev-summary">{collapsedSummary(action, idx)}</span>}
                  </button>

                  {isExpanded && (
                    <div className="evbody">
                      <div className="cmb-block-head">
                        <span className="cmb-step-tag when">WHEN</span>
                        <strong>什么时候执行</strong>
                        <div className="cmb-head-tools">
                          {object.kind === 'PREDICTION' && (
                            <button
                              type="button"
                              className="cmb-mini-btn"
                              aria-expanded={presetOpen}
                              onClick={() => setPresetOpen((v) => !v)}
                            >
                              常用模板 ▾
                            </button>
                          )}
                          <button
                            type="button"
                            className={`cmb-info-btn ${infoOpen ? 'active' : ''}`}
                            title="查看相对触发物理口径说明"
                            aria-label="查看触发口径说明"
                            onClick={() => setInfoOpen((v) => !v)}
                          >
                            ⓘ
                          </button>
                        </div>
                      </div>

                      {infoOpen && (
                        <div className="cmb-info-box">
                          <div><b>净距</b>：牵引车前/后缘到目标最近边缘的投影距离（已扣两车车身投影）。</div>
                          <div><b>相对速度</b>：目标前向速度 − 自车速度；<b>负值代表邻车比自车慢</b>。</div>
                          <div><b>TTC / THW</b>：净距 ÷ 接近速度（或后车速），仅在接近趋势成立时有效。</div>
                        </div>
                      )}

                      {presetOpen && (
                        <div className="cmb-preset-menu">
                          {FMEA_PRESETS.map((p) => (
                            <button
                              type="button"
                              key={p.id}
                              onClick={() => {
                                patchTriggerFor(idx, {
                                  ...circleTriggerDefaults({}),
                                  condition: 'RELATIVE',
                                  interrupt_prev: idx > 0 ? p.interrupt : false,
                                  match_any: p.matchAny,
                                  relative: p.rules.map((r) => ({ ...r })),
                                });
                                setPresetOpen(false);
                              }}
                            >
                              <b>{p.label}</b>
                              <span>{p.desc}</span>
                            </button>
                          ))}
                        </div>
                      )}

                      <div className="pair">
                        <b>触发方式</b>
                        <select
                          aria-label="触发方式"
                          value={dropdownVal}
                          onChange={(e) => changeTriggerMode(idx, e.target.value)}
                        >
                          {triggerDropdownOptions.map((opt) => (
                            <option key={opt.value} value={opt.value} disabled={opt.disabled}>
                              {opt.label}
                            </option>
                          ))}
                        </select>
                      </div>

                      {trig && cond === 'TIME' && (
                        <div className="ruleTop">
                          <select
                            aria-label="时间模式"
                            value={trig.has_at_sec ? 'at' : 'delay'}
                            onChange={(e) => patchTriggerFor(idx, { has_at_sec: e.target.value === 'at' })}
                          >
                            <option value="at">仿真绝对时刻</option>
                            <option value="delay">
                              {idx === 0 ? '场景启动后延迟' : trig.interrupt_prev ? '上段启动后延迟' : '上段完成后延迟'}
                            </option>
                          </select>
                          <NumUnit
                            label="时间"
                            value={trig.has_at_sec ? trig.at_sec : trig.delay_sec}
                            unit="s"
                            min={0}
                            onChange={(v) => patchTriggerFor(idx, trig.has_at_sec ? { at_sec: v } : { delay_sec: v })}
                          />
                        </div>
                      )}

                      {trig && cond === 'CIRCLE' && (
                        <div className="matrix">
                          <div>
                            圆心 x
                            <NumUnit label="圆心 x" value={trig.center_x_m} unit="m" onChange={(v) => patchTriggerFor(idx, { center_x_m: v })} />
                          </div>
                          <div>
                            圆心 y
                            <NumUnit label="圆心 y" value={trig.center_y_m} unit="m" onChange={(v) => patchTriggerFor(idx, { center_y_m: v })} />
                          </div>
                          <div>
                            触发半径
                            <NumUnit label="触发半径" value={trig.radius_m} unit="m" min={0.5} onChange={(v) => patchTriggerFor(idx, { radius_m: v })} />
                          </div>
                          <div>
                            触发主体
                            <select
                              aria-label="触发主体"
                              value={trig.subject}
                              onChange={(e) =>
                                patchTriggerFor(idx, { subject: e.target.value as VirtualSceneCircleTriggerConfig['subject'] })
                              }
                            >
                              <option value="EGO">自车进圆</option>
                              <option value="ANY_OBJECT">任意目标</option>
                              <option value="OBJECT">指定目标</option>
                            </select>
                          </div>
                        </div>
                      )}

                      {trig && cond === 'AFTER' && !isSimplePrev && (
                        <div className="matrix">
                          <div>
                            来源目标
                            <select
                              aria-label="事件目标"
                              value={trig.after_object_id}
                              onChange={(e) => patchTriggerFor(idx, { after_object_id: Number(e.target.value) })}
                            >
                              <option value={0}>自身 (#{object.id})</option>
                              {siblings
                                .filter((s) => s.id !== object.id && s.kind === 'PREDICTION')
                                .map((s) => (
                                  <option key={s.id} value={s.id}>
                                    目标 #{s.id}
                                  </option>
                                ))}
                            </select>
                          </div>
                          <div>
                            事件类型
                            <select
                              aria-label="事件类型"
                              value={trig.after_kind}
                              onChange={(e) =>
                                patchTriggerFor(idx, { after_kind: e.target.value as VirtualSceneCircleTriggerConfig['after_kind'] })
                              }
                            >
                              <option value="segment_done">段完成</option>
                              <option value="spawn">生成</option>
                              <option value="fire">动作线启动</option>
                              <option value="line_done">动作线完成</option>
                            </select>
                          </div>
                          <div>
                            事件后延时
                            <NumUnit label="事件后延时" value={trig.after_delay_sec} unit="s" min={0} onChange={(v) => patchTriggerFor(idx, { after_delay_sec: v })} />
                          </div>
                          {trig.after_kind === 'segment_done' && (
                            <div>
                              依赖段
                              <select
                                aria-label="依赖段"
                                value={trig.after_segment}
                                onChange={(e) => patchTriggerFor(idx, { after_segment: Number(e.target.value) })}
                              >
                                {objectActions(siblings.find((s) => s.id === trig.after_object_id) ?? object)
                                  .map((a, si) => ({ si, label: `${pad2(si)} ${actionTitle(a, si)}` }))
                                  .filter((item) => (trig.after_object_id && trig.after_object_id !== object.id) || item.si < idx)
                                  .map((item) => (
                                    <option key={item.si} value={item.si}>
                                      {item.label}
                                    </option>
                                  ))}
                              </select>
                            </div>
                          )}
                        </div>
                      )}

                      {trig && (cond === 'RELATIVE' || rels.length > 0) && (
                        <div className="cmb-rules-wrap">
                          {rels.map((rule, ri) => {
                            const isPulsing = pulseKey?.startsWith(`${idx}:${ri}:`);
                            const fusedVal = rule.metric === 'RELATIVE_SPEED' ? 'RELATIVE_SPEED' : `${rule.metric}_${rule.direction}`;
                            return (
                              <div className={`rule ${isPulsing ? 'rule-highlight' : ''}`} key={ri} data-rule-idx={ri}>
                                <select
                                  aria-label={`条件类型${ri}`}
                                  value={fusedVal}
                                  onChange={(e) => {
                                    const opt = e.target.selectedOptions[0];
                                    const nextM = (opt.dataset.m || 'LONGITUDINAL_GAP') as RelativeCondition['metric'];
                                    const nextD = (opt.dataset.d || 'FRONT') as RelativeCondition['direction'];
                                    patchTriggerFor(idx, {
                                      relative: rels.map((item, j) =>
                                        j === ri ? makeRelRule(nextM, { direction: nextD }) : item,
                                      ),
                                    });
                                  }}
                                >
                                  {Object.keys(METRIC_LABELS).flatMap((m) =>
                                    (m === 'RELATIVE_SPEED' ? [''] : m === 'LATERAL_DISTANCE' ? ['LEFT', 'RIGHT'] : ['FRONT', 'REAR']).map(
                                      (d) => (
                                        <option key={m + d} data-m={m} data-d={d} value={d ? `${m}_${d}` : m}>
                                          {({ FRONT: '前方', REAR: '后方', LEFT: '左侧', RIGHT: '右侧', '': '' } as Record<string, string>)[d]}
                                          {m === 'LONGITUDINAL_GAP'
                                            ? '净距'
                                            : m === 'LATERAL_DISTANCE'
                                              ? '横距'
                                              : m === 'TTC' || m === 'THW'
                                                ? m
                                                : METRIC_LABELS[m]}
                                        </option>
                                      ),
                                    ),
                                  )}
                                </select>
                                <select
                                  aria-label={`比较符${ri}`}
                                  value={rule.op}
                                  onChange={(e) =>
                                    patchTriggerFor(idx, {
                                      relative: rels.map((item, j) =>
                                        j === ri ? { ...item, op: e.target.value as RelativeCondition['op'] } : item,
                                      ),
                                    })
                                  }
                                >
                                  <option value="LTE">≤</option>
                                  <option value="GTE">≥</option>
                                </select>
                                <NumUnit
                                  label={`条件阈值${ri}`}
                                  value={rule.value}
                                  unit={metricUnit(rule.metric)}
                                  min={rule.metric === 'RELATIVE_SPEED' ? -100 : 0}
                                  onChange={(v) =>
                                    patchTriggerFor(idx, {
                                      relative: rels.map((item, j) => (j === ri ? { ...item, value: v } : item)),
                                    })
                                  }
                                />
                                <button
                                  type="button"
                                  aria-label={`移除条件${ri}`}
                                  disabled={rels.length === 1 && cond === 'RELATIVE'}
                                  onClick={() => patchTriggerFor(idx, { relative: rels.filter((_, j) => j !== ri) })}
                                >
                                  ×
                                </button>
                              </div>
                            );
                          })}

                          <div className="ruleTop">
                            {rels.length > 1 || (cond !== 'RELATIVE' && rels.length > 0) ? (
                              <div className="cmb-logic-toggle" role="group" aria-label="多条件组合方式">
                                <button
                                  type="button"
                                  className={!trig.match_any ? 'active' : ''}
                                  onClick={() => patchTriggerFor(idx, { match_any: false })}
                                >
                                  全部满足 AND
                                </button>
                                <button
                                  type="button"
                                  className={trig.match_any ? 'active' : ''}
                                  onClick={() => patchTriggerFor(idx, { match_any: true })}
                                >
                                  任一满足 OR
                                </button>
                              </div>
                            ) : (
                              <span />
                            )}
                            <button
                              type="button"
                              className="cmb-add-rule"
                              onClick={() =>
                                patchTriggerFor(idx, {
                                  relative: [
                                    ...rels,
                                    makeRelRule(rels.some((r) => r.metric === 'RELATIVE_SPEED') ? 'TTC' : 'RELATIVE_SPEED'),
                                  ],
                                })
                              }
                            >
                              ＋ 添加条件
                            </button>
                          </div>
                        </div>
                      )}

                      {trig &&
                        cond !== 'RELATIVE' &&
                        rels.length === 0 &&
                        !isSimplePrev &&
                        object.kind === 'PREDICTION' &&
                        trig.effect !== 'SPAWN' && (
                          <div className="cmb-attach-rel">
                            <button
                              type="button"
                              className="cmb-add-rule"
                              onClick={() =>
                                patchTriggerFor(idx, {
                                  relative: [makeRelRule('LONGITUDINAL_GAP', { direction: 'FRONT', op: 'LTE', value: 30 })],
                                })
                              }
                            >
                              ＋ 叠加相对自车条件（AND / OR）
                            </button>
                          </div>
                        )}

                      {idx === 0 && trig && (
                        <div className="matrix cmb-first-opts">
                          <div>
                            触发效果
                            <select
                              aria-label="触发效果"
                              value={trig.effect}
                              onChange={(e) =>
                                patchTriggerFor(0, { effect: e.target.value as VirtualSceneCircleTriggerConfig['effect'] })
                              }
                            >
                              <option value="START_ACTION_LINE">启动动作线（出生点待命）</option>
                              <option value="SPAWN" disabled={cond === 'RELATIVE' || rels.length > 0}>
                                延迟生成（触发后出现）
                              </option>
                            </select>
                          </div>
                          {trig.effect !== 'SPAWN' ? (
                            <div>
                              触发前姿态
                              <select
                                aria-label="待命姿态"
                                value={trig.wait_mode}
                                onChange={(e) =>
                                  patchTriggerFor(0, { wait_mode: e.target.value as VirtualSceneCircleTriggerConfig['wait_mode'] })
                                }
                              >
                                <option value="CRUISE">巡航待命</option>
                                <option value="STATIC">原地静止</option>
                              </select>
                            </div>
                          ) : (
                            <div>
                              生成锚点
                              <select
                                aria-label="生成锚点"
                                value={trig.spawn_frame}
                                onChange={(e) =>
                                  patchTriggerFor(0, { spawn_frame: e.target.value as VirtualSceneCircleTriggerConfig['spawn_frame'] })
                                }
                              >
                                <option value="SCENE_START_EGO">场景起点自车系</option>
                                <option value="TRIGGER_EGO">触发瞬间自车系</option>
                              </select>
                            </div>
                          )}
                        </div>
                      )}

                      {idx > 0 && trig && !isSimplePrev && (
                        <label className="interrupt">
                          <input
                            type="checkbox"
                            checked={!!trig.interrupt_prev}
                            onChange={(e) => patchTriggerFor(idx, { interrupt_prev: e.target.checked })}
                          />
                          <span>满足条件立即打断上一段（overwrite）</span>
                        </label>
                      )}

                      <div className="cmb-semantic-line" title="规则语义自动翻译">
                        {semanticText}
                      </div>

                      <div className="motion">
                        <div className="cmb-block-head">
                          <span className="cmb-step-tag do">DO</span>
                          <strong>执行什么动作</strong>
                        </div>

                        <div className="pair">
                          <b>动作类型</b>
                          <select
                            aria-label="执行动作"
                            value={action.motion}
                            onChange={(e) => changeMotionFor(idx, e.target.value as VirtualMotion)}
                          >
                            {MOTION_OPTIONS.map((m) => (
                              <option key={m.value} value={m.value}>
                                {MOTION_SHORT_NAMES[m.value] || m.label.split('（')[0]}
                              </option>
                            ))}
                          </select>
                        </div>

                        {isCut && (
                          <div className="sides">
                            <div>
                              <span className="cmb-label-row">
                                目标横向 y
                                <span className="cmb-y-presets">
                                  <button
                                    type="button"
                                    className="cmb-zero-btn"
                                    title={`左邻道中心 (+${laneW} m)`}
                                    onClick={() => onPatchAction(index, idx, { target_y_m: laneW })}
                                  >
                                    左邻
                                  </button>
                                  <button
                                    type="button"
                                    className="cmb-zero-btn"
                                    title="自车道中心 (0 m)"
                                    onClick={() => onPatchAction(index, idx, { target_y_m: 0 })}
                                  >
                                    本道
                                  </button>
                                  <button
                                    type="button"
                                    className="cmb-zero-btn"
                                    title={`右邻道中心 (-${laneW} m)`}
                                    onClick={() => onPatchAction(index, idx, { target_y_m: -laneW })}
                                  >
                                    右邻
                                  </button>
                                </span>
                              </span>
                              <NumUnit
                                label="目标横向位置"
                                value={action.target_y_m}
                                unit="m"
                                min={-30}
                                max={30}
                                onChange={(v) => onPatchAction(index, idx, { target_y_m: v })}
                              />
                            </div>
                            <div>
                              动作时长
                              <NumUnit
                                label="动作时长"
                                value={action.duration_sec}
                                unit="s"
                                min={0.1}
                                onChange={(v) => onPatchAction(index, idx, { duration_sec: v })}
                              />
                            </div>
                          </div>
                        )}

                        {isSpeedMotion && (
                          <div className="sides">
                            <div>
                              速度模式
                              <select
                                aria-label="速度模式"
                                value={action.speed_mode}
                                onChange={(e) =>
                                  onPatchAction(index, idx, {
                                    has_speed: true,
                                    speed_mode: e.target.value as VirtualSceneActionConfig['speed_mode'],
                                  })
                                }
                              >
                                <option value="ABSOLUTE">绝对车速</option>
                                <option value="EGO_PLUS_DELTA">相对自车差值</option>
                              </select>
                            </div>
                            <div>
                              {action.speed_mode === 'ABSOLUTE' ? (
                                <>
                                  <span className="cmb-label-row">
                                    目标车速 <small>{round2(action.absolute_mps)} m/s</small>
                                  </span>
                                  <NumUnit
                                    label="绝对车速"
                                    value={round2(action.absolute_mps * 3.6)}
                                    unit="km/h"
                                    min={0}
                                    max={160}
                                    step={1}
                                    onChange={(kph) =>
                                      onPatchAction(index, idx, { has_speed: true, absolute_mps: Number((kph / 3.6).toFixed(3)) })
                                    }
                                  />
                                </>
                              ) : (
                                <>
                                  相对差值
                                  <NumUnit
                                    label="相对速度差值"
                                    value={action.delta_mps}
                                    unit="m/s"
                                    min={-40}
                                    max={40}
                                    onChange={(v) => onPatchAction(index, idx, { has_speed: true, delta_mps: v })}
                                  />
                                </>
                              )}
                            </div>
                            <div>
                              动作时长
                              <NumUnit
                                label="动作时长"
                                value={action.duration_sec}
                                unit="s"
                                min={0.1}
                                onChange={(v) => onPatchAction(index, idx, { duration_sec: v })}
                              />
                            </div>
                          </div>
                        )}

                        {(isAccel || isDecel) && (
                          <div className="sides">
                            <div>
                              {isAccel ? '加速度' : '减速度'}
                              <NumUnit
                                label={isAccel ? '加速度' : '减速度'}
                                value={isAccel ? action.accel_mps2 : action.decelerate_mps2}
                                unit="m/s²"
                                min={0.1}
                                max={12}
                                onChange={(v) =>
                                  onPatchAction(index, idx, isAccel ? { accel_mps2: v } : { decelerate_mps2: v })
                                }
                              />
                            </div>
                            <div>
                              动作时长
                              <NumUnit
                                label="动作时长"
                                value={action.duration_sec}
                                unit="s"
                                min={0.1}
                                onChange={(v) => onPatchAction(index, idx, { duration_sec: v })}
                              />
                            </div>
                            <div className="cmb-span2">
                              <label className="interrupt" style={{ marginTop: 2 }}>
                                <input
                                  type="checkbox"
                                  checked={!!action.has_target_speed}
                                  onChange={(e) => onPatchAction(index, idx, { has_target_speed: e.target.checked })}
                                />
                                <span>
                                  限定目标车速
                                  {action.has_target_speed && (
                                    <small style={{ marginLeft: 6, color: '#64748b' }}>
                                      ({round2(action.target_speed_mps)} m/s)
                                    </small>
                                  )}
                                </span>
                              </label>
                              {action.has_target_speed && (
                                <div style={{ marginTop: 4, maxWidth: 150 }}>
                                  <NumUnit
                                    label="目标车速"
                                    value={round2(action.target_speed_mps * 3.6)}
                                    unit="km/h"
                                    min={0}
                                    max={160}
                                    step={1}
                                    onChange={(kph) =>
                                      onPatchAction(index, idx, { target_speed_mps: Number((kph / 3.6).toFixed(3)) })
                                    }
                                  />
                                </div>
                              )}
                            </div>
                          </div>
                        )}

                        {isMoveTo && (
                          <div className="sides">
                            <div>
                              目标 x (前)
                              <NumUnit label="目标 x" value={action.target_x_m} unit="m" onChange={(v) => onPatchAction(index, idx, { target_x_m: v })} />
                            </div>
                            <div>
                              目标 y (左)
                              <NumUnit label="目标 y" value={action.target_y_m} unit="m" onChange={(v) => onPatchAction(index, idx, { target_y_m: v })} />
                            </div>
                            <div>
                              动作时长
                              <NumUnit label="动作时长" value={action.duration_sec} unit="s" min={0.1} onChange={(v) => onPatchAction(index, idx, { duration_sec: v })} />
                            </div>
                          </div>
                        )}

                        {action.motion === 'STATIC_WORLD' && (
                          <div className="sides">
                            <div>
                              静止时长
                              <NumUnit label="静止时长" value={action.duration_sec} unit="s" min={0.1} onChange={(v) => onPatchAction(index, idx, { duration_sec: v })} />
                            </div>
                          </div>
                        )}
                      </div>

                      <div className="ending">
                        <button
                          type="button"
                          className="toggle"
                          aria-expanded={showExtra}
                          onClick={() => setExtraOpenIdx(showExtra ? null : idx)}
                        >
                          <i />
                          高级参数
                        </button>
                        <button
                          type="button"
                          className="locate"
                          disabled={startT == null}
                          onClick={() => locateSegment(idx)}
                        >
                          定位起点 ↗
                        </button>
                      </div>

                      {showExtra && (
                        <div className="cmb-extra-box">
                          <label className="pair">
                            <span>事件名称</span>
                            <input
                              aria-label="事件名称"
                              maxLength={80}
                              value={action.name || ''}
                              placeholder={actionTitle(action, idx)}
                              onChange={(e) => onPatchAction(index, idx, { name: e.target.value })}
                            />
                          </label>
                          <div className="pair">
                            <span>参考坐标系</span>
                            <select
                              aria-label="坐标系"
                              value={action.frame}
                              onChange={(e) =>
                                onPatchAction(index, idx, { frame: e.target.value as VirtualSceneActionConfig['frame'] })
                              }
                            >
                              {FRAME_OPTIONS.map((f) => (
                                <option key={f.value} value={f.value}>
                                  {f.label}
                                </option>
                              ))}
                            </select>
                          </div>
                          {idx === 0 && trig && cond !== 'TIME' && (
                            <label className="interrupt" style={{ marginTop: 0 }}>
                              <input
                                type="checkbox"
                                checked={!!trig.repeat}
                                onChange={(e) => patchTriggerFor(0, { repeat: e.target.checked })}
                              />
                              <span>动作线结束后重新等待触发（repeat）</span>
                            </label>
                          )}
                          <div className="management">
                            <button type="button" onClick={() => duplicateSegment(idx)}>
                              复制到末尾
                            </button>
                            <button
                              type="button"
                              disabled={actions.length <= 1}
                              onClick={() => {
                                onRemoveAction(index, idx);
                                setExpandedEventIndex(Math.max(0, idx - 1));
                              }}
                            >
                              删除此段
                            </button>
                          </div>
                        </div>
                      )}
                    </div>
                  )}
                </div>
              );
            })}
          </div>
        </div>
      )}

      {/* ================= TAB 2: 目标初态 ================= */}
      {rightTab === 'props' && (
        <div className="cmb-pane evlist cmb-props-pane">
          <div className="cmb-prop-group">
            <div className="cmb-prop-title">目标身份与类型</div>
            <div className="pair">
              <b>通道来源</b>
              <select
                aria-label="来源"
                value={object.kind}
                onChange={(e) => onPatch(index, patchForKind(e.target.value as VirtualSceneObjectConfig['kind']))}
              >
                <option value="PREDICTION">障碍物 Prediction</option>
                {object.kind === 'OCC' && <option value="OCC">占用 OCC</option>}
              </select>
            </div>
            <div className="sides">
              <div>
                主类型
                <select
                  aria-label="类型"
                  value={object.type}
                  onChange={(e) => onPatch(index, patchForPerceptionType(Number(e.target.value)))}
                >
                  {typeOpts.map((o) => (
                    <option key={o.value} value={o.value}>
                      {o.label}
                    </option>
                  ))}
                </select>
              </div>
              <div>
                子类型
                <select
                  aria-label="子类型"
                  value={object.sub_type}
                  onChange={(e) => onPatch(index, patchForPerceptionSubType(Number(e.target.value)))}
                >
                  {subTypeOpts.map((o) => (
                    <option key={o.value} value={o.value}>
                      {o.label}
                    </option>
                  ))}
                </select>
              </div>
            </div>
          </div>

          <div className="cmb-prop-group">
            <div className="cmb-prop-title">出生位置与初速</div>
            <div className="sides">
              <div>
                出生 x (前)
                <NumUnit label="出生 x" value={object.x_m} unit="m" onChange={(v) => onPatch(index, { x_m: v })} />
              </div>
              <div>
                出生 y (左)
                <NumUnit label="出生 y" value={object.y_m} unit="m" min={-30} max={30} onChange={(v) => onPatch(index, { y_m: v })} />
              </div>
              <div>
                航向角偏移
                <NumUnit
                  label="航向角"
                  value={round2((object.heading_offset_rad * 180) / Math.PI)}
                  unit="°"
                  min={-180}
                  max={180}
                  step={1}
                  onChange={(deg) => onPatch(index, { heading_offset_rad: (deg * Math.PI) / 180 })}
                />
              </div>
              <div>
                <span className="cmb-label-row">
                  初始车速 <small>{round2(object.absolute_mps)} m/s</small>
                </span>
                <NumUnit
                  label="初始车速"
                  value={round2(object.absolute_mps * 3.6)}
                  unit="km/h"
                  min={0}
                  max={160}
                  step={1}
                  onChange={(kph) =>
                    onPatch(index, { speed_mode: 'ABSOLUTE', absolute_mps: Number((kph / 3.6).toFixed(3)) })
                  }
                />
              </div>
            </div>
          </div>

          <div className="cmb-prop-group">
            <div className="cmb-prop-title">车身尺寸与存活</div>
            <div className="cmb-triple">
              <div>
                长 L
                <NumUnit label="长" value={object.length} unit="m" min={0.2} max={30} onChange={(v) => onPatch(index, { length: v })} />
              </div>
              <div>
                宽 W
                <NumUnit label="宽" value={object.width} unit="m" min={0.2} max={10} onChange={(v) => onPatch(index, { width: v })} />
              </div>
              <div>
                高 H
                <NumUnit label="高" value={object.height} unit="m" min={0.2} max={10} onChange={(v) => onPatch(index, { height: v })} />
              </div>
            </div>
            <div className="sides">
              <div>
                存活时长
                <NumUnit
                  label="存活时长"
                  value={object.lifetime_sec}
                  unit="s"
                  min={1}
                  max={600}
                  step={1}
                  onChange={(v) => onPatch(index, { lifetime_sec: v })}
                />
              </div>
              <div>
                静态标记
                <select
                  aria-label="静态标记"
                  value={object.is_static_mode}
                  onChange={(e) => onPatch(index, { is_static_mode: e.target.value as VirtualStaticMode })}
                >
                  <option value="auto">自动</option>
                  <option value="dynamic">动态目标</option>
                  <option value="static">静态障碍</option>
                </select>
              </div>
            </div>
          </div>

          <div className="cmb-prop-group">
            <div className="cmb-prop-title">
              感知位域 · fusion_state = {object.fusion_state} ({fusionStateLabel(object.fusion_state)})
            </div>
            <div className="cmb-bits-grid">
              {FUSION_STATE_BITS.map((b) => {
                const checked = (object.fusion_state & b.bit) !== 0;
                return (
                  <label key={b.bit} className="cmb-bit-chip">
                    <input
                      type="checkbox"
                      checked={checked}
                      onChange={(e) => {
                        const next = e.target.checked
                          ? object.fusion_state | b.bit
                          : object.fusion_state & ~b.bit;
                        onPatch(index, { fusion_state: clampFusionState(next) });
                      }}
                    />
                    <span>{b.label}</span>
                  </label>
                );
              })}
            </div>
            <div className="pair" style={{ marginTop: 6 }}>
              <b>调试标记</b>
              <select
                aria-label="is_debug_obstacle"
                value={object.is_debug_obstacle}
                onChange={(e) => onPatch(index, { is_debug_obstacle: Number(e.target.value) })}
              >
                {DEBUG_OBSTACLE_OPTIONS.map((opt) => (
                  <option key={opt.value} value={opt.value}>
                    {opt.label}
                  </option>
                ))}
              </select>
            </div>
          </div>

          <div className="cmb-prop-danger">
            <button type="button" onClick={() => onRemove(index)}>
              删除目标 #{object.id}
            </button>
          </div>
        </div>
      )}

      {/* ================= TAB 3: 实跑核对 ================= */}
      {rightTab === 'verify' && (
        <div className="cmb-pane cmb-verify-pane">
          {!trial ? (
            <div className="cmb-verify-empty">
              <strong>尚无真实 PNC 试运行记录</strong>
              <p>点击下方按钮或画布顶栏「▷ PNC 闭环试运行」执行独立冷启动闭环，跑完将自动核对每段事件是否按要求触发。</p>
              <button
                type="button"
                className="cmb-primary-btn"
                disabled={!setup || templateBlocked || trialBusy || isRunning}
                onClick={() => setup && void startTrial(setup)}
              >
                {isRunning ? '试运行执行中…' : '▷ 立即启动 PNC 闭环试运行'}
              </button>
            </div>
          ) : (
            <>
              {stale && (
                <div className="cmb-stale-banner" role="status">
                  <div>
                    <b>编排参数已改动 · 核对已过期</b>
                    <span>下方数据仍来自上次 run {trial.run_id}，建议重新试运行复核。</span>
                  </div>
                  <button
                    type="button"
                    disabled={!setup || templateBlocked || trialBusy || isRunning}
                    onClick={() => setup && void startTrial(setup)}
                  >
                    {isRunning ? '运行中…' : '重新试跑'}
                  </button>
                </div>
              )}

              <div className={`cmb-verify-hero ${overlay?.valid ? 'ok' : 'err'}`}>
                <div className="cmb-hero-top">
                  <strong>
                    {trial.valid
                      ? `目标 #${object.id} · ${trial.segments.length}/${trial.segments.length} 段执行`
                      : `目标 #${object.id} · ${check?.observed===false?"未检出轨迹":trial.untriggered+" 段未触发"}`}
                  </strong>
                  <span className="cmb-run-tag">run {trial.run_id}</span>
                </div>
                {overlay?.object_checks && overlay.object_checks.length > 0 && (
                  <div className="cmb-verify-obj-chips" role="group" aria-label="切换查看各目标实跑核对">
                    {overlay.object_checks.map((c, ci) => {
                      const active = c.object_id === object.id;
                      const dotColor = TARGET_COLORS[ci % TARGET_COLORS.length];
                      return (
                        <button
                          type="button"
                          key={c.object_id}
                          className={`cmb-vobj-chip ${active ? 'is-active' : ''} ${c.valid ? 'ok' : 'err'}`}
                          onClick={() => onSelectObject?.(c.object_id)}
                        >
                          <i style={{ background: dotColor }} />
                          <span>#{c.object_id}</span>
                          <b>{c.observed ? `${c.segments.length - c.untriggered}/${c.segments.length}` : '缺轨迹'}</b>
                        </button>
                      );
                    })}
                  </div>
                )}
                {overlay?.lead_checks && overlay.lead_checks.length > 0 && (
                  <div className="cmb-verify-lead-list">
                    {overlay.lead_checks.map((a) => (
                      <span key={'lead' + a.index}>
                        {a.valid ? '✓' : '✕'} 领航动作 {a.index + 1} · {a.reason}
                      </span>
                    ))}
                  </div>
                )}
                <div className="cmb-hero-subrow">
                  <small>{trial.source_label}</small>
                  <button
                    type="button"
                    className="cmb-replay-link"
                    onClick={() =>
                      openReplayModal({
                        runId: trial.full_run_id,
                        sceneId: scene.id,
                        leadGapM: setup?.environment.lead_enabled ? setup.environment.lead_gap_m : 0,
                        title: `#${scene.id} · run ${trial.run_id}`,
                      })
                    }
                  >
                    独立画面回放 ↗
                  </button>
                </div>
                <div className="cmb-kpi-grid">
                  <div>
                    <span>实跑触发</span>
                    <b>{trial.trigger_t != null ? `${trial.trigger_t.toFixed(2)} s` : '无相对触发'}</b>
                  </div>
                  <div>
                    <span>最小净距</span>
                    <b>{trial.min_gap.gap.toFixed(1)} m</b>
                  </div>
                  <div>
                    <span>PNC 最低速</span>
                    <b>{trial.min_ego_kph.v.toFixed(1)} km/h</b>
                  </div>
                </div>
              </div>

              {overlay?.planning_stats?.latency_ms && (
                <div className="cmb-timing-card" aria-label="Planning 耗时与输出时效观测">
                  <div className="cmb-timing-head">
                    <strong>Planning 时效观测（事实记录）</strong>
                    <span>{overlay.planning_stats.frames} 帧</span>
                  </div>
                  <div className="cmb-timing-grid">
                    <div>
                      <span>单帧耗时（均值 / P95 / 最大）</span>
                      <b>
                        {overlay.planning_stats.latency_ms.mean} / {overlay.planning_stats.latency_ms.p95} /{' '}
                        {overlay.planning_stats.latency_ms.max} ms
                      </b>
                      <small>&gt;100ms 帧数：{overlay.planning_stats.latency_ms.over_100ms}</small>
                    </div>
                    {overlay.planning_stats.publish_gap_ms && (
                      <div>
                        <span>发布间隔（均值 / P95 / 最大）</span>
                        <b>
                          {overlay.planning_stats.publish_gap_ms.mean} / {overlay.planning_stats.publish_gap_ms.p95} /{' '}
                          {overlay.planning_stats.publish_gap_ms.max} ms
                        </b>
                        <small>
                          &gt;150ms：{overlay.planning_stats.publish_gap_ms.over_150ms} · 时间戳
                          {overlay.planning_stats.publish_gap_ms.monotonic_ok ? '单调' : '存在回退'}
                        </small>
                      </div>
                    )}
                  </div>
                  <div className="cmb-timing-foot">
                    降级帧：{overlay.planning_stats.fallback_frames} · EStop 帧：{overlay.planning_stats.estop_frames}
                  </div>
                </div>
              )}

              {trial.diag && !stale && (
                <div className="cmb-diag-card" role="alert">
                  <div className="cmb-diag-title">未触发自动诊断</div>
                  <p>{trial.diag.summary}</p>
                  <small>{trial.diag.suggestion}</small>
                  <button
                    type="button"
                    className="cmb-diag-jump"
                    onClick={() => jumpToRule(trial.diag!.eventIndex, trial.diag!.ruleIndex, trial.diag!.objectId ?? object.id)}
                  >
                    定位并修改此条件 →
                  </button>
                </div>
              )}

              <div className="cmb-seg-verify-list">
                {trial.segments.map((seg) => {
                  const estStart = clipStart(seg.index);
                  return (
                    <div key={seg.index} className={`cmb-seg-card ${seg.status}`}>
                      <div className="cmb-seg-top">
                        <strong>
                          {seg.index + 1}. {seg.name}
                        </strong>
                        <span className={`cmb-seg-badge ${seg.status}`}>
                          {seg.status === 'done' ? '✓ 已命中' : seg.status === 'interrupted' ? '⚡ 已打断' : '✕ 未触发'}
                        </span>
                      </div>
                      <div className="cmb-seg-meta">
                        <span>
                          预估 {estStart != null ? `${estStart.toFixed(2)} s` : '待定'} → 实跑{' '}
                          <b>{seg.real_t != null ? `${seg.real_t.toFixed(2)} s` : '未触发'}</b>
                        </span>
                        {seg.real_t != null && (
                          <button type="button" className="cmb-jump-frame" onClick={() => onSeek(seg.real_t!)}>
                            跳至实跑帧 ↗
                          </button>
                        )}
                      </div>
                      {seg.trig_gap != null && (
                        <div className="cmb-seg-metrics">
                          <span>触发净距 {seg.trig_gap.toFixed(2)} m</span>
                          <span>横向 {seg.trig_y.toFixed(2)} m</span>
                          {seg.trig_dv != null && <span>Δv {seg.trig_dv.toFixed(2)} m/s</span>}
                        </div>
                      )}
                      <p className="cmb-seg-note">{seg.note}</p>
                      {seg.diag && <div className="cmb-seg-err">{seg.diag}</div>}
                    </div>
                  );
                })}
              </div>

              <p className="cmb-redline-note">
                边界声明：实跑核对仅证明场景触发条件与障碍物输入是否按 FMEA 要求演到位；算法表现 PASS / FAIL 由需求方与算法团队结合 ebag 评定。
              </p>
            </>
          )}
        </div>
      )}
    </div>
  );
}
