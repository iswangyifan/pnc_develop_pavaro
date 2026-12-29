import { useEffect, useLayoutEffect, useMemo, useRef, useState, type ReactNode } from "react";
import { createPortal } from "react-dom";

import {
  remapSceneEvents,
  deriveNeighborControl,
  DEBUG_OBSTACLE_OPTIONS,
  FUSION_STATE_BITS,
  FUSION_STATE_MAX,
  FRAME_OPTIONS,
  MOTION_OPTIONS,
  VirtualSceneActionConfig,
  VirtualSceneConfig,
  VirtualSceneLibraryConfig,
  VirtualSceneObjectConfig,
  VirtualSceneCircleTriggerConfig,
  VirtualStaticMode,
  addLibraryCategory,
  casesInCategory,
  clampFusionState,
  circleTriggerDefaults,
  relativeConditionDefaults,
  validateRelativeTriggers,
  type RelativeCondition,
  stopDefaults,
  type VirtualSceneStopConfig,
  createNextAction,
  createVirtualScene,
  createVirtualSceneObject,
  duplicateCaseIdGroups,
  formatDuplicateCaseIdMessage,
  caseSceneLabel,
  libraryCategories,
  nextVirtualSceneId,
  loadVirtualSceneLibrary,
  moveCaseToCategory,
  acceptPbTxtDraft,
  isPbTxtToken,
  normalizePbTxtToken,
  objectActions,
  usesSpeedOverride,
  objectDefaults,
  patchForKind,
  patchForPerceptionSubType,
  patchForPerceptionType,
  removeLibraryCategory,
  saveVirtualSceneLibrary,
  sceneCategory,
  sceneDurationSec,
  simulateVirtualScene,
  subTypeOptionsForKind,
  typeOptionsForKind,
  virtualObjectPathInVehicle,
  VIRTUAL_SCENE_LIBRARY_RELATIVE_PATH,
  fetchVirtualSceneLibraryPath,
  fetchVirtualSceneLibraryText,
  parseVirtualSceneLibraryPbTxt,
  virtualSceneLibraryToPbTxt,
  virtualSceneToPbTxt,
  withActions,
  withNamedOption,
} from "./virtualSceneLibrary";
import { fusionStateLabel } from "./rawObjectFields";
import {
  buildRoadLayout,
  clampPreviewZoom,
  padViewExtentToAspect,
  previewSceneryInVehicle,
  roadDefaults,
  viewExtentCenter,
  zoomViewExtent,
} from "./virtualSceneScenery";

const EGO_SPEED_STORAGE_KEY = "sg-virtual-scene-ego-speed";
const EGO_LENGTH_M = 8;
const EGO_WIDTH_M = 2.55;
const EGO_REAR_OVERHANG_M = 1.2;
const NEW_CATEGORY_VALUE = "__new_category__";

function loadEgoSpeed(): number {
  if (typeof window === "undefined") {
    return 10;
  }
  try {
    const raw = window.localStorage.getItem(EGO_SPEED_STORAGE_KEY);
    const value = raw == null ? 10 : Number(raw);
    return Number.isFinite(value) ? Math.max(0, value) : 10;
  } catch {
    return 10;
  }
}

function saveEgoSpeed(value: number): void {
  if (typeof window === "undefined") {
    return;
  }
  try {
    window.localStorage.setItem(EGO_SPEED_STORAGE_KEY, String(value));
  } catch {
    // 隐私模式或受限沙箱下跳过持久化
  }
}

function updateScenario(
  library: VirtualSceneLibraryConfig,
  scenarioId: number,
  next: VirtualSceneConfig,
): VirtualSceneLibraryConfig {
  return {
    ...library,
    scenarios: library.scenarios.map((scene) =>
      scene.id === scenarioId ? next : scene,
    ),
  };
}

function SelectField({
  label,
  value,
  options,
  onChange,
}: {
  label: string;
  value: string | number;
  options: Array<{ value: string | number; label: string; disabled?: boolean }>;
  onChange: (value: string) => void;
}): JSX.Element {
  return (
    <label className="virtual-scene-field">
      <span>{label}</span>
      <select value={String(value)} onChange={(event) => onChange(event.target.value)}>
        {options.map((option) => (
          <option key={String(option.value)} value={String(option.value)} disabled={option.disabled}>
            {option.label}
          </option>
        ))}
      </select>
    </label>
  );
}

function ActionMotionFields({
  action,
  onPatch,
}: {
  action: VirtualSceneActionConfig;
  onPatch: (patch: Partial<VirtualSceneActionConfig>) => void;
}): JSX.Element {
  const duration = (
    <NumberField
      label="时长 (s)"
      value={action.duration_sec}
      step={0.1}
      onChange={(value) => onPatch({ duration_sec: value })}
    />
  );
  if (action.motion === "MOVE_TO") {
    return (
      <div className="virtual-scene-size-row">
        <NumberField
          label="目标 x 前 (m)"
          value={action.target_x_m}
          onChange={(value) => onPatch({ target_x_m: value })}
        />
        <NumberField
          label="目标 y 左 (m)"
          value={action.target_y_m}
          onChange={(value) => onPatch({ target_y_m: value })}
        />
        {duration}
      </div>
    );
  }
  if (action.motion === "CUT_IN" || action.motion === "CUT_OUT") {
    return (
      <div className="virtual-scene-size-row">
        <NumberField
          label="目标 y 左 (m)"
          value={action.target_y_m}
          onChange={(value) => onPatch({ target_y_m: value })}
        />
        {duration}
      </div>
    );
  }
  if (
    action.motion === "ACCELERATE" ||
    action.motion === "BRAKE" ||
    action.motion === "DECELERATE"
  ) {
    const accel = action.motion === "ACCELERATE";
    return (
      <div className="virtual-scene-size-row">
        <NumberField
          label={accel ? "加速度 (m/s²)" : "减速度 (m/s²)"}
          value={accel ? action.accel_mps2 : action.decelerate_mps2}
          onChange={(value) =>
            onPatch(accel ? { accel_mps2: value } : { decelerate_mps2: value })
          }
        />
        <label className="virtual-scene-field">
          <span>限定目标速度</span>
          <input
            type="checkbox"
            checked={!!action.has_target_speed}
            onChange={(event) =>
              onPatch({ has_target_speed: event.target.checked })
            }
          />
        </label>
        {action.has_target_speed && (
          <NumberField
            label="目标速度 (m/s)"
            value={action.target_speed_mps}
            onChange={(value) => onPatch({ target_speed_mps: value })}
          />
        )}
        {duration}
      </div>
    );
  }
  if (usesSpeedOverride(action.motion)) {
    return (
      <div className="virtual-scene-size-row">
        <SelectField
          label="速度模式"
          value={action.speed_mode}
          options={[
            { value: "ABSOLUTE", label: "绝对速度" },
            { value: "EGO_PLUS_DELTA", label: "自车速+差值" },
          ]}
          onChange={(value) =>
            onPatch({
              speed_mode: value as VirtualSceneActionConfig["speed_mode"],
            })
          }
        />
        <NumberField
          label={
            action.speed_mode === "ABSOLUTE" ? "绝对速度 (m/s)" : "差值 (m/s)"
          }
          value={
            action.speed_mode === "ABSOLUTE"
              ? action.absolute_mps
              : action.delta_mps
          }
          onChange={(value) =>
            onPatch(
              action.speed_mode === "ABSOLUTE"
                ? { absolute_mps: value }
                : { delta_mps: value },
            )
          }
        />
        {duration}
      </div>
    );
  }
  return duration;
}

function headingDeg(rad: number): number {
  return Number(((rad * 180) / Math.PI).toFixed(2));
}

function parseNumberDraft(text: string): number | null {
  const trimmed = text.trim();
  if (
    trimmed === "" ||
    trimmed === "-" ||
    trimmed === "+" ||
    trimmed === "." ||
    trimmed === "-." ||
    trimmed === "+."
  ) {
    return null;
  }
  const parsed = Number(trimmed);
  return Number.isFinite(parsed) ? parsed : null;
}

function DraftNumberInput({
  value,
  step,
  min,
  max,
  onChange,
}: {
  value: number;
  step?: number;
  min?: number;
  max?: number;
  onChange: (value: number) => void;
}): JSX.Element {
  const [editing, setEditing] = useState(false);
  const [draft, setDraft] = useState("");
  const display = editing
    ? draft
    : Number.isFinite(value)
      ? String(value)
      : "";
  return (
    <input
      type="text"
      size={1}
      inputMode="decimal"
      step={step}
      min={min}
      max={max}
      autoComplete="off"
      spellCheck={false}
      value={display}
      onFocus={(event) => {
        const text = Number.isFinite(value) ? String(value) : "";
        setEditing(true);
        setDraft(text);
        event.target.select();
      }}
      onChange={(event) => {
        const text = event.target.value;
        const parsed = parseNumberDraft(text);
        if (parsed == null) {
          setDraft(text);
          return;
        }
        onChange(parsed);
        const collapsed =
          /^-?0\d/.test(text) && !text.includes(".") ? String(parsed) : text;
        setDraft(collapsed);
      }}
      onBlur={() => {
        setEditing(false);
        setDraft("");
      }}
    />
  );
}

function NumberField({
  label,
  value,
  step,
  min,
  max,
  onChange,
}: {
  label: string;
  value: number;
  step?: number;
  min?: number;
  max?: number;
  onChange: (value: number) => void;
}): JSX.Element {
  return (
    <label className="virtual-scene-field">
      <span>{label}</span>
      <DraftNumberInput
        value={value}
        step={step}
        min={min}
        max={max}
        onChange={onChange}
      />
    </label>
  );
}

function setTriggerKind(trigger: VirtualSceneCircleTriggerConfig, value: string) {
  const condition = value as VirtualSceneCircleTriggerConfig["condition"];
  const relative = trigger.relative ?? [];
  return circleTriggerDefaults({
    ...trigger,
    condition,
    relative: condition === "RELATIVE" && !relative.length ? [relativeConditionDefaults()] : relative,
    repeat: condition === "TIME" ? false : trigger.repeat,
  });
}

const relativeMetrics = [
  { value: "LONGITUDINAL_GAP", label: "纵向净距" },
  { value: "LATERAL_DISTANCE", label: "横向中心距" },
  { value: "RELATIVE_SPEED", label: "相对速度" },
  { value: "TTC", label: "纵向 TTC" },
  { value: "THW", label: "车头时距 THW" },
];

function RelativeTriggerFields({
  trigger,
  onChange,
}: {
  trigger: VirtualSceneCircleTriggerConfig;
  onChange: (trigger: VirtualSceneCircleTriggerConfig) => void;
}): JSX.Element {
  const rows = trigger.relative ?? [];
  const relativeOnly = trigger.condition === "RELATIVE";
  const count = rows.length + (relativeOnly ? 0 : 1);
  const patch = (values: Partial<VirtualSceneCircleTriggerConfig>) =>
    onChange(circleTriggerDefaults({ ...trigger, ...values }));
  const update = (index: number, condition: RelativeCondition) =>
    patch({ relative: rows.map((row, i) => i === index ? condition : row) });
  if (trigger.effect === "SPAWN") {
    return <p className="virtual-scene-hint">延迟生成前目标不存在，切换到「启动动作线」后才能添加相对条件。</p>;
  }
  return (
    <div className="sb-relative">
      {count > 1 && (
        <SelectField
          label={relativeOnly ? "组合方式" : "组合方式（含上方主条件）"}
          value={trigger.match_any ? "any" : "all"}
          options={[
            { value: "all", label: "同帧全部满足 (AND)" },
            { value: "any", label: "满足任一项 (OR)" },
          ]}
          onChange={(value) => patch({ match_any: value === "any" })}
        />
      )}
      {rows.map((row, i) => {
        const speed = row.metric === "RELATIVE_SPEED";
        const lateral = row.metric === "LATERAL_DISTANCE";
        const unit = speed ? "m/s" : row.metric === "TTC" || row.metric === "THW" ? "s" : "m";
        return (
          <div className={speed ? "sb-relative-row speed" : "sb-relative-row"} key={i} role="group" aria-label={`相对自车条件 ${i+1}`}>
            <SelectField
              label={`指标 ${i+1}`}
              value={row.metric}
              options={relativeMetrics}
              onChange={(value) => update(i, relativeConditionDefaults(value as RelativeCondition["metric"]))}
            />
            {!speed && (
              <SelectField
                label="目标方向"
                value={row.direction}
                options={lateral
                  ? [{ value: "LEFT", label: "左侧" }, { value: "RIGHT", label: "右侧" }]
                  : [{ value: "FRONT", label: "前方" }, { value: "REAR", label: "后方" }]}
                onChange={(value) => update(i, { ...row, direction: value as RelativeCondition["direction"] })}
              />
            )}
            <SelectField
              label="比较"
              value={row.op}
              options={[{ value: "LTE", label: "≤" }, { value: "GTE", label: "≥" }]}
              onChange={(value) => update(i, { ...row, op: value as RelativeCondition["op"] })}
            />
            <NumberField
              label={`阈值 (${unit})`}
              value={row.value}
              step={0.1}
              min={speed ? undefined : 0}
              onChange={(value) => update(i, { ...row, value: speed ? value : Math.max(0, value) })}
            />
            <button type="button" aria-label={`移除相对条件 ${i+1}`}
              disabled={count === 1}
              title={count === 1 ? "相对触发至少保留一项，可更换触发方式或关闭触发" : "移除该条件"}
              onClick={() => patch({ relative: rows.filter((_, j) => j !== i), match_any: count > 2 && !!trigger.match_any })}>
              移除
            </button>
          </div>
        );
      })}
      <button type="button" onClick={() => patch({ relative: [...rows, relativeConditionDefaults()] })}>
        + 添加相对条件
      </button>
      {rows.length > 0 && <p className="virtual-scene-hint">
        相对自车实时判断。
        {rows.some(row => row.metric === "LONGITUDINAL_GAP" || row.metric === "TTC" || row.metric === "THW") &&
          "净距取牵引车与目标车框沿自车前向的间隔，不含挂车。"}
        {rows.some(row => row.metric === "RELATIVE_SPEED") && "相对速度为目标前向分量减自车速度。"}
        {rows.some(row => row.metric === "TTC") && "TTC 仅在相互接近时有效。"}
        {rows.some(row => row.metric === "THW") && "THW 取净距除以后车前向速度，速度非正时不触发。"}
      </p>}
    </div>
  );
}

function FusionStateField({
  value,
  onChange,
}: {
  value: number;
  onChange: (value: number) => void;
}): JSX.Element {
  const fusion = clampFusionState(value);
  return (
    <div className="virtual-scene-field virtual-scene-fusion">
      <span>
        fusion_state {fusion} · {fusionStateLabel(fusion)}
      </span>
      <DraftNumberInput
        value={fusion}
        min={0}
        max={FUSION_STATE_MAX}
        step={1}
        onChange={(next) => onChange(clampFusionState(next))}
      />
      <div className="virtual-scene-fusion-bits">
        {FUSION_STATE_BITS.map((item) => {
          const checked = (fusion & item.bit) !== 0;
          return (
            <label key={item.bit} className="virtual-scene-fusion-bit">
              <input
                type="checkbox"
                checked={checked}
                onChange={() =>
                  onChange(
                    clampFusionState(
                      checked ? fusion & ~item.bit : fusion | item.bit,
                    ),
                  )
                }
              />
              {item.bit} {item.label}
            </label>
          );
        })}
      </div>
    </div>
  );
}

function orientedBoxPoints(
  x: number,
  y: number,
  heading: number,
  length: number,
  width: number,
): string {
  const hx = 0.5 * length;
  const hy = 0.5 * width;
  const cos = Math.cos(heading);
  const sin = Math.sin(heading);
  const corners = [
    { dx: hx, dy: hy },
    { dx: hx, dy: -hy },
    { dx: -hx, dy: -hy },
    { dx: -hx, dy: hy },
  ].map((corner) => ({
    x: x + corner.dx * cos - corner.dy * sin,
    y: y + corner.dx * sin + corner.dy * cos,
  }));
  return corners.map((point) => `${point.x},${-point.y}`).join(" ");
}

function VirtualSceneObjectCard({
  object,
  index,
  onPatch,
  onRemove,
  onPatchAction,
  onAddAction,
  onRemoveAction,
  enableTriggers = false,
  siblings = [],
  eventIndex = null,
  onClearEvent,
}: {
  object: VirtualSceneObjectConfig;
  index: number;
  onPatch: (index: number, patch: Partial<VirtualSceneObjectConfig>) => void;
  onRemove: (index: number) => void;
  enableTriggers?: boolean;
  siblings?: VirtualSceneObjectConfig[];
  eventIndex?: number | null;
  onClearEvent?: () => void;
  onPatchAction: (
    objectIndex: number,
    actionIndex: number,
    patch: Partial<VirtualSceneActionConfig>,
  ) => void;
  onAddAction: (objectIndex: number) => void;
  onRemoveAction: (objectIndex: number, actionIndex: number) => void;
}): JSX.Element {
  const actions = objectActions(object);
  const evAct = eventIndex != null ? actions[eventIndex] : undefined;
  const targetTriggerRef = useRef<HTMLElement>(null);
  const [propsOpen, setPropsOpen] = useState(!evAct);
  const [actionsOpen, setActionsOpen] = useState(true);
  useEffect(() => {
    if (!enableTriggers) return;
    setPropsOpen(!evAct);
    setActionsOpen(true);
  }, [enableTriggers, object.id, eventIndex]);
  return (
    <div className="virtual-scene-object">
      {enableTriggers && evAct && (
        <div className="sb-event-editor">
          <div className="sb-event-heading"><h4>目标 #{object.id} · 动作 {(eventIndex ?? 0) + 1}</h4><button type="button" onClick={onClearEvent}>全部动作</button></div>
          <p>{eventIndex === 0 ? (object.circle_trigger ? "满足目标启动条件后开始。" : "目标出现时开始。")
            : evAct.trigger?.interrupt_prev ? "从上一段开始时检查，满足条件即可切换到本段。"
            : evAct.trigger ? "前一个动作完成后，等待下方触发条件满足再开始。" : "前一个动作完成后立即开始。"}</p>
        </div>
      )}
      {enableTriggers && !evAct && (
        <div className="virtual-scene-object-head">
          <h3>目标 #{object.id}</h3>
          <button type="button" onClick={() => onRemove(index)}>
            删除
          </button>
        </div>
      )}
      <details
        className={enableTriggers ? (evAct ? "sb-accordion sb-object-settings is-focused" : "sb-accordion sb-object-settings") : "sb-object-settings"}
        open={!enableTriggers ? true : propsOpen}
        onToggle={(event) => { if (enableTriggers) setPropsOpen(event.currentTarget.open); }}
        style={!enableTriggers ? { display: "contents" } : undefined}
      >
        <summary hidden={!enableTriggers}>
          <span>目标属性</span>
          <small>{`${Number(object.x_m).toFixed(1)}m · y ${Number(object.y_m).toFixed(1)}m`}</small>
        </summary>
      <div className={enableTriggers ? "sb-accordion-body" : undefined}>
      {(!enableTriggers || evAct) && (
      <div className="virtual-scene-object-head">
        <h3>
          {enableTriggers ? "目标 #" + object.id + " · 属性" : <>目标 {index + 1} · id {object.id} ({object.kind})</>}
        </h3>
        <button type="button" onClick={() => onRemove(index)}>
          删除
        </button>
      </div>
      )}
      <div className="virtual-scene-pair-row">
        <SelectField
          label="来源"
          value={object.kind}
          options={[
            { value: "PREDICTION", label: "障碍物 Prediction" },
            ...(object.kind === "OCC"
              ? [{ value: "OCC", label: "OCC" }]
              : []),
          ]}
          onChange={(value) =>
            onPatch(
              index,
              patchForKind(value as VirtualSceneObjectConfig["kind"]),
            )
          }
        />
        <NumberField
          label="id"
          value={object.id}
          step={1}
          onChange={(value) =>
            onPatch(index, {
              id: Number.isFinite(value) ? Math.trunc(value) : 0,
            })
          }
        />
      </div>
      <section className="virtual-scene-block virtual-scene-block-perception">
        <p className="virtual-scene-section-label">{enableTriggers ? "类型与尺寸" : "它是谁 · 感知属性"}</p>
        <div className="virtual-scene-block-grid">
          <div className="virtual-scene-pair-row virtual-scene-type-row">
            <SelectField
              label={enableTriggers ? "目标类型" : "type"}
              value={object.type}
              options={withNamedOption(typeOptionsForKind(object.kind), object.type)}
              onChange={(value) =>
                onPatch(index, patchForPerceptionType(Number(value)))
              }
            />
            <SelectField
              label={enableTriggers ? "子类型" : "sub_type"}
              value={object.sub_type}
              options={withNamedOption(
                subTypeOptionsForKind(object.kind),
                object.sub_type,
              )}
              onChange={(value) =>
                onPatch(index, patchForPerceptionSubType(Number(value)))
              }
            />
          </div>
          <div className="virtual-scene-size-row">
            <NumberField
              label="长 (m)"
              value={object.length}
              step={0.1}
              onChange={(value) => onPatch(index, { length: value })}
            />
            <NumberField
              label="宽 (m)"
              value={object.width}
              step={0.1}
              onChange={(value) => onPatch(index, { width: value })}
            />
            <NumberField
              label="高 (m)"
              value={object.height}
              step={0.1}
              onChange={(value) => onPatch(index, { height: value })}
            />
          </div>
          <details className="perception-more" open={enableTriggers ? undefined : true} style={enableTriggers ? undefined : {display:"contents"}}>
          <summary hidden={!enableTriggers}>高级感知参数</summary>
          {object.kind === "PREDICTION" && (
            <>
              <FusionStateField
                value={object.fusion_state}
                onChange={(value) => onPatch(index, { fusion_state: value })}
              />
              <div className="virtual-scene-pair-row">
                <SelectField
                  label="is_debug_obstacle"
                  value={object.is_debug_obstacle}
                  options={DEBUG_OBSTACLE_OPTIONS}
                  onChange={(value) =>
                    onPatch(index, { is_debug_obstacle: Number(value) })
                  }
                />
                <SelectField
                  label="is_static"
                  value={object.is_static_mode}
                  options={[
                    { value: "auto", label: "按速度自动（<0.2 m/s）" },
                    { value: "static", label: "强制静止" },
                    { value: "dynamic", label: "强制动态" },
                  ]}
                  onChange={(value) =>
                    onPatch(index, {
                      is_static_mode: value as VirtualStaticMode,
                    })
                  }
                />
              </div>
            </>
          )}
          {object.kind === "OCC" && (
            <FusionStateField
              value={object.fusion_state}
              onChange={(value) => onPatch(index, { fusion_state: value })}
            />
          )}
          </details>
        </div>
      </section>
      <section className="virtual-scene-block virtual-scene-block-spawn">
        <p className="virtual-scene-section-label">{enableTriggers ? "初始位置 · 相对自车" : "从哪开始 · 出生点（相对自车）"}</p>
        <div className="virtual-scene-size-row">
          <NumberField
            label="x 前 (m)"
            value={object.x_m}
            onChange={(value) => onPatch(index, { x_m: value })}
          />
          <NumberField
            label="y 左 (m)"
            value={object.y_m}
            onChange={(value) => onPatch(index, { y_m: value })}
          />
          <NumberField
            label="航向 (deg)"
            value={headingDeg(object.heading_offset_rad)}
            step={1}
            onChange={(value) =>
              onPatch(index, {
                heading_offset_rad: (value * Math.PI) / 180,
              })
            }
          />
        </div>
      </section>
      {enableTriggers && object.kind === "PREDICTION" && (
        <section ref={targetTriggerRef} className="virtual-scene-block virtual-scene-block-trigger">
          <p className="virtual-scene-section-label">目标启动条件</p>
          <label className="virtual-scene-field">
            <span>启用</span>
            <input
              type="checkbox"
              checked={object.circle_trigger != null}
              onChange={(event) =>
                onPatch(index, {
                  circle_trigger: event.target.checked
                    ? circleTriggerDefaults({
                        center_x_m: object.x_m,
                        center_y_m: object.y_m,
                      })
                    : undefined,
                })
              }
            />
            <span>启用后等待条件满足，关闭时随场景启动。</span>
          </label>
          {object.circle_trigger != null && (
            <>
              <div className="virtual-scene-object-grid">
                <SelectField
                  label="触发条件"
                  value={object.circle_trigger.condition}
                  options={[
                    { value: "CIRCLE", label: "空间圆（主体进圆）" },
                    { value: "TIME", label: "时间（延迟/绝对时刻）" },
                    { value: "AFTER", label: "事件链（某事件后+延时）" },
                    { value: "RELATIVE", label: "相对自车", disabled: object.circle_trigger.effect === "SPAWN" },
                  ]}
                  onChange={(value) =>
                    onPatch(index, {
                      circle_trigger: setTriggerKind(object.circle_trigger!, value),
                    })
                  }
                />
                {object.circle_trigger.condition === "CIRCLE" && (<>
                <SelectField
                  label="圆心"
                  value={object.circle_trigger.follow_object_id}
                  options={[
                    { value: 0, label: "固定坐标（场景启动自车系）" },
                    { value: -1, label: "跟随自身（实时位置）" },
                    ...siblings
                      .filter((other) => other.id !== object.id && other.kind === "PREDICTION")
                      .map((other) => ({
                        value: other.id,
                        label: `跟随目标 #${other.id}`,
                      })),
                  ]}
                  onChange={(value) =>
                    onPatch(index, {
                      circle_trigger: circleTriggerDefaults({
                        ...object.circle_trigger,
                        follow_object_id: Number(value),
                      }),
                    })
                  }
                />
                {object.circle_trigger.follow_object_id === 0 && (
                  <>
                    <NumberField
                      label="圆心 x 前 (m)"
                      value={object.circle_trigger.center_x_m}
                      onChange={(value) =>
                        onPatch(index, {
                          circle_trigger: circleTriggerDefaults({
                            ...object.circle_trigger,
                            center_x_m: value,
                          }),
                        })
                      }
                    />
                    <NumberField
                      label="圆心 y 左 (m)"
                      value={object.circle_trigger.center_y_m}
                      onChange={(value) =>
                        onPatch(index, {
                          circle_trigger: circleTriggerDefaults({
                            ...object.circle_trigger,
                            center_y_m: value,
                          }),
                        })
                      }
                    />
                  </>
                )}
                <NumberField
                  label="半径 (m)"
                  value={object.circle_trigger.radius_m}
                  onChange={(value) =>
                    onPatch(index, {
                      circle_trigger: circleTriggerDefaults({
                        ...object.circle_trigger,
                        radius_m: value,
                      }),
                    })
                  }
                />
                <SelectField
                  label="主体（谁进圆触发）"
                  value={object.circle_trigger.subject}
                  options={[
                    { value: "EGO", label: "自车" },
                    { value: "OBJECT", label: "指定目标" },
                    { value: "ANY_OBJECT", label: "任意其他目标" },
                  ]}
                  onChange={(value) =>
                    onPatch(index, {
                      circle_trigger: circleTriggerDefaults({
                        ...object.circle_trigger,
                        subject: value as VirtualSceneCircleTriggerConfig["subject"],
                      }),
                    })
                  }
                />
                {object.circle_trigger.subject === "OBJECT" && (
                  <SelectField
                    label="主体目标"
                    value={object.circle_trigger.subject_object_id}
                    options={[
                      { value: 0, label: "请选择" },
                      ...siblings
                        .filter((other) => other.id !== object.id && other.kind === "PREDICTION")
                        .map((other) => ({ value: other.id, label: `目标 #${other.id}` })),
                    ]}
                    onChange={(value) =>
                      onPatch(index, {
                        circle_trigger: circleTriggerDefaults({
                          ...object.circle_trigger,
                          subject_object_id: Number(value),
                        }),
                      })
                    }
                  />
                )}
                </>)}
                {object.circle_trigger.condition === "TIME" && (
                  <>
                    <SelectField
                      label="时间模式"
                      value={object.circle_trigger.has_at_sec ? "at" : "delay"}
                      options={[
                        { value: "delay", label: "场景启动后延迟 (s)" },
                        { value: "at", label: "绝对仿真时刻 (s)" },
                      ]}
                      onChange={(value) =>
                        onPatch(index, {
                          circle_trigger: circleTriggerDefaults({
                            ...object.circle_trigger,
                            has_at_sec: value === "at",
                          }),
                        })
                      }
                    />
                    <NumberField
                      label={object.circle_trigger.has_at_sec ? "时刻 (s)" : "延迟 (s)"}
                      value={object.circle_trigger.has_at_sec ? object.circle_trigger.at_sec : object.circle_trigger.delay_sec}
                      onChange={(value) =>
                        onPatch(index, {
                          circle_trigger: circleTriggerDefaults({
                            ...object.circle_trigger,
                            ...(object.circle_trigger?.has_at_sec ? { at_sec: value } : { delay_sec: value }),
                          }),
                        })
                      }
                    />
                  </>
                )}
                {object.circle_trigger.condition === "AFTER" && (
                  <>
                    <SelectField
                      label="事件来源目标"
                      value={object.circle_trigger.after_object_id}
                      options={[
                        { value: 0, label: "自身" },
                        ...siblings
                          .filter((other) => other.id !== object.id && other.kind === "PREDICTION")
                          .map((other) => ({ value: other.id, label: `目标 #${other.id}` })),
                      ]}
                      onChange={(value) =>
                        onPatch(index, {
                          circle_trigger: circleTriggerDefaults({
                            ...object.circle_trigger,
                            after_object_id: Number(value),
                          }),
                        })
                      }
                    />
                    <SelectField
                      label="事件类型"
                      value={object.circle_trigger.after_kind}
                      options={[
                        { value: "spawn", label: "生成 (spawn)" },
                        { value: "fire", label: "动作线启动 (fire)" },
                        { value: "line_done", label: "动作线完成 (line_done)" },
                        { value: "rearm", label: "再武装 (rearm)" },
                      ]}
                      onChange={(value) =>
                        onPatch(index, {
                          circle_trigger: circleTriggerDefaults({
                            ...object.circle_trigger,
                            after_kind: value as VirtualSceneCircleTriggerConfig["after_kind"],
                          }),
                        })
                      }
                    />
                    <NumberField
                      label="事件后延时 (s)"
                      value={object.circle_trigger.after_delay_sec}
                      onChange={(value) =>
                        onPatch(index, {
                          circle_trigger: circleTriggerDefaults({
                            ...object.circle_trigger,
                            after_delay_sec: value,
                          }),
                        })
                      }
                    />
                  </>
                )}
                <RelativeTriggerFields trigger={object.circle_trigger}
                  onChange={(circle_trigger) => onPatch(index, { circle_trigger })} />
                {object.circle_trigger.effect !== "SPAWN" && (
                  <SelectField
                    label="待命姿态"
                    value={object.circle_trigger.wait_mode}
                    options={[
                      { value: "CRUISE", label: "巡航（按第一段配置速度）" },
                      { value: "STATIC", label: "静止（冻结在出生点）" },
                    ]}
                    onChange={(value) =>
                      onPatch(index, {
                        circle_trigger: circleTriggerDefaults({
                          ...object.circle_trigger,
                          wait_mode: value as VirtualSceneCircleTriggerConfig["wait_mode"],
                        }),
                      })
                    }
                  />
                )}
                <SelectField
                  label="触发效果"
                  value={object.circle_trigger.effect}
                  options={[
                    { value: "START_ACTION_LINE", label: "启动动作线（出生点待命）" },
                    { value: "SPAWN", label: "延迟生成（触发前不存在）",
                      disabled: object.circle_trigger.condition === "RELATIVE" || !!object.circle_trigger.relative?.length },
                  ]}
                  onChange={(value) =>
                    onPatch(index, {
                      circle_trigger: circleTriggerDefaults({
                        ...object.circle_trigger,
                        effect: value as VirtualSceneCircleTriggerConfig["effect"],
                      }),
                    })
                  }
                />
                {object.circle_trigger.effect === "SPAWN" && (
                  <>
                    <SelectField
                      label="生成锚点"
                      value={object.circle_trigger.spawn_frame}
                      options={[
                        { value: "SCENE_START_EGO", label: "场景启动自车系（固定世界点）" },
                        { value: "TRIGGER_EGO", label: "触发时刻自车系（跟随自车）" },
                        { value: "RELATIVE_OBJECT", label: "相对目标（触发时刻）" },
                      ]}
                      onChange={(value) =>
                        onPatch(index, {
                          circle_trigger: circleTriggerDefaults({
                            ...object.circle_trigger,
                            spawn_frame: value as VirtualSceneCircleTriggerConfig["spawn_frame"],
                          }),
                        })
                      }
                    />
                    {object.circle_trigger.spawn_frame === "RELATIVE_OBJECT" && (
                      <SelectField
                        label="锚点目标"
                        value={object.circle_trigger.spawn_object_id}
                        options={[
                          { value: 0, label: "请选择" },
                          ...siblings
                            .filter((other) => other.id !== object.id && other.kind === "PREDICTION")
                            .map((other) => ({ value: other.id, label: `目标 #${other.id}` })),
                        ]}
                        onChange={(value) =>
                          onPatch(index, {
                            circle_trigger: circleTriggerDefaults({
                              ...object.circle_trigger,
                              spawn_object_id: Number(value),
                            }),
                          })
                        }
                      />
                    )}
                  </>
                )}
              </div>
              <label className="virtual-scene-field">
                <span>重复</span>
                <input
                  type="checkbox"
                  checked={object.circle_trigger.repeat}
                  disabled={object.circle_trigger.condition === "TIME" && !object.circle_trigger.repeat}
                  onChange={(event) =>
                    onPatch(index, {
                      circle_trigger: circleTriggerDefaults({
                        ...object.circle_trigger,
                        repeat: event.target.checked,
                      }),
                    })
                  }
                />
                <span>{object.circle_trigger.condition === "TIME" ? "时间条件仅触发一次。" : "动作线结束后重新等待触发。"}</span>
              </label>
              {(object.circle_trigger.condition === "CIRCLE" || object.circle_trigger.effect === "SPAWN") && <p className="virtual-scene-hint">
                固定圆心与出生点同坐标系（场景启动时刻自车系），启动后锚定在世界里不随自车动。启动动作线：触发时刻动作线从头启动并重锚定到当前自车；延迟生成：触发前目标不存在，触发时在生成锚点出现（出生点 x/y 按所选锚点坐标系解释；触发时刻自车系锚点的位置跟自车、航向按世界系，主路目标不随自车弯道偏转）。跟随自身+主体自车 = 自车距目标小于半径即触发（延迟生成不支持跟随自身）。
              </p>}
            </>
          )}
        </section>
      )}
      </div>
      </details>
      <details
        className={enableTriggers ? (evAct ? "sb-accordion sb-object-actions is-focused" : "sb-accordion sb-object-actions") : "sb-object-actions"}
        open={!enableTriggers ? true : actionsOpen}
        onToggle={(event) => { if (enableTriggers) setActionsOpen(event.currentTarget.open); }}
        style={!enableTriggers ? { display: "contents" } : undefined}
      >
        <summary hidden={!enableTriggers}>
          <span>行为事件</span>
          <small>{evAct ? `动作 ${(eventIndex ?? 0) + 1} / ${actions.length}` : `${actions.length} 段`}</small>
        </summary>
      <section className={enableTriggers ? "virtual-scene-block virtual-scene-block-motion sb-accordion-body" : "virtual-scene-block virtual-scene-block-motion"}>
        {!enableTriggers && <p className="virtual-scene-section-label">怎么动 · 动作线</p>}
        <div className="virtual-scene-actions">
          {actions.map((action, actionIndex) => !enableTriggers || !evAct || actionIndex === eventIndex ? (
            <div className="virtual-scene-action-card" key={actionIndex}>
              <div className="virtual-scene-action-head">
                <span>动作 {actionIndex + 1}</span>
                {objectActions(object).length > 1 && (
                  <button
                    type="button"
                    onClick={() => onRemoveAction(index, actionIndex)}
                  >
                    删除
                  </button>
                )}
              </div>
              {enableTriggers&&<div className="event-semantic-fields">
                <label className="virtual-scene-field"><span>事件名称</span><input aria-label="事件名称" maxLength={80} value={action.name??''} placeholder={`事件 ${actionIndex+1}`} onChange={e=>onPatchAction(index,actionIndex,{name:e.target.value})}/></label>
                {actionIndex > 0 && <label className="virtual-scene-field">
                  <span>前序事件完成后启动</span>
                  <select aria-label="前序事件依赖"
                    value={action.trigger?.condition === "AFTER" && action.trigger.after_kind === "segment_done"
                      && (action.trigger.after_object_id === 0 || action.trigger.after_object_id === object.id)
                      ? String(action.trigger.after_segment) : "custom"}
                    onChange={e => {
                      if (e.target.value === "custom") return;
                      onPatchAction(index, actionIndex, { trigger: circleTriggerDefaults({
                        ...action.trigger,
                        condition: "AFTER", after_object_id: object.id, after_kind: "segment_done",
                        after_segment: Number(e.target.value),
                      }) });
                    }}>
                    <option value="custom">保留当前触发配置（下方编辑）</option>
                    {actions.slice(0, actionIndex).map((a, i) => <option value={i} key={i}>{a.name || `事件 ${i + 1}`}</option>)}
                  </select>
                </label>}
                {action.motion==='CUT_IN'&&<button type="button" onClick={()=>onPatchAction(index,actionIndex,{target_y_m:0})}>切入触发时自车中心线（y = 0）</button>}
                {action.motion==='CUT_IN'&&<p className="virtual-scene-hint">适用于当前直道试点；目标为触发时刻自车系 y=0，不是持续跟随自车变道。</p>}
              </div>}
              <div className="virtual-scene-object-grid">
                <SelectField
                  label="类型"
                  value={action.motion}
                  options={MOTION_OPTIONS}
                  onChange={(value) =>
                    onPatchAction(index, actionIndex, {
                      motion: value as VirtualSceneActionConfig["motion"],
                    })
                  }
                />
                <SelectField
                  label="坐标系"
                  value={action.frame}
                  options={FRAME_OPTIONS}
                  onChange={(value) =>
                    onPatchAction(index, actionIndex, {
                      frame: value as VirtualSceneActionConfig["frame"],
                    })
                  }
                />
                <ActionMotionFields
                  action={action}
                  onPatch={(patch) => onPatchAction(index, actionIndex, patch)}
                />
                {enableTriggers && actionIndex === 0 && object.kind === "PREDICTION" && (
                  <button type="button" className="sb-trigger-link" onClick={() => {
                    setPropsOpen(true);
                    requestAnimationFrame(() => {
                      targetTriggerRef.current?.scrollIntoView({ block: "nearest" });
                      targetTriggerRef.current?.querySelector("input")?.focus({ preventScroll: true });
                    });
                  }}>首段 · 编辑目标启动条件</button>
                )}
                {enableTriggers && (actionIndex > 0 || action.trigger) && (
                  <>
                    <label className="virtual-scene-field sb-trigger-toggle">
                      <input
                        type="checkbox"
                        checked={action.trigger != null}
                        onChange={(event) =>
                          onPatchAction(index, actionIndex, {
                            trigger: event.target.checked
                              ? circleTriggerDefaults({})
                              : undefined,
                          })
                        }
                      />
                      <span>{actionIndex > 0 ? "段触发" : "旧首段触发未生效，取消勾选可移除"}</span>
                    </label>
                    {actionIndex > 0 && action.trigger != null && (
                      <>
                        {object.kind === "PREDICTION" && (
                          <label className="virtual-scene-field sb-trigger-toggle">
                            <input type="checkbox" checked={!!action.trigger.interrupt_prev}
                              onChange={(event) => onPatchAction(index, actionIndex, {
                                trigger: circleTriggerDefaults({ ...action.trigger, interrupt_prev: event.target.checked }),
                              })} />
                            <span>允许提前打断上一段</span>
                          </label>
                        )}
                        <p className="virtual-scene-hint">{action.trigger.interrupt_prev
                          ? "从上一段启动时检查。若上一段先结束，目标继续滑行等待。"
                          : "上一段完成后开始检查，等待期间目标继续滑行。"}</p>
                        <SelectField
                          label="段条件"
                          value={action.trigger.condition}
                          options={[
                            { value: "CIRCLE", label: "空间圆" },
                            { value: "TIME", label: "延迟或指定时刻" },
                            { value: "AFTER", label: "事件链" },
                            ...(object.kind === "PREDICTION" ? [{ value: "RELATIVE", label: "相对自车" }] : []),
                          ]}
                          onChange={(value) =>
                            onPatchAction(index, actionIndex, {
                              trigger: setTriggerKind(action.trigger!, value),
                            })
                          }
                        />
                        {action.trigger.condition === "CIRCLE" && (
                          <>
                            <NumberField
                              label="圆心 x (m)"
                              value={action.trigger.center_x_m}
                              onChange={(value) =>
                                onPatchAction(index, actionIndex, {
                                  trigger: circleTriggerDefaults({ ...action.trigger, center_x_m: value }),
                                })
                              }
                            />
                            <NumberField
                              label="圆心 y (m)"
                              value={action.trigger.center_y_m}
                              onChange={(value) =>
                                onPatchAction(index, actionIndex, {
                                  trigger: circleTriggerDefaults({ ...action.trigger, center_y_m: value }),
                                })
                              }
                            />
                            <NumberField
                              label="半径 (m)"
                              value={action.trigger.radius_m}
                              onChange={(value) =>
                                onPatchAction(index, actionIndex, {
                                  trigger: circleTriggerDefaults({ ...action.trigger, radius_m: value }),
                                })
                              }
                            />
                          </>
                        )}
                        {action.trigger.condition === "TIME" && (
                          <>
                            <SelectField
                              label="段时间模式"
                              value={action.trigger.has_at_sec ? "at" : "delay"}
                              options={[
                                { value: "delay", label: action.trigger.interrupt_prev ? "从上一段启动时延迟" : "从上一段完成时延迟" },
                                { value: "at", label: "绝对仿真时刻" },
                              ]}
                              onChange={(value) => onPatchAction(index, actionIndex, {
                                trigger: circleTriggerDefaults({ ...action.trigger, has_at_sec: value === "at" }),
                              })}
                            />
                            <NumberField
                              label={action.trigger.has_at_sec ? "绝对时刻 (s)" : "等待时长 (s)"}
                              value={action.trigger.has_at_sec ? action.trigger.at_sec : action.trigger.delay_sec}
                              onChange={(value) =>
                                onPatchAction(index, actionIndex, {
                                  trigger: circleTriggerDefaults({
                                    ...action.trigger,
                                    ...(action.trigger?.has_at_sec ? { at_sec: value } : { delay_sec: value }),
                                  }),
                                })
                              }
                            />
                          </>
                        )}
                        {action.trigger.condition === "AFTER" && (
                          <>
                            <SelectField
                              label="事件目标"
                              value={action.trigger.after_object_id}
                              options={[
                                { value: 0, label: "自身" },
                                ...siblings
                                  .filter((other) => other.id !== object.id && other.kind === "PREDICTION")
                                  .map((other) => ({ value: other.id, label: `目标 #${other.id}` })),
                              ]}
                              onChange={(value) =>
                                onPatchAction(index, actionIndex, {
                                  trigger: circleTriggerDefaults({ ...action.trigger, after_object_id: Number(value) }),
                                })
                              }
                            />
                            <SelectField
                              label="事件"
                              value={action.trigger.after_kind}
                              options={[
                                { value: "spawn", label: "生成" },
                                { value: "fire", label: "动作线启动" },
                                { value: "line_done", label: "动作线完成" },
                                { value: "segment_done", label: "段完成" },
                                { value: "rearm", label: "再武装" },
                              ]}
                              onChange={(value) =>
                                onPatchAction(index, actionIndex, {
                                  trigger: circleTriggerDefaults({
                                    ...action.trigger,
                                    after_kind: value as VirtualSceneCircleTriggerConfig["after_kind"],
                                  }),
                                })
                              }
                            />
                            <NumberField
                              label="事件后延时 (s)"
                              value={action.trigger.after_delay_sec}
                              onChange={(value) =>
                                onPatchAction(index, actionIndex, {
                                  trigger: circleTriggerDefaults({ ...action.trigger, after_delay_sec: value }),
                                })
                              }
                            />
                          </>
                        )}
                        {object.kind === "PREDICTION" && (
                          <RelativeTriggerFields trigger={action.trigger}
                            onChange={(trigger) => onPatchAction(index, actionIndex, { trigger })} />
                        )}
                      </>
                    )}
                  </>
                )}
              </div>
            </div>
          ) : null)}
          <button type="button" onClick={() => { onClearEvent?.(); onAddAction(index); }}>
            添加动作
          </button>
        </div>
        <details open={enableTriggers ? undefined : true}><summary hidden={!enableTriggers}>动作与坐标系说明</summary>
        <p className="virtual-scene-hint">
          移动到：目标 (x,y) 写触发时刻自车系，按时长插值。坐标系选「自车系相对」时随触发时速滑移（(40,0)→(70,0) 用时 10s 即比自车快 3 m/s）；选「世界系绝对」时触发后一次转到世界系再走，自车刹停或转弯不再带动。世界坐标系静止：钉在该动作开始时的世界位置。同一物体建议整条动作线用同一坐标系。最后一段做完后障碍物消失。切入/切出：横向按 smoothstep 过渡到目标 y、纵向保持自身速度；加速/制动/减速：纵向按设定加減速度变化，可限定目标速度；巡航/匀速/后方接近：保持设定速度（绝对或自车+差值）。播放时长取本 case 所有动作最晚结束时间再加 2s。
        </p></details>
      </section>
      </details>
    </div>
  );
}

function TreeMark({
  x,
  y,
  kind,
  worldS,
}: {
  x: number;
  y: number;
  kind: "round" | "pine";
  worldS: number;
}): JSX.Element {
  const side = y >= 0 ? 1 : -1;
  const canopyY = -y - side * 1.15;
  return (
    <g data-tree="1" data-world-s={worldS.toFixed(1)} data-x={x.toFixed(2)}>
      <rect
        x={x - 0.14}
        y={-y - (side > 0 ? 0.9 : 0)}
        width={0.28}
        height={0.9}
        fill="#7c4a1e"
      />
      {kind === "pine" ? (
        <polygon
          points={`${x - 0.95},${canopyY + side * 0.35} ${x},${canopyY - side * 1.7} ${x + 0.95},${canopyY + side * 0.35}`}
          fill="#2f6b2c"
        />
      ) : (
        <circle cx={x} cy={canopyY} r={1.05} fill="#3f8a3a" />
      )}
    </g>
  );
}

export interface VirtualScenePreviewProps {
  scene: VirtualSceneConfig | undefined;
  road: VirtualSceneLibraryConfig["road"];
  egoSpeedMps: number;
  timeSec: number;
  durationSec: number;
  playing: boolean;
  onSpeed: (value: number) => void;
  onTime: (value: number) => void;
  onTogglePlay: () => void;
  onReset: () => void;
  onDeriveControl?: () => void;
  onActionAdd?: (objectId: number) => void;
  onActionDuration?: (objectId: number, actionIndex: number, durationSec: number) => void;
  onReplaceObjects?: (objects: VirtualSceneObjectConfig[]) => void;
  onObjectMove?: (objectId: number, xM: number, yM: number) => void;
  onActionReorder?: (objectId: number, fromIndex: number, toIndex: number) => void;
  editLocked?: boolean;
  activeActionIndex?: number | null;
  onStop?: (stop: VirtualSceneStopConfig | undefined) => void;
  onFocusAction?: (id: number | null, index: number | null) => void;
}

export interface VirtualSceneSidebarProps {
  library: VirtualSceneLibraryConfig;
  scene: VirtualSceneConfig | undefined;
  loaded: boolean;
  categories: string[];
  caseIdError: string;
  duplicateIdMessage: string;
  sceneStatusText?: string;
  metaSlot: HTMLElement | null;
  onSelectScene: (sceneId: number, category: string) => void;
  onCommitLibrary: (next: VirtualSceneLibraryConfig) => void;
  onCommitScene: (next: VirtualSceneConfig) => void;
  onChangeSceneId: (nextId: number) => void;
  onRemoveSceneById: (sceneId: number) => void;
}

export function VirtualSceneWindow({ onSelectionChange, onLibrarySaved, onLibraryReloaded, renderPreview, renderSidebar, renderObjectInspector, workspace = false, activeObjectId, activeActionIndex = null, previewSpeed, minimumPreviewSec = 0, externalLibrary, lockSceneControls = false, onSceneDerived, reservedSceneIds, inspectorOverride, sceneStatusText }: {
  reservedSceneIds?: number[];
  onSceneDerived?: (from:number,to:number)=>void;
  onSelectionChange?: (library: VirtualSceneLibraryConfig, scene: VirtualSceneConfig | undefined, loaded: boolean) => void;
  onLibraryReloaded?: (library: VirtualSceneLibraryConfig) => void;
  onLibrarySaved?: (path: string) => void;
  renderPreview?: (props: VirtualScenePreviewProps) => ReactNode;
  renderSidebar?: (props: VirtualSceneSidebarProps) => ReactNode;
  renderObjectInspector?: (props: {
    scene: VirtualSceneConfig;
    egoSpeedMps: number;
    object: VirtualSceneObjectConfig;
    index: number;
    siblings: VirtualSceneObjectConfig[];
    eventIndex: number | null;
    onFocusAction: (id: number | null, idx: number | null) => void;
    onSeek: (t: number) => void;
    onPatch: (index: number, patch: Partial<VirtualSceneObjectConfig>) => void;
    onRemove: (index: number) => void;
    onPatchAction: (objectIndex: number, actionIndex: number, patch: Partial<VirtualSceneActionConfig>) => void;
    onRemoveAction: (objectIndex: number, actionIndex: number) => void;
  }) => ReactNode;
  workspace?: boolean;
  activeObjectId?: number | null;
  activeActionIndex?: number | null;
  previewSpeed?: number;
  minimumPreviewSec?: number;
  externalLibrary?: {token:number;text:string};
  lockSceneControls?: boolean;
  inspectorOverride?: ReactNode;
  sceneStatusText?: string;
} = {}): JSX.Element {
  const [library, setLibrary] = useState<VirtualSceneLibraryConfig>(
    () => loadVirtualSceneLibrary(),
  );
  const [egoSpeedMps, setEgoSpeedMps] = useState(() => loadEgoSpeed());
  const [libraryLoaded, setLibraryLoaded] = useState(false);
  useEffect(() => {
    if (workspace && previewSpeed != null && Number.isFinite(previewSpeed)) setEgoSpeedMps(Math.max(0, previewSpeed));
  }, [workspace, previewSpeed]);
  const [simTimeSec, setSimTimeSec] = useState(0);
  const [playing, setPlaying] = useState(false);
  const playingRef = useRef(false);
  const svgRef = useRef<SVGSVGElement>(null);
  const [viewportPx, setViewportPx] = useState({ width: 1200, height: 380 });
  const [viewZoom, setViewZoom] = useState(1);
  const [viewCenter, setViewCenter] = useState<{ x: number; y: number } | null>(
    null,
  );
  const [panning, setPanning] = useState(false);
  const [sceneTextOpen, setSceneTextOpen] = useState(false);
  const [saveConfirmOpen, setSaveConfirmOpen] = useState(false);
  const [savingLibrary, setSavingLibrary] = useState(false);
  const [saveError, setSaveError] = useState("");
  const [reloadConfirmOpen, setReloadConfirmOpen] = useState(false);
  const [reloadingLibrary, setReloadingLibrary] = useState(false);
  const [reloadError, setReloadError] = useState("");
  const [caseIdError, setCaseIdError] = useState("");
  const compiledLibraryPath =
    typeof __SG_VIRTUAL_SCENE_LIBRARY_PATH__ === "string" &&
    __SG_VIRTUAL_SCENE_LIBRARY_PATH__.startsWith("/")
      ? __SG_VIRTUAL_SCENE_LIBRARY_PATH__
      : VIRTUAL_SCENE_LIBRARY_RELATIVE_PATH;
  const [librarySavePath, setLibrarySavePath] = useState(compiledLibraryPath);
  const [addSceneOpen, setAddSceneOpen] = useState(false);
  const [addCategoryChoice, setAddCategoryChoice] = useState("");
  const [addCategoryName, setAddCategoryName] = useState("");
  const [addCaseName, setAddCaseName] = useState("");
  const [addCaseId, setAddCaseId] = useState(1);
  const sceneList = useRef<HTMLDivElement>(null);
  const [sceneQuery, setSceneQuery] = useState("");
  const [focusedCategory, setFocusedCategory] = useState("");
  const [addCategoryOpen, setAddCategoryOpen] = useState(false);
  const [focusAction, setFocusAction] = useState<{ id: number; index: number } | null>(null);
  const [addCategoryDialogName, setAddCategoryDialogName] = useState("");
  const [deleteCategoryOpen, setDeleteCategoryOpen] = useState(false);
  const [metaMenuOpen, setMetaMenuOpen] = useState(false);
  const [catMenuOpen, setCatMenuOpen] = useState(false);
  const [metaSlot, setMetaSlot] = useState<HTMLElement | null>(null);
  const metaMenuRef = useRef<HTMLDivElement>(null);
  const catMenuRef = useRef<HTMLDivElement>(null);
  useLayoutEffect(() => {
    if (!workspace) {
      setMetaSlot(null);
      return;
    }
    setMetaSlot(document.getElementById("scene-meta-slot"));
  }, [workspace]);
  useEffect(() => {
    if (!metaMenuOpen && !catMenuOpen) return;
    const onPointerDown = (event: MouseEvent) => {
      const target = event.target as Node | null;
      if (metaMenuOpen && metaMenuRef.current && target && !metaMenuRef.current.contains(target)) {
        setMetaMenuOpen(false);
      }
      if (catMenuOpen && catMenuRef.current && target && !catMenuRef.current.contains(target)) {
        setCatMenuOpen(false);
      }
    };
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.key === "Escape") {
        setMetaMenuOpen(false);
        setCatMenuOpen(false);
      }
    };
    document.addEventListener("mousedown", onPointerDown);
    document.addEventListener("keydown", onKeyDown);
    return () => {
      document.removeEventListener("mousedown", onPointerDown);
      document.removeEventListener("keydown", onKeyDown);
    };
  }, [metaMenuOpen, catMenuOpen]);
  const categories = useMemo(() => libraryCategories(library), [library]);
  const derivedCategory = sceneCategory(
    library.scenarios.find((item) => item.id === library.active_scenario_id) ??
      library.scenarios[0],
  );
  const currentCategory =
    focusedCategory !== "" && categories.includes(focusedCategory)
      ? focusedCategory
      : derivedCategory || categories[0] || "";
  const currentCases = useMemo(
    () => casesInCategory(library, currentCategory),
    [library, currentCategory],
  );
  const scene =
    currentCases.find((item) => item.id === library.active_scenario_id) ??
    currentCases[0];
  const query = sceneQuery.trim().toLowerCase();
  const matches = query ? library.scenarios.filter(item =>
    [item.name, "#" + item.id, sceneCategory(item)].some(field => field.toLowerCase().includes(query))
  ) : currentCases;
  useEffect(() => { setFocusAction(null); }, [scene?.id]);
  useEffect(() => {
    const list = sceneList.current;
    if (!list) return;
    const active = list.querySelector<HTMLButtonElement>('button[aria-pressed="true"]');
    if (query || !active) list.scrollTop = 0;
    else if (active.offsetTop < list.scrollTop || active.offsetTop + active.offsetHeight > list.scrollTop + list.clientHeight)
      list.scrollTop = active.offsetTop - (list.clientHeight - active.offsetHeight) / 2;
  }, [scene?.id, query, currentCategory, libraryLoaded]);
  const durationSec = Math.max(minimumPreviewSec, sceneDurationSec(scene, egoSpeedMps));
  useEffect(() => {
    onSelectionChange?.(library, scene, libraryLoaded);
  }, [library, scene, libraryLoaded, onSelectionChange]);
  const duplicateIdGroups = useMemo(
    () => duplicateCaseIdGroups(library.scenarios),
    [library.scenarios],
  );
  const duplicateIdMessage = useMemo(
    () => formatDuplicateCaseIdMessage(duplicateIdGroups),
    [duplicateIdGroups],
  );
  const addCaseIdOwner = library.scenarios.find((item) => item.id === addCaseId);
  const canDeleteCategory =
    categories.length > 1 &&
    library.scenarios.length - currentCases.length > 0;
  const canConfirmAddCategory =
    isPbTxtToken(addCategoryDialogName) &&
    !categories.includes(addCategoryDialogName.trim());
  const resolvedAddCategory =
    addCategoryChoice === NEW_CATEGORY_VALUE
      ? addCategoryName.trim()
      : addCategoryChoice.trim();
  const canConfirmAddScene =
    isPbTxtToken(resolvedAddCategory) &&
    isPbTxtToken(addCaseName) &&
    addCaseId > 0 &&
    !library.scenarios.some((item) => item.id === addCaseId);

  const preview = useMemo(() => {
    if (scene == null) {
      return { objects: [], paths: [] as Array<Array<{ x: number; y: number }>> };
    }
    const simulated = simulateVirtualScene(scene, egoSpeedMps, simTimeSec);
    return {
      objects: simulated.objects,
      paths: scene.objects.map((object) =>
        virtualObjectPathInVehicle(object, egoSpeedMps),
      ),
    };
  }, [scene, egoSpeedMps, simTimeSec]);

  const libraryPbTxt = useMemo(
    () => virtualSceneLibraryToPbTxt(library),
    [library],
  );
  const scenePbTxt = useMemo(
    () => (scene == null ? "" : virtualSceneToPbTxt(scene)),
    [scene],
  );
  const road = roadDefaults(library.road);
  const roadLayout = useMemo(() => buildRoadLayout(road), [
    road.left_lane_count,
    road.right_lane_count,
    road.has_non_motor_lane,
  ]);

  const contentExtent = useMemo(() => {
    const nearby = preview.objects.filter(
      (object) =>
        object.alive && object.x > -25 && object.x < 80 && Math.abs(object.y) < 20,
    );
    const xs = [-EGO_REAR_OVERHANG_M - 8, EGO_LENGTH_M + 28];
    const ys = [roadLayout.treeRightY - 3.2, roadLayout.treeLeftY + 3.2];
    nearby.forEach((object) => {
      xs.push(object.x - 0.5 * object.length, object.x + 0.5 * object.length);
      ys.push(object.y - 0.5 * object.width, object.y + 0.5 * object.width);
    });
    preview.paths.forEach((path) => {
      path.forEach((point) => {
        xs.push(point.x);
        ys.push(point.y);
      });
    });
    return {
      minX: Math.min(...xs),
      maxX: Math.max(...xs),
      minY: Math.min(...ys),
      maxY: Math.max(...ys),
    };
  }, [preview, roadLayout]);

  const fittedExtent = useMemo(
    () =>
      padViewExtentToAspect(
        contentExtent,
        viewportPx.width,
        viewportPx.height,
      ),
    [contentExtent, viewportPx.height, viewportPx.width],
  );
  const viewExtent = useMemo(() => {
    const center = viewCenter ?? viewExtentCenter(fittedExtent);
    return zoomViewExtent(fittedExtent, viewZoom, center.x, center.y);
  }, [fittedExtent, viewCenter, viewZoom]);
  const viewRef = useRef({
    viewExtent,
    zoom: viewZoom,
  });
  viewRef.current = {
    viewExtent,
    zoom: viewZoom,
  };

  const scenery = useMemo(
    () =>
      previewSceneryInVehicle(
        egoSpeedMps,
        simTimeSec,
        viewExtent.minX,
        viewExtent.maxX,
        road,
      ),
    [
      egoSpeedMps,
      simTimeSec,
      viewExtent.maxX,
      viewExtent.minX,
      road.left_lane_count,
      road.right_lane_count,
      road.has_non_motor_lane,
    ],
  );

  const viewBox = `${viewExtent.minX} ${-viewExtent.maxY} ${
    viewExtent.maxX - viewExtent.minX
  } ${viewExtent.maxY - viewExtent.minY}`;

  useEffect(() => {
    void fetchVirtualSceneLibraryPath().then((path) => {
      setLibrarySavePath(path.startsWith("/") ? path : compiledLibraryPath);
    });
  }, [compiledLibraryPath]);

  useEffect(() => {
    playingRef.current = playing;
  }, [playing]);

  useEffect(() => {
    const el = svgRef.current;
    if (el == null) {
      return;
    }
    const syncSize = () => {
      const width = el.clientWidth;
      const height = el.clientHeight;
      setViewportPx((prev) =>
        prev.width === width && prev.height === height
          ? prev
          : { width, height },
      );
    };
    syncSize();
    const observer = new ResizeObserver(syncSize);
    observer.observe(el);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    const el = svgRef.current;
    if (el == null) {
      return;
    }
    const onWheel = (event: WheelEvent) => {
      event.preventDefault();
      const rect = el.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) {
        return;
      }
      const nx = (event.clientX - rect.left) / rect.width;
      const ny = (event.clientY - rect.top) / rect.height;
      const current = viewRef.current.viewExtent;
      const zoom = viewRef.current.zoom;
      const cursorX =
        current.minX + nx * (current.maxX - current.minX);
      const cursorY =
        current.maxY - ny * (current.maxY - current.minY);
      const nextZoom = clampPreviewZoom(zoom * Math.exp(-event.deltaY * 0.0018));
      if (Math.abs(nextZoom - zoom) < 1e-6) {
        return;
      }
      const scale = zoom / nextZoom;
      const center = viewExtentCenter(current);
      setViewZoom(nextZoom);
      setViewCenter({
        x: cursorX - (cursorX - center.x) * scale,
        y: cursorY - (cursorY - center.y) * scale,
      });
    };
    const pan = { current: null as null | {
      pointerId: number;
      startX: number;
      startY: number;
      originX: number;
      originY: number;
      metersPerPxX: number;
      metersPerPxY: number;
    } };
    const onPointerDown = (event: PointerEvent) => {
      if (event.button !== 0) {
        return;
      }
      event.preventDefault();
      const rect = el.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) {
        return;
      }
      const current = viewRef.current.viewExtent;
      const origin = viewExtentCenter(current);
      pan.current = {
        pointerId: event.pointerId,
        startX: event.clientX,
        startY: event.clientY,
        originX: origin.x,
        originY: origin.y,
        metersPerPxX: (current.maxX - current.minX) / rect.width,
        metersPerPxY: (current.maxY - current.minY) / rect.height,
      };
      el.setPointerCapture(event.pointerId);
      setPanning(true);
    };
    const onPointerMove = (event: PointerEvent) => {
      const drag = pan.current;
      if (drag == null || drag.pointerId !== event.pointerId) {
        return;
      }
      event.preventDefault();
      setViewCenter({
        x: drag.originX - (event.clientX - drag.startX) * drag.metersPerPxX,
        y: drag.originY + (event.clientY - drag.startY) * drag.metersPerPxY,
      });
    };
    const endPan = (event: PointerEvent) => {
      if (pan.current == null || pan.current.pointerId !== event.pointerId) {
        return;
      }
      pan.current = null;
      setPanning(false);
      if (el.hasPointerCapture(event.pointerId)) {
        el.releasePointerCapture(event.pointerId);
      }
    };
    el.addEventListener("wheel", onWheel, { passive: false });
    el.addEventListener("pointerdown", onPointerDown);
    el.addEventListener("pointermove", onPointerMove);
    el.addEventListener("pointerup", endPan);
    el.addEventListener("pointercancel", endPan);
    return () => {
      el.removeEventListener("wheel", onWheel);
      el.removeEventListener("pointerdown", onPointerDown);
      el.removeEventListener("pointermove", onPointerMove);
      el.removeEventListener("pointerup", endPan);
      el.removeEventListener("pointercancel", endPan);
    };
  }, []);

  useEffect(() => {
    setPlaying(false);
    setSimTimeSec(0);
    setViewZoom(1);
    setViewCenter(null);
    setPanning(false);
    setCaseIdError("");
  }, [library.active_scenario_id]);

  useEffect(() => {
    setSimTimeSec((current) => Math.min(current, durationSec));
  }, [durationSec]);

  useEffect(() => {
    if (!playing) {
      return;
    }
    let frameId = 0;
    let lastMs = performance.now();
    const tick = (nowMs: number) => {
      const dtSec = Math.min(0.1, (nowMs - lastMs) / 1000);
      lastMs = nowMs;
      setSimTimeSec((current) => {
        const next = current + dtSec;
        if (next >= durationSec) {
          playingRef.current = false;
          setPlaying(false);
          return durationSec;
        }
        return next;
      });
      if (playingRef.current) {
        frameId = window.requestAnimationFrame(tick);
      }
    };
    frameId = window.requestAnimationFrame(tick);
    return () => window.cancelAnimationFrame(frameId);
  }, [playing, durationSec]);

  const commit = (next: VirtualSceneLibraryConfig) => {
    const scenarios = next.scenarios.map((scene) => ({
      ...scene,
      category: sceneCategory(scene),
      name: normalizePbTxtToken(scene.name, `case_${scene.id}`),
    }));
    const normalized = {
      ...next,
      scenarios,
      categories: libraryCategories({ ...next, scenarios }),
    };
    setLibrary(normalized);
    saveVirtualSceneLibrary(normalized);
    return normalized;
  };

  const loadLibraryFromPbTxt = async (preserveActiveId?: number) => {
    const text = await fetchVirtualSceneLibraryText();
    const parsed = parseVirtualSceneLibraryPbTxt(text);
    const keepId =
      preserveActiveId != null &&
      parsed.scenarios.some((item) => item.id === preserveActiveId)
        ? preserveActiveId
        : parsed.active_scenario_id;
    setFocusedCategory("");
    setSceneQuery("");
    setLibraryLoaded(true);
    return commit({
      ...parsed,
      road: roadDefaults(library.road),
      active_scenario_id: keepId,
    });
  };
  useEffect(() => {
    if (!workspace || !externalLibrary) return;
    try { commit(parseVirtualSceneLibraryPbTxt(externalLibrary.text));setFocusedCategory("");setSceneQuery("");setFocusAction(null);setLibraryLoaded(true);setCaseIdError(""); }
    catch (error) { setCaseIdError(error instanceof Error ? error.message : "完整用例载入失败"); }
  }, [externalLibrary, workspace]);

  useEffect(() => {
    let cancelled = false;
    void (async () => {
      try {
        const text = await fetchVirtualSceneLibraryText();
        if (cancelled) {
          return;
        }
        const parsed = parseVirtualSceneLibraryPbTxt(text);
        if (cancelled) {
          return;
        }
        const scenarios = parsed.scenarios.map((item) => ({
          ...item,
          category: sceneCategory(item),
          name: normalizePbTxtToken(item.name, `case_${item.id}`),
        }));
        const normalized = {
          ...parsed,
          scenarios,
          categories: libraryCategories({ ...parsed, scenarios }),
        };
        setLibrary((current) => {
          // 磁盘显式 suggest 优先（库维护者的默认用例意图），否则保留本地上次选择
          const explicitSuggest = /Suggested active_scenario_id:\s*-?\d+/.test(text);
          const keepId = explicitSuggest
            ? normalized.active_scenario_id
            : current.scenarios.some(
                  (item) => item.id === current.active_scenario_id,
                )
              ? current.active_scenario_id
              : normalized.active_scenario_id;
          const next = {
            ...normalized,
            road: roadDefaults(current.road),
            active_scenario_id: normalized.scenarios.some(
              (item) => item.id === keepId,
            )
              ? keepId
              : normalized.active_scenario_id,
          };
          saveVirtualSceneLibrary(next);
          return next;
        });
        setLibraryLoaded(true);
      } catch {
        // Keep localStorage / built-in defaults if the disk file is unavailable.
      }
    })();
    return () => {
      cancelled = true;
    };
  }, []);

  const commitScene = (next: VirtualSceneConfig) => {
    commit(updateScenario(library, next.id, next));
  };

  const patchObject = (
    index: number,
    patch: Partial<VirtualSceneObjectConfig>,
  ) => {
    if (scene == null) {
      return;
    }
    const objects = scene.objects.map((object, objectIndex) =>
      objectIndex === index ? objectDefaults({ ...object, ...patch }) : object,
    );
    commitScene({ ...scene, objects });
  };

  const addObject = (kind: VirtualSceneObjectConfig["kind"]) => {
    if (scene == null) {
      return;
    }
    commitScene({
      ...scene,
      objects: [...scene.objects, createVirtualSceneObject(kind, scene.objects)],
    });
  };

  const removeObject = (index: number) => {
    if (scene == null) {
      return;
    }
    commitScene({
      ...scene,
      objects: scene.objects.filter((_, objectIndex) => objectIndex !== index),
    });
  };

  const openAddScene = () => {
    setAddCategoryChoice(
      currentCategory || categories[0] || NEW_CATEGORY_VALUE,
    );
    setAddCategoryName("");
    setAddCaseName("");
    setAddCaseId(nextVirtualSceneId(library.scenarios));
    setAddSceneOpen(true);
  };

  const confirmAddScene = () => {
    if (!canConfirmAddScene) {
      return;
    }
    const next = createVirtualScene(library.scenarios, {
      category: resolvedAddCategory,
      name: addCaseName.trim(),
      id: addCaseId,
    });
    const withCategory = addLibraryCategory(library, resolvedAddCategory);
    commit({
      ...withCategory,
      scenarios: [...withCategory.scenarios, next],
      active_scenario_id: next.id,
    });
    setFocusedCategory(resolvedAddCategory);
    setAddSceneOpen(false);
  };

  const changeSceneId = (nextId: number) => {
    if (scene == null) {
      return;
    }
    const id = Math.trunc(nextId);
    if (!Number.isFinite(id) || id <= 0 || id === scene.id) {
      if (id === scene.id) {
        setCaseIdError("");
      }
      return;
    }
    const taken = library.scenarios.filter((item) => item.id === id);
    if (taken.length > 0) {
      setCaseIdError(
        `case id ${id} 重复：${caseSceneLabel(scene)} 与 ${taken
          .map((item) => caseSceneLabel(item))
          .join("、")}`,
      );
      return;
    }
    setCaseIdError("");
    commit({
      ...library,
      active_scenario_id: library.active_scenario_id === scene.id ? id : library.active_scenario_id,
      scenarios: library.scenarios.map((item) =>
        item.id === scene.id ? { ...item, id } : item,
      ),
    });
  };

  const selectCategory = (category: string) => {
    setFocusedCategory(category);
    const cases = casesInCategory(library, category);
    if (cases.length === 0) {
      return;
    }
    const keep = cases.find((item) => item.id === library.active_scenario_id);
    commit({
      ...library,
      active_scenario_id: (keep ?? cases[0]).id,
    });
  };

  const transferCase = (category: string) => {
    if (scene == null || category === sceneCategory(scene)) {
      return;
    }
    setFocusedCategory(category);
    commit(moveCaseToCategory(library, scene.id, category));
  };

  const openAddCategory = () => {
    setAddCategoryDialogName("");
    setAddCategoryOpen(true);
  };

  const confirmAddCategory = () => {
    if (!canConfirmAddCategory) {
      return;
    }
    const name = addCategoryDialogName.trim();
    commit(addLibraryCategory(library, name));
    setFocusedCategory(name);
    setAddCategoryOpen(false);
  };

  const confirmDeleteCategory = () => {
    const next = removeLibraryCategory(library, currentCategory);
    if (next == null) {
      return;
    }
    const fallback =
      next.scenarios.find((item) => item.id === next.active_scenario_id) ??
      next.scenarios[0];
    setFocusedCategory(sceneCategory(fallback));
    commit(next);
    setDeleteCategoryOpen(false);
  };

  const removeSceneById = (sceneId: number) => {
    if (library.scenarios.length <= 1) {
      return;
    }
    const target = library.scenarios.find((item) => item.id === sceneId);
    if (target == null) {
      return;
    }
    const index = library.scenarios.findIndex((item) => item.id === target.id);
    const remaining = library.scenarios.filter((item) => item.id !== target.id);
    const sameCategory = casesInCategory(
      { scenarios: remaining },
      sceneCategory(target),
    );
    const fallback =
      sameCategory[Math.max(0, sameCategory.length - 1)] ??
      remaining[Math.max(0, index - 1)] ??
      remaining[0];
    commit({
      ...library,
      scenarios: remaining,
      active_scenario_id:
        library.active_scenario_id === target.id
          ? (fallback?.id ?? remaining[0]?.id ?? 1)
          : library.active_scenario_id,
    });
    if (library.active_scenario_id === target.id && fallback != null) {
      setFocusedCategory(sceneCategory(fallback));
    }
  };

  const removeScene = () => {
    if (scene != null) {
      removeSceneById(scene.id);
    }
  };

  const changeActionDuration = (
    objectId: number,
    actionIndex: number,
    durationSec: number,
  ) => {
    if (scene == null) return;
    const objectIndex = scene.objects.findIndex((o) => o.id === objectId);
    if (objectIndex < 0) return;
    patchAction(objectIndex, actionIndex, { duration_sec: durationSec });
  };
  const moveObjectSpawn = (objectId: number, xM: number, yM: number) => {
    if (scene == null) return;
    const index = scene.objects.findIndex((o) => o.id === objectId);
    if (index < 0) return;
    patchObject(index, { ...scene.objects[index], x_m: xM, y_m: yM });
  };
  const reorderAction = (
    objectId: number,
    fromIndex: number,
    toIndex: number,
  ) => {
    if (scene == null) return;
    const objectIndex = scene.objects.findIndex((o) => o.id === objectId);
    if (objectIndex < 0) return;
    const object = scene.objects[objectIndex];
    const actions = objectActions(object);
    if (
      fromIndex < 0 ||
      fromIndex >= actions.length ||
      toIndex < 0 ||
      toIndex >= actions.length ||
      fromIndex === toIndex
    ) {
      return;
    }
    const next = [...actions];
    const [moved] = next.splice(fromIndex, 1);
    next.splice(toIndex, 0, moved);
    try{const order=next.map(a=>actions.indexOf(a));const updated=remapSceneEvents(scene,objectId,order);commit({...library,scenarios:library.scenarios.map(sc=>sc.id===scene.id?updated:sc)});}catch(error){window.alert(error instanceof Error?error.message:'事件重排失败');}
  };
  const patchAction = (
    objectIndex: number,
    actionIndex: number,
    patch: Partial<VirtualSceneActionConfig>,
  ) => {
    if (scene == null) {
      return;
    }
    const object = scene.objects[objectIndex];
    if (object == null) {
      return;
    }
    patchObject(
      objectIndex,
      withActions(
        object,
        objectActions(object).map((action, index) =>
          index === actionIndex ? { ...action, ...patch } : action,
        ),
      ),
    );
  };

  const addAction = (objectIndex: number) => {
    if (scene == null) {
      return;
    }
    const object = scene.objects[objectIndex];
    if (object == null) {
      return;
    }
    const actions = objectActions(object);
    patchObject(
      objectIndex,
      withActions(object, [
        ...actions,
        createNextAction(actions[actions.length - 1], object),
      ]),
    );
  };

  const removeAction = (objectIndex: number, actionIndex: number) => {
    if (scene == null) {
      return;
    }
    const object = scene.objects[objectIndex];
    if (object == null) {
      return;
    }
    const actions = objectActions(object).filter(
      (_, index) => index !== actionIndex,
    );
    if (actions.length === 0) {
      return;
    }
    try{const order=objectActions(object).map((_,i)=>i).filter(i=>i!==actionIndex);const updated=remapSceneEvents(scene,object.id,order);commit({...library,scenarios:library.scenarios.map(sc=>sc.id===scene.id?updated:sc)});}catch(error){window.alert(error instanceof Error?error.message:'删除事件失败');}
  };

  const setSpeed = (value: number) => {
    const next = Number.isFinite(value) ? Math.max(0, value) : 0;
    setEgoSpeedMps(next);
    saveEgoSpeed(next);
  };

  const togglePlay = () => {
    if (!playing && simTimeSec >= durationSec) {
      setSimTimeSec(0);
    }
    setPlaying((current) => !current);
  };

  const saveFullLibrary = async () => {
    if (savingLibrary) {
      return;
    }
    if (duplicateIdMessage !== "") {
      setSaveError(duplicateIdMessage);
      return;
    }
    setSavingLibrary(true);
    setSaveError("");
    try {
      library.scenarios.forEach(validateRelativeTriggers);
      const response = await fetch("/virtual-scene-library", {
        method: "PUT",
        headers: { "Content-Type": "text/plain; charset=utf-8" },
        body: libraryPbTxt,
      });
      if (!response.ok) {
        throw new Error(`保存失败 (${response.status})`);
      }
      const savedPath = response.headers.get("X-SG-Library-Path")?.trim();
      if (savedPath) {
        setLibrarySavePath(savedPath);
      }
      onLibrarySaved?.(savedPath ?? "");
      setSaveConfirmOpen(false);
    } catch (error) {
      setSaveError(error instanceof Error ? error.message : "保存失败");
    } finally {
      setSavingLibrary(false);
    }
  };

  return (
    <div className="virtual-scene-page" aria-busy={workspace && !libraryLoaded}>
      <header className="virtual-scene-header">
        <div>
          <h1>{workspace ? "场景编排" : "虚拟场景库"}</h1>
          <p>
            打开时和点「重载 pb.txt」会读取磁盘上的完整库。点保存会把当前编辑写回
            <code className="virtual-scene-header-path"> {librarySavePath} </code>
            。
          </p>
          <p className="virtual-scene-scope-hint">此处编辑<b>场景库条目</b>（目标与动作）；环境、独立运行与批量队列见「用例配置」。保存 pb.txt 写磁盘库，保存完整用例写用例快照，二者不同。</p>
        </div>
        <div className="virtual-scene-header-actions">
          {workspace && <button type="button" aria-expanded={sceneTextOpen} onClick={() => setSceneTextOpen(open => !open)}>场景文本</button>}
          <button
            type="button"
            disabled={reloadingLibrary}
            onClick={() => {
              setReloadError("");
              void fetchVirtualSceneLibraryPath().then((path) => {
                setLibrarySavePath(
                  path.startsWith("/") ? path : compiledLibraryPath,
                );
                setReloadConfirmOpen(true);
              });
            }}
          >
            重载 pb.txt
          </button>
          <button
            type="button"
            disabled={workspace && !libraryLoaded}
            onClick={() => {
              setSaveError(duplicateIdMessage);
              void fetchVirtualSceneLibraryPath().then((path) => {
                setLibrarySavePath(
                  path.startsWith("/") ? path : compiledLibraryPath,
                );
                setSaveConfirmOpen(true);
              });
            }}
            title="写磁盘场景库：当前世界快速运行/快速批跑读它；自动备份+原子替换。独立运行/队列读的是「保存完整用例」快照，不是这里。"
          >
            保存 pb.txt
          </button>
        </div>
      </header>
      {reloadConfirmOpen && (
        <div
          className="virtual-scene-confirm-mask"
          onClick={() => {
            if (!reloadingLibrary) {
              setReloadConfirmOpen(false);
            }
          }}
        >
          <div
            className="virtual-scene-confirm"
            role="dialog"
            aria-modal="true"
            aria-labelledby="virtual-scene-reload-title"
            onClick={(event) => event.stopPropagation()}
          >
            <h2 id="virtual-scene-reload-title">重载 pb.txt</h2>
            <p>
              将用磁盘文件覆盖当前编辑器内容
              <code className="virtual-scene-save-path">{librarySavePath}</code>
            </p>
            <p>未保存的修改会丢失，确认重载吗？</p>
            {reloadError !== "" && (
              <p className="virtual-scene-confirm-error">{reloadError}</p>
            )}
            <div className="virtual-scene-confirm-actions">
              <button
                type="button"
                disabled={reloadingLibrary}
                onClick={() => setReloadConfirmOpen(false)}
              >
                取消
              </button>
              <button
                type="button"
                disabled={reloadingLibrary}
                onClick={() => {
                  void (async () => {
                    setReloadingLibrary(true);
                    setReloadError("");
                    try {
                      const restored = await loadLibraryFromPbTxt(library.active_scenario_id);
                      setFocusAction(null);
                      onLibraryReloaded?.(restored);
                      setReloadConfirmOpen(false);
                    } catch (error) {
                      setReloadError(
                        error instanceof Error ? error.message : "重载失败",
                      );
                    } finally {
                      setReloadingLibrary(false);
                    }
                  })();
                }}
              >
                {reloadingLibrary ? "重载中…" : "确认重载"}
              </button>
            </div>
          </div>
        </div>
      )}
      {saveConfirmOpen && (
        <div
          className="virtual-scene-confirm-mask"
          onClick={() => {
            if (!savingLibrary) {
              setSaveConfirmOpen(false);
            }
          }}
        >
          <div
            className="virtual-scene-confirm"
            role="dialog"
            aria-modal="true"
            aria-labelledby="virtual-scene-save-title"
            onClick={(event) => event.stopPropagation()}
          >
            <h2 id="virtual-scene-save-title">保存 pb.txt</h2>
            <p>
              将覆盖
              <code className="virtual-scene-save-path">{librarySavePath}</code>
            </p>
            <p>确认保存吗？</p>
            {duplicateIdMessage !== "" && (
              <p className="virtual-scene-confirm-error">{duplicateIdMessage}</p>
            )}
            {saveError !== "" && saveError !== duplicateIdMessage && (
              <p className="virtual-scene-confirm-error">{saveError}</p>
            )}
            <div className="virtual-scene-confirm-actions">
              <button
                type="button"
                disabled={savingLibrary}
                onClick={() => setSaveConfirmOpen(false)}
              >
                取消
              </button>
              <button
                type="button"
                disabled={savingLibrary || duplicateIdMessage !== ""}
                onClick={() => {
                  void saveFullLibrary();
                }}
              >
                {savingLibrary ? "保存中…" : "确认保存"}
              </button>
            </div>
          </div>
        </div>
      )}
      {addSceneOpen && (
        <div
          className="virtual-scene-confirm-mask"
          onClick={() => setAddSceneOpen(false)}
        >
          <div
            className="virtual-scene-confirm"
            role="dialog"
            aria-modal="true"
            aria-labelledby="virtual-scene-add-title"
            onClick={(event) => event.stopPropagation()}
          >
            <h2 id="virtual-scene-add-title">添加 case</h2>
            <p>先选场景大类，再填这个大类下的具体 case 名称。名称只能用英文（字母开头，可含数字和下划线）。</p>
            <div className="virtual-scene-confirm-form">
              <label className="virtual-scene-field">
                <span>场景大类</span>
                <select
                  value={addCategoryChoice}
                  onChange={(event) =>
                    setAddCategoryChoice(event.target.value)
                  }
                >
                  {categories.map((category) => (
                    <option key={category} value={category}>
                      {category}
                    </option>
                  ))}
                  <option value={NEW_CATEGORY_VALUE}>新建大类…</option>
                </select>
              </label>
              {addCategoryChoice === NEW_CATEGORY_VALUE && (
                <label className="virtual-scene-field">
                  <span>新大类名称</span>
                  <input
                    value={addCategoryName}
                    placeholder="e.g. cut_in"
                    onChange={(event) => {
                      if (acceptPbTxtDraft(event.target.value)) {
                        setAddCategoryName(event.target.value);
                      }
                    }}
                  />
                </label>
              )}
              <NumberField
                label="case id"
                value={addCaseId}
                step={1}
                min={1}
                onChange={(value) =>
                  setAddCaseId(Number.isFinite(value) ? Math.trunc(value) : 0)
                }
              />
              {addCaseIdOwner != null && (
                <p className="virtual-scene-confirm-error">
                  {`case id ${addCaseId} 重复：新建 case 与 ${caseSceneLabel(addCaseIdOwner)}`}
                </p>
              )}
              <label className="virtual-scene-field">
                <span>具体 case</span>
                <input
                  value={addCaseName}
                  placeholder="e.g. left_cut_in"
                  onChange={(event) => {
                    if (acceptPbTxtDraft(event.target.value)) {
                      setAddCaseName(event.target.value);
                    }
                  }}
                />
              </label>
            </div>
            <div className="virtual-scene-confirm-actions">
              <button type="button" onClick={() => setAddSceneOpen(false)}>
                取消
              </button>
              <button
                type="button"
                disabled={!canConfirmAddScene}
                onClick={confirmAddScene}
              >
                确认添加
              </button>
            </div>
          </div>
        </div>
      )}
      {addCategoryOpen && (
        <div
          className="virtual-scene-confirm-mask"
          onClick={() => setAddCategoryOpen(false)}
        >
          <div
            className="virtual-scene-confirm"
            role="dialog"
            aria-modal="true"
            aria-labelledby="virtual-scene-add-category-title"
            onClick={(event) => event.stopPropagation()}
          >
            <h2 id="virtual-scene-add-category-title">添加大类</h2>
            <p>
              新大类可以先空着，之后再往里面加 case，或把已有 case
              转移过来。名称只能用英文，例如 front、cut_in。
            </p>
            <div className="virtual-scene-confirm-form">
              <label className="virtual-scene-field">
                <span>大类名称</span>
                <input
                  value={addCategoryDialogName}
                  placeholder="e.g. lateral"
                  onChange={(event) => {
                    if (acceptPbTxtDraft(event.target.value)) {
                      setAddCategoryDialogName(event.target.value);
                    }
                  }}
                />
              </label>
            </div>
            <div className="virtual-scene-confirm-actions">
              <button type="button" onClick={() => setAddCategoryOpen(false)}>
                取消
              </button>
              <button
                type="button"
                disabled={!canConfirmAddCategory}
                onClick={confirmAddCategory}
              >
                确认添加
              </button>
            </div>
          </div>
        </div>
      )}
      {deleteCategoryOpen && (
        <div
          className="virtual-scene-confirm-mask"
          onClick={() => setDeleteCategoryOpen(false)}
        >
          <div
            className="virtual-scene-confirm"
            role="dialog"
            aria-modal="true"
            aria-labelledby="virtual-scene-delete-category-title"
            onClick={(event) => event.stopPropagation()}
          >
            <h2 id="virtual-scene-delete-category-title">删除大类</h2>
            {currentCases.length === 0 ? (
              <p>确定删除大类「{currentCategory}」吗？</p>
            ) : (
              <p>
                大类「{currentCategory}」下还有 {currentCases.length} 个
                case。删除大类会同时删掉这些 case。若只想改归属，请先转移到其他大类。
              </p>
            )}
            <div className="virtual-scene-confirm-actions">
              <button
                type="button"
                onClick={() => setDeleteCategoryOpen(false)}
              >
                取消
              </button>
              <button type="button" onClick={confirmDeleteCategory}>
                确认删除
              </button>
            </div>
          </div>
        </div>
      )}
      {workspace && !renderSidebar && metaSlot != null && scene != null && createPortal(
        <div className="scene-meta-editor" ref={metaMenuRef}>
          <button
            type="button"
            className={`scene-meta-trigger${metaMenuOpen ? " is-open" : ""}`}
            aria-expanded={metaMenuOpen}
            aria-label="编辑当前场景名称、编号与所属大类"
            onClick={() => {
              setMetaMenuOpen((open) => !open);
              setCatMenuOpen(false);
            }}
          >
            <span className="scene-meta-text">
              <strong>{`${scene.name} · #${scene.id}`}</strong>
              <small role="status">{`${sceneCategory(scene)} · ${sceneStatusText ?? "磁盘场景库"}`}</small>
            </span>
            <span className="scene-meta-edit-pill">✎ 编辑信息</span>
          </button>
          {metaMenuOpen && (
            <div
              className="scene-meta-popover"
              role="dialog"
              aria-label="编辑当前场景信息"
            >
              <div className="scene-meta-popover-head">
                <span>编辑当前场景信息</span>
                <button
                  type="button"
                  className="scene-meta-popover-close"
                  aria-label="关闭"
                  onClick={() => setMetaMenuOpen(false)}
                >
                  ×
                </button>
              </div>
              <label className="virtual-scene-field">
                <span>case 名称</span>
                <input
                  value={scene.name}
                  onChange={(event) => {
                    if (acceptPbTxtDraft(event.target.value)) {
                      commitScene({ ...scene, name: event.target.value });
                    }
                  }}
                />
              </label>
              <NumberField
                label="case id"
                value={scene.id}
                step={1}
                min={1}
                onChange={changeSceneId}
              />
              {(caseIdError !== "" || duplicateIdMessage !== "") && (
                <p className="virtual-scene-id-error">
                  {caseIdError !== "" ? caseIdError : duplicateIdMessage}
                </p>
              )}
              <label className="virtual-scene-field">
                <span>转移到大类</span>
                <select
                  value={sceneCategory(scene)}
                  onChange={(event) => transferCase(event.target.value)}
                >
                  {categories.map((category) => (
                    <option key={category} value={category}>
                      {category}
                    </option>
                  ))}
                </select>
              </label>
              <p className="scene-meta-popover-hint">修改即时生效；如需持久写入磁盘请点「保存 pb.txt」。</p>
            </div>
          )}
        </div>,
        metaSlot,
      )}
      <div
        ref={element => { if (element) element.inert = workspace && !libraryLoaded; }}
        className={
          sceneTextOpen
            ? "virtual-scene-layout"
            : "virtual-scene-layout is-scene-text-collapsed"
        }
      >
        <aside ref={element => { if (element) element.inert = workspace && lockSceneControls; }}>
          {renderSidebar ? renderSidebar({
            library,
            scene,
            loaded: libraryLoaded,
            categories,
            caseIdError,
            duplicateIdMessage,
            sceneStatusText,
            metaSlot,
            onSelectScene: (sceneId, category) => {
              setFocusedCategory(category);
              setSceneQuery("");
              commit({ ...library, active_scenario_id: sceneId });
            },
            onCommitLibrary: (next) => {
              const active = next.scenarios.find((item) => item.id === next.active_scenario_id) ?? next.scenarios[0];
              if (active) setFocusedCategory(sceneCategory(active));
              commit(next);
            },
            onCommitScene: commitScene,
            onChangeSceneId: changeSceneId,
            onRemoveSceneById: removeSceneById,
          }) : <>
          {workspace && <div className="scene-finder">
            <label><svg aria-hidden="true" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="2"><circle cx="10" cy="10" r="6.5"/><path d="m15 15 6 6"/></svg>
              <input type="search" aria-label="搜索全部场景" placeholder="搜索名称、编号或分类" value={sceneQuery}
                onChange={e=>setSceneQuery(e.target.value)}
                onKeyDown={e=>{if(e.key==="Escape")setSceneQuery("");}}/>
            </label>
          </div>}
          {workspace ? (
            <div className="scene-category-wrap" ref={catMenuRef}>
              <label className="virtual-scene-field">
                <span>场景大类</span>
                <div className="scene-category-row">
                  <select
                    value={currentCategory}
                    onChange={(event) => {setSceneQuery("");selectCategory(event.target.value);}}
                  >
                    {categories.map((category) => (
                      <option key={category} value={category}>
                        {category}
                      </option>
                    ))}
                  </select>
                  <button
                    type="button"
                    className={`scene-cat-gear${catMenuOpen ? " is-open" : ""}`}
                    aria-label="管理场景大类"
                    aria-expanded={catMenuOpen}
                    title="添加或删除场景大类"
                    onClick={() => {
                      setCatMenuOpen((open) => !open);
                      setMetaMenuOpen(false);
                    }}
                  >
                    ⚙
                  </button>
                </div>
              </label>
              {catMenuOpen && (
                <div className="scene-cat-popover" role="region" aria-label="管理场景大类">
                  <div className="scene-cat-popover-head">
                    <span>管理场景大类</span>
                    <button
                      type="button"
                      className="scene-meta-popover-close"
                      aria-label="关闭"
                      onClick={() => setCatMenuOpen(false)}
                    >
                      ×
                    </button>
                  </div>
                  <p className="scene-cat-popover-meta">
                    当前大类：<b>{currentCategory}</b>（共 {categories.length} 个）
                  </p>
                  <div className="scene-cat-popover-actions">
                    <button
                      type="button"
                      className="is-primary"
                      onClick={() => {
                        setCatMenuOpen(false);
                        openAddCategory();
                      }}
                    >
                      ＋ 添加大类
                    </button>
                    <button
                      type="button"
                      className="is-danger"
                      disabled={!canDeleteCategory}
                      onClick={() => {
                        setCatMenuOpen(false);
                        setDeleteCategoryOpen(true);
                      }}
                    >
                      删除大类
                    </button>
                  </div>
                </div>
              )}
            </div>
          ) : (
            <label className="virtual-scene-field">
              <span>场景大类</span>
              <select
                value={currentCategory}
                onChange={(event) => {setSceneQuery("");selectCategory(event.target.value);}}
              >
                {categories.map((category) => (
                  <option key={category} value={category}>
                    {category}
                  </option>
                ))}
              </select>
            </label>
          )}
          {workspace ? <>
            <div className="scene-count">{query ? "全部分类 · 搜索结果" : "当前分类"}<span>{matches.length} 个场景</span></div>
            <div ref={sceneList} className="scene-picks" aria-label="场景列表">
              {matches.map(item=><button type="button" key={item.id} aria-pressed={scene?.id===item.id}
                onClick={()=>{setFocusedCategory(sceneCategory(item));setSceneQuery("");commit({...library,active_scenario_id:item.id});}}>
                <strong>{item.name}</strong><small>#{item.id} · {query ? sceneCategory(item) + " · " : ""}{item.objects.length} 个目标</small>
              </button>)}
              {!matches.length && <p role="status">{query ? "没有匹配的场景" : "该分类暂无场景"}{query && <button type="button" onClick={()=>setSceneQuery("")}>清除搜索</button>}</p>}
            </div>
          </> : <label className="virtual-scene-field">
            <span>具体 case</span>
            <select
              value={scene?.id ?? ""}
              disabled={currentCases.length === 0}
              onChange={(event) =>
                commit({
                  ...library,
                  active_scenario_id: Number(event.target.value),
                })
              }
            >
              {currentCases.length === 0 ? (
                <option value="">该大类还没有 case</option>
              ) : (
                currentCases.map((item) => (
                  <option key={item.id} value={item.id}>
                    {item.name}
                  </option>
                ))
              )}
            </select>
          </label>}
          <div className="virtual-scene-scene-actions">
            <button type="button" onClick={()=>{setSceneQuery("");openAddScene();}}>
              {workspace ? "＋ 新建场景" : "添加 case"}
            </button>
            <button
              type="button"
              disabled={library.scenarios.length <= 1 || scene == null}
              onClick={removeScene}
            >
              {workspace ? "删除" : "删除 case"}
            </button>
          </div>
          {workspace && <div id="scene-object-slot" />}
          {!workspace && (
          <details className="scene-maintenance" open={true} style={{display:'contents'}}><summary hidden={true}>场景管理 · 分类、编号与名称</summary>
          <div className="virtual-scene-scene-actions">
            <button type="button" onClick={openAddCategory}>
              添加大类
            </button>
            <button
              type="button"
              disabled={!canDeleteCategory}
              onClick={() => setDeleteCategoryOpen(true)}
            >
              删除大类
            </button>
          </div>
          {scene != null && (
            <>
              <NumberField
                label="case id"
                value={scene.id}
                step={1}
                min={1}
                onChange={changeSceneId}
              />
              {(caseIdError !== "" || duplicateIdMessage !== "") && (
                <p className="virtual-scene-id-error">
                  {caseIdError !== "" ? caseIdError : duplicateIdMessage}
                </p>
              )}
            </>
          )}
          {scene != null && (
            <>
              <label className="virtual-scene-field">
                <span>转移到大类</span>
                <select
                  value={sceneCategory(scene)}
                  onChange={(event) => transferCase(event.target.value)}
                >
                  {categories.map((category) => (
                    <option key={category} value={category}>
                      {category}
                    </option>
                  ))}
                </select>
              </label>
              <label className="virtual-scene-field">
                <span>case 名称</span>
                <input
                  value={scene.name}
                  onChange={(event) => {
                    if (acceptPbTxtDraft(event.target.value)) {
                      commitScene({ ...scene, name: event.target.value });
                    }
                  }}
                />
              </label>
            </>
          )}
          </details>
          )}
          {!workspace && (
          <details className="scene-reference" open={true} style={{display:'contents'}}>
          <p className="virtual-scene-section-label">路面参照</p>
          <p className="virtual-scene-scope-hint">仅编排预览的路面参照，不改运行中的真实道路；独立运行道路在「用例配置」环境里设置。</p>
          <NumberField
            label="左侧车道数（对向）"
            value={road.left_lane_count}
            step={1}
            min={0}
            max={6}
            onChange={(value) =>
              commit({
                ...library,
                road: roadDefaults({
                  ...road,
                  left_lane_count: value,
                }),
              })
            }
          />
          <NumberField
            label="右侧车道数（同向，含自车）"
            value={road.right_lane_count}
            step={1}
            min={1}
            max={6}
            onChange={(value) =>
              commit({
                ...library,
                road: roadDefaults({
                  ...road,
                  right_lane_count: value,
                }),
              })
            }
          />
          <label className="virtual-scene-check">
            <input
              type="checkbox"
              checked={road.has_non_motor_lane}
              onChange={(event) =>
                commit({
                  ...library,
                  road: roadDefaults({
                    ...road,
                    has_non_motor_lane: event.target.checked,
                  }),
                })
              }
            />
            非机动车道
          </label>
          </details>
          )}
          </>}
        </aside>
        {renderPreview ? renderPreview({
          scene, road, egoSpeedMps, timeSec: simTimeSec, durationSec, playing,
          activeActionIndex: null,
          onFocusAction: (id, index) => setFocusAction(id == null || index == null ? null : { id, index }),
          onStop: (stop) => commit({ ...library, scenarios: library.scenarios.map((sc) => sc.id === scene?.id ? { ...sc, stop } : sc) }),
          onSpeed: setSpeed,
          onTime: (value) => { setPlaying(false); setSimTimeSec(value); },
          onTogglePlay: togglePlay,
          onReset: () => { setPlaying(false); setSimTimeSec(0); },
          onDeriveControl: reservedSceneIds ? () => {if(!scene)return;try{const id=nextVirtualSceneId([...library.scenarios,...reservedSceneIds.map(id=>({id}))]),control=deriveNeighborControl(scene,id);onSceneDerived?.(scene.id,id);commit({...library,scenarios:[...library.scenarios,control],active_scenario_id:id});}catch(error){window.alert(error instanceof Error?error.message:'对照派生失败');}} : undefined,
          onActionAdd: (id) => { const index=scene?.objects.findIndex(o=>o.id===id) ?? -1; if(index>=0)addAction(index); },
          onActionDuration: changeActionDuration,
          onReplaceObjects: objects => { if (scene) commitScene({ ...scene, objects }); },
          onObjectMove: moveObjectSpawn,
          onActionReorder: reorderAction,
          editLocked: lockSceneControls,
        }) : <section className="virtual-scene-preview">
          <div className="virtual-scene-sim-bar">
            <NumberField
              label="自车速度 (m/s)"
              value={egoSpeedMps}
              step={0.5}
              onChange={setSpeed}
            />
            <label className="virtual-scene-field virtual-scene-time">
              <span>
                时间 {simTimeSec.toFixed(1)} / {durationSec.toFixed(1)} s
              </span>
              <input
                type="range"
                min={0}
                max={durationSec}
                step={0.05}
                value={Math.min(simTimeSec, durationSec)}
                onChange={(event) => {
                  setPlaying(false);
                  setSimTimeSec(Number(event.target.value));
                }}
              />
            </label>
            <div className="virtual-scene-sim-actions">
              <button type="button" onClick={togglePlay}>
                {playing ? "暂停" : "播放"}
              </button>
              <button
                type="button"
                onClick={() => {
                  setPlaying(false);
                  setSimTimeSec(0);
                }}
              >
                复位
              </button>
            </div>
          </div>
          <svg
            ref={svgRef}
            viewBox={viewBox}
            preserveAspectRatio="xMidYMid meet"
            className={
              panning ? "virtual-scene-svg is-panning" : "virtual-scene-svg"
            }
          >
            <rect
              x={viewExtent.minX}
              y={-viewExtent.maxY}
              width={viewExtent.maxX - viewExtent.minX}
              height={viewExtent.maxY - viewExtent.minY}
              fill="#5d7a45"
            />
            {scenery.layout.motorRects.map((rect, index) => (
              <rect
                key={`motor-${index}`}
                x={viewExtent.minX}
                y={-rect.y - rect.height}
                width={viewExtent.maxX - viewExtent.minX}
                height={rect.height}
                fill={rect.fill}
              />
            ))}
            {scenery.layout.nonMotorRects.map((rect, index) => (
              <rect
                key={`nm-${index}`}
                x={viewExtent.minX}
                y={-rect.y - rect.height}
                width={viewExtent.maxX - viewExtent.minX}
                height={rect.height}
                fill={rect.fill}
              />
            ))}
            {scenery.layout.solidLines.map((line, index) => (
              <line
                key={`solid-${index}`}
                x1={viewExtent.minX}
                y1={-line.y}
                x2={viewExtent.maxX}
                y2={-line.y}
                stroke={line.color}
                strokeWidth={line.width}
              />
            ))}
            {scenery.layout.yellowLines.map((line, index) => (
              <line
                key={`yellow-${index}`}
                x1={viewExtent.minX}
                y1={-line.y}
                x2={viewExtent.maxX}
                y2={-line.y}
                stroke={line.color}
                strokeWidth={line.width}
              />
            ))}
            {scenery.dashes.map((dash, index) => (
              <line
                key={`dash-${index}`}
                x1={dash.x1}
                y1={-dash.y}
                x2={dash.x2}
                y2={-dash.y}
                stroke="#f8fafc"
                strokeWidth="0.16"
              />
            ))}
            {scenery.layout.labels.map((label) => (
              <text
                key={label.text}
                x={Math.min(-6, viewExtent.minX + 1.2)}
                y={-label.y - 0.25}
                fontSize="0.95"
                fill="#f8fafc"
              >
                {label.text}
              </text>
            ))}
            {scenery.posts.map((post, index) => (
              <rect
                key={`post-${index}`}
                x={post.x - 0.08}
                y={-post.y - 0.35}
                width={0.16}
                height={0.7}
                fill="#475569"
              />
            ))}
            {scenery.trees.map((tree, index) => (
              <TreeMark
                key={`tree-${index}`}
                x={tree.x}
                y={tree.y}
                kind={tree.kind}
                worldS={tree.worldS}
              />
            ))}
            <rect
              x={-EGO_REAR_OVERHANG_M}
              y={-EGO_WIDTH_M / 2}
              width={EGO_LENGTH_M}
              height={EGO_WIDTH_M}
              fill="#2563eb"
              opacity="0.95"
            />
            <text
              x={EGO_LENGTH_M / 2 - EGO_REAR_OVERHANG_M}
              y={-EGO_WIDTH_M / 2 - 0.4}
              fontSize="1.1"
              fill="#f8fafc"
              textAnchor="middle"
            >
              自车 {egoSpeedMps.toFixed(1)} m/s
            </text>
            {preview.paths.map((path, index) => (
              <polyline
                key={`path-${index}`}
                fill="none"
                stroke={
                  scene?.objects[index]?.kind === "OCC" ? "#ca8a04" : "#eab308"
                }
                strokeWidth="0.25"
                opacity="0.7"
                points={path.map((point) => `${point.x},${-point.y}`).join(" ")}
              />
            ))}
            {preview.objects.map((object, index) =>
              object.alive ? (
                <g key={`${object.kind}-${index}`}>
                  <polygon
                    points={orientedBoxPoints(
                      object.x,
                      object.y,
                      object.heading,
                      object.length,
                      object.width,
                    )}
                    fill="#fef08a"
                    stroke="#eab308"
                    strokeWidth="0.2"
                    opacity="0.9"
                  />
                  <text
                    x={object.x}
                    y={-object.y - object.width / 2 - 0.35}
                    fontSize="1.05"
                    fill="#a16207"
                    textAnchor="middle"
                  >
                    {object.kind === "OCC" ? "虚拟 OCC" : "虚拟"} {object.id}
                  </text>
                </g>
              ) : null,
            )}
          </svg>
          <p className="virtual-scene-hint">
            自车系预览：右为前方，上为左侧。滚轮放大缩小，按住左键拖动平移。左侧=对向条数，右侧=同向条数（含自车）。默认对向 1 + 同向 2，即双向三车道。填 3 和 3 是双向六车道。标线画在路面上，树距 20 m。车道中心 y 可填到出生点。
          </p>
        </section>}
        <section
          className={
            sceneTextOpen
              ? "virtual-scene-export"
              : "virtual-scene-export is-collapsed"
          }
        >
          <div className="virtual-scene-export-bar">
            <h2>当前场景</h2>
            <div className="virtual-scene-export-actions">
              {sceneTextOpen && (
                <button
                  type="button"
                  onClick={() => {
                    void navigator.clipboard.writeText(scenePbTxt);
                  }}
                >
                  复制
                </button>
              )}
              <button
                type="button"
                aria-expanded={sceneTextOpen}
                onClick={() => setSceneTextOpen((open) => !open)}
              >
                {sceneTextOpen ? "折叠" : "展开"}
              </button>
            </div>
          </div>
          {sceneTextOpen && <textarea readOnly value={scenePbTxt} />}
        </section>
      </div>
      <section className="virtual-scene-objects"
        ref={element => { if (element) element.inert = workspace && !libraryLoaded; }}>
        {workspace ? (
          <>
            <div className="scene-outliner-dock">
              <div id="scene-outliner-slot" />
              <div className="virtual-scene-add-column">
                <button
                  type="button"
                  disabled={scene == null}
                  onClick={() => addObject("PREDICTION")}
                >
                  ＋ 添加障碍物
                </button>
              </div>
            </div>
            <div className="virtual-scene-inspector-body">
              {inspectorOverride ? (
                inspectorOverride
              ) : (
                <>
                  {scene == null && (
                    <p className="virtual-scene-hint">该大类还没有 case，先添加 case。</p>
                  )}
                  {scene?.objects.length === 0 && (
                    <p className="virtual-scene-hint">还没有目标，先添加障碍物。</p>
                  )}
                  {scene?.objects.map((object, index) => activeObjectId == null || activeObjectId === object.id ? (
                    renderObjectInspector ? (
                      <div key={`insp-${object.id}-${index}`} style={{ display: "contents" }}>
                        {renderObjectInspector({
                          scene,
                          egoSpeedMps,
                          object,
                          index,
                          siblings: scene.objects,
                          eventIndex: activeObjectId === object.id && focusAction?.id === object.id ? focusAction.index : null,
                          onFocusAction: (id, idx) => setFocusAction(id == null || idx == null ? null : { id, index: idx }),
                          onSeek: (t) => { setPlaying(false); setSimTimeSec(t); },
                          onPatch: patchObject,
                          onRemove: removeObject,
                          onPatchAction: patchAction,
                          onRemoveAction: removeAction,
                        })}
                      </div>
                    ) : (
                    <VirtualSceneObjectCard
                      key={`${object.id}-${index}`}
                      object={object}
                      index={index}
                      onPatch={patchObject}
                      onRemove={removeObject}
                      onPatchAction={patchAction}
                      onAddAction={addAction}
                      onRemoveAction={removeAction}
                      enableTriggers={workspace}
                      siblings={scene?.objects ?? []}
                      eventIndex={activeObjectId === object.id && focusAction?.id === object.id ? focusAction.index : null}
                      onClearEvent={() => setFocusAction(null)}
                    />
                    )
                  ) : null)}
                </>
              )}
            </div>
          </>
        ) : (
          <>
            <div className="virtual-scene-add-column">
              <button
                type="button"
                disabled={scene == null}
                onClick={() => addObject("PREDICTION")}
              >
                添加障碍物
              </button>
            </div>
            {scene == null && (
              <p className="virtual-scene-hint">该大类还没有 case，先添加 case。</p>
            )}
            {scene?.objects.length === 0 && (
              <p className="virtual-scene-hint">还没有目标，先添加障碍物。</p>
            )}
            {scene?.objects.map((object, index) => (
              <VirtualSceneObjectCard
                key={`${object.id}-${index}`}
                object={object}
                index={index}
                onPatch={patchObject}
                onRemove={removeObject}
                onPatchAction={patchAction}
                onAddAction={addAction}
                onRemoveAction={removeAction}
                enableTriggers={false}
                siblings={scene?.objects ?? []}
                eventIndex={null}
                onClearEvent={() => setFocusAction(null)}
              />
            ))}
          </>
        )}
      </section>
    </div>
  );
}
