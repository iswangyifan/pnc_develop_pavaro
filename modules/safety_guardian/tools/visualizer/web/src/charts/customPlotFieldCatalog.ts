import { SafetyGuardianDebugFrame } from "../data/debugFrame";

export type CustomPlotFieldValueType = "number" | "boolean" | "severity";

export interface CustomPlotFieldDescriptor {
  templatePath: string;
  root: string;
  rootLabel: string;
  label: string;
  unit: string;
  valueType: CustomPlotFieldValueType;
  frameCount: number;
  totalFrames: number;
  arrayMaxLengths: number[];
  commonOrder: number | null;
}

export interface CustomPlotFieldCatalog {
  fields: CustomPlotFieldDescriptor[];
  totalFrames: number;
}

export interface CustomPlotFieldCatalogProgress {
  processedFrames: number;
  totalFrames: number;
}

interface CommonFieldMetadata {
  path: string;
  label: string;
  unit: string;
  valueType?: CustomPlotFieldValueType;
}

export const COMMON_CUSTOM_PLOT_FIELDS: CommonFieldMetadata[] = [
  { path: "process_time_ms", label: "SG 总耗时", unit: "ms" },
  { path: "ego.speed_mps", label: "自车速度", unit: "m/s" },
  { path: "control_status.acceleration_cmd_mps2", label: "期望加速度", unit: "m/s²" },
  { path: "control_status.decelerate_mps2", label: "减速度请求", unit: "m/s²" },
  { path: "control_status.acceleration_actual_mps2", label: "实际加速度", unit: "m/s²" },
  { path: "action.decelerate", label: "SG 减速度", unit: "m/s²" },
  { path: "action.steering", label: "SG 发布转角", unit: "deg" },
  { path: "trajectory_tracking_control.cross_track_error_m", label: "SG 横向误差", unit: "m" },
  { path: "trajectory_tracking_control.heading_error_deg", label: "SG 航向误差", unit: "deg" },
  { path: "trajectory_tracking_control.preview_heading_error_deg", label: "SG 预瞄航向误差", unit: "deg" },
  { path: "trajectory_tracking_control.heading_error_combine_deg", label: "SG 合成航向误差", unit: "deg" },
  { path: "trajectory_tracking_control.stanley_steering_deg", label: "SG Stanley 转角", unit: "deg" },
  { path: "trajectory_tracking_control.feedback_steering_deg", label: "SG 横向反馈转角", unit: "deg" },
  { path: "trajectory_tracking_control.feedforward_steering_deg", label: "SG 航向反馈转角", unit: "deg" },
  { path: "trajectory_tracking_control.curvature_feedforward_steering_deg", label: "SG 曲率前馈转角", unit: "deg" },
  { path: "trajectory_tracking_control.curvature_feedforward_kappa", label: "SG 曲率前馈 κ", unit: "1/m" },
  { path: "trajectory_tracking_control.curvature_feedforward_wheelbase_m", label: "SG 曲率前馈等效轴距", unit: "m" },
  { path: "trajectory_tracking_control.lateral_integral_deg", label: "SG 横向积分转角", unit: "deg" },
  { path: "trajectory_tracking_control.yaw_rate_error", label: "SG 横摆角速度误差", unit: "rad/s" },
  { path: "trajectory_tracking_control.yaw_rate_feedback_deg", label: "SG 横摆反馈转角", unit: "deg" },
  { path: "trajectory_tracking_control.steer_d_term_deg", label: "SG 转角微分项", unit: "deg" },
  { path: "trajectory_tracking_control.steering_offset_deg", label: "SG 转角零偏", unit: "deg" },
  { path: "trajectory_tracking_control.requested_steering_deg", label: "SG 请求转角", unit: "deg" },
  { path: "trajectory_tracking_control.limited_steering_deg", label: "SG 输出转角", unit: "deg" },
  { path: "trajectory_tracking_control.measured_steer_deg", label: "SG 实测转角", unit: "deg" },
  { path: "trajectory_tracking_control.steering_rate_degps", label: "SG 转角速度", unit: "deg/s" },
  { path: "control_status.steering_cmd_deg", label: "期望转角", unit: "deg" },
  { path: "control_status.steering_actual_deg", label: "实际转角", unit: "deg" },
  { path: "control_status.steering_torque_nm", label: "手力矩", unit: "Nm" },
  { path: "control_status.brake_pedal_percent", label: "刹车踏板", unit: "%" },
  { path: "control_status.acceleration_actual_mps2", label: "实际加速度", unit: "m/s²" },
  { path: "control_status.lateral_error_m", label: "横向误差", unit: "m" },
  { path: "control_status.heading_error_deg", label: "航向误差", unit: "deg" },
  { path: "control_status.speed_error_mps", label: "速度误差", unit: "m/s" },
  { path: "risk.severity", label: "风险等级", unit: "level", valueType: "severity" },
  { path: "risk_evidences[].center_distance_m", label: "目标中心距离", unit: "m" },
  { path: "risk_evidences[].contour_distance_m", label: "目标轮廓距离", unit: "m" },
  { path: "risk_evidences[].ttc_sec", label: "碰撞 TTC", unit: "s" },
  { path: "collision_events[].ttc_sec", label: "碰撞事件 TTC", unit: "s" },
  { path: "input_health.localization_delay_ms", label: "定位延迟", unit: "ms" },
  { path: "input_health.planning_delay_ms", label: "Planning 延迟", unit: "ms" },
  { path: "input_health.control_delay_ms", label: "Control 延迟", unit: "ms" },
  { path: "input_health.observation_ready", label: "风险观察输入健康", unit: "bool" },
  { path: "input_health.longitudinal_ready", label: "纵向控制健康", unit: "bool" },
  { path: "input_health.lateral_ready", label: "横向控制健康", unit: "bool" },
  { path: "safety_codriver.control_permission.configured_level_value", label: "配置控制能力", unit: "level" },
  { path: "safety_codriver.control_permission.health_ceiling_value", label: "健康能力上限", unit: "level" },
  { path: "safety_codriver.control_permission.effective_level_value", label: "状态机有效能力", unit: "level" },
  { path: "safety_codriver.control_permission.released_level_value", label: "实际发布能力", unit: "level" },
  { path: "safety_codriver.control_permission.recovery_progress_sec", label: "能力恢复计时", unit: "s" },
  // 道路偏离判定（曲线门控 + 主功能轨迹交叉验证）
  { path: "road_departure.radius_m", label: "弯道半径", unit: "m" },
  { path: "road_departure.gate_active", label: "弯道门控生效", unit: "bool" },
  { path: "road_departure.capped", label: "弯道门控压制", unit: "bool" },
  { path: "road_departure.plan_available", label: "主功能轨迹可用", unit: "bool" },
  { path: "road_departure.plan_risk", label: "主功能轨迹有风险", unit: "bool" },
  { path: "road_departure.plan_ttc_sec", label: "主功能越界 TTC", unit: "s" },
  { path: "road_departure.plan_exceed_m", label: "主功能越界量", unit: "m" },
  { path: "road_departure.plan_tracking_ok", label: "主功能跟踪可信", unit: "bool" },
  { path: "road_departure.plan_tracking_error_m", label: "主功能跟踪误差", unit: "m" },
  { path: "road_departure.escalate_deferred", label: "延缓升级(主功能无风险)", unit: "bool" },
  { path: "road_departure.predicted_ttc_sec", label: "yawrate 预测 TTC", unit: "s" },
  { path: "road_departure.predicted_exceed_m", label: "yawrate 预测越界量", unit: "m" },
  { path: "road_departure.predicted_escalation_ttc_sec", label: "实际用于升级的 TTC", unit: "s" },
  { path: "road_departure.current_body_hit", label: "当前车身越界", unit: "bool" },
];

const FRAME_ROOTS: Array<[string, string]> = [
  ["frame_index", "帧索引"],
  ["timestamp_sec", "时间戳"],
  ["process_time_ms", "SG 总耗时"],
  ["ego", "ego · 自车状态"],
  ["planning_trajectory", "planning_trajectory · 规划轨迹"],
  ["control_adjusted_planning_trajectory", "control_adjusted_planning_trajectory · 控制修正轨迹"],
  ["ego_predicted_trajectory", "ego_predicted_trajectory · 自车预测轨迹"],
  ["lane_lines", "lane_lines · 车道线"],
  ["platoon_objects", "platoon_objects · 编队目标"],
  ["prediction_obstacles", "prediction_obstacles · 预测障碍物"],
  ["occ_polygons", "occ_polygons · OCC 障碍物"],
  ["occ_polygons", "occ_polygons · 原始 OCC"],
  ["processed_occ_polygons", "processed_occ_polygons · 处理后 OCC"],
  ["static_occ_polygons", "static_occ_polygons · 静态 OCC (legacy)"],
  ["dynamic_occ_polygons", "dynamic_occ_polygons · 动态 OCC (legacy)"],
  ["risk_triggers", "risk_triggers · 风险触发"],
  ["collision_events", "collision_events · 碰撞事件"],
  ["risk_evidences", "risk_evidences · 风险证据"],
  ["risk", "risk · 最终风险"],
  ["action_trace", "action_trace · 动作链路"],
  ["trajectory_tracking_control", "trajectory_tracking_control · 安全控制"],
  ["action", "action · SG 输出"],
  ["safety_codriver", "safety_codriver · Safety CoDriver"],
  ["platoon", "platoon · 编队状态"],
  ["planning_status", "planning_status · Planning 状态"],
  ["control_status", "control_status · Control 状态"],
  ["input_health", "input_health · 输入健康"],
  ["topic_states", "topic_states · Topic 状态"],
  ["world_model", "world_model · 世界模型统计"],
  ["lateral_escape", "lateral_escape · 横向避险"],
  ["road_departure", "road_departure · 道路偏离判定"],
  ["task_trace", "task_trace · 任务追踪"],
  ["capability_limits_decision", "capability_limits_decision · 能力限制"],
  ["safety_envelope_decision", "safety_envelope_decision · 安全包络"],
];

const ROOT_LABELS = new Map(FRAME_ROOTS);
const ROOT_ORDER = new Map(FRAME_ROOTS.map(([root], index) => [root, index]));
const COMMON_BY_PATH = new Map(
  COMMON_CUSTOM_PLOT_FIELDS.map((field, index) => [field.path, { ...field, index }]),
);

export function customPlotRootLabel(root: string): string {
  return ROOT_LABELS.get(root) ?? root;
}

export function customPlotRootOrder(root: string): number {
  return ROOT_ORDER.get(root) ?? FRAME_ROOTS.length;
}

export function inferCustomPlotUnit(path: string): string {
  const leaf = path.slice(path.lastIndexOf(".") + 1);
  if (leaf.endsWith("_mps2")) return "m/s²";
  if (leaf.endsWith("_mps")) return "m/s";
  if (leaf.endsWith("_degps")) return "deg/s";
  if (leaf.endsWith("_deg")) return "deg";
  if (leaf.endsWith("_radps") || leaf === "yaw_rate_error") return "rad/s";
  if (leaf.endsWith("_rad")) return "rad";
  if (leaf.endsWith("_ms")) return "ms";
  if (leaf.endsWith("_sec")) return "s";
  if (leaf.endsWith("_m")) return "m";
  if (leaf.endsWith("_kg")) return "kg";
  if (leaf.endsWith("_count")) return "count";
  if (leaf.includes("probability") || leaf.includes("confidence")) return "0-1";
  return "";
}

function humanizeFieldName(path: string): string {
  const leaf = path.slice(path.lastIndexOf(".") + 1).replace(/\[\]/g, "");
  return leaf.replace(/_/g, " ");
}

export function customPlotTemplateFromPath(path: string): string {
  return path.replace(/\[\d+\]/g, "[]");
}

export function customPlotArrayIndices(path: string): number[] {
  return Array.from(path.matchAll(/\[(\d+)\]/g), (match) => Number.parseInt(match[1], 10));
}

export function applyCustomPlotArrayIndices(templatePath: string, indices: number[]): string {
  let indexPosition = 0;
  const output = templatePath.replace(/\[\]/g, () => {
    const index = indices[indexPosition++] ?? 0;
    return `[${Math.max(0, Math.floor(index))}]`;
  });
  return output;
}

function arrayPrefixes(templatePath: string): string[] {
  const prefixes: string[] = [];
  let cursor = 0;
  while (true) {
    const index = templatePath.indexOf("[]", cursor);
    if (index < 0) break;
    prefixes.push(templatePath.slice(0, index + 2));
    cursor = index + 2;
  }
  return prefixes;
}

interface FieldAccumulator {
  templatePath: string;
  valueType: CustomPlotFieldValueType;
  frameCount: number;
  lastFrameIndex: number;
}

interface PendingValueNode {
  kind: "value";
  value: unknown;
  templatePath: string;
}

interface PendingArrayNode {
  kind: "array";
  values: unknown[];
  templatePath: string;
  index: number;
}

type PendingNode = PendingValueNode | PendingArrayNode;

function fieldDescriptor(
  accumulator: FieldAccumulator,
  totalFrames: number,
  arrayLengths: Map<string, number>,
): CustomPlotFieldDescriptor {
  const root = accumulator.templatePath.split(/[.[]/, 1)[0];
  const common = COMMON_BY_PATH.get(accumulator.templatePath);
  return {
    templatePath: accumulator.templatePath,
    root,
    rootLabel: customPlotRootLabel(root),
    label: common?.label ?? humanizeFieldName(accumulator.templatePath),
    unit: common?.unit ?? inferCustomPlotUnit(accumulator.templatePath),
    valueType: common?.valueType ?? accumulator.valueType,
    frameCount: accumulator.frameCount,
    totalFrames,
    arrayMaxLengths: arrayPrefixes(accumulator.templatePath).map(
      (prefix) => arrayLengths.get(prefix) ?? 0,
    ),
    commonOrder: common?.index ?? null,
  };
}

export function commonCustomPlotFieldDescriptors(
  totalFrames: number,
): CustomPlotFieldDescriptor[] {
  return COMMON_CUSTOM_PLOT_FIELDS.map((field, index) => {
    const root = field.path.split(/[.[]/, 1)[0];
    return {
      templatePath: field.path,
      root,
      rootLabel: customPlotRootLabel(root),
      label: field.label,
      unit: field.unit,
      valueType: field.valueType ?? "number",
      frameCount: 0,
      totalFrames,
      arrayMaxLengths: arrayPrefixes(field.path).map(() => 0),
      commonOrder: index,
    };
  });
}

export function buildCustomPlotFieldCatalog(
  frames: SafetyGuardianDebugFrame[],
): CustomPlotFieldCatalog {
  const fields = new Map<string, FieldAccumulator>();
  const arrayLengths = new Map<string, number>();
  frames.forEach((frame, frameIndex) => {
    const stack: PendingNode[] = [{ kind: "value", value: frame, templatePath: "" }];
    while (stack.length > 0) {
      processNode(stack.pop()!, stack, frameIndex, fields, arrayLengths);
    }
  });
  return finalizeCatalog(fields, arrayLengths, frames.length);
}

function processNode(
  node: PendingNode,
  stack: PendingNode[],
  frameIndex: number,
  fields: Map<string, FieldAccumulator>,
  arrayLengths: Map<string, number>,
): void {
  if (node.kind === "array") {
    if (node.index >= node.values.length) return;
    const end = Math.min(node.values.length, node.index + 128);
    if (end < node.values.length) stack.push({ ...node, index: end });
    for (let index = end - 1; index >= node.index; index -= 1) {
      stack.push({
        kind: "value",
        value: node.values[index],
        templatePath: node.templatePath,
      });
    }
    return;
  }
  const { value, templatePath } = node;
  let valueType: CustomPlotFieldValueType | null = null;
  if (typeof value === "number" && Number.isFinite(value)) valueType = "number";
  if (typeof value === "boolean") valueType = "boolean";
  if (templatePath === "risk.severity" && typeof value === "string") valueType = "severity";
  if (valueType != null) {
    const existing = fields.get(templatePath);
    if (existing == null) {
      fields.set(templatePath, {
        templatePath,
        valueType,
        frameCount: 1,
        lastFrameIndex: frameIndex,
      });
    } else if (existing.lastFrameIndex !== frameIndex) {
      existing.frameCount += 1;
      existing.lastFrameIndex = frameIndex;
    }
    return;
  }
  if (Array.isArray(value)) {
    const arrayPath = `${templatePath}[]`;
    arrayLengths.set(arrayPath, Math.max(arrayLengths.get(arrayPath) ?? 0, value.length));
    stack.push({ kind: "array", values: value, templatePath: arrayPath, index: 0 });
    return;
  }
  if (value == null || typeof value !== "object") return;
  const entries = Object.entries(value as Record<string, unknown>);
  for (let index = entries.length - 1; index >= 0; index -= 1) {
    const [key, entry] = entries[index];
    stack.push({
      kind: "value",
      value: entry,
      templatePath: templatePath.length === 0 ? key : `${templatePath}.${key}`,
    });
  }
}

function finalizeCatalog(
  fields: Map<string, FieldAccumulator>,
  arrayLengths: Map<string, number>,
  totalFrames: number,
): CustomPlotFieldCatalog {
  COMMON_CUSTOM_PLOT_FIELDS.forEach((common) => {
    if (!fields.has(common.path)) {
      fields.set(common.path, {
        templatePath: common.path,
        valueType: common.valueType ?? "number",
        frameCount: 0,
        lastFrameIndex: -1,
      });
    }
  });
  const descriptors = Array.from(fields.values(), (field) =>
    fieldDescriptor(field, totalFrames, arrayLengths),
  );
  descriptors.sort((left, right) => {
    const rootDelta = customPlotRootOrder(left.root) - customPlotRootOrder(right.root);
    if (rootDelta !== 0) return rootDelta;
    return left.templatePath.localeCompare(right.templatePath);
  });
  return { fields: descriptors, totalFrames };
}

export function buildCustomPlotFieldCatalogAsync(
  frames: SafetyGuardianDebugFrame[],
  onProgress: (progress: CustomPlotFieldCatalogProgress) => void,
  signal?: AbortSignal,
): Promise<CustomPlotFieldCatalog> {
  const fields = new Map<string, FieldAccumulator>();
  const arrayLengths = new Map<string, number>();
  const stack: PendingNode[] = [];
  let frameIndex = 0;
  let lastProgressTime = 0;
  return new Promise((resolve, reject) => {
    const runSlice = () => {
      if (signal?.aborted) {
        reject(new DOMException("Field catalog indexing aborted", "AbortError"));
        return;
      }
      const sliceStart = performance.now();
      while (frameIndex < frames.length && performance.now() - sliceStart < 8) {
        if (stack.length === 0) {
          stack.push({ kind: "value", value: frames[frameIndex], templatePath: "" });
        }
        const node = stack.pop();
        if (node != null) processNode(node, stack, frameIndex, fields, arrayLengths);
        if (stack.length === 0) frameIndex += 1;
      }
      const now = performance.now();
      if (now - lastProgressTime >= 100 || frameIndex >= frames.length) {
        onProgress({ processedFrames: frameIndex, totalFrames: frames.length });
        lastProgressTime = now;
      }
      if (frameIndex >= frames.length) {
        resolve(finalizeCatalog(fields, arrayLengths, frames.length));
        return;
      }
      globalThis.setTimeout(runSlice, 0);
    };
    globalThis.setTimeout(runSlice, 0);
  });
}

export function searchCustomPlotFields(
  fields: CustomPlotFieldDescriptor[],
  query: string,
): CustomPlotFieldDescriptor[] {
  const normalized = query.trim().toLocaleLowerCase();
  if (normalized.length === 0) return fields;
  return fields.filter((field) =>
    [field.templatePath, field.label, field.unit, field.rootLabel]
      .join(" ")
      .toLocaleLowerCase()
      .includes(normalized),
  );
}
