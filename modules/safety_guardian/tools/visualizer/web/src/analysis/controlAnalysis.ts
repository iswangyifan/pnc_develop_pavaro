import { SafetyGuardianDebugFrame } from "../data/debugFrame";
import { resolveCustomPlotValue } from "../charts/customPlotConfig";
import { HNP_STATUS_LABELS, hnpStatusCode } from "./takeoverAnalysis";

export const CONTROL_ANALYSIS_MAX_ROWS = 4;
export const CONTROL_ANALYSIS_MAX_COLS = 4;

export interface ControlAnalysisFieldSpec {
  id: string;
  path: string;
  label: string;
  unit: string;
  group: string;
  color: string;
  stepped?: boolean;
  tickLabels?: Record<number, string>;
}

export interface ControlAnalysisVariable extends ControlAnalysisFieldSpec {
  values: Array<number | null>;
}

export interface ControlAnalysisPlotView {
  index: number;
  title: string;
  unit: string;
  items: ControlAnalysisVariable[];
}

export interface ControlAnalysisSeries {
  frameIndex: number[];
  timestampSec: Array<number | null>;
  variables: ControlAnalysisVariable[];
}

export interface ControlAnalysisPlotConfig {
  fieldIds: string[];
}

export interface ControlAnalysisLayoutConfig {
  rows: number;
  cols: number;
  plots: ControlAnalysisPlotConfig[];
}

const COLORS = [
  "#2563eb",
  "#dc2626",
  "#059669",
  "#d97706",
  "#7c3aed",
  "#db2777",
  "#0891b2",
  "#65a30d",
  "#ea580c",
  "#4f46e5",
  "#0f766e",
  "#9333ea",
];

function colorForId(id: string): string {
  let hash = 0;
  for (let i = 0; i < id.length; i += 1) {
    hash = (hash * 31 + id.charCodeAt(i)) >>> 0;
  }
  return COLORS[hash % COLORS.length];
}

function field(
  id: string,
  path: string,
  label: string,
  unit: string,
  group: string,
  extra?: Pick<ControlAnalysisFieldSpec, "stepped" | "tickLabels">,
): ControlAnalysisFieldSpec {
  return { id, path, label, unit, group, color: colorForId(id), ...extra };
}

export const CONTROL_ANALYSIS_FIELDS: ControlAnalysisFieldSpec[] = [
  field("cross_track_error_m", "trajectory_tracking_control.cross_track_error_m", "横向误差", "m", "误差"),
  field("heading_error_deg", "trajectory_tracking_control.heading_error_deg", "航向误差", "deg", "误差"),
  field("preview_heading_error_deg", "trajectory_tracking_control.preview_heading_error_deg", "预瞄航向误差", "deg", "误差"),
  field("heading_error_combine_deg", "trajectory_tracking_control.heading_error_combine_deg", "合成航向误差", "deg", "误差"),
  field("yaw_rate_error", "trajectory_tracking_control.yaw_rate_error", "横摆角速度误差", "rad/s", "误差"),

  field("feedback_steering_deg", "trajectory_tracking_control.feedback_steering_deg", "横向反馈转角", "deg", "转角分解"),
  field("feedforward_steering_deg", "trajectory_tracking_control.feedforward_steering_deg", "航向反馈转角", "deg", "转角分解"),
  field("curvature_feedforward_steering_deg", "trajectory_tracking_control.curvature_feedforward_steering_deg", "曲率前馈转角", "deg", "转角分解"),
  field("lateral_integral_deg", "trajectory_tracking_control.lateral_integral_deg", "横向积分转角", "deg", "转角分解"),
  field("yaw_rate_feedback_deg", "trajectory_tracking_control.yaw_rate_feedback_deg", "横摆反馈转角", "deg", "转角分解"),
  field("yaw_rate_feedback_raw_deg", "trajectory_tracking_control.yaw_rate_feedback_raw_deg", "横摆反馈原始", "deg", "转角分解"),
  field("steer_d_term_deg", "trajectory_tracking_control.steer_d_term_deg", "转角微分项", "deg", "转角分解"),
  field("steering_offset_deg", "trajectory_tracking_control.steering_offset_deg", "转角零偏", "deg", "转角分解"),
  field("stanley_steering_deg", "trajectory_tracking_control.stanley_steering_deg", "Stanley 转角", "deg", "转角分解"),

  field("requested_steering_deg", "trajectory_tracking_control.requested_steering_deg", "请求转角", "deg", "转角输出"),
  field("limited_steering_deg", "trajectory_tracking_control.limited_steering_deg", "输出转角", "deg", "转角输出"),
  field("measured_steer_deg", "trajectory_tracking_control.measured_steer_deg", "实测转角", "deg", "转角输出"),
  field("action_steering", "action.steering", "SG 发布转角", "deg", "转角输出"),
  field("max_abs_steer_deg", "trajectory_tracking_control.max_abs_steer_deg", "转角限幅", "deg", "转角输出"),
  field("rate_limit_origin_deg", "trajectory_tracking_control.rate_limit_origin_deg", "斜率限制起点", "deg", "转角输出"),
  field("steering_rate_degps", "trajectory_tracking_control.steering_rate_degps", "转角速度", "deg/s", "转角输出"),
  field("max_steer_rate_degps", "trajectory_tracking_control.max_steer_rate_degps", "转角速度限幅", "deg/s", "转角输出"),

  field("speed_mps", "trajectory_tracking_control.speed_mps", "车速", "m/s", "运动"),
  field("speed_kph", "trajectory_tracking_control.speed_kph", "车速", "km/h", "运动"),
  field("yaw_rate_radps", "trajectory_tracking_control.yaw_rate_radps", "横摆角速度", "rad/s", "运动"),
  field("lookahead_m", "trajectory_tracking_control.lookahead_m", "预瞄距离", "m", "运动"),
  field("preview_time_sec", "trajectory_tracking_control.preview_time_sec", "预瞄时间", "s", "运动"),
  field("target_x", "trajectory_tracking_control.target_x", "目标点 x", "m", "运动"),
  field("target_y", "trajectory_tracking_control.target_y", "目标点 y", "m", "运动"),
  field("target_heading", "trajectory_tracking_control.target_heading", "目标航向", "rad", "运动"),
  field("target_curvature", "trajectory_tracking_control.target_curvature", "目标曲率", "1/m", "运动"),
  field("curvature_feedforward_kappa", "trajectory_tracking_control.curvature_feedforward_kappa", "曲率前馈 κ", "1/m", "运动"),
  field("curvature_feedforward_wheelbase_m", "trajectory_tracking_control.curvature_feedforward_wheelbase_m", "曲率前馈等效轴距", "m", "运动"),
  field("curvature_feedforward_preview_time_sec", "trajectory_tracking_control.curvature_feedforward_preview_time_sec", "曲率前馈预瞄时间", "s", "运动"),

  field("lat_err_k", "trajectory_tracking_control.lat_err_k", "横向误差增益", "", "增益"),
  field("heading_err_gain", "trajectory_tracking_control.heading_err_gain", "航向误差增益", "", "增益"),
  field("yaw_rate_kp", "trajectory_tracking_control.yaw_rate_kp", "横摆 Kp", "", "增益"),
  field("yaw_rate_err_gain", "trajectory_tracking_control.yaw_rate_err_gain", "横摆误差增益", "", "增益"),
  field("yaw_rate_pid_output", "trajectory_tracking_control.yaw_rate_pid_output", "横摆 PID 输出", "", "增益"),
  field("yaw_rate_blend_weight", "trajectory_tracking_control.yaw_rate_blend_weight", "横摆混合权重", "", "增益"),
  field("vehicle_mass_kg", "trajectory_tracking_control.vehicle_mass_kg", "整车质量", "kg", "增益"),

  field("hnp_work_status", "ego.hnp_work_status", "HNP 工作状态", "", "状态", {
    stepped: true,
    tickLabels: HNP_STATUS_LABELS,
  }),
  field("evaluated", "trajectory_tracking_control.evaluated", "已评估", "bool", "状态"),
  field("tracking_valid", "trajectory_tracking_control.tracking_valid", "跟踪有效", "bool", "状态"),
  field("steering_clamped", "trajectory_tracking_control.steering_clamped", "转角限幅触发", "bool", "状态"),
  field("steering_rate_clamped", "trajectory_tracking_control.steering_rate_clamped", "转角速度限幅触发", "bool", "状态"),
  field("stop_flg", "trajectory_tracking_control.stop_flg", "停车锁", "bool", "状态"),
  field("activation_seeded", "trajectory_tracking_control.activation_seeded", "激活种子", "bool", "状态"),
  field("trajectory_id", "trajectory_tracking_control.trajectory_id", "轨迹 ID", "", "状态"),
  field("nearest_point_index", "trajectory_tracking_control.nearest_point_index", "最近点索引", "", "状态"),
  field("target_point_index", "trajectory_tracking_control.target_point_index", "目标点索引", "", "状态"),
];

const FIELD_IDS = new Set(CONTROL_ANALYSIS_FIELDS.map((item) => item.id));

export function defaultControlAnalysisLayout(): ControlAnalysisLayoutConfig {
  return {
    rows: 2,
    cols: 2,
    plots: [
      { fieldIds: ["cross_track_error_m"] },
      { fieldIds: ["heading_error_deg", "preview_heading_error_deg"] },
      {
        fieldIds: [
          "feedback_steering_deg",
          "feedforward_steering_deg",
          "curvature_feedforward_steering_deg",
          "lateral_integral_deg",
          "yaw_rate_feedback_deg",
          "steer_d_term_deg",
          "stanley_steering_deg",
        ],
      },
      {
        fieldIds: [
          "requested_steering_deg",
          "limited_steering_deg",
          "measured_steer_deg",
        ],
      },
    ],
  };
}

function clampLayoutDim(
  value: unknown,
  fallback: number,
  max: number,
): number {
  const parsed = Number(value);
  if (!Number.isFinite(parsed)) {
    return fallback;
  }
  return Math.min(max, Math.max(1, Math.round(parsed)));
}

function sanitizeFieldIds(ids: unknown): string[] {
  if (!Array.isArray(ids)) {
    return [];
  }
  const seen = new Set<string>();
  const next: string[] = [];
  ids.forEach((id) => {
    if (typeof id !== "string" || !FIELD_IDS.has(id) || seen.has(id)) {
      return;
    }
    seen.add(id);
    next.push(id);
  });
  return next;
}

export function normalizeControlAnalysisLayout(
  raw?: Partial<ControlAnalysisLayoutConfig> | null,
): ControlAnalysisLayoutConfig {
  const fallback = defaultControlAnalysisLayout();
  const rows = clampLayoutDim(raw?.rows, fallback.rows, CONTROL_ANALYSIS_MAX_ROWS);
  const cols = clampLayoutDim(raw?.cols, fallback.cols, CONTROL_ANALYSIS_MAX_COLS);
  const count = rows * cols;
  const source = Array.isArray(raw?.plots) ? raw.plots : fallback.plots;
  const plots: ControlAnalysisPlotConfig[] = [];
  for (let i = 0; i < count; i += 1) {
    plots.push({
      fieldIds: sanitizeFieldIds(source[i]?.fieldIds ?? fallback.plots[i]?.fieldIds),
    });
  }
  return { rows, cols, plots };
}

export function resizeControlAnalysisLayout(
  layout: ControlAnalysisLayoutConfig,
  rows: number,
  cols: number,
): ControlAnalysisLayoutConfig {
  return normalizeControlAnalysisLayout({
    rows,
    cols,
    plots: layout.plots,
  });
}

export function setControlAnalysisPlotFields(
  layout: ControlAnalysisLayoutConfig,
  plotIndex: number,
  fieldIds: string[],
): ControlAnalysisLayoutConfig {
  if (plotIndex < 0 || plotIndex >= layout.plots.length) {
    return layout;
  }
  const plots = layout.plots.map((plot, index) =>
    index === plotIndex ? { fieldIds: sanitizeFieldIds(fieldIds) } : plot,
  );
  return { ...layout, plots };
}

export function toggleControlAnalysisPlotField(
  layout: ControlAnalysisLayoutConfig,
  plotIndex: number,
  fieldId: string,
): ControlAnalysisLayoutConfig {
  const plot = layout.plots[plotIndex];
  if (plot == null || !FIELD_IDS.has(fieldId)) {
    return layout;
  }
  const selected = new Set(plot.fieldIds);
  if (selected.has(fieldId)) {
    selected.delete(fieldId);
  } else {
    selected.add(fieldId);
  }
  return setControlAnalysisPlotFields(layout, plotIndex, [...selected]);
}

export function buildControlAnalysisPlotView(
  series: ControlAnalysisSeries,
  layout: ControlAnalysisLayoutConfig,
  plotIndex: number,
): ControlAnalysisPlotView {
  const fieldIds = layout.plots[plotIndex]?.fieldIds ?? [];
  const byId = new Map(series.variables.map((item) => [item.id, item]));
  const items = fieldIds
    .map((id) => byId.get(id))
    .filter((item): item is ControlAnalysisVariable => item != null);
  const units = [...new Set(items.map((item) => item.unit).filter((unit) => unit.length > 0))];
  return {
    index: plotIndex,
    title: items.length === 0 ? `图 ${plotIndex + 1}` : items.map((item) => item.label).join(" / "),
    unit: units.length === 1 ? units[0] : "",
    items,
  };
}

export function groupControlAnalysisFields(): Array<{
  name: string;
  fields: ControlAnalysisFieldSpec[];
}> {
  const groups: Array<{ name: string; fields: ControlAnalysisFieldSpec[] }> = [];
  CONTROL_ANALYSIS_FIELDS.forEach((item) => {
    const existing = groups.find((group) => group.name === item.group);
    if (existing != null) {
      existing.fields.push(item);
      return;
    }
    groups.push({ name: item.group, fields: [item] });
  });
  return groups;
}

export function buildControlAnalysisSeries(
  frames: SafetyGuardianDebugFrame[],
): ControlAnalysisSeries {
  return {
    frameIndex: frames.map((frame) => frame.frame_index),
    timestampSec: frames.map((frame) =>
      frame.timestamp_sec != null && Number.isFinite(frame.timestamp_sec)
        ? frame.timestamp_sec
        : null,
    ),
    variables: CONTROL_ANALYSIS_FIELDS.map((spec) => ({
      ...spec,
      values: frames.map((frame) =>
        spec.id === "hnp_work_status"
          ? hnpStatusCode(frame)
          : resolveCustomPlotValue(frame, spec.path),
      ),
    })),
  };
}

export function emptyControlAnalysisSeries(): ControlAnalysisSeries {
  return buildControlAnalysisSeries([]);
}

export function controlAnalysisHasValues(series: ControlAnalysisSeries): boolean {
  return series.variables.some((item) =>
    item.values.some((value) => value != null && Number.isFinite(value)),
  );
}

export function formatControlValue(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  if (Math.abs(value) >= 100) {
    return value.toFixed(1);
  }
  if (Math.abs(value) >= 10) {
    return value.toFixed(2);
  }
  return value.toFixed(3);
}

export function formatControlFieldValue(
  field: Pick<ControlAnalysisFieldSpec, "tickLabels">,
  value: number | null | undefined,
): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  if (field.tickLabels != null) {
    const key = Math.round(value);
    return field.tickLabels[key] ?? String(key);
  }
  return formatControlValue(value);
}
