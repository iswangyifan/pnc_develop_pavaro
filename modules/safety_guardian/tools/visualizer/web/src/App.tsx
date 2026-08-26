import {
  BarChart3,
  ChevronDown,
  ChevronRight,
  Copy,
  Home,
  LineChart,
  PanelRight,
  Pause,
  Play,
  RefreshCw,
  SkipBack,
  SkipForward,
  Upload,
} from "lucide-react";
import {
  ChangeEvent,
  PointerEvent,
  ReactNode,
  useEffect,
  useMemo,
  useRef,
  useState,
} from "react";

import { RiskAnalysisPanel } from "./analysis/RiskAnalysisPanel";
import { ScenePanel } from "./analysis/ScenePanel";
import { analyzeDebugFrames } from "./analysis/debugAnalysis";
import { DebugCopyRange, RiskChart } from "./charts/RiskChart";
import { CustomPlotPanel } from "./charts/CustomPlotPanel";
import {
  ActionDebug,
  activeAlarmChannels,
  LateralEscapeSideDebug,
  LayerVisibility,
  ModelIssueDebug,
  RiskEvidenceDebug,
  SafetyGuardianDebugFrame,
  TaskTraceDebug,
  ThresholdComparisonDebug,
  severityColor,
} from "./data/debugFrame";
import {
  createDefaultEgoRegionMapLayers,
  EGO_REGION_LABELS,
  EGO_REGION_NAMES,
  type EgoRegionName,
} from "./data/egoRegionMapLayers";
import {
  DebugLogMetadata,
  loadDefaultDebugLog,
  readDebugFile,
} from "./data/debugLogLoader";
import { adaptDisplayFrame } from "./data/displayFrame";
import {
  DebugSelectionTarget,
  PixiWorldView,
  PixiWorldViewHandle,
} from "./scene/PixiWorldView";

const defaultLayers: LayerVisibility = {
  lane: true,
  lateralEscape: true,
  platoon: true,
  planning: true,
  egoPredictedTrajectory: true,
  egoPredictedTrajectorySamples: false,
  egoHistoryPath: true,
  leadHistoryPath: true,
  prediction: true,
  occInner: false,
  occObstacle: false,
  occTarget: false,
  occStatic: true,
  occDynamic: true,
  swept: false,
  freespace: false,
  riskThresholds: false,
  evidence: true,
  ego: true,
  grid: true,
  egoRegionMap: createDefaultEgoRegionMapLayers(),
};

type FlatLayerKey = Exclude<keyof LayerVisibility, "egoRegionMap">;

const rawTopicLayers: Array<FlatLayerKey> = [
  "lane",
  "platoon",
  "planning",
  "prediction",
  "occObstacle",
  "ego",
];

const hiddenTopicNames = new Set<string>([
  "/perception/em/inner/occ_polygons",
  "/perception/em/occ_polygons_target",
]);

const derivedLayers: Array<FlatLayerKey> = [
  "evidence",
  "occStatic",
  "occDynamic",
  "egoPredictedTrajectory",
  "egoPredictedTrajectorySamples",
  "egoHistoryPath",
  "leadHistoryPath",
  "lateralEscape",
  "freespace",
  "swept",
  "riskThresholds",
];

const viewLayers: Array<FlatLayerKey> = ["grid"];

const layerLabels: Record<FlatLayerKey, string> = {
  lane: "/perception/em/lanes",
  lateralEscape: "trajectory search + tracking",
  platoon: "/perception/em/predictionleadervehicle",
  planning: "/pnc/planning",
  egoPredictedTrajectory: "ego predicted trajectory",
  egoPredictedTrajectorySamples: "ego predicted trajectory samples",
  egoHistoryPath: "ego history path",
  leadHistoryPath: "lead history path",
  prediction: "/perception/em/prediction",
  occInner: "/perception/em/inner/occ_polygons",
  occObstacle: "/perception/em/occ_polygons",
  occTarget: "/perception/em/occ_polygons_target",
  occStatic: "static OCC polygons",
  occDynamic: "dynamic OCC polygons",
  swept: "swept collision areas",
  freespace: "freespace",
  riskThresholds: "risk threshold boundaries",
  evidence: "risk evidence markers",
  ego: "/localization/output + chassis_info",
  grid: "grid",
};

const playbackSpeeds = [1, 2, 4] as const;

interface TimelinePoint {
  index: number;
  timeSec: number;
}

interface TaskTraceGroup {
  name: string;
  stageTrace: TaskTraceDebug | null;
  children: TaskTraceDebug[];
  order: number;
}

interface DebugCopyBounds {
  startIndex: number;
  endIndex: number;
  actualBefore: number;
  actualAfter: number;
}

interface ReasonField {
  key: string;
  label: string;
  value: string;
}

type InspectorSectionKey =
  | "overview"
  | "riskExplanation"
  | "selectionDetail"
  | "safetyCoDriver"
  | "candidateDecisions"
  | "inputsPerformance"
  | "advanced"
  | "inputsDerived"
  | "riskDetails";

type InspectorOwner = "all" | "model" | "risk" | "action";
type InspectorSectionOwner = Exclude<InspectorOwner, "all"> | "shared";

const defaultCollapsedInspectorSections: Record<InspectorSectionKey, boolean> = {
  overview: false,
  riskExplanation: false,
  selectionDetail: true,
  safetyCoDriver: false,
  candidateDecisions: true,
  inputsPerformance: true,
  advanced: true,
  inputsDerived: false,
  riskDetails: true,
};

const allCollapsedInspectorSections: Record<InspectorSectionKey, boolean> = {
  overview: true,
  riskExplanation: true,
  selectionDetail: true,
  safetyCoDriver: true,
  candidateDecisions: true,
  inputsPerformance: true,
  advanced: true,
  inputsDerived: true,
  riskDetails: true,
};

interface InspectorSectionProps {
  activeOwner: InspectorOwner;
  children: ReactNode;
  collapsed: boolean;
  onToggle: () => void;
  order: number;
  owner: InspectorSectionOwner;
  title: string;
}

function InspectorSection({
  activeOwner,
  children,
  collapsed,
  onToggle,
  order,
  owner,
  title,
}: InspectorSectionProps): JSX.Element {
  if (activeOwner !== "all" && owner !== "shared" && owner !== activeOwner) {
    return <></>;
  }

  return (
    <section
      className={`inspector-section inspector-section-${owner}`}
      style={{ order }}
    >
      <button
        className="inspector-section-label"
        onClick={onToggle}
        type="button"
      >
        {collapsed ? <ChevronRight size={13} /> : <ChevronDown size={13} />}
        <span className={`inspector-owner-badge ${owner}`}>{owner}</span>
        <span>{title}</span>
      </button>
      {collapsed ? null : children}
    </section>
  );
}

function ModelIssueList({ issues }: { issues: ModelIssueDebug[] }): JSX.Element {
  if (issues.length === 0) {
    return <div className="empty-state">none</div>;
  }
  return (
    <div className="evidence-list">
      {issues.map((issue, index) => {
        const hasMetric =
          issue.metric_name != null && issue.metric_name.trim().length > 0;
        return (
          <div className="evidence-item model-issue-item" key={`${issue.code}-${index}`}>
            <div className="evidence-head">
              <span>{issue.code}</span>
              <span>{formatText(issue.target_id)}</span>
            </div>
            <div className="evidence-summary">{formatText(issue.reason)}</div>
            {hasMetric ? (
              <dl className="kv compact">
                <div>
                  <dt>{issue.metric_name}</dt>
                  <dd>
                    {formatNumber(issue.metric_value)} {issue.metric_unit ?? ""}
                  </dd>
                </div>
                <div>
                  <dt>duration</dt>
                  <dd>{formatNumber(issue.duration_sec)} s</dd>
                </div>
              </dl>
            ) : null}
          </div>
        );
      })}
    </div>
  );
}

function renderLayerLabel(label: string): ReactNode {
  if (!label.includes("/")) {
    return label;
  }
  const parts = label.split("/");
  return parts.map((part, index) => (
    <span key={`${part}-${index}`}>
      {index === 0 ? "" : "/"}
      {part}
      {index === parts.length - 1 ? null : <wbr />}
    </span>
  ));
}

function clampIndex(index: number, frames: SafetyGuardianDebugFrame[]): number {
  if (frames.length === 0) {
    return 0;
  }
  return Math.max(0, Math.min(index, frames.length - 1));
}

function debugCopyBounds(
  currentIndex: number,
  frames: SafetyGuardianDebugFrame[],
  range: DebugCopyRange,
): DebugCopyBounds {
  if (frames.length === 0) {
    return {
      startIndex: 0,
      endIndex: 0,
      actualBefore: 0,
      actualAfter: 0,
    };
  }
  const safeCurrentIndex = clampIndex(currentIndex, frames);
  const startIndex = Math.max(0, safeCurrentIndex - range.before);
  const endIndex = Math.min(frames.length - 1, safeCurrentIndex + range.after);
  return {
    startIndex,
    endIndex,
    actualBefore: safeCurrentIndex - startIndex,
    actualAfter: endIndex - safeCurrentIndex,
  };
}

function framesToJsonl(frames: SafetyGuardianDebugFrame[]): string {
  return frames.map((frame) => JSON.stringify(frame)).join("\n");
}

function jsonByteSize(text: string): number {
  return new TextEncoder().encode(text).length;
}

function formatByteSize(bytes: number): string {
  if (!Number.isFinite(bytes) || bytes <= 0) {
    return "0 B";
  }
  if (bytes < 1024) {
    return `${bytes} B`;
  }
  if (bytes < 1024 * 1024) {
    return `${(bytes / 1024).toFixed(1)} KB`;
  }
  return `${(bytes / (1024 * 1024)).toFixed(2)} MB`;
}

async function writeTextToClipboard(text: string): Promise<void> {
  if (navigator.clipboard?.writeText != null) {
    await navigator.clipboard.writeText(text);
    return;
  }
  const textArea = document.createElement("textarea");
  textArea.value = text;
  textArea.setAttribute("readonly", "true");
  textArea.style.position = "fixed";
  textArea.style.left = "-9999px";
  document.body.appendChild(textArea);
  textArea.select();
  const copied = document.execCommand("copy");
  document.body.removeChild(textArea);
  if (!copied) {
    throw new Error("clipboard copy failed");
  }
}

function formatNumber(value: number | null | undefined, digits = 2): string {
  if (value == null || !Number.isFinite(value) || value > 1.0e8) {
    return "-";
  }
  return value.toFixed(digits);
}

function formatText(value: string | null | undefined): string {
  if (value == null || value.trim() === "") {
    return "-";
  }
  return value;
}

function formatBoolean(value: boolean | null | undefined): string {
  if (value == null) {
    return "-";
  }
  return value ? "true" : "false";
}

function prettifyReasonKey(key: string): string {
  const labelByKey: Record<string, string> = {
    contour_distance_m: "contour distance",
    brake_feasible: "brake feasible",
    buffered_contour_distance_m: "buffered contour distance",
    center_segment: "center segment",
    risk_distance_m: "risk distance",
    occ_dynamic: "dynamic",
    occ_polygon_index: "OCC polygon",
    occ_v: "OCC velocity",
    overlap: "overlap",
    path_s_range: "path s",
    required_decel_mps2: "required decel",
    stop_corridor_distance_m: "stop corridor distance",
    trigger_type: "trigger",
  };
  return labelByKey[key] ?? key.replace(/_/g, " ");
}

function normalizeReasonValue(key: string, value: string): string {
  if (key === "occ_polygon_index") {
    return `occ_polygon:${value}`;
  }
  if (key === "occ_v") {
    return value.replace(/^\((.*)\)$/, "[$1] m/s");
  }
  if (key === "path_s_range") {
    return `${value.replace(/^\[(.*)\]$/, "$1").replace(",", " -> ")} m`;
  }
  if (key.endsWith("_m")) {
    if (value === "inf" || value === "+inf") {
      return "not bounded";
    }
    if (value === "-inf") {
      return "unbounded overlap";
    }
    return `${value} m`;
  }
  if (key.endsWith("_mps2")) {
    return value === "inf" || value === "+inf" ? "inf m/s2" : `${value} m/s2`;
  }
  return value;
}

function parseReasonFields(reason: string | null | undefined): ReasonField[] {
  const text = String(reason ?? "");
  const fields: ReasonField[] = [];
  const pattern = /([a-zA-Z][a-zA-Z0-9_]*)=([^\s]+)/g;
  let match: RegExpExecArray | null;
  while ((match = pattern.exec(text)) != null) {
    const key = match[1];
    fields.push({
      key,
      label: prettifyReasonKey(key),
      value: normalizeReasonValue(key, match[2]),
    });
  }
  return fields;
}

function reasonFieldValue(
  fields: ReasonField[],
  key: string,
): string | null {
  return fields.find((field) => field.key === key)?.value ?? null;
}

function taskTraceDurationClass(
  durationMs: number | null | undefined,
): string {
  if (durationMs == null || !Number.isFinite(durationMs)) {
    return "normal";
  }
  if (durationMs >= 100) {
    return "critical";
  }
  if (durationMs >= 50) {
    return "high";
  }
  if (durationMs >= 20) {
    return "warn";
  }
  return "normal";
}

function taskTraceChildName(taskName: string): string {
  const slashIndex = taskName.indexOf("/");
  return slashIndex >= 0 ? taskName.slice(slashIndex + 1) : taskName;
}

function taskTraceGroupDurationMs(group: TaskTraceGroup): number | null {
  if (group.stageTrace?.duration_ms != null) {
    return group.stageTrace.duration_ms;
  }
  const childDurations = group.children
    .map((child) => child.duration_ms)
    .filter((value): value is number => Number.isFinite(value));
  if (childDurations.length === 0) {
    return null;
  }
  return childDurations.reduce((sum, value) => sum + value, 0);
}

function taskTraceGroupSuccess(group: TaskTraceGroup): boolean {
  if (group.stageTrace != null) {
    return group.stageTrace.success;
  }
  return group.children.every((child) => child.success);
}

function taskTraceGroupMeta(group: TaskTraceGroup): string {
  const childText =
    group.children.length === 1 ? "1 child" : `${group.children.length} children`;
  const statusText = taskTraceGroupSuccess(group) ? "PASS" : "FAIL";
  return `${statusText} / ${childText}`;
}

function buildTaskTraceGroups(
  traces: TaskTraceDebug[],
): TaskTraceGroup[] {
  const groups = new Map<string, TaskTraceGroup>();
  const ensureGroup = (name: string, order: number): TaskTraceGroup => {
    const existing = groups.get(name);
    if (existing != null) {
      existing.order = Math.min(existing.order, order);
      return existing;
    }
    const group: TaskTraceGroup = {
      name,
      stageTrace: null,
      children: [],
      order,
    };
    groups.set(name, group);
    return group;
  };

  traces.forEach((trace, index) => {
    const slashIndex = trace.name.indexOf("/");
    if (slashIndex > 0) {
      const stageName = trace.name.slice(0, slashIndex);
      ensureGroup(stageName, index).children.push(trace);
      return;
    }
    ensureGroup(trace.name, index).stageTrace = trace;
  });

  return [...groups.values()].sort((left, right) => left.order - right.order);
}

function sideStateClass(valid: boolean | null | undefined): string {
  if (valid == null) {
    return "escape-side";
  }
  return valid ? "escape-side valid" : "escape-side blocked";
}

function sideStateText(
  evaluated: boolean | null | undefined,
  valid: boolean | null | undefined,
): string {
  if (evaluated !== true) {
    return "-";
  }
  return valid ? "VALID" : "BLOCKED";
}

function lateralEscapeCandidates(
  frame: SafetyGuardianDebugFrame | null,
): LateralEscapeSideDebug[] {
  const candidates = frame?.lateral_escape?.candidates ?? [];
  if (candidates.length > 0) {
    return candidates;
  }
  return [
    frame?.lateral_escape?.left,
    frame?.lateral_escape?.right,
  ].filter((candidate): candidate is LateralEscapeSideDebug => candidate != null);
}

function candidateLabel(candidate: LateralEscapeSideDebug): string {
  const direction = formatText(candidate.direction).replace("-", "");
  const shift = formatNumber(candidate.lateral_shift_m);
  return `${direction || "CAND"} ${shift}m`;
}

function candidateId(candidate: LateralEscapeSideDebug, index: number): string {
  return (
    candidate.candidate_id ??
    `${candidate.direction ?? "CAND"}:${formatNumber(candidate.lateral_shift_m)}:${index}`
  );
}

function padNumber(value: number, width: number): string {
  return String(value).padStart(width, "0");
}

function formatLogTime(timestampSec: number | null | undefined): string {
  if (timestampSec == null || !Number.isFinite(timestampSec)) {
    return "-";
  }
  const date = new Date(timestampSec * 1000);
  return `${date.getFullYear()}-${padNumber(date.getMonth() + 1, 2)}-${padNumber(
    date.getDate(),
    2,
  )} ${padNumber(date.getHours(), 2)}:${padNumber(
    date.getMinutes(),
    2,
  )}:${padNumber(date.getSeconds(), 2)}.${padNumber(
    date.getMilliseconds(),
    3,
  )}`;
}

function formatFileTimestamp(timestamp: string | null): string {
  if (timestamp == null || timestamp.trim() === "") {
    return "-";
  }
  const date = new Date(timestamp);
  if (Number.isNaN(date.getTime())) {
    return timestamp;
  }
  return `${date.getFullYear()}-${padNumber(date.getMonth() + 1, 2)}-${padNumber(
    date.getDate(),
    2,
  )} ${padNumber(date.getHours(), 2)}:${padNumber(
    date.getMinutes(),
    2,
  )}:${padNumber(date.getSeconds(), 2)}`;
}

function topicShortName(name: string): string {
  return name;
}

function topicStateClass(
  received: boolean | null | undefined,
  stale: boolean | null | undefined,
): string {
  if (received !== true) {
    return "topic-row missing";
  }
  return stale === true ? "topic-row stale" : "topic-row live";
}

function formatDurationSec(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  const sign = value < 0 ? "-" : "";
  const absValue = Math.abs(value);
  const minutes = Math.floor(absValue / 60);
  const seconds = absValue - minutes * 60;
  return `${sign}${minutes}:${seconds.toFixed(3).padStart(6, "0")}`;
}

function frameTimestampSec(
  frame: SafetyGuardianDebugFrame | null | undefined,
): number | null {
  const timestamp = frame?.timestamp_sec;
  return Number.isFinite(timestamp) ? Number(timestamp) : null;
}

function buildTimeline(frames: SafetyGuardianDebugFrame[]): TimelinePoint[] {
  const timeline: TimelinePoint[] = [];
  let lastTimeSec = -Infinity;
  frames.forEach((frame, index) => {
    const timeSec = frameTimestampSec(frame);
    if (timeSec == null || timeSec < lastTimeSec) {
      return;
    }
    timeline.push({ index, timeSec });
    lastTimeSec = timeSec;
  });
  return timeline;
}

function estimateFrameStepSec(frames: SafetyGuardianDebugFrame[]): number {
  const deltas: number[] = [];
  let previousTimeSec: number | null = null;
  frames.forEach((frame) => {
    const timeSec = frameTimestampSec(frame);
    if (timeSec == null) {
      return;
    }
    if (previousTimeSec != null) {
      const delta = timeSec - previousTimeSec;
      if (delta > 1.0e-4 && delta < 5.0) {
        deltas.push(delta);
      }
    }
    previousTimeSec = timeSec;
  });
  if (deltas.length === 0) {
    return 0.1;
  }
  const sorted = [...deltas].sort((left, right) => left - right);
  return sorted[Math.floor(sorted.length / 2)];
}

function buildPlaybackTimeline(
  frames: SafetyGuardianDebugFrame[],
): TimelinePoint[] {
  if (frames.length === 0) {
    return [];
  }

  const estimatedStepSec = estimateFrameStepSec(frames);
  const timeline: TimelinePoint[] = new Array(frames.length);
  let groupBegin = 0;
  let previousOutputTimeSec = -Infinity;

  while (groupBegin < frames.length) {
    const groupTimeSec = frameTimestampSec(frames[groupBegin]);
    let groupEnd = groupBegin + 1;
    while (
      groupTimeSec != null &&
      groupEnd < frames.length &&
      frameTimestampSec(frames[groupEnd]) === groupTimeSec
    ) {
      ++groupEnd;
    }

    const nextGroupTimeSec =
      groupEnd < frames.length ? frameTimestampSec(frames[groupEnd]) : null;
    const groupSize = groupEnd - groupBegin;
    const groupStartTimeSec =
      groupTimeSec != null && groupTimeSec >= previousOutputTimeSec
        ? groupTimeSec
        : Number.isFinite(previousOutputTimeSec)
          ? previousOutputTimeSec + estimatedStepSec
          : groupBegin * estimatedStepSec;
    const groupSpanSec =
      nextGroupTimeSec != null && nextGroupTimeSec > groupStartTimeSec
        ? nextGroupTimeSec - groupStartTimeSec
        : estimatedStepSec * groupSize;
    const stepSec = groupSpanSec / groupSize;

    for (let index = groupBegin; index < groupEnd; ++index) {
      const timeSec = groupStartTimeSec + (index - groupBegin) * stepSec;
      timeline[index] = { index, timeSec };
      previousOutputTimeSec = timeSec;
    }
    groupBegin = groupEnd;
  }
  return timeline;
}

function isPlaybackReadyFrame(frame: SafetyGuardianDebugFrame): boolean {
  if (frame.ego?.valid !== true) {
    return false;
  }
  const planningCount = Math.max(
    frame.planning_trajectory?.length ?? 0,
    frame.control_adjusted_planning_trajectory?.length ?? 0,
    frame.ego_predicted_trajectory?.samples?.length ?? 0,
    frame.ego_predicted_trajectory?.path_points?.length ?? 0,
  );
  const hasWorldModelGeometry =
    (frame.prediction_obstacles?.length ?? 0) > 0 ||
    (frame.occ_polygons?.length ?? 0) > 0 ||
    (frame.static_occ_polygons?.length ?? 0) > 0 ||
    (frame.dynamic_occ_polygons?.length ?? 0) > 0 ||
    (frame.lane_lines?.length ?? 0) > 0;
  return (
    planningCount >= 2 &&
    hasWorldModelGeometry
  );
}

function trimLeadingWarmupFrames(
  frames: SafetyGuardianDebugFrame[],
): { frames: SafetyGuardianDebugFrame[]; skipped: number } {
  const firstReadyIndex = frames.findIndex(isPlaybackReadyFrame);
  if (firstReadyIndex <= 0) {
    return { frames, skipped: 0 };
  }
  return { frames: frames.slice(firstReadyIndex), skipped: firstReadyIndex };
}

function findTimelineTime(
  timeline: TimelinePoint[],
  frameIndex: number,
): number | null {
  if (timeline.length === 0) {
    return null;
  }
  let fallback = timeline[0];
  for (const point of timeline) {
    if (point.index === frameIndex) {
      return point.timeSec;
    }
    if (point.index <= frameIndex) {
      fallback = point;
    }
  }
  return fallback.timeSec;
}

function findFrameIndexAtTime(
  timeline: TimelinePoint[],
  targetTimeSec: number,
): number {
  if (timeline.length === 0) {
    return 0;
  }
  let low = 0;
  let high = timeline.length - 1;
  let result = timeline[0];
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    const point = timeline[middle];
    if (point.timeSec <= targetTimeSec) {
      result = point;
      low = middle + 1;
    } else {
      high = middle - 1;
    }
  }
  return result.index;
}

function planningHorizonM(frame: SafetyGuardianDebugFrame | null): number | null {
  if (frame == null || frame.planning_trajectory.length === 0) {
    return null;
  }
  const sValues = frame.planning_trajectory
    .map((point) => point.s)
    .filter((value): value is number => Number.isFinite(value));
  if (sValues.length === 0) {
    return null;
  }
  return Math.max(...sValues) - Math.min(...sValues);
}

function nearestEvidence(
  frame: SafetyGuardianDebugFrame | null,
): {
  source: string;
  severity: string;
  targetId: string;
  metricLabel: string;
  metricValue: number | null;
  metricUnit: string;
  metricDescription: string;
  ttcSec: number | null;
  reason: string;
} | null {
  const evidences = frame?.risk_evidences ?? [];
  if (evidences.length === 0) {
    return null;
  }
  const sorted = [...evidences].sort((left, right) => {
    const leftDistance = metricSortValue(evidencePrimaryMetric(left).value);
    const rightDistance = metricSortValue(evidencePrimaryMetric(right).value);
    return leftDistance - rightDistance;
  });
  const evidence = sorted[0];
  const metric = evidencePrimaryMetric(evidence);
  return {
    source: evidence.source,
    severity: evidence.severity,
    targetId: evidence.target_id,
    metricLabel: metric.label,
    metricValue: metric.value,
    metricUnit: metric.unit,
    metricDescription: metric.description,
    ttcSec: evidence.ttc_sec,
    reason: evidence.reason,
  };
}

function selectPrimaryEvidence(
  frame: SafetyGuardianDebugFrame | null,
  targetId: string,
): RiskEvidenceDebug | null {
  const evidences = frame?.risk_evidences ?? [];
  if (evidences.length === 0) {
    return null;
  }
  const matched = targetId
    ? evidences.filter((item) => item.target_id === targetId)
    : evidences;
  const candidates = matched.length > 0 ? matched : evidences;
  return [...candidates].sort((left, right) => {
    const leftDistance = metricSortValue(evidencePrimaryMetric(left).value);
    const rightDistance = metricSortValue(evidencePrimaryMetric(right).value);
    return leftDistance - rightDistance;
  })[0];
}

function selectPrimaryThreshold(
  comparisons: ThresholdComparisonDebug[],
  evidence: RiskEvidenceDebug | null,
): ThresholdComparisonDebug | null {
  if (comparisons.length === 0) {
    return null;
  }
  if (evidence == null) {
    return comparisons[0];
  }
  return (
    comparisons.find(
      (item) =>
        item.source === evidence.source && item.target_id === evidence.target_id,
    ) ??
    comparisons.find((item) => item.source === evidence.source) ??
    comparisons[0]
  );
}

function buildRiskSummaryText(
  frame: SafetyGuardianDebugFrame | null,
  evidence: RiskEvidenceDebug | null,
  metric: ReturnType<typeof evidencePrimaryMetric> | null,
  reasonFields: ReasonField[],
): string {
  if (frame == null) {
    return "-";
  }
  if (frame.risk.severity === "NONE") {
    return "No active risk";
  }
  const trigger = reasonFieldValue(reasonFields, "trigger_type");
  const riskDistance =
    reasonFieldValue(reasonFields, "risk_distance_m") ??
    (metric != null
      ? `${formatNumber(metric.value)} ${metric.unit}`.trim()
      : null);
  const brakeFeasible = reasonFieldValue(reasonFields, "brake_feasible");
  const parts = [
    trigger != null
      ? `${formatText(evidence?.source ?? frame.risk.source)} ${trigger}`
      : `${formatText(evidence?.source ?? frame.risk.source)} risk`,
    riskDistance != null ? `distance ${riskDistance}` : null,
    brakeFeasible != null ? `brake ${brakeFeasible === "true" ? "feasible" : "infeasible"}` : null,
  ].filter((part): part is string => part != null && part !== "");
  return parts.join(", ");
}

function buildKeyEvidenceFields(
  evidence: RiskEvidenceDebug | null,
  metric: ReturnType<typeof evidencePrimaryMetric> | null,
  reasonFields: ReasonField[],
): ReasonField[] {
  const fields: ReasonField[] = [];
  const push = (key: string, label: string, value: string | null | undefined) => {
    if (value == null || value === "" || value === "-") {
      return;
    }
    fields.push({ key, label, value });
  };
  const parsed = (key: string) => reasonFieldValue(reasonFields, key);

  push("trigger_type", "trigger", parsed("trigger_type"));
  push("target", "target", evidence?.target_id ?? parsed("occ_polygon_index"));
  push(
    "metric",
    metric?.label ?? "metric",
    metric != null ? `${formatNumber(metric.value)} ${metric.unit}`.trim() : null,
  );
  push("contour_distance_m", "contour distance", parsed("contour_distance_m"));
  push(
    "buffered_contour_distance_m",
    "buffered contour distance",
    parsed("buffered_contour_distance_m"),
  );
  push(
    "stop_corridor_distance_m",
    "stop corridor distance",
    parsed("stop_corridor_distance_m"),
  );
  push("occ_dynamic", "dynamic", parsed("occ_dynamic"));
  push("occ_v", "OCC velocity", parsed("occ_v"));
  push("path_s_range", "path s", parsed("path_s_range"));
  push("brake_feasible", "brake feasible", parsed("brake_feasible"));
  push("required_decel_mps2", "required decel", parsed("required_decel_mps2"));
  return fields;
}

function actionSnapshotText(action: Partial<ActionDebug> | null | undefined): string {
  const brake = action?.emergency_brake === true;
  const steer = action?.emergency_steering === true;
  if (brake && steer) {
    return "BRAKE + STEER";
  }
  if (brake) {
    return "BRAKE";
  }
  if (steer) {
    return "STEER";
  }
  return "NONE";
}

function actionSnapshotDetail(
  action: Partial<ActionDebug> | null | undefined,
): string {
  const details: string[] = [];
  if (action?.decelerate_isvalid === true) {
    details.push(`${formatNumber(action.decelerate)} m/s2`);
  }
  if (action?.steering_isvalid === true) {
    details.push(`${formatNumber(action.steering)} deg`);
  }
  return details.length > 0 ? details.join(" / ") : "-";
}

function buildRiskEvidenceFields(
  _frame: SafetyGuardianDebugFrame,
  evidence: RiskEvidenceDebug,
  metric: ReturnType<typeof evidencePrimaryMetric>,
): ReasonField[] {
  return [
    { key: "target", label: "target", value: evidence.target_id || "-" },
    {
      key: "metric",
      label: metric.label,
      value: `${formatNumber(metric.value)} ${metric.unit}`.trim(),
    },
    { key: "ttc", label: "TTC", value: `${formatNumber(evidence.ttc_sec)} s` },
  ];
}

function selectionEvidence(
  frame: SafetyGuardianDebugFrame | null,
  selection: DebugSelectionTarget | null,
): RiskEvidenceDebug[] {
  if (frame == null || selection == null) {
    return [];
  }
  const targetId = String(selection.targetId ?? selection.id ?? "");
  if (targetId === "") {
    return [];
  }
  return (frame.risk_evidences ?? []).filter(
    (evidence) => String(evidence.target_id ?? "") === targetId,
  );
}

function selectionThresholds(
  frame: SafetyGuardianDebugFrame | null,
  evidences: RiskEvidenceDebug[],
): ThresholdComparisonDebug[] {
  if (frame == null || evidences.length === 0) {
    return [];
  }
  return (frame.threshold_comparisons ?? []).filter((comparison) =>
    evidences.some(
      (evidence) =>
        comparison.source === evidence.source &&
        comparison.target_id === evidence.target_id,
    ),
  );
}

function selectionCandidate(
  candidates: LateralEscapeSideDebug[],
  selection: DebugSelectionTarget | null,
): LateralEscapeSideDebug | null {
  if (selection?.kind !== "lateral_escape_candidate") {
    return null;
  }
  return (
    candidates.find(
      (candidate, index) =>
        candidateId(candidate, index) === selection.candidateId ||
        candidateId(candidate, index) === selection.id,
    ) ?? null
  );
}

function isMeaningfulMetric(value: number | null | undefined): boolean {
  return Number.isFinite(value) && Math.abs(Number(value)) < 1.0e8;
}

function firstFiniteMetric(...values: Array<number | null | undefined>) {
  for (const value of values) {
    if (isMeaningfulMetric(value)) {
      return Number(value);
    }
  }
  return null;
}

function metricSortValue(value: number | null): number {
  return Number.isFinite(value) ? Number(value) : Number.POSITIVE_INFINITY;
}

function evidencePrimaryMetric(evidence: RiskEvidenceDebug): {
  label: string;
  value: number | null;
  unit: string;
  description: string;
} {
  switch (String(evidence.source ?? "")) {
    case "COLLISION":
      return {
        label: isMeaningfulMetric(evidence.buffered_contour_distance_m)
          ? "buffered contour distance"
          : "contour distance",
        value: firstFiniteMetric(
          evidence.buffered_contour_distance_m,
          evidence.contour_distance_m,
          evidence.center_distance_m,
        ),
        unit: "m",
        description:
          "Prediction collision distance between the ego and obstacle contours.",
      };
    case "OCC_COLLISION":
      return {
        label: "buffered contour distance",
        value: firstFiniteMetric(
          evidence.buffered_contour_distance_m,
          evidence.contour_distance_m,
        ),
        unit: "m",
        description:
          "Nearest contour distance after applying the OCC ego buffer.",
      };
    case "PLATOON":
      return {
        label: "longitudinal distance",
        value: evidence.longitudinal_distance_m ?? null,
        unit: "m",
        description:
          "Longitudinal spacing to the platoon target or lead vehicle.",
      };
    default:
      return {
        label: "primary metric",
        value: firstFiniteMetric(
          evidence.center_distance_m,
          evidence.contour_distance_m,
          evidence.longitudinal_distance_m,
        ),
        unit: "m",
        description:
          "Source-specific primary risk metric; see reason text for details.",
      };
  }
}

function thresholdMetricLabel(source: string, metric: string): string {
  const normalizedSource = String(source ?? "");
  const normalizedMetric = String(metric ?? "").toLowerCase();
  if (normalizedSource === "COLLISION" && normalizedMetric === "contour_distance") {
    return "contour distance";
  }
  if (normalizedSource === "OCC_COLLISION" && normalizedMetric === "contour_distance") {
    return "buffered contour distance";
  }
  if (normalizedSource === "PLATOON" && normalizedMetric === "longitudinal_distance") {
    return "longitudinal distance";
  }
  if (normalizedMetric === "ttc") {
    return "TTC";
  }
  return normalizedMetric || "metric";
}

export function App(): JSX.Element {
  const [frames, setFrames] = useState<SafetyGuardianDebugFrame[]>([]);
  const [currentIndex, setCurrentIndex] = useState(0);
  const [isPlaying, setIsPlaying] = useState(false);
  const [playbackSpeed, setPlaybackSpeed] =
    useState<(typeof playbackSpeeds)[number]>(1);
  const [layers, setLayers] = useState<LayerVisibility>(defaultLayers);
  const [status, setStatus] = useState("loading log");
  const [isReloadingDebugLog, setIsReloadingDebugLog] = useState(false);
  const [debugLogMetadata, setDebugLogMetadata] = useState<DebugLogMetadata>({
    sourcePath: "loading...",
    timestamp: null,
    timestampKind: "unknown",
  });
  const [showAnalysis, setShowAnalysis] = useState(false);
  const [showDebugInfo, setShowDebugInfo] = useState(true);
  const [showCustomPlots, setShowCustomPlots] = useState(false);
  const [inspectorOwner, setInspectorOwner] =
    useState<InspectorOwner>("all");
  const [selectedLateralEscapeCandidateId, setSelectedLateralEscapeCandidateId] =
    useState<string | null>(null);
  const [selectedDebugTarget, setSelectedDebugTarget] =
    useState<DebugSelectionTarget | null>(null);
  const [predictionTimeResetToken, setPredictionTimeResetToken] = useState(0);
  const [collapsedTaskTraceStages, setCollapsedTaskTraceStages] = useState<
    Record<string, boolean>
  >({});
  const [collapsedInspectorSections, setCollapsedInspectorSections] = useState<
    Record<InspectorSectionKey, boolean>
  >(defaultCollapsedInspectorSections);
  const [debugCopyRange, setDebugCopyRange] = useState<DebugCopyRange>({
    before: 5,
    after: 5,
  });
  const [copyRangeMode, setCopyRangeMode] = useState(false);
  const [copyStatus, setCopyStatus] = useState("");
  const [selectedDebugCopySizeText, setSelectedDebugCopySizeText] =
    useState("0 lines · 0 B");
  const currentIndexRef = useRef(0);
  const chartPreviewBaseIndexRef = useRef<number | null>(null);
  const copyStatusTimerRef = useRef<number | null>(null);
  const copySizeTimerRef = useRef<number | null>(null);
  const worldViewRef = useRef<PixiWorldViewHandle | null>(null);
  const frameStepHoldRef = useRef<{
    holdTimeoutId: number | null;
    repeatIntervalId: number | null;
    suppressNextClick: boolean;
  }>({
    holdTimeoutId: null,
    repeatIntervalId: null,
    suppressNextClick: false,
  });

  const timeline = useMemo(() => buildTimeline(frames), [frames]);
  const monotonicPlaybackTimeline = useMemo(
    () => buildPlaybackTimeline(frames),
    [frames],
  );
  const playbackTimeline = useMemo(() => {
    const ready = monotonicPlaybackTimeline.filter((point) =>
      isPlaybackReadyFrame(frames[point.index]),
    );
    return ready.length > 1 ? ready : monotonicPlaybackTimeline;
  }, [frames, monotonicPlaybackTimeline]);
  const riskAnalysis = useMemo(() => analyzeDebugFrames(frames), [frames]);

  useEffect(() => {
    currentIndexRef.current = currentIndex;
  }, [currentIndex]);

  useEffect(() => {
    void loadDefaultDebugLog()
      .then((loadedLog) => {
        const prepared = trimLeadingWarmupFrames(loadedLog.frames);
        setFrames(prepared.frames);
        setDebugLogMetadata(loadedLog.metadata);
        currentIndexRef.current = 0;
        setCurrentIndex(0);
        setIsPlaying(false);
        setStatus(
          `debug frames loaded: ${prepared.frames.length} frames` +
            (prepared.skipped > 0
              ? ` / skipped ${prepared.skipped} warmup`
              : ""),
        );
      })
      .catch((error: unknown) => {
        setStatus(error instanceof Error ? error.message : String(error));
      });
  }, []);

  useEffect(() => {
    if (!isPlaying || frames.length <= 1 || playbackTimeline.length <= 1) {
      return;
    }

    let animationFrameId = 0;
    const playbackStartWallMs = performance.now();
    const firstLogTimeSec = playbackTimeline[0].timeSec;
    const lastLogTimeSec = playbackTimeline[playbackTimeline.length - 1].timeSec;
    const logDurationSec = Math.max(0.001, lastLogTimeSec - firstLogTimeSec);
    const playbackStartLogTimeSec =
      findTimelineTime(playbackTimeline, currentIndexRef.current) ??
      frameTimestampSec(frames[currentIndexRef.current]) ??
      firstLogTimeSec;

    const tick = (timeMs: number) => {
      const elapsedSec =
        ((timeMs - playbackStartWallMs) / 1000) * playbackSpeed;
      let targetLogTimeSec = playbackStartLogTimeSec + elapsedSec;
      if (targetLogTimeSec > lastLogTimeSec) {
        targetLogTimeSec =
          firstLogTimeSec +
          ((targetLogTimeSec - firstLogTimeSec) % logDurationSec);
      }

      const nextIndex = findFrameIndexAtTime(playbackTimeline, targetLogTimeSec);
      if (nextIndex !== currentIndexRef.current) {
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
      }

      animationFrameId = window.requestAnimationFrame(tick);
    };

    animationFrameId = window.requestAnimationFrame(tick);
    return () => window.cancelAnimationFrame(animationFrameId);
  }, [frames, isPlaying, playbackSpeed, playbackTimeline]);

  const currentFrame = frames[currentIndex] ?? null;
  const activeAlarms = useMemo(
    () => activeAlarmChannels(currentFrame?.safety_codriver?.alarms),
    [currentFrame],
  );
  const displayFrame = useMemo(
    () => (currentFrame == null ? null : adaptDisplayFrame(currentFrame)),
    [currentFrame],
  );
  const currentDebugCopyBounds = useMemo(
    () => debugCopyBounds(currentIndex, frames, debugCopyRange),
    [currentIndex, frames, debugCopyRange],
  );
  const selectedDebugCopyFrames = useMemo(
    () =>
      frames.slice(
        currentDebugCopyBounds.startIndex,
        currentDebugCopyBounds.endIndex + 1,
      ),
    [frames, currentDebugCopyBounds.endIndex, currentDebugCopyBounds.startIndex],
  );
  useEffect(() => {
    if (copySizeTimerRef.current != null) {
      window.clearTimeout(copySizeTimerRef.current);
    }
    const framesToMeasure = selectedDebugCopyFrames;
    copySizeTimerRef.current = window.setTimeout(() => {
      const jsonl = framesToJsonl(framesToMeasure);
      setSelectedDebugCopySizeText(
        `${framesToMeasure.length} lines · ${formatByteSize(
          jsonByteSize(jsonl),
        )}`,
      );
      copySizeTimerRef.current = null;
    }, copyRangeMode ? 120 : 250);
    return () => {
      if (copySizeTimerRef.current != null) {
        window.clearTimeout(copySizeTimerRef.current);
        copySizeTimerRef.current = null;
      }
    };
  }, [copyRangeMode, selectedDebugCopyFrames]);
  const capabilityLimitsDecision =
    currentFrame?.capability_limits_decision ??
    currentFrame?.safety_envelope_decision ??
    null;
  const currentLateralEscapeCandidates = useMemo(
    () => lateralEscapeCandidates(currentFrame),
    [currentFrame],
  );
  const activeLateralEscapeCandidateId =
    selectedLateralEscapeCandidateId ??
    currentFrame?.lateral_escape?.selected_candidate_id ??
    currentLateralEscapeCandidates.find((candidate) => candidate.selected === true)
      ?.candidate_id ??
    currentLateralEscapeCandidates.find((candidate) => candidate.valid === true)
      ?.candidate_id ??
    null;
  const maxIndex = Math.max(0, frames.length - 1);
  const currentLogTimeSec = frameTimestampSec(currentFrame);
  const firstLogTimeSec = timeline[0]?.timeSec ?? null;
  const lastLogTimeSec = timeline[timeline.length - 1]?.timeSec ?? null;
  const relativeLogTimeSec =
    currentLogTimeSec != null && firstLogTimeSec != null
      ? currentLogTimeSec - firstLogTimeSec
      : null;
  const logDurationSec =
    firstLogTimeSec != null && lastLogTimeSec != null
      ? lastLogTimeSec - firstLogTimeSec
      : null;
  const nearestRiskEvidence = nearestEvidence(currentFrame);
  const staleTopics = currentFrame?.input_health?.stale_topics ?? [];
  const topicStates = (currentFrame?.topic_states ?? []).filter(
    (topic) => !hiddenTopicNames.has(topic.name),
  );
  const decisionTarget = String(nearestRiskEvidence?.targetId ?? "");
  const decisionEvidence = (currentFrame?.risk_evidences ?? []).filter(
    (item) => decisionTarget.length === 0 || item.target_id === decisionTarget,
  );
  const primaryRiskEvidence = selectPrimaryEvidence(currentFrame, decisionTarget);
  const primaryRiskMetric =
    primaryRiskEvidence == null
      ? null
      : evidencePrimaryMetric(primaryRiskEvidence);
  const primaryRiskReason =
    primaryRiskEvidence?.reason ?? currentFrame?.risk.reason ?? "";
  const primaryRiskReasonFields = parseReasonFields(primaryRiskReason);
  const primaryRiskSummaryText = buildRiskSummaryText(
    currentFrame,
    primaryRiskEvidence,
    primaryRiskMetric,
    primaryRiskReasonFields,
  );
  const primaryKeyEvidenceFields = buildKeyEvidenceFields(
    primaryRiskEvidence,
    primaryRiskMetric,
    primaryRiskReasonFields,
  );
  const primaryRiskThreshold = selectPrimaryThreshold(
    currentFrame?.threshold_comparisons ?? [],
    primaryRiskEvidence,
  );
  const selectedTargetEvidences = selectionEvidence(
    currentFrame,
    selectedDebugTarget,
  );
  const selectedTargetThresholds = selectionThresholds(
    currentFrame,
    selectedTargetEvidences,
  );
  const selectedTargetCandidate = selectionCandidate(
    currentLateralEscapeCandidates,
    selectedDebugTarget,
  );
  const taskTraceGroups = useMemo(
    () => buildTaskTraceGroups(currentFrame?.task_trace ?? []),
    [currentFrame],
  );
  const validLateralEscapeCandidateCount = currentLateralEscapeCandidates.filter(
    (candidate) => candidate.valid === true,
  ).length;
  const finalActionText = actionSnapshotText(currentFrame?.action);
  const slowestTaskTraceGroup =
    taskTraceGroups.length === 0
      ? null
      : [...taskTraceGroups].sort(
          (left, right) =>
            (taskTraceGroupDurationMs(right) ?? -1) -
            (taskTraceGroupDurationMs(left) ?? -1),
        )[0];
  const slowestTaskDurationMs =
    slowestTaskTraceGroup == null
      ? null
      : taskTraceGroupDurationMs(slowestTaskTraceGroup);
  const failedTaskTraceGroupCount = taskTraceGroups.filter(
    (group) => !taskTraceGroupSuccess(group),
  ).length;
  const toggleTaskTraceStage = (stageName: string) => {
    setCollapsedTaskTraceStages((current) => ({
      ...current,
      [stageName]: !current[stageName],
    }));
  };

  const toggleInspectorSection = (sectionKey: InspectorSectionKey) => {
    setCollapsedInspectorSections((current) => ({
      ...current,
      [sectionKey]: !current[sectionKey],
    }));
  };

  const handleDebugTargetSelect = (target: DebugSelectionTarget | null) => {
    setSelectedDebugTarget(target);
    if (target?.kind === "lateral_escape_candidate") {
      setSelectedLateralEscapeCandidateId(target.candidateId ?? target.id);
    }
    setCollapsedInspectorSections((current) => ({
      ...current,
      selectionDetail: false,
      candidateDecisions:
        target?.kind === "lateral_escape_candidate"
          ? false
          : current.candidateDecisions,
      riskDetails:
        target != null && target.kind !== "lateral_escape_candidate"
          ? false
          : current.riskDetails,
    }));
  };

  useEffect(() => {
    const candidateIds = new Set(
      currentLateralEscapeCandidates
        .map((candidate, index) => candidateId(candidate, index))
        .filter((id) => id.trim() !== ""),
    );
    if (
      selectedLateralEscapeCandidateId != null &&
      !candidateIds.has(selectedLateralEscapeCandidateId)
    ) {
      setSelectedLateralEscapeCandidateId(null);
    }
  }, [currentLateralEscapeCandidates, selectedLateralEscapeCandidateId]);
  const sourceSummary = useMemo(() => {
    const totalRisk = frames.filter(
      (frame) => frame.risk.severity !== "NONE",
    ).length;
    return `${frames.length} frames / ${totalRisk} risk`;
  }, [frames]);

  const applyLoadedDebugLog = (
    framesToApply: SafetyGuardianDebugFrame[],
    metadata: DebugLogMetadata,
    statusPrefix?: string,
  ) => {
    const prepared = trimLeadingWarmupFrames(framesToApply);
    setFrames(prepared.frames);
    setDebugLogMetadata(metadata);
    currentIndexRef.current = 0;
    setCurrentIndex(0);
    setIsPlaying(false);
    setPredictionTimeResetToken((token) => token + 1);
    const prefix = statusPrefix ?? "debug frames loaded";
    setStatus(
      `${prefix}: ${prepared.frames.length} frames` +
        (prepared.skipped > 0
          ? ` / skipped ${prepared.skipped} warmup`
          : ""),
    );
  };

  const reloadDebugLog = async () => {
    if (isReloadingDebugLog) {
      return;
    }
    setIsReloadingDebugLog(true);
    setStatus("reloading log...");
    try {
      const loadedLog = await loadDefaultDebugLog();
      applyLoadedDebugLog(loadedLog.frames, loadedLog.metadata, "reloaded");
    } catch (error) {
      setStatus(error instanceof Error ? error.message : String(error));
    } finally {
      setIsReloadingDebugLog(false);
    }
  };

  const handleFile = async (event: ChangeEvent<HTMLInputElement>) => {
    const file = event.target.files?.[0];
    if (file == null) {
      return;
    }
    try {
      const loadedFrames = await readDebugFile(file);
      applyLoadedDebugLog(
        loadedFrames,
        {
          sourcePath: file.name,
          timestamp:
            Number.isFinite(file.lastModified) && file.lastModified > 0
              ? new Date(file.lastModified).toISOString()
              : null,
          timestampKind: "modified",
        },
        file.name,
      );
    } catch (error) {
      setStatus(error instanceof Error ? error.message : String(error));
    }
  };

  const updateLayer = (key: FlatLayerKey, value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      [key]: value,
    }));
  };

  const updateEgoRegionMapEnabled = (value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      egoRegionMap: {
        ...previous.egoRegionMap,
        enabled: value,
      },
    }));
  };

  const updateEgoRegionLayer = (region: EgoRegionName, value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      egoRegionMap: {
        ...previous.egoRegionMap,
        regions: {
          ...previous.egoRegionMap.regions,
          [region]: value,
        },
      },
    }));
  };

  const selectFrame = (index: number) => {
    setIsPlaying(false);
    setPredictionTimeResetToken((token) => token + 1);
    const nextIndex = clampIndex(index, frames);
    currentIndexRef.current = nextIndex;
    setCurrentIndex(nextIndex);
  };

  const stepFrame = (direction: number) => {
    selectFrame(currentIndexRef.current + direction);
  };

  const togglePlayback = () => {
    setPredictionTimeResetToken((token) => token + 1);
    setIsPlaying((playing) => !playing);
  };

  const stopFrameStepHold = () => {
    const hold = frameStepHoldRef.current;
    if (hold.holdTimeoutId != null) {
      window.clearTimeout(hold.holdTimeoutId);
      hold.holdTimeoutId = null;
    }
    if (hold.repeatIntervalId != null) {
      window.clearInterval(hold.repeatIntervalId);
      hold.repeatIntervalId = null;
    }
  };

  const startFrameStepHold = (
    direction: number,
    event: PointerEvent<HTMLButtonElement>,
  ) => {
    if (event.button !== 0 || frames.length === 0) {
      return;
    }
    stopFrameStepHold();
    frameStepHoldRef.current.suppressNextClick = false;
    frameStepHoldRef.current.holdTimeoutId = window.setTimeout(() => {
      frameStepHoldRef.current.suppressNextClick = true;
      stepFrame(direction);
      frameStepHoldRef.current.repeatIntervalId = window.setInterval(() => {
        stepFrame(direction);
      }, 100);
    }, 1000);
  };

  const handleFrameStepClick = (direction: number) => {
    if (frameStepHoldRef.current.suppressNextClick) {
      frameStepHoldRef.current.suppressNextClick = false;
      return;
    }
    stepFrame(direction);
  };

  useEffect(() => () => stopFrameStepHold(), []);

  const beginChartPreview = () => {
    if (chartPreviewBaseIndexRef.current == null) {
      chartPreviewBaseIndexRef.current = currentIndexRef.current;
    }
  };

  const previewChartFrame = (index: number) => {
    const nextIndex = clampIndex(index, frames);
    currentIndexRef.current = nextIndex;
    setCurrentIndex(nextIndex);
  };

  const selectChartFrame = (index: number) => {
    chartPreviewBaseIndexRef.current = null;
    selectFrame(index);
  };

  const endChartPreview = () => {
    const baseIndex = chartPreviewBaseIndexRef.current;
    chartPreviewBaseIndexRef.current = null;
    if (baseIndex == null) {
      return;
    }
    const nextIndex = clampIndex(baseIndex, frames);
    currentIndexRef.current = nextIndex;
    setCurrentIndex(nextIndex);
  };

  const showCopyStatus = (message: string) => {
    if (copyStatusTimerRef.current != null) {
      window.clearTimeout(copyStatusTimerRef.current);
    }
    setCopyStatus(message);
    copyStatusTimerRef.current = window.setTimeout(() => {
      setCopyStatus("");
      copyStatusTimerRef.current = null;
    }, 2500);
  };

  const updateDebugCopyRange = (range: DebugCopyRange) => {
    setDebugCopyRange({
      before: Math.max(0, Math.round(range.before)),
      after: Math.max(0, Math.round(range.after)),
    });
  };

  const toggleCopyRangeMode = () => {
    setCopyRangeMode((enabled) => !enabled);
  };

  const copyJsonlFrames = async (
    framesToCopy: SafetyGuardianDebugFrame[],
    copiedLabel: string,
  ) => {
    if (framesToCopy.length === 0) {
      showCopyStatus("nothing to copy");
      return;
    }
    try {
      await writeTextToClipboard(framesToJsonl(framesToCopy));
      showCopyStatus(copiedLabel);
    } catch (error) {
      showCopyStatus(
        error instanceof Error ? error.message : "clipboard copy failed",
      );
    }
  };

  const copyCurrentFrame = () => {
    if (currentFrame == null) {
      showCopyStatus("nothing to copy");
      return;
    }
    void copyJsonlFrames(
      [currentFrame],
      `copied frame ${currentFrame.frame_index}`,
    );
  };

  const copySelectedRange = () => {
    const startFrame =
      frames[currentDebugCopyBounds.startIndex]?.frame_index ?? 0;
    const endFrame = frames[currentDebugCopyBounds.endIndex]?.frame_index ?? 0;
    if (selectedDebugCopyFrames.length === 0) {
      showCopyStatus("nothing to copy");
      return;
    }
    void writeTextToClipboard(framesToJsonl(selectedDebugCopyFrames))
      .then(() => {
        showCopyStatus(`copied frames ${startFrame}-${endFrame}`);
      })
      .catch((error: unknown) => {
        showCopyStatus(
          error instanceof Error ? error.message : "clipboard copy failed",
        );
      });
  };

  useEffect(
    () => () => {
      if (copyStatusTimerRef.current != null) {
        window.clearTimeout(copyStatusTimerRef.current);
      }
    },
    [],
  );

  return (
    <main className="app-shell">
      <section className="topbar">
        <div>
          <h1>SafetyGuardian</h1>
          <div className="subtle">{sourceSummary}</div>
          {displayFrame == null ? null : (
            <div
              className={
                displayFrame.status === "ego_unavailable"
                  ? "display-frame-status warning"
                  : "display-frame-status"
              }
              title={displayFrame.message}
            >
              {displayFrame.status === "ego_unavailable"
                ? "DISPLAY: EGO LOCALIZATION UNAVAILABLE"
                : displayFrame.status === "world"
                  ? "DISPLAY: WORLD"
                  : "DISPLAY: VEHICLE INPUTS → WORLD"}
            </div>
          )}
        </div>
        <div className="debug-log-info" title={debugLogMetadata.sourcePath}>
          <span className="debug-log-label">JSONL</span>
          <span className="debug-log-path">{debugLogMetadata.sourcePath}</span>
          <span className="debug-log-time">
            {debugLogMetadata.timestampKind === "created"
              ? "创建时间"
              : debugLogMetadata.timestampKind === "modified"
                ? "修改时间"
                : "文件时间"}
            ：{formatFileTimestamp(debugLogMetadata.timestamp)}
          </span>
          <button
            className="debug-log-reload"
            disabled={isReloadingDebugLog}
            onClick={() => {
              void reloadDebugLog();
            }}
            title="重新加载 JSONL 日志"
            type="button"
          >
            <RefreshCw
              className={isReloadingDebugLog ? "spinning" : undefined}
              size={14}
            />
            <span>重新加载</span>
          </button>
        </div>
        <div className="toolbar">
          <label className="file-button">
            <Upload size={17} />
            <span>Load</span>
            <input
              accept=".jsonl,application/jsonl,text/plain"
              onChange={handleFile}
              type="file"
            />
          </label>
          <button
            disabled={frames.length === 0}
            onClick={() => setShowAnalysis(true)}
            title="analyze loaded frames"
            type="button"
          >
            <BarChart3 size={18} />
            <span>Analyze</span>
          </button>
          <button
            aria-pressed={showDebugInfo}
            className={showDebugInfo ? "active" : ""}
            onClick={() => setShowDebugInfo((visible) => !visible)}
            title={showDebugInfo ? "收起调试信息" : "打开调试信息"}
            type="button"
          >
            <PanelRight size={18} />
            <span>调试信息</span>
          </button>
          <button
            aria-pressed={showCustomPlots}
            className={showCustomPlots ? "active" : ""}
            onClick={() => setShowCustomPlots((visible) => !visible)}
            title="自定义曲线绘图"
            type="button"
          >
            <LineChart size={18} />
            <span>自定义曲线绘图</span>
          </button>
          <button
            disabled={displayFrame?.frame?.ego?.valid !== true}
            onClick={() => worldViewRef.current?.recenterOnEgo()}
            title="回到自车位置"
            type="button"
          >
            <Home size={18} />
          </button>
          <button
            onClick={() => handleFrameStepClick(-1)}
            onPointerCancel={stopFrameStepHold}
            onPointerDown={(event) => startFrameStepHold(-1, event)}
            onPointerLeave={stopFrameStepHold}
            onPointerUp={stopFrameStepHold}
            title="prev frame"
            type="button"
          >
            <SkipBack size={18} />
          </button>
          <button
            onClick={togglePlayback}
            title={isPlaying ? "pause" : "play"}
          >
            {isPlaying ? <Pause size={18} /> : <Play size={18} />}
          </button>
          <button
            onClick={() => handleFrameStepClick(1)}
            onPointerCancel={stopFrameStepHold}
            onPointerDown={(event) => startFrameStepHold(1, event)}
            onPointerLeave={stopFrameStepHold}
            onPointerUp={stopFrameStepHold}
            title="next frame"
            type="button"
          >
            <SkipForward size={18} />
          </button>
          <div className="speed-control" aria-label="playback speed">
            {playbackSpeeds.map((speed) => (
              <button
                className={speed === playbackSpeed ? "active" : ""}
                key={speed}
                onClick={() => setPlaybackSpeed(speed)}
                title={`${speed}x`}
                type="button"
              >
                {speed}x
              </button>
            ))}
          </div>
        </div>
      </section>

      <section
        className={`workbench${showDebugInfo ? " inspector-open" : ""}${showCustomPlots ? " custom-plots-open" : ""}`}
      >
        <aside className="side-panel">
          <div className="panel-block">
            <div className="panel-title">Frame</div>
            <div className="frame-index">
              {currentFrame?.frame_index ?? 0}
              <span>/ {frames.length}</span>
            </div>
            <input
              disabled={frames.length === 0}
              max={maxIndex}
              min={0}
              onChange={(event) =>
                selectFrame(Number.parseInt(event.target.value, 10))
              }
              type="range"
              value={currentIndex}
            />
            <div className="subtle">{status}</div>
          </div>

          <div className="panel-block">
            <div className="panel-title">Playback</div>
            <dl className="kv">
              <div>
                <dt>log time</dt>
                <dd>{formatLogTime(currentLogTimeSec)}</dd>
              </div>
              <div>
                <dt>relative</dt>
                <dd>{formatDurationSec(relativeLogTimeSec)}</dd>
              </div>
              <div>
                <dt>duration</dt>
                <dd>{formatDurationSec(logDurationSec)}</dd>
              </div>
              <div>
                <dt>speed</dt>
                <dd>{playbackSpeed}x real time</dd>
              </div>
            </dl>
          </div>

          <div className="panel-block">
            <div className="panel-title">Layers</div>
            <div className="layer-section-title">Raw Topic Layers</div>
            {rawTopicLayers.map((key) => (
              <label className="layer-toggle" key={key} title={`${layerLabels[key]} (${key})`}>
                <input
                  checked={layers[key]}
                  onChange={(event) => updateLayer(key, event.target.checked)}
                  type="checkbox"
                />
                <span>{renderLayerLabel(layerLabels[key])}</span>
              </label>
            ))}
            <div className="layer-section-title">Derived Analysis</div>
            {derivedLayers.map((key) => (
              <label className="layer-toggle" key={key} title={`${layerLabels[key]} (${key})`}>
                <input
                  checked={layers[key]}
                  onChange={(event) => updateLayer(key, event.target.checked)}
                  type="checkbox"
                />
                <span>{renderLayerLabel(layerLabels[key])}</span>
              </label>
            ))}
            <label
              className="layer-toggle"
              title="world_model.ego_region_map (egoRegionMap)"
            >
              <input
                checked={layers.egoRegionMap.enabled}
                onChange={(event) => updateEgoRegionMapEnabled(event.target.checked)}
                type="checkbox"
              />
              <span>{renderLayerLabel("world_model · ego region map")}</span>
            </label>
            {layers.egoRegionMap.enabled
              ? EGO_REGION_NAMES.map((region) => (
                  <label
                    className="layer-toggle layer-toggle-nested"
                    key={region}
                    title={`ego_region_map.${region}`}
                  >
                    <input
                      checked={layers.egoRegionMap.regions[region] === true}
                      onChange={(event) =>
                        updateEgoRegionLayer(region, event.target.checked)
                      }
                      type="checkbox"
                    />
                    <span>{renderLayerLabel(EGO_REGION_LABELS[region])}</span>
                  </label>
                ))
              : null}
            <div className="layer-section-title">View</div>
            {viewLayers.map((key) => (
              <label className="layer-toggle" key={key} title={`${layerLabels[key]} (${key})`}>
                <input
                  checked={layers[key]}
                  onChange={(event) => updateLayer(key, event.target.checked)}
                  type="checkbox"
                />
                <span>{renderLayerLabel(layerLabels[key])}</span>
              </label>
            ))}
          </div>
        </aside>

        <section className="main-panel">
          <PixiWorldView
            frame={displayFrame?.frame ?? null}
            isPlaying={isPlaying}
            layers={layers}
            onSelectDebugTarget={handleDebugTargetSelect}
            predictionTimeResetToken={predictionTimeResetToken}
            ref={worldViewRef}
            selectedLateralEscapeCandidateId={activeLateralEscapeCandidateId}
          />
          <RiskChart
            copyRangeMode={copyRangeMode}
            copyStatus={copyStatus}
            currentIndex={currentIndex}
            debugCopyRange={debugCopyRange}
            frames={frames}
            onCopyCurrentFrame={copyCurrentFrame}
            onCopySelectedRange={copySelectedRange}
            onDebugCopyRangeChange={updateDebugCopyRange}
            onPreviewEnd={endChartPreview}
            onPreviewFrame={previewChartFrame}
            onPreviewStart={beginChartPreview}
            onSelectFrame={selectChartFrame}
            onToggleCopyRangeMode={toggleCopyRangeMode}
            selectedCopySizeText={selectedDebugCopySizeText}
          />
        </section>

        {showDebugInfo ? (
          <aside className="inspector-panel">
          <nav className="inspector-owner-nav" aria-label="debug information owner">
            {(["all", "model", "risk", "action"] as const).map(
              (owner, index) => (
                <div className="inspector-owner-nav-step" key={owner}>
                  {index <= 1 ? null : <ChevronRight aria-hidden size={13} />}
                  <button
                    aria-pressed={inspectorOwner === owner}
                    className={inspectorOwner === owner ? "active" : ""}
                    onClick={() => setInspectorOwner(owner)}
                    type="button"
                  >
                    {owner === "all" ? "全部" : owner.toUpperCase()}
                  </button>
                </div>
              ),
            )}
          </nav>
          <div className="inspector-toolbar">
            <button
              onClick={() =>
                setCollapsedInspectorSections(allCollapsedInspectorSections)
              }
              type="button"
            >
              Collapse all
            </button>
            <button
              onClick={() =>
                setCollapsedInspectorSections(defaultCollapsedInspectorSections)
              }
              type="button"
            >
              Expand key
            </button>
          </div>
          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.overview}
            onToggle={() => toggleInspectorSection("overview")}
            order={10}
            owner="shared"
            title="Frame Summary"
          >
          <div className="panel-block">
            <div className="panel-title frame-summary-title">
              <span>Frame Summary</span>
              <span
                className="risk-pill"
                style={{
                  borderColor: currentFrame
                    ? severityColor(currentFrame.risk.severity)
                    : "#9aa5b1",
                  color: currentFrame
                    ? severityColor(currentFrame.risk.severity)
                    : "#5d6b82",
                }}
              >
                {currentFrame?.risk.severity ?? "NONE"}
              </span>
            </div>
            <div className="debug-copy-actions">
              <button
                disabled={currentFrame == null}
                onClick={copyCurrentFrame}
                title="copy current frame as one JSONL line"
                type="button"
              >
                <Copy size={14} />
                <span>Copy Current Frame</span>
              </button>
              {copyRangeMode ? (
                <span>
                  range -{currentDebugCopyBounds.actualBefore} / +
                  {currentDebugCopyBounds.actualAfter}
                </span>
              ) : null}
            </div>
            <dl className="kv">
              <div>
                <dt>source</dt>
                <dd>{currentFrame?.risk.source ?? "NONE"}</dd>
              </div>
              <div>
                <dt>speed</dt>
                <dd>{formatNumber(currentFrame?.ego.speed_mps ?? 0)} m/s</dd>
              </div>
              <div>
                <dt>action</dt>
                <dd>{finalActionText}</dd>
              </div>
              <div>
                <dt>decel</dt>
                <dd>
                  {currentFrame?.action.decelerate_isvalid
                    ? `${formatNumber(currentFrame.action.decelerate)} m/s2`
                    : "-"}
                </dd>
              </div>
            </dl>
            <div className="risk-readable-summary">
              {primaryRiskSummaryText}
            </div>
            <div className="key-evidence-card">
              <div className="key-evidence-title">Key Evidence</div>
              {primaryKeyEvidenceFields.length === 0 ? (
                <div className="empty-state">no structured evidence</div>
              ) : (
                <div className="key-evidence-grid">
                  {primaryKeyEvidenceFields.map((field) => (
                    <div className="key-evidence-field" key={field.key}>
                      <span>{field.label}</span>
                      <strong
                        className={
                          field.value === "false" || field.value === "true"
                            ? "boolean-value"
                            : ""
                        }
                      >
                        {field.value}
                      </strong>
                    </div>
                  ))}
                </div>
              )}
            </div>
            <details className="raw-reason">
              <summary>Raw reason</summary>
              <pre>{formatText(primaryRiskReason)}</pre>
            </details>
          </div>
          </InspectorSection>

          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.riskExplanation}
            onToggle={() => toggleInspectorSection("riskExplanation")}
            order={50}
            owner="risk"
            title="Assessment"
          >
          <div className="panel-block">
            <div className="panel-title">Risk Explanation</div>
            <div className="risk-explanation-card">
              <div className="risk-explanation-head">
                <span
                  style={{
                    color: primaryRiskEvidence
                      ? severityColor(primaryRiskEvidence.severity)
                      : "#667085",
                  }}
                >
                  {formatText(primaryRiskEvidence?.severity)}
                </span>
                <strong>{formatText(primaryRiskEvidence?.source)}</strong>
              </div>
              <dl className="kv compact">
                <div>
                  <dt>target</dt>
                  <dd>{formatText(primaryRiskEvidence?.target_id)}</dd>
                </div>
                <div>
                  <dt>{primaryRiskMetric?.label ?? "metric"}</dt>
                  <dd title={primaryRiskMetric?.description}>
                    {formatNumber(primaryRiskMetric?.value)}{" "}
                    {primaryRiskMetric?.unit ?? ""}
                  </dd>
                </div>
                <div>
                  <dt>TTC</dt>
                  <dd>{formatNumber(primaryRiskEvidence?.ttc_sec)} s</dd>
                </div>
                <div>
                  <dt>threshold</dt>
                  <dd>{formatText(primaryRiskThreshold?.result)}</dd>
                </div>
              </dl>
              {primaryRiskThreshold == null ? null : (
                <div className="risk-threshold-summary">
                  <span>
                    {thresholdMetricLabel(
                      primaryRiskThreshold.source,
                      primaryRiskThreshold.metric,
                    )}
                  </span>
                  <strong>
                    {formatNumber(primaryRiskThreshold.value)}{" "}
                    {primaryRiskThreshold.unit}
                  </strong>
                  <small>
                    W {formatNumber(primaryRiskThreshold.warning)} / I{" "}
                    {formatNumber(primaryRiskThreshold.imminent)} / C{" "}
                    {formatNumber(primaryRiskThreshold.critical)}
                  </small>
                </div>
              )}
            </div>
            <dl className="kv">
              <div>
                <dt>evidence</dt>
                <dd>{decisionEvidence.length}</dd>
              </div>
              <div>
                <dt>nearest</dt>
                <dd>
                  {nearestRiskEvidence == null
                    ? "-"
                    : `${nearestRiskEvidence.source} ${
                        nearestRiskEvidence.metricLabel
                      } ${formatNumber(nearestRiskEvidence.metricValue)} ${
                        nearestRiskEvidence.metricUnit
                      }`}
                </dd>
              </div>
              <div>
                <dt>TTC</dt>
                <dd>
                  {nearestRiskEvidence == null
                    ? "-"
                    : `${formatNumber(nearestRiskEvidence.ttcSec)} s`}
                </dd>
              </div>
              <div>
                <dt>thresholds</dt>
                <dd>{currentFrame?.threshold_comparisons?.length ?? 0}</dd>
              </div>
            </dl>
            <details className="raw-reason compact">
              <summary>Raw reason</summary>
              <pre>{formatText(primaryRiskReason)}</pre>
            </details>
          </div>
          </InspectorSection>

          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.selectionDetail}
            onToggle={() => toggleInspectorSection("selectionDetail")}
            order={90}
            owner="shared"
            title="Selected Target"
          >
          <div className="panel-block">
            <div className="panel-title selection-title">
              <span>Selection Detail</span>
              {selectedDebugTarget == null ? null : (
                <button
                  className="text-button"
                  onClick={() => handleDebugTargetSelect(null)}
                  type="button"
                >
                  clear
                </button>
              )}
            </div>
            {selectedDebugTarget == null ? (
              <div className="empty-state">
                click a prediction obstacle, OCC polygon, escape candidate, or
                formal maneuver plan
              </div>
            ) : (
              <>
                <div className="selection-summary">
                  <strong>{selectedDebugTarget.title}</strong>
                  <span>{selectedDebugTarget.kind}</span>
                </div>
                <div className="key-evidence-card">
                  <div className="key-evidence-title">Identity</div>
                  <div className="key-evidence-grid">
                    <div className="key-evidence-field">
                      <span>id</span>
                      <strong>{selectedDebugTarget.id}</strong>
                    </div>
                    <div className="key-evidence-field">
                      <span>target</span>
                      <strong>{formatText(selectedDebugTarget.targetId)}</strong>
                    </div>
                    <div className="key-evidence-field">
                      <span>source</span>
                      <strong>{formatText(selectedDebugTarget.source)}</strong>
                    </div>
                    <div className="key-evidence-field">
                      <span>evidence</span>
                      <strong>{selectedTargetEvidences.length}</strong>
                    </div>
                  </div>
                </div>
                <div className="selection-subcard">
                  <div className="selection-subtitle">Object Fields</div>
                  <div className="selection-field-list">
                    {selectedDebugTarget.fields.map((field, index) => (
                      <div
                        className="selection-field"
                        key={`${field.label}-${index}`}
                      >
                        <span>{field.label}</span>
                        <strong>{field.value}</strong>
                      </div>
                    ))}
                  </div>
                </div>
                {selectedTargetCandidate == null ? null : (
                  <div className="selection-subcard">
                    <div className="selection-subtitle">Escape Candidate</div>
                    <dl className="kv compact">
                      <div>
                        <dt>selected</dt>
                        <dd>{formatBoolean(selectedTargetCandidate.selected)}</dd>
                      </div>
                      <div>
                        <dt>valid</dt>
                        <dd>{formatBoolean(selectedTargetCandidate.valid)}</dd>
                      </div>
                      <div>
                        <dt>dynamics</dt>
                        <dd>
                          {formatBoolean(selectedTargetCandidate.dynamics_valid)}
                        </dd>
                      </div>
                      <div>
                        <dt>trailer</dt>
                        <dd>
                          {formatBoolean(
                            selectedTargetCandidate.trailer_trajectory_valid,
                          )}
                        </dd>
                      </div>
                      <div>
                        <dt>obs clearance</dt>
                        <dd>
                          {formatNumber(
                            selectedTargetCandidate.obstacle_clearance_m,
                          )}{" "}
                          m
                        </dd>
                      </div>
                      <div>
                        <dt>path</dt>
                        <dd>
                          {selectedTargetCandidate.avoidance_path?.length ?? 0}
                        </dd>
                      </div>
                      <div>
                        <dt>lat acc</dt>
                        <dd>
                          {formatNumber(
                            selectedTargetCandidate.max_lateral_acceleration_mps2,
                          )}{" "}
                          m/s2
                        </dd>
                      </div>
                      <div>
                        <dt>steer ff</dt>
                        <dd>
                          {formatNumber(
                            selectedTargetCandidate
                              .max_abs_steering_feedforward_deg,
                          )}{" "}
                          deg
                        </dd>
                      </div>
                      <div>
                        <dt>articulation</dt>
                        <dd>
                          {formatNumber(
                            selectedTargetCandidate
                              .max_abs_articulation_angle_deg,
                          )}{" "}
                          deg
                        </dd>
                      </div>
                    </dl>
                    <details className="raw-reason compact">
                      <summary>Candidate reason</summary>
                      <pre>{formatText(selectedTargetCandidate.blocked_reason)}</pre>
                    </details>
                  </div>
                )}
                {selectedTargetEvidences.length === 0 ? null : (
                  <div className="selection-subcard">
                    <div className="selection-subtitle">Risk Evidence</div>
                    {selectedTargetEvidences.slice(0, 4).map((evidence, index) => {
                      const metric = evidencePrimaryMetric(evidence);
                      return (
                        <div
                          className="selection-evidence-row"
                          key={`${evidence.source}-${index}`}
                        >
                          <span
                            style={{ color: severityColor(evidence.severity) }}
                          >
                            {evidence.severity}
                          </span>
                          <strong>{evidence.source}</strong>
                          <small>
                            {metric.label} {formatNumber(metric.value)}{" "}
                            {metric.unit} / TTC{" "}
                            {formatNumber(evidence.ttc_sec)} s
                          </small>
                        </div>
                      );
                    })}
                  </div>
                )}
                {selectedTargetThresholds.length === 0 ? null : (
                  <div className="selection-subcard">
                    <div className="selection-subtitle">Thresholds</div>
                    {selectedTargetThresholds
                      .slice(0, 4)
                      .map((threshold, index) => (
                        <div
                          className="selection-threshold-row"
                          key={`${threshold.source}-${threshold.metric}-${index}`}
                        >
                          <span>
                            {thresholdMetricLabel(
                              threshold.source,
                              threshold.metric,
                            )}
                          </span>
                          <strong>
                            {formatNumber(threshold.value)} {threshold.unit}
                          </strong>
                          <small>
                            W {formatNumber(threshold.warning)} / I{" "}
                            {formatNumber(threshold.imminent)} / C{" "}
                            {formatNumber(threshold.critical)} ·{" "}
                            {threshold.result}
                          </small>
                        </div>
                      ))}
                  </div>
                )}
              </>
            )}
          </div>
          </InspectorSection>

          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.safetyCoDriver}
            onToggle={() => toggleInspectorSection("safetyCoDriver")}
            order={70}
            owner="action"
            title="Intent & Output Flow"
          >
          <div className="panel-block">
            <div className="panel-title">Control Permission</div>
            <div className="codriver-chain">
              <div className="codriver-step">
                <span>Configured</span>
                <strong>
                  {formatText(
                    currentFrame?.safety_codriver?.control_permission
                      ?.configured_level,
                  )}
                </strong>
                <small>deployment ceiling</small>
              </div>
              <div className="codriver-step">
                <span>Health</span>
                <strong>
                  {formatText(
                    currentFrame?.safety_codriver?.control_permission
                      ?.health_ceiling,
                  )}
                </strong>
                <small>input &amp; model</small>
              </div>
              <div className="codriver-step">
                <span>Effective</span>
                <strong>
                  {formatText(
                    currentFrame?.safety_codriver?.control_permission
                      ?.effective_level,
                  )}
                </strong>
                <small>
                  recover {formatNumber(
                    currentFrame?.safety_codriver?.control_permission
                      ?.recovery_progress_sec,
                    2,
                  )}s
                </small>
              </div>
              <div className="codriver-step released">
                <span>Released</span>
                <strong>
                  {formatText(
                    currentFrame?.safety_codriver?.control_permission
                      ?.released_level,
                  )}
                </strong>
                <small>output ceiling</small>
              </div>
            </div>
            <div className="risk-readable-summary">
              {formatText(
                currentFrame?.safety_codriver?.control_permission
                  ?.transition_reason,
              )}
            </div>
            {((currentFrame?.safety_codriver?.control_permission
              ?.longitudinal_blockers?.length ?? 0) > 0 ||
              (currentFrame?.safety_codriver?.control_permission
                ?.lateral_blockers?.length ?? 0) > 0) && (
              <details className="raw-reason">
                <summary>Permission blockers</summary>
                <pre>
                  {[
                    ...(currentFrame?.safety_codriver?.control_permission
                      ?.longitudinal_blockers ?? []).map(
                      (blocker) => `LONG ${formatText(blocker.code)}: ${formatText(blocker.reason)}`,
                    ),
                    ...(currentFrame?.safety_codriver?.control_permission
                      ?.lateral_blockers ?? []).map(
                      (blocker) => `LAT ${formatText(blocker.code)}: ${formatText(blocker.reason)}`,
                    ),
                  ].join("\n")}
                </pre>
              </details>
            )}
            <div className="panel-title">Alarms</div>
            <div
              className={`alarm-panel ${
                activeAlarms.length > 0 ? "active" : ""
              }`}
            >
              {activeAlarms.length > 0 ? (
                <div className="alarm-chip-row">
                  {activeAlarms.map((alarm) => (
                    <span key={alarm.key} className="alarm-chip" title={alarm.key}>
                      {alarm.label}
                    </span>
                  ))}
                </div>
              ) : (
                <div className="risk-readable-summary alarm-idle">
                  {currentFrame?.safety_codriver?.alarms == null
                    ? "No alarms field in this log (re-run logsim to refresh JSONL)"
                    : "No active alarms"}
                </div>
              )}
            </div>
            <div className="panel-title">Safety CoDriver Chain</div>
            <div className="codriver-chain">
              <div className="codriver-step">
                <span>Risk</span>
                <strong>
                  {formatText(
                    currentFrame?.safety_codriver?.highest_risk?.severity,
                  )}
                </strong>
                <small>
                  {formatText(
                    currentFrame?.safety_codriver?.highest_risk?.source,
                  )}
                </small>
              </div>
              <div className="codriver-step">
                <span>Candidate</span>
                <strong>
                  {actionSnapshotText(
                    currentFrame?.safety_codriver?.action_snapshot,
                  )}
                </strong>
                <small>
                  {formatText(
                    currentFrame?.safety_codriver?.highest_risk?.target_id,
                  )}
                </small>
              </div>
              <div className="codriver-step">
                <span>Wanted</span>
                <strong>
                  {currentFrame?.safety_codriver?.action_snapshot
                    ?.emergency_brake
                    ? "BRAKE"
                    : ""}
                  {currentFrame?.safety_codriver?.action_snapshot
                    ?.emergency_brake &&
                  currentFrame?.safety_codriver?.action_snapshot
                    ?.emergency_steering
                    ? " + "
                    : ""}
                  {currentFrame?.safety_codriver?.action_snapshot
                    ?.emergency_steering
                    ? "STEER"
                    : ""}
                  {!currentFrame?.safety_codriver?.action_snapshot
                    ?.emergency_brake &&
                  !currentFrame?.safety_codriver?.action_snapshot
                    ?.emergency_steering
                    ? "NONE"
                    : ""}
                </strong>
                <small>
                  {currentFrame?.safety_codriver?.action_snapshot
                    ?.decelerate_isvalid
                    ? `${formatNumber(
                        currentFrame.safety_codriver.action_snapshot.decelerate,
                      )} m/s2`
                    : "no decel"}
                </small>
              </div>
              <div
                className={`codriver-step ${
                  currentFrame?.safety_codriver?.output_guard_applied
                    ? "blocked"
                    : "released"
                }`}
              >
                <span>Final</span>
                <strong>
                  {currentFrame?.safety_codriver?.final_output_snapshot
                    ?.emergency_brake
                    ? "BRAKE"
                    : ""}
                  {currentFrame?.safety_codriver?.final_output_snapshot
                    ?.emergency_brake &&
                  currentFrame?.safety_codriver?.final_output_snapshot
                    ?.emergency_steering
                    ? " + "
                    : ""}
                  {currentFrame?.safety_codriver?.final_output_snapshot
                    ?.emergency_steering
                    ? "STEER"
                    : ""}
                  {!currentFrame?.safety_codriver?.final_output_snapshot
                    ?.emergency_brake &&
                  !currentFrame?.safety_codriver?.final_output_snapshot
                    ?.emergency_steering
                    ? "NONE"
                    : ""}
                </strong>
                <small>
                  {currentFrame?.safety_codriver?.output_guard_applied
                    ? "guard blocked"
                    : "released"}
                </small>
              </div>
            </div>
            <div className="risk-readable-summary">
              {currentFrame?.safety_codriver?.output_guard_applied
                ? "Output guard blocked the requested safety action"
                : currentFrame?.safety_codriver?.final_output_released
                  ? "Safety correction released to final output"
                  : "No final safety correction released"}
            </div>
            <div className="key-evidence-card">
              <div className="key-evidence-title">CoDriver Facts</div>
              <div className="key-evidence-grid">
                <div className="key-evidence-field">
                  <span>state</span>
                  <strong>
                    {formatText(currentFrame?.safety_codriver?.guardian_state)}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>risk</span>
                  <strong>
                    {formatText(
                      currentFrame?.safety_codriver?.highest_risk?.severity,
                    )}{" "}
                    /{" "}
                    {formatText(
                      currentFrame?.safety_codriver?.highest_risk?.source,
                    )}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>target</span>
                  <strong>
                    {formatText(
                      currentFrame?.safety_codriver?.highest_risk?.target_id,
                    )}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>candidate action</span>
                  <strong>
                    {actionSnapshotText(
                      currentFrame?.safety_codriver?.action_snapshot,
                    )}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>trajectory</span>
                  <strong>
                    {formatNumber(
                      currentFrame?.safety_codriver?.selected_trajectory_id,
                      0,
                    )}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>wanted</span>
                  <strong>
                    {actionSnapshotText(
                      currentFrame?.safety_codriver?.action_snapshot,
                    )}
                  </strong>
                  <small>
                    {actionSnapshotDetail(
                      currentFrame?.safety_codriver?.action_snapshot,
                    )}
                  </small>
                </div>
                <div className="key-evidence-field">
                  <span>final</span>
                  <strong>
                    {actionSnapshotText(
                      currentFrame?.safety_codriver?.final_output_snapshot,
                    )}
                  </strong>
                  <small>
                    {actionSnapshotDetail(
                      currentFrame?.safety_codriver?.final_output_snapshot,
                    )}
                  </small>
                </div>
                <div className="key-evidence-field">
                  <span>guard</span>
                  <strong className="boolean-value">
                    {formatBoolean(
                      currentFrame?.safety_codriver?.output_guard_applied,
                    )}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>released</span>
                  <strong className="boolean-value">
                    {formatBoolean(
                      currentFrame?.safety_codriver?.final_output_released,
                    )}
                  </strong>
                </div>
              </div>
            </div>
            <details className="raw-reason">
              <summary>CoDriver reason</summary>
              <pre>{formatText(currentFrame?.safety_codriver?.reason)}</pre>
            </details>
          </div>
          </InspectorSection>

          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.candidateDecisions}
            onToggle={() => toggleInspectorSection("candidateDecisions")}
            order={80}
            owner="action"
            title="Candidates & Arbitration"
          >
          <div className="panel-block">
            <div className="panel-title">Decision Trace</div>
            <div className="risk-readable-summary">
              Final action {finalActionText}; {decisionEvidence.length} matched
              evidence; {validLateralEscapeCandidateCount}/
              {currentLateralEscapeCandidates.length} escape candidates valid
            </div>
            <div className="key-evidence-card">
              <div className="key-evidence-title">Decision Facts</div>
              <div className="key-evidence-grid">
                <div className="key-evidence-field">
                  <span>evidence</span>
                  <strong>{decisionEvidence.length}</strong>
                </div>
                <div className="key-evidence-field">
                  <span>trajectory</span>
                  <strong>
                    {formatNumber(
                      currentFrame?.action_trace?.selected_trajectory_id,
                      0,
                    )}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>candidate action</span>
                  <strong>
                    {actionSnapshotText(
                      currentFrame?.safety_codriver?.action_snapshot,
                    )}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>target</span>
                  <strong>{decisionTarget || "-"}</strong>
                </div>
                <div className="key-evidence-field">
                  <span>final action</span>
                  <strong>{finalActionText}</strong>
                </div>
              </div>
            </div>
            <div className="decision-trace">
              <div className="trace-stage">
                <span>1 Evidence</span>
                <strong>{decisionEvidence.length}</strong>
                <small>
                  {decisionEvidence.length === 0
                    ? "none"
                    : decisionEvidence
                        .map((item) => `${item.source}:${item.severity}`)
                        .join(", ")}
                </small>
              </div>
              <div className="trace-stage">
                <span>2 Trajectory</span>
                <strong>{formatNumber(currentFrame?.action_trace?.selected_trajectory_id, 0)}</strong>
                <small>selected trajectory</small>
              </div>
              <div className="trace-stage">
                <span>3 Candidate</span>
                <strong>
                  {actionSnapshotText(
                    currentFrame?.safety_codriver?.action_snapshot,
                  )}
                </strong>
                <small>{decisionTarget || "no target"}</small>
              </div>
              <div className="trace-stage">
                <span>4 Action</span>
                <strong>
                  {currentFrame?.action.emergency_brake ? "BRAKE" : ""}
                  {currentFrame?.action.emergency_brake &&
                  currentFrame?.action.emergency_steering
                    ? " + "
                    : ""}
                  {currentFrame?.action.emergency_steering ? "STEER" : ""}
                  {!currentFrame?.action.emergency_brake &&
                  !currentFrame?.action.emergency_steering
                    ? "NONE"
                    : ""}
                </strong>
                <small>{primaryRiskSummaryText}</small>
              </div>
            </div>
          </div>

          <div className="panel-block">
            <div className="panel-title">Lateral Escape</div>
            <dl className="kv">
              <div>
                <dt>enabled</dt>
                <dd>{formatBoolean(currentFrame?.lateral_escape?.enabled)}</dd>
              </div>
              <div>
                <dt>evaluated</dt>
                <dd>{formatBoolean(currentFrame?.lateral_escape?.evaluated)}</dd>
              </div>
              <div>
                <dt>selected</dt>
                <dd>
                  {formatText(currentFrame?.lateral_escape?.selected_direction)}
                </dd>
              </div>
            </dl>
            <div className="escape-grid">
              {(["left", "right"] as const).map((side) => {
                const data = currentFrame?.lateral_escape?.[side];
                return (
                  <div className={sideStateClass(data?.valid)} key={side}>
                    <div className="escape-head">
                      <span>{side.toUpperCase()}</span>
                      <span>{sideStateText(data?.evaluated, data?.valid)}</span>
                    </div>
                    <dl className="kv compact">
                      <div>
                        <dt>drive</dt>
                        <dd>{formatBoolean(data?.drivable)}</dd>
                      </div>
                      <div>
                        <dt>dyn</dt>
                        <dd>{formatBoolean(data?.dynamics_valid)}</dd>
                      </div>
                      <div>
                        <dt>trailer</dt>
                        <dd>{formatBoolean(data?.trailer_trajectory_valid)}</dd>
                      </div>
                      <div>
                        <dt>shift</dt>
                        <dd>{formatNumber(data?.lateral_shift_m)} m</dd>
                      </div>
                      <div>
                        <dt>obs</dt>
                        <dd>{formatNumber(data?.obstacle_clearance_m)} m</dd>
                      </div>
                      <div>
                        <dt>line</dt>
                        <dd>
                          {formatNumber(data?.restricted_line_clearance_m)} m
                        </dd>
                      </div>
                      <div>
                        <dt>path</dt>
                        <dd>{data?.avoidance_path?.length ?? 0}</dd>
                      </div>
                      <div>
                        <dt>lat acc</dt>
                        <dd>
                          {formatNumber(data?.max_lateral_acceleration_mps2)}{" "}
                          m/s2
                        </dd>
                      </div>
                      <div>
                        <dt>steer ff</dt>
                        <dd>
                          {formatNumber(data?.max_abs_steering_feedforward_deg)}{" "}
                          deg
                        </dd>
                      </div>
                      <div>
                        <dt>artic.</dt>
                        <dd>
                          {formatNumber(data?.max_abs_articulation_angle_deg)} deg
                        </dd>
                      </div>
                    </dl>
                    <details className="raw-reason compact">
                      <summary>{side.toUpperCase()} reason</summary>
                      <pre>{formatText(data?.blocked_reason)}</pre>
                    </details>
                  </div>
                );
              })}
            </div>
            <div className="escape-candidate-list">
              {currentLateralEscapeCandidates.length === 0 ? (
                <div className="empty-row">no candidates</div>
              ) : (
                currentLateralEscapeCandidates.map((candidate, index) => {
                  const id = candidateId(candidate, index);
                  const isActive = id === activeLateralEscapeCandidateId;
                  return (
                    <button
                      className={[
                        "escape-candidate",
                        candidate.valid === true ? "valid" : "blocked",
                        candidate.selected === true ? "final" : "",
                        isActive ? "active" : "",
                      ]
                        .filter(Boolean)
                        .join(" ")}
                      key={id}
                      onClick={() => {
                        setIsPlaying(false);
                        setSelectedLateralEscapeCandidateId(id);
                      }}
                      title={formatText(candidate.blocked_reason)}
                      type="button"
                    >
                      <span>{candidateLabel(candidate)}</span>
                      <span>
                        {candidate.selected === true
                          ? "FINAL"
                          : sideStateText(candidate.evaluated, candidate.valid)}
                      </span>
                    </button>
                  );
                })
              )}
            </div>
          </div>

          <div className="panel-block">
            <div className="panel-title">Maneuver Control</div>
            <div className="risk-readable-summary">
              {currentFrame?.trajectory_tracking_control?.tracking_valid === true
                ? `TRACKING VALID; proposal ${formatNumber(
                    currentFrame.trajectory_tracking_control.limited_steering_deg,
                  )} deg`
                : currentFrame?.trajectory_tracking_control?.evaluated === true
                  ? `REJECTED: ${formatText(
                      currentFrame.trajectory_tracking_control.rejection_reason,
                    )}`
                  : "IDLE"}
            </div>
            <div className="key-evidence-card">
              <div className="key-evidence-title">Tracking Gates</div>
              <div className="key-evidence-grid">
                <div className="key-evidence-field">
                  <span>evaluated</span>
                  <strong>
                    {formatBoolean(
                      currentFrame?.trajectory_tracking_control?.evaluated,
                    )}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>tracking</span>
                  <strong>
                    {formatBoolean(
                      currentFrame?.trajectory_tracking_control?.tracking_valid,
                    )}
                  </strong>
                </div>
              </div>
            </div>
            <dl className="kv">
              <div>
                <dt>trajectory</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control?.trajectory_id,
                    0,
                  )}
                </dd>
              </div>
              <div>
                <dt>nearest / target</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control?.nearest_point_index,
                    0,
                  )}{" "}
                  /{" "}
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control?.target_point_index,
                    0,
                  )}
                </dd>
              </div>
              <div>
                <dt>lookahead</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control?.lookahead_m,
                  )}{" "}
                  m
                </dd>
              </div>
              <div>
                <dt>tracking error</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control?.cross_track_error_m,
                  )}{" "}
                  m /{" "}
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control?.heading_error_rad ==
                      null
                      ? null
                      : currentFrame.trajectory_tracking_control.heading_error_rad *
                          (180 / Math.PI),
                  )}{" "}
                  deg
                </dd>
              </div>
              <div>
                <dt>ff / fb</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control
                      ?.feedforward_steering_deg,
                  )}{" "}
                  /{" "}
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control
                      ?.feedback_steering_deg,
                  )}{" "}
                  deg
                </dd>
              </div>
              <div>
                <dt>request / limited</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control
                      ?.requested_steering_deg,
                  )}{" "}
                  /{" "}
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control
                      ?.limited_steering_deg,
                  )}{" "}
                  deg
                </dd>
              </div>
              <div>
                <dt>rate / clamps</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.trajectory_tracking_control
                      ?.steering_rate_degps,
                  )}{" "}
                  deg/s / angle{" "}
                  {formatBoolean(
                    currentFrame?.trajectory_tracking_control?.steering_clamped,
                  )}{" "}
                  rate{" "}
                  {formatBoolean(
                    currentFrame?.trajectory_tracking_control
                      ?.steering_rate_clamped,
                  )}
                </dd>
              </div>
            </dl>
            <details className="raw-reason compact">
              <summary>Control gate reason</summary>
              <pre>
                {formatText(
                  currentFrame?.trajectory_tracking_control?.rejection_reason,
                )}
              </pre>
            </details>
          </div>

          </InspectorSection>

          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.inputsPerformance}
            onToggle={() => toggleInspectorSection("inputsPerformance")}
            order={30}
            owner="model"
            title="Pipeline & Limits"
          >
          <div className="panel-block">
            <div className="panel-title">Task Trace</div>
            <div className="risk-readable-summary">
              {taskTraceGroups.length === 0
                ? "No task trace data"
                : `${failedTaskTraceGroupCount} failed stages; slowest ${
                    slowestTaskTraceGroup?.name ?? "-"
                  } ${formatNumber(
                    slowestTaskDurationMs,
                    3,
                  )} ms`}
            </div>
            <div className="key-evidence-card">
              <div className="key-evidence-title">Performance Facts</div>
              <div className="key-evidence-grid">
                <div className="key-evidence-field">
                  <span>stages</span>
                  <strong>{taskTraceGroups.length}</strong>
                </div>
                <div className="key-evidence-field">
                  <span>failed</span>
                  <strong>{failedTaskTraceGroupCount}</strong>
                </div>
                <div className="key-evidence-field">
                  <span>slowest</span>
                  <strong>{slowestTaskTraceGroup?.name ?? "-"}</strong>
                  <small>
                    {formatNumber(slowestTaskDurationMs, 3)} ms
                  </small>
                </div>
                <div className="key-evidence-field">
                  <span>thresholds</span>
                  <strong>{currentFrame?.threshold_comparisons?.length ?? 0}</strong>
                </div>
                <div className="key-evidence-field">
                  <span>capability valid</span>
                  <strong className="boolean-value">
                    {formatBoolean(capabilityLimitsDecision?.valid)}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>clamped</span>
                  <strong>
                    {capabilityLimitsDecision?.decelerate_clamped ||
                    capabilityLimitsDecision?.steering_clamped ||
                    capabilityLimitsDecision?.steering_rate_clamped
                      ? "yes"
                      : "no"}
                  </strong>
                </div>
              </div>
            </div>
            <div className="task-trace-list">
              {taskTraceGroups.length === 0 ? (
                <div className="empty-state">no task trace data</div>
              ) : (
                taskTraceGroups.map((group) => {
                  const groupDurationMs = taskTraceGroupDurationMs(group);
                  const groupSuccess = taskTraceGroupSuccess(group);
                  const groupDurationClass =
                    taskTraceDurationClass(groupDurationMs);
                  const hasChildren = group.children.length > 0;
                  const isCollapsed =
                    collapsedTaskTraceStages[group.name] === true;
                  return (
                    <div
                      className={`task-trace-stage-group ${
                        groupSuccess ? "pass" : "fail"
                      } latency-${groupDurationClass}`}
                      key={group.name}
                    >
                      <button
                        className="task-trace-stage-toggle"
                        disabled={!hasChildren}
                        onClick={() => toggleTaskTraceStage(group.name)}
                        type="button"
                      >
                        <span className="task-trace-stage-head">
                          <span className="task-trace-stage-name">
                            {hasChildren ? (
                              isCollapsed ? (
                                <ChevronRight size={14} />
                              ) : (
                                <ChevronDown size={14} />
                              )
                            ) : (
                              <span className="task-trace-stage-icon-spacer" />
                            )}
                            {group.name}
                          </span>
                          <span
                            className={`task-trace-duration latency-${groupDurationClass}`}
                          >
                            {formatNumber(groupDurationMs, 3)} ms
                          </span>
                        </span>
                        <span className="task-trace-stage-meta">
                          <span>{taskTraceGroupMeta(group)}</span>
                          {group.stageTrace != null ? (
                            <>
                              <span>
                                evidence {group.stageTrace.evidence_before}→
                                {group.stageTrace.evidence_after}
                              </span>
                              <span>
                                trajectories {group.stageTrace.trajectories_before}→
                                {group.stageTrace.trajectories_after}
                              </span>
                            </>
                          ) : null}
                        </span>
                        {group.stageTrace?.summary ? (
                          <small>{group.stageTrace.summary}</small>
                        ) : null}
                      </button>
                      {!isCollapsed && hasChildren ? (
                        <div className="task-trace-children">
                          {group.children.map((task, index) => {
                            const childDurationClass =
                              taskTraceDurationClass(task.duration_ms);
                            return (
                              <div
                                className={`task-trace-row ${
                                  task.success ? "pass" : "fail"
                                } latency-${childDurationClass}`}
                                key={`${task.name}-${index}`}
                              >
                                <div className="task-trace-head">
                                  <span>{taskTraceChildName(task.name)}</span>
                                  <span
                                    className={`task-trace-duration latency-${childDurationClass}`}
                                  >
                                    {formatNumber(task.duration_ms, 3)} ms
                                  </span>
                                </div>
                                <div className="task-trace-meta">
                                  <span>{task.success ? "PASS" : "FAIL"}</span>
                                  <span>
                                    evidence {task.evidence_before}→
                                    {task.evidence_after}
                                  </span>
                                  <span>
                                    trajectories {task.trajectories_before}→
                                    {task.trajectories_after}
                                  </span>
                                </div>
                                {task.summary ? (
                                  <small>{task.summary}</small>
                                ) : null}
                              </div>
                            );
                          })}
                        </div>
                      ) : null}
                    </div>
                  );
                })
              )}
            </div>
          </div>

          <div className="panel-block">
            <div className="panel-title">Thresholds</div>
            <div className="threshold-list">
              {(currentFrame?.threshold_comparisons ?? []).length === 0 ? (
                <div className="empty-state">no threshold data</div>
              ) : (
                (currentFrame?.threshold_comparisons ?? []).map((item, index) => (
                  <div className="threshold-row" key={`${item.source}-${item.target_id}-${item.metric}-${index}`}>
                    <div className="task-trace-head">
                      <span>
                        {item.source} /{" "}
                        {thresholdMetricLabel(item.source, item.metric)}
                      </span>
                      <strong>{formatNumber(item.value)} {item.unit}</strong>
                    </div>
                    <div className="threshold-values">
                      <span>W {formatNumber(item.warning)}</span>
                      <span>I {formatNumber(item.imminent)}</span>
                      <span>C {formatNumber(item.critical)}</span>
                      <span>{item.result}</span>
                    </div>
                    <small>{item.target_id || "no target"}</small>
                  </div>
                ))
              )}
            </div>
          </div>

          <div className="panel-block">
            <div className="panel-title">Capability Limits</div>
            {capabilityLimitsDecision == null ? (
              <div className="empty-state">no capability limit trace data</div>
            ) : (
              <div className="envelope-trace">
                <dl className="kv">
                  <div><dt>valid</dt><dd>{formatBoolean(capabilityLimitsDecision.valid)}</dd></div>
                  <div><dt>decel req</dt><dd>{formatNumber(capabilityLimitsDecision.requested_decelerate)}</dd></div>
                  <div><dt>decel range</dt><dd>[{formatNumber(capabilityLimitsDecision.min_allowed_decelerate)}, {formatNumber(capabilityLimitsDecision.max_allowed_decelerate)}]</dd></div>
                  <div><dt>decel final</dt><dd>{formatNumber(capabilityLimitsDecision.final_decelerate)} {capabilityLimitsDecision.decelerate_clamped ? "CLAMPED" : ""}</dd></div>
                  <div><dt>steer req</dt><dd>{formatNumber(capabilityLimitsDecision.requested_steering)} deg</dd></div>
                  <div><dt>steer limit</dt><dd>±{formatNumber(capabilityLimitsDecision.max_abs_steering)} deg</dd></div>
                  <div><dt>steer final</dt><dd>{formatNumber(capabilityLimitsDecision.final_steering)} {capabilityLimitsDecision.steering_clamped ? "CLAMPED" : ""}</dd></div>
                  <div><dt>rate req/final</dt><dd>{formatNumber(capabilityLimitsDecision.requested_steering_rate)} / {formatNumber(capabilityLimitsDecision.final_steering_rate)}</dd></div>
                </dl>
              </div>
            )}
          </div>
          </InspectorSection>

          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.advanced}
            onToggle={() => toggleInspectorSection("advanced")}
            order={40}
            owner="model"
            title="System Context"
          >
          <div className="panel-block">
            <div className="panel-title">Platoon Safety</div>
            <div className="risk-readable-summary">
              {formatText(currentFrame?.platoon?.function_mode)} /{" "}
              {formatText(currentFrame?.platoon?.stage)}; target{" "}
              {formatText(
                currentFrame?.platoon?.target_vehicle_id ??
                  currentFrame?.platoon?.lead_vehicle_id,
              )}
            </div>
            <div className="key-evidence-card">
              <div className="key-evidence-title">Platoon Facts</div>
              <div className="key-evidence-grid">
                <div className="key-evidence-field">
                  <span>state</span>
                  <strong>{formatText(currentFrame?.platoon?.platoon_state)}</strong>
                </div>
                <div className="key-evidence-field">
                  <span>scenario</span>
                  <strong>{formatText(currentFrame?.platoon?.scenario)}</strong>
                </div>
                <div className="key-evidence-field">
                  <span>THW</span>
                  <strong>
                    {formatNumber(currentFrame?.platoon?.thw_sec)} /{" "}
                    {formatNumber(currentFrame?.platoon?.target_thw_sec)} s
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>TTC</span>
                  <strong>{formatNumber(currentFrame?.platoon?.ttc_sec)} s</strong>
                </div>
              </div>
            </div>
            <dl className="kv">
              <div>
                <dt>mode</dt>
                <dd>{formatText(currentFrame?.platoon?.function_mode)}</dd>
              </div>
              <div>
                <dt>stage</dt>
                <dd>{formatText(currentFrame?.platoon?.stage)}</dd>
              </div>
              <div>
                <dt>state</dt>
                <dd>{formatText(currentFrame?.platoon?.platoon_state)}</dd>
              </div>
              <div>
                <dt>scenario</dt>
                <dd>{formatText(currentFrame?.platoon?.scenario)}</dd>
              </div>
              <div>
                <dt>target</dt>
                <dd>
                  {formatText(
                    currentFrame?.platoon?.target_vehicle_id ??
                      currentFrame?.platoon?.lead_vehicle_id,
                  )}
                </dd>
              </div>
              <div>
                <dt>THW</dt>
                <dd>
                  {formatNumber(currentFrame?.platoon?.thw_sec)} /{" "}
                  {formatNumber(currentFrame?.platoon?.target_thw_sec)} s
                </dd>
              </div>
              <div>
                <dt>longitudinal gap</dt>
                <dd>
                  {formatNumber(currentFrame?.platoon?.inter_distance_m)} /{" "}
                  {formatNumber(
                    currentFrame?.platoon?.target_inter_distance_m,
                  )}{" "}
                  m
                </dd>
              </div>
              <div>
                <dt>rel speed</dt>
                <dd>
                  {formatNumber(currentFrame?.platoon?.relative_speed_mps)} m/s
                </dd>
              </div>
              <div>
                <dt>speed</dt>
                <dd>
                  {formatNumber(currentFrame?.platoon?.target_speed_mps)} /{" "}
                  {formatNumber(currentFrame?.platoon?.lead_speed_mps)} m/s
                </dd>
              </div>
              <div>
                <dt>TTC</dt>
                <dd>{formatNumber(currentFrame?.platoon?.ttc_sec)} s</dd>
              </div>
            </dl>
          </div>

          <div className="panel-block">
            <div className="panel-title">Planning</div>
            <div className="risk-readable-summary">
              {formatText(currentFrame?.planning_status?.mode)} /{" "}
              {formatText(currentFrame?.planning_status?.scenario)} /{" "}
              {formatText(currentFrame?.planning_status?.stage)}
            </div>
            <div className="key-evidence-card">
              <div className="key-evidence-title">Planning Facts</div>
              <div className="key-evidence-grid">
                <div className="key-evidence-field">
                  <span>trajectory</span>
                  <strong>
                    {formatText(currentFrame?.planning_status?.trajectory_type)}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>lane</span>
                  <strong>
                    {formatText(currentFrame?.planning_status?.path_id)} -&gt;{" "}
                    {formatText(currentFrame?.planning_status?.target_lane_id)}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>replan</span>
                  <strong className="boolean-value">
                    {formatBoolean(currentFrame?.planning_status?.is_replan)}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>delay</span>
                  <strong>
                    {formatNumber(currentFrame?.planning_status?.delay_ms, 0)} ms
                  </strong>
                </div>
              </div>
            </div>
            <dl className="kv">
              <div>
                <dt>mode</dt>
                <dd>{formatText(currentFrame?.planning_status?.mode)}</dd>
              </div>
              <div>
                <dt>scenario</dt>
                <dd>{formatText(currentFrame?.planning_status?.scenario)}</dd>
              </div>
              <div>
                <dt>stage</dt>
                <dd>{formatText(currentFrame?.planning_status?.stage)}</dd>
              </div>
              <div>
                <dt>traj</dt>
                <dd>
                  {formatText(currentFrame?.planning_status?.trajectory_type)}
                </dd>
              </div>
              <div>
                <dt>lane</dt>
                <dd>
                  {formatText(currentFrame?.planning_status?.path_id)} -&gt;{" "}
                  {formatText(currentFrame?.planning_status?.target_lane_id)}
                </dd>
              </div>
              <div>
                <dt>replan</dt>
                <dd>{formatBoolean(currentFrame?.planning_status?.is_replan)}</dd>
              </div>
              <div>
                <dt>delay</dt>
                <dd>{formatNumber(currentFrame?.planning_status?.delay_ms, 0)} ms</dd>
              </div>
              <div>
                <dt>stamp</dt>
                <dd>
                  {formatLogTime(currentFrame?.planning_status?.timestamp_sec)}
                </dd>
              </div>
              <div>
                <dt>err</dt>
                <dd>{formatText(currentFrame?.planning_status?.error_code)}</dd>
              </div>
            </dl>
          </div>

          <div className="panel-block">
            <div className="panel-title">Control</div>
            <div className="risk-readable-summary">
              steer {formatNumber(currentFrame?.control_status?.steering_cmd_deg)} /{" "}
              {formatNumber(currentFrame?.control_status?.steering_actual_deg)} deg;
              acc{" "}
              {formatNumber(currentFrame?.control_status?.acceleration_cmd_mps2)} /{" "}
              {formatNumber(currentFrame?.control_status?.acceleration_actual_mps2)}
              {" "}m/s2
            </div>
            <div className="key-evidence-card">
              <div className="key-evidence-title">Control Facts</div>
              <div className="key-evidence-grid">
                <div className="key-evidence-field">
                  <span>brake</span>
                  <strong className="boolean-value">
                    {formatBoolean(currentFrame?.control_status?.brake_cmd)}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>e-brake</span>
                  <strong className="boolean-value">
                    {formatBoolean(currentFrame?.control_status?.emergency_brake)}
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>lat err</span>
                  <strong>
                    {formatNumber(currentFrame?.control_status?.lateral_error_m)} m
                  </strong>
                </div>
                <div className="key-evidence-field">
                  <span>delay</span>
                  <strong>
                    {formatNumber(currentFrame?.control_status?.delay_ms, 0)} ms
                  </strong>
                </div>
              </div>
            </div>
            <dl className="kv">
              <div>
                <dt>steer</dt>
                <dd>
                  {formatNumber(currentFrame?.control_status?.steering_cmd_deg)} /{" "}
                  {formatNumber(
                    currentFrame?.control_status?.steering_actual_deg,
                  )}{" "}
                  deg
                </dd>
              </div>
              <div>
                <dt>acc</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.control_status?.acceleration_cmd_mps2,
                  )}{" "}
                  /{" "}
                  {formatNumber(
                    currentFrame?.control_status?.acceleration_actual_mps2,
                  )}{" "}
                  m/s2
                </dd>
              </div>
              <div>
                <dt>brake</dt>
                <dd>{formatBoolean(currentFrame?.control_status?.brake_cmd)}</dd>
              </div>
              <div>
                <dt>e-brake</dt>
                <dd>
                  {formatBoolean(currentFrame?.control_status?.emergency_brake)}
                </dd>
              </div>
              <div>
                <dt>lat err</dt>
                <dd>
                  {formatNumber(currentFrame?.control_status?.lateral_error_m)} m
                </dd>
              </div>
              <div>
                <dt>spd err</dt>
                <dd>
                  {formatNumber(currentFrame?.control_status?.speed_error_mps)} m/s
                </dd>
              </div>
              <div>
                <dt>solver</dt>
                <dd>{formatText(currentFrame?.control_status?.solver_status)}</dd>
              </div>
              <div>
                <dt>delay</dt>
                <dd>{formatNumber(currentFrame?.control_status?.delay_ms, 0)} ms</dd>
              </div>
            </dl>
          </div>
          </InspectorSection>

          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.inputsDerived}
            onToggle={() => toggleInspectorSection("inputsDerived")}
            order={20}
            owner="model"
            title="Inputs & World Model"
          >
          <div className="panel-block">
            <div className="panel-title">Primary Driver Model</div>
            <dl className="kv">
              <div>
                <dt>trajectory</dt>
                <dd>
                  {formatBoolean(
                    currentFrame?.primary_driver_model?.planning_trajectory?.valid,
                  )}
                </dd>
              </div>
              <div>
                <dt>points</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.primary_driver_model?.planning_trajectory
                      ?.point_count,
                    0,
                  )}
                </dd>
              </div>
              <div>
                <dt>horizon</dt>
                <dd>
                  {formatNumber(
                    currentFrame?.primary_driver_model?.planning_trajectory
                      ?.horizon_time_sec,
                  )} s / {formatNumber(
                    currentFrame?.primary_driver_model?.planning_trajectory
                      ?.horizon_distance_m,
                  )} m
                </dd>
              </div>
            </dl>
            <ModelIssueList
              issues={currentFrame?.primary_driver_model?.issues ?? []}
            />
          </div>

          <div className="panel-block">
            <div className="panel-title">Ego Model</div>
            <ModelIssueList issues={currentFrame?.ego_model?.issues ?? []} />
          </div>

          <div className="panel-block">
            <div className="panel-title">World Model Issues</div>
            <ModelIssueList issues={currentFrame?.world_model?.issues ?? []} />
          </div>

          <div className="panel-block">
            <div className="panel-title">Input Health</div>
            <dl className="kv">
              <div>
                <dt>observe</dt>
                <dd>{formatBoolean(currentFrame?.input_health?.observation_ready)}</dd>
              </div>
              <div>
                <dt>longitudinal</dt>
                <dd>{formatBoolean(currentFrame?.input_health?.longitudinal_ready)}</dd>
              </div>
              <div>
                <dt>lateral</dt>
                <dd>{formatBoolean(currentFrame?.input_health?.lateral_ready)}</dd>
              </div>
              <div>
                <dt>loc</dt>
                <dd>{formatNumber(currentFrame?.input_health?.localization_delay_ms, 0)} ms</dd>
              </div>
              <div>
                <dt>chassis</dt>
                <dd>{formatNumber(currentFrame?.input_health?.chassis_delay_ms, 0)} ms</dd>
              </div>
              <div>
                <dt>planning</dt>
                <dd>{formatNumber(currentFrame?.input_health?.planning_delay_ms, 0)} ms</dd>
              </div>
              <div>
                <dt>prediction</dt>
                <dd>{formatNumber(currentFrame?.input_health?.prediction_delay_ms, 0)} ms</dd>
              </div>
              <div>
                <dt>occ</dt>
                <dd>{formatNumber(currentFrame?.input_health?.occ_delay_ms, 0)} ms</dd>
              </div>
              <div>
                <dt>control</dt>
                <dd>{formatNumber(currentFrame?.input_health?.control_delay_ms, 0)} ms</dd>
              </div>
              <div>
                <dt>sensor</dt>
                <dd>{formatBoolean(currentFrame?.input_health?.sensor_lost)}</dd>
              </div>
              <div>
                <dt>stale</dt>
                <dd>{staleTopics.length > 0 ? staleTopics.join(", ") : "-"}</dd>
              </div>
            </dl>
            <ModelIssueList issues={currentFrame?.input_health?.issues ?? []} />
          </div>

          <div className="panel-block">
            <div className="panel-title">Raw Topics</div>
            <div className="topic-list">
              {topicStates.length === 0 ? (
                <div className="empty-state">no topic metadata</div>
              ) : (
                topicStates.map((topic) => (
                  <div
                    className={topicStateClass(topic.received, topic.stale)}
                    key={topic.name}
                    title={topic.name}
                  >
                    <div className="topic-row-head">
                      <span>{topicShortName(topic.name)}</span>
                      <span>
                        {topic.received !== true
                          ? "missing"
                          : topic.stale === true
                            ? "stale"
                            : "live"}
                      </span>
                    </div>
                    <dl className="kv compact">
                      <div>
                        <dt>count</dt>
                        <dd>{formatNumber(topic.element_count, 0)}</dd>
                      </div>
                      <div>
                        <dt>delay</dt>
                        <dd>{formatNumber(topic.delay_ms, 0)} ms</dd>
                      </div>
                      <div>
                        <dt>stamp</dt>
                        <dd>{formatLogTime(topic.message_timestamp_sec)}</dd>
                      </div>
                    </dl>
                  </div>
                ))
              )}
            </div>
          </div>

          <div className="panel-block">
            <div className="panel-title">Derived Counts</div>
            <dl className="kv">
              <div>
                <dt>prediction</dt>
                <dd>
                  {currentFrame?.world_model?.prediction_obstacle_count ??
                    currentFrame?.prediction_obstacles?.length ??
                    0} obstacles
                </dd>
              </div>
              <div>
                <dt>processed pred</dt>
                <dd>
                  {currentFrame?.world_model
                    ?.processed_prediction_obstacle_count ?? 0} obstacles
                </dd>
              </div>
              <div>
                <dt>static pred</dt>
                <dd>
                  {currentFrame?.world_model?.static_prediction_obstacle_count ??
                    0} obstacles
                </dd>
              </div>
              <div>
                <dt>dynamic pred</dt>
                <dd>
                  {currentFrame?.world_model?.dynamic_prediction_obstacle_count ??
                    0} obstacles
                </dd>
              </div>
              <div>
                <dt>raw occ</dt>
                <dd>{currentFrame?.occ_polygons?.length ?? 0} polygons</dd>
              </div>
              <div>
                <dt>processed occ</dt>
                <dd>
                  {currentFrame?.world_model?.processed_occ_polygon_count ?? 0}{" "}
                  polygons
                </dd>
              </div>
              <div>
                <dt>static occ</dt>
                <dd>
                  {currentFrame?.static_occ_polygons?.length ?? 0} polygons
                </dd>
              </div>
              <div>
                <dt>dynamic occ</dt>
                <dd>
                  {currentFrame?.dynamic_occ_polygons?.length ?? 0} polygons
                </dd>
              </div>
              <div>
                <dt>swept</dt>
                <dd>{currentFrame?.swept_polygons?.length ?? 0} polygons</dd>
              </div>
              <div>
                <dt>freespace</dt>
                <dd>
                  {currentFrame?.world_model?.freespace_static_obstacle_count ??
                    0} static obs
                </dd>
              </div>
              <div>
                <dt>lat escape obs</dt>
                <dd>
                  {currentFrame?.world_model
                    ?.lateral_escape_obstacle_polygon_count ?? 0} polygons
                </dd>
              </div>
              <div>
                <dt>triggers</dt>
                <dd>{currentFrame?.risk_triggers?.length ?? 0} points</dd>
              </div>
              <div>
                <dt>collisions</dt>
                <dd>{currentFrame?.collision_events?.length ?? 0} events</dd>
              </div>
              <div>
                <dt>nearest</dt>
                <dd>
                  {nearestRiskEvidence == null
                    ? "-"
                    : `${nearestRiskEvidence.source} ${
                        nearestRiskEvidence.metricLabel
                      } ${formatNumber(
                        nearestRiskEvidence.metricValue,
                      )} m / TTC ${formatNumber(nearestRiskEvidence.ttcSec)} s`}
                </dd>
              </div>
            </dl>
          </div>
          </InspectorSection>

          <InspectorSection
            activeOwner={inspectorOwner}
            collapsed={collapsedInspectorSections.riskDetails}
            onToggle={() => toggleInspectorSection("riskDetails")}
            order={60}
            owner="risk"
            title="Evidence Details"
          >
          <div className="panel-block">
            <div className="panel-title">Risk Evidence Details</div>
            <div className="evidence-list">
              {(currentFrame?.risk_evidences ?? []).length === 0 ? (
                <div className="empty-state">none</div>
              ) : (
                (currentFrame?.risk_evidences ?? []).map((evidence, index) => {
                  const metric = evidencePrimaryMetric(evidence);
                  const evidenceFields = buildRiskEvidenceFields(
                    currentFrame,
                    evidence,
                    metric,
                  );
                  return (
                    <div
                      className="evidence-item"
                      key={`${index}-${evidence.source}`}
                    >
                      <div className="evidence-head">
                        <span>{evidence.source}</span>
                        <span
                          style={{
                            color: severityColor(evidence.severity),
                          }}
                        >
                          {evidence.severity}
                        </span>
                      </div>
                      <div className="evidence-summary">
                        {evidence.source} · {metric.label}{" "}
                        {formatNumber(metric.value)} {metric.unit} · TTC{" "}
                        {formatNumber(evidence.ttc_sec)} s
                      </div>
                      <div className="key-evidence-grid compact-grid">
                        {evidenceFields.map((field) => (
                          <div className="key-evidence-field" key={field.key}>
                            <span>{field.label}</span>
                            <strong>{field.value}</strong>
                          </div>
                        ))}
                      </div>
                      <details className="raw-reason compact">
                        <summary>Evidence reason</summary>
                        <pre>{formatText(evidence.reason)}</pre>
                      </details>
                    </div>
                  );
                })
              )}
            </div>
          </div>
          </InspectorSection>

          <ScenePanel sceneContext={currentFrame?.scene_context ?? null} />

          </aside>
        ) : null}
        {showCustomPlots ? (
          <CustomPlotPanel
            currentIndex={currentIndex}
            frames={frames}
            onClose={() => setShowCustomPlots(false)}
            onSelectFrame={selectFrame}
          />
        ) : null}
      </section>
      {showAnalysis ? (
        <RiskAnalysisPanel
          analysis={riskAnalysis}
          onClose={() => setShowAnalysis(false)}
        />
      ) : null}
    </main>
  );
}
