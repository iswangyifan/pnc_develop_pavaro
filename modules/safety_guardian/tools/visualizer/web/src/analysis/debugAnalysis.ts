import {
  SafetyGuardianDebugFrame,
  collisionEventTtcSec,
  effectiveRiskSeverity,
  effectiveRiskSource,
} from "../data/debugFrame";

const infLimit = 1.0e8;

export interface RiskAnalysisRow {
  source: string;
  severity: string;
  count: number;
}

export interface ActionAnalysisRow {
  source: string;
  action: string;
  count: number;
}

export interface EventAnalysisRow {
  source: string;
  trigger: string;
  warning: number;
  imminent: number;
  critical: number;
  overlap: number;
  noOverlap: number;
  clearP50: number | null;
  bodyP50: number | null;
  bufferP50: number | null;
  stopP50: number | null;
  timeP50: number | null;
}

export interface RunAnalysisRow {
  source: string;
  severity: string;
  maxFrames: number;
  startFrame: number;
  endFrame: number;
}

export interface CriticalSampleRow {
  frame: number;
  source: string;
  trigger: string;
  clearance: number | null;
  body: number | null;
  buffer: number | null;
  stop: number | null;
  time: number | null;
  reason: string;
}

export interface DebugAnalysis {
  frameCount: number;
  riskFrameCount: number;
  durationSec: number | null;
  riskRows: RiskAnalysisRow[];
  actionRows: ActionAnalysisRow[];
  eventRows: EventAnalysisRow[];
  runRows: RunAnalysisRow[];
  criticalSamples: CriticalSampleRow[];
  findings: string[];
}

interface RunState {
  currentStart: number | null;
  currentEnd: number | null;
  maxStart: number;
  maxEnd: number;
  maxFrames: number;
}

function finiteMetric(value: number | null | undefined): number | null {
  if (value == null || !Number.isFinite(value) || Math.abs(value) >= infLimit) {
    return null;
  }
  return value;
}

function severityRank(severity: string): number {
  switch (severity) {
    case "WARNING":
      return 1;
    case "IMMINENT":
      return 2;
    case "CRITICAL":
      return 3;
    case "NONE":
      return 0;
    default:
      return -1;
  }
}

function percentile(values: Array<number | null>, ratio: number): number | null {
  const clean = values
    .filter((value): value is number => value != null && Number.isFinite(value))
    .sort((left, right) => left - right);
  if (clean.length === 0) {
    return null;
  }
  if (clean.length === 1) {
    return clean[0];
  }
  const pos = ratio * (clean.length - 1);
  const lower = Math.floor(pos);
  const upper = Math.ceil(pos);
  if (lower === upper) {
    return clean[lower];
  }
  const weight = pos - lower;
  return clean[lower] * (1 - weight) + clean[upper] * weight;
}

function actionSignature(frame: SafetyGuardianDebugFrame): string {
  if (frame.action.emergency_brake) {
    return "EMERGENCY_BRAKE";
  }
  if (frame.action.emergency_steering) {
    return "EMERGENCY_STEER";
  }
  if (frame.action.decelerate_isvalid) {
    return "DECEL";
  }
  if (frame.action.steering_isvalid) {
    return "STEER";
  }
  return "NONE";
}

function increment(map: Map<string, number>, key: string, count = 1): void {
  map.set(key, (map.get(key) ?? 0) + count);
}

function updateRun(runs: Map<string, RunState>, key: string, frame: number): void {
  const state =
    runs.get(key) ??
    {
      currentStart: null,
      currentEnd: null,
      maxStart: frame,
      maxEnd: frame,
      maxFrames: 0,
    };
  if (state.currentEnd == null || frame !== state.currentEnd + 1) {
    state.currentStart = frame;
    state.currentEnd = frame;
  } else {
    state.currentEnd = frame;
  }
  const length = state.currentEnd - (state.currentStart ?? state.currentEnd) + 1;
  if (length > state.maxFrames) {
    state.maxFrames = length;
    state.maxStart = state.currentStart ?? frame;
    state.maxEnd = state.currentEnd;
  }
  runs.set(key, state);
}

function splitKey(key: string): string[] {
  return key.split("\u0001");
}

function joinKey(...parts: string[]): string {
  return parts.join("\u0001");
}

export function analyzeDebugFrames(
  frames: SafetyGuardianDebugFrame[],
): DebugAnalysis {
  const riskCounts = new Map<string, number>();
  const actionCounts = new Map<string, number>();
  const eventCounts = new Map<string, number>();
  const overlapCounts = new Map<string, number>();
  const clearances = new Map<string, Array<number | null>>();
  const bodyClearances = new Map<string, Array<number | null>>();
  const bufferClearances = new Map<string, Array<number | null>>();
  const stopClearances = new Map<string, Array<number | null>>();
  const eventTimes = new Map<string, Array<number | null>>();
  const runs = new Map<string, RunState>();
  const criticalSamples: CriticalSampleRow[] = [];
  const timestamps: number[] = [];

  frames.forEach((frame, index) => {
    const frameIndex = Number.isFinite(frame.frame_index)
      ? frame.frame_index
      : index + 1;
    if (Number.isFinite(frame.timestamp_sec)) {
      timestamps.push(Number(frame.timestamp_sec));
    }
    const source = String(effectiveRiskSource(frame));
    const severity = String(effectiveRiskSeverity(frame));
    increment(riskCounts, joinKey(source, severity));
    increment(actionCounts, joinKey(source, actionSignature(frame)));
    if (severity !== "NONE") {
      updateRun(runs, joinKey(source, severity), frameIndex);
    }

    (frame.collision_events ?? []).forEach((event) => {
      if (event.valid === false) {
        return;
      }
      const eventSource = String(event.source ?? "UNKNOWN");
      const trigger = String(event.trigger_type ?? "UNKNOWN");
      const eventSeverity = String(event.severity ?? "UNKNOWN");
      const eventKey = joinKey(eventSource, trigger, eventSeverity);
      const metricKey = joinKey(eventSource, trigger);
      increment(eventCounts, eventKey);
      increment(overlapCounts, joinKey(eventSource, trigger, String(event.overlap === true)));
      const pushMetric = (
        map: Map<string, Array<number | null>>,
        value: number | null | undefined,
      ) => {
        const values = map.get(metricKey) ?? [];
        values.push(finiteMetric(value));
        map.set(metricKey, values);
      };
      pushMetric(clearances, event.risk_distance_m);
      pushMetric(bodyClearances, event.contour_distance_m);
      pushMetric(bufferClearances, event.buffered_contour_distance_m);
      pushMetric(stopClearances, event.stop_corridor_distance_m);
      pushMetric(eventTimes, collisionEventTtcSec(event));
      if (eventSeverity === "CRITICAL") {
        criticalSamples.push({
          frame: frameIndex,
          source: eventSource,
          trigger,
          clearance: finiteMetric(event.risk_distance_m),
          body: finiteMetric(event.contour_distance_m),
          buffer: finiteMetric(event.buffered_contour_distance_m),
          stop: finiteMetric(event.stop_corridor_distance_m),
          time: finiteMetric(collisionEventTtcSec(event)),
          reason: String(event.reason ?? frame.risk.reason ?? ""),
        });
      }
    });
  });

  const riskRows = [...riskCounts.entries()]
    .map(([key, count]) => {
      const [source, severity] = splitKey(key);
      return { source, severity, count };
    })
    .sort(
      (left, right) =>
        left.source.localeCompare(right.source) ||
        severityRank(left.severity) - severityRank(right.severity),
    );
  const actionRows = [...actionCounts.entries()]
    .map(([key, count]) => {
      const [source, action] = splitKey(key);
      return { source, action, count };
    })
    .sort(
      (left, right) =>
        left.source.localeCompare(right.source) ||
        left.action.localeCompare(right.action),
    );
  const eventMetricKeys = new Set<string>();
  eventCounts.forEach((_count, key) => {
    const [source, trigger] = splitKey(key);
    eventMetricKeys.add(joinKey(source, trigger));
  });
  const eventRows = [...eventMetricKeys]
    .map((key) => {
      const [source, trigger] = splitKey(key);
      return {
        source,
        trigger,
        warning: eventCounts.get(joinKey(source, trigger, "WARNING")) ?? 0,
        imminent: eventCounts.get(joinKey(source, trigger, "IMMINENT")) ?? 0,
        critical: eventCounts.get(joinKey(source, trigger, "CRITICAL")) ?? 0,
        overlap: overlapCounts.get(joinKey(source, trigger, "true")) ?? 0,
        noOverlap: overlapCounts.get(joinKey(source, trigger, "false")) ?? 0,
        clearP50: percentile(clearances.get(key) ?? [], 0.5),
        bodyP50: percentile(bodyClearances.get(key) ?? [], 0.5),
        bufferP50: percentile(bufferClearances.get(key) ?? [], 0.5),
        stopP50: percentile(stopClearances.get(key) ?? [], 0.5),
        timeP50: percentile(eventTimes.get(key) ?? [], 0.5),
      };
    })
    .sort(
      (left, right) =>
        left.source.localeCompare(right.source) ||
        left.trigger.localeCompare(right.trigger),
    );
  const runRows = [...runs.entries()]
    .map(([key, state]) => {
      const [source, severity] = splitKey(key);
      return {
        source,
        severity,
        maxFrames: state.maxFrames,
        startFrame: state.maxStart,
        endFrame: state.maxEnd,
      };
    })
    .sort((left, right) => right.maxFrames - left.maxFrames);

  const findings: string[] = [];
  const occBody = eventRows.find(
    (row) => row.source === "OCC_COLLISION" && row.trigger === "BODY_OVERLAP",
  );
  if (occBody != null && occBody.critical > 0 && occBody.overlap === occBody.critical) {
    findings.push(
      `OCC BODY_OVERLAP: ${occBody.critical} critical frames, all overlap=true.`,
    );
  }
  const occNear = eventRows.find(
    (row) => row.source === "OCC_COLLISION" && row.trigger === "NEAR_PATH",
  );
  if (occNear != null && occNear.noOverlap > 0) {
    findings.push(
      `OCC NEAR_PATH: ${occNear.noOverlap} no-overlap frames, p50 clearance ${formatMetric(
        occNear.clearP50,
      )}m.`,
    );
  }
  const prediction = eventRows.find((row) => row.source === "COLLISION");
  if (prediction != null && prediction.critical > 0 && prediction.noOverlap > prediction.overlap) {
    findings.push(
      `Prediction collision suspicious: ${prediction.noOverlap} no-overlap events but ${prediction.critical} critical events.`,
    );
  }

  const riskFrameCount = frames.filter(
    (frame) => effectiveRiskSeverity(frame) !== "NONE",
  ).length;
  const durationSec =
    timestamps.length >= 2 ? Math.max(...timestamps) - Math.min(...timestamps) : null;
  criticalSamples.sort((left, right) => {
    const leftClearance = left.body ?? left.clearance ?? Number.POSITIVE_INFINITY;
    const rightClearance = right.body ?? right.clearance ?? Number.POSITIVE_INFINITY;
    return leftClearance - rightClearance || left.frame - right.frame;
  });

  return {
    frameCount: frames.length,
    riskFrameCount,
    durationSec,
    riskRows,
    actionRows,
    eventRows,
    runRows,
    criticalSamples: criticalSamples.slice(0, 20),
    findings,
  };
}

export function formatMetric(value: number | null | undefined, digits = 3): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  return value.toFixed(digits);
}
