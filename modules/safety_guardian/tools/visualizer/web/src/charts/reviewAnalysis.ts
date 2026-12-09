import {
  SafetyGuardianDebugFrame, effectiveRiskSeverity, severityLevel,
  evidenceTtcSec, evidenceTargetId,
} from "../data/debugFrame";
import type { DistanceFrame } from "../data/workbenchReplay";

export interface ReviewContext {
  sourcePath: string;
  summary?: string;
  status?: string;
  nearestTimestamp?: number | null;
  evaluationStart?: number | null;
  evaluationEnd?: number | null;
  activationReason?: string | null;
  scheduledRun?: boolean;
  firstGuardianRequest?: number | null;
  firstGuardianApplied?: number | null;
  firstCollisionTimestamp?: number | null;
}

export interface TtcSample { value: number; target: string; source: string }
export interface AttentionWindow {
  start: number; end: number; anchor: number;
  label: string; kind: "risk" | "ttc" | "nearest" | "activation";
}

export function replayStartIndex(frames: SafetyGuardianDebugFrame[]): number {
  // Initialization frames can carry wall time before the first /clock tick.
  // Keep raw records, but start playback timing at the first valid ego frame.
  return Math.max(0, frames.findIndex(f => f.ego?.valid && f.timestamp_sec != null &&
    Number.isFinite(f.timestamp_sec) && f.timestamp_sec > 0));
}

function finiteTtc(value: unknown): value is number {
  // 1e9 is the producer's no-hit sentinel. Missing/non-finite values are never zero.
  return typeof value === "number" && Number.isFinite(value) && value >= 0 && value < 1e6;
}

export function frameTtc(frame: SafetyGuardianDebugFrame): TtcSample | null {
  const events = (frame.collision_events ?? []).filter(e => e.valid !== false && finiteTtc(e.ttc_sec));
  if (events.length) {
    const event = events.reduce((a, b) => a.ttc_sec! <= b.ttc_sec! ? a : b);
    return { value: event.ttc_sec!, target: event.target_id || "未标注", source: `碰撞预测 / ${event.trajectory_source || event.source || "collision_events"}` };
  }
  const evidence = [...(frame.risk_evidences ?? []), frame.safety_codriver?.highest_risk]
    .flatMap(e => e ? [{ severity: "NONE" as const, reason: "", ...e }] : [])
    .filter(e => finiteTtc(evidenceTtcSec(e)));
  if (!evidence.length) return null;
  const item = evidence.reduce((a, b) => evidenceTtcSec(a)! <= evidenceTtcSec(b)! ? a : b);
  return { value: evidenceTtcSec(item)!, target: evidenceTargetId(item) || "未标注",
    source: item?.details?.kind === "ObstacleNearDetails" ? "风险证据 / 横向 TTC" : "风险证据 / ttc_sec" };
}

export function reviewWindows(frames: SafetyGuardianDebugFrame[], context?: ReviewContext): AttentionWindow[] {
  if (!frames.length) return [];
  const stamp = (i: number) => frames[i].timestamp_sec ?? NaN;
  const windows: AttentionWindow[] = [];
  const nearest = (time: number) => frames.reduce((best, f, i) =>
    Number.isFinite(stamp(i)) && (!Number.isFinite(stamp(best)) || Math.abs(stamp(i) - time) < Math.abs(stamp(best) - time)) ? i : best, 0);
  const add = (anchor: number, label: string, kind: AttentionWindow["kind"], begin = anchor, end = anchor) => {
    const lo = stamp(begin) - 2, hi = stamp(end) + 2;
    let start = begin, stop = end;
    while (start > 0 && stamp(start - 1) >= lo) start--;
    while (stop + 1 < frames.length && stamp(stop + 1) <= hi) stop++;
    windows.push({ start, end: stop, anchor, label, kind });
  };
  let start = -1, lastRisk = -1, anchor = -1, peak = 0;
  const flush = () => {
    if (start >= 0) add(anchor, `风险区间 ${windows.filter(w => w.kind === "risk").length + 1}`, "risk", start, lastRisk);
    start = -1; peak = 0;
  };
  frames.forEach((frame, i) => {
    const level = severityLevel(effectiveRiskSeverity(frame));
    if (!level) return;
    if (lastRisk >= 0 && (!Number.isFinite(stamp(i) - stamp(lastRisk)) || stamp(i) - stamp(lastRisk) > 1)) flush();
    if (start < 0) { start = i; anchor = i; }
    if (level > peak) { peak = level; anchor = i; }
    lastRisk = i;
  });
  flush();
  let minimum = Infinity, minIndex = -1;
  frames.forEach((frame, i) => { const sample = frameTtc(frame); if (sample && sample.value < minimum) { minimum = sample.value; minIndex = i; } });
  if (minIndex >= 0) add(minIndex, `最小 TTC ${minimum.toFixed(2)} s`, "ttc");
  for (const [time, label, kind] of [
    [context?.nearestTimestamp, "最小净距", "nearest"],
    [context?.evaluationStart, context?.status === "WARN" ? "动力学切入（未评成）" : "闭环激活 / 评测起点", "activation"],
    [context?.firstGuardianRequest, "SG 首次请求快照", "activation"],
    [context?.firstGuardianApplied, "模型首次采用 SG 指令", "activation"],
    [context?.firstCollisionTimestamp, "首次几何相交", "nearest"],
  ] as const) {
    if (typeof time === "number" && Number.isFinite(time) &&
        frames.some(f => f.timestamp_sec != null && Math.abs(f.timestamp_sec - time) < .5)) {
      const after = kind === "activation" ? frames.findIndex(f => (f.timestamp_sec ?? -Infinity) >= time && f.ego?.valid) : -1;
      add(after >= 0 ? after : nearest(time), label, kind);
    }
  }
  return windows.sort((a, b) => a.anchor - b.anchor);
}

export const COMFORT_MARGIN_M = 1.5;
export const RECOVERY_TARGET_M = 3.0;
export const RISK_CLEAR_HOLD_FRAMES = 5;

export type ResolutionVerdict = "resolved" | "marginal" | "collision" | "unknown";

/** ReviewContext plus the post-activation geometric clearance series. */
export interface ResolutionContext extends ReviewContext {
  distanceFrames?: DistanceFrame[];
}

export interface ResolutionAnalysis {
  /** Validated samples (finite, ascending t) rendered by the distance curve. */
  samples: DistanceFrame[];
  minSample: DistanceFrame;
  /** SG frame_index nearest to minSample.t (the "#563" label); null when unmappable. */
  minFrameIndex: number | null;
  activationFrameIndex: number | null;
  activationTime: number;
  timeToMinSec: number | null;
  /** First sample after the min with d >= RECOVERY_TARGET_M; null when never reached. */
  recoverSample: DistanceFrame | null;
  recoveryDeltaSec: number | null;
  /** Max d after the min; null when the min is the last sample. */
  recoveryPeak: number | null;
  incompleteRecovery: boolean;
  endDistance: number;
  /** First SG frame after the min with NONE severity held RISK_CLEAR_HOLD_FRAMES. */
  riskClearFrameIndex: number | null;
  verdict: ResolutionVerdict;
  comfortNote: boolean;
}

export interface OnlineMinGap {
  value: number;
  frameIndex: number;
  targetId: string | null;
}

/** Nearest frame_index (log label) to a timestamp; null when no finite stamps. */
export function nearestFrameIndexByTime(
  frames: SafetyGuardianDebugFrame[],
  time: number,
): number | null {
  let best: number | null = null;
  let bestDelta = Number.POSITIVE_INFINITY;
  for (const frame of frames) {
    const stamp = frame.timestamp_sec;
    if (stamp == null || !Number.isFinite(stamp)) continue;
    const delta = Math.abs(stamp - time);
    if (delta < bestDelta) { bestDelta = delta; best = frame.frame_index; }
  }
  return best;
}

function nearestFramePositionByTime(
  frames: SafetyGuardianDebugFrame[],
  time: number,
): number {
  let best = -1;
  let bestDelta = Number.POSITIVE_INFINITY;
  frames.forEach((frame, i) => {
    const stamp = frame.timestamp_sec;
    if (stamp == null || !Number.isFinite(stamp)) return;
    const delta = Math.abs(stamp - time);
    if (delta < bestDelta) { bestDelta = delta; best = i; }
  });
  return best;
}

export function resolutionAnalysis(
  frames: SafetyGuardianDebugFrame[],
  context?: ResolutionContext,
): ResolutionAnalysis | null {
  const raw = context?.distanceFrames;
  if (!Array.isArray(raw) || raw.length === 0) return null;
  const samples = raw
    .filter(sample => sample != null && Number.isFinite(sample.t) && Number.isFinite(sample.d))
    .sort((a, b) => a.t - b.t);
  if (!samples.length) return null;

  let minPos = 0;
  samples.forEach((sample, i) => { if (sample.d < samples[minPos].d) minPos = i; });
  const minSample = samples[minPos];

  const activationTime = typeof context?.evaluationStart === "number" &&
    Number.isFinite(context.evaluationStart) ? context.evaluationStart : samples[0].t;
  const activationFrameIndex = frames.find(frame =>
    typeof frame.timestamp_sec === "number" && frame.timestamp_sec >= activationTime)?.frame_index
    ?? nearestFrameIndexByTime(frames, activationTime);
  const timeToMinSec = minSample.t - activationTime;

  let recoverSample: DistanceFrame | null = null;
  for (let i = minPos + 1; i < samples.length; i++) {
    if (samples[i].d >= RECOVERY_TARGET_M) { recoverSample = samples[i]; break; }
  }
  let recoveryPeak: number | null = null;
  for (let i = minPos + 1; i < samples.length; i++) {
    if (recoveryPeak == null || samples[i].d > recoveryPeak) recoveryPeak = samples[i].d;
  }

  // Risk-clear: first frame strictly after the min frame whose NONE run
  // reaches RISK_CLEAR_HOLD_FRAMES; report the run's first frame_index.
  let riskClearFrameIndex: number | null = null;
  const minPosition = nearestFramePositionByTime(frames, minSample.t);
  if (minPosition >= 0) {
    let runStart = -1;
    for (let i = minPosition + 1; i < frames.length; i++) {
      if (effectiveRiskSeverity(frames[i]) === "NONE") {
        if (runStart < 0) runStart = i;
        if (i - runStart + 1 >= RISK_CLEAR_HOLD_FRAMES) {
          riskClearFrameIndex = frames[runStart].frame_index;
          break;
        }
      } else {
        runStart = -1;
      }
    }
  }

  let verdict: ResolutionVerdict;
  if (context?.status === "WARN") verdict = "unknown";
  else if (context?.status === "FAIL" || minSample.d <= 0) verdict = "collision";
  else if (recoverSample != null && riskClearFrameIndex != null) verdict = "resolved";
  else verdict = "marginal";

  return {
    samples,
    minSample,
    minFrameIndex: nearestFrameIndexByTime(frames, minSample.t),
    activationFrameIndex,
    activationTime,
    timeToMinSec,
    recoverSample,
    recoveryDeltaSec: recoverSample != null ? recoverSample.t - minSample.t : null,
    recoveryPeak,
    incompleteRecovery: recoverSample == null,
    endDistance: samples[samples.length - 1].d,
    riskClearFrameIndex,
    verdict,
    comfortNote: minSample.d > 0 && minSample.d < COMFORT_MARGIN_M,
  };
}

/** Minimum of risk_evidences[].details.gap_m / body_gap_m over the whole log.
 * SG's online estimate, NOT geometric truth — keep labeled as such in the UI. */
export function globalOnlineMinGap(
  frames: SafetyGuardianDebugFrame[],
): OnlineMinGap | null {
  let best: OnlineMinGap | null = null;
  for (const frame of frames) {
    for (const evidence of frame.risk_evidences ?? []) {
      const details = evidence?.details;
      if (details == null) continue;
      for (const value of [details.gap_m, details.body_gap_m]) {
        if (value == null || !Number.isFinite(value)) continue;
        if (best == null || value < best.value) {
          best = { value, frameIndex: frame.frame_index, targetId: evidenceTargetId(evidence) || null };
        }
      }
    }
  }
  return best;
}
