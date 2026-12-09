import { useMemo } from "react";
import type { SafetyGuardianDebugFrame } from "../data/debugFrame";
import type { DistanceFrame } from "../data/workbenchReplay";
import {
  COMFORT_MARGIN_M,
  RECOVERY_TARGET_M,
  RISK_CLEAR_HOLD_FRAMES,
  nearestFrameIndexByTime,
} from "./reviewAnalysis";
import type { OnlineMinGap, ResolutionAnalysis, ResolutionVerdict } from "./reviewAnalysis";
import { usePlotWidth } from "./usePlotWidth";
import { useTimelineInteraction, type TimelineInteraction } from "./useTimelineInteraction";

type VerdictDisplay = ResolutionVerdict | "unknown";

const VERDICT_META: Record<VerdictDisplay, { glyph: string; headline: string }> = {
  resolved: { glyph: "✓", headline: "威胁已解除" },
  marginal: { glyph: "!", headline: "无碰撞 · 余量偏小" },
  collision: { glyph: "✕", headline: "发生碰撞 / 威胁未解除" },
  unknown: { glyph: "?", headline: "闭环化解未复核" },
};

function verdictStory(analysis: ResolutionAnalysis): string {
  if (analysis.verdict === "unknown") return "本轮未评成；净距仅供诊断，不能用于判断是否避免碰撞。";
  const timeToMin = analysis.timeToMinSec != null ? `${analysis.timeToMinSec.toFixed(2)} s` : "—";
  const dMin = `${analysis.minSample.d.toFixed(2)} m`;
  const target = analysis.minSample.id != null ? `（目标 ${analysis.minSample.id}）` : "";
  const riskClear = analysis.riskClearFrameIndex != null
    ? `风险于 #${analysis.riskClearFrameIndex} 回落 NONE`
    : "风险未稳定回落 NONE";
  if (analysis.verdict === "collision") {
    const head = analysis.minSample.d <= 0
      ? `接管后 ${timeToMin} 达最小净距 ${dMin}${target}，几何 OBB 穿透 ${(-analysis.minSample.d).toFixed(2)} m`
      : `接管后 ${timeToMin} 达最近 ${dMin}${target}，评测结论 FAIL`;
    return `${head}；${riskClear}。`;
  }
  const recovery = analysis.recoverSample != null && analysis.recoveryDeltaSec != null
    ? `${analysis.recoveryDeltaSec.toFixed(1)} s 内回升至 ${analysis.recoverSample.d.toFixed(1)} m`
    : `回升至峰值 ${analysis.recoveryPeak?.toFixed(1) ?? "—"} m，未达 ${RECOVERY_TARGET_M} m 回升目标`;
  return `接管后 ${timeToMin} 达最近 ${dMin}${target}，${recovery}，${riskClear}。`;
}

interface BannerProps {
  analysis: ResolutionAnalysis | null;
  status?: string;
  summary?: string;
}

export function ResolutionVerdictBanner({ analysis, status, summary }: BannerProps) {
  if (analysis == null && status == null && summary == null) return null;
  const verdict: VerdictDisplay = analysis != null
    ? analysis.verdict
    : status === "FAIL" ? "collision" : "unknown";
  const meta = VERDICT_META[verdict];
  const story = analysis != null
    ? verdictStory(analysis)
    : verdict === "collision"
      ? `历史评测 FAIL${summary ? `：${summary}` : ""}；无净距序列，无法几何复核。`
      : "此导出不包含接管后几何净距序列（distanceFrames），无法几何复核闭环化解效果；可参考上方历史评测结论。";
  const showComfort = analysis != null && analysis.comfortNote && analysis.verdict !== "collision";
  return (
    <div className={`resolution-verdict ${verdict}`}>
      <span className="resolution-verdict-badge" aria-hidden="true">{meta.glyph}</span>
      <div className="resolution-verdict-body">
        <div className="resolution-verdict-headline">{meta.headline}</div>
        <div className="resolution-verdict-story">{story}</div>
        {showComfort && (
          <div className="resolution-verdict-note">
            最近净距 {analysis.minSample.d.toFixed(2)} m &lt; {COMFORT_MARGIN_M} m 舒适余量，乘员主观可能仍觉紧张。
          </div>
        )}
      </div>
    </div>
  );
}

const VIEW_H = 210;
const PLOT_TOP = 30;
const PLOT_BOTTOM = 176;
const LABEL_Y = 196;

function niceStep(raw: number): number {
  const safe = Math.max(raw, 1e-6);
  const pow = Math.pow(10, Math.floor(Math.log10(safe)));
  for (const mult of [1, 2, 5, 10]) {
    if (mult * pow >= safe) return mult * pow;
  }
  return 10 * pow;
}

interface CurvePoint extends DistanceFrame {
  fi: number | null;
}

interface CurveProps extends TimelineInteraction {
  frames: SafetyGuardianDebugFrame[];
  analysis: ResolutionAnalysis;
  distanceFrames: DistanceFrame[];
  currentIndex: number;
  range: { min: number; max: number } | null;
  bounds: { left: number; right: number };
  onSelect: (index: number) => void;
}

export function ResolutionDistanceCurve({
  frames, analysis, distanceFrames, currentIndex, range, bounds, ...interaction
}: CurveProps) {
  const plot = usePlotWidth();
  const left = plot.width * bounds.left / 1000, right = plot.width * (1 - bounds.right / 1000);
  const width = Math.max(1, right - left);
  const min = range?.min ?? frames[0]?.frame_index ?? 0;
  const max = range?.max ?? frames[frames.length - 1]?.frame_index ?? 1;
  useTimelineInteraction(plot.ref, { ...interaction, frames, range: { min, max }, bounds });
  const span = Math.max(1, max - min);
  const xOfFrame = (frameIndex: number) => left + (frameIndex - min) / span * width;

  const points: CurvePoint[] = useMemo(() => distanceFrames.map(sample => ({
    d: sample.d, id: sample.id, t: sample.t,
    fi: nearestFrameIndexByTime(frames, sample.t),
  })), [distanceFrames, frames]);

  let dataMax = -Infinity;
  let minPositive = Infinity;
  for (const point of points) {
    if (point.d > dataMax) dataMax = point.d;
    if (point.d > 0 && point.d < minPositive) minPositive = point.d;
  }
  if (!Number.isFinite(dataMax)) { dataMax = RECOVERY_TARGET_M; minPositive = COMFORT_MARGIN_M; }
  // Log axis so the sub-metre dip and the tens-of-metres peaks both keep
  // resolution; a linear axis must trade one for the other.
  const dLo = Math.min(0.5, Number.isFinite(minPositive) ? minPositive * 0.6 : 0.5);
  const dHi = Math.max(dataMax * 1.05, RECOVERY_TARGET_M);
  const logLo = Math.log10(dLo);
  const logHi = Math.log10(dHi);
  const logSpan = Math.max(1e-9, logHi - logLo);
  const yOf = (value: number) =>
    value <= 0 ? PLOT_BOTTOM
      : PLOT_BOTTOM - (Math.log10(value) - logLo) / logSpan * (PLOT_BOTTOM - PLOT_TOP);
  const hasPenetration = points.some(point => point.d <= 0);
  const decadeCount = Math.floor(logHi) - Math.floor(logLo) + 1;
  const mantissas = decadeCount > 4 ? [1] : [1, 2, 5];
  const ticks: number[] = [];
  for (let decade = Math.floor(logLo); decade <= Math.floor(logHi); decade++) {
    for (const mantissa of mantissas) {
      const value = mantissa * Math.pow(10, decade);
      if (value >= dLo * (1 - 1e-9) && value <= dHi * (1 + 1e-9)) ticks.push(value);
    }
  }

  const inRange = (point: CurvePoint): point is CurvePoint & { fi: number } =>
    point.fi != null && point.fi >= min && point.fi <= max;
  const visible = points.filter(inRange);

  let linePath = "", areaPath = "";
  const segments: Array<Array<CurvePoint & { fi: number }>> = [];
  let run: Array<CurvePoint & { fi: number }> = [];
  for (const point of visible) {
    const previous = run[run.length - 1];
    if (previous == null || point.t - previous.t <= 0.5) run.push(point);
    else { segments.push(run); run = [point]; }
  }
  if (run.length) segments.push(run);
  for (const segment of segments) {
    const xs = segment.map(point => xOfFrame(point.fi));
    const coords = segment.map((point, i) => `${xs[i].toFixed(2)},${yOf(point.d).toFixed(2)}`);
    linePath += `M${coords.join("L")} `;
    areaPath += `M${xs[0].toFixed(2)},${PLOT_BOTTOM}L${coords.join("L")}L${xs[xs.length - 1].toFixed(2)},${PLOT_BOTTOM}Z `;
  }

  const minPoint = visible.find(point => point.t === analysis.minSample.t) ?? null;
  const recoverFi = analysis.recoverSample != null
    ? nearestFrameIndexByTime(frames, analysis.recoverSample.t) : null;
  const activationFi = analysis.activationFrameIndex;
  const activationVisible = activationFi != null && activationFi >= min && activationFi <= max;
  const activationX = activationVisible ? xOfFrame(activationFi) : -1;

  let recoveryStartX = -1, recoveryEndX = -1;
  if (minPoint != null) {
    recoveryStartX = xOfFrame(minPoint.fi);
    if (recoverFi != null && recoverFi >= min && recoverFi <= max) recoveryEndX = xOfFrame(recoverFi);
    else if (analysis.recoverSample != null) recoveryEndX = right;
    else if (visible.length) recoveryEndX = xOfFrame(visible[visible.length - 1].fi);
  }
  const recoveryStart = Math.max(left, recoveryStartX);
  const recoveryEnd = Math.min(right, recoveryEndX);
  const recoveryWidth = recoveryEnd - recoveryStart;
  const recoveryComplete = analysis.recoverSample != null;

  const currentFrame = frames[currentIndex];
  const currentX = currentFrame != null ? xOfFrame(currentFrame.frame_index) : -1;
  const currentSample = currentFrame != null
    ? visible.find(point => point.fi === currentFrame.frame_index) ?? null
    : null;

  const xStep = niceStep(span / 4);
  const xTicks: number[] = [];
  for (let v = Math.ceil(min / xStep) * xStep; v <= max + 1e-9; v += xStep) xTicks.push(Math.round(v));

  const comfortY = yOf(COMFORT_MARGIN_M);

  return (
    <svg ref={plot.ref} className="distance-trend" viewBox={`0 0 ${plot.width} ${VIEW_H}`} preserveAspectRatio="xMinYMin meet"
      data-range-min={min} data-range-max={max}
      role="img" aria-label="接管后几何净距趋势：悬停预览、点击固定帧、滚轮缩放">
      <defs>
        <clipPath id="sg-distance-clip">
          <rect x={left} y={PLOT_TOP - 2} width={width} height={PLOT_BOTTOM - PLOT_TOP + 4} />
        </clipPath>
        <linearGradient id="sg-distance-area" x1="0" y1="0" x2="0" y2="1">
          <stop offset="0%" stopColor="#2563eb" stopOpacity="0.26" />
          <stop offset="100%" stopColor="#2563eb" stopOpacity="0.02" />
        </linearGradient>
      </defs>
      {ticks.map(tick => (
        <g key={tick}>
          <line x1={left} x2={right} y1={yOf(tick)} y2={yOf(tick)} stroke="#e2e8f0" />
          <text x={left - 8} y={yOf(tick) + 4} textAnchor="end">{tick} m</text>
        </g>
      ))}
      <text x={left - 8} y={PLOT_TOP - 10} textAnchor="end" fill="#667085" fontSize="12">对数刻度</text>
      {xTicks.map(tick => (
        <text key={tick} x={xOfFrame(tick)} y={LABEL_Y} textAnchor="middle">{tick}</text>
      ))}
      <g clipPath="url(#sg-distance-clip)">
        {recoveryWidth > 2 && (
          <rect x={recoveryStart} y={PLOT_TOP} width={recoveryWidth} height={PLOT_BOTTOM - PLOT_TOP}
            fill={recoveryComplete ? "#dcfce7" : "#fef3c7"} opacity={recoveryComplete ? 0.75 : 0.6} />
        )}
        <line x1={left} x2={right} y1={comfortY} y2={comfortY}
          stroke="#d99a00" strokeWidth="1.5" strokeDasharray="6 4" opacity={0.9} />
        {areaPath && <path d={areaPath} fill="url(#sg-distance-area)" stroke="none" />}
        {linePath && <path d={linePath} fill="none" stroke="#2563eb" strokeWidth="2"
          strokeLinejoin="round" strokeLinecap="round" vectorEffect="non-scaling-stroke" />}
        {hasPenetration && <line x1={left} x2={right} y1={PLOT_BOTTOM} y2={PLOT_BOTTOM} stroke="#94a3b8" />}
        {activationVisible && (
          <line x1={activationX} x2={activationX} y1={PLOT_TOP - 4} y2={PLOT_BOTTOM}
            stroke="#2563eb" strokeWidth="1.5" />
        )}
        {currentX >= 0 && (
          <line x1={currentX} x2={currentX} y1={PLOT_TOP - 2} y2={PLOT_BOTTOM}
            stroke="#174ea6" strokeDasharray="3 3" />
        )}
        {minPoint != null && minPoint.fi != null && (
          <g>
            <line x1={xOfFrame(minPoint.fi)} x2={xOfFrame(minPoint.fi)}
              y1={yOf(minPoint.d) + 7} y2={PLOT_BOTTOM} stroke="#2563eb"
              strokeWidth="1" strokeDasharray="2 3" opacity={0.45} />
            <circle cx={xOfFrame(minPoint.fi)} cy={yOf(minPoint.d)} r="9" fill="#2563eb" opacity="0.16" />
            <circle cx={xOfFrame(minPoint.fi)} cy={yOf(minPoint.d)} r="4" fill="#2563eb"
              stroke="#fff" strokeWidth="1.5" vectorEffect="non-scaling-stroke" />
            <text x={Math.min(Math.max(xOfFrame(minPoint.fi) + 12, left + 4), right - 165)}
              y={Math.min(yOf(minPoint.d) + 4, PLOT_BOTTOM - 2)}
              fill="#174ea6" fontWeight="700">
              最近 {minPoint.d.toFixed(2)} m{analysis.minFrameIndex != null ? ` · #${analysis.minFrameIndex}` : ""}
            </text>
          </g>
        )}
      </g>
      {activationVisible && (
        <text x={Math.min(activationX + 6, right - 90)} y={14} fill="#174ea6" fontWeight="700">
          接管 {activationFi != null ? `#${activationFi}` : ""}
        </text>
      )}
      {recoveryWidth > 70 && (
        <text x={recoveryStart + recoveryWidth / 2} y={PLOT_TOP + 11} textAnchor="middle"
          fill={recoveryComplete ? "#15803d" : "#b45309"} fontSize="10" opacity="0.85">
          {recoveryComplete ? "回升段" : `回升段 · 未达 ${RECOVERY_TARGET_M} m`}
        </text>
      )}
      <text x={right - 8} y={comfortY - 5} textAnchor="end" fill="#765500">
        舒适余量 {COMFORT_MARGIN_M} m
      </text>
      {hasPenetration && (
        <text x={right - 8} y={PLOT_BOTTOM - 6} textAnchor="end" fill="#667085" fontSize="10">
          穿透 ≤0 m（贴底显示）
        </text>
      )}
      {currentSample != null && currentX >= 0 && (
        <text x={right - 8} y={14} textAnchor="end" fill="#174ea6" fontWeight="700">
          当前 {currentSample.d.toFixed(2)} m
        </text>
      )}
    </svg>
  );
}

interface StatsProps {
  analysis: ResolutionAnalysis;
  globalOnlineMinGap: OnlineMinGap | null;
}

export function ResolutionStats({ analysis, globalOnlineMinGap }: StatsProps) {
  const min = analysis.minSample;
  return (
    <div className="resolution-stats">
      <div className="resolution-stat">
        <div className="resolution-stat-label">接管后最近净距</div>
        <div className="resolution-stat-value geometry">{min.d.toFixed(2)} m</div>
        <div className="resolution-stat-sub">
          <span className="resolution-stat-chip geometry">几何真值</span>
          {min.id != null ? `目标 ${min.id}` : "目标未标注"}
          {analysis.minFrameIndex != null ? ` · #${analysis.minFrameIndex}` : ""}
        </div>
      </div>
      <div className="resolution-stat">
        <div className="resolution-stat-label">回升至</div>
        <div className="resolution-stat-value">{analysis.endDistance.toFixed(1)} m</div>
        <div className="resolution-stat-sub">
          <span className="resolution-stat-chip geometry">几何真值</span>
          {analysis.recoverSample != null && analysis.recoveryDeltaSec != null
            ? `${analysis.recoveryDeltaSec.toFixed(1)} s 内越过 ${RECOVERY_TARGET_M} m 恢复阈值`
            : `未越过 ${RECOVERY_TARGET_M} m 恢复阈值 · 峰值 ${analysis.recoveryPeak?.toFixed(1) ?? "—"} m`}
        </div>
      </div>
      <div className="resolution-stat">
        <div className="resolution-stat-label">风险回落 NONE</div>
        <div className={`resolution-stat-value ${analysis.riskClearFrameIndex != null ? "ok" : "pending"}`}>
          {analysis.riskClearFrameIndex != null ? `@ #${analysis.riskClearFrameIndex}` : "未回落"}
        </div>
        <div className="resolution-stat-sub">
          连续 {RISK_CLEAR_HOLD_FRAMES} 帧 NONE 起点 · SG 帧序列
        </div>
      </div>
      <div className="resolution-stat online">
        <div className="resolution-stat-label">全程在线估计最近</div>
        <div className="resolution-stat-value">
          {globalOnlineMinGap != null ? `${globalOnlineMinGap.value.toFixed(2)} m` : "—"}
        </div>
        <div className="resolution-stat-sub">
          <span className="resolution-stat-chip online">SG在线估计·全程</span>
          {globalOnlineMinGap != null
            ? `目标 ${globalOnlineMinGap.targetId ?? "—"} @ #${globalOnlineMinGap.frameIndex} · 非几何真值`
            : "全程未输出 gap_m 证据"}
        </div>
      </div>
    </div>
  );
}
