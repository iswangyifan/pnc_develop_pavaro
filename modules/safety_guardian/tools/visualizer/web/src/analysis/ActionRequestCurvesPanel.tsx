import { useEffect, useMemo, useState } from "react";
import { ChevronDown, ChevronRight } from "lucide-react";

import { SafetyGuardianDebugFrame } from "../data/debugFrame";

interface ActionRequestCurvesPanelProps {
  frames: SafetyGuardianDebugFrame[];
  currentIndex: number;
  onSelectFrame?: (index: number) => void;
}

interface CurveSample {
  frameIndex: number;
  timeSec: number;
  value: number | null;
}

const PANEL_COLLAPSED_KEY = "sg-visualizer.action-request-curves-collapsed";
const WINDOW_HALF_SEC = 5;
const WINDOW_SPAN_SEC = WINDOW_HALF_SEC * 2;
const TIME_TICKS = [-5, -2.5, 0, 2.5, 5];

function readStoredBool(key: string, fallback: boolean): boolean {
  try {
    const raw = window.localStorage.getItem(key);
    if (raw === "1" || raw === "true") return true;
    if (raw === "0" || raw === "false") return false;
  } catch {
    // ignore storage failures
  }
  return fallback;
}

function writeStoredBool(key: string, value: boolean): void {
  try {
    window.localStorage.setItem(key, value ? "1" : "0");
  } catch {
    // ignore storage failures
  }
}

function formatValue(value: number | null | undefined, digits = 2): string {
  if (value == null || !Number.isFinite(value)) return "—";
  return value.toFixed(digits);
}

function formatOffset(offsetSec: number): string {
  if (Math.abs(offsetSec) < 0.05) return "0s";
  const sign = offsetSec > 0 ? "+" : "";
  const text = Number.isInteger(offsetSec)
    ? String(offsetSec)
    : offsetSec.toFixed(1);
  return `${sign}${text}s`;
}

function extractBrakeRequest(frame: SafetyGuardianDebugFrame): number | null {
  const act = frame.action;
  if (!act?.decelerate_isvalid) return null;
  return act.decelerate != null && Number.isFinite(act.decelerate)
    ? act.decelerate
    : null;
}

function extractSteeringRequest(frame: SafetyGuardianDebugFrame): number | null {
  const act = frame.action;
  if (!act?.steering_isvalid) return null;
  return act.steering != null && Number.isFinite(act.steering)
    ? act.steering
    : null;
}

interface MiniCurveProps {
  title: string;
  unit: string;
  samples: CurveSample[];
  currentTime: number;
  currentValue: number | null;
  floor: number;
  ceil: number;
  minPadding: number;
  color: string;
  digits?: number;
  onSelectFrame?: (index: number) => void;
}

function MiniCurve({
  title,
  unit,
  samples,
  currentTime,
  currentValue,
  floor,
  ceil,
  minPadding,
  color,
  digits = 2,
  onSelectFrame,
}: MiniCurveProps): JSX.Element {
  const [hover, setHover] = useState<CurveSample | null>(null);

  const width = 344;
  const height = 84;
  const plotLeft = 36;
  const plotRight = 336;
  const plotTop = 8;
  const plotBottom = 66;
  const plotWidth = plotRight - plotLeft;
  const plotHeight = plotBottom - plotTop;

  const minTime = currentTime - WINDOW_HALF_SEC;
  const maxTime = currentTime + WINDOW_HALF_SEC;

  const { yLow, yHigh, pathD, isolatedDots } = useMemo(() => {
    const validVals: number[] = [];
    for (const s of samples) {
      if (s.value != null) validVals.push(s.value);
    }
    const low = validVals.length > 0 ? Math.min(floor, ...validVals) : floor;
    const high = validVals.length > 0 ? Math.max(ceil, ...validVals) : ceil;
    const pad = Math.max(minPadding, (high - low) * 0.08);
    const computedLow = low - pad;
    const computedHigh = high + pad;
    const denom = Math.max(1e-6, computedHigh - computedLow);

    const xOf = (t: number) => plotLeft + ((t - minTime) / WINDOW_SPAN_SEC) * plotWidth;
    const yOf = (v: number) => plotTop + ((computedHigh - v) / denom) * plotHeight;

    const parts: string[] = [];
    const dots: Array<{ cx: number; cy: number; key: number }> = [];
    let connected = false;
    for (let i = 0; i < samples.length; i += 1) {
      const s = samples[i];
      if (s.value == null) {
        connected = false;
        continue;
      }
      const px = xOf(s.timeSec);
      const py = yOf(s.value);
      const nextValid = i + 1 < samples.length && samples[i + 1].value != null;
      if (!connected && !nextValid) {
        dots.push({ cx: px, cy: py, key: s.frameIndex });
      }
      parts.push(`${connected ? "L" : "M"}${px.toFixed(2)},${py.toFixed(2)}`);
      connected = true;
    }

    return {
      yLow: computedLow,
      yHigh: computedHigh,
      pathD: parts.join(" "),
      isolatedDots: dots,
    };
  }, [samples, floor, ceil, minPadding, minTime, plotWidth, plotHeight]);

  const xOf = (t: number) => plotLeft + ((t - minTime) / WINDOW_SPAN_SEC) * plotWidth;
  const yOf = (v: number) =>
    plotTop + ((yHigh - v) / Math.max(1e-6, yHigh - yLow)) * plotHeight;

  const pickNearest = (event: { clientX: number; currentTarget: SVGSVGElement }) => {
    if (samples.length === 0) return null;
    const bounds = event.currentTarget.getBoundingClientRect();
    if (bounds.width <= 0) return null;
    const svgX = ((event.clientX - bounds.left) / bounds.width) * width;
    const targetTime = minTime + ((svgX - plotLeft) / plotWidth) * WINDOW_SPAN_SEC;
    if (targetTime < minTime || targetTime > maxTime) return null;
    let best = samples[0];
    let bestDist = Math.abs(best.timeSec - targetTime);
    for (let i = 1; i < samples.length; i += 1) {
      const d = Math.abs(samples[i].timeSec - targetTime);
      if (d < bestDist) {
        best = samples[i];
        bestDist = d;
      }
    }
    return best;
  };

  const zeroY = yOf(0);
  const showZeroLine = zeroY >= plotTop - 1 && zeroY <= plotBottom + 1;
  const nowX = xOf(currentTime);
  const displayValue = hover ? hover.value : currentValue;
  const displayTimeHint = hover ? formatOffset(hover.timeSec - currentTime) : "0s";

  return (
    <div className="action-request-curve-block">
      <div className="action-request-curve-header">
        <span className="action-request-curve-title">
          <span
            className="action-request-curve-swatch"
            style={{ backgroundColor: color }}
          />
          {title}
        </span>
        <span className="action-request-curve-readout">
          <small>{displayTimeHint}</small>
          <strong>
            {formatValue(displayValue, digits)} {unit}
          </strong>
        </span>
      </div>
      <svg
        aria-label={title}
        className="action-request-curve-svg"
        role="img"
        viewBox={`0 0 ${width} ${height}`}
        onClick={(event) => {
          const sample = pickNearest(event);
          if (sample && onSelectFrame) {
            onSelectFrame(sample.frameIndex);
          }
        }}
        onPointerLeave={() => setHover(null)}
        onPointerMove={(event) => setHover(pickNearest(event))}
      >
        <rect
          fill="#f8fafc"
          height={plotHeight}
          rx={3}
          stroke="#e2e8f0"
          strokeWidth={0.8}
          width={plotWidth}
          x={plotLeft}
          y={plotTop}
        />
        {showZeroLine ? (
          <line
            stroke="#94a3b8"
            strokeDasharray="3 3"
            strokeWidth={0.9}
            x1={plotLeft}
            x2={plotRight}
            y1={zeroY}
            y2={zeroY}
          />
        ) : null}
        <line
          stroke="#334155"
          strokeDasharray="3 2"
          strokeWidth={1}
          x1={nowX}
          x2={nowX}
          y1={plotTop}
          y2={plotBottom}
        />
        {pathD ? (
          <path
            d={pathD}
            fill="none"
            stroke={color}
            strokeLinejoin="round"
            strokeWidth={1.8}
          />
        ) : null}
        {isolatedDots.map((dot) => (
          <circle
            cx={dot.cx}
            cy={dot.cy}
            fill={color}
            key={dot.key}
            r={2}
          />
        ))}
        {currentValue != null ? (
          <circle
            cx={nowX}
            cy={yOf(currentValue)}
            fill={color}
            r={2.8}
            stroke="#ffffff"
            strokeWidth={1}
          />
        ) : null}
        {hover ? (
          <>
            <line
              stroke="#64748b"
              strokeWidth={0.8}
              x1={xOf(hover.timeSec)}
              x2={xOf(hover.timeSec)}
              y1={plotTop}
              y2={plotBottom}
            />
            {hover.value != null ? (
              <circle
                cx={xOf(hover.timeSec)}
                cy={yOf(hover.value)}
                fill={color}
                r={3}
                stroke="#ffffff"
                strokeWidth={1}
              />
            ) : null}
          </>
        ) : null}
        <text
          fill="#64748b"
          fontSize={9}
          textAnchor="end"
          x={plotLeft - 4}
          y={plotTop + 7}
        >
          {yHigh.toFixed(1)}
        </text>
        <text
          fill="#64748b"
          fontSize={9}
          textAnchor="end"
          x={plotLeft - 4}
          y={plotBottom}
        >
          {yLow.toFixed(1)}
        </text>
        {TIME_TICKS.map((offset) => (
          <text
            fill="#64748b"
            fontSize={9}
            key={offset}
            textAnchor="middle"
            x={xOf(currentTime + offset)}
            y={height - 4}
          >
            {formatOffset(offset)}
          </text>
        ))}
      </svg>
    </div>
  );
}

export function ActionRequestCurvesPanel({
  frames,
  currentIndex,
  onSelectFrame,
}: ActionRequestCurvesPanelProps): JSX.Element | null {
  const [collapsed, setCollapsed] = useState(() =>
    readStoredBool(PANEL_COLLAPSED_KEY, false),
  );

  useEffect(() => {
    writeStoredBool(PANEL_COLLAPSED_KEY, collapsed);
  }, [collapsed]);

  const currentFrame = frames[currentIndex] ?? null;
  const currentTime = currentFrame?.timestamp_sec ?? null;
  const hasValidTime = currentTime != null && Number.isFinite(currentTime);

  const { brakeSamples, steeringSamples } = useMemo(() => {
    if (!hasValidTime || frames.length === 0) {
      return { brakeSamples: [] as CurveSample[], steeringSamples: [] as CurveSample[] };
    }
    const t0 = currentTime as number;
    const minTime = t0 - WINDOW_HALF_SEC;
    const maxTime = t0 + WINDOW_HALF_SEC;

    let start = currentIndex;
    while (start > 0) {
      const t = frames[start - 1]?.timestamp_sec;
      if (t != null && Number.isFinite(t) && t < minTime) break;
      start -= 1;
    }
    let end = currentIndex;
    while (end + 1 < frames.length) {
      const t = frames[end + 1]?.timestamp_sec;
      if (t != null && Number.isFinite(t) && t > maxTime) break;
      end += 1;
    }

    const brake: CurveSample[] = [];
    const steer: CurveSample[] = [];
    for (let i = start; i <= end; i += 1) {
      const f = frames[i];
      const t = f?.timestamp_sec;
      if (t == null || !Number.isFinite(t) || t < minTime || t > maxTime) {
        continue;
      }
      brake.push({
        frameIndex: i,
        timeSec: t,
        value: extractBrakeRequest(f),
      });
      steer.push({
        frameIndex: i,
        timeSec: t,
        value: extractSteeringRequest(f),
      });
    }
    return { brakeSamples: brake, steeringSamples: steer };
  }, [frames, currentIndex, currentTime, hasValidTime]);

  if (!currentFrame || !hasValidTime) {
    return null;
  }

  const currentBrake = extractBrakeRequest(currentFrame);
  const currentSteering = extractSteeringRequest(currentFrame);
  const summary = `制动 ${formatValue(currentBrake, 2)} · 转角 ${formatValue(currentSteering, 1)}°`;

  return (
    <div
      aria-label="action request curves"
      className={`action-request-curves-panel${collapsed ? " is-collapsed" : ""}`}
      onPointerDown={(event) => event.stopPropagation()}
      onWheel={(event) => event.stopPropagation()}
    >
      <button
        className="action-request-curves-toggle"
        onClick={() => setCollapsed((value) => !value)}
        title={collapsed ? "展开请求曲线" : "折叠请求曲线"}
        type="button"
      >
        <span className="action-request-curves-toggle-label">
          控制请求 (-5s ~ +5s)
        </span>
        {collapsed ? (
          <span className="action-request-curves-summary">{summary}</span>
        ) : null}
        {collapsed ? <ChevronRight size={12} /> : <ChevronDown size={12} />}
      </button>
      {collapsed ? null : (
        <div className="action-request-curves-body">
          <MiniCurve
            ceil={0.5}
            color="#dc2626"
            currentTime={currentTime as number}
            currentValue={currentBrake}
            digits={2}
            floor={-6}
            minPadding={0.3}
            onSelectFrame={onSelectFrame}
            samples={brakeSamples}
            title="制动请求"
            unit="m/s²"
          />
          <MiniCurve
            ceil={30}
            color="#2563eb"
            currentTime={currentTime as number}
            currentValue={currentSteering}
            digits={1}
            floor={-30}
            minPadding={3}
            onSelectFrame={onSelectFrame}
            samples={steeringSamples}
            title="转角请求"
            unit="deg"
          />
        </div>
      )}
    </div>
  );
}
