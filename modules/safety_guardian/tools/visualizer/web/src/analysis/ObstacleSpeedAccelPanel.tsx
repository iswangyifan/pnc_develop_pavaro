import { useLayoutEffect, useMemo, useState } from "react";
import { SafetyGuardianDebugFrame } from "../data/debugFrame";
import {
  buildObstacleAccelerationSeries, buildObstacleYawRateSeries,
  obstacleAccelerationCandidateIds, resolveObstacleAccelerationTarget,
} from "./obstacleSpeedAccelAnalysis";

interface Props {
  frames: SafetyGuardianDebugFrame[];
  currentIndex: number;
  onSelectFrame: (index: number) => void;
  selectedId: number | null;
  onSelectObstacle: (id: number) => void;
}

interface TracePoint {
  frameIndex: number;
  time: number;
  value: number | null;
}

// Shared -4 s .. +1 s trace. The y-range always includes [floor, ceil] so a
// flat signal does not fill the plot; null values break the line.
function ObstacleTrace({ points, currentTime, onSelectFrame, label, unit, floor, ceil,
  minPadding, color }: {
  points: TracePoint[];
  currentTime: number;
  onSelectFrame: (index: number) => void;
  label: string;
  unit: string;
  floor: number;
  ceil: number;
  minPadding: number;
  color: string;
}): JSX.Element {
  const [hover, setHover] = useState<TracePoint | null>(null);
  const minTime = currentTime - 4, maxTime = currentTime + 1;
  const visible = points.filter((p) => p.time >= minTime && p.time <= maxTime);
  const values = visible.flatMap((p) => p.value == null ? [] : [p.value]);
  const low = Math.min(floor, ...values), high = Math.max(ceil, ...values);
  const padding = Math.max(minPadding, (high - low) * 0.1);
  const yLow = low - padding, yHigh = high + padding;
  const x = (time: number) => 42 + (time - minTime) / 5 * 338;
  const y = (value: number) => 16 + (yHigh - value) / (yHigh - yLow) * 92;
  let connected = false;
  const path = visible.map((p) => {
    if (p.value == null) { connected = false; return ""; }
    const command = connected ? "L" : "M"; connected = true;
    return `${command}${x(p.time).toFixed(2)},${y(p.value).toFixed(2)}`;
  }).join(" ");
  const pick = (event: { clientX: number; currentTarget: SVGSVGElement }) => {
    if (!visible.length) return null;
    const bounds = event.currentTarget.getBoundingClientRect();
    const time = minTime + ((event.clientX - bounds.left) / bounds.width * 400 - 42) / 338 * 5;
    return visible.reduce((a, b) => Math.abs(a.time - time) < Math.abs(b.time - time) ? a : b);
  };
  return <div className="speed-accel-trace">
    <svg viewBox="0 0 400 130" role="img" aria-label={label}
      onPointerMove={(event) => setHover(pick(event))} onPointerLeave={() => setHover(null)}
      onClick={(event) => { const sample = pick(event); if (sample) onSelectFrame(sample.frameIndex); }}>
      <line x1={42} x2={380} y1={y(0)} y2={y(0)} stroke="#64748b" strokeDasharray="3 3" />
      <line x1={x(currentTime)} x2={x(currentTime)} y1={16} y2={108} stroke="#334155" strokeDasharray="3 3" />
      <path d={path} fill="none" stroke={color} strokeWidth={1.8} />
      <text x={2} y={20} fill="#64748b" fontSize={10}>{yHigh.toFixed(1)}</text>
      <text x={2} y={108} fill="#64748b" fontSize={10}>{yLow.toFixed(1)}</text>
      {[-4, -3, -2, -1, 0, 1].map((offset) => <text key={offset}
        x={x(currentTime + offset)} y={126} fill="#64748b" textAnchor="middle" fontSize={10}>{offset}s</text>)}
    </svg>
    {hover && <div className="speed-accel-hover">{hover.value?.toFixed(3) ?? "—"} {unit}</div>}
  </div>;
}

export function ObstacleSpeedAccelPanel({
  frames, currentIndex, onSelectFrame, selectedId, onSelectObstacle,
}: Props): JSX.Element {
  const current = frames[currentIndex];
  const currentTime = current?.timestamp_sec;
  const candidateIds = obstacleAccelerationCandidateIds(current);
  const id = resolveObstacleAccelerationTarget(current, selectedId);
  useLayoutEffect(() => {
    // Pin the first automatic selection once, before playback can reorder it.
    if (selectedId == null && id != null) onSelectObstacle(id);
  }, [selectedId, id, onSelectObstacle]);
  const accelPoints = useMemo<TracePoint[]>(() => id == null ? [] :
    buildObstacleAccelerationSeries(frames, id).map((p) => ({
      frameIndex: p.frameIndex, time: p.time, value: p.acceleration })), [frames, id]);
  const yawPoints = useMemo<TracePoint[]>(() => id == null ? [] :
    buildObstacleYawRateSeries(frames, id).map((p) => ({
      frameIndex: p.frameIndex, time: p.time, value: p.yawRateDegps })), [frames, id]);
  const target = current?.prediction_obstacles?.find((o) => o.id === id);
  const acceleration = target?.tangential_accel_mps2;
  const yawRate = target?.history_yaw_rate_radps;
  const hasTime = currentTime != null && Number.isFinite(currentTime);
  return <div className="panel-block speed-accel-panel">
    <div className="panel-title">障碍物切向加速度</div>
    <label>目标 <select value={id ?? ""} onChange={(event) => onSelectObstacle(Number(event.target.value))}>
      {id != null && !candidateIds.includes(id) && <option value={id}>{id}</option>}
      {candidateIds.map((candidate) => <option key={candidate} value={candidate}>{candidate}</option>)}
    </select></label>
    <div className="acceleration-value">{acceleration?.toFixed(3) ?? "—"} m/s²</div>
    {accelPoints.length > 0 && hasTime &&
      <ObstacleTrace key={`accel-${id}`} points={accelPoints} currentTime={currentTime as number}
        onSelectFrame={onSelectFrame} label="障碍物切向加速度曲线" unit="m/s²"
        floor={0} ceil={1} minPadding={0.2} color="#7c3aed" />}
    <div className="panel-title">障碍物横摆角速度 {id != null ? `· ${id}` : ""}</div>
    <div className="acceleration-value">{yawRate != null && Number.isFinite(yawRate)
      ? (yawRate * 180 / Math.PI).toFixed(2) : "—"} deg/s</div>
    {yawPoints.length > 0 && hasTime &&
      <ObstacleTrace key={`yaw-${id}`} points={yawPoints} currentTime={currentTime as number}
        onSelectFrame={onSelectFrame} label="障碍物横摆角速度曲线" unit="deg/s"
        floor={-3} ceil={3} minPadding={0.5} color="#0d9488" />}
  </div>;
}
