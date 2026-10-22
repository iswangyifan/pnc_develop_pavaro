import { useLayoutEffect, useMemo, useState } from "react";
import { SafetyGuardianDebugFrame } from "../data/debugFrame";
import {
  buildObstacleAccelerationSeries, ObstacleAccelerationSample,
  resolveObstacleAccelerationTarget,
} from "./obstacleSpeedAccelAnalysis";

interface Props {
  frames: SafetyGuardianDebugFrame[];
  currentIndex: number;
  onSelectFrame: (index: number) => void;
  selectedId: number | null;
  onSelectObstacle: (id: number) => void;
}

function AccelerationTrace({ samples, currentTime, onSelectFrame }: {
  samples: ObstacleAccelerationSample[];
  currentTime: number;
  onSelectFrame: (index: number) => void;
}): JSX.Element {
  const [hover, setHover] = useState<ObstacleAccelerationSample | null>(null);
  const minTime = currentTime - 4, maxTime = currentTime + 1;
  const visible = samples.filter((p) => p.time >= minTime && p.time <= maxTime);
  const values = visible.flatMap((p) => p.acceleration == null ? [] : [p.acceleration]);
  const low = Math.min(0, ...values), high = Math.max(1, ...values);
  const padding = Math.max(0.2, (high - low) * 0.1);
  const yLow = low - padding, yHigh = high + padding;
  const x = (time: number) => 42 + (time - minTime) / 5 * 338;
  const y = (value: number) => 16 + (yHigh - value) / (yHigh - yLow) * 92;
  let connected = false;
  const path = visible.map((p) => {
    if (p.acceleration == null) { connected = false; return ""; }
    const command = connected ? "L" : "M"; connected = true;
    return `${command}${x(p.time).toFixed(2)},${y(p.acceleration).toFixed(2)}`;
  }).join(" ");
  const pick = (event: { clientX: number; currentTarget: SVGSVGElement }) => {
    if (!visible.length) return null;
    const bounds = event.currentTarget.getBoundingClientRect();
    const time = minTime + ((event.clientX - bounds.left) / bounds.width * 400 - 42) / 338 * 5;
    return visible.reduce((a, b) => Math.abs(a.time - time) < Math.abs(b.time - time) ? a : b);
  };
  return <div className="speed-accel-trace">
    <svg viewBox="0 0 400 130" role="img" aria-label="障碍物切向加速度曲线"
      onPointerMove={(event) => setHover(pick(event))} onPointerLeave={() => setHover(null)}
      onClick={(event) => { const sample = pick(event); if (sample) onSelectFrame(sample.frameIndex); }}>
      <line x1={42} x2={380} y1={y(0)} y2={y(0)} stroke="#64748b" strokeDasharray="3 3" />
      <line x1={x(currentTime)} x2={x(currentTime)} y1={16} y2={108} stroke="#334155" strokeDasharray="3 3" />
      <path d={path} fill="none" stroke="#7c3aed" strokeWidth={1.8} />
      <text x={2} y={20} fill="#64748b" fontSize={10}>{yHigh.toFixed(1)}</text>
      <text x={2} y={108} fill="#64748b" fontSize={10}>{yLow.toFixed(1)}</text>
      {[-4, -3, -2, -1, 0, 1].map((offset) => <text key={offset}
        x={x(currentTime + offset)} y={126} fill="#64748b" textAnchor="middle" fontSize={10}>{offset}s</text>)}
    </svg>
    {hover && <div className="speed-accel-hover">{hover.acceleration?.toFixed(3) ?? "—"} m/s²</div>}
  </div>;
}

export function ObstacleSpeedAccelPanel({
  frames, currentIndex, onSelectFrame, selectedId, onSelectObstacle,
}: Props): JSX.Element {
  const current = frames[currentIndex];
  const currentTime = current?.timestamp_sec;
  const obstacles = (current?.prediction_obstacles ?? []).filter((o) =>
    o.tangential_accel_mps2 !== undefined);
  const id = resolveObstacleAccelerationTarget(current, selectedId);
  useLayoutEffect(() => {
    // Pin the first automatic selection once, before playback can reorder it.
    if (selectedId == null && id != null) onSelectObstacle(id);
  }, [selectedId, id, onSelectObstacle]);
  const samples = useMemo(() => id == null ? [] : buildObstacleAccelerationSeries(frames, id), [frames, id]);
  const acceleration = current?.prediction_obstacles?.find((o) => o.id === id)?.tangential_accel_mps2;
  return <div className="panel-block speed-accel-panel">
    <div className="panel-title">障碍物切向加速度</div>
    <label>目标 <select value={id ?? ""} onChange={(event) => onSelectObstacle(Number(event.target.value))}>
      {id != null && !obstacles.some((o) => o.id === id) && <option value={id}>{id}</option>}
      {obstacles.map((o) => <option key={o.id} value={o.id}>{o.id}</option>)}
    </select></label>
    <div className="acceleration-value">{acceleration?.toFixed(3) ?? "—"} m/s²</div>
    {samples.length > 0 && currentTime != null && Number.isFinite(currentTime) &&
      <AccelerationTrace key={id} samples={samples} currentTime={currentTime} onSelectFrame={onSelectFrame} />}
  </div>;
}
