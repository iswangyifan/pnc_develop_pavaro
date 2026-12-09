import { SafetyGuardianDebugFrame } from "../data/debugFrame";
import { AttentionWindow, TtcSample } from "./reviewAnalysis";
import { usePlotWidth } from "./usePlotWidth";
import { useTimelineInteraction, type TimelineInteraction } from "./useTimelineInteraction";

interface Props extends TimelineInteraction {
  frames: SafetyGuardianDebugFrame[];
  samples: (TtcSample | null)[];
  windows: AttentionWindow[];
  currentIndex: number;
  selected: number;
  range: { min: number; max: number } | null;
  bounds: { left: number; right: number };
  onFocus: (index: number) => void;
  onSelect: (index: number) => void;
}

export function ReviewTimeline({ frames, samples, windows, currentIndex, selected, range, bounds, onFocus, ...interaction }: Props) {
  const plot = usePlotWidth();
  const sample = samples[currentIndex];
  const min = range?.min ?? frames[0]?.frame_index ?? 0;
  const max = range?.max ?? frames[frames.length - 1]?.frame_index ?? 1;
  useTimelineInteraction(plot.ref, { ...interaction, frames, range: { min, max }, bounds });
  const left = plot.width * bounds.left / 1000, right = plot.width * (1 - bounds.right / 1000), width = right - left;
  const x = (index: number) => left + (frames[index].frame_index - min) / Math.max(1, max - min) * width;
  const priority = { nearest: 0, ttc: 1, activation: 2, risk: 3 };
  const ordered = windows.map((window, i) => ({ window, i })).sort((a, b) => priority[a.window.kind] - priority[b.window.kind]);
  const y = (value: number) => 70 - Math.min(value, 10) / 10 * 54;
  let path = "", connected = false, source = "";
  samples.forEach((value, i) => {
    if (value == null || frames[i].frame_index < min || frames[i].frame_index > max) { connected = false; return; }
    const now = frames[i].timestamp_sec, previous = frames[i - 1]?.timestamp_sec;
    const gap = i > 0 && (now == null || previous == null || now - previous > .5);
    path += `${connected && !gap && source === value.source ? "L" : "M"}${x(i)},${y(value.value)} `;
    connected = true; source = value.source;
  });
  const currentX = frames[currentIndex] ? x(currentIndex) : -1;
  return <div className="review-timeline">
    <div className="review-focus-list" aria-label="建议查看区间">
      <strong>重点查看</strong>
      {windows.length ? ordered.map(({ window, i }) => <button type="button" key={`${window.kind}-${window.anchor}`}
        className={i === selected ? "active" : ""} onClick={() => onFocus(i)}
        title={`帧 ${frames[window.start].frame_index}–${frames[window.end].frame_index}；包含事件前后各 2 秒上下文`}>
        {window.label} <span>#{frames[window.anchor].frame_index}</span>
      </button>) : <span>未检测到风险事件；可直接选择帧查看。</span>}
    </div>
    <div className="review-ttc-value" aria-live="off">
      <strong>当前帧最小 TTC <b>{sample ? `${sample.value.toFixed(2)} s` : "—"}</b></strong>
      <span>{sample ? `目标 ${sample.target} · ${sample.source}` : "当前帧没有有效 TTC，未填 0"}</span>
    </div>
    <svg ref={plot.ref} className="review-ttc-plot" viewBox={`0 0 ${plot.width} 86`} preserveAspectRatio="xMinYMin meet" role="img"
      data-range-min={min} data-range-max={max}
      aria-label="TTC 随帧变化趋势：悬停预览、点击固定帧、滚轮缩放">
      <defs><clipPath id="review-ttc-clip"><rect x={left} y="8" width={width} height="67" /></clipPath></defs>
      {[0, 5, 10].map(t => <g key={t}><line x1={left} x2={right} y1={y(t)} y2={y(t)} stroke="#e2e8f0" />
        <text x={left - 10} y={y(t) + 4} textAnchor="end">{t} s</text></g>)}
      <g clipPath="url(#review-ttc-clip)">
        {windows.map((window, i) => <rect key={i} x={x(window.start)} width={Math.max(2, x(window.end) - x(window.start))}
          y="8" height="67" fill={i === selected ? "#dbeafe" : "#fef3c7"} opacity={i === selected ? .8 : .4} />)}
        <path d={path} fill="none" stroke="#7c3aed" strokeWidth="2" vectorEffect="non-scaling-stroke" />
        <line x1={currentX} x2={currentX} y1="8" y2="75" stroke="#174ea6" strokeDasharray="3 3" />
        {sample && <circle cx={currentX} cy={y(sample.value)} r="3" fill="#7c3aed" />}
      </g>
    </svg>
  </div>;
}
