export interface TimelineRange { min: number; max: number }

export function nearestTimelineIndex(frames: readonly { frame_index: number }[], value: number): number {
  return frames.reduce((best, frame, i) =>
    Math.abs(frame.frame_index - value) < Math.abs(frames[best].frame_index - value) ? i : best, 0);
}

/** Shared zoom rule for the risk, TTC and clearance plots, anchored at the pointer. */
export function zoomTimelineRange(full: TimelineRange, current: TimelineRange, value: number, delta: number): TimelineRange {
  const fullSpan = full.max - full.min;
  if (fullSpan <= 0 || delta === 0) return current;
  const currentSpan = Math.max(.001, current.max - current.min);
  const span = Math.min(fullSpan, Math.max(Math.max(2, fullSpan / 300), currentSpan * (delta < 0 ? .82 : 1.18)));
  const center = Math.min(full.max, Math.max(full.min, value));
  const ratio = Math.min(1, Math.max(0, (center - current.min) / currentSpan));
  let min = center - ratio * span;
  if (min < full.min) min = full.min;
  if (min + span > full.max) min = full.max - span;
  return { min, max: min + span };
}
