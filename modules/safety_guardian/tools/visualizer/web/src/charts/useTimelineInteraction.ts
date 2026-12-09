import { useEffect, useRef, type RefObject } from "react";
import { nearestTimelineIndex, type TimelineRange } from "./timelineMath";

export interface TimelineInteraction {
  onPreview: (index: number) => void;
  onPreviewStart: () => void;
  onPreviewEnd: () => void;
  onSelect: (index: number) => void;
  onZoom: (frame: number, delta: number) => void;
  previewEnabled: boolean;
}

export function useTimelineInteraction(ref: RefObject<SVGSVGElement>, options: TimelineInteraction & {
  frames: readonly { frame_index: number }[]; range: TimelineRange; bounds: { left: number; right: number };
}) {
  const latest = useRef(options);
  latest.current = options;
  useEffect(() => {
    const node = ref.current;
    if (!node) return;
    let active = false, suppressed = false, pending: number | null = null, last = -1;
    const cancel = () => { if (pending != null) cancelAnimationFrame(pending); pending = null; };
    const finish = () => {
      cancel();
      if (active) latest.current.onPreviewEnd();
      active = false; suppressed = false; last = -1;
    };
    const valueAt = (clientX: number) => {
      const { range, bounds } = latest.current, rect = node.getBoundingClientRect();
      const fraction = (clientX - rect.left) / Math.max(1, rect.width);
      const left = bounds.left / 1000, right = 1 - bounds.right / 1000;
      return { inside: fraction >= left && fraction <= right,
        value: range.min + Math.min(1, Math.max(0, (fraction - left) / Math.max(.001, right - left))) * (range.max - range.min) };
    };
    const move = (event: PointerEvent) => {
      if (!latest.current.previewEnabled || suppressed || !latest.current.frames.length) return;
      const point = valueAt(event.clientX);
      if (!point.inside) { finish(); return; }
      if (!active) { latest.current.onPreviewStart(); active = true; }
      cancel();
      pending = requestAnimationFrame(() => {
        pending = null;
        const i = nearestTimelineIndex(latest.current.frames, point.value);
        if (i !== last) { last = i; latest.current.onPreview(i); }
      });
    };
    const click = (event: MouseEvent) => {
      const point = valueAt(event.clientX);
      if (event.button !== 0 || !point.inside || !latest.current.previewEnabled || !latest.current.frames.length) return;
      cancel();
      latest.current.onSelect(nearestTimelineIndex(latest.current.frames, point.value));
      active = false; suppressed = true; last = -1;
    };
    const wheel = (event: WheelEvent) => {
      if (latest.current.frames.length < 2 || event.deltaY === 0) return;
      event.preventDefault();
      latest.current.onZoom(valueAt(event.clientX).value, event.deltaY);
    };
    node.addEventListener("pointermove", move);
    node.addEventListener("pointerleave", finish);
    node.addEventListener("pointercancel", finish);
    node.addEventListener("click", click);
    node.addEventListener("wheel", wheel, { passive: false });
    return () => {
      finish();
      node.removeEventListener("pointermove", move);
      node.removeEventListener("pointerleave", finish);
      node.removeEventListener("pointercancel", finish);
      node.removeEventListener("click", click);
      node.removeEventListener("wheel", wheel);
    };
  }, [ref, options.previewEnabled]);
}
