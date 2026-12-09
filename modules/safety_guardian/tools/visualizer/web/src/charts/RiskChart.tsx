import {
  PointerEvent as ReactPointerEvent,
  useEffect,
  useRef,
  useState,
  useMemo,
} from "react";
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";
import { ReviewTimeline } from "./ReviewTimeline";
import { ReviewStory } from "./ReviewStory";
import { reviewChapters, type ReviewChapter } from "./reviewStory";
import { zoomTimelineRange } from "./timelineMath";
import { ResolutionDistanceCurve, ResolutionStats, ResolutionVerdictBanner } from "./ResolutionReview";
import { ReviewContext, frameTtc, globalOnlineMinGap, resolutionAnalysis, reviewWindows } from "./reviewAnalysis";

import {
  SafetyGuardianDebugFrame,
  activeAlarmChannels,
  collisionEventsSeverity,
  effectiveRiskSeverity,
  severityLevel,
} from "../data/debugFrame";

export interface DebugCopyRange {
  before: number;
  after: number;
}

interface Props {
  reviewContext?: ReviewContext;
  frames: SafetyGuardianDebugFrame[];
  currentIndex: number;
  copyRangeMode: boolean;
  debugCopyRange: DebugCopyRange;
  copyStatus: string;
  selectedCopySizeText: string;
  onCopySelectedRange: () => void;
  onCopyCurrentFrame: () => void;
  onDebugCopyRangeChange: (range: DebugCopyRange) => void;
  onPreviewFrame: (index: number) => void;
  onPreviewStart: () => void;
  onPreviewEnd: () => void;
  onSelectFrame: (index: number) => void;
  onToggleCopyRangeMode: () => void;
}

const RISK_TICK_LABELS = ["NONE", "WARN", "IMMIN", "CRIT"] as const;
const CHART_HEIGHT = 94;

type SeriesKey = "collision" | "risk" | "alarm" | "decel";

const SERIES_TOGGLES: ReadonlyArray<{
  key: SeriesKey;
  label: string;
  color: string;
  /** uPlot series index (0 is x). */
  seriesIndex: number;
}> = [
  { key: "collision", label: "collision", color: "#2563eb", seriesIndex: 1 },
  { key: "risk", label: "risk", color: "#d93025", seriesIndex: 2 },
  { key: "alarm", label: "alarms", color: "#d99a00", seriesIndex: 3 },
  { key: "decel", label: "decel", color: "#5d6b82", seriesIndex: 4 },
];

const DEFAULT_SERIES_VISIBLE: Record<SeriesKey, boolean> = {
  collision: false,
  risk: true,
  alarm: true,
  decel: true,
};

function riskTickLabel(tick: number): string {
  const index = Math.round(tick);
  if (Math.abs(tick - index) > 1e-3) {
    return "";
  }
  return RISK_TICK_LABELS[index] ?? "";
}

/** Integers from 0 through max, thinned only when they would not fit. */
function integerSplits(max: number, maxTicks: number): number[] {
  const safeMax = Math.max(0, Math.round(max));
  const capacity = Math.max(2, maxTicks);
  const step = Math.max(1, Math.ceil(safeMax / (capacity - 1)));
  const splits: number[] = [];
  for (let value = 0; value <= safeMax; value += step) {
    splits.push(value);
  }
  if (splits[splits.length - 1] !== safeMax) {
    splits.push(safeMax);
  }
  return splits;
}

export function RiskChart({
  reviewContext,
  frames,
  currentIndex,
  copyRangeMode,
  debugCopyRange,
  copyStatus,
  selectedCopySizeText,
  onCopySelectedRange,
  onCopyCurrentFrame,
  onDebugCopyRangeChange,
  onPreviewFrame,
  onPreviewStart,
  onPreviewEnd,
  onSelectFrame,
  onToggleCopyRangeMode,
}: Props): JSX.Element {
  const hostRef = useRef<HTMLDivElement | null>(null);
  const chartRef = useRef<uPlot | null>(null);
  const windows = useMemo(() => reviewWindows(frames, reviewContext), [frames, reviewContext]);
  const samples = useMemo(() => frames.map(frameTtc), [frames]);
  const resolution = useMemo(() => resolutionAnalysis(frames, reviewContext), [frames, reviewContext]);
  const chapters = useMemo(() => reviewChapters(frames, reviewContext, resolution), [frames, reviewContext, resolution]);
  const [activeChapter, setActiveChapter] = useState<string | null>(null);
  const [reviewExpanded, setReviewExpanded] = useState(false);
  const globalGap = useMemo(() => globalOnlineMinGap(frames), [frames]);
  const [selectedWindow, setSelectedWindow] = useState(-1);
  const [visibleRange, setVisibleRange] = useState<{ min: number; max: number } | null>(null);
  const [plotBounds, setPlotBounds] = useState({ left: 70, right: 70 });
  const windowsRef = useRef(windows);
  const selectedWindowRef = useRef(selectedWindow);
  windowsRef.current = windows;
  selectedWindowRef.current = selectedWindow;
  const [seriesVisible, setSeriesVisible] = useState(DEFAULT_SERIES_VISIBLE);
  const seriesVisibleRef = useRef(seriesVisible);
  seriesVisibleRef.current = seriesVisible;
  const latestPreviewFrameRef = useRef(onPreviewFrame);
  const latestPreviewStartRef = useRef(onPreviewStart);
  const latestPreviewEndRef = useRef(onPreviewEnd);
  const latestSelectFrameRef = useRef(onSelectFrame);
  const latestCopyRangeRef = useRef(debugCopyRange);
  const latestCurrentIndexRef = useRef(currentIndex);
  const latestFramesRef = useRef(frames);
  const latestCopyRangeChangeRef = useRef(onDebugCopyRangeChange);
  const latestCopyRangeModeRef = useRef(copyRangeMode);
  const currentLineRef = useRef<HTMLDivElement | null>(null);
  const selectionRef = useRef<HTMLDivElement | null>(null);
  const activeDragHandleRef = useRef<"before" | "after" | null>(null);
  const pendingDragClientXRef = useRef<number | null>(null);
  const dragAnimationFrameRef = useRef<number | null>(null);
  const suppressCursorCallbackRef = useRef(false);
  const previewSuppressedUntilLeaveRef = useRef(false);
  const userCursorActiveRef = useRef(false);
  latestPreviewFrameRef.current = onPreviewFrame;
  latestPreviewStartRef.current = onPreviewStart;
  latestPreviewEndRef.current = onPreviewEnd;
  latestSelectFrameRef.current = onSelectFrame;
  latestCopyRangeRef.current = debugCopyRange;
  latestCurrentIndexRef.current = currentIndex;
  latestFramesRef.current = frames;
  latestCopyRangeChangeRef.current = onDebugCopyRangeChange;
  latestCopyRangeModeRef.current = copyRangeMode;

  const rangeStartIndex = Math.max(0, currentIndex - debugCopyRange.before);
  const rangeEndIndex = Math.min(
    Math.max(0, frames.length - 1),
    currentIndex + debugCopyRange.after,
  );
  const actualBefore = Math.max(0, currentIndex - rangeStartIndex);
  const actualAfter = Math.max(0, rangeEndIndex - currentIndex);
  const currentFrameNumber = frames[currentIndex]?.frame_index ?? 0;

  const syncReviewBounds = () => {
    const chart = chartRef.current, host = hostRef.current;
    if (!chart || !host || !host.clientWidth) return;
    const ratio = window.devicePixelRatio || 1;
    setPlotBounds({ left: chart.bbox.left / ratio / host.clientWidth * 1000,
      right: (host.clientWidth - (chart.bbox.left + chart.bbox.width) / ratio) / host.clientWidth * 1000 });
  };

  const nearestFrameArrayIndex = (clientX: number): number | null => {
    const chart = chartRef.current;
    const chartFrames = latestFramesRef.current;
    if (chart == null || chartFrames.length === 0) {
      return null;
    }
    const rect = chart.over.getBoundingClientRect();
    const frameIndexValue = chart.posToVal(clientX - rect.left, "x");
    let nearestIndex = 0;
    let nearestDistance = Number.POSITIVE_INFINITY;
    chartFrames.forEach((frame, frameArrayIndex) => {
      const distance = Math.abs(frame.frame_index - frameIndexValue);
      if (distance < nearestDistance) {
        nearestDistance = distance;
        nearestIndex = frameArrayIndex;
      }
    });
    return nearestIndex;
  };

  const updateCopyRangeFromPointer = (clientX: number) => {
    const nearestIndex = nearestFrameArrayIndex(clientX);
    const dragHandle = activeDragHandleRef.current;
    if (nearestIndex == null || dragHandle == null) {
      return;
    }
    const activeCurrentIndex = latestCurrentIndexRef.current;
    const previousRange = latestCopyRangeRef.current;
    if (dragHandle === "before") {
      const nextRange = {
        before: Math.max(0, activeCurrentIndex - Math.min(nearestIndex, activeCurrentIndex)),
        after: previousRange.after,
      };
      if (
        nextRange.before === previousRange.before &&
        nextRange.after === previousRange.after
      ) {
        return;
      }
      latestCopyRangeRef.current = nextRange;
      latestCopyRangeChangeRef.current(nextRange);
      return;
    }
    const nextRange = {
      before: previousRange.before,
      after: Math.max(0, Math.max(nearestIndex, activeCurrentIndex) - activeCurrentIndex),
    };
    if (
      nextRange.before === previousRange.before &&
      nextRange.after === previousRange.after
    ) {
      return;
    }
    latestCopyRangeRef.current = nextRange;
    latestCopyRangeChangeRef.current(nextRange);
  };

  const scheduleCopyRangeUpdate = (clientX: number) => {
    pendingDragClientXRef.current = clientX;
    if (dragAnimationFrameRef.current != null) {
      return;
    }
    dragAnimationFrameRef.current = window.requestAnimationFrame(() => {
      dragAnimationFrameRef.current = null;
      const pendingClientX = pendingDragClientXRef.current;
      pendingDragClientXRef.current = null;
      if (pendingClientX != null) {
        updateCopyRangeFromPointer(pendingClientX);
      }
    });
  };

  const flushPendingDragUpdate = () => {
    const pendingClientX = pendingDragClientXRef.current;
    pendingDragClientXRef.current = null;
    if (dragAnimationFrameRef.current != null) {
      window.cancelAnimationFrame(dragAnimationFrameRef.current);
      dragAnimationFrameRef.current = null;
    }
    if (pendingClientX != null) {
      updateCopyRangeFromPointer(pendingClientX);
    }
  };

  const fullXRange = (): { min: number; max: number } | null => {
    const chartFrames = latestFramesRef.current;
    const firstFrame = chartFrames[0];
    const lastFrame = chartFrames[chartFrames.length - 1];
    if (firstFrame == null || lastFrame == null) {
      return null;
    }
    const min = firstFrame.frame_index;
    const max = lastFrame.frame_index;
    if (!Number.isFinite(min) || !Number.isFinite(max) || max <= min) {
      return null;
    }
    return { min, max };
  };

  const resetTimelineZoom = () => {
    const chart = chartRef.current;
    const range = fullXRange();
    if (chart == null || range == null) {
      return;
    }
    chart.setScale("x", range);
    updateCurrentLineOverlay();
    updateSelectionOverlay();
  };

  const zoomAtFrame = (value: number, delta: number) => {
    const chart = chartRef.current;
    const range = fullXRange();
    if (chart == null || range == null) {
      return;
    }
    const scale = chart.scales.x;
    const currentMin =
      scale.min != null && Number.isFinite(scale.min) ? scale.min : range.min;
    const currentMax =
      scale.max != null && Number.isFinite(scale.max) ? scale.max : range.max;
    chart.setScale("x", zoomTimelineRange(range, { min: currentMin, max: currentMax }, value, delta));
    updateCurrentLineOverlay();
    updateSelectionOverlay();
  };

  const zoomTimeline = (event: WheelEvent) => {
    const chart = chartRef.current;
    if (!chart || !fullXRange()) return;
    event.preventDefault();
    zoomAtFrame(chart.posToVal(event.clientX - chart.over.getBoundingClientRect().left, "x"), event.deltaY);
  };

  const syncCursorToFrame = (frameArrayIndex: number) => {
    const chart = chartRef.current;
    const frame = latestFramesRef.current[frameArrayIndex];
    if (chart == null || frame == null) {
      return;
    }
    suppressCursorCallbackRef.current = true;
    chart.setCursor({
      left: chart.valToPos(frame.frame_index, "x"),
      top: 0,
    });
    suppressCursorCallbackRef.current = false;
  };

  const syncCursorToCurrentFrame = () => {
    syncCursorToFrame(latestCurrentIndexRef.current);
  };

  const updateCurrentLineOverlay = () => {
    const chart = chartRef.current;
    const currentLine = currentLineRef.current;
    const frame = latestFramesRef.current[latestCurrentIndexRef.current];
    if (chart == null || currentLine == null || frame == null) {
      if (currentLine != null) {
        currentLine.style.display = "none";
      }
      return;
    }
    const pixelRatio = window.devicePixelRatio || 1;
    const plotLeft = chart.bbox.left / pixelRatio;
    const plotTop = chart.bbox.top / pixelRatio;
    const plotWidth = chart.bbox.width / pixelRatio;
    const lineLeft = plotLeft + chart.valToPos(frame.frame_index, "x");
    const inView = lineLeft >= plotLeft && lineLeft <= plotLeft + plotWidth;
    currentLine.style.display = inView ? "block" : "none";
    currentLine.style.left = `${lineLeft}px`;
    currentLine.style.top = `${plotTop}px`;
    currentLine.style.height = `${chart.bbox.height / pixelRatio}px`;
  };

  const updateSelectionOverlay = () => {
    const chart = chartRef.current;
    const selection = selectionRef.current;
    const chartFrames = latestFramesRef.current;
    if (selection != null && !latestCopyRangeModeRef.current) {
      selection.style.display = "none";
      return;
    }
    if (chart == null || selection == null || chartFrames.length === 0) {
      return;
    }
    const activeCurrentIndex = latestCurrentIndexRef.current;
    const activeRange = latestCopyRangeRef.current;
    const startIndex = Math.max(0, activeCurrentIndex - activeRange.before);
    const endIndex = Math.min(
      chartFrames.length - 1,
      activeCurrentIndex + activeRange.after,
    );
    const startFrame = chartFrames[startIndex];
    const endFrame = chartFrames[endIndex];
    if (startFrame == null || endFrame == null) {
      selection.style.display = "none";
      return;
    }
    const pixelRatio = window.devicePixelRatio || 1;
    const plotLeft = chart.bbox.left / pixelRatio;
    const plotTop = chart.bbox.top / pixelRatio;
    const startLeft = plotLeft + chart.valToPos(startFrame.frame_index, "x");
    const endLeft = plotLeft + chart.valToPos(endFrame.frame_index, "x");
    const rawLeft = Math.min(startLeft, endLeft);
    const rawWidth = Math.abs(endLeft - startLeft);
    const minHandleSeparationPx = 28;
    const displayWidth = Math.max(minHandleSeparationPx, rawWidth);
    const displayLeft = rawLeft - Math.max(0, displayWidth - rawWidth) / 2;
    selection.style.display = "block";
    selection.style.left = `${displayLeft}px`;
    selection.style.top = `${plotTop}px`;
    selection.style.width = `${displayWidth}px`;
    selection.style.height = `${chart.bbox.height / pixelRatio}px`;
  };

  const startRangeDrag = (
    handle: "before" | "after",
    event: ReactPointerEvent<HTMLDivElement>,
  ) => {
    if (!latestCopyRangeModeRef.current) {
      return;
    }
    activeDragHandleRef.current = handle;
    try {
      event.currentTarget.setPointerCapture(event.pointerId);
    } catch {
      // Window-level pointer listeners still keep the drag active.
    }
    event.preventDefault();
    event.stopPropagation();
    updateCopyRangeFromPointer(event.clientX);
  };

  useEffect(() => {
    const host = hostRef.current;
    if (host == null || frames.length === 0) {
      return;
    }

    const alarmCounts = frames.map(
      (frame) => activeAlarmChannels(frame.safety_codriver?.alarms).length,
    );
    const maxAlarmCount = alarmCounts.reduce(
      (max, count) => Math.max(max, count),
      0,
    );
    const alarmAxisMax = Math.max(3, maxAlarmCount);
    // Extra range above the last tick so that label sits inside the plot,
    // not on the top border where it gets clipped.
    const riskScaleMax = 3 * 1.38;
    const alarmScaleMax = alarmAxisMax * 1.38;
    const alarmSplits = integerSplits(alarmAxisMax, 8);

    const visible = seriesVisibleRef.current;
    const data = [
      frames.map((frame) => frame.frame_index),
      frames.map((frame) =>
        severityLevel(collisionEventsSeverity(frame)),
      ),
      frames.map((frame) => severityLevel(effectiveRiskSeverity(frame))),
      alarmCounts,
      frames.map((frame) =>
        frame.action.decelerate_isvalid ? frame.action.decelerate : null,
      ),
    ] as uPlot.AlignedData;

    const options: uPlot.Options = {
      width: Math.max(320, host.clientWidth),
      height: CHART_HEIGHT,
      legend: { show: false },
      cursor: {
        drag: {
          setScale: false,
        },
      },
      hooks: {
        drawClear: [(chart) => {
          const ctx = chart.ctx, box = chart.bbox;
          ctx.save(); ctx.beginPath(); ctx.rect(box.left, box.top, box.width, box.height); ctx.clip();
          windowsRef.current.forEach((window, i) => {
            const a = chart.valToPos(frames[window.start].frame_index, "x", true);
            const b = chart.valToPos(frames[window.end].frame_index, "x", true);
            ctx.fillStyle = i === selectedWindowRef.current ? "rgba(37,99,235,.20)" : "rgba(217,154,0,.10)";
            ctx.fillRect(a, box.top, Math.max(3, b - a), box.height);
          });
          ctx.restore();
        }],
        setScale: [(chart, key) => {
          if (key === "x") setVisibleRange({ min: chart.scales.x.min!, max: chart.scales.x.max! });
        }],
        setCursor: [
          (chart) => {
            if (
              suppressCursorCallbackRef.current ||
              previewSuppressedUntilLeaveRef.current ||
              !userCursorActiveRef.current
            ) {
              return;
            }
            if (chart.cursor.idx != null) {
              latestPreviewFrameRef.current(chart.cursor.idx);
            }
          },
        ],
      },
      padding: [4, 10, 2, 4],
      scales: {
        x: { time: false },
        risk: { range: [0, riskScaleMax] },
        alarm: { range: [0, alarmScaleMax] },
        decel: { auto: true },
      },
      axes: [
        { label: "frame", size: 24, labelSize: 12 },
        {
          label: "risk",
          scale: "risk",
          size: 64,
          labelSize: 16,
          gap: 6,
          space: 1,
          splits: [0, 1, 2, 3],
          filter: (_chart, splits) => splits,
          values: (_chart, ticks) =>
            ticks.map((tick) => riskTickLabel(tick)),
        },
        {
          label: "alarms",
          scale: "alarm",
          side: 1,
          size: 44,
          space: 1,
          splits: alarmSplits,
          filter: (_chart, splits) => splits,
          grid: { show: false },
          values: (_chart, ticks) =>
            ticks.map((tick) => String(Math.round(tick))),
        },
      ],
      series: [
        {},
        {
          label: "collision",
          scale: "risk",
          stroke: "#2563eb",
          width: 2,
          show: visible.collision,
          points: { show: false },
        },
        {
          label: "risk",
          scale: "risk",
          stroke: "#d93025",
          width: 2,
          show: visible.risk,
          points: { show: true, size: 5 },
        },
        {
          label: "alarm_count",
          scale: "alarm",
          stroke: "#d99a00",
          width: 2,
          show: visible.alarm,
          points: { show: false },
        },
        {
          label: "decel",
          scale: "decel",
          stroke: "#5d6b82",
          width: 2,
          dash: [6, 4],
          show: visible.decel,
          points: { show: false },
        },
      ],
    };

    chartRef.current?.destroy();
    chartRef.current = new uPlot(options, data, host);
    syncReviewBounds();
    updateCurrentLineOverlay();
    updateSelectionOverlay();

    const enableUserCursor = () => {
      if (latestCopyRangeModeRef.current) {
        return;
      }
      if (previewSuppressedUntilLeaveRef.current) {
        return;
      }
      userCursorActiveRef.current = true;
    };
    const handlePointerEnter = () => {
      if (latestCopyRangeModeRef.current) {
        return;
      }
      previewSuppressedUntilLeaveRef.current = false;
      latestPreviewStartRef.current();
    };
    const disableUserCursor = () => {
      userCursorActiveRef.current = false;
    };
    const handlePointerLeave = () => {
      disableUserCursor();
      previewSuppressedUntilLeaveRef.current = false;
      if (latestCopyRangeModeRef.current) {
        return;
      }
      latestPreviewEndRef.current();
      syncCursorToCurrentFrame();
    };
    const handleClick = (event: MouseEvent) => {
      if (latestCopyRangeModeRef.current) {
        return;
      }
      if (event.button !== 0) {
        return;
      }
      const chart = chartRef.current;
      if (chart == null || !chart.over.contains(event.target as Node)) {
        return;
      }
      previewSuppressedUntilLeaveRef.current = true;
      disableUserCursor();
      let index = chart.cursor.idx;
      if (index == null) {
        const rect = chart.over.getBoundingClientRect();
        const frameIndexValue = chart.posToVal(event.clientX - rect.left, "x");
        let nearestIndex = 0;
        let nearestDistance = Number.POSITIVE_INFINITY;
        frames.forEach((frame, frameArrayIndex) => {
          const distance = Math.abs(frame.frame_index - frameIndexValue);
          if (distance < nearestDistance) {
            nearestDistance = distance;
            nearestIndex = frameArrayIndex;
          }
        });
        index = nearestIndex;
      }
      if (index != null) {
        syncCursorToFrame(index);
        latestSelectFrameRef.current(index);
        window.requestAnimationFrame(updateCurrentLineOverlay);
      }
    };
    const handleResize = () => {
      chartRef.current?.setSize({
        width: Math.max(320, host.clientWidth),
        height: CHART_HEIGHT,
      });
      syncReviewBounds();
      updateCurrentLineOverlay();
      updateSelectionOverlay();
    };
    const handleWheel = (event: WheelEvent) => {
      if (!host.contains(event.target as Node)) {
        return;
      }
      zoomTimeline(event);
    };
    host.addEventListener("pointerenter", handlePointerEnter);
    host.addEventListener("pointerdown", enableUserCursor, true);
    host.addEventListener("pointermove", enableUserCursor, true);
    host.addEventListener("pointerup", disableUserCursor);
    host.addEventListener("pointerleave", handlePointerLeave);
    host.addEventListener("pointercancel", disableUserCursor);
    host.addEventListener("click", handleClick);
    host.addEventListener("wheel", handleWheel, { passive: false });
    window.addEventListener("resize", handleResize);
    const resizeObserver = new ResizeObserver(handleResize);
    resizeObserver.observe(host);

    return () => {
      host.removeEventListener("pointerenter", handlePointerEnter);
      host.removeEventListener("pointerdown", enableUserCursor, true);
      host.removeEventListener("pointermove", enableUserCursor, true);
      host.removeEventListener("pointerup", disableUserCursor);
      host.removeEventListener("pointerleave", handlePointerLeave);
      host.removeEventListener("pointercancel", disableUserCursor);
      host.removeEventListener("click", handleClick);
      host.removeEventListener("wheel", handleWheel);
      window.removeEventListener("resize", handleResize);
      resizeObserver.disconnect();
      chartRef.current?.destroy();
      chartRef.current = null;
      previewSuppressedUntilLeaveRef.current = false;
      userCursorActiveRef.current = false;
    };
  }, [frames]);

  useEffect(() => {
    const handlePointerMove = (event: PointerEvent) => {
      if (activeDragHandleRef.current == null) {
        return;
      }
      scheduleCopyRangeUpdate(event.clientX);
    };
    const handlePointerUp = () => {
      flushPendingDragUpdate();
      activeDragHandleRef.current = null;
    };
    window.addEventListener("pointermove", handlePointerMove);
    window.addEventListener("pointerup", handlePointerUp);
    window.addEventListener("pointercancel", handlePointerUp);
    return () => {
      window.removeEventListener("pointermove", handlePointerMove);
      window.removeEventListener("pointerup", handlePointerUp);
      window.removeEventListener("pointercancel", handlePointerUp);
      if (dragAnimationFrameRef.current != null) {
        window.cancelAnimationFrame(dragAnimationFrameRef.current);
        dragAnimationFrameRef.current = null;
      }
    };
  }, []);

  useEffect(() => {
    if (copyRangeMode) {
      userCursorActiveRef.current = false;
    }
    syncCursorToCurrentFrame();
    updateCurrentLineOverlay();
    updateSelectionOverlay();
  }, [copyRangeMode, currentIndex, debugCopyRange, frames]);

  useEffect(() => {
    const chart = chartRef.current;
    if (chart == null) {
      return;
    }
    for (const item of SERIES_TOGGLES) {
      chart.setSeries(item.seriesIndex, {
        show: seriesVisible[item.key],
      });
    }
    updateCurrentLineOverlay();
    updateSelectionOverlay();
  }, [seriesVisible]);

  useEffect(() => {
    setActiveChapter(null);
    const index = windows.findIndex(window => window.kind === "nearest");
    setSelectedWindow(index);
    if (index >= 0) onSelectFrame(windows[index].anchor);
  }, [frames]);

  useEffect(() => {
    const chart = chartRef.current;
    // Initial auto-ranging is queued by uPlot. redraw() before it completes
    // would explicitly reset x to null and leave an empty plot.
    if (chart?.scales.x.min != null && chart.scales.x.max != null) chart.redraw(false);
  }, [selectedWindow, windows]);

  const focusWindow = (index: number) => {
    const window = windows[index];
    if (!window) return;
    setActiveChapter(null);
    setSelectedWindow(index);
    onSelectFrame(window.anchor);
    const left = frames[window.start].frame_index, right = frames[window.end].frame_index;
    chartRef.current?.setScale("x", { min: left - 1, max: Math.max(left + 1, right + 1) });
    updateCurrentLineOverlay();
    updateSelectionOverlay();
  };

  const focusChapter = (chapter: ReviewChapter) => {
    setReviewExpanded(true);
    setActiveChapter(chapter.id);
    setSelectedWindow(-1);
    onSelectFrame(chapter.anchor);
    const left = frames[chapter.start].frame_index, right = frames[chapter.end].frame_index;
    chartRef.current?.setScale("x", { min: left - 1, max: Math.max(left + 1, right + 1) });
    updateCurrentLineOverlay();
    updateSelectionOverlay();
    window.requestAnimationFrame(() => {
      const panel = hostRef.current?.closest<HTMLElement>(".risk-chart");
      const target = panel?.querySelector<HTMLElement>(chapter.id === "after" ? ".resolution-review" :
        chapter.id === "approach" ? ".review-timeline" : ".risk-chart-plot");
      if (panel && target) {
        const headerHeight = panel.querySelector(".review-controls")?.getBoundingClientRect().height ?? 0;
        panel.scrollTop += target.getBoundingClientRect().top - panel.getBoundingClientRect().top - headerHeight - 10;
      }
    });
  };

  const toggleSeries = (key: SeriesKey) => {
    setSeriesVisible((previous) => ({
      ...previous,
      [key]: !previous[key],
    }));
  };

  return (
    <div className={`risk-chart${copyRangeMode ? " copy-mode" : ""}`}>
      <div className="review-controls">
        <div className="review-panel-heading">
          <strong>事件分析</strong>
          <span>悬停预览 · 点击固定帧 · 滚轮缩放</span>
          <button type="button" className="review-expand-button" aria-expanded={reviewExpanded} aria-controls="sg-review-details"
            onClick={() => {
              onPreviewEnd();
              setReviewExpanded(value => !value);
              if (reviewExpanded) { const panel = hostRef.current?.closest(".risk-chart"); if (panel) panel.scrollTop = 0; }
            }}>{reviewExpanded ? "收起详细分析" : "展开 TTC / 闭环复查"}</button>
        </div>
        <ReviewStory chapters={chapters} active={activeChapter} onSelect={focusChapter} compact={!reviewExpanded} />
      </div>
      <div className="risk-chart-debug-toolbar">
        <div>
          <button
            className={copyRangeMode ? "active" : ""}
            disabled={frames.length === 0}
            onClick={onToggleCopyRangeMode}
            type="button"
          >
            {copyRangeMode ? "Exit Copy Range" : "Select Copy Range"}
          </button>
          {copyRangeMode ? (
            <>
              <strong>
                Selected range: -{actualBefore} frames | current{" "}
                {currentFrameNumber} | +{actualAfter} frames
              </strong>
              <span className="risk-chart-copy-size">
                {selectedCopySizeText}
              </span>
            </>
          ) : (
            <span className="risk-chart-copy-hint">
              黄：建议区间 · 蓝：当前关注 · 滚轮缩放 / 点击选帧
            </span>
          )}
          {copyStatus === "" ? null : <span>{copyStatus}</span>}
        </div>
        <div className="risk-chart-toolbar-actions">
          <button
            disabled={frames.length === 0}
            onClick={onCopyCurrentFrame}
            type="button"
          >
            Copy Current Frame
          </button>
          <button
            disabled={frames.length < 2}
            onClick={resetTimelineZoom}
            type="button"
          >
            Reset Zoom
          </button>
        {copyRangeMode ? (
          <button
            disabled={frames.length === 0}
            onClick={onCopySelectedRange}
            type="button"
          >
            Copy Selected Range
          </button>
        ) : null}
        </div>
      </div>
      {reviewContext?.summary && <div className="review-result-summary">历史评测 {reviewContext.status} · {reviewContext.summary}</div>}
      {(reviewContext?.scheduledRun || reviewContext?.activationReason === "scheduled") && <div className="review-result-summary">
        无人接管仿真 · 当前 PNC / SG 与录制交通轨迹。
        {reviewContext.firstGuardianApplied != null
          ? `模型首次采用 SG 指令：${new Date(reviewContext.firstGuardianApplied * 1000).toLocaleTimeString("zh-CN", {timeZone: "Asia/Shanghai", hour12: false})}（北京时间）。`
          : reviewContext.firstGuardianRequest != null ? "有 SG 请求快照，未确认模型采用。" : "未记录 SG 请求或模型采用。"}
      </div>}
      {!chapters.length && (reviewContext?.status != null || reviewContext?.summary != null) && (
        <ResolutionVerdictBanner analysis={resolution} status={reviewContext?.status} summary={reviewContext?.summary} />
      )}
      <div className="risk-chart-plot" ref={hostRef}>
        <div className="risk-chart-current-line" ref={currentLineRef} />
        <div className="risk-chart-selection" ref={selectionRef}>
          <div
            className="risk-chart-selection-handle left"
            onPointerDown={(event) => startRangeDrag("before", event)}
            title="drag to choose frames before current"
          />
          <div
            className="risk-chart-selection-handle right"
            onPointerDown={(event) => startRangeDrag("after", event)}
            title="drag to choose frames after current"
          />
        </div>
      </div>
      <div className="risk-chart-series-toggles" aria-label="chart series">
        {SERIES_TOGGLES.map((item) => {
          const checked = seriesVisible[item.key];
          return (
            <label
              className={`risk-chart-series-toggle${checked ? " is-on" : ""}`}
              key={item.key}
              title={
                item.key === "collision"
                  ? "collision_events severity (hidden by default)"
                  : item.label
              }
            >
              <input
                checked={checked}
                onChange={() => toggleSeries(item.key)}
                type="checkbox"
              />
              <i
                className="risk-chart-series-swatch"
                style={{ background: item.color }}
              />
              <span>{item.label}</span>
            </label>
          );
        })}
      </div>
      {reviewExpanded && <div id="sg-review-details">
      <ReviewTimeline frames={frames} samples={samples} windows={windows} currentIndex={currentIndex}
        selected={selectedWindow} range={visibleRange} bounds={plotBounds} onFocus={focusWindow} onSelect={onSelectFrame}
        onPreview={onPreviewFrame} onPreviewStart={onPreviewStart} onPreviewEnd={onPreviewEnd}
        onZoom={zoomAtFrame} previewEnabled={!copyRangeMode} />
      <div className="review-ttc-note">TTC 为预测值，不等同已发生碰撞；曲线上限 10 s，当前数值保留原值；关注区间含前后各 2 秒。</div>
      {resolution != null && (
        <section className="resolution-review" aria-label={reviewContext?.status === "WARN" ? "诊断净距" : "闭环化解复查"}>
          <div className="resolution-review-caption">
            {reviewContext?.status === "WARN" ? "未评成 · 曲线仅供诊断" : "闭环化解复查"}
            {" · 切入后几何最小净距（自车 OBB ↔ 最近目标 OBB，负值为穿透）"}
          </div>
          <ResolutionDistanceCurve
            frames={frames}
            analysis={resolution}
            distanceFrames={resolution.samples}
            currentIndex={currentIndex}
            range={visibleRange}
            bounds={plotBounds}
            onSelect={onSelectFrame}
            onPreview={onPreviewFrame} onPreviewStart={onPreviewStart} onPreviewEnd={onPreviewEnd}
            onZoom={zoomAtFrame} previewEnabled={!copyRangeMode}
          />
          {reviewContext?.status !== "WARN" && <ResolutionStats analysis={resolution} globalOnlineMinGap={globalGap} />}
        </section>
      )}
      </div>}
    </div>
  );
}
