import {
  PointerEvent as ReactPointerEvent,
  useEffect,
  useRef,
  useState,
} from "react";
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";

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

  const zoomTimeline = (event: WheelEvent) => {
    const chart = chartRef.current;
    const range = fullXRange();
    if (chart == null || range == null) {
      return;
    }
    event.preventDefault();
    const fullSpan = range.max - range.min;
    const scale = chart.scales.x;
    const currentMin =
      scale.min != null && Number.isFinite(scale.min) ? scale.min : range.min;
    const currentMax =
      scale.max != null && Number.isFinite(scale.max) ? scale.max : range.max;
    const currentSpan = Math.max(0.001, currentMax - currentMin);
    const zoomFactor = event.deltaY < 0 ? 0.82 : 1.18;
    const minSpan = Math.max(2, fullSpan / 300);
    const nextSpan = Math.min(fullSpan, Math.max(minSpan, currentSpan * zoomFactor));
    const rect = chart.over.getBoundingClientRect();
    const pointerValue = chart.posToVal(event.clientX - rect.left, "x");
    const centerValue = Math.min(range.max, Math.max(range.min, pointerValue));
    const anchorRatio = Math.min(
      1,
      Math.max(0, (centerValue - currentMin) / currentSpan),
    );
    let nextMin = centerValue - anchorRatio * nextSpan;
    let nextMax = nextMin + nextSpan;
    if (nextMin < range.min) {
      nextMin = range.min;
      nextMax = nextMin + nextSpan;
    }
    if (nextMax > range.max) {
      nextMax = range.max;
      nextMin = nextMax - nextSpan;
    }
    chart.setScale("x", {
      min: nextMin,
      max: nextMax,
    });
    updateCurrentLineOverlay();
    updateSelectionOverlay();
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

  const toggleSeries = (key: SeriesKey) => {
    setSeriesVisible((previous) => ({
      ...previous,
      [key]: !previous[key],
    }));
  };

  return (
    <div className={`risk-chart${copyRangeMode ? " copy-mode" : ""}`}>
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
              wheel zoom · click selects frame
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
    </div>
  );
}
