import { useEffect, useMemo, useRef, useState } from "react";
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";

import {
  TaskTimingRankRow,
  TaskTimingSeries,
  TaskTimingSeriesItem,
  buildTaskTimingRanks,
  defaultSelectedTaskIds,
  formatDurationMs,
  formatRankStat,
  isTopRank,
} from "./taskTimingAnalysis";
import {
  TaskTimingChannelMessage,
  createTaskTimingChannel,
} from "./taskTimingChannel";
import {
  captureTaskTimingPopupBounds,
  patchTaskTimingWindowSettings,
} from "./taskTimingSettings";

const SELECTED_STORAGE_KEY = "sg-task-timing-selected";

interface PlotXRange {
  min: number;
  max: number;
}

function nearestIndex(values: number[], target: number): number {
  let best = 0;
  let bestDistance = Number.POSITIVE_INFINITY;
  values.forEach((value, index) => {
    const distance = Math.abs(value - target);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = index;
    }
  });
  return best;
}

function loadSelectedIds(availableIds: string[]): string[] {
  try {
    const raw = window.localStorage.getItem(SELECTED_STORAGE_KEY);
    if (raw == null || raw.trim().length === 0) {
      return [];
    }
    const parsed = JSON.parse(raw) as unknown;
    if (!Array.isArray(parsed)) {
      return [];
    }
    const available = new Set(availableIds);
    return parsed.filter(
      (value): value is string =>
        typeof value === "string" && available.has(value),
    );
  } catch {
    return [];
  }
}

function saveSelectedIds(ids: string[]): void {
  try {
    window.localStorage.setItem(SELECTED_STORAGE_KEY, JSON.stringify(ids));
  } catch {
    // Ignore quota / private-mode failures.
  }
}

interface TaskTimingChartProps {
  currentIndex: number;
  onPreviewStart: () => void;
  onPreviewFrame: (index: number) => void;
  onPreviewEnd: () => void;
  onSelectIndex: (index: number) => void;
  onXRangeChange: (range: PlotXRange) => void;
  series: TaskTimingSeries;
  selectedItems: TaskTimingSeriesItem[];
  title: string;
  unit: string;
  valueKey: "durationMs" | "percent";
  xRange: PlotXRange | null;
}

function TaskTimingChart({
  currentIndex,
  onPreviewStart,
  onPreviewFrame,
  onPreviewEnd,
  onSelectIndex,
  onXRangeChange,
  series,
  selectedItems,
  title,
  unit,
  valueKey,
  xRange,
}: TaskTimingChartProps): JSX.Element {
  const hostRef = useRef<HTMLDivElement | null>(null);
  const chartRef = useRef<uPlot | null>(null);
  const lineRef = useRef<HTMLDivElement | null>(null);
  const currentIndexRef = useRef(currentIndex);
  const previewStartRef = useRef(onPreviewStart);
  const previewFrameRef = useRef(onPreviewFrame);
  const previewEndRef = useRef(onPreviewEnd);
  const selectRef = useRef(onSelectIndex);
  const xRangeChangeRef = useRef(onXRangeChange);
  const seriesRef = useRef(series);
  const hoverRafRef = useRef<number | null>(null);
  const lastHoverIndexRef = useRef<number | null>(null);
  const previewSuppressedUntilLeaveRef = useRef(false);
  currentIndexRef.current = currentIndex;
  previewStartRef.current = onPreviewStart;
  previewFrameRef.current = onPreviewFrame;
  previewEndRef.current = onPreviewEnd;
  selectRef.current = onSelectIndex;
  xRangeChangeRef.current = onXRangeChange;
  seriesRef.current = series;

  const updateCurrentLine = () => {
    const chart = chartRef.current;
    const line = lineRef.current;
    const xValue = seriesRef.current.frameIndex[currentIndexRef.current];
    if (chart == null || line == null || xValue == null || !Number.isFinite(xValue)) {
      if (line != null) {
        line.style.display = "none";
      }
      return;
    }
    const pixelRatio = window.devicePixelRatio || 1;
    const plotLeft = chart.bbox.left / pixelRatio;
    const plotTop = chart.bbox.top / pixelRatio;
    const plotWidth = chart.bbox.width / pixelRatio;
    const lineLeft = plotLeft + chart.valToPos(xValue, "x");
    const inView = lineLeft >= plotLeft && lineLeft <= plotLeft + plotWidth;
    line.style.display = inView ? "block" : "none";
    line.style.left = `${lineLeft}px`;
    line.style.top = `${plotTop}px`;
    line.style.height = `${chart.bbox.height / pixelRatio}px`;
  };

  useEffect(() => {
    const host = hostRef.current;
    if (host == null || series.frameIndex.length === 0) {
      chartRef.current?.destroy();
      chartRef.current = null;
      return;
    }
    const data = [
      series.frameIndex,
      ...selectedItems.map((item) => item[valueKey]),
    ] as uPlot.AlignedData;
    const fitSize = (chart: uPlot) => {
      const width = Math.max(1, Math.floor(host.clientWidth));
      const height = Math.max(1, Math.floor(host.clientHeight));
      if (width < 2 || height < 2) {
        return;
      }
      if (chart.width === width && chart.height === height) {
        return;
      }
      chart.setSize({ width, height });
    };
    const options: uPlot.Options = {
      width: Math.max(2, Math.floor(host.clientWidth) || 2),
      height: Math.max(2, Math.floor(host.clientHeight) || 2),
      cursor: { drag: { setScale: false } },
      scales: {
        x: {
          time: false,
          range: xRange == null ? undefined : [xRange.min, xRange.max],
        },
      },
      axes: [
        { label: "frame", size: 44 },
        { label: unit, size: 52 },
      ],
      series: [
        {},
        ...selectedItems.map((item) => ({
          label:
            item.kind === "total"
              ? item.name
              : item.kind === "stage"
                ? item.name
                : `${item.stage}/${item.name}`,
          stroke: item.color,
          width: item.kind === "total" ? 2.8 : item.kind === "stage" ? 2.4 : 1.6,
          points: { show: false },
          spanGaps: false,
        })),
      ],
      legend: { show: false },
    };
    chartRef.current?.destroy();
    const chart = new uPlot(options, data, host);
    chartRef.current = chart;
    fitSize(chart);

    const indexFromClientX = (clientX: number): number => {
      const rect = chart.over.getBoundingClientRect();
      const frameValue = chart.posToVal(clientX - rect.left, "x");
      return nearestIndex(seriesRef.current.frameIndex, frameValue);
    };

    const publishPreviewIndex = (index: number) => {
      if (previewSuppressedUntilLeaveRef.current) {
        return;
      }
      if (lastHoverIndexRef.current === index) {
        return;
      }
      lastHoverIndexRef.current = index;
      previewFrameRef.current(index);
    };

    const handlePointerEnter = () => {
      previewSuppressedUntilLeaveRef.current = false;
      lastHoverIndexRef.current = null;
      previewStartRef.current();
    };

    const handlePointerMove = (event: MouseEvent) => {
      if (!chart.over.contains(event.target as Node)) {
        return;
      }
      if (previewSuppressedUntilLeaveRef.current) {
        return;
      }
      const clientX = event.clientX;
      if (hoverRafRef.current != null) {
        window.cancelAnimationFrame(hoverRafRef.current);
      }
      hoverRafRef.current = window.requestAnimationFrame(() => {
        hoverRafRef.current = null;
        publishPreviewIndex(indexFromClientX(clientX));
      });
    };

    const handlePointerLeave = () => {
      if (hoverRafRef.current != null) {
        window.cancelAnimationFrame(hoverRafRef.current);
        hoverRafRef.current = null;
      }
      lastHoverIndexRef.current = null;
      previewSuppressedUntilLeaveRef.current = false;
      previewEndRef.current();
    };

    const handleClick = (event: MouseEvent) => {
      if (!chart.over.contains(event.target as Node) || event.button !== 0) {
        return;
      }
      const index = indexFromClientX(event.clientX);
      previewSuppressedUntilLeaveRef.current = true;
      lastHoverIndexRef.current = index;
      selectRef.current(index);
    };
    const handleWheel = (event: WheelEvent) => {
      if (!chart.over.contains(event.target as Node)) {
        return;
      }
      const xs = seriesRef.current.frameIndex;
      if (xs.length === 0) {
        return;
      }
      event.preventDefault();
      const fullMin = xs[0];
      const fullMax = xs[xs.length - 1];
      const fullSpan = Math.max(1, fullMax - fullMin);
      const currentMin = chart.scales.x.min ?? fullMin;
      const currentMax = chart.scales.x.max ?? fullMax;
      const currentSpan = Math.max(1, currentMax - currentMin);
      const nextSpan = Math.min(
        fullSpan,
        Math.max(Math.max(2, fullSpan / 300), currentSpan * (event.deltaY < 0 ? 0.82 : 1.18)),
      );
      const rect = chart.over.getBoundingClientRect();
      const pointerValue = chart.posToVal(event.clientX - rect.left, "x");
      const ratio = (pointerValue - currentMin) / currentSpan;
      let nextMin = pointerValue - nextSpan * ratio;
      let nextMax = nextMin + nextSpan;
      if (nextMin < fullMin) {
        nextMin = fullMin;
        nextMax = fullMin + nextSpan;
      }
      if (nextMax > fullMax) {
        nextMax = fullMax;
        nextMin = fullMax - nextSpan;
      }
      xRangeChangeRef.current({ min: nextMin, max: nextMax });
    };

    chart.over.addEventListener("pointerenter", handlePointerEnter);
    chart.over.addEventListener("pointermove", handlePointerMove);
    chart.over.addEventListener("pointerleave", handlePointerLeave);
    chart.over.addEventListener("click", handleClick);
    chart.over.addEventListener("wheel", handleWheel, { passive: false });
    const onWindowResize = () => {
      fitSize(chart);
      updateCurrentLine();
    };
    const observer = new ResizeObserver(onWindowResize);
    observer.observe(host);
    window.addEventListener("resize", onWindowResize);
    const raf = window.requestAnimationFrame(onWindowResize);
    return () => {
      observer.disconnect();
      window.cancelAnimationFrame(raf);
      window.removeEventListener("resize", onWindowResize);
      chart.over.removeEventListener("pointerenter", handlePointerEnter);
      chart.over.removeEventListener("pointermove", handlePointerMove);
      chart.over.removeEventListener("pointerleave", handlePointerLeave);
      chart.over.removeEventListener("click", handleClick);
      chart.over.removeEventListener("wheel", handleWheel);
      if (hoverRafRef.current != null) {
        window.cancelAnimationFrame(hoverRafRef.current);
        hoverRafRef.current = null;
      }
      chart.destroy();
      if (chartRef.current === chart) {
        chartRef.current = null;
      }
    };
  }, [selectedItems, series, unit, valueKey, xRange]);

  useEffect(() => {
    updateCurrentLine();
  }, [currentIndex, selectedItems, xRange]);

  return (
    <section className="task-timing-chart">
      <div className="task-timing-chart-title">{title}</div>
      <div className="task-timing-chart-host" ref={hostRef}>
        <div className="risk-chart-current-line" ref={lineRef} />
      </div>
    </section>
  );
}

function groupedItems(series: TaskTimingSeries): Array<{
  stage: TaskTimingSeriesItem;
  children: TaskTimingSeriesItem[];
}> {
  const stages = series.items.filter((item) => item.kind === "stage");
  return stages.map((stage) => ({
    stage,
    children: series.items.filter((item) => item.parentId === stage.id),
  }));
}

function currentDurationMs(
  item: TaskTimingSeriesItem,
  index: number,
): number | null {
  const value = item.durationMs[index];
  return value != null && Number.isFinite(value) ? value : null;
}

function TaskTimingRow({
  checked,
  className,
  currentValueMs,
  item,
  onToggle,
  ranks,
}: {
  checked: boolean;
  className: string;
  currentValueMs: number | null;
  item: TaskTimingSeriesItem;
  onToggle: (id: string) => void;
  ranks: Map<string, TaskTimingRankRow>;
}): JSX.Element {
  const rank = ranks.get(item.id);
  return (
    <label className={`task-timing-row ${className}`}>
      <span className="task-timing-col-name">
        <input
          checked={checked}
          onChange={() => onToggle(item.id)}
          type="checkbox"
        />
        <span
          className="task-timing-swatch"
          style={{ background: item.color }}
        />
        <span className="task-timing-name" title={item.name}>
          {item.name}
        </span>
      </span>
      <span className="task-timing-col-stat current">
        {formatDurationMs(currentValueMs)}
      </span>
      <span
        className={
          isTopRank(rank?.avgRank ?? null)
            ? "task-timing-col-stat top5"
            : "task-timing-col-stat"
        }
      >
        {formatRankStat(rank?.avgRank ?? null, rank?.avgMs ?? null)}
      </span>
      <span
        className={
          isTopRank(rank?.maxRank ?? null)
            ? "task-timing-col-stat top5"
            : "task-timing-col-stat"
        }
      >
        {formatRankStat(rank?.maxRank ?? null, rank?.maxMs ?? null)}
      </span>
    </label>
  );
}

export function TaskTimingWindow(): JSX.Element {
  const [series, setSeries] = useState<TaskTimingSeries | null>(null);
  const [currentIndex, setCurrentIndex] = useState(0);
  const [sourceLabel, setSourceLabel] = useState("waiting for frames");
  const [selectedIds, setSelectedIds] = useState<string[]>([]);
  const [xRange, setXRange] = useState<PlotXRange | null>(null);
  const channelRef = useRef<BroadcastChannel | null>(null);

  useEffect(() => {
    let resizeTimer: number | null = null;
    const persistBounds = () => {
      patchTaskTimingWindowSettings(captureTaskTimingPopupBounds());
    };
    const onResize = () => {
      if (resizeTimer != null) {
        window.clearTimeout(resizeTimer);
      }
      resizeTimer = window.setTimeout(() => {
        resizeTimer = null;
        persistBounds();
      }, 200);
    };
    window.addEventListener("resize", onResize);
    window.addEventListener("beforeunload", persistBounds);
    window.setTimeout(persistBounds, 0);
    return () => {
      if (resizeTimer != null) {
        window.clearTimeout(resizeTimer);
      }
      window.removeEventListener("resize", onResize);
      window.removeEventListener("beforeunload", persistBounds);
      persistBounds();
    };
  }, []);

  useEffect(() => {
    const channel = createTaskTimingChannel();
    channelRef.current = channel;
    if (channel == null) {
      return;
    }
    const onMessage = (event: MessageEvent<TaskTimingChannelMessage>) => {
      const message = event.data;
      if (message == null || typeof message !== "object") {
        return;
      }
      if (message.type === "bootstrap") {
        setSeries(message.series);
        setCurrentIndex(message.currentIndex);
        setSourceLabel(message.sourceLabel);
        const available = message.series.items.map((item) => item.id);
        const stored = loadSelectedIds(available);
        setSelectedIds(
          stored.length > 0 ? stored : defaultSelectedTaskIds(message.series),
        );
        setXRange(null);
        return;
      }
      if (message.type === "state") {
        setCurrentIndex(message.currentIndex);
      }
    };
    channel.addEventListener("message", onMessage);
    channel.postMessage({ type: "request-bootstrap" } satisfies TaskTimingChannelMessage);
    document.title = "任务耗时";
    const onUnload = () => {
      channel.postMessage({ type: "closed" } satisfies TaskTimingChannelMessage);
    };
    window.addEventListener("beforeunload", onUnload);
    return () => {
      window.removeEventListener("beforeunload", onUnload);
      channel.removeEventListener("message", onMessage);
      channel.close();
      channelRef.current = null;
    };
  }, []);

  useEffect(() => {
    if (selectedIds.length > 0) {
      saveSelectedIds(selectedIds);
    }
  }, [selectedIds]);

  const selectedItems = useMemo(() => {
    if (series == null) {
      return [];
    }
    const selected = new Set(selectedIds);
    return series.items.filter((item) => selected.has(item.id));
  }, [selectedIds, series]);

  const groups = useMemo(
    () => (series == null ? [] : groupedItems(series)),
    [series],
  );
  const ranks = useMemo(
    () => (series == null ? new Map<string, TaskTimingRankRow>() : buildTaskTimingRanks(series)),
    [series],
  );

  const seek = (index: number) => {
    if (series == null) {
      return;
    }
    const nextIndex = Math.max(0, Math.min(series.frameIndex.length - 1, index));
    setCurrentIndex(nextIndex);
    channelRef.current?.postMessage({
      type: "seek",
      currentIndex: nextIndex,
    } satisfies TaskTimingChannelMessage);
  };

  const postPreviewStart = () => {
    channelRef.current?.postMessage({
      type: "preview-start",
    } satisfies TaskTimingChannelMessage);
  };

  const postPreviewFrame = (index: number) => {
    if (series == null) {
      return;
    }
    const nextIndex = Math.max(0, Math.min(series.frameIndex.length - 1, index));
    setCurrentIndex(nextIndex);
    channelRef.current?.postMessage({
      type: "preview",
      currentIndex: nextIndex,
    } satisfies TaskTimingChannelMessage);
  };

  const postPreviewEnd = () => {
    channelRef.current?.postMessage({
      type: "preview-end",
    } satisfies TaskTimingChannelMessage);
  };

  const toggleId = (id: string) => {
    setSelectedIds((current) =>
      current.includes(id)
        ? current.filter((value) => value !== id)
        : [...current, id],
    );
  };

  const selectIds = (ids: string[]) => {
    setSelectedIds(ids);
  };

  return (
    <main className="task-timing-window">
      <header className="task-timing-header">
        <div>
          <h1>任务耗时</h1>
          <div className="task-timing-source">{sourceLabel}</div>
        </div>
        <div className="task-timing-meta">
          {series == null
            ? "等待主窗口数据"
            : `${series.frameIndex.length} frames · 已选 ${selectedItems.length}`}
        </div>
      </header>
      {series == null ? (
        <div className="task-timing-empty">
          等待主可视化窗口推送数据。请在主窗口点击「曲线」。
        </div>
      ) : series.items.length === 0 ? (
        <div className="task-timing-empty">当前 log 没有 task_trace</div>
      ) : (
        <div className="task-timing-body">
          <aside className="task-timing-list">
            <div className="task-timing-list-actions">
              <button
                onClick={() => selectIds(series.items.map((item) => item.id))}
                type="button"
              >
                全选
              </button>
              <button
                onClick={() => selectIds(defaultSelectedTaskIds(series))}
                type="button"
              >
                仅阶段
              </button>
              <button onClick={() => selectIds([])} type="button">
                清空
              </button>
            </div>
            <div className="task-timing-table">
              <div className="task-timing-row head">
                <span className="task-timing-col-name">Task</span>
                <span className="task-timing-col-stat">当前值</span>
                <span className="task-timing-col-stat">平均耗时</span>
                <span className="task-timing-col-stat">最大耗时</span>
              </div>
              <div className="task-timing-list-scroll">
                {series.items
                  .filter((item) => item.kind === "total")
                  .map((item) => (
                    <TaskTimingRow
                      checked={selectedIds.includes(item.id)}
                      className="total"
                      currentValueMs={currentDurationMs(item, currentIndex)}
                      item={item}
                      key={item.id}
                      onToggle={toggleId}
                      ranks={ranks}
                    />
                  ))}
                {groups.map((group) => (
                  <div className="task-timing-group" key={group.stage.id}>
                    <TaskTimingRow
                      checked={selectedIds.includes(group.stage.id)}
                      className="stage"
                      currentValueMs={currentDurationMs(group.stage, currentIndex)}
                      item={group.stage}
                      onToggle={toggleId}
                      ranks={ranks}
                    />
                    {group.children.map((child) => (
                      <TaskTimingRow
                        checked={selectedIds.includes(child.id)}
                        className="child"
                        currentValueMs={currentDurationMs(child, currentIndex)}
                        item={child}
                        key={child.id}
                        onToggle={toggleId}
                        ranks={ranks}
                      />
                    ))}
                  </div>
                ))}
              </div>
            </div>
          </aside>
          <div className="task-timing-charts">
            <TaskTimingChart
              currentIndex={currentIndex}
              onPreviewStart={postPreviewStart}
              onPreviewFrame={postPreviewFrame}
              onPreviewEnd={postPreviewEnd}
              onSelectIndex={seek}
              onXRangeChange={setXRange}
              selectedItems={selectedItems}
              series={series}
              title="运行时间"
              unit="ms"
              valueKey="durationMs"
              xRange={xRange}
            />
            <TaskTimingChart
              currentIndex={currentIndex}
              onPreviewStart={postPreviewStart}
              onPreviewFrame={postPreviewFrame}
              onPreviewEnd={postPreviewEnd}
              onSelectIndex={seek}
              onXRangeChange={setXRange}
              selectedItems={selectedItems}
              series={series}
              title="占比"
              unit="%"
              valueKey="percent"
              xRange={xRange}
            />
          </div>
        </div>
      )}
    </main>
  );
}
