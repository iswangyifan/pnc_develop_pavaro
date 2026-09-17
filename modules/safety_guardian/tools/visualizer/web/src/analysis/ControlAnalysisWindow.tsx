import { ChangeEvent, useEffect, useMemo, useRef, useState } from "react";
import { FolderOpen } from "lucide-react";
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";

import { readDebugFiles } from "../data/debugLogLoader";
import {
  ControlAnalysisLayoutConfig,
  ControlAnalysisPlotView,
  ControlAnalysisSeries,
  CONTROL_ANALYSIS_MAX_COLS,
  CONTROL_ANALYSIS_MAX_ROWS,
  buildControlAnalysisPlotView,
  buildControlAnalysisSeries,
  controlAnalysisHasValues,
  emptyControlAnalysisSeries,
  formatControlFieldValue,
  groupControlAnalysisFields,
  resizeControlAnalysisLayout,
  toggleControlAnalysisPlotField,
} from "./controlAnalysis";
import {
  ControlAnalysisChannelMessage,
  createControlAnalysisChannel,
} from "./controlAnalysisChannel";
import {
  captureControlAnalysisPopupBounds,
  loadControlAnalysisWindowSettings,
  patchControlAnalysisWindowSettings,
} from "./controlAnalysisSettings";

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

interface ControlAnalysisChartProps {
  active: boolean;
  currentIndex: number;
  onActivate: () => void;
  onPreviewStart: () => void;
  onPreviewFrame: (index: number) => void;
  onPreviewEnd: () => void;
  onSelectIndex: (index: number) => void;
  onXRangeChange: (range: PlotXRange) => void;
  plot: ControlAnalysisPlotView;
  series: ControlAnalysisSeries;
  xRange: PlotXRange | null;
}

function ControlAnalysisChart({
  active,
  currentIndex,
  onActivate,
  onPreviewStart,
  onPreviewFrame,
  onPreviewEnd,
  onSelectIndex,
  onXRangeChange,
  plot,
  series,
  xRange,
}: ControlAnalysisChartProps): JSX.Element {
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
    if (host == null || series.frameIndex.length === 0 || plot.items.length === 0) {
      chartRef.current?.destroy();
      chartRef.current = null;
      return;
    }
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
    const data = [
      series.frameIndex,
      ...plot.items.map((item) => item.values),
    ] as uPlot.AlignedData;
    const categorical = plot.items.length > 0 && plot.items.every((item) => item.tickLabels != null);
    const tickLabels = categorical ? plot.items[0]?.tickLabels : undefined;
    const options: uPlot.Options = {
      width: Math.max(2, Math.floor(host.clientWidth) || 2),
      height: Math.max(2, Math.floor(host.clientHeight) || 2),
      cursor: { drag: { setScale: false } },
      scales: {
        x: {
          time: false,
          range: xRange == null ? undefined : [xRange.min, xRange.max],
        },
        y:
          tickLabels == null
            ? {}
            : {
                auto: false,
                range: (_u, dataMin, dataMax) => {
                  const min = Number.isFinite(dataMin) ? Math.floor(dataMin) : 0;
                  const max = Number.isFinite(dataMax) ? Math.ceil(dataMax) : 7;
                  return [min - 0.25, max + 0.25];
                },
              },
      },
      axes: [
        {
          label: "frame",
          size: 48,
          labelSize: 12,
          gap: 6,
          space: 28,
          incrs: [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000],
          stroke: "#475467",
          values: (_u, splits) =>
            splits.map((value) =>
              Number.isFinite(value) ? String(Math.round(value)) : "",
            ),
        },
        {
          label: plot.unit,
          size: tickLabels == null ? 48 : 78,
          labelSize: plot.unit.trim().length > 0 ? 12 : 0,
          gap: 6,
          space: 14,
          stroke: "#475467",
          values:
            tickLabels == null
              ? undefined
              : (_u, splits) =>
                  splits.map((value) => {
                    const key = Math.round(value);
                    if (Math.abs(value - key) > 1e-6) {
                      return "";
                    }
                    return tickLabels[key] ?? String(key);
                  }),
        },
      ],
      series: [
        {},
        ...plot.items.map((item) => ({
          label: item.label,
          stroke: item.color,
          width: 1.8,
          points: { show: false },
          spanGaps: false,
          paths: item.stepped === true ? uPlot.paths.stepped!({ align: 1 }) : undefined,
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
    if (host.parentElement != null) {
      observer.observe(host.parentElement);
    }
    window.addEventListener("resize", onWindowResize);
    const raf = window.requestAnimationFrame(() => {
      fitSize(chart);
      updateCurrentLine();
      window.requestAnimationFrame(onWindowResize);
    });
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
  }, [plot, series, xRange]);

  useEffect(() => {
    updateCurrentLine();
  }, [currentIndex, plot, xRange]);

  return (
    <section
      className={active ? "control-analysis-chart active" : "control-analysis-chart"}
      onMouseDown={onActivate}
    >
      <div className="control-analysis-chart-title">
        <strong>{plot.title}</strong>
        <span>{plot.unit.length > 0 ? plot.unit : `图 ${plot.index + 1}`}</span>
      </div>
      <div className="control-analysis-legend">
        {plot.items.length === 0 ? (
          <span className="control-analysis-legend-empty">点击此图，再在左侧多选变量</span>
        ) : (
          plot.items.map((item) => (
            <span key={item.id} style={{ color: item.color }}>
              {item.label} {formatControlFieldValue(item, item.values[currentIndex])}
            </span>
          ))
        )}
      </div>
      <div className="control-analysis-chart-host" ref={hostRef}>
        <div className="risk-chart-current-line" ref={lineRef} />
      </div>
    </section>
  );
}

export function ControlAnalysisWindow(): JSX.Element {
  const [series, setSeries] = useState<ControlAnalysisSeries | null>(null);
  const [currentIndex, setCurrentIndex] = useState(0);
  const [sourceLabel, setSourceLabel] = useState("等待加载");
  const [status, setStatus] = useState("");
  const [xRange, setXRange] = useState<PlotXRange | null>(null);
  const [layout, setLayout] = useState<ControlAnalysisLayoutConfig>(
    () => loadControlAnalysisWindowSettings().layout,
  );
  const [selectedPlotIndex, setSelectedPlotIndex] = useState(0);
  const usingLocalFolderRef = useRef(false);
  const channelRef = useRef<BroadcastChannel | null>(null);
  const fieldGroups = useMemo(() => groupControlAnalysisFields(), []);

  useEffect(() => {
    patchControlAnalysisWindowSettings({ layout });
  }, [layout]);

  useEffect(() => {
    if (selectedPlotIndex >= layout.plots.length) {
      setSelectedPlotIndex(0);
    }
  }, [layout.plots.length, selectedPlotIndex]);

  useEffect(() => {
    let resizeTimer: number | null = null;
    const persistBounds = () => {
      patchControlAnalysisWindowSettings(captureControlAnalysisPopupBounds());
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
    const channel = createControlAnalysisChannel();
    channelRef.current = channel;
    if (channel == null) {
      return;
    }
    const onMessage = (event: MessageEvent<ControlAnalysisChannelMessage>) => {
      const message = event.data;
      if (message == null || typeof message !== "object") {
        return;
      }
      if (message.type === "bootstrap") {
        if (usingLocalFolderRef.current) {
          return;
        }
        setSeries(message.series);
        setCurrentIndex(message.currentIndex);
        setSourceLabel(message.sourceLabel);
        setStatus("");
        setXRange(null);
        return;
      }
      if (message.type === "state") {
        if (usingLocalFolderRef.current) {
          return;
        }
        setCurrentIndex(message.currentIndex);
      }
    };
    channel.addEventListener("message", onMessage);
    channel.postMessage({
      type: "request-bootstrap",
    } satisfies ControlAnalysisChannelMessage);
    document.title = "控制分析";
    const onUnload = () => {
      channel.postMessage({ type: "closed" } satisfies ControlAnalysisChannelMessage);
    };
    window.addEventListener("beforeunload", onUnload);
    return () => {
      window.removeEventListener("beforeunload", onUnload);
      channel.removeEventListener("message", onMessage);
      channel.close();
      channelRef.current = null;
    };
  }, []);

  const displaySeries = series ?? emptyControlAnalysisSeries();
  const plotViews = useMemo(
    () =>
      layout.plots.map((_, index) =>
        buildControlAnalysisPlotView(displaySeries, layout, index),
      ),
    [displaySeries, layout],
  );
  const selectedFieldIds = new Set(
    layout.plots[selectedPlotIndex]?.fieldIds ?? [],
  );
  const valueById = useMemo(() => {
    return new Map(
      displaySeries.variables.map((item) => [item.id, item.values[currentIndex] ?? null]),
    );
  }, [currentIndex, displaySeries]);

  const seek = (index: number) => {
    if (series == null) {
      return;
    }
    const nextIndex = Math.max(0, Math.min(series.frameIndex.length - 1, index));
    setCurrentIndex(nextIndex);
    if (usingLocalFolderRef.current) {
      return;
    }
    channelRef.current?.postMessage({
      type: "seek",
      currentIndex: nextIndex,
    } satisfies ControlAnalysisChannelMessage);
  };

  const postPreviewStart = () => {
    if (usingLocalFolderRef.current) {
      return;
    }
    channelRef.current?.postMessage({
      type: "preview-start",
    } satisfies ControlAnalysisChannelMessage);
  };

  const postPreviewFrame = (index: number) => {
    if (series == null) {
      return;
    }
    const nextIndex = Math.max(0, Math.min(series.frameIndex.length - 1, index));
    setCurrentIndex(nextIndex);
    if (usingLocalFolderRef.current) {
      return;
    }
    channelRef.current?.postMessage({
      type: "preview",
      currentIndex: nextIndex,
    } satisfies ControlAnalysisChannelMessage);
  };

  const postPreviewEnd = () => {
    if (usingLocalFolderRef.current) {
      return;
    }
    channelRef.current?.postMessage({
      type: "preview-end",
    } satisfies ControlAnalysisChannelMessage);
  };

  const handleFolder = async (event: ChangeEvent<HTMLInputElement>) => {
    const selected = event.target.files;
    event.target.value = "";
    if (selected == null || selected.length === 0) {
      return;
    }
    try {
      const loaded = await readDebugFiles(Array.from(selected));
      const nextSeries = buildControlAnalysisSeries(loaded.frames);
      usingLocalFolderRef.current = true;
      setSeries(nextSeries);
      setCurrentIndex(0);
      setXRange(null);
      setSourceLabel(loaded.metadata.sourcePath);
      setStatus(
        loaded.frames.length === 0
          ? "文件夹里没有可解析的 log"
          : controlAnalysisHasValues(nextSeries)
            ? `${loaded.frames.length} frames`
            : `${loaded.frames.length} frames，未找到控制中间量`,
      );
    } catch (error) {
      setStatus(error instanceof Error ? error.message : String(error));
    }
  };

  const setRows = (value: number) => {
    setLayout((current) => resizeControlAnalysisLayout(current, value, current.cols));
  };

  const setCols = (value: number) => {
    setLayout((current) => resizeControlAnalysisLayout(current, current.rows, value));
  };

  const toggleField = (fieldId: string) => {
    setLayout((current) =>
      toggleControlAnalysisPlotField(current, selectedPlotIndex, fieldId),
    );
  };

  return (
    <main className="control-analysis-window">
      <header className="control-analysis-header">
        <div>
          <h1>控制分析</h1>
          <div className="control-analysis-source">{sourceLabel}</div>
        </div>
        <div className="control-analysis-header-actions">
          <label className="control-analysis-layout-field">
            行
            <input
              max={CONTROL_ANALYSIS_MAX_ROWS}
              min={1}
              onChange={(event) => setRows(Number(event.target.value))}
              type="number"
              value={layout.rows}
            />
          </label>
          <span className="control-analysis-layout-times">×</span>
          <label className="control-analysis-layout-field">
            列
            <input
              max={CONTROL_ANALYSIS_MAX_COLS}
              min={1}
              onChange={(event) => setCols(Number(event.target.value))}
              type="number"
              value={layout.cols}
            />
          </label>
          <label
            className="file-button"
            title="打开 log 文件夹：x86 优先 debug_frame jsonl；ARM 从 glog 抽取 SG_CONTROL"
          >
            <FolderOpen size={16} />
            <span>Load log folder</span>
            <input
              multiple
              onChange={(event) => void handleFolder(event)}
              type="file"
              {...{ webkitdirectory: "", directory: "" }}
            />
          </label>
          <div className="control-analysis-meta">
            {series == null
              ? "等待主窗口数据或加载 log 文件夹"
              : status.length > 0
                ? status
                : `${series.frameIndex.length} frames`}
          </div>
        </div>
      </header>
      <div className="control-analysis-workspace">
        <aside className="control-analysis-vars">
          <div className="control-analysis-vars-title">
            可绘制变量
            <span>图 {selectedPlotIndex + 1}</span>
          </div>
          <div className="control-analysis-vars-scroll">
            {fieldGroups.map((group) => (
              <div className="control-analysis-var-group" key={group.name}>
                <div className="control-analysis-var-group-title">{group.name}</div>
                {group.fields.map((field) => (
                  <label className="control-analysis-var-row" key={field.id}>
                    <input
                      checked={selectedFieldIds.has(field.id)}
                      onChange={() => toggleField(field.id)}
                      type="checkbox"
                    />
                    <span
                      className="control-analysis-swatch"
                      style={{ background: field.color }}
                    />
                    <span className="control-analysis-var-name" title={field.path}>
                      {field.label}
                    </span>
                    <span className="control-analysis-var-value">
                      {formatControlFieldValue(field, valueById.get(field.id) ?? null)}
                    </span>
                  </label>
                ))}
              </div>
            ))}
          </div>
        </aside>
        <div
          className="control-analysis-body"
          style={{
            gridTemplateColumns: `repeat(${layout.cols}, minmax(0, 1fr))`,
            gridTemplateRows: `repeat(${layout.rows}, minmax(0, 1fr))`,
          }}
        >
          {plotViews.map((plot) => (
            <ControlAnalysisChart
              active={plot.index === selectedPlotIndex}
              currentIndex={currentIndex}
              key={plot.index}
              onActivate={() => setSelectedPlotIndex(plot.index)}
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={seek}
              onXRangeChange={setXRange}
              plot={plot}
              series={displaySeries}
              xRange={xRange}
            />
          ))}
        </div>
      </div>
    </main>
  );
}
