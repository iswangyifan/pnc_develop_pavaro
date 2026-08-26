import {
  Download,
  Eye,
  EyeOff,
  ListTree,
  Plus,
  RotateCcw,
  Trash2,
  Upload,
  X,
} from "lucide-react";
import { ChangeEvent, useEffect, useRef, useState } from "react";
import uPlot from "uplot";

import { SafetyGuardianDebugFrame } from "../data/debugFrame";
import {
  CustomPlotConfig,
  CustomPlotDefinition,
  CustomPlotSeries,
  createCustomPlot,
  createCustomPlotSeries,
  defaultCustomPlotConfig,
  parseCustomPlotConfig,
  resolveCustomPlotValue,
  serializeCustomPlotConfig,
} from "./customPlotConfig";
import {
  CustomPlotFieldCatalog,
  CustomPlotFieldCatalogProgress,
  buildCustomPlotFieldCatalogAsync,
  commonCustomPlotFieldDescriptors,
} from "./customPlotFieldCatalog";
import { CustomPlotFieldPicker } from "./CustomPlotFieldPicker";
import { DebugFrameRawView } from "./DebugFrameRawView";

type CustomPlotPanelTab = "raw" | "plots";

interface PlotXRange {
  min: number;
  max: number;
}

interface CustomPlotChartProps {
  currentIndex: number;
  frames: SafetyGuardianDebugFrame[];
  onSelectFrame: (index: number) => void;
  onXRangeChange: (range: PlotXRange) => void;
  plot: CustomPlotDefinition;
  xRange: PlotXRange | null;
}

function fullFrameRange(frames: SafetyGuardianDebugFrame[]): PlotXRange | null {
  const first = frames[0]?.frame_index;
  const last = frames[frames.length - 1]?.frame_index;
  if (first == null || last == null || !Number.isFinite(first) || !Number.isFinite(last)) {
    return null;
  }
  return first === last ? { min: first - 1, max: last + 1 } : { min: first, max: last };
}

function nearestFrameIndex(frames: SafetyGuardianDebugFrame[], frameValue: number): number {
  let nearestIndex = 0;
  let nearestDistance = Number.POSITIVE_INFINITY;
  frames.forEach((frame, index) => {
    const distance = Math.abs(frame.frame_index - frameValue);
    if (distance < nearestDistance) {
      nearestDistance = distance;
      nearestIndex = index;
    }
  });
  return nearestIndex;
}

function CustomPlotChart({
  currentIndex,
  frames,
  onSelectFrame,
  onXRangeChange,
  plot,
  xRange,
}: CustomPlotChartProps): JSX.Element {
  const hostRef = useRef<HTMLDivElement | null>(null);
  const chartRef = useRef<uPlot | null>(null);
  const currentLineRef = useRef<HTMLDivElement | null>(null);
  const currentIndexRef = useRef(currentIndex);
  const framesRef = useRef(frames);
  const selectFrameRef = useRef(onSelectFrame);
  const xRangeChangeRef = useRef(onXRangeChange);
  currentIndexRef.current = currentIndex;
  framesRef.current = frames;
  selectFrameRef.current = onSelectFrame;
  xRangeChangeRef.current = onXRangeChange;

  const updateCurrentLine = () => {
    const chart = chartRef.current;
    const line = currentLineRef.current;
    const frame = framesRef.current[currentIndexRef.current];
    if (chart == null || line == null || frame == null) {
      if (line != null) {
        line.style.display = "none";
      }
      return;
    }
    const pixelRatio = window.devicePixelRatio || 1;
    const plotLeft = chart.bbox.left / pixelRatio;
    const plotTop = chart.bbox.top / pixelRatio;
    const plotWidth = chart.bbox.width / pixelRatio;
    const lineLeft = plotLeft + chart.valToPos(frame.frame_index, "x");
    const inView = lineLeft >= plotLeft && lineLeft <= plotLeft + plotWidth;
    line.style.display = inView ? "block" : "none";
    line.style.left = `${lineLeft}px`;
    line.style.top = `${plotTop}px`;
    line.style.height = `${chart.bbox.height / pixelRatio}px`;
  };

  useEffect(() => {
    const host = hostRef.current;
    if (host == null || frames.length === 0) {
      chartRef.current?.destroy();
      chartRef.current = null;
      return;
    }
    const visibleSeries = plot.series.filter(
      (series) => series.visible && series.path.trim().length > 0,
    );
    const data = [
      frames.map((frame) => frame.frame_index),
      ...visibleSeries.map((series) =>
        frames.map((frame) => resolveCustomPlotValue(frame, series.path)),
      ),
    ] as uPlot.AlignedData;
    const manualRange =
      plot.yAxisMode === "manual" &&
      plot.yMin != null &&
      plot.yMax != null &&
      plot.yMin < plot.yMax
        ? [plot.yMin, plot.yMax] as [number, number]
        : undefined;
    const options: uPlot.Options = {
      width: Math.max(320, host.clientWidth),
      height: 190,
      cursor: { drag: { setScale: false } },
      scales: {
        x: { time: false, range: xRange == null ? undefined : [xRange.min, xRange.max] },
        y: { auto: manualRange == null, range: manualRange },
      },
      axes: [
        { label: "frame", size: 44 },
        { label: "value", size: 48 },
      ],
      series: [
        {},
        ...visibleSeries.map((series) => ({
          label: series.label.trim().length > 0 ? series.label : series.path,
          scale: "y",
          stroke: series.color,
          width: 2,
          points: { show: false },
          spanGaps: false,
        })),
      ],
    };
    chartRef.current?.destroy();
    const chart = new uPlot(options, data, host);
    chartRef.current = chart;

    const handleClick = (event: MouseEvent) => {
      if (!chart.over.contains(event.target as Node)) {
        return;
      }
      const rect = chart.over.getBoundingClientRect();
      const frameValue = chart.posToVal(event.clientX - rect.left, "x");
      selectFrameRef.current(nearestFrameIndex(framesRef.current, frameValue));
    };
    const handleWheel = (event: WheelEvent) => {
      if (!chart.over.contains(event.target as Node)) {
        return;
      }
      const fullRange = fullFrameRange(framesRef.current);
      if (fullRange == null) {
        return;
      }
      event.preventDefault();
      const currentMin = chart.scales.x.min ?? fullRange.min;
      const currentMax = chart.scales.x.max ?? fullRange.max;
      const fullSpan = fullRange.max - fullRange.min;
      const currentSpan = Math.max(0.001, currentMax - currentMin);
      const nextSpan = Math.min(
        fullSpan,
        Math.max(Math.max(2, fullSpan / 300), currentSpan * (event.deltaY < 0 ? 0.82 : 1.18)),
      );
      const rect = chart.over.getBoundingClientRect();
      const pointerValue = chart.posToVal(event.clientX - rect.left, "x");
      const anchor = Math.max(0, Math.min(1, (pointerValue - currentMin) / currentSpan));
      let nextMin = pointerValue - anchor * nextSpan;
      let nextMax = nextMin + nextSpan;
      if (nextMin < fullRange.min) {
        nextMin = fullRange.min;
        nextMax = nextMin + nextSpan;
      }
      if (nextMax > fullRange.max) {
        nextMax = fullRange.max;
        nextMin = nextMax - nextSpan;
      }
      xRangeChangeRef.current({ min: nextMin, max: nextMax });
    };
    chart.over.addEventListener("click", handleClick);
    chart.over.addEventListener("wheel", handleWheel, { passive: false });

    const resizeObserver = new ResizeObserver(() => {
      chart.setSize({ width: Math.max(320, host.clientWidth), height: 190 });
      updateCurrentLine();
    });
    resizeObserver.observe(host);
    window.requestAnimationFrame(updateCurrentLine);
    return () => {
      resizeObserver.disconnect();
      chart.over.removeEventListener("click", handleClick);
      chart.over.removeEventListener("wheel", handleWheel);
      chart.destroy();
      if (chartRef.current === chart) {
        chartRef.current = null;
      }
    };
  }, [frames, plot, xRange]);

  useEffect(() => {
    updateCurrentLine();
  }, [currentIndex, frames, xRange]);

  if (frames.length === 0) {
    return <div className="custom-plot-empty">Load a debug JSONL to draw curves.</div>;
  }
  if (!plot.series.some((series) => series.visible && series.path.trim().length > 0)) {
    return <div className="custom-plot-empty">Add or enable a series.</div>;
  }
  return (
    <div className="custom-plot-chart" ref={hostRef}>
      <div className="custom-plot-current-line" ref={currentLineRef} />
    </div>
  );
}

interface Props {
  currentIndex: number;
  frames: SafetyGuardianDebugFrame[];
  onClose: () => void;
  onSelectFrame: (index: number) => void;
}

export function CustomPlotPanel({
  currentIndex,
  frames,
  onClose,
  onSelectFrame,
}: Props): JSX.Element {
  const [config, setConfig] = useState<CustomPlotConfig>(() => defaultCustomPlotConfig());
  const [activeTab, setActiveTab] = useState<CustomPlotPanelTab>("plots");
  const [status, setStatus] = useState("");
  const [xRange, setXRange] = useState<PlotXRange | null>(null);
  const [fieldCatalog, setFieldCatalog] = useState<CustomPlotFieldCatalog | null>(null);
  const [fieldCatalogProgress, setFieldCatalogProgress] =
    useState<CustomPlotFieldCatalogProgress>({ processedFrames: 0, totalFrames: frames.length });
  const [fieldPickerTarget, setFieldPickerTarget] = useState<{
    plotId: string;
    seriesId: string;
    path: string;
  } | null>(null);
  const importInputRef = useRef<HTMLInputElement | null>(null);

  useEffect(() => {
    setXRange(null);
  }, [frames]);

  useEffect(() => {
    const controller = new AbortController();
    setFieldCatalog(null);
    setFieldCatalogProgress({ processedFrames: 0, totalFrames: frames.length });
    void buildCustomPlotFieldCatalogAsync(
      frames,
      setFieldCatalogProgress,
      controller.signal,
    ).then(setFieldCatalog).catch((error: unknown) => {
      if (!(error instanceof DOMException && error.name === "AbortError")) {
        setStatus(error instanceof Error ? `Field indexing failed: ${error.message}` : "Field indexing failed");
      }
    });
    return () => controller.abort();
  }, [frames]);

  const updatePlot = (
    plotId: string,
    update: (plot: CustomPlotDefinition) => CustomPlotDefinition,
  ) => {
    setConfig((previous) => ({
      ...previous,
      plots: previous.plots.map((plot) => (plot.id === plotId ? update(plot) : plot)),
    }));
  };

  const updateSeries = (
    plotId: string,
    seriesId: string,
    update: (series: CustomPlotSeries) => CustomPlotSeries,
  ) => {
    updatePlot(plotId, (plot) => ({
      ...plot,
      series: plot.series.map((series) =>
        series.id === seriesId ? update(series) : series,
      ),
    }));
  };

  const exportConfig = () => {
    const blob = new Blob([serializeCustomPlotConfig(config)], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const anchor = document.createElement("a");
    anchor.href = url;
    anchor.download = "safety_guardian_plot_config.json";
    anchor.click();
    URL.revokeObjectURL(url);
    setStatus("Configuration exported");
  };

  const importConfig = async (event: ChangeEvent<HTMLInputElement>) => {
    const file = event.target.files?.[0];
    event.target.value = "";
    if (file == null) {
      return;
    }
    try {
      const parsed = parseCustomPlotConfig(JSON.parse(await file.text()) as unknown);
      setConfig(parsed);
      setXRange(null);
      setFieldPickerTarget(null);
      setStatus(`Imported ${parsed.plots.length} plots`);
    } catch (error) {
      setStatus(error instanceof Error ? `Import failed: ${error.message}` : "Import failed");
    }
  };

  return (
    <aside className="custom-plots-panel">
      <div className="custom-plots-header">
        <strong>自定义曲线绘图</strong>
        <div className="custom-plots-header-actions">
          <button
            onClick={() =>
              setConfig((previous) => ({
                ...previous,
                plots: [...previous.plots, createCustomPlot()],
              }))
            }
            title="add plot"
            type="button"
          >
            <Plus size={16} />
          </button>
          <button onClick={() => importInputRef.current?.click()} title="import plot config" type="button">
            <Upload size={16} />
          </button>
          <button onClick={exportConfig} title="export plot config" type="button">
            <Download size={16} />
          </button>
          <button onClick={() => setXRange(null)} title="reset plot zoom" type="button">
            <RotateCcw size={16} />
          </button>
          <button onClick={onClose} title="close custom plots" type="button">
            <X size={16} />
          </button>
          <input
            accept="application/json,.json"
            className="custom-plot-file-input"
            onChange={(event) => void importConfig(event)}
            ref={importInputRef}
            type="file"
          />
        </div>
      </div>
      <div className="custom-plots-tabs" role="tablist" aria-label="custom plot panel tabs">
        <button
          aria-selected={activeTab === "raw"}
          className={activeTab === "raw" ? "custom-plots-tab active" : "custom-plots-tab"}
          onClick={() => setActiveTab("raw")}
          role="tab"
          type="button"
        >
          Raw Frame
        </button>
        <button
          aria-selected={activeTab === "plots"}
          className={activeTab === "plots" ? "custom-plots-tab active" : "custom-plots-tab"}
          onClick={() => setActiveTab("plots")}
          role="tab"
          type="button"
        >
          曲线
        </button>
      </div>
      {status.length === 0 ? null : <div className="custom-plot-status">{status}</div>}
      <div
        className="custom-plots-tab-panel"
        hidden={activeTab !== "raw"}
      >
        <DebugFrameRawView frame={frames[currentIndex] ?? null} />
      </div>
      {activeTab === "plots" ? (
        fieldPickerTarget == null ? (
        <div className="custom-plots-list">
        {config.plots.length === 0 ? (
          <div className="custom-plot-empty">No plots configured.</div>
        ) : null}
        {config.plots.map((plot) => (
          <section className="custom-plot-card" key={plot.id}>
            <div className="custom-plot-title-row">
              <input
                aria-label="plot title"
                onChange={(event) =>
                  updatePlot(plot.id, (current) => ({ ...current, title: event.target.value }))
                }
                value={plot.title}
              />
              <button
                onClick={() =>
                  setConfig((previous) => ({
                    ...previous,
                    plots: previous.plots.filter((item) => item.id !== plot.id),
                  }))
                }
                title="delete plot"
                type="button"
              >
                <Trash2 size={15} />
              </button>
            </div>
            <div className="custom-plot-axis-row">
              <label>
                Y axis
                <select
                  onChange={(event) =>
                    updatePlot(plot.id, (current) => ({
                      ...current,
                      yAxisMode: event.target.value as "auto" | "manual",
                      yMin: event.target.value === "manual" ? current.yMin ?? -10 : current.yMin,
                      yMax: event.target.value === "manual" ? current.yMax ?? 10 : current.yMax,
                    }))
                  }
                  value={plot.yAxisMode}
                >
                  <option value="auto">Auto</option>
                  <option value="manual">Manual</option>
                </select>
              </label>
              {plot.yAxisMode === "manual" ? (
                <>
                  <input
                    aria-label="Y minimum"
                    onChange={(event) =>
                      updatePlot(plot.id, (current) => ({
                        ...current,
                        yMin: event.target.value === "" ? null : Number(event.target.value),
                      }))
                    }
                    placeholder="min"
                    type="number"
                    value={plot.yMin ?? ""}
                  />
                  <input
                    aria-label="Y maximum"
                    onChange={(event) =>
                      updatePlot(plot.id, (current) => ({
                        ...current,
                        yMax: event.target.value === "" ? null : Number(event.target.value),
                      }))
                    }
                    placeholder="max"
                    type="number"
                    value={plot.yMax ?? ""}
                  />
                </>
              ) : null}
            </div>
            <div className="custom-plot-series-list">
              {plot.series.map((series) => (
                <div className="custom-plot-series" key={series.id}>
                  <input
                    aria-label="series color"
                    className="custom-plot-color"
                    onChange={(event) =>
                      updateSeries(plot.id, series.id, (current) => ({
                        ...current,
                        color: event.target.value,
                      }))
                    }
                    type="color"
                    value={series.color}
                  />
                  <div className="custom-plot-series-fields">
                    <div className="custom-plot-path-row">
                      <input
                        aria-label="series path"
                        onChange={(event) =>
                          updateSeries(plot.id, series.id, (current) => ({
                            ...current,
                            path: event.target.value,
                          }))
                        }
                        placeholder="frame field path"
                        value={series.path}
                      />
                      <button
                        onClick={() => setFieldPickerTarget({
                          plotId: plot.id,
                          seriesId: series.id,
                          path: series.path,
                        })}
                        title="按 Frame 结构选择字段"
                        type="button"
                      >
                        <ListTree size={15} />
                      </button>
                    </div>
                    <input
                      aria-label="series label"
                      onChange={(event) =>
                        updateSeries(plot.id, series.id, (current) => ({
                          ...current,
                          label: event.target.value,
                        }))
                      }
                      placeholder="label"
                      value={series.label}
                    />
                  </div>
                  <button
                    onClick={() =>
                      updateSeries(plot.id, series.id, (current) => ({
                        ...current,
                        visible: !current.visible,
                      }))
                    }
                    title={series.visible ? "hide series" : "show series"}
                    type="button"
                  >
                    {series.visible ? <Eye size={15} /> : <EyeOff size={15} />}
                  </button>
                  <button
                    onClick={() =>
                      updatePlot(plot.id, (current) => ({
                        ...current,
                        series: current.series.filter((item) => item.id !== series.id),
                      }))
                    }
                    title="delete series"
                    type="button"
                  >
                    <Trash2 size={15} />
                  </button>
                </div>
              ))}
            </div>
            <button
              className="custom-plot-add-series"
              onClick={() =>
                updatePlot(plot.id, (current) => ({
                  ...current,
                  series: [...current.series, createCustomPlotSeries()],
                }))
              }
              type="button"
            >
              <Plus size={14} />
              <span>Add series</span>
            </button>
            <CustomPlotChart
              currentIndex={currentIndex}
              frames={frames}
              onSelectFrame={onSelectFrame}
              onXRangeChange={setXRange}
              plot={plot}
              xRange={xRange}
            />
          </section>
        ))}
        </div>
        ) : (
        <CustomPlotFieldPicker
          activePath={fieldPickerTarget.path}
          fields={fieldCatalog?.fields ?? commonCustomPlotFieldDescriptors(frames.length)}
          indexing={fieldCatalog == null}
          onCancel={() => setFieldPickerTarget(null)}
          onSelect={(field, path) => {
            updateSeries(
              fieldPickerTarget.plotId,
              fieldPickerTarget.seriesId,
              (series) => ({
                ...series,
                path,
                label: field.label,
              }),
            );
            setFieldPickerTarget(null);
          }}
          progress={fieldCatalogProgress}
        />
        )
      ) : null}
    </aside>
  );
}
