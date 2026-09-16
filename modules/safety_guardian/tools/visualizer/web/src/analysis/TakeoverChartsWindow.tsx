import { useEffect, useMemo, useRef, useState } from "react";
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";

import {
  TakeoverEvent,
  TakeoverSeries,
  HNP_STATUS_LABELS,
} from "./takeoverAnalysis";
import {
  TakeoverChannelMessage,
  createTakeoverChannel,
} from "./takeoverChannel";
import {
  captureTakeoverPopupBounds,
  loadTakeoverWindowSettings,
  patchTakeoverWindowSettings,
} from "./takeoverSettings";
import {
  loadEgoKinematicPredictSettings,
  patchEgoKinematicPredictSettings,
} from "./egoKinematicPredictSettings";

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

function nullableToGap(values: Array<number | null>): Array<number | null> {
  return values.map((value) => (value == null || !Number.isFinite(value) ? null : value));
}

function formatChartValue(
  value: number | null | undefined,
  yTickLabels?: Record<number, string>,
  digits = 2,
): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  if (yTickLabels != null) {
    const key = Math.round(value);
    return yTickLabels[key] ?? String(key);
  }
  if (Number.isInteger(value)) {
    return String(value);
  }
  return value.toFixed(digits);
}

interface ChartHostProps {
  currentIndex: number;
  events: TakeoverEvent[];
  label: string;
  /** Source msg + field shown to the right of the title. */
  source: string;
  onPreviewStart: () => void;
  onPreviewFrame: (index: number) => void;
  onPreviewEnd: () => void;
  onSelectIndex: (index: number) => void;
  series: TakeoverSeries;
  values: Array<number | null>;
  unit: string;
  color: string;
  /** Optional second series drawn on the same axes. */
  secondaryValues?: Array<number | null>;
  secondaryColor?: string;
  secondaryLabel?: string;
  /** Draw as step series (useful for enum-like HNP status). */
  stepped?: boolean;
  /** Optional categorical Y tick labels keyed by numeric value. */
  yTickLabels?: Record<number, string>;
  yAxisSize?: number;
  valueDigits?: number;
  /** Locked visible X range in relative seconds; null = auto full span. */
  xRange: { min: number; max: number } | null;
  /** CSS grid area, e.g. "1 / 1 / 2 / 2". */
  gridArea: string;
}

function SeriesChart({
  currentIndex,
  events,
  label,
  source,
  onPreviewStart,
  onPreviewFrame,
  onPreviewEnd,
  onSelectIndex,
  series,
  values,
  unit,
  color,
  secondaryValues,
  secondaryColor = "#ea580c",
  secondaryLabel = "request",
  stepped = false,
  yTickLabels,
  yAxisSize = 72,
  valueDigits = 2,
  xRange,
  gridArea,
}: ChartHostProps): JSX.Element {
  const hostRef = useRef<HTMLDivElement | null>(null);
  const chartRef = useRef<uPlot | null>(null);
  const lineRef = useRef<HTMLDivElement | null>(null);
  const valueBadgeRef = useRef<HTMLDivElement | null>(null);
  const currentIndexRef = useRef(currentIndex);
  const previewStartRef = useRef(onPreviewStart);
  const previewFrameRef = useRef(onPreviewFrame);
  const previewEndRef = useRef(onPreviewEnd);
  const selectRef = useRef(onSelectIndex);
  const seriesRef = useRef(series);
  const valuesRef = useRef(values);
  const secondaryValuesRef = useRef(secondaryValues);
  const hoverRafRef = useRef<number | null>(null);
  const lastHoverIndexRef = useRef<number | null>(null);
  const previewSuppressedUntilLeaveRef = useRef(false);
  const hasSecondary =
    secondaryValues != null && secondaryValues.length === values.length;
  currentIndexRef.current = currentIndex;
  previewStartRef.current = onPreviewStart;
  previewFrameRef.current = onPreviewFrame;
  previewEndRef.current = onPreviewEnd;
  selectRef.current = onSelectIndex;
  seriesRef.current = series;
  valuesRef.current = values;
  secondaryValuesRef.current = secondaryValues;

  const xValues = series.relativeTimeSec;

  const updateCursor = () => {
    const chart = chartRef.current;
    const line = lineRef.current;
    const badge = valueBadgeRef.current;
    if (chart == null || line == null || xValues.length === 0) {
      if (line != null) {
        line.style.display = "none";
      }
      if (badge != null) {
        badge.style.display = "none";
      }
      return;
    }
    const timeValue = xValues[currentIndexRef.current];
    if (timeValue == null || !Number.isFinite(timeValue)) {
      line.style.display = "none";
      if (badge != null) {
        badge.style.display = "none";
      }
      return;
    }
    const pixelRatio = window.devicePixelRatio || 1;
    const plotLeft = chart.bbox.left / pixelRatio;
    const plotTop = chart.bbox.top / pixelRatio;
    const plotWidth = chart.bbox.width / pixelRatio;
    const plotHeight = chart.bbox.height / pixelRatio;
    const lineLeft = plotLeft + chart.valToPos(timeValue, "x");
    const inView = lineLeft >= plotLeft && lineLeft <= plotLeft + plotWidth;
    line.style.display = inView ? "block" : "none";
    line.style.left = `${lineLeft}px`;
    line.style.top = `${plotTop}px`;
    line.style.height = `${plotHeight}px`;

    if (badge != null) {
      const rawValue = valuesRef.current[currentIndexRef.current];
      const secondaryRaw =
        hasSecondary && secondaryValuesRef.current != null
          ? secondaryValuesRef.current[currentIndexRef.current]
          : null;
      const primaryText = formatChartValue(rawValue, yTickLabels, valueDigits);
      const secondaryText = formatChartValue(
        secondaryRaw,
        yTickLabels,
        valueDigits,
      );
      const hasPrimary = rawValue != null && Number.isFinite(rawValue);
      const hasSecondaryValue =
        secondaryRaw != null && Number.isFinite(secondaryRaw);
      if (!inView || (!hasPrimary && !hasSecondaryValue)) {
        badge.style.display = "none";
      } else {
        const badgeValue = hasPrimary
          ? rawValue
          : (secondaryRaw as number);
        const valueTop = plotTop + chart.valToPos(badgeValue, "y");
        badge.style.display = "block";
        badge.style.left = `${Math.min(lineLeft + 8, plotLeft + plotWidth - 8)}px`;
        badge.style.top = `${Math.max(plotTop + 4, Math.min(valueTop - 10, plotTop + plotHeight - 22))}px`;
        badge.textContent = hasSecondary
          ? `${primaryText} / ${secondaryText}`
          : primaryText;
      }
    }
  };

  useEffect(() => {
    const host = hostRef.current;
    if (host == null || xValues.length === 0) {
      chartRef.current?.destroy();
      chartRef.current = null;
      return;
    }

    const t0 = series.timestampSec[0];
    const takeoverMarks = events.map((event) =>
      Number.isFinite(t0) && Number.isFinite(event.startTimestampSec)
        ? event.startTimestampSec - t0
        : Number.NaN,
    );
    const data = (
      hasSecondary && secondaryValues != null
        ? [xValues, nullableToGap(values), nullableToGap(secondaryValues)]
        : [xValues, nullableToGap(values)]
    ) as uPlot.AlignedData;

    const plotSeries: uPlot.Series[] = [
      {},
      {
        label,
        stroke: color,
        width: 2,
        points: { show: false },
        spanGaps: false,
        paths: stepped ? uPlot.paths.stepped!({ align: 1 }) : undefined,
      },
    ];
    if (hasSecondary) {
      plotSeries.push({
        label: secondaryLabel,
        stroke: secondaryColor,
        width: 2,
        points: { show: false },
        spanGaps: false,
      });
    }

    const options: uPlot.Options = {
      width: Math.max(360, host.clientWidth),
      height: 170,
      legend: { show: false },
      cursor: { drag: { setScale: false } },
      scales: {
        x: {
          time: false,
          range:
            xRange == null
              ? undefined
              : (_u, _min, _max) => [xRange.min, xRange.max] as [number, number],
        },
        y:
          yTickLabels == null
            ? {}
            : {
                auto: false,
                range: (_u, dataMin, dataMax) => {
                  const min = Number.isFinite(dataMin) ? Math.floor(dataMin) : 0;
                  const max = Number.isFinite(dataMax) ? Math.ceil(dataMax) : 7;
                  return [min - 0.2, max + 0.2];
                },
              },
      },
      axes: [
        {
          label: "time (s)",
          size: 44,
          labelSize: 16,
          gap: 4,
          values: (_u, splits) =>
            splits.map((value) =>
              Number.isFinite(value) ? value.toFixed(1) : "",
            ),
        },
        {
          label: unit,
          size: yAxisSize,
          labelSize: unit.trim().length > 0 ? 18 : 0,
          gap: 8,
          space: 10,
          values:
            yTickLabels == null
              ? undefined
              : (_u, splits) =>
                  splits.map((value) => {
                    const key = Math.round(value);
                    if (Math.abs(value - key) > 1e-6) {
                      return "";
                    }
                    return yTickLabels[key] ?? String(key);
                  }),
        },
      ],
      series: plotSeries,
      hooks: {
        draw: [
          (chart) => {
            const ctx = chart.ctx;
            const pixelRatio = window.devicePixelRatio || 1;
            const top = chart.bbox.top;
            const height = chart.bbox.height;
            takeoverMarks.forEach((timeValue) => {
              if (!Number.isFinite(timeValue)) {
                return;
              }
              const x = chart.valToPos(timeValue, "x", true);
              ctx.save();
              ctx.strokeStyle = "rgba(220, 38, 38, 0.85)";
              ctx.lineWidth = 1.5 * pixelRatio;
              ctx.setLineDash([4 * pixelRatio, 3 * pixelRatio]);
              ctx.beginPath();
              ctx.moveTo(x, top);
              ctx.lineTo(x, top + height);
              ctx.stroke();
              ctx.restore();
            });
          },
        ],
      },
    };

    chartRef.current?.destroy();
    const chart = new uPlot(options, data, host);
    chartRef.current = chart;

    const indexFromClientX = (clientX: number): number => {
      const rect = chart.over.getBoundingClientRect();
      const timeValue = chart.posToVal(clientX - rect.left, "x");
      return nearestIndex(seriesRef.current.relativeTimeSec, timeValue);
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

    chart.over.addEventListener("pointerenter", handlePointerEnter);
    chart.over.addEventListener("pointermove", handlePointerMove);
    chart.over.addEventListener("pointerleave", handlePointerLeave);
    chart.over.addEventListener("click", handleClick);

    const observer = new ResizeObserver(() => {
      if (hostRef.current == null || chartRef.current == null) {
        return;
      }
      chartRef.current.setSize({
        width: Math.max(360, hostRef.current.clientWidth),
        height: 170,
      });
      updateCursor();
    });
    observer.observe(host);
    updateCursor();

    return () => {
      observer.disconnect();
      chart.over.removeEventListener("pointerenter", handlePointerEnter);
      chart.over.removeEventListener("pointermove", handlePointerMove);
      chart.over.removeEventListener("pointerleave", handlePointerLeave);
      chart.over.removeEventListener("click", handleClick);
      if (hoverRafRef.current != null) {
        window.cancelAnimationFrame(hoverRafRef.current);
        hoverRafRef.current = null;
      }
      chart.destroy();
      chartRef.current = null;
    };
  }, [
    color,
    events,
    hasSecondary,
    label,
    secondaryColor,
    secondaryLabel,
    secondaryValues,
    series.relativeTimeSec,
    series.timestampSec,
    stepped,
    unit,
    values,
    xRange,
    xValues,
    yAxisSize,
    yTickLabels,
  ]);

  useEffect(() => {
    updateCursor();
  }, [currentIndex, xValues, values, secondaryValues, yTickLabels, valueDigits]);

  return (
    <section className="takeover-chart-card" style={{ gridArea }}>
      <header>
        <div className="takeover-chart-title">
          <strong>{label}</strong>
          <span className="takeover-chart-source" title={source}>
            {source}
          </span>
        </div>
        {hasSecondary ? (
          <div className="takeover-chart-legend">
            <span style={{ color }}>
              <i className="takeover-chart-legend-swatch" style={{ background: color }} />
              实际加速度
            </span>
            <span style={{ color: secondaryColor }}>
              <i
                className="takeover-chart-legend-swatch"
                style={{ background: secondaryColor }}
              />
              {secondaryLabel}
            </span>
          </div>
        ) : null}
      </header>
      <div className="takeover-chart-host" ref={hostRef}>
        <div className="takeover-chart-cursor" ref={lineRef} />
        <div className="takeover-chart-badge" ref={valueBadgeRef} style={{ color }} />
      </div>
    </section>
  );
}

export function TakeoverChartsWindow(): JSX.Element {
  const [series, setSeries] = useState<TakeoverSeries | null>(null);
  const [events, setEvents] = useState<TakeoverEvent[]>([]);
  const [currentIndex, setCurrentIndex] = useState(0);
  const [selectedEventId, setSelectedEventId] = useState<string | null>(null);
  const [timeView, setTimeView] = useState<"all" | "event">("all");
  const [beforeSec, setBeforeSec] = useState(
    () => loadTakeoverWindowSettings().beforeSec,
  );
  const [afterSec, setAfterSec] = useState(
    () => loadTakeoverWindowSettings().afterSec,
  );
  const [showFutureEgoPath, setShowFutureEgoPath] = useState(
    () => loadTakeoverWindowSettings().showFutureEgoPath,
  );
  const [futureEgoPathSec, setFutureEgoPathSec] = useState(
    () => loadTakeoverWindowSettings().futureEgoPathSec,
  );
  const [showKinematicPredict, setShowKinematicPredict] = useState(
    () => loadEgoKinematicPredictSettings().enabled,
  );
  const [kinematicPredictSec, setKinematicPredictSec] = useState(
    () => loadEgoKinematicPredictSettings().horizonSec,
  );
  const channelRef = useRef<BroadcastChannel | null>(null);

  useEffect(() => {
    patchTakeoverWindowSettings({
      beforeSec,
      afterSec,
      showFutureEgoPath,
      futureEgoPathSec,
    });
  }, [afterSec, beforeSec, futureEgoPathSec, showFutureEgoPath]);

  useEffect(() => {
    patchEgoKinematicPredictSettings({
      enabled: showKinematicPredict,
      horizonSec: kinematicPredictSec,
    });
  }, [kinematicPredictSec, showKinematicPredict]);

  const publishTrajectorySettings = (
    nextShow: boolean,
    nextSec: number,
    nextKinematicShow = showKinematicPredict,
    nextKinematicSec = kinematicPredictSec,
  ) => {
    channelRef.current?.postMessage({
      type: "trajectory-settings",
      showFutureEgoPath: nextShow,
      futureEgoPathSec: nextSec,
      showKinematicPredict: nextKinematicShow,
      kinematicPredictSec: nextKinematicSec,
    } satisfies TakeoverChannelMessage);
  };

  useEffect(() => {
    publishTrajectorySettings(
      showFutureEgoPath,
      futureEgoPathSec,
      showKinematicPredict,
      kinematicPredictSec,
    );
  }, [
    futureEgoPathSec,
    kinematicPredictSec,
    showFutureEgoPath,
    showKinematicPredict,
  ]);

  useEffect(() => {
    let resizeTimer: number | null = null;
    const persistBounds = () => {
      patchTakeoverWindowSettings(captureTakeoverPopupBounds());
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
    // Capture initial opened size once the popup finishes laying out.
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
    document.title = "接管行为分析";
    const channel = createTakeoverChannel();
    channelRef.current = channel;
    if (channel == null) {
      setSourceLabel("BroadcastChannel unavailable");
      return;
    }

    const onMessage = (event: MessageEvent<TakeoverChannelMessage>) => {
      const message = event.data;
      if (message == null || typeof message !== "object") {
        return;
      }
      if (message.type === "bootstrap") {
        setSeries(message.series);
        setEvents(message.events);
        setCurrentIndex(message.currentIndex);
        setSelectedEventId(message.selectedEventId);
        setTimeView(message.selectedEventId != null ? "event" : "all");
        return;
      }
      if (message.type === "state") {
        setCurrentIndex(message.currentIndex);
        setSelectedEventId(message.selectedEventId);
        if (message.selectedEventId != null) {
          setTimeView("event");
        }
      }
    };
    channel.addEventListener("message", onMessage);
    channel.postMessage({ type: "request-bootstrap" } satisfies TakeoverChannelMessage);
    // Push trajectory settings after channel is ready (main may already be listening).
    window.setTimeout(() => {
      const kinematic = loadEgoKinematicPredictSettings();
      channel.postMessage({
        type: "trajectory-settings",
        showFutureEgoPath: loadTakeoverWindowSettings().showFutureEgoPath,
        futureEgoPathSec: loadTakeoverWindowSettings().futureEgoPathSec,
        showKinematicPredict: kinematic.enabled,
        kinematicPredictSec: kinematic.horizonSec,
      } satisfies TakeoverChannelMessage);
    }, 0);

    const onUnload = () => {
      channel.postMessage({ type: "closed" } satisfies TakeoverChannelMessage);
    };
    window.addEventListener("beforeunload", onUnload);

    return () => {
      window.removeEventListener("beforeunload", onUnload);
      channel.removeEventListener("message", onMessage);
      channel.close();
      channelRef.current = null;
    };
  }, []);

  const selectedEvent = useMemo(
    () => events.find((event) => event.id === selectedEventId) ?? null,
    [events, selectedEventId],
  );

  const xRange = useMemo(() => {
    if (series == null || series.relativeTimeSec.length === 0) {
      return null;
    }
    let fullMin = Number.POSITIVE_INFINITY;
    let fullMax = Number.NEGATIVE_INFINITY;
    series.relativeTimeSec.forEach((value) => {
      if (!Number.isFinite(value)) {
        return;
      }
      fullMin = Math.min(fullMin, value);
      fullMax = Math.max(fullMax, value);
    });
    if (!Number.isFinite(fullMin) || !Number.isFinite(fullMax)) {
      return null;
    }
    if (fullMin === fullMax) {
      return { min: fullMin - 1, max: fullMax + 1 };
    }
    if (timeView !== "event" || selectedEvent == null) {
      return { min: fullMin, max: fullMax };
    }
    const t0 = series.timestampSec[0];
    if (!Number.isFinite(t0)) {
      return { min: fullMin, max: fullMax };
    }
    const eventRel = selectedEvent.startTimestampSec - t0;
    const before = Math.max(0, beforeSec);
    const after = Math.max(0, afterSec);
    const min = Math.max(fullMin, eventRel - before);
    const max = Math.min(fullMax, eventRel + after);
    if (min >= max) {
      return { min: Math.max(fullMin, eventRel - 0.5), max: Math.min(fullMax, eventRel + 0.5) };
    }
    return { min, max };
  }, [afterSec, beforeSec, selectedEvent, series, timeView]);

  const postSeek = (index: number, eventId?: string | null) => {
    setCurrentIndex(index);
    if (eventId !== undefined) {
      setSelectedEventId(eventId);
      channelRef.current?.postMessage({
        type: "seek",
        currentIndex: index,
        selectedEventId: eventId,
      } satisfies TakeoverChannelMessage);
      return;
    }
    channelRef.current?.postMessage({
      type: "seek",
      currentIndex: index,
    } satisfies TakeoverChannelMessage);
  };

  const postPreviewStart = () => {
    channelRef.current?.postMessage({
      type: "preview-start",
    } satisfies TakeoverChannelMessage);
  };

  const postPreviewFrame = (index: number) => {
    setCurrentIndex(index);
    channelRef.current?.postMessage({
      type: "preview",
      currentIndex: index,
    } satisfies TakeoverChannelMessage);
  };

  const postPreviewEnd = () => {
    channelRef.current?.postMessage({
      type: "preview-end",
    } satisfies TakeoverChannelMessage);
  };

  const selectAllTime = () => {
    setTimeView("all");
    setSelectedEventId(null);
    channelRef.current?.postMessage({
      type: "seek",
      currentIndex,
      selectedEventId: null,
    } satisfies TakeoverChannelMessage);
  };

  const selectEvent = (event: TakeoverEvent) => {
    setTimeView("event");
    postSeek(event.startIndex, event.id);
  };

  const parseNonNegative = (raw: string, fallback: number): number => {
    const parsed = Number(raw);
    if (!Number.isFinite(parsed) || parsed < 0) {
      return fallback;
    }
    return parsed;
  };

  const hasBrakePedal =
    series != null &&
    series.brakePedalPercent.some((value) => value != null && Number.isFinite(value));

  return (
    <main className="takeover-window">
      <header className="takeover-window-header">
        <div className="takeover-window-heading">
          <h1>接管行为分析</h1>
          {series == null ? (
            <div className="subtle">等待主窗口推送数据…</div>
          ) : (
            <section className="takeover-event-list" aria-label="takeover events">
              <button
                className={
                  timeView === "all" || selectedEventId == null
                    ? "takeover-event-item active"
                    : "takeover-event-item"
                }
                onClick={selectAllTime}
                type="button"
              >
                <strong>所有时间</strong>
                <span>完整曲线</span>
                <span>
                  {series.relativeTimeSec.length > 0
                    ? `0 ~ ${(
                        Math.max(
                          ...series.relativeTimeSec.filter((value) =>
                            Number.isFinite(value),
                          ),
                        ) || 0
                      ).toFixed(1)}s`
                    : "-"}
                </span>
              </button>
              {events.length === 0 ? (
                <div className="empty-state">未检测到接管边</div>
              ) : (
                events.map((event, order) => {
                  const t0 = series.timestampSec[0];
                  const relative =
                    Number.isFinite(t0) && Number.isFinite(event.startTimestampSec)
                      ? `t+${(event.startTimestampSec - t0).toFixed(2)}s`
                      : `frame ${event.startFrameIndex}`;
                  return (
                    <button
                      className={
                        timeView === "event" && event.id === selectedEventId
                          ? "takeover-event-item active"
                          : "takeover-event-item"
                      }
                      key={event.id}
                      onClick={() => selectEvent(event)}
                      type="button"
                    >
                      <strong>#{order + 1}</strong>
                      <span>{relative}</span>
                      <span>
                        {event.fromStatus} → {event.toStatus}
                      </span>
                      <span>
                        −{beforeSec}s / +{afterSec}s
                      </span>
                    </button>
                  );
                })
              )}
            </section>
          )}
        </div>
        <div className="takeover-window-meta">
          <div className="takeover-window-setting-row">
            <label className="takeover-window-setting">
              <span>接管前</span>
              <input
                min={0}
                onChange={(event) =>
                  setBeforeSec(parseNonNegative(event.target.value, beforeSec))
                }
                step={0.5}
                type="number"
                value={beforeSec}
              />
              <span>s</span>
            </label>
            <label className="takeover-window-setting">
              <span>接管后</span>
              <input
                min={0}
                onChange={(event) =>
                  setAfterSec(parseNonNegative(event.target.value, afterSec))
                }
                step={0.5}
                type="number"
                value={afterSec}
              />
              <span>s</span>
            </label>
          </div>
          <label className="takeover-window-setting takeover-window-check">
            <input
              checked={showFutureEgoPath}
              onChange={(event) => {
                const next = event.target.checked;
                setShowFutureEgoPath(next);
                publishTrajectorySettings(next, futureEgoPathSec);
              }}
              type="checkbox"
            />
            <span>未来自车实际轨迹</span>
            <input
              disabled={!showFutureEgoPath}
              min={0}
              onChange={(event) => {
                const next = parseNonNegative(
                  event.target.value,
                  futureEgoPathSec,
                );
                setFutureEgoPathSec(next);
                publishTrajectorySettings(showFutureEgoPath, next);
              }}
              step={0.5}
              type="number"
              value={futureEgoPathSec}
            />
            <span>s</span>
          </label>
          <label className="takeover-window-setting takeover-window-check">
            <input
              checked={showKinematicPredict}
              onChange={(event) => {
                const next = event.target.checked;
                setShowKinematicPredict(next);
                publishTrajectorySettings(
                  showFutureEgoPath,
                  futureEgoPathSec,
                  next,
                  kinematicPredictSec,
                );
              }}
              type="checkbox"
            />
            <span>未来预测轨迹(基于自车状态)</span>
            <input
              disabled={!showKinematicPredict}
              min={0.5}
              onChange={(event) => {
                const next = parseNonNegative(
                  event.target.value,
                  kinematicPredictSec,
                );
                setKinematicPredictSec(next);
                publishTrajectorySettings(
                  showFutureEgoPath,
                  futureEgoPathSec,
                  showKinematicPredict,
                  next,
                );
              }}
              step={0.5}
              type="number"
              value={kinematicPredictSec}
            />
            <span>s</span>
          </label>
        </div>
      </header>

      {series == null ? (
        <div className="empty-state takeover-window-empty">
          等待主可视化窗口推送数据。请在主窗口点击「接管行为分析」。
        </div>
      ) : (
        <>
          <div className="takeover-charts">
            <SeriesChart
              color="#ea580c"
              currentIndex={currentIndex}
              events={events}
              gridArea="1 / 1"
              label="HNP_Status"
              source="/data_interface/chassis/chassis_info · vehicle_body_info.hnp_work_status"
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              series={series}
              stepped
              unit=""
              values={series.hnpStatusCode}
              xRange={xRange}
              yAxisSize={92}
              yTickLabels={HNP_STATUS_LABELS}
            />
            <SeriesChart
              color="#2563eb"
              currentIndex={currentIndex}
              events={events}
              gridArea="1 / 2"
              label="方向盘转角"
              source="/data_interface/chassis/chassis_info · steer_info.steer_angle_actual"
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              series={series}
              unit="deg"
              values={series.steeringActualDeg}
              xRange={xRange}
            />
            <SeriesChart
              color="#7c3aed"
              currentIndex={currentIndex}
              events={events}
              gridArea="2 / 1"
              label="车速"
              source="/data_interface/chassis/chassis_info · vehicle_speed_info.speed"
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              series={series}
              unit="kph"
              values={series.speedKph}
              xRange={xRange}
            />
            <SeriesChart
              color="#0284c7"
              currentIndex={currentIndex}
              events={events}
              gridArea="2 / 2"
              label="方向盘转速"
              source="computed · lightEMA→d/dt→lightEMA (α≈0.62/0.68)"
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              series={series}
              unit="deg/s"
              values={series.steeringRateDegps}
              xRange={xRange}
            />
            <SeriesChart
              color="#dc2626"
              currentIndex={currentIndex}
              events={events}
              gridArea="3 / 2"
              label={hasBrakePedal ? "刹车踏板" : "刹车指令(brake_cmd)"}
              source={
                hasBrakePedal
                  ? "/data_interface/chassis/chassis_info · brake_info.pedal_actual"
                  : "/pnc/control · ControlCommand.decelerate_isvalid|parking_brake|standstill_brake"
              }
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              series={series}
              unit={hasBrakePedal ? "%" : "0/1"}
              values={hasBrakePedal ? series.brakePedalPercent : series.brakeCmd}
              xRange={xRange}
            />
            <SeriesChart
              color="#059669"
              currentIndex={currentIndex}
              events={events}
              gridArea="3 / 1"
              label="自车加速度"
              source="actual: Localization.linear_acceleration.x · request: /pnc/control.decelerate"
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              secondaryColor="#ea580c"
              secondaryLabel="减速度请求"
              secondaryValues={series.controlDecelerateMps2}
              series={series}
              unit="m/s²"
              values={series.accelerationActualMps2}
              xRange={xRange}
            />
            <SeriesChart
              color="#db2777"
              currentIndex={currentIndex}
              events={events}
              gridArea="4 / 2"
              label="横向加速度"
              source="computed · yaw_rate × v (angular_velocity.z × speed_mps)"
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              series={series}
              unit="m/s²"
              values={series.lateralAccelerationMps2}
              xRange={xRange}
            />
            <SeriesChart
              color="#9333ea"
              currentIndex={currentIndex}
              events={events}
              gridArea="4 / 1"
              label="横摆角速度"
              source="/localization/output · Localization.angular_velocity.z"
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              series={series}
              unit="deg/s"
              values={series.yawRateDegps}
              xRange={xRange}
            />
            <SeriesChart
              color="#0f766e"
              currentIndex={currentIndex}
              events={events}
              gridArea="5 / 2"
              label="手力矩"
              source="/data_interface/chassis/chassis_info · steer_info.steer_torque"
              onPreviewEnd={postPreviewEnd}
              onPreviewFrame={postPreviewFrame}
              onPreviewStart={postPreviewStart}
              onSelectIndex={(index) => postSeek(index)}
              series={series}
              unit="Nm"
              values={series.steeringTorqueNm}
              xRange={xRange}
            />
          </div>
          <p className="takeover-hint">
            「所有时间」显示完整曲线；点某个接管按钮按右上角「接管前/后」秒数缩放。在曲线上滑动只预览主窗口时刻，移出恢复进入前时刻，点击才定格。勾选「未来自车实际轨迹」后主场景画出后续实际行驶轨迹；勾选「未来预测轨迹(基于自车状态)」用当前车速/加速度/横向加速度（ω×v）积分预测，黄色粗点显示。
            {!hasBrakePedal
              ? " 当前日志无 brake_pedal 字段，暂用 brake_cmd；重新录制 jsonl 后可显示踏板开度。"
              : null}
            {" "}
            手力矩 / 横向加速度 / 横摆角速度需含对应字段的新 jsonl；旧日志曲线可能为空。
          </p>
        </>
      )}
    </main>
  );
}
