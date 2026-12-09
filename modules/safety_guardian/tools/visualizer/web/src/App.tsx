import {
  BarChart3,
  Box,
  Copy,
  Gauge,
  Home,
  LineChart,
  PanelRight,
  Pause,
  Play,
  RefreshCw,
  SkipBack,
  SkipForward,
  Upload,
} from "lucide-react";
import {
  ChangeEvent,
  PointerEvent,
  ReactNode,
  useEffect,
  useMemo,
  useRef,
  useState,
} from "react";

import { InspectorPanel } from "./analysis/InspectorPanel";
import {
  TakeoverEvent,
  buildFutureEgoPath,
  buildTakeoverSeries,
  detectTakeoverEvents,
} from "./analysis/takeoverAnalysis";
import { predictEgoKinematicPath } from "./analysis/egoKinematicPredict";
import {
  loadEgoKinematicPredictSettings,
} from "./analysis/egoKinematicPredictSettings";
import {
  TakeoverChannelMessage,
  createTakeoverChannel,
  takeoverChartsUrl,
} from "./analysis/takeoverChannel";
import {
  loadTakeoverWindowSettings,
  takeoverPopupFeatures,
} from "./analysis/takeoverSettings";
import { buildTaskTimingSeries } from "./analysis/taskTimingAnalysis";
import { buildControlAnalysisSeries } from "./analysis/controlAnalysis";
import {
  ControlAnalysisChannelMessage,
  controlAnalysisUrl,
  createControlAnalysisChannel,
} from "./analysis/controlAnalysisChannel";
import { controlAnalysisPopupFeatures } from "./analysis/controlAnalysisSettings";
import {
  virtualScenePopupFeatures,
  virtualSceneUrl,
} from "./analysis/virtualSceneChannel";
import {
  TaskTimingChannelMessage,
  createTaskTimingChannel,
  taskTimingUrl,
} from "./analysis/taskTimingChannel";
import { taskTimingPopupFeatures } from "./analysis/taskTimingSettings";
import { DebugCopyRange, RiskChart } from "./charts/RiskChart";
import { replayStartIndex } from "./charts/reviewAnalysis";
import { workbenchReplay } from "./data/workbenchReplay";
import { CustomPlotPanel } from "./charts/CustomPlotPanel";
import {
  createDefaultCoarseEnvelopeLayers,
  createDefaultEgoPredictedTrajectoryLayers,
  createDefaultYawRatePredictedTrajectoryLayers,
  effectiveRiskSeverity,
  LateralEscapeSideDebug,
  LayerVisibility,
  SafetyGuardianDebugFrame,
} from "./data/debugFrame";
import {
  createDefaultEgoRegionMapLayers,
  EGO_REGION_LABELS,
  EGO_REGION_NAMES,
  type EgoRegionName,
} from "./data/egoRegionMapLayers";
import {
  DebugLogMetadata,
  loadDefaultDebugLog,
  readDebugFiles,
} from "./data/debugLogLoader";
import { adaptDisplayFrame } from "./data/displayFrame";
import {
  DebugSelectionTarget,
  PixiWorldView,
  PixiWorldViewHandle,
} from "./scene/PixiWorldView";

const defaultLayers: LayerVisibility = {
  lane: true,
  refLines: true,
  lateralEscape: true,
  platoon: true,
  planning: true,
  yawRatePredictedTrajectory: createDefaultYawRatePredictedTrajectoryLayers(),
  egoLaneCenterlineTrajectory: false,
  egoPredictedTrajectory: createDefaultEgoPredictedTrajectoryLayers(),
  egoHistoryPath: true,
  leadHistoryPath: true,
  prediction: true,
  historyFit: false,
  obstacleOverlays: true,
  obstacleNativeVelocity: false,
  obstacleKalmanVelocity: false,
  obstacleHistory: false,
  obstaclePrediction: false,
  occInner: false,
  occObstacle: false,
  occTarget: false,
  occStatic: false,
  occDynamic: false,
  freespace: false,
  evidence: true,
  ego: true,
  grid: true,
  egoRegionMap: createDefaultEgoRegionMapLayers(),
  coarseEnvelope: createDefaultCoarseEnvelopeLayers(),
};

type FlatLayerKey = Exclude<
  keyof LayerVisibility,
  | "egoRegionMap"
  | "coarseEnvelope"
  | "egoPredictedTrajectory"
  | "yawRatePredictedTrajectory"
>;

const rawTopicLayers: Array<FlatLayerKey> = [
  "lane",
  "refLines",
  "platoon",
  "planning",
  "prediction",
  "occObstacle",
  "ego",
];

const derivedLayers: Array<FlatLayerKey> = [
  "evidence",
  "occStatic",
  "occDynamic",
  "egoHistoryPath",
  "leadHistoryPath",
  "egoLaneCenterlineTrajectory",
  "lateralEscape",
  "freespace",
];

const obstacleOverlayLayers: Array<FlatLayerKey> = [
  "obstacleNativeVelocity", "obstacleKalmanVelocity",
  "obstacleHistory", "obstaclePrediction",
  "historyFit",
];

const viewLayers: Array<FlatLayerKey> = ["grid"];

const layerLabels: Record<FlatLayerKey, string> = {
  lane: "/perception/em/lanes",
  refLines: "/pnc/ref_lines",
  lateralEscape: "trajectory search + tracking",
  platoon: "/perception/em/predictionleadervehicle",
  planning: "/pnc/planning",
  egoLaneCenterlineTrajectory: "ego lane centerline trajectory",
  egoHistoryPath: "ego history path",
  leadHistoryPath: "lead history path",
  prediction: "/perception/em/prediction",
  historyFit: "History Fit（黄点）",
  obstacleOverlays: "障碍物预测与方向（选中方向自动加粗）",
  obstacleNativeVelocity: "原始速度箭头（蓝，对照）",
  obstacleKalmanVelocity: "Kalman 速度箭头（黄）",
  obstacleHistory: "XY 历史轨迹（紫）",
  obstaclePrediction: "现有预测轨迹（绿点）",
  occInner: "/perception/em/inner/occ_polygons",
  occObstacle: "/perception/em/occ_polygons",
  occTarget: "/perception/em/occ_polygons_target",
  occStatic: "static OCC polygons",
  occDynamic: "dynamic OCC polygons",
  freespace: "freespace",
  evidence: "risk evidence markers",
  ego: "/localization/output + chassis_info",
  grid: "grid",
};

const playbackSpeeds = [1, 2, 4] as const;

interface TimelinePoint {
  index: number;
  timeSec: number;
}

interface DebugCopyBounds {
  startIndex: number;
  endIndex: number;
  actualBefore: number;
  actualAfter: number;
}

function formatNumber(value: number | null | undefined, digits = 2): string {
  if (value == null || !Number.isFinite(value) || value > 1.0e8) {
    return "-";
  }
  return value.toFixed(digits);
}

function formatText(value: string | null | undefined): string {
  if (value == null || value.trim() === "") {
    return "-";
  }
  return value;
}

function lateralEscapeCandidates(
  frame: SafetyGuardianDebugFrame | null,
): LateralEscapeSideDebug[] {
  const candidates = frame?.lateral_escape?.candidates ?? [];
  if (candidates.length > 0) {
    return candidates;
  }
  // Older logs without candidates[]: only surface sides that were actually evaluated.
  return [
    frame?.lateral_escape?.left,
    frame?.lateral_escape?.right,
  ].filter(
    (candidate): candidate is LateralEscapeSideDebug =>
      candidate != null && candidate.evaluated === true,
  );
}

function candidateId(candidate: LateralEscapeSideDebug, index: number): string {
  return (
    candidate.candidate_id ??
    `${candidate.direction ?? "CAND"}:${formatNumber(candidate.lateral_shift_m)}:${index}`
  );
}

function padNumber(value: number, width: number): string {
  return String(value).padStart(width, "0");
}

function formatLogTime(timestampSec: number | null | undefined): string {
  if (timestampSec == null || !Number.isFinite(timestampSec)) {
    return "-";
  }
  const date = new Date(timestampSec * 1000);
  return `${date.getFullYear()}-${padNumber(date.getMonth() + 1, 2)}-${padNumber(
    date.getDate(),
    2,
  )} ${padNumber(date.getHours(), 2)}:${padNumber(
    date.getMinutes(),
    2,
  )}:${padNumber(date.getSeconds(), 2)}.${padNumber(
    date.getMilliseconds(),
    3,
  )}`;
}

function formatFileTimestamp(timestamp: string | null): string {
  if (timestamp == null || timestamp.trim() === "") {
    return "-";
  }
  const date = new Date(timestamp);
  if (Number.isNaN(date.getTime())) {
    return timestamp;
  }
  return `${date.getFullYear()}-${padNumber(date.getMonth() + 1, 2)}-${padNumber(
    date.getDate(),
    2,
  )} ${padNumber(date.getHours(), 2)}:${padNumber(
    date.getMinutes(),
    2,
  )}:${padNumber(date.getSeconds(), 2)}`;
}

function formatDurationSec(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  const sign = value < 0 ? "-" : "";
  const absValue = Math.abs(value);
  const minutes = Math.floor(absValue / 60);
  const seconds = absValue - minutes * 60;
  return `${sign}${minutes}:${seconds.toFixed(3).padStart(6, "0")}`;
}

function frameTimestampSec(
  frame: SafetyGuardianDebugFrame | null | undefined,
): number | null {
  const timestamp = frame?.timestamp_sec;
  return Number.isFinite(timestamp) ? Number(timestamp) : null;
}

function buildTimeline(frames: SafetyGuardianDebugFrame[]): TimelinePoint[] {
  const timeline: TimelinePoint[] = [];
  let lastTimeSec = -Infinity;
  const start = replayStartIndex(frames);
  frames.forEach((frame, index) => {
    if (index < start) return;
    const timeSec = frameTimestampSec(frame);
    if (timeSec == null || timeSec < lastTimeSec) {
      return;
    }
    timeline.push({ index, timeSec });
    lastTimeSec = timeSec;
  });
  return timeline;
}

function estimateFrameStepSec(frames: SafetyGuardianDebugFrame[]): number {
  const deltas: number[] = [];
  let previousTimeSec: number | null = null;
  frames.forEach((frame) => {
    const timeSec = frameTimestampSec(frame);
    if (timeSec == null) {
      return;
    }
    if (previousTimeSec != null) {
      const delta = timeSec - previousTimeSec;
      if (delta > 1.0e-4 && delta < 5.0) {
        deltas.push(delta);
      }
    }
    previousTimeSec = timeSec;
  });
  if (deltas.length === 0) {
    return 0.1;
  }
  const sorted = [...deltas].sort((left, right) => left - right);
  return sorted[Math.floor(sorted.length / 2)];
}

function buildPlaybackTimeline(
  frames: SafetyGuardianDebugFrame[],
): TimelinePoint[] {
  if (frames.length === 0) {
    return [];
  }

  const estimatedStepSec = estimateFrameStepSec(frames);
  const timeline: TimelinePoint[] = [];
  let groupBegin = replayStartIndex(frames);
  let previousOutputTimeSec = -Infinity;

  while (groupBegin < frames.length) {
    const groupTimeSec = frameTimestampSec(frames[groupBegin]);
    let groupEnd = groupBegin + 1;
    while (
      groupTimeSec != null &&
      groupEnd < frames.length &&
      frameTimestampSec(frames[groupEnd]) === groupTimeSec
    ) {
      ++groupEnd;
    }

    const nextGroupTimeSec =
      groupEnd < frames.length ? frameTimestampSec(frames[groupEnd]) : null;
    const groupSize = groupEnd - groupBegin;
    const groupStartTimeSec =
      groupTimeSec != null && groupTimeSec >= previousOutputTimeSec
        ? groupTimeSec
        : Number.isFinite(previousOutputTimeSec)
          ? previousOutputTimeSec + estimatedStepSec
          : groupBegin * estimatedStepSec;
    const groupSpanSec =
      nextGroupTimeSec != null && nextGroupTimeSec > groupStartTimeSec
        ? nextGroupTimeSec - groupStartTimeSec
        : estimatedStepSec * groupSize;
    const stepSec = groupSpanSec / groupSize;

    for (let index = groupBegin; index < groupEnd; ++index) {
      const timeSec = groupStartTimeSec + (index - groupBegin) * stepSec;
      timeline.push({ index, timeSec });
      previousOutputTimeSec = timeSec;
    }
    groupBegin = groupEnd;
  }
  return timeline;
}

function findTimelineTime(
  timeline: TimelinePoint[],
  frameIndex: number,
): number | null {
  if (timeline.length === 0) {
    return null;
  }
  let fallback = timeline[0];
  for (const point of timeline) {
    if (point.index === frameIndex) {
      return point.timeSec;
    }
    if (point.index <= frameIndex) {
      fallback = point;
    }
  }
  return fallback.timeSec;
}

function findFrameIndexAtTime(
  timeline: TimelinePoint[],
  targetTimeSec: number,
): number {
  if (timeline.length === 0) {
    return 0;
  }
  let low = 0;
  let high = timeline.length - 1;
  let result = timeline[0];
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    const point = timeline[middle];
    if (point.timeSec <= targetTimeSec) {
      result = point;
      low = middle + 1;
    } else {
      high = middle - 1;
    }
  }
  return result.index;
}

function planningHorizonM(frame: SafetyGuardianDebugFrame | null): number | null {
  if (frame == null || frame.planning_trajectory.length === 0) {
    return null;
  }
  const sValues = frame.planning_trajectory
    .map((point) => point.s)
    .filter((value): value is number => Number.isFinite(value));
  if (sValues.length === 0) {
    return null;
  }
  return Math.max(...sValues) - Math.min(...sValues);
}

function renderLayerLabel(label: string): ReactNode {
  if (!label.includes("/")) {
    return label;
  }
  const parts = label.split("/");
  return parts.map((part, index) => (
    <span key={`${part}-${index}`}>
      {index === 0 ? "" : "/"}
      {part}
      {index === parts.length - 1 ? null : <wbr />}
    </span>
  ));
}

function clampIndex(index: number, frames: SafetyGuardianDebugFrame[]): number {
  if (frames.length === 0) {
    return 0;
  }
  return Math.max(0, Math.min(index, frames.length - 1));
}

function clampFrameIndex(index: number, frameCount: number): number {
  if (frameCount <= 0) {
    return 0;
  }
  return Math.max(0, Math.min(index, frameCount - 1));
}

function isEditableKeyboardTarget(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) {
    return false;
  }
  const tag = target.tagName;
  return (
    tag === "INPUT" ||
    tag === "TEXTAREA" ||
    tag === "SELECT" ||
    target.isContentEditable
  );
}

function debugCopyBounds(
  currentIndex: number,
  frames: SafetyGuardianDebugFrame[],
  range: DebugCopyRange,
): DebugCopyBounds {
  if (frames.length === 0) {
    return {
      startIndex: 0,
      endIndex: 0,
      actualBefore: 0,
      actualAfter: 0,
    };
  }
  const safeCurrentIndex = clampIndex(currentIndex, frames);
  const startIndex = Math.max(0, safeCurrentIndex - range.before);
  const endIndex = Math.min(frames.length - 1, safeCurrentIndex + range.after);
  return {
    startIndex,
    endIndex,
    actualBefore: safeCurrentIndex - startIndex,
    actualAfter: endIndex - safeCurrentIndex,
  };
}

function framesToJsonl(frames: SafetyGuardianDebugFrame[]): string {
  return frames.map((frame) => JSON.stringify(frame)).join("\n");
}

function jsonByteSize(text: string): number {
  return new TextEncoder().encode(text).length;
}

function formatByteSize(bytes: number): string {
  if (!Number.isFinite(bytes) || bytes <= 0) {
    return "0 B";
  }
  if (bytes < 1024) {
    return `${bytes} B`;
  }
  if (bytes < 1024 * 1024) {
    return `${(bytes / 1024).toFixed(1)} KB`;
  }
  return `${(bytes / (1024 * 1024)).toFixed(2)} MB`;
}

async function writeTextToClipboard(text: string): Promise<void> {
  if (navigator.clipboard?.writeText != null) {
    await navigator.clipboard.writeText(text);
    return;
  }
  const textArea = document.createElement("textarea");
  textArea.value = text;
  textArea.setAttribute("readonly", "true");
  textArea.style.position = "fixed";
  textArea.style.left = "-9999px";
  document.body.appendChild(textArea);
  textArea.select();
  const copied = document.execCommand("copy");
  document.body.removeChild(textArea);
  if (!copied) {
    throw new Error("clipboard copy failed");
  }
}

export function App(): JSX.Element {
  const [frames, setFrames] = useState<SafetyGuardianDebugFrame[]>([]);
  const [currentIndex, setCurrentIndex] = useState(0);
  const [isPlaying, setIsPlaying] = useState(false);
  const [playbackSpeed, setPlaybackSpeed] =
    useState<(typeof playbackSpeeds)[number]>(1);
  const [layers, setLayers] = useState<LayerVisibility>(defaultLayers);
  const [status, setStatus] = useState("loading log");
  const [isReloadingDebugLog, setIsReloadingDebugLog] = useState(false);
  const [debugLogMetadata, setDebugLogMetadata] = useState<DebugLogMetadata>({
    sourcePath: "loading...",
    timestamp: null,
    timestampKind: "unknown",
  });
  const [showTakeoverAnalysis, setShowTakeoverAnalysis] = useState(false);
  const [selectedTakeoverEventId, setSelectedTakeoverEventId] = useState<
    string | null
  >(null);
  const [showFutureEgoPath, setShowFutureEgoPath] = useState(false);
  const [futureEgoPathSec, setFutureEgoPathSec] = useState(
    () => loadTakeoverWindowSettings().futureEgoPathSec,
  );
  const [showKinematicPredict, setShowKinematicPredict] = useState(false);
  const [kinematicPredictSec, setKinematicPredictSec] = useState(
    () => loadEgoKinematicPredictSettings().horizonSec,
  );
  const [showDebugInfo, setShowDebugInfo] = useState(() => workbenchReplay() == null);
  const [accelerationObstacleId, setAccelerationObstacleId] = useState<number | null>(null);
  const [showCustomPlots, setShowCustomPlots] = useState(false);
  const [selectedLateralEscapeCandidateId, setSelectedLateralEscapeCandidateId] =
    useState<string | null>(null);
  const [selectedDebugTarget, setSelectedDebugTarget] =
    useState<DebugSelectionTarget | null>(null);
  const [predictionTimeResetToken, setPredictionTimeResetToken] = useState(0);
  const [debugCopyRange, setDebugCopyRange] = useState<DebugCopyRange>({
    before: 5,
    after: 5,
  });
  const [copyRangeMode, setCopyRangeMode] = useState(false);
  const [copyStatus, setCopyStatus] = useState("");
  const [selectedDebugCopySizeText, setSelectedDebugCopySizeText] =
    useState("0 lines · 0 B");
  const currentIndexRef = useRef(0);
  const chartPreviewBaseIndexRef = useRef<number | null>(null);
  const takeoverPreviewBaseIndexRef = useRef<number | null>(null);
  const taskTimingPreviewBaseIndexRef = useRef<number | null>(null);
  const controlAnalysisPreviewBaseIndexRef = useRef<number | null>(null);
  const copyStatusTimerRef = useRef<number | null>(null);
  const copySizeTimerRef = useRef<number | null>(null);
  const worldViewRef = useRef<PixiWorldViewHandle | null>(null);
  const takeoverWindowRef = useRef<Window | null>(null);
  const takeoverChannelRef = useRef<BroadcastChannel | null>(null);
  const taskTimingWindowRef = useRef<Window | null>(null);
  const taskTimingChannelRef = useRef<BroadcastChannel | null>(null);
  const controlAnalysisWindowRef = useRef<Window | null>(null);
  const controlAnalysisChannelRef = useRef<BroadcastChannel | null>(null);
  const frameStepHoldRef = useRef<{
    holdTimeoutId: number | null;
    repeatIntervalId: number | null;
    suppressNextClick: boolean;
  }>({
    holdTimeoutId: null,
    repeatIntervalId: null,
    suppressNextClick: false,
  });

  const timeline = useMemo(() => buildTimeline(frames), [frames]);
  const playbackTimeline = useMemo(
    () => buildPlaybackTimeline(frames),
    [frames],
  );
  const takeoverEvents = useMemo(() => detectTakeoverEvents(frames), [frames]);
  const takeoverSeries = useMemo(() => buildTakeoverSeries(frames), [frames]);
  const takeoverPathOverlay = useMemo(() => {
    if (!showTakeoverAnalysis || !showFutureEgoPath) {
      return null;
    }
    const path = buildFutureEgoPath(frames, currentIndex, futureEgoPathSec);
    if (path.length === 0) {
      return null;
    }
    return path.map((point) => ({
      x: point.x,
      y: point.y,
    }));
  }, [
    currentIndex,
    frames,
    futureEgoPathSec,
    showFutureEgoPath,
    showTakeoverAnalysis,
  ]);
  const kinematicPredictOverlay = useMemo(() => {
    if (!showTakeoverAnalysis || !showKinematicPredict) {
      return null;
    }
    const frame = frames[currentIndex];
    const path = predictEgoKinematicPath(frame, kinematicPredictSec);
    if (path.length === 0) {
      return null;
    }
    return path.map((point) => ({
      x: point.x,
      y: point.y,
    }));
  }, [
    currentIndex,
    frames,
    kinematicPredictSec,
    showKinematicPredict,
    showTakeoverAnalysis,
  ]);

  useEffect(() => {
    currentIndexRef.current = currentIndex;
  }, [currentIndex]);

  const takeoverEventsRef = useRef<TakeoverEvent[]>([]);
  const takeoverSeriesRef = useRef(takeoverSeries);
  const selectedTakeoverEventIdRef = useRef(selectedTakeoverEventId);
  const showTakeoverAnalysisRef = useRef(showTakeoverAnalysis);
  const debugLogSourceRef = useRef(debugLogMetadata.sourcePath);
  const framesLengthRef = useRef(frames.length);
  const framesRef = useRef(frames);
  takeoverEventsRef.current = takeoverEvents;
  takeoverSeriesRef.current = takeoverSeries;
  selectedTakeoverEventIdRef.current = selectedTakeoverEventId;
  showTakeoverAnalysisRef.current = showTakeoverAnalysis;
  debugLogSourceRef.current = debugLogMetadata.sourcePath;
  framesLengthRef.current = frames.length;
  framesRef.current = frames;

  useEffect(() => {
    const channel = createTakeoverChannel();
    takeoverChannelRef.current = channel;
    if (channel == null) {
      return;
    }

    const postBootstrap = () => {
      if (
        !showTakeoverAnalysisRef.current &&
        (takeoverWindowRef.current == null || takeoverWindowRef.current.closed)
      ) {
        return;
      }
      channel.postMessage({
        type: "bootstrap",
        series: takeoverSeriesRef.current,
        events: takeoverEventsRef.current,
        currentIndex: currentIndexRef.current,
        selectedEventId: selectedTakeoverEventIdRef.current,
        sourceLabel: debugLogSourceRef.current || "loaded frames",
      } satisfies TakeoverChannelMessage);
    };

    const onMessage = (event: MessageEvent<TakeoverChannelMessage>) => {
      const message = event.data;
      if (message == null || typeof message !== "object") {
        return;
      }
      if (message.type === "request-bootstrap") {
        postBootstrap();
        return;
      }
      if (message.type === "seek") {
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, message.currentIndex),
        );
        takeoverPreviewBaseIndexRef.current = null;
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        setIsPlaying(false);
        if (message.selectedEventId !== undefined) {
          setSelectedTakeoverEventId(message.selectedEventId);
          setShowTakeoverAnalysis(true);
        }
        return;
      }
      if (message.type === "preview-start") {
        if (takeoverPreviewBaseIndexRef.current == null) {
          takeoverPreviewBaseIndexRef.current = currentIndexRef.current;
        }
        setIsPlaying(false);
        return;
      }
      if (message.type === "preview") {
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, message.currentIndex),
        );
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        return;
      }
      if (message.type === "preview-end") {
        const baseIndex = takeoverPreviewBaseIndexRef.current;
        takeoverPreviewBaseIndexRef.current = null;
        if (baseIndex == null) {
          return;
        }
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, baseIndex),
        );
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        return;
      }
      if (message.type === "select-event") {
        const matched =
          takeoverEventsRef.current.find((item) => item.id === message.eventId) ??
          null;
        setSelectedTakeoverEventId(message.eventId);
        setShowTakeoverAnalysis(true);
        if (matched != null) {
          currentIndexRef.current = matched.startIndex;
          setCurrentIndex(matched.startIndex);
          setIsPlaying(false);
        }
        return;
      }
      if (message.type === "trajectory-settings") {
        setShowFutureEgoPath(message.showFutureEgoPath);
        setFutureEgoPathSec(message.futureEgoPathSec);
        if (typeof message.showKinematicPredict === "boolean") {
          setShowKinematicPredict(message.showKinematicPredict);
        }
        if (
          typeof message.kinematicPredictSec === "number" &&
          Number.isFinite(message.kinematicPredictSec)
        ) {
          setKinematicPredictSec(message.kinematicPredictSec);
        }
        setShowTakeoverAnalysis(true);
        return;
      }
      if (message.type === "closed") {
        takeoverWindowRef.current = null;
      }
    };

    channel.addEventListener("message", onMessage);
    return () => {
      channel.removeEventListener("message", onMessage);
      channel.close();
      takeoverChannelRef.current = null;
    };
  }, []);

  useEffect(() => {
    const channel = createTaskTimingChannel();
    taskTimingChannelRef.current = channel;
    if (channel == null) {
      return;
    }
    const postBootstrap = () => {
      if (taskTimingWindowRef.current == null || taskTimingWindowRef.current.closed) {
        return;
      }
      channel.postMessage({
        type: "bootstrap",
        series: buildTaskTimingSeries(framesRef.current),
        currentIndex: currentIndexRef.current,
        sourceLabel: debugLogSourceRef.current || "loaded frames",
      } satisfies TaskTimingChannelMessage);
    };
    const onMessage = (event: MessageEvent<TaskTimingChannelMessage>) => {
      const message = event.data;
      if (message == null || typeof message !== "object") {
        return;
      }
      if (message.type === "request-bootstrap") {
        postBootstrap();
        return;
      }
      if (message.type === "seek") {
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, message.currentIndex),
        );
        taskTimingPreviewBaseIndexRef.current = null;
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        setIsPlaying(false);
        return;
      }
      if (message.type === "preview-start") {
        if (taskTimingPreviewBaseIndexRef.current == null) {
          taskTimingPreviewBaseIndexRef.current = currentIndexRef.current;
        }
        setIsPlaying(false);
        return;
      }
      if (message.type === "preview") {
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, message.currentIndex),
        );
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        return;
      }
      if (message.type === "preview-end") {
        const baseIndex = taskTimingPreviewBaseIndexRef.current;
        taskTimingPreviewBaseIndexRef.current = null;
        if (baseIndex == null) {
          return;
        }
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, baseIndex),
        );
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        return;
      }
      if (message.type === "closed") {
        taskTimingWindowRef.current = null;
      }
    };
    channel.addEventListener("message", onMessage);
    return () => {
      channel.removeEventListener("message", onMessage);
      channel.close();
      taskTimingChannelRef.current = null;
    };
  }, []);

  useEffect(() => {
    const channel = createControlAnalysisChannel();
    controlAnalysisChannelRef.current = channel;
    if (channel == null) {
      return;
    }
    const postBootstrap = () => {
      if (
        controlAnalysisWindowRef.current == null ||
        controlAnalysisWindowRef.current.closed
      ) {
        return;
      }
      channel.postMessage({
        type: "bootstrap",
        series: buildControlAnalysisSeries(framesRef.current),
        currentIndex: currentIndexRef.current,
        sourceLabel: debugLogSourceRef.current || "loaded frames",
      } satisfies ControlAnalysisChannelMessage);
    };
    const onMessage = (event: MessageEvent<ControlAnalysisChannelMessage>) => {
      const message = event.data;
      if (message == null || typeof message !== "object") {
        return;
      }
      if (message.type === "request-bootstrap") {
        postBootstrap();
        return;
      }
      if (message.type === "seek") {
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, message.currentIndex),
        );
        controlAnalysisPreviewBaseIndexRef.current = null;
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        setIsPlaying(false);
        return;
      }
      if (message.type === "preview-start") {
        if (controlAnalysisPreviewBaseIndexRef.current == null) {
          controlAnalysisPreviewBaseIndexRef.current = currentIndexRef.current;
        }
        setIsPlaying(false);
        return;
      }
      if (message.type === "preview") {
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, message.currentIndex),
        );
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        return;
      }
      if (message.type === "preview-end") {
        const baseIndex = controlAnalysisPreviewBaseIndexRef.current;
        controlAnalysisPreviewBaseIndexRef.current = null;
        if (baseIndex == null) {
          return;
        }
        const nextIndex = Math.max(
          0,
          Math.min(framesLengthRef.current - 1, baseIndex),
        );
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
        return;
      }
      if (message.type === "closed") {
        controlAnalysisWindowRef.current = null;
      }
    };
    channel.addEventListener("message", onMessage);
    return () => {
      channel.removeEventListener("message", onMessage);
      channel.close();
      controlAnalysisChannelRef.current = null;
    };
  }, []);

  useEffect(() => {
    if (!showTakeoverAnalysis) {
      return;
    }
    takeoverChannelRef.current?.postMessage({
      type: "state",
      currentIndex,
      selectedEventId: selectedTakeoverEventId,
    } satisfies TakeoverChannelMessage);
  }, [currentIndex, selectedTakeoverEventId, showTakeoverAnalysis]);

  useEffect(() => {
    if (!showTakeoverAnalysis) {
      return;
    }
    takeoverChannelRef.current?.postMessage({
      type: "bootstrap",
      series: takeoverSeries,
      events: takeoverEvents,
      currentIndex: currentIndexRef.current,
      selectedEventId: selectedTakeoverEventId,
      sourceLabel: debugLogMetadata.sourcePath || "loaded frames",
    } satisfies TakeoverChannelMessage);
  }, [
    debugLogMetadata.sourcePath,
    selectedTakeoverEventId,
    showTakeoverAnalysis,
    takeoverEvents,
    takeoverSeries,
  ]);

  useEffect(() => {
    if (taskTimingWindowRef.current == null || taskTimingWindowRef.current.closed) {
      return;
    }
    taskTimingChannelRef.current?.postMessage({
      type: "state",
      currentIndex,
    } satisfies TaskTimingChannelMessage);
  }, [currentIndex]);

  useEffect(() => {
    if (taskTimingWindowRef.current == null || taskTimingWindowRef.current.closed) {
      return;
    }
    taskTimingChannelRef.current?.postMessage({
      type: "bootstrap",
      series: buildTaskTimingSeries(frames),
      currentIndex: currentIndexRef.current,
      sourceLabel: debugLogMetadata.sourcePath || "loaded frames",
    } satisfies TaskTimingChannelMessage);
  }, [debugLogMetadata.sourcePath, frames]);

  useEffect(() => {
    if (
      controlAnalysisWindowRef.current == null ||
      controlAnalysisWindowRef.current.closed
    ) {
      return;
    }
    controlAnalysisChannelRef.current?.postMessage({
      type: "state",
      currentIndex,
    } satisfies ControlAnalysisChannelMessage);
  }, [currentIndex]);

  useEffect(() => {
    if (
      controlAnalysisWindowRef.current == null ||
      controlAnalysisWindowRef.current.closed
    ) {
      return;
    }
    controlAnalysisChannelRef.current?.postMessage({
      type: "bootstrap",
      series: buildControlAnalysisSeries(frames),
      currentIndex: currentIndexRef.current,
      sourceLabel: debugLogMetadata.sourcePath || "loaded frames",
    } satisfies ControlAnalysisChannelMessage);
  }, [debugLogMetadata.sourcePath, frames]);

  useEffect(() => {
    void loadDefaultDebugLog()
      .then((loadedLog) => {
        setFrames(loadedLog.frames);
        setDebugLogMetadata(loadedLog.metadata);
        currentIndexRef.current = 0;
        setCurrentIndex(0);
        setIsPlaying(false);
        setStatus(`debug frames loaded: ${loadedLog.frames.length} frames`);
      })
      .catch((error: unknown) => {
        setStatus(error instanceof Error ? error.message : String(error));
      });
  }, []);

  useEffect(() => {
    if (!isPlaying || frames.length <= 1 || playbackTimeline.length <= 1) {
      return;
    }

    let animationFrameId = 0;
    const playbackStartWallMs = performance.now();
    const firstLogTimeSec = playbackTimeline[0].timeSec;
    const lastLogTimeSec = playbackTimeline[playbackTimeline.length - 1].timeSec;
    const logDurationSec = Math.max(0.001, lastLogTimeSec - firstLogTimeSec);
    const playbackStartLogTimeSec =
      findTimelineTime(playbackTimeline, currentIndexRef.current) ??
      frameTimestampSec(frames[currentIndexRef.current]) ??
      firstLogTimeSec;

    const tick = (timeMs: number) => {
      const elapsedSec =
        ((timeMs - playbackStartWallMs) / 1000) * playbackSpeed;
      let targetLogTimeSec = playbackStartLogTimeSec + elapsedSec;
      if (targetLogTimeSec > lastLogTimeSec) {
        targetLogTimeSec =
          firstLogTimeSec +
          ((targetLogTimeSec - firstLogTimeSec) % logDurationSec);
      }

      const nextIndex = findFrameIndexAtTime(playbackTimeline, targetLogTimeSec);
      if (nextIndex !== currentIndexRef.current) {
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
      }

      animationFrameId = window.requestAnimationFrame(tick);
    };

    animationFrameId = window.requestAnimationFrame(tick);
    return () => window.cancelAnimationFrame(animationFrameId);
  }, [frames, isPlaying, playbackSpeed, playbackTimeline]);

  const currentFrame = frames[currentIndex] ?? null;
  const displayFrame = useMemo(
    () => (currentFrame == null ? null : adaptDisplayFrame(currentFrame)),
    [currentFrame],
  );
  const currentDebugCopyBounds = useMemo(
    () => debugCopyBounds(currentIndex, frames, debugCopyRange),
    [currentIndex, frames, debugCopyRange],
  );
  const selectedDebugCopyFrames = useMemo(
    () =>
      frames.slice(
        currentDebugCopyBounds.startIndex,
        currentDebugCopyBounds.endIndex + 1,
      ),
    [frames, currentDebugCopyBounds.endIndex, currentDebugCopyBounds.startIndex],
  );
  useEffect(() => {
    if (copySizeTimerRef.current != null) {
      window.clearTimeout(copySizeTimerRef.current);
    }
    const framesToMeasure = selectedDebugCopyFrames;
    copySizeTimerRef.current = window.setTimeout(() => {
      const jsonl = framesToJsonl(framesToMeasure);
      setSelectedDebugCopySizeText(
        `${framesToMeasure.length} lines · ${formatByteSize(
          jsonByteSize(jsonl),
        )}`,
      );
      copySizeTimerRef.current = null;
    }, copyRangeMode ? 120 : 250);
    return () => {
      if (copySizeTimerRef.current != null) {
        window.clearTimeout(copySizeTimerRef.current);
        copySizeTimerRef.current = null;
      }
    };
  }, [copyRangeMode, selectedDebugCopyFrames]);
  const currentLateralEscapeCandidates = useMemo(
    () => lateralEscapeCandidates(currentFrame),
    [currentFrame],
  );
  const activeLateralEscapeCandidateId =
    selectedLateralEscapeCandidateId ??
    currentFrame?.lateral_escape?.selected_candidate_id ??
    currentLateralEscapeCandidates.find((candidate) => candidate.selected === true)
      ?.candidate_id ??
    currentLateralEscapeCandidates.find((candidate) => candidate.valid === true)
      ?.candidate_id ??
    null;
  const maxIndex = Math.max(0, frames.length - 1);
  const currentLogTimeSec = frameTimestampSec(currentFrame);
  const firstLogTimeSec = timeline[0]?.timeSec ?? null;
  const lastLogTimeSec = timeline[timeline.length - 1]?.timeSec ?? null;
  const relativeLogTimeSec =
    currentLogTimeSec != null && firstLogTimeSec != null && currentIndex >= (timeline[0]?.index ?? 0)
      ? currentLogTimeSec - firstLogTimeSec
      : null;
  const logDurationSec =
    firstLogTimeSec != null && lastLogTimeSec != null
      ? lastLogTimeSec - firstLogTimeSec
      : null;

  const handleDebugTargetSelect = (target: DebugSelectionTarget | null) => {
    setSelectedDebugTarget(target);
    if (target?.kind === "lateral_escape_candidate") {
      setSelectedLateralEscapeCandidateId(target.candidateId ?? target.id);
    }
  };

  useEffect(() => {
    const candidateIds = new Set(
      currentLateralEscapeCandidates
        .map((candidate, index) => candidateId(candidate, index))
        .filter((id) => id.trim() !== ""),
    );
    if (
      selectedLateralEscapeCandidateId != null &&
      !candidateIds.has(selectedLateralEscapeCandidateId)
    ) {
      setSelectedLateralEscapeCandidateId(null);
    }
  }, [currentLateralEscapeCandidates, selectedLateralEscapeCandidateId]);
  const sourceSummary = useMemo(() => {
    const totalRisk = frames.filter(
      (frame) => effectiveRiskSeverity(frame) !== "NONE",
    ).length;
    return `${frames.length} frames / ${totalRisk} risk`;
  }, [frames]);

  const applyLoadedDebugLog = (
    framesToApply: SafetyGuardianDebugFrame[],
    metadata: DebugLogMetadata,
    statusPrefix?: string,
  ) => {
    setFrames(framesToApply);
    setDebugLogMetadata(metadata);
    currentIndexRef.current = 0;
    setCurrentIndex(0);
    setIsPlaying(false);
    setPredictionTimeResetToken((token) => token + 1);
    const prefix = statusPrefix ?? "debug frames loaded";
    setStatus(`${prefix}: ${framesToApply.length} frames`);
  };

  const reloadDebugLog = async () => {
    if (isReloadingDebugLog) {
      return;
    }
    setIsReloadingDebugLog(true);
    setStatus("reloading log...");
    try {
      const loadedLog = await loadDefaultDebugLog();
      applyLoadedDebugLog(loadedLog.frames, loadedLog.metadata, "reloaded");
    } catch (error) {
      setStatus(error instanceof Error ? error.message : String(error));
    } finally {
      setIsReloadingDebugLog(false);
    }
  };

  const handleFile = async (event: ChangeEvent<HTMLInputElement>) => {
    const selected = event.target.files;
    if (selected == null || selected.length === 0) {
      return;
    }
    try {
      const loadedLog = await readDebugFiles(Array.from(selected));
      applyLoadedDebugLog(
        loadedLog.frames,
        loadedLog.metadata,
        loadedLog.metadata.sourcePath,
      );
    } catch (error) {
      setStatus(error instanceof Error ? error.message : String(error));
    }
    event.target.value = "";
  };

  const updateLayer = (key: FlatLayerKey, value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      [key]: value,
    }));
  };

  const updateEgoPredictedTrajectoryEnabled = (value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      egoPredictedTrajectory: {
        ...previous.egoPredictedTrajectory,
        enabled: value,
      },
    }));
  };

  const updateEgoPredictedTrajectoryOccupancyBox = (value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      egoPredictedTrajectory: {
        ...previous.egoPredictedTrajectory,
        occupancyBox: value,
      },
    }));
  };

  const updateYawRatePredictedTrajectoryEnabled = (value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      yawRatePredictedTrajectory: {
        ...previous.yawRatePredictedTrajectory,
        enabled: value,
      },
    }));
  };

  const updateYawRatePredictedTrajectoryOccupancyBox = (value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      yawRatePredictedTrajectory: {
        ...previous.yawRatePredictedTrajectory,
        occupancyBox: value,
      },
    }));
  };

  const updateYawRatePredictedTrajectoryConstOccupancyBox = (
    value: boolean,
  ) => {
    setLayers((previous) => ({
      ...previous,
      yawRatePredictedTrajectory: {
        ...previous.yawRatePredictedTrajectory,
        constOccupancyBox: value,
      },
    }));
  };

  const updateEgoRegionMapEnabled = (value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      egoRegionMap: {
        ...previous.egoRegionMap,
        enabled: value,
      },
    }));
  };

  const updateEgoRegionLayer = (region: EgoRegionName, value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      egoRegionMap: {
        ...previous.egoRegionMap,
        regions: {
          ...previous.egoRegionMap.regions,
          [region]: value,
        },
      },
    }));
  };

  const updateCoarseEnvelopeEnabled = (value: boolean) => {
    setLayers((previous) => ({
      ...previous,
      coarseEnvelope: {
        ...previous.coarseEnvelope,
        enabled: value,
      },
    }));
  };

  const updateCoarseEnvelopeBody = (
    body: "tractor" | "trailer",
    value: boolean,
  ) => {
    setLayers((previous) => ({
      ...previous,
      coarseEnvelope: {
        ...previous.coarseEnvelope,
        [body]: value,
      },
    }));
  };

  const selectFrame = (index: number) => {
    setIsPlaying(false);
    setPredictionTimeResetToken((token) => token + 1);
    const nextIndex = clampIndex(index, frames);
    currentIndexRef.current = nextIndex;
    setCurrentIndex(nextIndex);
  };

  const openTakeoverAnalysis = () => {
    if (frames.length === 0) {
      return;
    }
    const events = takeoverEvents;
    const initialEvent =
      events.find((event) => event.id === selectedTakeoverEventId) ??
      events[0] ??
      null;
    if (initialEvent != null) {
      setSelectedTakeoverEventId(initialEvent.id);
      selectedTakeoverEventIdRef.current = initialEvent.id;
      currentIndexRef.current = initialEvent.startIndex;
      setCurrentIndex(initialEvent.startIndex);
      setIsPlaying(false);
    }
    showTakeoverAnalysisRef.current = true;
    setShowTakeoverAnalysis(true);

    const existing = takeoverWindowRef.current;
    if (existing != null && !existing.closed) {
      existing.focus();
      takeoverChannelRef.current?.postMessage({
        type: "bootstrap",
        series: takeoverSeries,
        events,
        currentIndex: currentIndexRef.current,
        selectedEventId: initialEvent?.id ?? selectedTakeoverEventIdRef.current,
        sourceLabel: debugLogMetadata.sourcePath || "loaded frames",
      } satisfies TakeoverChannelMessage);
      return;
    }

    const popup = window.open(
      takeoverChartsUrl(),
      "sg-takeover-charts",
      takeoverPopupFeatures(),
    );
    takeoverWindowRef.current = popup;
    if (popup == null) {
      setStatus("无法打开独立窗口，请允许浏览器弹窗后重试");
    } else {
      window.setTimeout(() => {
        takeoverChannelRef.current?.postMessage({
          type: "bootstrap",
          series: takeoverSeries,
          events,
          currentIndex: currentIndexRef.current,
          selectedEventId:
            initialEvent?.id ?? selectedTakeoverEventIdRef.current,
          sourceLabel: debugLogMetadata.sourcePath || "loaded frames",
        } satisfies TakeoverChannelMessage);
      }, 300);
    }
  };

  const closeTakeoverAnalysis = () => {
    showTakeoverAnalysisRef.current = false;
    setShowTakeoverAnalysis(false);
    setSelectedTakeoverEventId(null);
    selectedTakeoverEventIdRef.current = null;
    if (takeoverWindowRef.current != null && !takeoverWindowRef.current.closed) {
      takeoverWindowRef.current.close();
    }
    takeoverWindowRef.current = null;
  };

  const toggleTakeoverAnalysis = () => {
    if (showTakeoverAnalysis) {
      closeTakeoverAnalysis();
      return;
    }
    openTakeoverAnalysis();
  };

  const openTaskTimingAnalysis = () => {
    if (frames.length === 0) {
      setStatus("没有可分析的 debug frames");
      return;
    }
    const bootstrap = {
      type: "bootstrap" as const,
      series: buildTaskTimingSeries(frames),
      currentIndex: currentIndexRef.current,
      sourceLabel: debugLogMetadata.sourcePath || "loaded frames",
    } satisfies TaskTimingChannelMessage;
    const existing = taskTimingWindowRef.current;
    if (existing != null && !existing.closed) {
      existing.focus();
      taskTimingChannelRef.current?.postMessage(bootstrap);
      return;
    }
    const popup = window.open(
      taskTimingUrl(),
      "sg-task-timing",
      taskTimingPopupFeatures(),
    );
    taskTimingWindowRef.current = popup;
    if (popup == null) {
      setStatus("无法打开独立窗口，请允许浏览器弹窗后重试");
      return;
    }
    window.setTimeout(() => {
      taskTimingChannelRef.current?.postMessage(bootstrap);
    }, 300);
  };

  const openControlAnalysis = () => {
    const bootstrap = {
      type: "bootstrap" as const,
      series: buildControlAnalysisSeries(frames),
      currentIndex: currentIndexRef.current,
      sourceLabel: debugLogMetadata.sourcePath || "loaded frames",
    } satisfies ControlAnalysisChannelMessage;
    const existing = controlAnalysisWindowRef.current;
    if (existing != null && !existing.closed) {
      existing.focus();
      controlAnalysisChannelRef.current?.postMessage(bootstrap);
      return;
    }
    const popup = window.open(
      controlAnalysisUrl(),
      "sg-control-analysis",
      controlAnalysisPopupFeatures(),
    );
    controlAnalysisWindowRef.current = popup;
    if (popup == null) {
      setStatus("无法打开独立窗口，请允许浏览器弹窗后重试");
      return;
    }
    window.setTimeout(() => {
      controlAnalysisChannelRef.current?.postMessage(bootstrap);
    }, 300);
  };

  const openVirtualScene = () => {
    const popup = window.open(
      virtualSceneUrl(),
      "sg-virtual-scene",
      virtualScenePopupFeatures(),
    );
    if (popup == null) {
      setStatus("无法打开独立窗口，请允许浏览器弹窗后重试");
    } else {
      popup.focus();
    }
  };

  const stepFrame = (direction: number) => {
    selectFrame(currentIndexRef.current + direction);
  };

  const togglePlayback = () => {
    setPredictionTimeResetToken((token) => token + 1);
    setIsPlaying((playing) => !playing);
  };

  useEffect(() => {
    const onKeyDown = (event: KeyboardEvent) => {
      if (
        event.defaultPrevented ||
        event.metaKey ||
        event.ctrlKey ||
        event.altKey
      ) {
        return;
      }
      if (isEditableKeyboardTarget(event.target)) {
        return;
      }
      if (framesLengthRef.current <= 0) {
        return;
      }
      if (event.code === "Space") {
        if (event.repeat) {
          return;
        }
        event.preventDefault();
        setPredictionTimeResetToken((token) => token + 1);
        setIsPlaying((playing) => !playing);
        return;
      }
      if (event.key === "ArrowLeft" || event.key === "ArrowRight") {
        event.preventDefault();
        const direction = event.key === "ArrowLeft" ? -1 : 1;
        setIsPlaying(false);
        setPredictionTimeResetToken((token) => token + 1);
        const nextIndex = clampFrameIndex(
          currentIndexRef.current + direction,
          framesLengthRef.current,
        );
        currentIndexRef.current = nextIndex;
        setCurrentIndex(nextIndex);
      }
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, []);

  const stopFrameStepHold = () => {
    const hold = frameStepHoldRef.current;
    if (hold.holdTimeoutId != null) {
      window.clearTimeout(hold.holdTimeoutId);
      hold.holdTimeoutId = null;
    }
    if (hold.repeatIntervalId != null) {
      window.clearInterval(hold.repeatIntervalId);
      hold.repeatIntervalId = null;
    }
  };

  const startFrameStepHold = (
    direction: number,
    event: PointerEvent<HTMLButtonElement>,
  ) => {
    if (event.button !== 0 || frames.length === 0) {
      return;
    }
    stopFrameStepHold();
    frameStepHoldRef.current.suppressNextClick = false;
    frameStepHoldRef.current.holdTimeoutId = window.setTimeout(() => {
      frameStepHoldRef.current.suppressNextClick = true;
      stepFrame(direction);
      frameStepHoldRef.current.repeatIntervalId = window.setInterval(() => {
        stepFrame(direction);
      }, 100);
    }, 1000);
  };

  const handleFrameStepClick = (direction: number) => {
    if (frameStepHoldRef.current.suppressNextClick) {
      frameStepHoldRef.current.suppressNextClick = false;
      return;
    }
    stepFrame(direction);
  };

  useEffect(() => () => stopFrameStepHold(), []);

  const beginChartPreview = () => {
    if (chartPreviewBaseIndexRef.current == null) {
      chartPreviewBaseIndexRef.current = currentIndexRef.current;
    }
  };

  const previewChartFrame = (index: number) => {
    const nextIndex = clampIndex(index, frames);
    currentIndexRef.current = nextIndex;
    setCurrentIndex(nextIndex);
  };

  const selectChartFrame = (index: number) => {
    chartPreviewBaseIndexRef.current = null;
    selectFrame(index);
  };

  const endChartPreview = () => {
    const baseIndex = chartPreviewBaseIndexRef.current;
    chartPreviewBaseIndexRef.current = null;
    if (baseIndex == null) {
      return;
    }
    const nextIndex = clampIndex(baseIndex, frames);
    currentIndexRef.current = nextIndex;
    setCurrentIndex(nextIndex);
  };

  const showCopyStatus = (message: string) => {
    if (copyStatusTimerRef.current != null) {
      window.clearTimeout(copyStatusTimerRef.current);
    }
    setCopyStatus(message);
    copyStatusTimerRef.current = window.setTimeout(() => {
      setCopyStatus("");
      copyStatusTimerRef.current = null;
    }, 2500);
  };

  const updateDebugCopyRange = (range: DebugCopyRange) => {
    setDebugCopyRange({
      before: Math.max(0, Math.round(range.before)),
      after: Math.max(0, Math.round(range.after)),
    });
  };

  const toggleCopyRangeMode = () => {
    setCopyRangeMode((enabled) => !enabled);
  };

  const copyJsonlFrames = async (
    framesToCopy: SafetyGuardianDebugFrame[],
    copiedLabel: string,
  ) => {
    if (framesToCopy.length === 0) {
      showCopyStatus("nothing to copy");
      return;
    }
    try {
      await writeTextToClipboard(framesToJsonl(framesToCopy));
      showCopyStatus(copiedLabel);
    } catch (error) {
      showCopyStatus(
        error instanceof Error ? error.message : "clipboard copy failed",
      );
    }
  };

  const copyCurrentFrame = () => {
    if (currentFrame == null) {
      showCopyStatus("nothing to copy");
      return;
    }
    void copyJsonlFrames(
      [currentFrame],
      `copied frame ${currentFrame.frame_index}`,
    );
  };

  const copySelectedRange = () => {
    const startFrame =
      frames[currentDebugCopyBounds.startIndex]?.frame_index ?? 0;
    const endFrame = frames[currentDebugCopyBounds.endIndex]?.frame_index ?? 0;
    if (selectedDebugCopyFrames.length === 0) {
      showCopyStatus("nothing to copy");
      return;
    }
    void writeTextToClipboard(framesToJsonl(selectedDebugCopyFrames))
      .then(() => {
        showCopyStatus(`copied frames ${startFrame}-${endFrame}`);
      })
      .catch((error: unknown) => {
        showCopyStatus(
          error instanceof Error ? error.message : "clipboard copy failed",
        );
      });
  };

  useEffect(
    () => () => {
      if (copyStatusTimerRef.current != null) {
        window.clearTimeout(copyStatusTimerRef.current);
      }
    },
    [],
  );

  return (
    <main className="app-shell">
      <section className="topbar">
        <div>
          <h1>SafetyGuardian</h1>
          <div className="subtle">{sourceSummary}</div>
          {displayFrame == null ? null : (
            <div
              className={
                displayFrame.status === "ego_unavailable"
                  ? "display-frame-status warning"
                  : "display-frame-status"
              }
              title={displayFrame.message}
            >
              {displayFrame.status === "ego_unavailable"
                ? "DISPLAY: EGO LOCALIZATION UNAVAILABLE"
                : displayFrame.status === "world"
                  ? "DISPLAY: WORLD"
                  : "DISPLAY: VEHICLE INPUTS → WORLD"}
            </div>
          )}
        </div>
        <div className="debug-log-info" title={debugLogMetadata.sourcePath}>
          <span className="debug-log-label">JSONL</span>
          <span className="debug-log-path">{debugLogMetadata.sourcePath}</span>
          <span className="debug-log-time">
            {debugLogMetadata.timestampKind === "created"
              ? "创建时间"
              : debugLogMetadata.timestampKind === "modified"
                ? "修改时间"
                : "文件时间"}
            ：{formatFileTimestamp(debugLogMetadata.timestamp)}
          </span>
          <button
            className="debug-log-reload"
            disabled={isReloadingDebugLog}
            onClick={() => {
              void reloadDebugLog();
            }}
            title="重新加载 JSONL 日志"
            type="button"
          >
            <RefreshCw
              className={isReloadingDebugLog ? "spinning" : undefined}
              size={14}
            />
            <span>重新加载</span>
          </button>
        </div>
        <div className="toolbar">
          <label className="file-button">
            <Upload size={17} />
            <span>Load</span>
            <input
              accept=".jsonl,.log,application/jsonl,text/plain"
              multiple
              onChange={handleFile}
              type="file"
            />
          </label>
          <button
            className={showTakeoverAnalysis ? "takeover-active" : undefined}
            disabled={frames.length === 0}
            onClick={toggleTakeoverAnalysis}
            title="打开独立窗口：接管时刻 / 转角 / 刹车 / 加速度；主场景叠加 4s 本车轨迹"
            type="button"
          >
            <BarChart3 size={18} />
            <span>接管行为分析</span>
          </button>
          <button
            onClick={openControlAnalysis}
            title="打开独立窗口：跟踪误差 / 转角分解 / 输出转角；可加载 log 文件夹"
            type="button"
          >
            <Gauge size={18} />
            <span>控制分析</span>
          </button>
          <button
            onClick={openVirtualScene}
            title="打开虚拟场景库：配置场景号、触发条件和自车系障碍"
            type="button"
          >
            <Box size={18} />
            <span>虚拟场景</span>
          </button>
          <button
            aria-pressed={showDebugInfo}
            className={showDebugInfo ? "active" : ""}
            onClick={() => setShowDebugInfo((visible) => !visible)}
            title={showDebugInfo ? "收起调试信息" : "打开调试信息"}
            type="button"
          >
            <PanelRight size={18} />
            <span>调试信息</span>
          </button>
          <button
            aria-pressed={showCustomPlots}
            className={showCustomPlots ? "active" : ""}
            onClick={() => setShowCustomPlots((visible) => !visible)}
            title="自定义曲线绘图"
            type="button"
          >
            <LineChart size={18} />
            <span>自定义曲线绘图</span>
          </button>
          <button
            disabled={displayFrame?.frame?.ego?.valid !== true}
            onClick={() => worldViewRef.current?.recenterOnEgo()}
            title="回到自车位置"
            type="button"
          >
            <Home size={18} />
          </button>
          <button
            onClick={() => handleFrameStepClick(-1)}
            onPointerCancel={stopFrameStepHold}
            onPointerDown={(event) => startFrameStepHold(-1, event)}
            onPointerLeave={stopFrameStepHold}
            onPointerUp={stopFrameStepHold}
            title="prev frame (←)"
            type="button"
          >
            <SkipBack size={18} />
          </button>
          <button
            onClick={togglePlayback}
            title={isPlaying ? "pause (Space)" : "play (Space)"}
          >
            {isPlaying ? <Pause size={18} /> : <Play size={18} />}
          </button>
          <button
            onClick={() => handleFrameStepClick(1)}
            onPointerCancel={stopFrameStepHold}
            onPointerDown={(event) => startFrameStepHold(1, event)}
            onPointerLeave={stopFrameStepHold}
            onPointerUp={stopFrameStepHold}
            title="next frame (→)"
            type="button"
          >
            <SkipForward size={18} />
          </button>
          <div className="speed-control" aria-label="playback speed">
            {playbackSpeeds.map((speed) => (
              <button
                className={speed === playbackSpeed ? "active" : ""}
                key={speed}
                onClick={() => setPlaybackSpeed(speed)}
                title={`${speed}x`}
                type="button"
              >
                {speed}x
              </button>
            ))}
          </div>
        </div>
      </section>

      <section
        className={`workbench${showDebugInfo ? " inspector-open" : ""}${showCustomPlots ? " custom-plots-open" : ""}`}
      >
        <aside className="side-panel">
          <div className="panel-block">
            <div className="panel-title">Frame</div>
            <div className="frame-index">
              {currentFrame?.frame_index ?? 0}
              <span>/ {frames.length}</span>
            </div>
            <input
              disabled={frames.length === 0}
              max={maxIndex}
              min={0}
              onChange={(event) =>
                selectFrame(Number.parseInt(event.target.value, 10))
              }
              type="range"
              value={currentIndex}
            />
            <div className="subtle">{status}</div>
          </div>

          <div className="panel-block">
            <div className="panel-title">Playback</div>
            <dl className="kv">
              <div>
                <dt>log time</dt>
                <dd>{formatLogTime(currentLogTimeSec)}</dd>
              </div>
              <div>
                <dt>relative</dt>
                <dd>{formatDurationSec(relativeLogTimeSec)}</dd>
              </div>
              <div>
                <dt>duration</dt>
                <dd>{formatDurationSec(logDurationSec)}</dd>
              </div>
              <div>
                <dt>speed</dt>
                <dd>{playbackSpeed}x real time</dd>
              </div>
            </dl>
          </div>

          <div className="panel-block">
            <div className="panel-title">Layers</div>
            <div className="layer-section-title">Raw Topic Layers</div>
            {rawTopicLayers.map((key) => (
              <label className="layer-toggle" key={key} title={`${layerLabels[key]} (${key})`}>
                <input
                  checked={layers[key]}
                  onChange={(event) => updateLayer(key, event.target.checked)}
                  type="checkbox"
                />
                <span>{renderLayerLabel(layerLabels[key])}</span>
              </label>
            ))}
            <div className="layer-section-title">Derived Analysis</div>
            <label className="layer-toggle">
              <input type="checkbox" checked={layers.obstacleOverlays !== false}
                onChange={(event) => updateLayer("obstacleOverlays", event.target.checked)} />
              <span>障碍物预测与方向</span>
            </label>
            {layers.obstacleOverlays !== false ? obstacleOverlayLayers.map((key) => (
              <label className="layer-toggle" key={key} style={{ paddingLeft: 16 }}>
                <input type="checkbox" checked={layers[key] === true}
                  onChange={(event) => updateLayer(key, event.target.checked)} />
                <span>{renderLayerLabel(layerLabels[key])}</span>
              </label>
            )) : null}
            {derivedLayers.map((key) => (
              <label className="layer-toggle" key={key} title={`${layerLabels[key]} (${key})`}>
                <input
                  checked={layers[key]}
                  onChange={(event) => updateLayer(key, event.target.checked)}
                  type="checkbox"
                />
                <span>{renderLayerLabel(layerLabels[key])}</span>
              </label>
            ))}
            <label
              className="layer-toggle"
              title="yaw_rate_predicted_trajectory (yawRatePredictedTrajectory)"
            >
              <input
                checked={layers.yawRatePredictedTrajectory.enabled}
                onChange={(event) =>
                  updateYawRatePredictedTrajectoryEnabled(event.target.checked)
                }
                type="checkbox"
              />
              <span>{renderLayerLabel("yaw rate + speed prediction")}</span>
            </label>
            {layers.yawRatePredictedTrajectory.enabled ? (
              <>
                <label
                  className="layer-toggle layer-toggle-nested"
                  title="yaw_rate_predicted_trajectory.points occupancy boxes"
                >
                  <input
                    checked={layers.yawRatePredictedTrajectory.occupancyBox}
                    onChange={(event) =>
                      updateYawRatePredictedTrajectoryOccupancyBox(
                        event.target.checked,
                      )
                    }
                    type="checkbox"
                  />
                  <span>{renderLayerLabel("occupancy box")}</span>
                </label>
                <label
                  className="layer-toggle layer-toggle-nested"
                  title="yaw_rate_const_predicted_trajectory.points occupancy boxes (const ω, κ-off)"
                >
                  <input
                    checked={
                      layers.yawRatePredictedTrajectory.constOccupancyBox ===
                      true
                    }
                    onChange={(event) =>
                      updateYawRatePredictedTrajectoryConstOccupancyBox(
                        event.target.checked,
                      )
                    }
                    type="checkbox"
                  />
                  <span>
                    {renderLayerLabel(
                      "occupancy box (old)",
                    )}
                  </span>
                </label>
              </>
            ) : null}
            <label
              className="layer-toggle"
              title="ego_predicted_trajectory (egoPredictedTrajectory)"
            >
              <input
                checked={layers.egoPredictedTrajectory.enabled}
                onChange={(event) =>
                  updateEgoPredictedTrajectoryEnabled(event.target.checked)
                }
                type="checkbox"
              />
              <span>{renderLayerLabel("ego predicted trajectory")}</span>
            </label>
            {layers.egoPredictedTrajectory.enabled ? (
              <label
                className="layer-toggle layer-toggle-nested"
                title="ego_predicted_trajectory.trajectory_samples occupancy boxes"
              >
                <input
                  checked={layers.egoPredictedTrajectory.occupancyBox}
                  onChange={(event) =>
                    updateEgoPredictedTrajectoryOccupancyBox(event.target.checked)
                  }
                  type="checkbox"
                />
                <span>{renderLayerLabel("occupancy box")}</span>
              </label>
            ) : null}
            <label
              className="layer-toggle"
              title="world_model.ego_region_map (egoRegionMap)"
            >
              <input
                checked={layers.egoRegionMap.enabled}
                onChange={(event) => updateEgoRegionMapEnabled(event.target.checked)}
                type="checkbox"
              />
              <span>{renderLayerLabel("world_model · ego region map")}</span>
            </label>
            {layers.egoRegionMap.enabled
              ? EGO_REGION_NAMES.map((region) => (
                  <label
                    className="layer-toggle layer-toggle-nested"
                    key={region}
                    title={`ego_region_map.${region}`}
                  >
                    <input
                      checked={layers.egoRegionMap.regions[region] === true}
                      onChange={(event) =>
                        updateEgoRegionLayer(region, event.target.checked)
                      }
                      type="checkbox"
                    />
                    <span>{renderLayerLabel(EGO_REGION_LABELS[region])}</span>
                  </label>
                ))
              : null}
            <label
              className="layer-toggle"
              title="ego_predicted_trajectory sample coarse envelopes (coarseEnvelope)"
            >
              <input
                checked={layers.coarseEnvelope.enabled}
                onChange={(event) =>
                  updateCoarseEnvelopeEnabled(event.target.checked)
                }
                type="checkbox"
              />
              <span>{renderLayerLabel("coarse envelope (time window)")}</span>
            </label>
            {layers.coarseEnvelope.enabled ? (
              <>
                <label
                  className="layer-toggle layer-toggle-nested"
                  title="tractor_coarse_envelope"
                >
                  <input
                    checked={layers.coarseEnvelope.tractor}
                    onChange={(event) =>
                      updateCoarseEnvelopeBody("tractor", event.target.checked)
                    }
                    type="checkbox"
                  />
                  <span>{renderLayerLabel("tractor coarse envelope")}</span>
                </label>
                <label
                  className="layer-toggle layer-toggle-nested"
                  title="trailer_coarse_envelope"
                >
                  <input
                    checked={layers.coarseEnvelope.trailer}
                    onChange={(event) =>
                      updateCoarseEnvelopeBody("trailer", event.target.checked)
                    }
                    type="checkbox"
                  />
                  <span>{renderLayerLabel("trailer coarse envelope")}</span>
                </label>
              </>
            ) : null}
            <div className="layer-section-title">View</div>
            {viewLayers.map((key) => (
              <label className="layer-toggle" key={key} title={`${layerLabels[key]} (${key})`}>
                <input
                  checked={layers[key]}
                  onChange={(event) => updateLayer(key, event.target.checked)}
                  type="checkbox"
                />
                <span>{renderLayerLabel(layerLabels[key])}</span>
              </label>
            ))}
          </div>
        </aside>

        <section className="main-panel">
          <PixiWorldView
            currentIndex={currentIndex}
            frame={displayFrame?.frame ?? null}
            frames={frames}
            infoFrame={currentFrame}
            isPlaying={isPlaying}
            layers={layers}
            onSelectDebugTarget={handleDebugTargetSelect}
            onSelectFrame={selectFrame}
            predictionTimeResetToken={predictionTimeResetToken}
            ref={worldViewRef}
            selectedLateralEscapeCandidateId={activeLateralEscapeCandidateId}
            takeoverPathOverlay={takeoverPathOverlay}
            kinematicPredictOverlay={kinematicPredictOverlay}
          />
          <RiskChart
            reviewContext={workbenchReplay()?.sourcePath === debugLogMetadata.sourcePath ? workbenchReplay() ?? undefined : undefined}
            copyRangeMode={copyRangeMode}
            copyStatus={copyStatus}
            currentIndex={currentIndex}
            debugCopyRange={debugCopyRange}
            frames={frames}
            onCopyCurrentFrame={copyCurrentFrame}
            onCopySelectedRange={copySelectedRange}
            onDebugCopyRangeChange={updateDebugCopyRange}
            onPreviewEnd={endChartPreview}
            onPreviewFrame={previewChartFrame}
            onPreviewStart={beginChartPreview}
            onSelectFrame={selectChartFrame}
            onToggleCopyRangeMode={toggleCopyRangeMode}
            selectedCopySizeText={selectedDebugCopySizeText}
          />
        </section>

        {showDebugInfo ? (
          <InspectorPanel
            frames={frames}
            currentIndex={currentIndex}
            onSelectFrame={selectFrame}
            accelerationObstacleId={accelerationObstacleId}
            onSelectAccelerationObstacle={setAccelerationObstacleId}
            activeLateralEscapeCandidateId={activeLateralEscapeCandidateId}
            currentFrame={currentFrame}
            onOpenTaskTiming={openTaskTimingAnalysis}
            onSelectLateralEscapeCandidate={(id) => {
              setIsPlaying(false);
              setSelectedLateralEscapeCandidateId(id);
            }}
          />
        ) : null}
        {showCustomPlots ? (
          <CustomPlotPanel
            currentIndex={currentIndex}
            frames={frames}
            onClose={() => setShowCustomPlots(false)}
            onSelectFrame={selectFrame}
          />
        ) : null}
      </section>
    </main>
  );
}
