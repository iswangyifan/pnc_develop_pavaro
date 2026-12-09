import {
  DEBUG_FRAME_SCHEMA,
  SafetyGuardianDebugFrame,
  TrajectoryTrackingControlDebug,
} from "./debugFrame";
import { workbenchReplay, decompressWorkbenchLog } from "./workbenchReplay";

export interface DebugLogMetadata {
  sourcePath: string;
  timestamp: string | null;
  timestampKind: "created" | "modified" | "unknown";
}

export interface LoadedDebugLog {
  frames: SafetyGuardianDebugFrame[];
  metadata: DebugLogMetadata;
}

export function normalizeDebugFrameCompatibility(
  frame: SafetyGuardianDebugFrame,
): SafetyGuardianDebugFrame {
  const codriver = frame.safety_codriver;
  if (codriver != null && codriver.control_permission == null &&
      codriver.control_authority != null) {
    codriver.control_permission = codriver.control_authority;
  }
  return frame;
}

export function extractJsonObject(line: string): string | null {
  const start = line.indexOf("{");
  if (start < 0) {
    return null;
  }
  let depth = 0;
  let inString = false;
  let escape = false;
  for (let i = start; i < line.length; ++i) {
    const ch = line[i];
    if (inString) {
      if (escape) {
        escape = false;
        continue;
      }
      if (ch === "\\") {
        escape = true;
        continue;
      }
      if (ch === "\"") {
        inString = false;
      }
      continue;
    }
    if (ch === "\"") {
      inString = true;
      continue;
    }
    if (ch === "{") {
      depth += 1;
    } else if (ch === "}") {
      depth -= 1;
      if (depth === 0) {
        return line.slice(start, i + 1);
      }
    }
  }
  return null;
}

const SG_CONTROL_BOOL_KEYS = new Set([
  "evaluated",
  "tracking_valid",
  "steering_clamped",
  "steering_rate_clamped",
  "stop_flg",
  "activation_seeded",
]);

export function parseSgControlLogLine(
  line: string,
): SafetyGuardianDebugFrame | null {
  const marker = "SG_CONTROL";
  const markerIndex = line.indexOf(marker);
  if (markerIndex < 0) {
    return null;
  }
  const rest = line.slice(markerIndex + marker.length).trim();
  if (rest.startsWith("{")) {
    return null;
  }
  const tracking: Record<string, boolean | number | string> = {};
  const pairRe = /(\w+)=("(?:\\.|[^"])*"|[^\s]+)/g;
  let frameIndex = 0;
  let timestampSec = 0;
  let actionSteering: number | null = null;
  let actionSteeringRate: number | null = null;
  for (let match = pairRe.exec(rest); match != null; match = pairRe.exec(rest)) {
    const key = match[1];
    let raw = match[2];
    if (raw.startsWith("\"") && raw.endsWith("\"")) {
      raw = raw.slice(1, -1);
      if (key === "rejection_reason") {
        tracking[key] = raw;
      }
      continue;
    }
    if (key === "seq") {
      frameIndex = Number(raw);
      continue;
    }
    const numeric = Number(raw);
    if (key === "action_steering") {
      actionSteering = numeric;
      continue;
    }
    if (key === "action_steering_rate") {
      actionSteeringRate = numeric;
      continue;
    }
    if (key === "timestamp_sec") {
      timestampSec = numeric;
    }
    if (SG_CONTROL_BOOL_KEYS.has(key)) {
      tracking[key] = raw === "1" || raw === "true";
      continue;
    }
    if (Number.isFinite(numeric)) {
      tracking[key] = numeric;
    }
  }
  return {
    schema: DEBUG_FRAME_SCHEMA,
    frame_index: frameIndex,
    timestamp_sec: timestampSec,
    ego: {
      valid: false,
      x: null,
      y: null,
      heading: null,
      speed_mps: null,
      polygon: [],
    },
    planning_trajectory: [],
    yaw_rate_predicted_trajectory: { valid: false, points: [] },
    yaw_rate_const_predicted_trajectory: { valid: false, points: [] },
    ego_lane_centerline_trajectory: { valid: false, points: [] },
    prediction_obstacles: [],
    occ_polygons: [],
    risk: { severity: "NONE", source: "NONE", reason: "" },
    action: {
      emergency_brake: false,
      emergency_steering: false,
      decelerate_isvalid: false,
      steering_isvalid: false,
      decelerate: null,
      steering: actionSteering,
      steering_rate: actionSteeringRate,
    },
    trajectory_tracking_control: tracking as TrajectoryTrackingControlDebug,
  };
}

export function parseDebugJsonl(
  text: string,
  options?: { lenient?: boolean },
): SafetyGuardianDebugFrame[] {
  const lenient = options?.lenient === true;
  const frames: SafetyGuardianDebugFrame[] = [];
  const lines = text.split(/\r?\n/);
  for (let i = 0; i < lines.length; ++i) {
    const line = lines[i].trim();
    if (line.length === 0 || line.startsWith("#")) {
      continue;
    }
    if (lenient) {
      const fromLog = parseSgControlLogLine(line);
      if (fromLog != null) {
        frames.push(fromLog);
        continue;
      }
    }
    const payload = line.startsWith("{") ? line : extractJsonObject(line);
    if (payload == null) {
      if (lenient || !line.startsWith("{")) {
        continue;
      }
      throw new Error(`line ${i + 1}: missing JSON object`);
    }
    let parsed: SafetyGuardianDebugFrame;
    try {
      parsed = JSON.parse(payload) as SafetyGuardianDebugFrame;
    } catch (error) {
      if (lenient || !line.startsWith("{")) {
        continue;
      }
      const message = error instanceof Error ? error.message : String(error);
      throw new Error(`line ${i + 1}: ${message}`);
    }
    if (parsed.schema !== DEBUG_FRAME_SCHEMA) {
      if (lenient || !line.startsWith("{")) {
        continue;
      }
      throw new Error(`line ${i + 1}: unsupported schema ${parsed.schema}`);
    }
    frames.push(normalizeDebugFrameCompatibility(parsed));
  }
  return frames;
}

export const DEFAULT_DEBUG_LOG_URL =
  "/log/safety_guardian_logsim_debug_frame.jsonl";

export const DEFAULT_DEBUG_LOG_PATH =
  "output/acu-linux-x86_64/debug/pnc/log/safety_guardian_logsim_debug_frame.jsonl";

function responseMetadata(
  response: Response,
  sourcePath: string,
): DebugLogMetadata {
  const createdAt = response.headers.get("x-file-created-at");
  const modifiedAt = response.headers.get("last-modified");
  return {
    sourcePath,
    timestamp: modifiedAt ?? createdAt,
    timestampKind: modifiedAt != null ? "modified" : createdAt != null ? "created" : "unknown",
  };
}

async function fetchDebugLog(
  url: string,
  sourcePath: string,
): Promise<LoadedDebugLog | null> {
  const response = await fetch(url, { cache: "no-store" });
  if (!response.ok) {
    return null;
  }
  const frames = parseDebugJsonl(await response.text(), { lenient: true });
  if (frames.length === 0) {
    return null;
  }
  return {
    frames,
    metadata: responseMetadata(response, sourcePath),
  };
}

export async function loadDefaultDebugLog(): Promise<LoadedDebugLog> {
  const embedded = workbenchReplay();
  if (embedded) {
    return { frames: parseDebugJsonl(await decompressWorkbenchLog(embedded)),
      metadata: { sourcePath: embedded.sourcePath, timestamp: null, timestampKind: "unknown" } };
  }
  const full = await fetchDebugLog(DEFAULT_DEBUG_LOG_URL, DEFAULT_DEBUG_LOG_PATH);
  if (full != null) {
    return full;
  }
  return {
    frames: [],
    metadata: {
      sourcePath: DEFAULT_DEBUG_LOG_PATH,
      timestamp: null,
      timestampKind: "unknown",
    },
  };
}

export function debugLogRank(fileName: string): number {
  const name = fileName.toLowerCase();
  if (name.includes("debug_frame") && name.endsWith(".jsonl")) {
    return 0;
  }
  if (name.includes("safety_guardian") && name.endsWith(".log")) {
    return 1;
  }
  if (name.endsWith(".jsonl")) {
    return 2;
  }
  if (name.endsWith(".log")) {
    return 3;
  }
  return 9;
}

export function pickPreferredDebugLogFile(files: File[]): File | null {
  const ranked = Array.from(files)
    .map((file) => ({ file, rank: debugLogRank(file.name) }))
    .filter((item) => item.rank < 9)
    .sort((a, b) => a.rank - b.rank || b.file.size - a.file.size);
  return ranked[0]?.file ?? null;
}

export function readDebugFile(file: File): Promise<SafetyGuardianDebugFrame[]> {
  const lenient = !file.name.toLowerCase().endsWith(".jsonl") ||
    file.name.toLowerCase().endsWith(".log");
  return new Promise((resolve, reject) => {
    const reader = new FileReader();
    reader.onload = () => {
      try {
        resolve(parseDebugJsonl(String(reader.result ?? ""), { lenient }));
      } catch (error) {
        reject(error);
      }
    };
    reader.onerror = () => reject(reader.error);
    reader.readAsText(file);
  });
}

export async function readDebugFiles(
  files: File[],
): Promise<LoadedDebugLog> {
  const file = pickPreferredDebugLogFile(files);
  if (file == null) {
    throw new Error("未找到 debug_frame jsonl 或可抽取 SG_CONTROL 的 log");
  }
  const frames = await readDebugFile(file);
  return {
    frames,
    metadata: {
      sourcePath: file.webkitRelativePath || file.name,
      timestamp:
        Number.isFinite(file.lastModified) && file.lastModified > 0
          ? new Date(file.lastModified).toISOString()
          : null,
      timestampKind: "modified",
    },
  };
}
