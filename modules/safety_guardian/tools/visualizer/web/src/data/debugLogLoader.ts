import {
  DEBUG_FRAME_SCHEMA,
  SafetyGuardianDebugFrame,
} from "./debugFrame";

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

export function parseDebugJsonl(text: string): SafetyGuardianDebugFrame[] {
  const frames: SafetyGuardianDebugFrame[] = [];
  const lines = text.split(/\r?\n/);
  for (let i = 0; i < lines.length; ++i) {
    const line = lines[i].trim();
    if (line.length === 0 || line.startsWith("#")) {
      continue;
    }
    let parsed: SafetyGuardianDebugFrame;
    try {
      parsed = JSON.parse(line) as SafetyGuardianDebugFrame;
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      throw new Error(`line ${i + 1}: ${message}`);
    }
    if (parsed.schema !== DEBUG_FRAME_SCHEMA) {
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

function responseMetadata(response: Response): DebugLogMetadata {
  const createdAt = response.headers.get("x-file-created-at");
  const modifiedAt = response.headers.get("last-modified");
  return {
    sourcePath: DEFAULT_DEBUG_LOG_PATH,
    timestamp: modifiedAt ?? createdAt,
    timestampKind: modifiedAt != null ? "modified" : createdAt != null ? "created" : "unknown",
  };
}

export async function loadDefaultDebugLog(): Promise<LoadedDebugLog> {
  const response = await fetch(DEFAULT_DEBUG_LOG_URL, { cache: "no-store" });
  if (!response.ok) {
    return {
      frames: [],
      metadata: {
        sourcePath: DEFAULT_DEBUG_LOG_PATH,
        timestamp: null,
        timestampKind: "unknown",
      },
    };
  }
  return {
    frames: parseDebugJsonl(await response.text()),
    metadata: responseMetadata(response),
  };
}

export function readDebugFile(file: File): Promise<SafetyGuardianDebugFrame[]> {
  return new Promise((resolve, reject) => {
    const reader = new FileReader();
    reader.onload = () => {
      try {
        resolve(parseDebugJsonl(String(reader.result ?? "")));
      } catch (error) {
        reject(error);
      }
    };
    reader.onerror = () => reject(reader.error);
    reader.readAsText(file);
  });
}
