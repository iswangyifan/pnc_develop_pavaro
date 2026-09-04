import { SafetyGuardianDebugFrame } from "../data/debugFrame";
import { worldToEgoLocal } from "../scene/egoViewTransform";

export const TAKEOVER_HORIZON_SEC = 4;

export interface TakeoverEvent {
  id: string;
  startIndex: number;
  startFrameIndex: number;
  startTimestampSec: number;
  fromStatus: string;
  toStatus: string;
  /** Absolute time of the last frame included in the 4s post-takeover path. */
  pathEndTimestampSec: number;
  pathEndIndex: number;
}

export interface TakeoverSeries {
  frameIndex: number[];
  timestampSec: number[];
  relativeTimeSec: number[];
  hnpStatusCode: Array<number | null>;
  speedKph: Array<number | null>;
  steeringActualDeg: Array<number | null>;
  steeringTorqueNm: Array<number | null>;
  brakePedalPercent: Array<number | null>;
  brakeCmd: Array<number | null>;
  accelerationActualMps2: Array<number | null>;
  hnpStatus: string[];
}

export interface TakeoverPathPoint {
  x: number;
  y: number;
  heading: number | null;
  frameArrayIndex: number;
  timestampSec: number;
}

function finite(value: number | null | undefined): number | null {
  return Number.isFinite(value) ? Number(value) : null;
}

function hnpStatusName(frame: SafetyGuardianDebugFrame): string {
  const named = frame.ego?.hnp_status_name;
  if (typeof named === "string" && named.trim().length > 0) {
    return named.trim();
  }
  const code = frame.ego?.hnp_work_status;
  return code == null ? "UNKNOWN" : String(code);
}

function hnpStatusCode(frame: SafetyGuardianDebugFrame): number | null {
  const code = frame.ego?.hnp_work_status;
  if (typeof code === "number" && Number.isFinite(code)) {
    return code;
  }
  const named = hnpStatusName(frame);
  switch (named) {
    case "HNP_OFF":
      return 0;
    case "HNP_REJECT":
      return 1;
    case "HNP_READY":
      return 2;
    case "HNP_CONTROL":
      return 3;
    case "HNP_MRM_1":
      return 4;
    case "HNP_MRM_2":
      return 5;
    case "HNP_MRM_3":
      return 6;
    case "HNP_FAILURE":
      return 7;
    default:
      return null;
  }
}

export const HNP_STATUS_LABELS: Record<number, string> = {
  0: "OFF",
  1: "REJECT",
  2: "READY",
  3: "CONTROL",
  4: "MRM_1",
  5: "MRM_2",
  6: "MRM_3",
  7: "FAILURE",
};

/** Leave autonomous control: HNP_CONTROL -> anything else. */
export function isTakeoverTransition(fromStatus: string, toStatus: string): boolean {
  return fromStatus === "HNP_CONTROL" && toStatus !== "HNP_CONTROL";
}

export function detectTakeoverEvents(
  frames: SafetyGuardianDebugFrame[],
): TakeoverEvent[] {
  const events: TakeoverEvent[] = [];
  let previous: string | null = null;
  frames.forEach((frame, index) => {
    const status = hnpStatusName(frame);
    if (previous != null && isTakeoverTransition(previous, status)) {
      const startTimestampSec = finite(frame.timestamp_sec) ?? 0;
      let pathEndIndex = index;
      let pathEndTimestampSec = startTimestampSec;
      for (let cursor = index; cursor < frames.length; ++cursor) {
        const stamp = finite(frames[cursor]?.timestamp_sec);
        if (stamp == null) {
          continue;
        }
        if (stamp - startTimestampSec > TAKEOVER_HORIZON_SEC) {
          break;
        }
        pathEndIndex = cursor;
        pathEndTimestampSec = stamp;
      }
      events.push({
        id: `takeover-${index}-${frame.frame_index}`,
        startIndex: index,
        startFrameIndex: frame.frame_index,
        startTimestampSec,
        fromStatus: previous,
        toStatus: status,
        pathEndTimestampSec,
        pathEndIndex,
      });
    }
    previous = status;
  });
  return events;
}

export function buildTakeoverSeries(
  frames: SafetyGuardianDebugFrame[],
): TakeoverSeries {
  const t0 = finite(frames[0]?.timestamp_sec) ?? 0;
  return {
    frameIndex: frames.map((frame) => frame.frame_index),
    timestampSec: frames.map((frame) => finite(frame.timestamp_sec) ?? Number.NaN),
    relativeTimeSec: frames.map((frame) => {
      const stamp = finite(frame.timestamp_sec);
      return stamp == null ? Number.NaN : stamp - t0;
    }),
    speedKph: frames.map((frame) => {
      const speedMps = finite(frame.ego?.speed_mps);
      return speedMps == null ? null : speedMps * 3.6;
    }),
    hnpStatusCode: frames.map((frame) => hnpStatusCode(frame)),
    steeringActualDeg: frames.map((frame) =>
      finite(frame.control_status?.steering_actual_deg),
    ),
    steeringTorqueNm: frames.map((frame) =>
      finite(frame.control_status?.steering_torque_nm),
    ),
    brakePedalPercent: frames.map((frame) => {
      const pedal = finite(frame.control_status?.brake_pedal_percent);
      if (pedal != null) {
        return pedal;
      }
      return finite(frame.control_status?.brake_pedal_actual);
    }),
    brakeCmd: frames.map((frame) =>
      frame.control_status?.brake_cmd == null
        ? null
        : frame.control_status.brake_cmd
          ? 1
          : 0,
    ),
    accelerationActualMps2: frames.map((frame) =>
      finite(frame.control_status?.acceleration_actual_mps2),
    ),
    hnpStatus: frames.map((frame) => hnpStatusName(frame)),
  };
}

function egoWorldPose(
  frame: SafetyGuardianDebugFrame | undefined,
): { x: number; y: number; heading: number } | null {
  if (frame == null) {
    return null;
  }
  const history = frame.ego_history_path?.points ?? [];
  if (history.length > 0) {
    const last = history[history.length - 1];
    const x = finite(last?.x);
    const y = finite(last?.y);
    const heading = finite(last?.theta);
    if (x != null && y != null) {
      return { x, y, heading: heading ?? 0 };
    }
  }
  const x = finite(frame.ego?.x);
  const y = finite(frame.ego?.y);
  const heading = finite(frame.ego?.heading);
  if (frame.ego?.valid === true && x != null && y != null) {
    return { x, y, heading: heading ?? 0 };
  }
  return null;
}

export function buildTakeoverPath(
  frames: SafetyGuardianDebugFrame[],
  event: TakeoverEvent | null | undefined,
): TakeoverPathPoint[] {
  if (event == null || frames.length === 0) {
    return [];
  }
  return buildFutureEgoPath(frames, event.startIndex, TAKEOVER_HORIZON_SEC);
}

/**
 * Actual ego path from startIndex forward for horizonSec.
 * Points are expressed in the start-frame ego-local frame so they render
 * correctly when debug ego.x/y are vehicle-origin (0,0).
 */
export function buildFutureEgoPath(
  frames: SafetyGuardianDebugFrame[],
  startIndex: number,
  horizonSec: number,
): TakeoverPathPoint[] {
  if (frames.length === 0) {
    return [];
  }
  const start = Math.max(0, Math.min(frames.length - 1, startIndex));
  const origin = egoWorldPose(frames[start]);
  const startStamp = finite(frames[start]?.timestamp_sec);
  if (origin == null || startStamp == null) {
    return [];
  }
  const horizon = Math.max(0, horizonSec);
  const points: TakeoverPathPoint[] = [];
  let lastLocal: { x: number; y: number } | null = null;
  for (let index = start; index < frames.length; ++index) {
    const frame = frames[index];
    const stamp = finite(frame?.timestamp_sec);
    if (stamp == null) {
      continue;
    }
    if (stamp - startStamp > horizon + 1e-9) {
      break;
    }
    const pose = egoWorldPose(frame);
    if (pose == null) {
      continue;
    }
    const local = worldToEgoLocal(pose, origin);
    // Skip exact duplicates so a stuck localization does not collapse the path.
    if (
      lastLocal != null &&
      Math.hypot(local.x - lastLocal.x, local.y - lastLocal.y) < 1e-3
    ) {
      if (points.length > 0) {
        points[points.length - 1] = {
          x: local.x,
          y: local.y,
          heading: pose.heading - origin.heading,
          frameArrayIndex: index,
          timestampSec: stamp,
        };
      }
      continue;
    }
    lastLocal = local;
    points.push({
      x: local.x,
      y: local.y,
      heading: pose.heading - origin.heading,
      frameArrayIndex: index,
      timestampSec: stamp,
    });
  }
  return points;
}

export function formatTakeoverTime(event: TakeoverEvent, frames: SafetyGuardianDebugFrame[]): string {
  const t0 = finite(frames[0]?.timestamp_sec);
  if (t0 == null) {
    return `frame ${event.startFrameIndex}`;
  }
  return `t+${(event.startTimestampSec - t0).toFixed(2)}s · frame ${event.startFrameIndex}`;
}
