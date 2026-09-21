import { SafetyGuardianDebugFrame } from "../data/debugFrame";
import {
  resolveEgoWorldPoseFromDebugFrame,
  worldToEgoLocal,
} from "../scene/egoViewTransform";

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
  /** Filtered d(steer_angle)/dt after light pre/post EMA, deg/s. */
  steeringRateDegps: Array<number | null>;
  steeringTorqueNm: Array<number | null>;
  brakePedalPercent: Array<number | null>;
  brakeCmd: Array<number | null>;
  accelerationActualMps2: Array<number | null>;
  /** /pnc/control ControlCommand.decelerate when decelerate_isvalid. */
  controlDecelerateMps2: Array<number | null>;
  lateralAccelerationMps2: Array<number | null>;
  yawRateDegps: Array<number | null>;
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

/** Light causal EMA; holds last state across short null gaps (no restart). */
function lightEmaSeries(
  values: Array<number | null>,
  alpha: number,
): Array<number | null> {
  const out: Array<number | null> = new Array(values.length).fill(null);
  let filtered: number | null = null;
  values.forEach((value, index) => {
    if (value == null || !Number.isFinite(value)) {
      // Hold last filtered value so downstream charts stay continuous.
      out[index] = filtered;
      return;
    }
    filtered =
      filtered == null ? value : filtered + alpha * (value - filtered);
    out[index] = filtered;
  });
  return out;
}

function forwardFillSeries(
  values: Array<number | null>,
): Array<number | null> {
  const out: Array<number | null> = new Array(values.length).fill(null);
  let last: number | null = null;
  values.forEach((value, index) => {
    if (value != null && Number.isFinite(value)) {
      last = value;
    }
    out[index] = last;
  });
  return out;
}

/**
 * Light-filter steer angle → differentiate vs time → light-filter rate (deg/s).
 * Keeps the series continuous: tiny/zero dt holds last rate; nulls are held/filled.
 * alpha closer to 1 = lighter filter (less lag / less distortion).
 */
export function computeSteeringRateDegps(
  steeringActualDeg: Array<number | null>,
  timestampSec: number[],
  preAlpha = 0.62,
  postAlpha = 0.68,
): Array<number | null> {
  const smoothed = lightEmaSeries(steeringActualDeg, preAlpha);
  const rate: Array<number | null> = new Array(smoothed.length).fill(null);
  let prevValue: number | null = null;
  let prevTime: number | null = null;
  let lastRate: number | null = null;
  smoothed.forEach((value, index) => {
    const time = timestampSec[index];
    if (
      value == null ||
      !Number.isFinite(value) ||
      time == null ||
      !Number.isFinite(time)
    ) {
      rate[index] = lastRate;
      return;
    }
    if (prevValue != null && prevTime != null) {
      const dt = time - prevTime;
      if (dt > 1e-3 && dt < 1.0) {
        lastRate = (value - prevValue) / dt;
        rate[index] = lastRate;
        prevValue = value;
        prevTime = time;
        return;
      }
      // Duplicate / tiny / inverted dt: hold last rate, do not break the line.
      rate[index] = lastRate;
      if (dt >= 1e-3) {
        prevValue = value;
        prevTime = time;
      }
      return;
    }
    prevValue = value;
    prevTime = time;
    rate[index] = lastRate;
  });
  return forwardFillSeries(lightEmaSeries(rate, postAlpha));
}

function hnpStatusName(frame: SafetyGuardianDebugFrame): string {
  const named = frame.ego?.hnp_status_name;
  if (typeof named === "string" && named.trim().length > 0) {
    return named.trim();
  }
  const code = frame.ego?.hnp_work_status;
  return code == null ? "UNKNOWN" : String(code);
}

export function hnpStatusCode(frame: SafetyGuardianDebugFrame): number | null {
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
  const timestampSec = frames.map(
    (frame) => finite(frame.timestamp_sec) ?? Number.NaN,
  );
  const steeringActualDeg = frames.map((frame) =>
    finite(frame.control_status?.steering_actual_deg),
  );
  return {
    frameIndex: frames.map((frame) => frame.frame_index),
    timestampSec,
    relativeTimeSec: frames.map((frame) => {
      const stamp = finite(frame.timestamp_sec);
      return stamp == null ? Number.NaN : stamp - t0;
    }),
    speedKph: frames.map((frame) => {
      const speedMps = finite(frame.ego?.speed_mps);
      return speedMps == null ? null : speedMps * 3.6;
    }),
    hnpStatusCode: frames.map((frame) => hnpStatusCode(frame)),
    steeringActualDeg,
    steeringRateDegps: computeSteeringRateDegps(steeringActualDeg, timestampSec),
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
      finite(frame.ego?.acceleration_mps2),
    ),
    controlDecelerateMps2: frames.map((frame) => {
      if (frame.control_status?.decelerate_isvalid === false) {
        return null;
      }
      return finite(frame.control_status?.decelerate_mps2);
    }),
    lateralAccelerationMps2: frames.map((frame) => {
      const yawRateRadps = finite(frame.ego?.yaw_rate_radps);
      const speedMps = finite(frame.ego?.speed_mps);
      if (yawRateRadps == null || speedMps == null) {
        return null;
      }
      // a_y ≈ ω × v (rad/s × m/s → m/s²)
      return yawRateRadps * speedMps;
    }),
    yawRateDegps: frames.map((frame) => {
      const yaw = finite(frame.ego?.yaw_rate_radps);
      return yaw == null ? null : (yaw * 180.0) / Math.PI;
    }),
    hnpStatus: frames.map((frame) => hnpStatusName(frame)),
  };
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
  const origin = resolveEgoWorldPoseFromDebugFrame(frames[start]);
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
    const pose = resolveEgoWorldPoseFromDebugFrame(frame);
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
