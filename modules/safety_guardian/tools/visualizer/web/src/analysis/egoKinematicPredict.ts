import { SafetyGuardianDebugFrame } from "../data/debugFrame";

export const DEFAULT_EGO_KINEMATIC_PREDICT_SEC = 8;
export const EGO_KINEMATIC_PREDICT_DT_SEC = 0.1;

export interface EgoKinematicPredictPoint {
  x: number;
  y: number;
  heading: number;
  speedMps: number;
  relativeTimeSec: number;
}

function finite(value: number | null | undefined): number | null {
  return Number.isFinite(value) ? Number(value) : null;
}

/** Lon accel: prefer localization ego.acceleration_mps2. */
export function readLonAccelMps2(
  frame: SafetyGuardianDebugFrame | null | undefined,
): number | null {
  if (frame == null) {
    return null;
  }
  const fromEgo = finite(frame.ego?.acceleration_mps2);
  if (fromEgo != null) {
    return fromEgo;
  }
  return finite(frame.control_status?.acceleration_actual_mps2);
}

/** Lat accel: prefer yaw_rate × v; fallback localization lateral. */
export function readLatAccelMps2(
  frame: SafetyGuardianDebugFrame | null | undefined,
  speedMps: number | null,
): number | null {
  if (frame == null) {
    return null;
  }
  const yaw = finite(frame.ego?.yaw_rate_radps);
  if (yaw != null && speedMps != null) {
    return yaw * speedMps;
  }
  return finite(frame.ego?.lateral_acceleration_mps2);
}

/**
 * Constant a_lon / a_lat bicycle-style integration in current ego frame.
 * Starts at (0,0) with heading 0; ω = a_lat / v each step.
 */
export function predictEgoKinematicPath(
  frame: SafetyGuardianDebugFrame | null | undefined,
  horizonSec: number,
  dtSec = EGO_KINEMATIC_PREDICT_DT_SEC,
): EgoKinematicPredictPoint[] {
  if (frame == null || !Number.isFinite(horizonSec) || horizonSec <= 0) {
    return [];
  }
  const speed0 = finite(frame.ego?.speed_mps);
  const aLon = readLonAccelMps2(frame);
  const aLat = readLatAccelMps2(frame, speed0);
  if (speed0 == null || aLon == null || aLat == null) {
    return [];
  }

  const dt = Math.max(0.02, dtSec);
  const points: EgoKinematicPredictPoint[] = [
    {
      x: 0,
      y: 0,
      heading: 0,
      speedMps: Math.max(0, speed0),
      relativeTimeSec: 0,
    },
  ];

  let x = 0;
  let y = 0;
  let heading = 0;
  let v = Math.max(0, speed0);
  let t = 0;
  const eps = 0.2;

  while (t + dt <= horizonSec + 1e-9) {
    const omega = Math.abs(v) > eps ? aLat / v : 0;
    v = Math.max(0, v + aLon * dt);
    heading += omega * dt;
    x += v * Math.cos(heading) * dt;
    y += v * Math.sin(heading) * dt;
    t += dt;
    points.push({
      x,
      y,
      heading,
      speedMps: v,
      relativeTimeSec: t,
    });
  }

  return points;
}
