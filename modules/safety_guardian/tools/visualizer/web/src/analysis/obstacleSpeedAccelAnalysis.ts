import { SafetyGuardianDebugFrame } from "../data/debugFrame";

export interface ObstacleAccelerationSample {
  frameIndex: number;
  time: number;
  acceleration: number | null;
}

export interface ObstacleYawRateSample {
  frameIndex: number;
  time: number;
  yawRateDegps: number | null;
}

type DebugObstacle = NonNullable<SafetyGuardianDebugFrame["prediction_obstacles"]>[number];

// uint32 -1: OCC-only perception entries (fusion_state 8/10) without a track id.
const INVALID_OBSTACLE_ID = 4294967295;

// Selectable targets carry the acceleration field and a real track: OCC-consumed
// or zero-size entries are shown as invalid_geometry and never get a filter.
export function isObstacleAccelerationCandidate(obstacle: DebugObstacle): boolean {
  return obstacle.tangential_accel_mps2 !== undefined &&
    obstacle.id !== INVALID_OBSTACLE_ID &&
    obstacle.classification !== "invalid_geometry";
}

export function obstacleAccelerationCandidateIds(
  frame: SafetyGuardianDebugFrame | null | undefined,
): number[] {
  const ids = (frame?.prediction_obstacles ?? [])
    .filter(isObstacleAccelerationCandidate)
    .map((obstacle) => obstacle.id);
  return [...new Set(ids)];
}

export function resolveObstacleAccelerationTarget(
  frame: SafetyGuardianDebugFrame | null | undefined, selectedId: number | null,
): number | null {
  // A missing observation does not mean that the user's target has changed.
  return selectedId ?? obstacleAccelerationCandidateIds(frame)[0] ?? null;
}

export function buildObstacleAccelerationSeries(
  frames: SafetyGuardianDebugFrame[], id: number,
): ObstacleAccelerationSample[] {
  if (!frames.some((frame) => frame.prediction_obstacles?.some(
    (obstacle) => obstacle.id === id && obstacle.tangential_accel_mps2 !== undefined,
  ))) return [];
  return frames.flatMap((frame, frameIndex) => {
    const obstacle = (frame.prediction_obstacles ?? []).find((item) => item.id === id);
    const time = frame.timestamp_sec;
    if (time == null || !Number.isFinite(time)) return [];
    // Explicit gaps keep the chart from connecting across a missing target.
    const value = obstacle?.tangential_accel_mps2;
    return [{ frameIndex, time,
      acceleration: value != null && Number.isFinite(value) ? value : null }];
  });
}

// Heading-regression yaw rate of the same target, in deg/s. Null where the
// fit was rejected or the target is missing, so the trace shows a gap.
export function buildObstacleYawRateSeries(
  frames: SafetyGuardianDebugFrame[], id: number,
): ObstacleYawRateSample[] {
  if (!frames.some((frame) => frame.prediction_obstacles?.some(
    (obstacle) => obstacle.id === id && obstacle.history_yaw_rate_radps !== undefined,
  ))) return [];
  return frames.flatMap((frame, frameIndex) => {
    const obstacle = (frame.prediction_obstacles ?? []).find((item) => item.id === id);
    const time = frame.timestamp_sec;
    if (time == null || !Number.isFinite(time)) return [];
    const value = obstacle?.history_yaw_rate_radps;
    return [{ frameIndex, time,
      yawRateDegps: value != null && Number.isFinite(value) ? value * 180 / Math.PI : null }];
  });
}
