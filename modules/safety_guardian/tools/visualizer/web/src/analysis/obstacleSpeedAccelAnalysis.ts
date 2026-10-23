import { SafetyGuardianDebugFrame } from "../data/debugFrame";

export interface ObstacleAccelerationSample {
  frameIndex: number;
  time: number;
  acceleration: number | null;
}

export function resolveObstacleAccelerationTarget(
  frame: SafetyGuardianDebugFrame | null | undefined, selectedId: number | null,
): number | null {
  // A missing observation does not mean that the user's target has changed.
  return selectedId ?? frame?.prediction_obstacles?.find(
    (obstacle) => obstacle.tangential_accel_mps2 !== undefined,
  )?.id ?? null;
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
