import { SafetyGuardianDebugFrame } from "../data/debugFrame";

export interface ObstacleAccelerationSample {
  frameIndex: number;
  time: number;
  acceleration: number | null;
}

export function buildObstacleAccelerationSeries(
  frames: SafetyGuardianDebugFrame[], id: number,
): ObstacleAccelerationSample[] {
  return frames.flatMap((frame, frameIndex) => {
    const obstacle = (frame.prediction_obstacles ?? []).find((item) => item.id === id);
    const time = frame.timestamp_sec;
    if (!obstacle || time == null || !Number.isFinite(time) ||
        obstacle.tangential_accel_mps2 === undefined) return [];
    const value = obstacle.tangential_accel_mps2;
    return [{ frameIndex, time,
      acceleration: value != null && Number.isFinite(value) ? value : null }];
  });
}
