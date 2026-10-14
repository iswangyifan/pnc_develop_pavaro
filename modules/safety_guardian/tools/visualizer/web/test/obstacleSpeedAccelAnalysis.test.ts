import assert from "node:assert/strict";
import { SafetyGuardianDebugFrame } from "../src/data/debugFrame";
import { buildObstacleAccelerationSeries } from "../src/analysis/obstacleSpeedAccelAnalysis";

const frames = [0, 1, 2].map((i) => ({
  timestamp_sec: 10 + 0.1 * i,
  prediction_obstacles: [{ id: 7, tangential_accel_mps2: i ? -3 : null }],
} as unknown as SafetyGuardianDebugFrame));
const series = buildObstacleAccelerationSeries(frames, 7);
assert.equal(series.length, 3);
assert.equal(series[0].acceleration, null);
assert.equal(series[1].acceleration, -3);
assert.equal(series[2].frameIndex, 2);
assert.deepEqual(buildObstacleAccelerationSeries(frames, 999), []);
assert.deepEqual(buildObstacleAccelerationSeries([{ ...frames[0], timestamp_sec: null }], 7), []);
assert.deepEqual(buildObstacleAccelerationSeries([{
  ...frames[0], prediction_obstacles: [{ ...frames[0].prediction_obstacles[0], tangential_accel_mps2: undefined }],
}], 7), []);
assert.equal(frames[1].prediction_obstacles[0].tangential_accel_mps2, -3);
console.log("obstacle acceleration analysis tests passed");
