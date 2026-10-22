import assert from "node:assert/strict";
import { SafetyGuardianDebugFrame } from "../src/data/debugFrame";
import {
  buildObstacleAccelerationSeries, resolveObstacleAccelerationTarget,
} from "../src/analysis/obstacleSpeedAccelAnalysis";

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

const playbackFrames = [
  { timestamp_sec: 20, prediction_obstacles: [
    { id: 3198, tangential_accel_mps2: -2.669 },
    { id: 42, tangential_accel_mps2: 7 },
  ] },
  { timestamp_sec: 20.1, prediction_obstacles: [
    { id: 42, tangential_accel_mps2: 8 },
    { id: 3198, tangential_accel_mps2: -2 },
  ] },
  { timestamp_sec: 20.2, prediction_obstacles: [
    { id: 42, tangential_accel_mps2: 9 },
  ] },
  { timestamp_sec: 20.3, prediction_obstacles: [
    { id: 3198 },
  ] },
  { timestamp_sec: 20.4, prediction_obstacles: [
    { id: 42, tangential_accel_mps2: 10 },
    { id: 3198, tangential_accel_mps2: -1 },
  ] },
] as unknown as SafetyGuardianDebugFrame[];
let selectedId = resolveObstacleAccelerationTarget(playbackFrames[0], null);
assert.equal(selectedId, 3198);
for (const frame of [...playbackFrames, ...playbackFrames.slice().reverse()]) {
  selectedId = resolveObstacleAccelerationTarget(frame, selectedId);
  assert.equal(selectedId, 3198, "reordering, gaps and backward seeks must keep the target");
}
assert.equal(resolveObstacleAccelerationTarget(null, selectedId), 3198);
assert.equal(resolveObstacleAccelerationTarget(playbackFrames[0], 42), 42,
  "an explicit user selection overrides the initial target");
assert.equal(resolveObstacleAccelerationTarget(undefined, null), null);
const selectedSeries = buildObstacleAccelerationSeries(playbackFrames, 3198);
assert.deepEqual(selectedSeries.map((point) => point.acceleration), [-2.669, -2, null, null, -1],
  "missing target/acceleration breaks the trace without using another ID");
assert.deepEqual(selectedSeries.map((point) => point.frameIndex), [0, 1, 2, 3, 4]);
console.log("obstacle acceleration analysis tests passed");
