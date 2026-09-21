import assert from "node:assert/strict";

import type { SafetyGuardianDebugFrame } from "../src/data/debugFrame";
import {
  applyCustomPlotArrayIndices,
  buildCustomPlotFieldCatalog,
  buildCustomPlotFieldCatalogAsync,
  customPlotArrayIndices,
  customPlotTemplateFromPath,
  searchCustomPlotFields,
} from "../src/charts/customPlotFieldCatalog";

const frames = [
  {
    frame_index: 1,
    timestamp_sec: 1,
    ego: { speed_mps: 10, valid: true },
    prediction_obstacles: [
      { x: 20, prediction_trajectories: [{ points: [{ x: 21 }, { x: 22 }] }] },
      { x: 30, prediction_trajectories: [] },
    ],
    risk: { severity: "WARNING" },
    action: { decelerate: -1 },
  },
  {
    frame_index: 2,
    timestamp_sec: 2,
    ego: { speed_mps: 11, valid: true },
    prediction_obstacles: [{ x: 25, prediction_trajectories: [] }],
    risk_evidences: [{ ttc_sec: 1.5, contour_distance_m: 2.5 }],
    control_status: { acceleration_cmd_mps2: 0.2, lateral_error_m: 0.1 },
    risk: { severity: "CRITICAL" },
    action: { decelerate: -2 },
  },
] as unknown as SafetyGuardianDebugFrame[];

const catalog = buildCustomPlotFieldCatalog(frames);
const byPath = new Map(catalog.fields.map((field) => [field.templatePath, field]));
assert.equal(catalog.totalFrames, 2);
assert.equal(byPath.get("ego.speed_mps")?.frameCount, 2);
assert.equal(byPath.get("control_status.acceleration_cmd_mps2")?.frameCount, 1);
assert.equal(byPath.get("prediction_obstacles[].x")?.frameCount, 2);
assert.deepEqual(byPath.get("prediction_obstacles[].x")?.arrayMaxLengths, [2]);
assert.deepEqual(
  byPath.get("prediction_obstacles[].prediction_trajectories[].points[].x")
    ?.arrayMaxLengths,
  [2, 1, 2],
);
assert.equal(byPath.get("risk.severity")?.valueType, "severity");
assert.equal(byPath.get("risk.severity")?.label, "风险等级");
assert.equal(byPath.get("risk_evidences[].ttc_sec")?.unit, "s");

assert.equal(
  customPlotTemplateFromPath("prediction_obstacles[3].prediction_trajectories[1].points[5].x"),
  "prediction_obstacles[].prediction_trajectories[].points[].x",
);
assert.deepEqual(
  customPlotArrayIndices("prediction_obstacles[3].prediction_trajectories[1].points[5].x"),
  [3, 1, 5],
);
assert.equal(
  applyCustomPlotArrayIndices(
    "prediction_obstacles[].prediction_trajectories[].points[].x",
    [3, 1, 5],
  ),
  "prediction_obstacles[3].prediction_trajectories[1].points[5].x",
);

assert.equal(
  searchCustomPlotFields(catalog.fields, "control_status.lateral_error")[0]
    ?.templatePath,
  "control_status.lateral_error_m",
);
assert.equal(
  searchCustomPlotFields(catalog.fields, "SG 横向误差")[0]?.templatePath,
  "trajectory_tracking_control.cross_track_error_m",
);
assert.ok(searchCustomPlotFields(catalog.fields, "m/s²").some(
  (field) => field.templatePath === "control_status.acceleration_cmd_mps2",
));
assert.ok(searchCustomPlotFields(catalog.fields, "prediction_obstacles").some(
  (field) => field.templatePath === "prediction_obstacles[].x",
));

void buildCustomPlotFieldCatalogAsync(frames, () => undefined).then((asyncCatalog) => {
  assert.deepEqual(
    asyncCatalog.fields.map((field) => field.templatePath),
    catalog.fields.map((field) => field.templatePath),
  );
  console.log("custom plot field catalog tests passed");
}).catch((error: unknown) => {
  console.error(error);
  process.exitCode = 1;
});
