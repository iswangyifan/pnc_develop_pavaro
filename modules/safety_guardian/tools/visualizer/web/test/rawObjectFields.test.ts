import assert from "node:assert/strict";

import {
  collectEgoRegionVertices,
  guardrailYsAtX,
  occGuardrailClearanceToEgo,
  occPolygonInfoFields,
  obstacleInfoFields,
} from "../src/analysis/rawObjectFields";
import type {
  EgoRegionMapDebug,
  OccPolygonDebug,
  ObstacleDebug,
} from "../src/data/debugFrame";

const staticOcc: OccPolygonDebug = {
  is_static: true,
  has_id: true,
  id: -1,
  type: 3,
  sub_type: 28,
  points: [
    { x: -2.87, y: -2.12 },
    { x: -0.04, y: -2.36 },
    { x: 4.4, y: -2.34 },
    { x: 4.54, y: -2.05 },
    { x: 0.48, y: -2.055 },
    { x: -2.86, y: -2.1 },
  ],
};

const egoRegionMap: EgoRegionMapDebug = {
  valid: true,
  has_trailer: false,
  polygons: [
    {
      name: "tractor_polygon",
      points: [
        { x: 6.521, y: 1.275 },
        { x: 6.521, y: -1.275 },
        { x: -1.454, y: -1.275 },
        { x: -1.454, y: 1.275 },
      ],
    },
  ],
};

const vertices = collectEgoRegionVertices(egoRegionMap);
assert.equal(vertices.length, 4);
assert.equal(vertices.filter((vertex) => vertex.from_trailer).length, 0);

const ysAtRight = guardrailYsAtX(staticOcc.points, 6.521, 5.0);
assert.ok(ysAtRight.length >= 1);

const clearance = occGuardrailClearanceToEgo(staticOcc, egoRegionMap);
assert.ok(clearance != null);
assert.equal(clearance.side, "right");
// Right-edge vertex y=-1.275 vs OCC ~-2.05 => clearance ~0.77m
assert.ok(clearance.clearance_m > 0.7 && clearance.clearance_m < 0.9);
assert.equal(clearance.from_trailer, false);

const staticFields = occPolygonInfoFields(
  staticOcc,
  [{ label: "class", value: "static" }],
  { includeGuardrailClearance: true, egoRegionMap },
);
assert.equal(
  staticFields.find((field) => field.label === "nearest_point_lat_m"),
  undefined,
);
assert.match(
  staticFields.find((field) => field.label === "guardrail_clearance_m")
    ?.value ?? "",
  /^0\.\d+m$/,
);
assert.equal(
  staticFields.find((field) => field.label === "guardrail_side")?.value,
  "right",
);

const dynamicFields = occPolygonInfoFields(
  { ...staticOcc, is_static: false },
  [{ label: "class", value: "dynamic" }],
  { includeGuardrailClearance: false, egoRegionMap },
);
assert.equal(
  dynamicFields.find((field) => field.label === "guardrail_clearance_m"),
  undefined,
);

console.log("rawObjectFields.test.ts passed");

const requiredDecel = obstacleInfoFields({ id: 1, req_decel_mps2: 4.2 } as ObstacleDebug)
  .find((field) => field.label === "自车所需减速度");
assert.equal(requiredDecel?.value, "4.200m/s²");
const missingDecel = obstacleInfoFields({ id: 1, req_decel_mps2: null } as ObstacleDebug)
  .find((field) => field.label === "自车所需减速度");
assert.equal(missingDecel?.value, "-");
const trackingCount = obstacleInfoFields({
  id: 96047,
  tracking_times: 2,
} as ObstacleDebug).find((field) => field.label === "tracking_times");
assert.equal(trackingCount?.value, "2");
