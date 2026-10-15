import assert from "node:assert/strict";

import { adaptDisplayFrame } from "../src/data/displayFrame";
import type { SafetyGuardianDebugFrame } from "../src/data/debugFrame";
import {
  egoLocalToWorld,
  worldToEgoLocal,
} from "../src/scene/egoViewTransform";
import {
  recenterEgoView,
  resetEgoViewZoom,
  zoomEgoView,
} from "../src/scene/egoViewState";

const frame: SafetyGuardianDebugFrame = {
  schema: "safety_guardian.debug_frame.v2",
  frame_index: 1,
  timestamp_sec: 0,
  ego: {
    valid: true,
    x: 100,
    y: 200,
    heading: Math.PI / 2,
    speed_mps: 0,
    polygon: [{ x: 99, y: 199 }],
  },
  planning_trajectory: [{ x: 101, y: 202, theta: 0, s: 0, v: 0, relative_time: 0 }],
  lane_lines: [
    { id: "lane", type: "solid", source: "perception_em_lanes.lane_mark", points: [{ x: 2, y: 1 }] },
    { id: "ref", type: "solid", source: "pnc_ref_lines.reference_line", points: [{ x: 101, y: 202 }] },
  ],
  prediction_obstacles: [{
    id: 1, x: 3, y: 4, heading: 0, vx: 2, vy: 1,
    native_vx: 2, native_vy: 1,
    kalman_vx: 2, kalman_vy: 1,
    fitted_heading: 0, has_fitted_direction: true, direction_source: "fitted",
    tangential_accel_mps2: -3,
    req_decel_mps2: 4.2,
    history_ego_frame: [{ x: 3, y: 4 }, { x: 4, y: 5 }],
    frenet_fit: {
      valid: true, in_roi: true, truncated: false, mode: "FRENET", reason: "ok",
      reference_id: "lane", reference_type: "REFERENCE_LINE_LANE",
      reference_timestamp_sec: 0, s_dot: 2, l_dot: 0.1,
      s_residual_m: 0.01, l_residual_m: 0.02, span_sec: 1,
      roi_rear_s: 0, roi_front_s: 50, roi_half_width_m: 5.625,
      history: [{ x: 3, y: 4, t: -0.1, s: 10, l: 3.75 }],
      reference: [{ x: 1, y: 2, t: 0, s: 0, l: 0 }],
      prediction: [{ x: 5, y: 6, t: 0.2, s: 12, l: 3.77 }],
    },
    has_acceleration: true, ax: 0.4, ay: 0.2, accel_x_rel: 0.1, accel_y_rel: -0.3,
    length: 4, width: 2,
    is_oncoming_vehicle: true,
    polygon: [{ x: 3, y: 4 }],
    polygon_points: [{ x: 3.5, y: 4.5 }],
    prediction_trajectories: [{ maneuver_type: 0, probability: 1, points: [{ x: 5, y: 6, theta: 0, v: 0, relative_time: 0 }] }],
  }],
  occ_polygons: [{ points: [{ x: 7, y: 8 }], vx: 1, vy: 0 }],
  platoon_objects: [{ id: "lead", role: "lead", source: "platoon", valid: true, x: 9, y: 10, heading: 0, speed_mps: 0, polygon: [{ x: 9, y: 10 }] }],
  risk_triggers: [{ source: "COLLISION", severity: "WARNING", target_id: "1", label: "derived", x: 321, y: 654 }],
  collision_events: [{ source: "COLLISION", contact_x: 322, contact_y: 655 }],
  risk: { severity: "NONE", source: "NONE", reason: "" },
  action: { emergency_brake: false, emergency_steering: false, decelerate_isvalid: false, steering_isvalid: false, decelerate: 0, steering: 0, steering_rate: 0 },
};

const result = adaptDisplayFrame(frame);
assert.deepEqual(result.frame.prediction_obstacles[0].frenet_fit?.prediction[0],
  { x: 94, y: 205, t: 0.2, s: 12, l: 3.77 });
assert.equal(result.frame.prediction_obstacles[0].frenet_fit?.l_dot, 0.1);
assert.equal(frame.prediction_obstacles[0].frenet_fit?.prediction[0].x, 5);
assert.equal(result.status, "vehicle_to_world");
assert.deepEqual(result.frame.lane_lines?.[0].points[0], { x: 99, y: 202 });
assert.equal(result.frame.prediction_obstacles[0].x, 96);
assert.equal(result.frame.prediction_obstacles[0].y, 203);
assert.equal(result.frame.prediction_obstacles[0].heading, Math.PI / 2);
assert.ok(Math.abs(Number(result.frame.prediction_obstacles[0].vx) + 1) < 1.0e-12);
assert.ok(Math.abs(Number(result.frame.prediction_obstacles[0].vy) - 2) < 1.0e-12);
assert.ok(Math.abs(Number(result.frame.prediction_obstacles[0].kalman_vx) + 1) < 1.0e-12);
assert.ok(Math.abs(Number(result.frame.prediction_obstacles[0].kalman_vy) - 2) < 1.0e-12);
assert.ok(Math.abs(Number(result.frame.prediction_obstacles[0].native_vx) + 1) < 1.0e-12);
assert.ok(Math.abs(Number(result.frame.prediction_obstacles[0].native_vy) - 2) < 1.0e-12);
assert.equal(result.frame.prediction_obstacles[0].direction_source, "fitted");
assert.equal(result.frame.prediction_obstacles[0].has_fitted_direction, true);
assert.equal(result.frame.prediction_obstacles[0].is_oncoming_vehicle, true);
for (const oncoming of [false, undefined]) {
  const compatibleFrame = {
    ...frame,
    prediction_obstacles: [{ ...frame.prediction_obstacles[0], is_oncoming_vehicle: oncoming }],
  };
  assert.equal(adaptDisplayFrame(compatibleFrame).frame.prediction_obstacles[0].is_oncoming_vehicle,
    oncoming);
}
assert.deepEqual(result.frame.prediction_obstacles[0].tangential_accel_mps2,
  frame.prediction_obstacles[0].tangential_accel_mps2);
assert.equal(result.frame.prediction_obstacles[0].req_decel_mps2, 4.2);
assert.equal(result.frame.prediction_obstacles[0].fitted_heading, Math.PI / 2);
assert.deepEqual(result.frame.prediction_obstacles[0].history_ego_frame?.[0], { x: 96, y: 203 });
assert.deepEqual(result.frame.prediction_obstacles[0].history_ego_frame?.[1], { x: 95, y: 204 });
assert.deepEqual(result.frame.prediction_obstacles[0].polygon_points?.[0], { x: 95.5, y: 203.5 });
assert.ok(Math.abs(Number(result.frame.prediction_obstacles[0].ax) + 0.2) < 1.0e-12);
assert.ok(Math.abs(Number(result.frame.prediction_obstacles[0].ay) - 0.4) < 1.0e-12);
assert.equal(result.frame.prediction_obstacles[0].accel_x_rel, 0.1);
assert.equal(result.frame.prediction_obstacles[0].accel_y_rel, -0.3);
assert.deepEqual(result.frame.occ_polygons[0].points[0], { x: 92, y: 207 });
assert.deepEqual(result.frame.lane_lines?.[1].points[0], { x: 101, y: 202 });
// Collision markers share the vehicle frame with EM/prediction inputs.
assert.equal(result.frame.risk_triggers?.[0].x, -554);
assert.equal(result.frame.risk_triggers?.[0].y, 521);
assert.equal(result.frame.collision_events?.[0].contact_x, -555);
assert.equal(result.frame.collision_events?.[0].contact_y, 522);
assert.equal(result.frame.planning_trajectory[0].x, 101);
assert.equal(frame.prediction_obstacles[0].x, 3);

const localPlanningFrame: SafetyGuardianDebugFrame = {
  ...frame,
  ego: {
    ...frame.ego,
    x: 40000,
    y: -95000,
    heading: Math.PI / 2,
  },
  planning_trajectory: [
    { x: 10, y: 2, theta: 0, s: 0, v: 1, relative_time: 0 },
    { x: 20, y: 2, theta: 0, s: 10, v: 1, relative_time: 1 },
  ],
  control_adjusted_planning_trajectory: [
    { x: 12, y: -3, theta: 0.1, s: 0, v: 1, relative_time: 0.2 },
  ],
  prediction_obstacles: [],
  occ_polygons: [],
  platoon_objects: [],
};
const localPlanningDisplay = adaptDisplayFrame(localPlanningFrame);
assert.equal(localPlanningDisplay.status, "vehicle_to_world");
assert.ok(Math.abs(Number(localPlanningDisplay.frame.planning_trajectory[0].x) - 39998) < 1.0e-12);
assert.ok(Math.abs(Number(localPlanningDisplay.frame.planning_trajectory[0].y) + 94990) < 1.0e-12);
assert.ok(
  Math.abs(Number(localPlanningDisplay.frame.planning_trajectory[0].theta) - Math.PI / 2) <
    1.0e-12,
);
assert.ok(
  Math.abs(
    Number(localPlanningDisplay.frame.control_adjusted_planning_trajectory?.[0].x) -
      40003,
  ) < 1.0e-12,
);

// Local ENU near origin: |ego| << 1000 but planning still in vehicle frame.
const nearOriginLocalPlanningFrame: SafetyGuardianDebugFrame = {
  ...frame,
  ego: {
    ...frame.ego,
    x: -73.1,
    y: 10.4,
    heading: -3.107,
  },
  planning_trajectory: [
    { x: -1.4, y: 0.04, theta: -0.004, s: -1.8, v: 2.8, relative_time: -0.9 },
    { x: 0.4, y: 0.03, theta: -0.003, s: 0.0, v: 0.6, relative_time: 0.07 },
    { x: 10.5, y: -0.004, theta: -0.004, s: 10.0, v: 3.8, relative_time: 8.0 },
  ],
  control_adjusted_planning_trajectory: [],
  prediction_obstacles: [],
  occ_polygons: [],
  platoon_objects: [],
};
const nearOriginDisplay = adaptDisplayFrame(nearOriginLocalPlanningFrame);
assert.equal(nearOriginDisplay.status, "vehicle_to_world");
const nearOriginFirst = nearOriginDisplay.frame.planning_trajectory[0];
const nearOriginExpected = egoLocalToWorld(
  { x: -1.4, y: 0.04 },
  { x: -73.1, y: 10.4, heading: -3.107 },
);
assert.ok(Math.abs(Number(nearOriginFirst.x) - nearOriginExpected.x) < 1.0e-9);
assert.ok(Math.abs(Number(nearOriginFirst.y) - nearOriginExpected.y) < 1.0e-9);
// Transformed planning should sit near ego, not at the vehicle-frame origin.
assert.ok(
  Math.hypot(Number(nearOriginFirst.x) + 73.1, Number(nearOriginFirst.y) - 10.4) < 5.0,
);

// Mid-range local ENU (~19m from origin): old 20m floor missed vehicle-frame planning.
const midRangeLocalPlanningFrame: SafetyGuardianDebugFrame = {
  ...frame,
  ego: {
    ...frame.ego,
    x: -17.180458,
    y: 8.818061,
    heading: 2.503276,
  },
  planning_trajectory: [
    { x: -0.004293, y: 0.035705, theta: 0, s: 0, v: 1.68, relative_time: -0.05 },
    { x: 2.289264, y: 0.169751, theta: 0.147728, s: 2.3, v: 1.24, relative_time: 1.55 },
    { x: 7.886256, y: 2.322944, theta: 0.540209, s: 8.34, v: 0.86, relative_time: 7.95 },
  ],
  control_adjusted_planning_trajectory: [],
  prediction_obstacles: [],
  occ_polygons: [],
  platoon_objects: [],
  risk_triggers: [
    { source: "COLLISION", severity: "CRITICAL", target_id: "9786", label: "CRIT", x: 7.69603, y: 2.307503 },
  ],
  collision_events: [
    {
      source: "COLLISION",
      severity: "CRITICAL",
      target_id: "9786",
      ego_x: 2.289264,
      ego_y: 0.169751,
      ego_heading: 0.147728,
      contact_x: 7.693606,
      contact_y: 2.273044,
      obstacle_x: 7.69603,
      obstacle_y: 2.307503,
    },
  ],
};
const midRangeDisplay = adaptDisplayFrame(midRangeLocalPlanningFrame);
assert.equal(midRangeDisplay.status, "vehicle_to_world");
const midRangeFirst = midRangeDisplay.frame.planning_trajectory[0];
const midRangeExpected = egoLocalToWorld(
  { x: -0.004293, y: 0.035705 },
  { x: -17.180458, y: 8.818061, heading: 2.503276 },
);
assert.ok(Math.abs(Number(midRangeFirst.x) - midRangeExpected.x) < 1.0e-9);
assert.ok(Math.abs(Number(midRangeFirst.y) - midRangeExpected.y) < 1.0e-9);
assert.ok(
  Math.hypot(Number(midRangeFirst.x) + 17.180458, Number(midRangeFirst.y) - 8.818061) < 1.0,
);
const midRangeCollision = midRangeDisplay.frame.collision_events?.[0];
const midRangeEgoExpected = egoLocalToWorld(
  { x: 2.289264, y: 0.169751 },
  { x: -17.180458, y: 8.818061, heading: 2.503276 },
);
assert.ok(Math.abs(Number(midRangeCollision?.ego_x) - midRangeEgoExpected.x) < 1.0e-9);
assert.ok(Math.abs(Number(midRangeCollision?.ego_y) - midRangeEgoExpected.y) < 1.0e-9);

const pncReferenceLines = [{
  id: "ref",
  type: "solid",
  source: "pnc_ref_lines.reference_line",
  points: [{ x: 101, y: 202 }],
}];
const worldOnly = adaptDisplayFrame({
  ...frame,
  lane_lines: pncReferenceLines,
  prediction_obstacles: [],
  occ_polygons: [],
  platoon_objects: [],
});
assert.equal(worldOnly.status, "world");
assert.strictEqual(worldOnly.frame.lane_lines, pncReferenceLines);

const missingEgoRaw: SafetyGuardianDebugFrame = {
  ...frame,
  ego: { ...frame.ego, valid: false },
};
const missingEgo = adaptDisplayFrame(missingEgoRaw);
assert.equal(missingEgo.status, "ego_unavailable");
assert.strictEqual(missingEgo.frame, missingEgoRaw);
assert.equal(missingEgo.frame.prediction_obstacles[0].x, 3);

const egoViewPose = { x: 100, y: 200, heading: Math.PI / 2 };
const egoLocalPoint = worldToEgoLocal({ x: 96, y: 203 }, egoViewPose);
assert.ok(Math.abs(egoLocalPoint.x - 3) < 1.0e-12);
assert.ok(Math.abs(egoLocalPoint.y - 4) < 1.0e-12);
const roundTripWorldPoint = egoLocalToWorld(egoLocalPoint, egoViewPose);
assert.ok(Math.abs(roundTripWorldPoint.x - 96) < 1.0e-12);
assert.ok(Math.abs(roundTripWorldPoint.y - 203) < 1.0e-12);

const followZoom = zoomEgoView(
  { zoom: 1, centerX: 0, centerY: 0, followEgo: true },
  { zoom: 2, anchorX: 10, anchorY: 20, screenX: 200, screenY: 100, originX: 20, originY: 40, nextScale: 10 },
);
assert.deepEqual(followZoom, { zoom: 2, centerX: 0, centerY: 0, followEgo: true });
const pannedZoom = zoomEgoView(
  { zoom: 1, centerX: 3, centerY: 4, followEgo: false },
  { zoom: 2, anchorX: 10, anchorY: 20, screenX: 200, screenY: 100, originX: 20, originY: 40, nextScale: 10 },
);
assert.deepEqual(pannedZoom, { zoom: 2, centerX: -8, centerY: 26, followEgo: false });
assert.deepEqual(
  resetEgoViewZoom({ zoom: 2, centerX: 3, centerY: 4, followEgo: false }),
  { zoom: 1, centerX: 3, centerY: 4, followEgo: false },
);
assert.deepEqual(
  recenterEgoView({ zoom: 2, centerX: 3, centerY: 4, followEgo: false }),
  { zoom: 2, centerX: 0, centerY: 0, followEgo: true },
);

// Ego heading ≈π: vehicle-frame theta crossing 0 wraps world headings across ±π.
// Unwrapping keeps consecutive thetas continuous so prediction-step ego pose
 // does not swing through 0° (diagonal body on a straight road).
const piWrapPlanningFrame: SafetyGuardianDebugFrame = {
  ...frame,
  ego: {
    ...frame.ego,
    x: -37.835564,
    y: 11.204668,
    heading: 3.141019,
  },
  planning_trajectory: [
    { x: 0.202, y: -0.052, theta: -0.0046, s: 0, v: 2.4, relative_time: 0.06 },
    { x: 2.816, y: -0.059, theta: 0.00007, s: 2.61, v: 2.3, relative_time: 1.16 },
    { x: 5.56, y: -0.046, theta: 0.0099, s: 5.36, v: 2.2, relative_time: 2.36 },
  ],
  control_adjusted_planning_trajectory: [],
  prediction_obstacles: [],
  occ_polygons: [],
  platoon_objects: [],
  lane_lines: [],
};
const piWrapDisplay = adaptDisplayFrame(piWrapPlanningFrame);
assert.equal(piWrapDisplay.status, "vehicle_to_world");
const piWrapThetas = piWrapDisplay.frame.planning_trajectory.map((point) =>
  Number(point.theta),
);
for (let index = 1; index < piWrapThetas.length; ++index) {
  const delta = Math.abs(piWrapThetas[index] - piWrapThetas[index - 1]);
  assert.ok(
    delta < 0.05,
    `planning theta jumped across ±π seam: ${piWrapThetas[index - 1]} -> ${piWrapThetas[index]}`,
  );
}
const midTheta =
  piWrapThetas[0] + 0.5 * (piWrapThetas[1] - piWrapThetas[0]);
assert.ok(
  Math.abs(Math.atan2(Math.sin(midTheta), Math.cos(midTheta))) > Math.PI * 0.5,
  "mid-segment heading should stay near ±π, not near 0",
);

console.log("display-frame adapter tests passed");
