import assert from "node:assert/strict";

import {
  DEFAULT_PREDICTION_FUSION_STATE,
  actionDefaults,
  clampFusionState,
  addLibraryCategory,
  casesInCategory,
  createNextAction,
  duplicateCaseIdGroups,
  formatDuplicateCaseIdMessage,
  createVirtualScene,
  createVirtualSceneObject,
  defaultVirtualSceneLibrary,
  libraryCategories,
  moveCaseToCategory,
  removeLibraryCategory,
  sceneCategory,
  objectActions,
  objectActionEndSec,
  objectDefaults,
  patchForPerceptionSubType,
  patchForPerceptionType,
  simulateVirtualScene,
  sceneDurationSec,
  virtualObjectPoseInVehicle,
  parseVirtualSceneLibraryPbTxt,
  virtualSceneLibraryToPbTxt,
  virtualSceneToPbTxt,
  withActions,
} from "../src/analysis/virtualSceneLibrary";
import {
  LANE_WIDTH_M,
  TREE_SPACING_M,
  buildRoadLayout,
  padViewExtentToAspect,
  zoomViewExtent,
  previewSceneryInVehicle,
  roadDefaults,
} from "../src/analysis/virtualSceneScenery";

const library = defaultVirtualSceneLibrary();
const frontSlow = library.scenarios[0];
assert.equal(frontSlow.objects[0].id, 99991);
assert.equal(createVirtualSceneObject("PREDICTION", frontSlow.objects).id, 99992);
assert.equal(createVirtualSceneObject("PREDICTION", []).id, 99991);
assert.equal(createVirtualSceneObject("PREDICTION", []).fusion_state, DEFAULT_PREDICTION_FUSION_STATE);
assert.equal(objectDefaults({}).fusion_state, DEFAULT_PREDICTION_FUSION_STATE);

const t0 = virtualObjectPoseInVehicle(frontSlow.objects[0], 10, 0);
assert.ok(Math.abs(t0.x - 40) < 1e-6, `spawn x ${t0.x}`);
assert.ok(t0.alive);

const t1 = virtualObjectPoseInVehicle(frontSlow.objects[0], 10, 1);
assert.ok(Math.abs(t1.x - 43) < 1e-6, `MOVE_TO 40->70 in 10s, ego 10 => x=43, got ${t1.x}`);
assert.ok(Math.abs(t1.speed - 3) < 1e-6, `object speed ${t1.speed}`);
assert.ok(t1.alive);
const tEnd = virtualObjectPoseInVehicle(frontSlow.objects[0], 10, 10);
assert.ok(tEnd.alive, "still visible at last action end");
assert.ok(Math.abs(tEnd.x - 70) < 1e-6, `MOVE_TO ends at 70, got ${tEnd.x}`);
const tGone = virtualObjectPoseInVehicle(frontSlow.objects[0], 10, 10.01);
assert.ok(!tGone.alive, "disappears after last action");
assert.equal(objectActionEndSec(frontSlow.objects[0]), 10);
assert.equal(sceneDurationSec(frontSlow), 12);
assert.equal(sceneDurationSec(library.scenarios[1]), 5);

const staticCar = library.scenarios[3];
const staticAt1 = virtualObjectPoseInVehicle(staticCar.objects[0], 10, 1);
assert.ok(Math.abs(staticAt1.x - 20) < 1e-6, `static car should recede, got ${staticAt1.x}`);
assert.ok(Math.abs(staticAt1.speed) < 1e-9);

const mixed = simulateVirtualScene(
  {
    ...frontSlow,
    objects: [frontSlow.objects[0], createVirtualSceneObject("PREDICTION")],
  },
  8,
  0,
);
assert.equal(mixed.objects.length, 2);
assert.equal(mixed.objects[0].kind, "PREDICTION");
assert.equal(mixed.objects[1].kind, "PREDICTION");

const pedestrian = patchForPerceptionType(5);
assert.equal(pedestrian.type, 5);
assert.equal(pedestrian.sub_type, 19);
assert.ok((pedestrian.length ?? 0) <= 1.0, "pedestrian length should be VRU-sized");

const truck = patchForPerceptionSubType(5);
assert.equal(truck.type, 1);
assert.equal(truck.sub_type, 5);
assert.ok((truck.length ?? 0) >= 8, "freight hauler should be long");

const pb = virtualSceneLibraryToPbTxt(library);
assert.match(pb, /type: 1/);
assert.match(pb, /sub_type: 1/);
assert.match(pb, /fusion_state: 5/);
assert.match(pb, /is_debug_obstacle: 1/);
assert.doesNotMatch(pb, /kind: OCC/);
assert.match(pb, /id: 99991/);
assert.doesNotMatch(pb, /action_line \{/);
assert.match(pb, /type: MOVE_TO/);
assert.match(pb, /type: STATIC_WORLD/);
assert.doesNotMatch(pb, /action \{[^}\n]*frame: WORLD/);
assert.match(pb, /target_x_m: 65/);
assert.doesNotMatch(pb, /type: CRUISE/);
assert.doesNotMatch(pb, /type: BRAKE/);
assert.doesNotMatch(pb, /motion \{/);
assert.match(pb, /name: "front_slow_car"/);
assert.match(pb, /name: "left_cut_in"/);
assert.match(pb, /category: "front"/);
assert.match(pb, /category: "cut_in"/);
assert.doesNotMatch(pb, /[\u4e00-\u9fff]/);
assert.equal(frontSlow.category, "front");
assert.equal(library.scenarios[1].category, "cut_in");
assert.equal(library.scenarios[3].category, "front");
assert.deepEqual(libraryCategories(library), [
  "front",
  "cut_in",
  "rear",
  "occupancy",
]);
assert.equal(casesInCategory(library, "front").length, 2);
assert.equal(sceneCategory({ name: "front_slow_car" }), "front");
assert.equal(sceneCategory({ name: "unknown_x" }), "uncategorized");
assert.equal(sceneCategory({ category: "前车" }), "front");
const created = createVirtualScene(library.scenarios, {
  category: "cut_in",
  name: "right_cut_in",
});
assert.equal(created.category, "cut_in");
assert.equal(created.name, "right_cut_in");
assert.equal(created.id, 6);
const createdWithId = createVirtualScene(library.scenarios, {
  category: "front",
  name: "front_parked_car",
  id: 20,
});
assert.equal(createdWithId.id, 20);
const createdTakenId = createVirtualScene(library.scenarios, {
  category: "front",
  name: "front_taken_id",
  id: 1,
});
assert.equal(createdTakenId.id, 6);
assert.deepEqual(duplicateCaseIdGroups(library.scenarios), []);
const duplicated = {
  ...library,
  scenarios: [
    ...library.scenarios,
    { ...library.scenarios[0], name: "front_slow_car_copy" },
  ],
};
const dupGroups = duplicateCaseIdGroups(duplicated.scenarios);
assert.equal(dupGroups.length, 1);
assert.equal(dupGroups[0]?.id, 1);
assert.deepEqual(dupGroups[0]?.labels, [
  "front/front_slow_car",
  "front/front_slow_car_copy",
]);
assert.equal(
  formatDuplicateCaseIdMessage(dupGroups),
  "case id 1 重复：front/front_slow_car 与 front/front_slow_car_copy",
);

const withEmptyCategory = addLibraryCategory(library, "lateral");
assert.deepEqual(libraryCategories(withEmptyCategory).slice(-1), ["lateral"]);
assert.equal(casesInCategory(withEmptyCategory, "lateral").length, 0);
assert.match(virtualSceneLibraryToPbTxt(withEmptyCategory), /category: "lateral"/);
const moved = moveCaseToCategory(withEmptyCategory, 1, "lateral");
assert.equal(moved.scenarios.find((scene) => scene.id === 1)?.category, "lateral");
assert.ok(libraryCategories(moved).includes("front"));
assert.equal(casesInCategory(moved, "front").length, 1);
const removed = removeLibraryCategory(moved, "occupancy");
assert.ok(removed != null);
assert.ok(!libraryCategories(removed).includes("occupancy"));
assert.equal(
  removed.scenarios.find((scene) => scene.name === "occ_box_on_path"),
  undefined,
);
assert.equal(removeLibraryCategory(library, "missing"), null);
assert.deepEqual(addLibraryCategory(library, "前车").categories, libraryCategories(library));

const currentPb = virtualSceneToPbTxt(frontSlow);
assert.match(currentPb, /name: "front_slow_car"/);
assert.match(currentPb, /category: "front"/);
assert.doesNotMatch(currentPb, /trigger/);
assert.doesNotMatch(currentPb, /name: "left_cut_in"/);
assert.doesNotMatch(currentPb, /active_scenario_id/);

const sequenced = objectDefaults({
  x_m: 40,
  y_m: 3.5,
  actions: [
    actionDefaults({
      motion: "MOVE_TO",
      target_x_m: 50,
      target_y_m: 3.5,
      duration_sec: 1,
    }),
    actionDefaults({
      motion: "MOVE_TO",
      target_x_m: 60,
      target_y_m: 0,
      duration_sec: 2,
    }),
  ],
});
assert.equal(objectActions(sequenced).length, 2);
const seq0 = virtualObjectPoseInVehicle(sequenced, 10, 1);
assert.ok(Math.abs(seq0.x - 50) < 1e-6, `after first MOVE_TO x=50, got ${seq0.x}`);
assert.ok(Math.abs(seq0.y - 3.5) < 1e-6, `after first MOVE_TO still at y=3.5, got ${seq0.y}`);
const seq1 = virtualObjectPoseInVehicle(sequenced, 10, 2);
assert.ok(Math.abs(seq1.x - 55) < 1e-6, `second MOVE_TO mid x=55, got ${seq1.x}`);
assert.ok(Math.abs(seq1.y - 1.75) < 1e-6, `second MOVE_TO mid should be 1.75, got ${seq1.y}`);
const seq2 = virtualObjectPoseInVehicle(sequenced, 10, 3);
assert.ok(Math.abs(seq2.x - 60) < 1e-6, `second MOVE_TO end x=60, got ${seq2.x}`);
assert.ok(Math.abs(seq2.y) < 1e-6, `second MOVE_TO end should be 0, got ${seq2.y}`);
const withNext = withActions(sequenced, [
  ...objectActions(sequenced),
  createNextAction(objectActions(sequenced)[1], sequenced),
]);
assert.equal(objectActions(withNext).length, 3);

const mover = objectDefaults({
  x_m: 40,
  y_m: 3.5,
  actions: [
    actionDefaults({
      motion: "MOVE_TO",
      target_x_m: 50,
      target_y_m: 0,
      duration_sec: 2,
    }),
  ],
});
const moveMid = virtualObjectPoseInVehicle(mover, 10, 1);
assert.ok(Math.abs(moveMid.x - 45) < 1e-6, `MOVE_TO mid x ${moveMid.x}`);
assert.ok(Math.abs(moveMid.y - 1.75) < 1e-6, `MOVE_TO mid y ${moveMid.y}`);
const moveEnd = virtualObjectPoseInVehicle(mover, 10, 2);
assert.ok(Math.abs(moveEnd.x - 50) < 1e-6, `MOVE_TO end x ${moveEnd.x}`);
assert.ok(Math.abs(moveEnd.y) < 1e-6, `MOVE_TO end y ${moveEnd.y}`);

const worldMover = objectDefaults({
  x_m: 40,
  y_m: 0,
  actions: [
    actionDefaults({
      motion: "MOVE_TO",
      frame: "WORLD",
      target_x_m: 50,
      target_y_m: 0,
      duration_sec: 2,
    }),
  ],
});
const worldMid = virtualObjectPoseInVehicle(worldMover, 10, 1);
assert.ok(Math.abs(worldMid.x - 35) < 1e-6, `WORLD MOVE_TO mid x ${worldMid.x}`);
assert.ok(Math.abs(worldMid.speed - 5) < 1e-6, `WORLD MOVE_TO speed ${worldMid.speed}`);
const worldEnd = virtualObjectPoseInVehicle(worldMover, 10, 2);
assert.ok(Math.abs(worldEnd.x - 30) < 1e-6, `WORLD MOVE_TO end x ${worldEnd.x}`);
const worldPb = virtualSceneToPbTxt({
  id: 10,
  name: "world_move",
  category: "front",
  objects: [worldMover],
});
assert.match(worldPb, /frame: WORLD/);
assert.match(worldPb, /target_x_m: 50/);
const parsedWorld = parseVirtualSceneLibraryPbTxt(worldPb);
assert.equal(parsedWorld.scenarios[0]?.id, 10);
assert.equal(objectActions(parsedWorld.scenarios[0]?.objects[0] ?? objectDefaults({}))[0]?.frame, "WORLD");
assert.ok(
  Math.abs((parsedWorld.scenarios[0]?.objects[0]?.y_m ?? 0)) < 1e-6,
  "WORLD spawn y",
);

const parsedDefault = parseVirtualSceneLibraryPbTxt(pb);
assert.equal(parsedDefault.scenarios.length, library.scenarios.length);
assert.equal(parsedDefault.scenarios[0]?.name, "front_slow_car");
assert.equal(parsedDefault.active_scenario_id, 1);
assert.equal(
  objectActions(parsedDefault.scenarios[0]?.objects[0] ?? objectDefaults({}))[0]?.motion,
  "MOVE_TO",
);
assert.equal(
  objectActions(parsedDefault.scenarios[3]?.objects[0] ?? objectDefaults({}))[0]?.motion,
  "STATIC_WORLD",
);

const parsedDiskLike = parseVirtualSceneLibraryPbTxt(`# Suggested active_scenario_id: 9
category: "VRU"
scenario {
  id: 9
  name: "vru_hengchuan"
  category: "VRU"
  object {
    id: 99991
    shape { kind: PREDICTION type: 5 sub_type: 19 length: 0.6 width: 0.6 height: 1.7 fusion_state: 5 is_debug_obstacle: 1 }
    spawn { x_m: 30 y_m: -4 heading_offset_rad: 0 }
    speed { mode: EGO_PLUS_DELTA delta_mps: 0 absolute_mps: 0 }
    action { type: MOVE_TO duration_sec: 4 target_x_m: 30 target_y_m: 0 }
    lifetime_sec: 12
  }
}
scenario {
  id: 10
  name: "vru_hengchuan_world"
  category: "VRU"
  object {
    id: 99991
    shape { kind: PREDICTION type: 5 sub_type: 19 length: 0.6 width: 0.6 height: 1.7 fusion_state: 5 is_debug_obstacle: 1 }
    spawn { x_m: 30 y_m: -4 heading_offset_rad: 0 }
    speed { mode: ABSOLUTE delta_mps: 0 absolute_mps: 1.5 }
    action { type: MOVE_TO duration_sec: 4 target_x_m: 30 target_y_m: 4 frame: WORLD }
    lifetime_sec: 12
  }
}
`);
assert.equal(parsedDiskLike.active_scenario_id, 9);
assert.equal(parsedDiskLike.scenarios.length, 2);
assert.equal(parsedDiskLike.scenarios[1]?.name, "vru_hengchuan_world");
assert.equal(parsedDiskLike.scenarios[1]?.objects[0]?.speed_mode, "ABSOLUTE");
assert.equal(objectActions(parsedDiskLike.scenarios[1]?.objects[0] ?? objectDefaults({}))[0]?.frame, "WORLD");
assert.equal(objectActions(parsedDiskLike.scenarios[1]?.objects[0] ?? objectDefaults({}))[0]?.target_y_m, 4);

const staticObject = objectDefaults({
  x_m: 30,
  actions: [actionDefaults({ motion: "STATIC_WORLD", duration_sec: 10 })],
});
const staticCar1 = virtualObjectPoseInVehicle(staticObject, 10, 1);
assert.ok(Math.abs(staticCar1.x - 20) < 1e-6, `STATIC_WORLD x ${staticCar1.x}`);
assert.ok(Math.abs(staticCar1.speed) < 1e-9);

const moveThenPin = objectDefaults({
  x_m: 40,
  actions: [
    actionDefaults({
      motion: "MOVE_TO",
      target_x_m: 50,
      target_y_m: 0,
      duration_sec: 1,
    }),
    actionDefaults({ motion: "STATIC_WORLD", duration_sec: 10 }),
  ],
});
const pin0 = virtualObjectPoseInVehicle(moveThenPin, 10, 1);
assert.ok(Math.abs(pin0.x - 50) < 1e-6, `MOVE_TO then pin at switch x ${pin0.x}`);
const pin1 = virtualObjectPoseInVehicle(moveThenPin, 10, 2);
assert.ok(Math.abs(pin1.x - 40) < 1e-6, `STATIC_WORLD after MOVE_TO should recede, got ${pin1.x}`);

const staticOverride = {
  ...frontSlow.objects[0],
  is_static_mode: "static" as const,
};
const staticPb = virtualSceneLibraryToPbTxt({
  active_scenario_id: 1,
  scenarios: [{ ...frontSlow, objects: [staticOverride] }],
});
assert.match(staticPb, /is_static: true/);

const road = roadDefaults();
assert.equal(road.left_lane_count, 1);
assert.equal(road.right_lane_count, 2);
assert.equal(road.has_non_motor_lane, false);
const layout = buildRoadLayout(road);
assert.ok(Math.abs(layout.motorLeftEdge - 1.5 * LANE_WIDTH_M) < 1e-9);
assert.ok(Math.abs(layout.motorRightEdge - 1.5 * LANE_WIDTH_M) < 1e-9);
assert.ok(layout.labels.some((label) => label.text.includes("对向1")));
assert.ok(layout.labels.some((label) => label.text.includes("同向2")));
assert.equal(
  layout.labels.filter((label) => label.text.startsWith("对向")).length,
  1,
);
assert.equal(
  layout.labels.filter(
    (label) => label.text.startsWith("同向") || label.text.startsWith("自车"),
  ).length,
  2,
);
const sixLane = buildRoadLayout({
  left_lane_count: 3,
  right_lane_count: 3,
});
assert.equal(
  sixLane.labels.filter((label) => label.text.startsWith("对向")).length,
  3,
);
assert.equal(
  sixLane.labels.filter(
    (label) => label.text.startsWith("同向") || label.text.startsWith("自车"),
  ).length,
  3,
);
assert.ok(Math.abs(sixLane.motorRightEdge - 2.5 * LANE_WIDTH_M) < 1e-9);
const withNonMotor = buildRoadLayout({
  left_lane_count: 2,
  right_lane_count: 1,
  has_non_motor_lane: true,
});
assert.ok(withNonMotor.nonMotorRects.length === 2);
assert.ok(withNonMotor.leftEdge > withNonMotor.motorLeftEdge);

const scenery0 = previewSceneryInVehicle(10, 0, -10, 80, road);
const scenery1 = previewSceneryInVehicle(10, 1, -10, 80, road);
assert.ok(scenery0.trees.length > 0, "should plant roadside trees");
assert.ok(scenery0.dashes.length > 0, "should draw dashed lane lines");
assert.equal("chevrons" in scenery0, false, "lane direction marks should be gone");
const tree0 = scenery0.trees.find((tree) => Math.abs(tree.worldS - TREE_SPACING_M) < 1e-6);
const tree1 = scenery1.trees.find((tree) => Math.abs(tree.worldS - TREE_SPACING_M) < 1e-6);
assert.ok(tree0 != null && tree1 != null, "world-fixed tree should persist");
assert.ok(Math.abs(tree0.x - 20) < 1e-6, `tree at t=0 x=20, got ${tree0.x}`);
assert.ok(Math.abs(tree1.x - 10) < 1e-6, `tree recedes to x=10 at 10 m/s, got ${tree1.x}`);
const dashY = -LANE_WIDTH_M / 2;
const dash0 = scenery0.dashes.find(
  (dash) => Math.abs(dash.y - dashY) < 1e-9 && Math.abs(dash.x1) < 1e-6,
);
const dash1 = scenery1.dashes.find(
  (dash) => Math.abs(dash.y - dashY) < 1e-9 && Math.abs(dash.x1 + 10) < 1e-6,
);
assert.ok(dash0 != null, "same-direction dash at world 0 should start at x=0");
assert.ok(dash1 != null, "same dash should recede 10 m after 1 s");

const padded = padViewExtentToAspect(
  { minX: -10, maxX: 40, minY: -12, maxY: 12 },
  1200,
  400,
);
assert.ok(padded.maxX - padded.minX > 50 + 1e-9, "wide viewport should lengthen the road");
assert.ok(Math.abs(padded.maxY - padded.minY - 24) < 1e-9);
const tall = padViewExtentToAspect(
  { minX: -10, maxX: 80, minY: -4, maxY: 4 },
  400,
  400,
);
assert.ok(tall.maxY - tall.minY > 8 + 1e-9, "tall viewport should pad roadside grass");
assert.ok(Math.abs(tall.maxX - tall.minX - 90) < 1e-9);

const zoomed = zoomViewExtent(
  { minX: 0, maxX: 100, minY: -20, maxY: 20 },
  2,
  50,
  0,
);
assert.ok(Math.abs(zoomed.maxX - zoomed.minX - 50) < 1e-9);
assert.ok(Math.abs(zoomed.maxY - zoomed.minY - 20) < 1e-9);
assert.ok(Math.abs(zoomed.minX - 25) < 1e-9);
assert.ok(Math.abs(zoomed.minY + 10) < 1e-9);

assert.equal(clampFusionState(-1), 0);
assert.equal(clampFusionState(32), 32);
assert.equal(clampFusionState(63), 63);
assert.equal(clampFusionState(64), 63);
assert.equal(clampFusionState(40.9), 40);

// 引擎动作类型（CRUISE/CUT_IN/ACCELERATE 等）pbtxt 往返不得坍缩为 MOVE_TO 或丢字段。
const engineTypesPb = `scenario {
  id: 901
  name: "engine_action_roundtrip"
  object {
    id: 1
    shape { kind: PREDICTION type: 1 sub_type: 1 length: 4.5 width: 1.8 height: 1.5 fusion_state: 5 is_debug_obstacle: 1 }
    spawn { x_m: 45 y_m: 3.4 heading_offset_rad: 0 }
    speed { mode: ABSOLUTE delta_mps: 0 absolute_mps: 13.889 }
    action { type: CRUISE duration_sec: 5 speed { mode: ABSOLUTE delta_mps: 0 absolute_mps: 13.889 } }
    action { type: CUT_IN duration_sec: 3.4 target_y_m: 0 }
    action { type: ACCELERATE duration_sec: 11.6 accel_mps2: 1 target_speed_mps: 16.667 }
    lifetime_sec: 25
    is_static: false
  }
}`;
const rtLib = parseVirtualSceneLibraryPbTxt(engineTypesPb);
const rtActions = objectActions(rtLib.scenarios[0].objects[0]);
assert.deepEqual(rtActions.map((a) => a.motion), ["CRUISE", "CUT_IN", "ACCELERATE"]);
assert.equal(rtActions[0].absolute_mps, 13.889);
assert.equal(rtActions[1].target_y_m, 0);
assert.equal(rtActions[1].duration_sec, 3.4);
assert.equal(rtActions[2].accel_mps2, 1);
assert.equal(rtActions[2].has_target_speed, true);
assert.equal(rtActions[2].target_speed_mps, 16.667);
const rtBack = parseVirtualSceneLibraryPbTxt(virtualSceneLibraryToPbTxt(rtLib));
const rtBackActions = objectActions(rtBack.scenarios[0].objects[0]);
assert.deepEqual(rtBackActions.map((a) => a.motion), ["CRUISE", "CUT_IN", "ACCELERATE"]);
assert.equal(rtBackActions[0].absolute_mps, 13.889);
assert.equal(rtBackActions[1].duration_sec, 3.4);
assert.equal(rtBackActions[2].accel_mps2, 1);
assert.equal(rtBackActions[2].target_speed_mps, 16.667);
// 旧 MOVE_TO/STATIC_WORLD 库的序列化保持原样：不新增 speed 块。
assert.doesNotMatch(virtualSceneToPbTxt(frontSlow), /action \{[^}]*speed \{/);

console.log("virtual scene library tests passed.");
