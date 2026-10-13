import assert from "node:assert/strict";

import {
  activeAlarmChannels,
  egoSwayLevelLabel,
  suppressedAlarmChannels,
  type AlarmsDebug,
} from "../src/data/debugFrame";

const computed: AlarmsDebug = {
  front_veh_collision_warn: true,
  ego_rollover_warn: true,
  ego_sway_warn: true,
  ego_sway_brake: true,
  trajectory_sanity_warn: true,
  front_warn: false,
};

const published: AlarmsDebug = {
  front_veh_collision_warn: false,
  ego_rollover_warn: true,
  ego_sway_warn: false,
  ego_sway_brake: false,
  trajectory_sanity_warn: true,
  front_warn: false,
};

assert.equal(egoSwayLevelLabel(null), "关");
assert.equal(egoSwayLevelLabel({}), "关");
assert.equal(egoSwayLevelLabel({ ego_sway_warn: true }), "一级预警");
assert.equal(
  egoSwayLevelLabel({ ego_sway_warn: true, ego_sway_brake: true }),
  "二级制动",
);
assert.equal(egoSwayLevelLabel({ ego_sway_brake: true }), "二级制动");

assert.deepEqual(
  activeAlarmChannels(computed).map((item) => item.key),
  [
    "front_veh_collision_warn",
    "ego_rollover_warn",
    "ego_sway_warn",
    "trajectory_sanity_warn",
  ],
);
assert.deepEqual(
  activeAlarmChannels(computed).find((item) => item.key === "ego_sway_warn")
    ?.label,
  "画龙预警",
);
assert.deepEqual(
  activeAlarmChannels(published).map((item) => item.key),
  ["ego_rollover_warn", "trajectory_sanity_warn"],
);
assert.deepEqual(
  suppressedAlarmChannels(computed, published).map((item) => item.key),
  ["front_veh_collision_warn", "ego_sway_warn"],
);
assert.deepEqual(suppressedAlarmChannels(computed, null), []);
assert.deepEqual(suppressedAlarmChannels(null, published), []);
