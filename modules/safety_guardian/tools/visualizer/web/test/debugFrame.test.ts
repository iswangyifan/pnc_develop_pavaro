import assert from "node:assert/strict";

import {
  activeAlarmChannels,
  suppressedAlarmChannels,
  type AlarmsDebug,
} from "../src/data/debugFrame";

const computed: AlarmsDebug = {
  front_veh_collision_warn: true,
  ego_rollover_warn: true,
  front_warn: false,
};

const published: AlarmsDebug = {
  front_veh_collision_warn: false,
  ego_rollover_warn: true,
  front_warn: false,
};

assert.deepEqual(
  activeAlarmChannels(computed).map((item) => item.key),
  ["front_veh_collision_warn", "ego_rollover_warn"],
);
assert.deepEqual(
  activeAlarmChannels(published).map((item) => item.key),
  ["ego_rollover_warn"],
);
assert.deepEqual(
  suppressedAlarmChannels(computed, published).map((item) => item.key),
  ["front_veh_collision_warn"],
);
assert.deepEqual(suppressedAlarmChannels(computed, null), []);
assert.deepEqual(suppressedAlarmChannels(null, published), []);
