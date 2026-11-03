import assert from "node:assert/strict";

import {
  extractJsonObject,
  parseDebugJsonl,
} from "../src/data/debugLogLoader";

const frames = parseDebugJsonl(JSON.stringify({
  schema: "safety_guardian.debug_frame.v2",
  frame_index: 1,
  timestamp_sec: 1,
  safety_codriver: {
    safety_mode: "DEGRADED",
    control_authority: {
      effective_level: "LONGITUDINAL_BRAKE",
      effective_level_value: 1,
    },
  },
}));

assert.equal(
  frames[0].safety_codriver?.control_permission?.effective_level,
  "LONGITUDINAL_BRAKE",
);
assert.equal(
  frames[0].safety_codriver?.control_permission?.effective_level_value,
  1,
);

assert.throws(
  () => parseDebugJsonl(JSON.stringify({
    schema: "safety_guardian.debug_frame.v1",
    frame_index: 1,
    timestamp_sec: 1,
  })),
  /unsupported schema safety_guardian\.debug_frame\.v1/,
);

assert.equal(extractJsonObject('I0916 log] {"a":1} extra'), '{"a":1}');

const extracted = parseDebugJsonl(
  'I0916 18:00:00 safety_guardian_node.cc:80] {"schema":"safety_guardian.debug_frame.v2","frame_index":7,"timestamp_sec":3}\n',
  { lenient: true },
);
assert.equal(extracted.length, 1);
assert.equal(extracted[0].frame_index, 7);

const fromAinfo = parseDebugJsonl(
  'I0916 19:00:00.123456 safety_guardian_node.cc:450] SG_CONTROL seq=9 timestamp_sec=5 cross_track_error_m=0.3 heading_error_deg=1.5 limited_steering_deg=12 evaluated=1 tracking_valid=1 rejection_reason=""\n',
  { lenient: true },
);
assert.equal(fromAinfo.length, 1);
assert.equal(fromAinfo[0].frame_index, 9);
assert.equal(fromAinfo[0].trajectory_tracking_control?.cross_track_error_m, 0.3);
assert.equal(fromAinfo[0].trajectory_tracking_control?.heading_error_deg, 1.5);
assert.equal(fromAinfo[0].trajectory_tracking_control?.limited_steering_deg, 12);
assert.equal(fromAinfo[0].trajectory_tracking_control?.evaluated, true);

const controlFrames = parseDebugJsonl(JSON.stringify({
  schema: "safety_guardian.debug_frame.v2",
  frame_index: 8,
  timestamp_sec: 4,
  trajectory_tracking_control: {
    cross_track_error_m: 0.2,
    heading_error_deg: 1.5,
    limited_steering_deg: 12,
  },
}));
assert.equal(
  controlFrames[0].trajectory_tracking_control?.cross_track_error_m,
  0.2,
);
assert.equal(
  controlFrames[0].trajectory_tracking_control?.heading_error_deg,
  1.5,
);

const freeL = {
  valid: true,
  occupied: [{ l_min: -6, l_max: 0.901 }],
  passable: [{ l_min: 0.901, l_max: 6 }],
  lat_search_space: [{ l_min: 2.376, l_max: 4.525 }],
};
for (const fields of [
  { search_space: { lateral_free_l: freeL } },
  { lateral_free_l: freeL },
]) {
  const [frame] = parseDebugJsonl(JSON.stringify({
    schema: "safety_guardian.debug_frame.v2",
    frame_index: 10,
    timestamp_sec: 6,
    ...fields,
  }));
  // Same canonical-first lookup used by the search-space drawing layer.
  const displayed = frame.search_space?.lateral_free_l ?? frame.lateral_free_l;
  assert.deepEqual(displayed?.passable, freeL.passable);
  assert.deepEqual(displayed?.lat_search_space, freeL.lat_search_space);
}

console.log("debug log compatibility tests passed");
