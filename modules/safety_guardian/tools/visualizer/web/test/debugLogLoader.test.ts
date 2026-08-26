import assert from "node:assert/strict";

import { parseDebugJsonl } from "../src/data/debugLogLoader";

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

console.log("debug log compatibility tests passed");
