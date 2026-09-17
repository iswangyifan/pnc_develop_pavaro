import {
  SafetyGuardianDebugFrame,
} from "../src/data/debugFrame";
import {
  TAKEOVER_HORIZON_SEC,
  buildFutureEgoPath,
  buildTakeoverPath,
  buildTakeoverSeries,
  detectTakeoverEvents,
  isTakeoverTransition,
} from "../src/analysis/takeoverAnalysis";

function assert(condition: boolean, message: string): void {
  if (!condition) {
    throw new Error(message);
  }
}

function frame(
  index: number,
  timestampSec: number,
  hnp: string,
  x: number,
  y: number,
): SafetyGuardianDebugFrame {
  return {
    schema: "test",
    frame_index: index,
    timestamp_sec: timestampSec,
    ego: {
      valid: true,
      x,
      y,
      heading: 0,
      speed_mps: 10,
      hnp_status_name: hnp,
      hnp_work_status: hnp === "HNP_CONTROL" ? 3 : 1,
    },
    control_status: {
      steering_actual_deg: index,
      acceleration_actual_mps2: -0.1 * index,
      decelerate_mps2: index === 2 ? -2.5 : null,
      decelerate_isvalid: index === 2,
      brake_cmd: index % 2 === 0,
      brake_pedal_percent: index * 2,
    },
    action: {
      emergency_brake: false,
      emergency_steering: false,
      decelerate_isvalid: false,
      steering_isvalid: false,
      decelerate: 0,
      steering: 0,
      steering_rate: 0,
    },
    risk: { effective_level: "NONE" },
  } as unknown as SafetyGuardianDebugFrame;
}

assert(isTakeoverTransition("HNP_CONTROL", "HNP_REJECT"), "detect leave control");
assert(!isTakeoverTransition("HNP_READY", "HNP_CONTROL"), "ignore enter control");

const frames = [
  frame(0, 100.0, "HNP_CONTROL", 0, 0),
  frame(1, 100.1, "HNP_CONTROL", 1, 0),
  frame(2, 100.2, "HNP_REJECT", 2, 0),
  frame(3, 102.0, "HNP_REJECT", 20, 0),
  frame(4, 104.5, "HNP_REJECT", 45, 0),
  frame(5, 105.0, "HNP_READY", 50, 0),
];

const events = detectTakeoverEvents(frames);
assert(events.length === 1, `expected 1 takeover, got ${events.length}`);
assert(events[0].startIndex === 2, "takeover starts at reject frame");
assert(
  events[0].pathEndTimestampSec - events[0].startTimestampSec <= TAKEOVER_HORIZON_SEC + 1e-9,
  "path end within horizon",
);
assert(events[0].pathEndIndex === 3, "4s horizon stops before 104.5");

const path = buildTakeoverPath(frames, events[0]);
assert(path.length === 2, `expected 2 path points, got ${path.length}`);
assert(path[0].x === 0 && path[0].y === 0, "path starts at ego local origin");
assert(Math.abs(path[1].x - 18) < 1e-6 && Math.abs(path[1].y) < 1e-6, "path uses relative ego poses");

const future = buildFutureEgoPath(frames, 2, 4);
assert(future.length === 2, "future path horizon");
assert(future[0].x === 0 && Math.abs(future[1].x - 18) < 1e-6, "future path points");

const series = buildTakeoverSeries(frames);
assert(series.steeringActualDeg[2] === 2, "series steering");
assert(series.speedKph[2] === 36, "series speed kph");
assert(series.hnpStatusCode[2] === 1, "series hnp reject code");
assert(series.steeringTorqueNm[2] == null, "series torque absent in fixture");
assert(series.brakePedalPercent[2] === 4, "series brake pedal");
assert(series.controlDecelerateMps2[2] === -2.5, "series control decelerate");
assert(series.controlDecelerateMps2[1] == null, "invalid decelerate is gap");
assert(Math.abs(series.relativeTimeSec[2] - 0.2) < 1e-9, "relative time");

console.log("takeoverAnalysis.test.ts OK");
