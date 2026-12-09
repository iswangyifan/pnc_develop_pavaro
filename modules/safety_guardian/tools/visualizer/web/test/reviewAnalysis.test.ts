import assert from "node:assert/strict";
import { nearestTimelineIndex, zoomTimelineRange } from "../src/charts/timelineMath";
import { reviewChapters } from "../src/charts/reviewStory";
import { SafetyGuardianDebugFrame } from "../src/data/debugFrame";
import { DistanceFrame } from "../src/data/workbenchReplay";
import {
  COMFORT_MARGIN_M, RECOVERY_TARGET_M, RISK_CLEAR_HOLD_FRAMES,
  frameTtc, globalOnlineMinGap, resolutionAnalysis, reviewWindows, replayStartIndex,
} from "../src/charts/reviewAnalysis";

const frame = (i: number) => ({ frame_index: i + 100, timestamp_sec: 1000 + i * .1,
  risk: { severity: i === 20 || i === 21 ? "WARNING" : "NONE", source: "NONE", reason: "" },
  collision_events: [], risk_evidences: [], action: { decelerate_isvalid: false },
} as unknown as SafetyGuardianDebugFrame);
const frames = Array.from({ length: 100 }, (_, i) => frame(i));
assert.equal(nearestTimelineIndex([{ frame_index: 10 }, { frame_index: 40 }, { frame_index: 90 }], 85), 2);
const zoomed = zoomTimelineRange({ min: 1, max: 1201 }, { min: 101, max: 501 }, 201, -100);
assert.ok(zoomed.max - zoomed.min < 400);
assert.ok(Math.abs((201 - zoomed.min) / (zoomed.max - zoomed.min) - .25) < 1e-9, "pointer anchor must remain fixed");
const fullZoom = zoomTimelineRange({ min: 1, max: 1201 }, { min: 1, max: 1201 }, 1, 100);
assert.deepEqual(fullZoom, { min: 1, max: 1201 });
const edgeZoom = zoomTimelineRange({ min: 1, max: 1201 }, { min: 1, max: 10 }, -100, 100);
assert.ok(edgeZoom.min >= 1 && edgeZoom.max <= 1201);
assert.equal(frameTtc(frames[0]), null, "missing TTC must not become zero");
frames[25].collision_events = [{ valid: false, ttc_sec: .01 }, { valid: true, ttc_sec: 1e9 },
  { valid: true, ttc_sec: 2.5, target_id: "A", trajectory_source: "yaw" },
  { valid: true, ttc_sec: .7, target_id: "B", trajectory_source: "planning" }];
assert.equal(frameTtc(frames[25])?.value, .7);
assert.equal(frameTtc(frames[25])?.target, "B");
assert.match(frameTtc(frames[25])!.source, /planning/);
frames[26].safety_codriver = { highest_risk: { ttc_sec: 0, target_id: "C" } };
assert.equal(frameTtc(frames[26])?.value, 0, "a real zero is a valid TTC");
frames[27].collision_events = [{ valid: true, ttc_sec: NaN }, { valid: true, ttc_sec: -1 }];
assert.equal(frameTtc(frames[27]), null);
const windows = reviewWindows(frames, { sourcePath: "fixture", nearestTimestamp: 1007,
  evaluationStart: 1002 });
assert.equal(windows.filter(w => w.kind === "risk").length, 1);
assert.equal(windows.find(w => w.kind === "ttc")?.anchor, 26);
assert.equal(windows.find(w => w.kind === "nearest")?.anchor, 70);
assert.equal(windows.find(w => w.kind === "activation")?.anchor, 20);
assert.equal(windows.find(w => w.kind === "risk")?.start, 0);
assert.ok(windows.every(w => w.start <= w.anchor && w.end >= w.anchor && w.end < frames.length));
assert.deepEqual(reviewWindows([]), []);
assert.equal(replayStartIndex([{ ...frames[0], timestamp_sec: 2000000000, ego: { valid: false } },
  { ...frames[1], timestamp_sec: 1000, ego: { valid: true } }] as SafetyGuardianDebugFrame[]), 1);
assert.equal(replayStartIndex(frames), 0, "control-only logs retain timing even without ego localization");
assert.ok(!reviewWindows(frames, { sourcePath: "other", nearestTimestamp: 3000 }).some(w => w.kind === "nearest"));
console.log("reviewAnalysis: TTC provenance, sentinel handling and review windows passed");

const chapters = reviewChapters(frames, { sourcePath: "fixture", evaluationStart: 1005 });
assert.deepEqual(chapters.map(c => c.id), ['approach', 'takeover', 'after']);
assert.ok(chapters[0].available);
assert.ok(frames[chapters[0].end].timestamp_sec! < 1005);
assert.equal(chapters[1].anchor, 50);
assert.ok(frames[chapters[2].start].timestamp_sec! >= 1005);
assert.equal(reviewChapters(frames, { sourcePath: "fixture", evaluationStart: 1000 })[0].available, false);
assert.deepEqual(reviewChapters(frames, { sourcePath: "fixture", evaluationStart: 4000 }), []);
assert.deepEqual(reviewChapters(frames), []);
const scheduledChapters = reviewChapters(frames, {
  sourcePath: "fixture", evaluationStart: 1005.01, activationReason: "scheduled",
});
assert.equal(scheduledChapters[1].anchor, 51, "switch maps to first frame after model reset");
assert.ok(scheduledChapters[1].title.includes("无人接管"));

const resFrame = (i: number, severity: "NONE" | "WARNING" | "IMMINENT") => ({
  frame_index: 560 + i, timestamp_sec: 1000 + i * .1,
  risk: { severity, source: "NONE", reason: "" },
  collision_events: [], risk_evidences: [], action: { decelerate_isvalid: false },
} as unknown as SafetyGuardianDebugFrame);
const resFrames = Array.from({ length: 40 }, (_, i) =>
  resFrame(i, i < 15 ? "IMMINENT" : i < 20 ? "WARNING" : "NONE"));

const distances: number[] = [1.16, 1.05, 0.98, 0.92, 1.3, 1.55, 1.9, 2.3, 2.75, 2.95];
for (let i = 10; i < 40; i++) distances.push(Math.min(3.4 + (i - 10) * .55, 14.82));
const toDistanceFrames = (values: number[]): DistanceFrame[] =>
  values.map((d, i) => ({ t: 1000 + i * .1, d, id: i === 3 ? 4070 : null }));

assert.equal(COMFORT_MARGIN_M, 1.5);
assert.equal(RECOVERY_TARGET_M, 3.0);
assert.equal(RISK_CLEAR_HOLD_FRAMES, 5);

assert.equal(resolutionAnalysis(resFrames, { sourcePath: "x" }), null, "missing distanceFrames must yield null");
assert.equal(resolutionAnalysis(resFrames, { sourcePath: "x", distanceFrames: [] }), null);
assert.equal(resolutionAnalysis(resFrames, { sourcePath: "x",
  distanceFrames: [{ t: NaN, d: 1, id: null }, { t: 1000, d: Infinity, id: null }] }), null,
  "non-finite samples must be filtered out");

const resolved = resolutionAnalysis(resFrames, { sourcePath: "x", status: "PASS",
  evaluationStart: 1000, distanceFrames: toDistanceFrames(distances) });
assert.ok(resolved != null, "PASS takeover with recovery must analyze");
assert.equal(resolved.minSample.d, 0.92, "argmin d");
assert.equal(resolved.minSample.id, 4070);
assert.equal(resolved.minFrameIndex, 563, "min maps to nearest SG frame");
assert.equal(resolved.activationFrameIndex, 560, "evaluationStart maps to takeover frame");
assert.ok(Math.abs((resolved.timeToMinSec ?? NaN) - .3) < 1e-6, "time to min after activation");
assert.equal(resolved.recoverSample?.d, 3.4, "first sample after min reaching 3.0 m");
assert.ok(Math.abs((resolved.recoveryDeltaSec ?? NaN) - .7) < 1e-6, "recovery delta sec");
assert.equal(resolved.endDistance, 14.82);
assert.equal(resolved.incompleteRecovery, false);
assert.equal(resolved.riskClearFrameIndex, 580, "NONE run starts at frame 20 → #580");
assert.equal(resolved.verdict, "resolved");
assert.equal(resolved.comfortNote, true, "0.92 m is within the comfort margin");

const penetrating = distances.slice(); penetrating[3] = -0.12;
const collision = resolutionAnalysis(resFrames, { sourcePath: "x", status: "PASS",
  evaluationStart: 1000, distanceFrames: toDistanceFrames(penetrating) });
assert.ok(collision != null);
assert.equal(collision.verdict, "collision", "negative clearance is a collision regardless of status");
assert.equal(collision.comfortNote, false, "comfortNote requires a no-collision margin");
const failed = resolutionAnalysis(resFrames, { sourcePath: "x", status: "FAIL",
  evaluationStart: 1000, distanceFrames: toDistanceFrames(distances) });
assert.equal(failed?.verdict, "collision", "FAIL status is a collision");
const unverified = resolutionAnalysis(resFrames, { sourcePath: "x", status: "WARN",
  evaluationStart: 1000, distanceFrames: toDistanceFrames(distances.map((d, i) => i === 4 ? -0.4 : d)) });
assert.equal(unverified?.verdict, "unknown", "WARN penetration is diagnostic, not a verdict");

const collisionChapters = reviewChapters(resFrames, { sourcePath: "x", status: "FAIL",
  evaluationStart: 1000, activationReason: "scheduled",
  firstCollisionTimestamp: resFrames[2].timestamp_sec }, failed);
assert.equal(collisionChapters.find(chapter => chapter.id === "after")?.anchor, 2,
  "collision navigation goes to first contact, not deepest penetration");

const capped = resolutionAnalysis(resFrames, { sourcePath: "x", status: "PASS",
  evaluationStart: 1000, distanceFrames: toDistanceFrames(distances.map((d, i) => i <= 3 ? d : Math.min(d, 2.5))) });
assert.ok(capped != null);
assert.equal(capped.recoverSample, null, "no sample reaches the recovery target");
assert.equal(capped.recoveryPeak, 2.5);
assert.equal(capped.incompleteRecovery, true);
assert.equal(capped.verdict, "marginal", "no recovery → marginal");

const riskyFrames = Array.from({ length: 40 }, (_, i) => resFrame(i, "IMMINENT"));
const neverClear = resolutionAnalysis(riskyFrames, { sourcePath: "x", status: "PASS",
  evaluationStart: 1000, distanceFrames: toDistanceFrames(distances) });
assert.equal(neverClear?.riskClearFrameIndex, null, "risk never sustains NONE");
assert.equal(neverClear?.verdict, "marginal", "recovered distance but risk never clears → marginal");

const ample = resolutionAnalysis(resFrames, { sourcePath: "x", status: "PASS",
  evaluationStart: 1000, distanceFrames: toDistanceFrames(distances.map((d, i) => i < 10 ? 2.0 + i * .1 : d)) });
assert.equal(ample?.comfortNote, false, "2.0 m min exceeds the comfort margin");

assert.equal(globalOnlineMinGap(resFrames), null, "no gap evidences → null");
const gapFrames = resFrames.map(frame => ({ ...frame }));
gapFrames[2].risk_evidences = [{ severity: "IMMINENT", reason: "",
  details: { gap_m: 0.91, obstacle_id: 4070 } }];
gapFrames[5].risk_evidences = [{ severity: "IMMINENT", reason: "",
  details: { gap_m: 1.2, body_gap_m: 0.5, target_id: "88" } }];
gapFrames[7].risk_evidences = [{ severity: "WARNING", reason: "", details: { gap_m: 2.4 } }];
assert.deepEqual(globalOnlineMinGap(gapFrames), { value: 0.5, frameIndex: 565, targetId: "88" },
  "body_gap_m can undercut gap_m; whole-log minimum with frame and target");
console.log("resolutionAnalysis: verdict, recovery, risk-clear and online gap passed");
