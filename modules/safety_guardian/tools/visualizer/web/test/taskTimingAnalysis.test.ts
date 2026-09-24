import type { SafetyGuardianDebugFrame, TaskTraceDebug } from "../src/data/debugFrame";
import {
  buildTaskTimingRanks,
  buildTaskTimingSeries,
  buildTaskTraceGroups,
  defaultSelectedTaskIds,
  formatRankStat,
  frameProcessTimeMs,
  taskTimingItemId,
  TOTAL_TIME_ITEM_ID,
} from "../src/analysis/taskTimingAnalysis";

function assert(condition: boolean, message: string): void {
  if (!condition) {
    throw new Error(message);
  }
}

function trace(
  name: string,
  durationMs: number,
): TaskTraceDebug {
  return {
    name,
    success: true,
    duration_ms: durationMs,
    evidence_before: 0,
    evidence_after: 0,
    trajectories_before: 0,
    trajectories_after: 0,
    risk_before: "NONE",
    risk_after: "NONE",
    brake_before: false,
    brake_after: false,
    steer_before: false,
    steer_after: false,
    summary: "",
  };
}

function frame(
  index: number,
  traces: TaskTraceDebug[],
): SafetyGuardianDebugFrame {
  return {
    schema: "safety_guardian.debug_frame.v2",
    frame_index: index,
    timestamp_sec: index * 0.1,
    task_trace: traces,
  } as unknown as SafetyGuardianDebugFrame;
}

const groups = buildTaskTraceGroups([
  trace("WorldModel", 4),
  trace("WorldModel/Lanes", 1.5),
  trace("WorldModel/Occ", 2.5),
  trace("Risk", 6),
]);
assert(groups.length === 2, "two stages");
assert(groups[0].name === "WorldModel", "world model first");
assert(groups[0].children.length === 2, "world model children");
assert(groups[1].stageTrace?.duration_ms === 6, "risk stage duration");

const series = buildTaskTimingSeries([
  frame(1, [
    trace("WorldModel", 4),
    trace("WorldModel/Lanes", 1),
    trace("WorldModel/Occ", 3),
    trace("Risk", 6),
  ]),
  frame(2, [
    trace("WorldModel", 5),
    trace("WorldModel/Lanes", 2),
    trace("Risk", 5),
  ]),
]);

assert(series.frameIndex.join(",") === "1,2", "frame index");
const total = series.items.find((item) => item.id === TOTAL_TIME_ITEM_ID);
assert(total != null, "total_time exists");
assert(total?.kind === "total", "total_time kind");
assert(total?.durationMs[0] === 10, "total duration frame 1");
assert(total?.percent[0] === 100, "total percent is 100");
assert(total?.durationMs[1] === 10, "total duration frame 2");
const world = series.items.find(
  (item) => item.id === taskTimingItemId("stage", "WorldModel"),
);
const lanes = series.items.find(
  (item) => item.id === taskTimingItemId("task", "WorldModel/Lanes"),
);
assert(world != null, "world stage exists");
assert(lanes != null, "lanes task exists");
assert(world?.durationMs[0] === 4, "world duration frame 1");
assert(Math.abs((world?.percent[0] ?? 0) - 40) < 1e-9, "world 4/10 = 40%");
assert(Math.abs((lanes?.percent[0] ?? 0) - 10) < 1e-9, "lanes 1/10 = 10%");
assert(lanes?.durationMs[1] === 2, "lanes duration frame 2");
assert(defaultSelectedTaskIds(series).includes(TOTAL_TIME_ITEM_ID),
  "default selects total_time");
assert(defaultSelectedTaskIds(series).includes(taskTimingItemId("stage", "Risk")),
  "default selects stages");

const withProcessTime = frame(3, [
  trace("WorldModel", 4),
  trace("WorldModel/Lanes", 1),
  trace("Risk", 6),
]);
withProcessTime.process_time_ms = 12.5;
assert(frameProcessTimeMs(withProcessTime) === 12.5,
  "recorded process_time_ms wins over stage sum");
const processSeries = buildTaskTimingSeries([withProcessTime]);
const processTotal = processSeries.items.find(
  (item) => item.id === TOTAL_TIME_ITEM_ID,
);
assert(processTotal?.durationMs[0] === 12.5,
  "timing curve total_time uses process_time_ms");

const ranks = buildTaskTimingRanks(series);
const totalRank = ranks.get(TOTAL_TIME_ITEM_ID);
const riskRank = ranks.get(taskTimingItemId("stage", "Risk"));
const worldRank = ranks.get(taskTimingItemId("stage", "WorldModel"));
const lanesRank = ranks.get(taskTimingItemId("task", "WorldModel/Lanes"));
assert(totalRank?.avgMs === 10, "total avg");
assert(totalRank?.maxMs === 10, "total max");
assert(totalRank?.avgRank == null, "total is not ranked");
assert(totalRank?.maxRank == null, "total max is not ranked");
assert(Math.abs((riskRank?.avgMs ?? 0) - 5.5) < 1e-9, "risk avg 5.5");
assert(riskRank?.maxMs === 6, "risk max 6");
assert(riskRank?.avgRank == null, "stage is not ranked");
assert(worldRank?.avgRank == null, "world stage is not ranked");
assert(lanesRank?.avgRank === 2, "lanes avg rank among child tasks");
const occRank = ranks.get(taskTimingItemId("task", "WorldModel/Occ"));
assert(occRank?.avgRank === 1, "occ avg rank among child tasks");
assert(formatRankStat(1, 0.37) === "1#_0.37ms", "rank label milliseconds");
assert(formatRankStat(2, 6) === "2#_6.00ms", "rank label whole milliseconds");
assert(formatRankStat(null, 5.5) === "5.50ms", "unranked duration");
assert(lanes?.durationMs[1] === 2, "current y at mouse x uses series value");

console.log("task timing analysis tests passed");
