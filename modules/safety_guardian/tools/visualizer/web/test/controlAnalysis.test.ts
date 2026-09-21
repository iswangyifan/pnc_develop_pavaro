import assert from "node:assert/strict";

import type { SafetyGuardianDebugFrame } from "../src/data/debugFrame";
import {
  buildControlAnalysisPlotView,
  buildControlAnalysisSeries,
  controlAnalysisHasValues,
  defaultControlAnalysisLayout,
  formatControlFieldValue,
  formatControlValue,
  normalizeControlAnalysisLayout,
  resizeControlAnalysisLayout,
  toggleControlAnalysisPlotField,
} from "../src/analysis/controlAnalysis";

function frame(
  index: number,
  tracking: Record<string, number>,
  hnpWorkStatus?: number,
): SafetyGuardianDebugFrame {
  return {
    schema: "safety_guardian.debug_frame.v2",
    frame_index: index,
    timestamp_sec: index * 0.1,
    trajectory_tracking_control: tracking,
    ego:
      hnpWorkStatus == null
        ? undefined
        : {
            hnp_work_status: hnpWorkStatus,
            hnp_status_name: hnpWorkStatus === 3 ? "HNP_CONTROL" : "HNP_READY",
          },
  } as unknown as SafetyGuardianDebugFrame;
}

const series = buildControlAnalysisSeries([
  frame(
    1,
    {
      cross_track_error_m: 0.2,
      heading_error_deg: 1.5,
      limited_steering_deg: 8,
    },
    3,
  ),
  frame(
    2,
    {
      cross_track_error_m: 0.4,
      heading_error_deg: 2,
      limited_steering_deg: 10,
    },
    2,
  ),
]);

assert.equal(series.frameIndex.join(","), "1,2");
assert.ok(series.variables.some((item) => item.id === "cross_track_error_m"));
const cte = series.variables.find((item) => item.id === "cross_track_error_m");
const limited = series.variables.find((item) => item.id === "limited_steering_deg");
assert.equal(cte?.values[0], 0.2);
assert.equal(cte?.values[1], 0.4);
assert.equal(limited?.values[1], 10);
assert.equal(controlAnalysisHasValues(series), true);
assert.equal(controlAnalysisHasValues(buildControlAnalysisSeries([])), false);
assert.equal(formatControlValue(0.2), "0.200");
assert.equal(formatControlValue(null), "-");
const hnp = series.variables.find((item) => item.id === "hnp_work_status");
assert.deepEqual(hnp?.values, [3, 2]);
assert.equal(formatControlFieldValue(hnp ?? { tickLabels: undefined }, 3), "CONTROL");
assert.equal(hnp?.stepped, true);

const layout = defaultControlAnalysisLayout();
assert.equal(layout.rows, 2);
assert.equal(layout.cols, 2);
assert.equal(layout.plots.length, 4);
const firstPlot = buildControlAnalysisPlotView(series, layout, 0);
assert.equal(firstPlot.items[0]?.id, "cross_track_error_m");

const resized = resizeControlAnalysisLayout(layout, 1, 3);
assert.equal(resized.plots.length, 3);
assert.deepEqual(resized.plots[0].fieldIds, layout.plots[0].fieldIds);

const toggled = toggleControlAnalysisPlotField(layout, 0, "heading_error_deg");
assert.ok(toggled.plots[0].fieldIds.includes("heading_error_deg"));
const cleared = toggleControlAnalysisPlotField(toggled, 0, "heading_error_deg");
assert.ok(!cleared.plots[0].fieldIds.includes("heading_error_deg"));

const normalized = normalizeControlAnalysisLayout({
  rows: 9,
  cols: 0,
  plots: [{ fieldIds: ["missing", "cross_track_error_m", "cross_track_error_m"] }],
});
assert.equal(normalized.rows, 4);
assert.equal(normalized.cols, 1);
assert.deepEqual(normalized.plots[0].fieldIds, ["cross_track_error_m"]);

console.log("control analysis tests passed");
