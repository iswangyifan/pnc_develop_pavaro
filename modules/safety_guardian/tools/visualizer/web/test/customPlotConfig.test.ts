import assert from "node:assert/strict";

import {
  CUSTOM_PLOT_CONFIG_SCHEMA,
  defaultCustomPlotConfig,
  migrateCustomPlotPath,
  parseCustomPlotConfig,
  parseCustomPlotPath,
  resolveCustomPlotValue,
  serializeCustomPlotConfig,
} from "../src/charts/customPlotConfig";

const frame = {
  ego: { speed_mps: 12.5, valid: true, missing: null },
  prediction_obstacles: [
    { id: 9, x: 20, active: false },
    { id: 10, x: Number.POSITIVE_INFINITY },
  ],
};

assert.deepEqual(parseCustomPlotPath("ego.speed_mps"), ["ego", "speed_mps"]);
assert.deepEqual(parseCustomPlotPath("prediction_obstacles[0].x"), [
  "prediction_obstacles",
  0,
  "x",
]);
assert.equal(parseCustomPlotPath("prediction_obstacles[-1].x"), null);
assert.equal(parseCustomPlotPath("prediction_obstacles[].x"), null);
assert.equal(parseCustomPlotPath("ego."), null);
assert.equal(parseCustomPlotPath(""), null);

assert.equal(resolveCustomPlotValue(frame, "ego.speed_mps"), 12.5);
assert.equal(resolveCustomPlotValue(frame, "ego.valid"), 1);
assert.equal(resolveCustomPlotValue(frame, "prediction_obstacles[0].active"), 0);
assert.equal(resolveCustomPlotValue(frame, "prediction_obstacles[0].x"), 20);
assert.equal(resolveCustomPlotValue(frame, "prediction_obstacles[3].x"), null);
assert.equal(resolveCustomPlotValue(frame, "prediction_obstacles[1].x"), null);
assert.equal(resolveCustomPlotValue(frame, "ego.missing"), null);
assert.equal(resolveCustomPlotValue(frame, "ego.unknown"), null);
assert.equal(resolveCustomPlotValue({ risk: { severity: "NONE" } }, "risk.severity"), 0);
assert.equal(resolveCustomPlotValue({ risk: { severity: "CRITICAL" } }, "risk.severity"), 3);
assert.equal(
  migrateCustomPlotPath("safety_codriver.control_authority.effective_level_value"),
  "safety_codriver.control_permission.effective_level_value",
);
assert.equal(
  resolveCustomPlotValue(
    { safety_codriver: { control_permission: { effective_level_value: 1 } } },
    "safety_codriver.control_authority.effective_level_value",
  ),
  1,
);

const defaultConfig = defaultCustomPlotConfig();
const roundTrip = parseCustomPlotConfig(
  JSON.parse(serializeCustomPlotConfig(defaultConfig)) as unknown,
);
assert.equal(roundTrip.schema, CUSTOM_PLOT_CONFIG_SCHEMA);
assert.equal(roundTrip.plots.length, 2);
assert.equal(roundTrip.plots[0].series[0].path, "ego.speed_mps");

const legacyPathConfig = defaultCustomPlotConfig();
legacyPathConfig.plots[0].series[0].path =
  "safety_codriver.control_authority.released_level_value";
assert.equal(
  parseCustomPlotConfig(JSON.parse(serializeCustomPlotConfig(legacyPathConfig)))
    .plots[0].series[0].path,
  "safety_codriver.control_permission.released_level_value",
);

const configWithEmptySeries = defaultCustomPlotConfig();
configWithEmptySeries.plots[0].series[0].path = "";
assert.equal(
  parseCustomPlotConfig(JSON.parse(serializeCustomPlotConfig(configWithEmptySeries))).plots[0]
    .series[0].path,
  "",
);

assert.throws(
  () => parseCustomPlotConfig({ schema: "wrong", plots: [] }),
  /unsupported plot config schema/,
);
assert.throws(
  () =>
    parseCustomPlotConfig({
      schema: CUSTOM_PLOT_CONFIG_SCHEMA,
      plots: [{
        id: "plot",
        title: "bad range",
        yAxisMode: "manual",
        yMin: 5,
        yMax: 1,
        series: [],
      }],
    }),
  /manual Y axis requires yMin < yMax/,
);
assert.throws(
  () =>
    parseCustomPlotConfig({
      schema: CUSTOM_PLOT_CONFIG_SCHEMA,
      plots: [{
        id: "plot",
        title: "bad path",
        yAxisMode: "auto",
        yMin: null,
        yMax: null,
        series: [{
          id: "series",
          path: "prediction_obstacles[-1].x",
          label: "bad",
          color: "#ffffff",
          visible: true,
        }],
      }],
    }),
  /path is invalid/,
);
assert.throws(
  () =>
    parseCustomPlotConfig({
      schema: CUSTOM_PLOT_CONFIG_SCHEMA,
      plots: [
        { id: "duplicate", title: "a", yAxisMode: "auto", yMin: null, yMax: null, series: [] },
        { id: "duplicate", title: "b", yAxisMode: "auto", yMin: null, yMax: null, series: [] },
      ],
    }),
  /id must be unique/,
);

console.log("custom plot config tests passed");
