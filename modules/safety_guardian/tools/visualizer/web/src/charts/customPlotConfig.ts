export const CUSTOM_PLOT_CONFIG_SCHEMA = "safety_guardian.plot_config.v1";

export type CustomPlotYAxisMode = "auto" | "manual";

export interface CustomPlotSeries {
  id: string;
  path: string;
  label: string;
  color: string;
  visible: boolean;
}

export interface CustomPlotDefinition {
  id: string;
  title: string;
  yAxisMode: CustomPlotYAxisMode;
  yMin: number | null;
  yMax: number | null;
  series: CustomPlotSeries[];
}

export interface CustomPlotConfig {
  schema: typeof CUSTOM_PLOT_CONFIG_SCHEMA;
  plots: CustomPlotDefinition[];
}

let generatedId = 0;

export function createCustomPlotId(prefix: "plot" | "series"): string {
  generatedId += 1;
  return `${prefix}-${Date.now()}-${generatedId}`;
}

export function createCustomPlotSeries(
  path = "",
  label = "",
  color = "#1f6feb",
): CustomPlotSeries {
  return {
    id: createCustomPlotId("series"),
    path,
    label,
    color,
    visible: true,
  };
}

export function createCustomPlot(title = "新曲线图"): CustomPlotDefinition {
  return {
    id: createCustomPlotId("plot"),
    title,
    yAxisMode: "auto",
    yMin: null,
    yMax: null,
    series: [createCustomPlotSeries()],
  };
}

export function defaultCustomPlotConfig(): CustomPlotConfig {
  return {
    schema: CUSTOM_PLOT_CONFIG_SCHEMA,
    plots: [
      {
        id: createCustomPlotId("plot"),
        title: "纵向控制",
        yAxisMode: "auto",
        yMin: null,
        yMax: null,
        series: [
          createCustomPlotSeries("ego.speed_mps", "自车速度", "#1f6feb"),
          createCustomPlotSeries(
            "control_status.acceleration_cmd_mps2",
            "期望加速度",
            "#f97316",
          ),
        ],
      },
      {
        id: createCustomPlotId("plot"),
        title: "SafetyGuardian 制动",
        yAxisMode: "auto",
        yMin: null,
        yMax: null,
        series: [
          createCustomPlotSeries("action.decelerate", "SG 减速度", "#dc2626"),
        ],
      },
    ],
  };
}

export type CustomPlotPathToken = string | number;

const LEGACY_CONTROL_AUTHORITY_PATH = "safety_codriver.control_authority";
const CONTROL_PERMISSION_PATH = "safety_codriver.control_permission";

export function migrateCustomPlotPath(path: string): string {
  const trimmed = path.trim();
  if (trimmed === LEGACY_CONTROL_AUTHORITY_PATH ||
      trimmed.startsWith(`${LEGACY_CONTROL_AUTHORITY_PATH}.`)) {
    return `${CONTROL_PERMISSION_PATH}${trimmed.slice(LEGACY_CONTROL_AUTHORITY_PATH.length)}`;
  }
  return trimmed;
}

export function parseCustomPlotPath(path: string): CustomPlotPathToken[] | null {
  const trimmed = path.trim();
  if (trimmed.length === 0) {
    return null;
  }
  const tokens: CustomPlotPathToken[] = [];
  let cursor = 0;
  while (cursor < trimmed.length) {
    const identifier = /^[A-Za-z_$][A-Za-z0-9_$]*/.exec(trimmed.slice(cursor));
    if (identifier == null) {
      return null;
    }
    tokens.push(identifier[0]);
    cursor += identifier[0].length;
    while (trimmed[cursor] === "[") {
      const index = /^\[(\d+)\]/.exec(trimmed.slice(cursor));
      if (index == null) {
        return null;
      }
      tokens.push(Number.parseInt(index[1], 10));
      cursor += index[0].length;
    }
    if (cursor === trimmed.length) {
      break;
    }
    if (trimmed[cursor] !== ".") {
      return null;
    }
    cursor += 1;
    if (cursor === trimmed.length) {
      return null;
    }
  }
  return tokens;
}

export function resolveCustomPlotValue(root: unknown, path: string): number | null {
  const migratedPath = migrateCustomPlotPath(path);
  const tokens = parseCustomPlotPath(migratedPath);
  if (tokens == null) {
    return null;
  }
  let value: unknown = root;
  for (const token of tokens) {
    if (typeof token === "number") {
      if (!Array.isArray(value) || token >= value.length) {
        return null;
      }
      value = value[token];
      continue;
    }
    if (value == null || typeof value !== "object" || Array.isArray(value)) {
      return null;
    }
    value = (value as Record<string, unknown>)[token];
  }
  if (typeof value === "boolean") {
    return value ? 1 : 0;
  }
  if (migratedPath === "risk.severity" && typeof value === "string") {
    return { NONE: 0, WARNING: 1, IMMINENT: 2, CRITICAL: 3 }[value] ?? null;
  }
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

function requireObject(value: unknown, location: string): Record<string, unknown> {
  if (value == null || typeof value !== "object" || Array.isArray(value)) {
    throw new Error(`${location} must be an object`);
  }
  return value as Record<string, unknown>;
}

function requireString(value: unknown, location: string): string {
  if (typeof value !== "string") {
    throw new Error(`${location} must be a string`);
  }
  return value;
}

function nullableFiniteNumber(value: unknown, location: string): number | null {
  if (value == null) {
    return null;
  }
  if (typeof value !== "number" || !Number.isFinite(value)) {
    throw new Error(`${location} must be a finite number or null`);
  }
  return value;
}

export function parseCustomPlotConfig(value: unknown): CustomPlotConfig {
  const config = requireObject(value, "config");
  if (config.schema !== CUSTOM_PLOT_CONFIG_SCHEMA) {
    throw new Error(`unsupported plot config schema: ${String(config.schema)}`);
  }
  if (!Array.isArray(config.plots)) {
    throw new Error("config.plots must be an array");
  }
  const plotIds = new Set<string>();
  const plots = config.plots.map((rawPlot, plotIndex): CustomPlotDefinition => {
    const location = `config.plots[${plotIndex}]`;
    const plot = requireObject(rawPlot, location);
    const yAxisMode = requireString(plot.yAxisMode, `${location}.yAxisMode`);
    if (yAxisMode !== "auto" && yAxisMode !== "manual") {
      throw new Error(`${location}.yAxisMode must be auto or manual`);
    }
    const yMin = nullableFiniteNumber(plot.yMin, `${location}.yMin`);
    const yMax = nullableFiniteNumber(plot.yMax, `${location}.yMax`);
    if (yAxisMode === "manual" && (yMin == null || yMax == null || yMin >= yMax)) {
      throw new Error(`${location} manual Y axis requires yMin < yMax`);
    }
    if (!Array.isArray(plot.series)) {
      throw new Error(`${location}.series must be an array`);
    }
    const plotId = requireString(plot.id, `${location}.id`);
    if (plotIds.has(plotId)) {
      throw new Error(`${location}.id must be unique`);
    }
    plotIds.add(plotId);
    const seriesIds = new Set<string>();
    const series = plot.series.map((rawSeries, seriesIndex): CustomPlotSeries => {
      const seriesLocation = `${location}.series[${seriesIndex}]`;
      const item = requireObject(rawSeries, seriesLocation);
      const path = migrateCustomPlotPath(
        requireString(item.path, `${seriesLocation}.path`),
      );
      if (path.length > 0 && parseCustomPlotPath(path) == null) {
        throw new Error(`${seriesLocation}.path is invalid`);
      }
      const color = requireString(item.color, `${seriesLocation}.color`);
      if (!/^#[0-9a-fA-F]{6}$/.test(color)) {
        throw new Error(`${seriesLocation}.color must use #RRGGBB`);
      }
      if (typeof item.visible !== "boolean") {
        throw new Error(`${seriesLocation}.visible must be boolean`);
      }
      const seriesId = requireString(item.id, `${seriesLocation}.id`);
      if (seriesIds.has(seriesId)) {
        throw new Error(`${seriesLocation}.id must be unique`);
      }
      seriesIds.add(seriesId);
      return {
        id: seriesId,
        path,
        label: requireString(item.label, `${seriesLocation}.label`),
        color,
        visible: item.visible,
      };
    });
    return {
      id: plotId,
      title: requireString(plot.title, `${location}.title`),
      yAxisMode,
      yMin,
      yMax,
      series,
    };
  });
  return { schema: CUSTOM_PLOT_CONFIG_SCHEMA, plots };
}

export function serializeCustomPlotConfig(config: CustomPlotConfig): string {
  return `${JSON.stringify(config, null, 2)}\n`;
}
