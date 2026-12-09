export const LANE_WIDTH_M = 3.75;
export const NON_MOTOR_WIDTH_M = 3.0;
export const DASH_LENGTH_M = 4;
export const DASH_GAP_M = 8;
export const TREE_SPACING_M = 20;
export const POST_SPACING_M = 12;
export const TREE_MARGIN_M = 2.4;
export const MAX_LANE_COUNT = 6;

export interface VirtualSceneRoadConfig {
  left_lane_count: number;
  right_lane_count: number;
  has_non_motor_lane: boolean;
  // straight=直道示意；sim=拉取当前仿真器 /api/map 的真实路网做参照
  kind: "straight" | "sim";
}

export const DEFAULT_ROAD: VirtualSceneRoadConfig = {
  left_lane_count: 1,
  right_lane_count: 2,
  has_non_motor_lane: false,
  kind: "straight",
};

export function clampLaneCount(value: number, min = 0): number {
  if (!Number.isFinite(value)) {
    return min;
  }
  return Math.max(min, Math.min(MAX_LANE_COUNT, Math.trunc(value)));
}

export function roadDefaults(
  partial: Partial<VirtualSceneRoadConfig> = {},
): VirtualSceneRoadConfig {
  return {
    left_lane_count: clampLaneCount(
      partial.left_lane_count ?? DEFAULT_ROAD.left_lane_count,
    ),
    right_lane_count: clampLaneCount(
      partial.right_lane_count ?? DEFAULT_ROAD.right_lane_count,
      1,
    ),
    has_non_motor_lane: Boolean(partial.has_non_motor_lane),
    kind: partial.kind === "sim" ? "sim" : "straight",
  };
}

export interface RoadRect {
  y: number;
  height: number;
  fill: string;
}

export interface RoadLine {
  y: number;
  color: string;
  width: number;
}

export interface RoadLabel {
  y: number;
  text: string;
}

export interface RoadLayout {
  leftLaneCount: number;
  rightLaneCount: number;
  hasNonMotor: boolean;
  motorLeftEdge: number;
  motorRightEdge: number;
  leftEdge: number;
  rightEdge: number;
  treeLeftY: number;
  treeRightY: number;
  motorRects: RoadRect[];
  nonMotorRects: RoadRect[];
  solidLines: RoadLine[];
  yellowLines: RoadLine[];
  dashedYs: number[];
  labels: RoadLabel[];
}

export function buildRoadLayout(
  road: Partial<VirtualSceneRoadConfig> = {},
): RoadLayout {
  const config = roadDefaults(road);
  const w = LANE_WIDTH_M;
  const oppositeN = config.left_lane_count;
  const sameN = config.right_lane_count;
  const motorLeftEdge = (oppositeN + 0.5) * w;
  const motorRightEdge = (sameN - 0.5) * w;
  const leftEdge =
    motorLeftEdge + (config.has_non_motor_lane ? NON_MOTOR_WIDTH_M : 0);
  const rightEdge =
    motorRightEdge + (config.has_non_motor_lane ? NON_MOTOR_WIDTH_M : 0);

  const motorRects: RoadRect[] = [
    {
      y: -motorRightEdge,
      height: motorLeftEdge + motorRightEdge,
      fill: "#8b939c",
    },
  ];
  if (oppositeN > 0) {
    motorRects.push({
      y: w / 2,
      height: motorLeftEdge - w / 2,
      fill: "#7d868f",
    });
  }

  const nonMotorRects: RoadRect[] = [];
  if (config.has_non_motor_lane) {
    nonMotorRects.push({
      y: motorLeftEdge,
      height: NON_MOTOR_WIDTH_M,
      fill: "#6f8f62",
    });
    nonMotorRects.push({
      y: -motorRightEdge - NON_MOTOR_WIDTH_M,
      height: NON_MOTOR_WIDTH_M,
      fill: "#6f8f62",
    });
  }

  const solidLines: RoadLine[] = [
    { y: motorLeftEdge, color: "#f8fafc", width: 0.16 },
    { y: -motorRightEdge, color: "#f8fafc", width: 0.16 },
  ];
  if (config.has_non_motor_lane) {
    solidLines.push(
      { y: leftEdge, color: "#f8fafc", width: 0.14 },
      { y: -rightEdge, color: "#f8fafc", width: 0.14 },
    );
  }

  const yellowLines: RoadLine[] = [];
  const dashedYs: number[] = [];
  if (oppositeN > 0) {
    yellowLines.push(
      { y: w / 2 + 0.08, color: "#facc15", width: 0.12 },
      { y: w / 2 - 0.08, color: "#facc15", width: 0.12 },
    );
    for (let i = 1; i < oppositeN; ++i) {
      dashedYs.push((i + 0.5) * w);
    }
  } else {
    solidLines.push({ y: w / 2, color: "#f8fafc", width: 0.16 });
  }
  for (let i = 0; i < sameN - 1; ++i) {
    dashedYs.push(-(i + 0.5) * w);
  }

  const labels: RoadLabel[] = [{ y: 0, text: "自车 y=0" }];
  for (let i = 1; i <= oppositeN; ++i) {
    const y = i * w;
    labels.push({ y, text: `对向${i} y=${y.toFixed(2)}` });
  }
  for (let i = 1; i < sameN; ++i) {
    const y = -i * w;
    labels.push({ y, text: `同向${i + 1} y=${y.toFixed(2)}` });
  }
  if (config.has_non_motor_lane) {
    const leftY = motorLeftEdge + NON_MOTOR_WIDTH_M / 2;
    const rightY = -(motorRightEdge + NON_MOTOR_WIDTH_M / 2);
    labels.push({ y: leftY, text: `非机 y=${leftY.toFixed(2)}` });
    labels.push({ y: rightY, text: `非机 y=${rightY.toFixed(2)}` });
  }

  return {
    leftLaneCount: oppositeN,
    rightLaneCount: sameN,
    hasNonMotor: config.has_non_motor_lane,
    motorLeftEdge,
    motorRightEdge,
    leftEdge,
    rightEdge,
    treeLeftY: leftEdge + TREE_MARGIN_M,
    treeRightY: -(rightEdge + TREE_MARGIN_M),
    motorRects,
    nonMotorRects,
    solidLines,
    yellowLines,
    dashedYs,
    labels,
  };
}

export interface SceneDash {
  x1: number;
  x2: number;
  y: number;
}

export interface SceneTree {
  x: number;
  y: number;
  kind: "round" | "pine";
  worldS: number;
}

export interface ScenePost {
  x: number;
  y: number;
  worldS: number;
}

export interface PreviewScenery {
  egoTravelM: number;
  layout: RoadLayout;
  dashes: SceneDash[];
  trees: SceneTree[];
  posts: ScenePost[];
}

export interface ViewExtent {
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
}

export function padViewExtentToAspect(
  extent: ViewExtent,
  viewportWidthPx: number,
  viewportHeightPx: number,
): ViewExtent {
  const contentW = extent.maxX - extent.minX;
  const contentH = extent.maxY - extent.minY;
  if (
    contentW <= 0 ||
    contentH <= 0 ||
    viewportWidthPx <= 0 ||
    viewportHeightPx <= 0
  ) {
    return extent;
  }
  const viewportAspect = viewportWidthPx / viewportHeightPx;
  const contentAspect = contentW / contentH;
  if (viewportAspect > contentAspect) {
    const extra = contentH * viewportAspect - contentW;
    return {
      ...extent,
      minX: extent.minX - extra / 2,
      maxX: extent.maxX + extra / 2,
    };
  }
  const extra = contentW / viewportAspect - contentH;
  return {
    ...extent,
    minY: extent.minY - extra / 2,
    maxY: extent.maxY + extra / 2,
  };
}

export const PREVIEW_MIN_ZOOM = 0.4;
export const PREVIEW_MAX_ZOOM = 10;

export function clampPreviewZoom(zoom: number): number {
  if (!Number.isFinite(zoom)) {
    return 1;
  }
  return Math.max(PREVIEW_MIN_ZOOM, Math.min(PREVIEW_MAX_ZOOM, zoom));
}

export function viewExtentCenter(extent: ViewExtent): { x: number; y: number } {
  return {
    x: 0.5 * (extent.minX + extent.maxX),
    y: 0.5 * (extent.minY + extent.maxY),
  };
}

export function zoomViewExtent(
  fitted: ViewExtent,
  zoom: number,
  centerX: number,
  centerY: number,
): ViewExtent {
  const z = clampPreviewZoom(zoom);
  const width = (fitted.maxX - fitted.minX) / z;
  const height = (fitted.maxY - fitted.minY) / z;
  return {
    minX: centerX - 0.5 * width,
    maxX: centerX + 0.5 * width,
    minY: centerY - 0.5 * height,
    maxY: centerY + 0.5 * height,
  };
}

function worldToVehicleX(worldS: number, egoTravelM: number): number {
  return worldS - egoTravelM;
}

function iterateWorldMarks(
  egoTravelM: number,
  xMin: number,
  xMax: number,
  spacing: number,
  phase = 0,
): number[] {
  const worldMin = xMin + egoTravelM;
  const worldMax = xMax + egoTravelM;
  const start = Math.floor((worldMin - phase) / spacing) * spacing + phase;
  const marks: number[] = [];
  for (let worldS = start; worldS <= worldMax + spacing; worldS += spacing) {
    marks.push(worldS);
  }
  return marks;
}

export function previewSceneryInVehicle(
  egoSpeedMps: number,
  ageSec: number,
  xMin: number,
  xMax: number,
  road: Partial<VirtualSceneRoadConfig> = {},
): PreviewScenery {
  const layout = buildRoadLayout(road);
  const egoTravelM = Math.max(0, egoSpeedMps) * Math.max(0, ageSec);
  const padMin = xMin;
  const padMax = xMax;
  const dashPeriod = DASH_LENGTH_M + DASH_GAP_M;
  const dashes: SceneDash[] = [];
  for (const y of layout.dashedYs) {
    for (const worldS of iterateWorldMarks(
      egoTravelM,
      padMin,
      padMax,
      dashPeriod,
    )) {
      const x1 = Math.max(padMin, worldToVehicleX(worldS, egoTravelM));
      const x2 = Math.min(padMax, worldToVehicleX(worldS + DASH_LENGTH_M, egoTravelM));
      if (x2 <= x1) {
        continue;
      }
      dashes.push({ x1, x2, y });
    }
  }

  const trees: SceneTree[] = [];
  for (const worldS of iterateWorldMarks(
    egoTravelM,
    padMin,
    padMax,
    TREE_SPACING_M,
  )) {
    trees.push({
      x: worldToVehicleX(worldS, egoTravelM),
      y: layout.treeLeftY,
      kind: Math.round(worldS / TREE_SPACING_M) % 2 === 0 ? "round" : "pine",
      worldS,
    });
    trees.push({
      x: worldToVehicleX(worldS + TREE_SPACING_M / 2, egoTravelM),
      y: layout.treeRightY,
      kind:
        Math.round((worldS + TREE_SPACING_M / 2) / TREE_SPACING_M) % 2 === 0
          ? "pine"
          : "round",
      worldS: worldS + TREE_SPACING_M / 2,
    });
  }

  const posts: ScenePost[] = [];
  for (const worldS of iterateWorldMarks(
    egoTravelM,
    padMin,
    padMax,
    POST_SPACING_M,
    POST_SPACING_M / 2,
  )) {
    posts.push({
      x: worldToVehicleX(worldS, egoTravelM),
      y: layout.leftEdge + 0.45,
      worldS,
    });
    posts.push({
      x: worldToVehicleX(worldS, egoTravelM),
      y: -(layout.rightEdge + 0.45),
      worldS,
    });
  }

  return { egoTravelM, layout, dashes, trees, posts };
}
