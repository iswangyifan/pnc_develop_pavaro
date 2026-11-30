import { Application, Container, FillPattern, Graphics, Text, Texture } from "pixi.js";
import {
  forwardRef,
  useEffect,
  useImperativeHandle,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import {
  ChevronDown,
  ChevronLeft,
  ChevronRight,
  Crosshair,
  Pin,
  RotateCcw,
  Ruler,
  X,
  ZoomIn,
  ZoomOut,
} from "lucide-react";

import {
  EgoPredictedTrajectorySampleDebug,
  effectiveRiskSeverity,
  effectiveRiskSource,
  LaneLineDebug,
  LateralEscapeSideDebug,
  LayerVisibility,
  Point2D,
  PlatoonObjectDebug,
  RiskEvidenceDebug,
  RiskSeverity,
  SafetyGuardianDebugFrame,
  evidenceType,
  evidenceTargetId,
  collisionEventTtcSec,
  severityColor,
} from "../data/debugFrame";
import {
  occPolygonInfoFields,
  obstacleInfoFields,
  rawOccPolygonAtIndex,
  rawObstacleById,
} from "../analysis/rawObjectFields";
import {
  EGO_REGION_FILL_ALPHA,
  EGO_REGION_FILL_COLOR,
  EGO_REGION_STROKE_COLOR,
  EGO_REGION_STROKE_WIDTH,
  isKnownEgoRegionName,
} from "../data/egoRegionMapLayers";
import {
  egoLocalToWorld as egoLocalToWorldCoordinates,
  worldToEgoLocal as worldToEgoLocalCoordinates,
  historyPointsToEgoView,
  resolveEgoWorldPoseFromDebugFrame,
} from "./egoViewTransform";
import {
  EgoViewState,
  recenterEgoView,
  resetEgoViewZoom,
  zoomEgoView,
} from "./egoViewState";
import { classifiedOccPolygons, classifiedOccEntries } from "../data/displayFrame";
import { VehicleStatePanel } from "../analysis/VehicleStatePanel";
import { ActionRequestCurvesPanel } from "../analysis/ActionRequestCurvesPanel";

interface Props {
  frame: SafetyGuardianDebugFrame | null;
  /** Raw debug frame for OCC / obstacle inspector fields (see ../PRINCIPLES.md). */
  infoFrame?: SafetyGuardianDebugFrame | null;
  frames?: SafetyGuardianDebugFrame[];
  currentIndex?: number;
  onSelectFrame?: (index: number) => void;
  isPlaying: boolean;
  layers: LayerVisibility;
  onSelectDebugTarget?: (target: DebugSelectionTarget | null) => void;
  selectedLateralEscapeCandidateId?: string | null;
  predictionTimeResetToken?: number;
  /** World-frame ego path overlay for takeover analysis (post-takeover horizon). */
  takeoverPathOverlay?: Array<{ x: number; y: number }> | null;
  /** Ego-local kinematic prediction from current speed / accel / lat accel. */
  kinematicPredictOverlay?: Array<{ x: number; y: number }> | null;
}

export interface PixiWorldViewHandle {
  recenterOnEgo: () => void;
}

interface PixiLayers {
  grid: Graphics;
  lane: Graphics;
  refLines: Graphics;
  lateralEscape: Graphics;
  platoon: Graphics;
  freespace: Graphics;
  planning: Graphics;
  yawRatePredictedTrajectory: Graphics;
  egoLaneCenterlineTrajectory: Graphics;
  egoHistoryPath: Graphics;
  leadHistoryPath: Graphics;
  egoPredictedTrajectory: Graphics;
  egoPredictedTrajectorySamples: Graphics;
  coarseEnvelope: Graphics;
  egoRegionMap: Graphics;
  occInner: Graphics;
  occObstacle: Graphics;
  occTarget: Graphics;
  occStatic: Graphics;
  occDynamic: Graphics;
  prediction: Graphics;
  predictionStep: Graphics;
  evidence: Graphics;
  ego: Graphics;
  measure: Graphics;
  takeoverPath: Graphics;
  kinematicPredict: Graphics;
  labels: Container;
}

interface NumericPoint2D {
  x: number;
  y: number;
}

interface ViewTransform {
  originX: number;
  originY: number;
  baseScale: number;
  scale: number;
  centerX: number;
  centerY: number;
  egoX: number;
  egoY: number;
  egoHeading: number;
}

export interface InspectionField {
  label: string;
  value: string;
}

export type DebugSelectionKind =
  | "prediction_obstacle"
  | "occ_polygon"
  | "static_occ_polygon"
  | "dynamic_occ_polygon"
  | "lateral_escape_candidate"
  | "other";

export interface DebugSelectionTarget {
  kind: DebugSelectionKind;
  id: string;
  title: string;
  targetId?: string;
  source?: string;
  index?: number;
  candidateId?: string;
  fields: InspectionField[];
}

interface InspectionTarget {
  kind: string;
  title: string;
  color: string;
  screenX: number;
  screenY: number;
  fields: InspectionField[];
  selection?: DebugSelectionTarget;
  pinKey?: string;
}

function resolveInspectionPinKey(target: InspectionTarget): string {
  if (target.pinKey != null && target.pinKey !== "") {
    return target.pinKey;
  }
  if (target.selection != null) {
    return `${target.selection.kind}:${target.selection.id}`;
  }
  return `${target.kind}:${target.title}`;
}

interface MeasurementSegment {
  start: NumericPoint2D;
  end: NumericPoint2D;
}

interface MeasurementState {
  enabled: boolean;
  /** Completed measure segments (kept until clear). */
  segments: MeasurementSegment[];
  /** In-progress segment start; null when idle between segments. */
  start: NumericPoint2D | null;
  preview: NumericPoint2D | null;
}

type FreeSpaceSampleView = NonNullable<
  NonNullable<SafetyGuardianDebugFrame["freespace"]>["samples"]
>[number];

const minZoom = 0.25;
const maxZoom = 12;
const defaultZoomScale = 2;
const neutralObjectColor = 0x94a3b8;
const neutralObjectStroke = 0x64748b;
const virtualObjectFill = 0xfef08a;
const virtualObjectStroke = 0xeab308;
const leadNormalColor = 0x0f766e;
const yawRateTrajectoryColor = 0xbe123c;
const yawRateConstOccupancyColor = 0xb0b6c0;
const egoLaneCenterlineTrajectoryColor = 0xb45309;
const trailerFillColor = 0xb0b8c0;
const trailerStrokeColor = 0x6b7280;
const trailerFillAlpha = 0.4;

function colorToNumber(color: string): number {
  return Number.parseInt(color.replace("#", ""), 16);
}

function finiteOr(value: number | null | undefined, fallback: number): number {
  return Number.isFinite(value) ? Number(value) : fallback;
}

function finiteNumber(value: number | null | undefined): number | null {
  return Number.isFinite(value) ? Number(value) : null;
}

function formatSceneNumber(value: number | null | undefined): string {
  if (!Number.isFinite(value)) {
    return "-";
  }
  return Number(value).toFixed(1);
}

function normalizeSeverity(value: unknown): RiskSeverity {
  if (
    value === "WARNING" ||
    value === "IMMINENT" ||
    value === "CRITICAL" ||
    value === "NONE"
  ) {
    return value;
  }
  return "CRITICAL";
}

function clamp(value: number, minValue: number, maxValue: number): number {
  return Math.max(minValue, Math.min(maxValue, value));
}

function isFinitePoint(point: Point2D): boolean {
  return Number.isFinite(point.x) && Number.isFinite(point.y);
}

function validPoints(points: Point2D[]): Point2D[] {
  return points.filter(isFinitePoint).map((point) => ({
    x: Number(point.x),
    y: Number(point.y),
  }));
}

function translatePoints(points: Point2D[], dx: number, dy: number): Point2D[] {
  return validPoints(points).map((point) => ({
    x: finiteOr(point.x, 0) + dx,
    y: finiteOr(point.y, 0) + dy,
  }));
}

function predictedOccPolygon(
  polygon: SafetyGuardianDebugFrame["occ_polygons"][number],
  predictionTimeSec: number,
): Point2D[] | null {
  if (predictionTimeSec <= 0.0 || polygon.has_velocity !== true) {
    return null;
  }
  return translatePoints(
    polygon.points,
    finiteOr(polygon.vx, 0) * predictionTimeSec,
    finiteOr(polygon.vy, 0) * predictionTimeSec,
  );
}

function centerOfPoints(points: Point2D[]): Point2D | null {
  const drawablePoints = validPoints(points);
  if (drawablePoints.length === 0) {
    return null;
  }
  const sum = drawablePoints.reduce(
    (acc, point) => ({
      x: finiteOr(acc.x, 0) + finiteOr(point.x, 0),
      y: finiteOr(acc.y, 0) + finiteOr(point.y, 0),
    }),
    { x: 0, y: 0 },
  );
  return {
    x: finiteOr(sum.x, 0) / drawablePoints.length,
    y: finiteOr(sum.y, 0) / drawablePoints.length,
  };
}

function isFiniteNumberValue(value: number | null | undefined): boolean {
  return Number.isFinite(value);
}

function clearLayer(layer: Graphics): void {
  layer.clear();
}

function clearLabels(layer: Container): void {
  layer.removeChildren().forEach((child) => child.destroy());
}

function worldToEgoLocal(
  point: Point2D,
  transform: ViewTransform,
): NumericPoint2D {
  const x = finiteOr(point.x, 0);
  const y = finiteOr(point.y, 0);
  return worldToEgoLocalCoordinates({ x, y }, {
    x: transform.egoX,
    y: transform.egoY,
    heading: transform.egoHeading,
  });
}

function egoLocalToWorld(
  point: NumericPoint2D,
  transform: ViewTransform,
): NumericPoint2D {
  return egoLocalToWorldCoordinates(point, {
    x: transform.egoX,
    y: transform.egoY,
    heading: transform.egoHeading,
  });
}

function egoLocalToScreen(
  point: NumericPoint2D,
  transform: ViewTransform,
): Point2D {
  return {
    x: transform.originX + (point.x - transform.centerX) * transform.scale,
    y: transform.originY - (point.y - transform.centerY) * transform.scale,
  };
}

function screenToEgoLocal(
  screenX: number,
  screenY: number,
  transform: ViewTransform,
): NumericPoint2D {
  return {
    x: transform.centerX + (screenX - transform.originX) / transform.scale,
    y: transform.centerY + (transform.originY - screenY) / transform.scale,
  };
}

function toScreen(point: Point2D, transform: ViewTransform): Point2D {
  return egoLocalToScreen(worldToEgoLocal(point, transform), transform);
}

function toWorld(
  screenX: number,
  screenY: number,
  transform: ViewTransform,
): NumericPoint2D {
  return egoLocalToWorld(screenToEgoLocal(screenX, screenY, transform), transform);
}

function polygonToScreenPoints(
  polygon: Point2D[],
  transform: ViewTransform,
): number[] {
  return polygon.flatMap((point) => {
    const screen = toScreen(point, transform);
    return [finiteOr(screen.x, 0), finiteOr(screen.y, 0)];
  });
}

function drawPolyline(
  graphics: Graphics,
  points: Point2D[],
  transform: ViewTransform,
  color: number,
  width: number,
  alpha = 1,
): void {
  const drawablePoints = validPoints(points);
  if (drawablePoints.length < 2) {
    return;
  }
  const first = toScreen(drawablePoints[0], transform);
  graphics.moveTo(finiteOr(first.x, 0), finiteOr(first.y, 0));
  drawablePoints.slice(1).forEach((point) => {
    const screen = toScreen(point, transform);
    graphics.lineTo(finiteOr(screen.x, 0), finiteOr(screen.y, 0));
  });
  graphics.stroke({ color, width, alpha, cap: "round", join: "round" });
}

function drawDashedPolyline(
  graphics: Graphics,
  points: Point2D[],
  transform: ViewTransform,
  color: number,
  width: number,
  alpha = 1,
  dashPx = 14,
  gapPx = 10,
): void {
  const drawablePoints = validPoints(points);
  if (drawablePoints.length < 2) {
    return;
  }
  let drawDash = true;
  let remaining = dashPx;
  let previous = toScreen(drawablePoints[0], transform);
  for (const point of drawablePoints.slice(1)) {
    const current = toScreen(point, transform);
    let startX = finiteOr(previous.x, 0);
    let startY = finiteOr(previous.y, 0);
    const endX = finiteOr(current.x, 0);
    const endY = finiteOr(current.y, 0);
    const dx = endX - startX;
    const dy = endY - startY;
    const length = Math.hypot(dx, dy);
    if (length <= 1.0e-6) {
      previous = current;
      continue;
    }
    let consumed = 0;
    while (consumed < length) {
      const step = Math.min(remaining, length - consumed);
      const ratio = (consumed + step) / length;
      const nextX = finiteOr(previous.x, 0) + dx * ratio;
      const nextY = finiteOr(previous.y, 0) + dy * ratio;
      if (drawDash) {
        graphics.moveTo(startX, startY);
        graphics.lineTo(nextX, nextY);
      }
      consumed += step;
      startX = nextX;
      startY = nextY;
      remaining -= step;
      if (remaining <= 1.0e-6) {
        drawDash = !drawDash;
        remaining = drawDash ? dashPx : gapPx;
      }
    }
    previous = current;
  }
  graphics.stroke({ color, width, alpha });
}

function drawPolygon(
  graphics: Graphics,
  polygon: Point2D[],
  transform: ViewTransform,
  fillColor: number,
  strokeColor: number,
  fillAlpha: number,
  strokeWidth: number,
): void {
  const drawablePolygon = validPoints(polygon);
  if (drawablePolygon.length < 2) {
    return;
  }
  graphics.poly(polygonToScreenPoints(drawablePolygon, transform), true);
  graphics.fill({ color: fillColor, alpha: fillAlpha });
  graphics.stroke({ color: strokeColor, width: strokeWidth, alpha: 0.95 });
}

const hatchPatternCache = new Map<string, FillPattern>();

function colorToHex(color: number): string {
  return `#${(color & 0xffffff).toString(16).padStart(6, "0")}`;
}

function hatchPatternForColor(color: number, spacingPx: number): FillPattern {
  const spacing = Math.max(6, spacingPx);
  const key = `${color}:${spacing}`;
  const cached = hatchPatternCache.get(key);
  if (cached != null) {
    return cached;
  }

  const tileSize = spacing * 2;
  const canvas = document.createElement("canvas");
  canvas.width = tileSize;
  canvas.height = tileSize;
  const ctx = canvas.getContext("2d");
  if (ctx != null) {
    ctx.clearRect(0, 0, tileSize, tileSize);
    ctx.strokeStyle = colorToHex(color);
    ctx.lineWidth = 1.35;
    ctx.lineCap = "square";
    const drawLine = (
      x0: number,
      y0: number,
      x1: number,
      y1: number,
    ): void => {
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.stroke();
    };
    drawLine(0, tileSize, tileSize, 0);
    drawLine(-tileSize * 0.5, tileSize * 0.5, tileSize * 0.5, -tileSize * 0.5);
    drawLine(
      tileSize * 0.5,
      tileSize * 1.5,
      tileSize * 1.5,
      tileSize * 0.5,
    );
  }

  const texture = Texture.from(canvas);
  texture.source.addressMode = "repeat";
  const pattern = new FillPattern({
    texture,
    repetition: "repeat",
    textureSpace: "global",
  });
  hatchPatternCache.set(key, pattern);
  return pattern;
}

/** Diagonal hatch fill (no solid fill) + outline for OCC-style polygons. */
function drawHatchedPolygon(
  graphics: Graphics,
  polygon: Point2D[],
  transform: ViewTransform,
  hatchColor: number,
  strokeColor: number,
  hatchAlpha: number,
  strokeWidth: number,
  spacingPx = 8,
): void {
  const drawablePolygon = validPoints(polygon);
  if (drawablePolygon.length < 3) {
    return;
  }
  const ringPoints = polygonToScreenPoints(drawablePolygon, transform);
  graphics.poly(ringPoints, true);
  graphics.fill({
    fill: hatchPatternForColor(hatchColor, spacingPx),
    alpha: Math.max(0.42, Math.min(0.88, hatchAlpha * 4.5 + 0.22)),
  });
  graphics.stroke({ color: strokeColor, width: strokeWidth, alpha: 0.95 });
}

function drawPolygonCorners(
  graphics: Graphics,
  polygon: Point2D[],
  transform: ViewTransform,
  color: number,
  radius = 3.6,
): void {
  for (const point of validPoints(polygon)) {
    const screen = toScreen(point, transform);
    graphics.circle(finiteOr(screen.x, 0), finiteOr(screen.y, 0), radius);
    graphics.fill({ color, alpha: 0.95 });
    graphics.stroke({ color: 0xffffff, width: 1.0, alpha: 0.7 });
  }
}

function obstacleContourAtPose(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  displayPose: { x: number; y: number; theta?: number | null } | null,
): Point2D[] {
  const contour = validPoints(obstacle.polygon_points ?? []);
  if (contour.length < 3) {
    return [];
  }
  if (displayPose == null) {
    return contour;
  }
  const fromX = finiteOr(obstacle.x, 0);
  const fromY = finiteOr(obstacle.y, 0);
  const fromHeading = finiteOr(obstacle.heading, 0);
  const toHeading = finiteOr(displayPose.theta, fromHeading);
  const deltaHeading = toHeading - fromHeading;
  const cosH = Math.cos(deltaHeading);
  const sinH = Math.sin(deltaHeading);
  return contour.map((point) => {
    const dx = finiteOr(point.x, fromX) - fromX;
    const dy = finiteOr(point.y, fromY) - fromY;
    return {
      x: displayPose.x + dx * cosH - dy * sinH,
      y: displayPose.y + dx * sinH + dy * cosH,
    };
  });
}

function drawObstacleContour(
  graphics: Graphics,
  contour: Point2D[],
  transform: ViewTransform,
  color: number,
): void {
  const drawable = validPoints(contour);
  if (drawable.length < 3) {
    return;
  }
  graphics.poly(polygonToScreenPoints(drawable, transform), true);
  graphics.stroke({ color, width: 1.8, alpha: 0.95 });
  for (const point of drawable) {
    const screen = toScreen(point, transform);
    graphics.circle(finiteOr(screen.x, 0), finiteOr(screen.y, 0), 2.4);
    graphics.fill({ color, alpha: 0.95 });
  }
}

const COARSE_TRACTOR_COLOR = 0x1d4ed8;
const COARSE_TRAILER_COLOR = 0x7c3aed;
const COARSE_STROKE_WIDTH = 3.4;

function drawCoarseEnvelopes(
  graphics: Graphics,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
  visibility: LayerVisibility["coarseEnvelope"],
): void {
  if (!visibility.enabled || (!visibility.tractor && !visibility.trailer)) {
    return;
  }
  const samples = frame.ego_predicted_trajectory?.trajectory_samples ?? [];
  const drawnWindows = new Set<string>();
  for (const sample of samples) {
    if (sample.coarse_envelope_valid !== true) {
      continue;
    }
    const windowKey = `${finiteOr(sample.coarse_window_t_begin, 0).toFixed(3)}:${finiteOr(
      sample.coarse_window_t_end,
      0,
    ).toFixed(3)}`;
    if (drawnWindows.has(windowKey)) {
      continue;
    }
    drawnWindows.add(windowKey);

    if (
      visibility.tractor &&
      (sample.tractor_coarse_envelope?.length ?? 0) >= 3
    ) {
      drawPolygon(
        graphics,
        sample.tractor_coarse_envelope ?? [],
        transform,
        COARSE_TRACTOR_COLOR,
        COARSE_TRACTOR_COLOR,
        0.08,
        COARSE_STROKE_WIDTH,
      );
      drawPolygonCorners(
        graphics,
        sample.tractor_coarse_envelope ?? [],
        transform,
        COARSE_TRACTOR_COLOR,
      );
    }
    if (
      visibility.trailer &&
      (sample.trailer_coarse_envelope?.length ?? 0) >= 3
    ) {
      drawPolygon(
        graphics,
        sample.trailer_coarse_envelope ?? [],
        transform,
        COARSE_TRAILER_COLOR,
        COARSE_TRAILER_COLOR,
        0.08,
        COARSE_STROKE_WIDTH,
      );
      drawPolygonCorners(
        graphics,
        sample.trailer_coarse_envelope ?? [],
        transform,
        COARSE_TRAILER_COLOR,
      );
    }
  }
}

function freeSpacePoint(
  sample: FreeSpaceSampleView,
  lateral: number,
): Point2D {
  const theta = finiteOr(sample.theta, 0);
  return {
    x: finiteOr(sample.x, 0) - Math.sin(theta) * lateral,
    y: finiteOr(sample.y, 0) + Math.cos(theta) * lateral,
  };
}

function drawFreeSpaceCenterBlockedMark(
  graphics: Graphics,
  sample: FreeSpaceSampleView,
  transform: ViewTransform,
): void {
  if (sample.center_blocked !== true) {
    return;
  }
  const screen = toScreen(
    { x: sample.x ?? null, y: sample.y ?? null },
    transform,
  );
  const x = finiteOr(screen.x, 0);
  const y = finiteOr(screen.y, 0);
  const size = 5;
  graphics.moveTo(x - size, y - size);
  graphics.lineTo(x + size, y + size);
  graphics.moveTo(x + size, y - size);
  graphics.lineTo(x - size, y + size);
  graphics.stroke({ color: 0xef4444, width: 2, alpha: 0.86 });
}

function drawFreeSpace(
  graphics: Graphics,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
): void {
  const samples = (frame.freespace?.samples ?? []).filter(
    (sample) =>
      sample.valid !== false &&
      isFiniteNumberValue(sample.x) &&
      isFiniteNumberValue(sample.y) &&
      isFiniteNumberValue(sample.theta),
  );
  if (samples.length < 2) {
    return;
  }

  const flushRegion = (region: FreeSpaceSampleView[]): void => {
    if (region.length < 2) return;
    const right = region.map((sample) =>
      freeSpacePoint(sample, finiteOr(sample.free_intervals?.[0]?.l_min, 0)),
    );
    const left = [...region].reverse().map((sample) =>
      freeSpacePoint(sample, finiteOr(sample.free_intervals?.[0]?.l_max, 0)),
    );
    const polygon = validPoints([...right, ...left]);
    if (polygon.length < 4) return;
    graphics.poly(polygonToScreenPoints(polygon, transform), true);
    graphics.fill({ color: 0x86efac, alpha: 0.28 });
  };

  let region: FreeSpaceSampleView[] = [];
  samples.forEach((sample) => {
    if ((sample.free_intervals?.length ?? 0) === 1) {
      region.push(sample);
      return;
    }
    flushRegion(region);
    region = [];
  });
  flushRegion(region);

  samples.forEach((sample) => {
    drawFreeSpaceCenterBlockedMark(graphics, sample, transform);
  });
}

function drawEvidenceTarget(
  graphics: Graphics,
  polygon: Point2D[],
  transform: ViewTransform,
  color: number,
): void {
  const drawablePolygon = validPoints(polygon);
  if (drawablePolygon.length < 2) {
    return;
  }
  graphics.poly(polygonToScreenPoints(drawablePolygon, transform), true);
  graphics.fill({ color, alpha: 0.16 });
  graphics.stroke({ color, width: 4, alpha: 0.95 });
}

function severityColorNumber(severity: string | null | undefined): number {
  return colorToNumber(severityColor(normalizeSeverity(severity)));
}

function riskSeverityForTarget(
  frame: SafetyGuardianDebugFrame,
  source: string,
  targetId: string,
): string | null {
  for (const evidence of frame.risk_evidences ?? []) {
    if (evidenceType(evidence) !== source) {
      continue;
    }
    if (targetId !== "" && evidenceTargetId(evidence) !== targetId) {
      continue;
    }
    return String(evidence.severity);
  }
  for (const event of frame.collision_events ?? []) {
    if (event.valid === false || String(event.source) !== source) {
      continue;
    }
    if (targetId !== "" && String(event.target_id ?? "") !== targetId) {
      continue;
    }
    return String(event.severity);
  }
  return null;
}

function occTargetIdForIndex(index: number): string {
  return `occ_polygon:${index}`;
}

function occIndexFromTargetId(targetId: unknown): number | null {
  const text = String(targetId ?? "");
  const prefix = "occ_polygon:";
  if (!text.startsWith(prefix)) {
    return null;
  }
  const index = Number.parseInt(text.slice(prefix.length), 10);
  return Number.isFinite(index) && index >= 0 ? index : null;
}

/** PerceptionObstacle.Type labels (EmObstacleType / PerceptionObstacle.Type). */
function obsTypeLabel(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  const n = Math.trunc(Number(value));
  const names: Record<number, string> = {
    0: "UNKNOWN",
    1: "VEHICLE",
    2: "BICYCLE",
    3: "BARRIER",
    4: "SIGN",
    5: "PEDESTRIAN",
    6: "ANIMAL",
    7: "GROUND",
    8: "CURB",
    9: "VEGETATION",
    10: "TERRAIN",
    11: "GATE",
    12: "GENERAL_STATIC_OBSTACLE",
    13: "BUILDING",
    14: "POTHOLE",
    15: "SPEED_BUMP",
    16: "POLE",
    17: "UNKNOWN_MOVABLE",
    18: "UNKNOWN_UNMOVABLE",
  };
  return `${names[n] ?? "UNKNOWN"} (${n})`;
}

/** PerceptionObstacle.SubType labels (ObjectSemanticType / PerceptionObstacle.SubType). */
function obsSubTypeLabel(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  const n = Math.trunc(Number(value));
  const names: Record<number, string> = {
    0: "ST_UNKNOWN",
    1: "ST_CAR",
    2: "ST_LIGHT_TRUCK",
    3: "ST_TOW_TRUCK",
    4: "ST_TRAILER",
    5: "ST_FREIGHT_HAULER",
    6: "ST_ENGINEERING_TRUCK",
    7: "ST_BUS",
    8: "ST_FIRE_ENGINE",
    9: "ST_MOTORCYCLE",
    10: "ST_TRICYCLE",
    11: "ST_TRAFFIC_CONE",
    12: "ST_WATER_BARRIER",
    13: "ST_CRASH_BARREL",
    14: "ST_STONE_BOLLARD",
    15: "ST_LANE_DIVIDER_POST",
    16: "ST_OTHER_CONE",
    17: "ST_SIGN",
    18: "ST_WARNING_TRIANGLE",
    19: "ST_PEDESTRIAN",
    20: "ST_CART",
    21: "ST_LARGE_ANIMAL",
    22: "ST_SMALL_ANIMAL",
    23: "ST_NONSTANDARD_VEHICLE",
    24: "ST_GROUND",
    25: "ST_CURB",
    26: "ST_VEGETATION",
    27: "ST_TERRAIN",
    28: "ST_BARRIER",
    29: "ST_GATE",
    30: "ST_GENERAL_STATIC_OBSTACLE",
    31: "ST_BUILDING",
    32: "ST_POTHOLE",
    33: "ST_SPEED_BUMP",
    34: "ST_POLE",
  };
  return `${names[n] ?? "ST_UNKNOWN"} (${n})`;
}

type ObstacleIconKind = "pedestrian" | "bicycle" | "car" | "truck";

/** Perception type/sub_type → in-box icon kind (new EmObstacleType / ObjectSemanticType). */
function obstacleIconKind(
  obstacle: {
    type?: number | null;
    sub_type?: number | null;
  },
): ObstacleIconKind | null {
  const type = Math.trunc(Number(obstacle.type ?? Number.NaN));
  const subType = Math.trunc(Number(obstacle.sub_type ?? Number.NaN));
  // ST_PEDESTRIAN=19; ST_CART=20
  if (subType === 19 || subType === 20) {
    return "pedestrian";
  }
  // ST_MOTORCYCLE=9; ST_TRICYCLE=10
  if (subType === 9 || subType === 10) {
    return "bicycle";
  }
  // ST_CAR=1; ST_NONSTANDARD_VEHICLE=23 → car
  if (subType === 1 || subType === 23) {
    return "car";
  }
  // ST_LIGHT_TRUCK..ST_FIRE_ENGINE = 2..8 → truck-like
  if (subType >= 2 && subType <= 8) {
    return "truck";
  }
  // type: PEDESTRIAN=5, BICYCLE=2, VEHICLE=1
  if (type === 5) {
    return "pedestrian";
  }
  if (type === 2) {
    return "bicycle";
  }
  if (type === 1) {
    return "car";
  }
  return null;
}

function polygonScreenExtent(
  points: Point2D[],
  transform: ViewTransform,
): { width: number; height: number } {
  const screens = validPoints(points).map((point) => toScreen(point, transform));
  if (screens.length === 0) {
    return { width: 0, height: 0 };
  }
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  screens.forEach((screen) => {
    const x = finiteOr(screen.x, 0);
    const y = finiteOr(screen.y, 0);
    minX = Math.min(minX, x);
    maxX = Math.max(maxX, x);
    minY = Math.min(minY, y);
    maxY = Math.max(maxY, y);
  });
  return {
    width: Math.max(0, maxX - minX),
    height: Math.max(0, maxY - minY),
  };
}

/** Type glyph centered in the obstacle box (screen px). */
function drawObstacleTypeIconInBox(
  graphics: Graphics,
  center: Point2D,
  polygon: Point2D[],
  transform: ViewTransform,
  kind: ObstacleIconKind,
  color: number,
): void {
  const screen = toScreen(center, transform);
  const x = finiteOr(screen.x, 0);
  const y = finiteOr(screen.y, 0);
  const extent = polygonScreenExtent(polygon, transform);
  const boxSize = Math.min(extent.width, extent.height);
  // Fit inside the box; keep a readable floor for tiny footprints.
  const size = clamp(boxSize * 0.72, 12, 34);
  const strokeW = Math.max(1.4, size * 0.08);

  if (kind === "pedestrian") {
    const headR = size * 0.16;
    const headY = y - size * 0.32;
    const neckY = headY + headR + 1;
    const hipY = y + size * 0.08;
    const footY = y + size * 0.42;
    graphics.circle(x, headY, headR);
    graphics.fill({ color, alpha: 0.95 });
    graphics.circle(x, headY, headR);
    graphics.stroke({ color: 0xffffff, width: 1.2, alpha: 0.9 });
    graphics.moveTo(x, neckY);
    graphics.lineTo(x, hipY);
    graphics.moveTo(x - size * 0.28, neckY + size * 0.12);
    graphics.lineTo(x + size * 0.28, neckY + size * 0.12);
    graphics.moveTo(x, hipY);
    graphics.lineTo(x - size * 0.22, footY);
    graphics.moveTo(x, hipY);
    graphics.lineTo(x + size * 0.22, footY);
    graphics.stroke({ color, width: strokeW, alpha: 0.98, cap: "round", join: "round" });
    return;
  }

  if (kind === "bicycle") {
    const wheelR = size * 0.2;
    const leftX = x - size * 0.28;
    const rightX = x + size * 0.28;
    const wheelY = y + size * 0.12;
    graphics.circle(leftX, wheelY, wheelR);
    graphics.stroke({ color, width: strokeW, alpha: 0.98 });
    graphics.circle(rightX, wheelY, wheelR);
    graphics.stroke({ color, width: strokeW, alpha: 0.98 });
    graphics.moveTo(leftX, wheelY);
    graphics.lineTo(x - size * 0.02, y - size * 0.08);
    graphics.lineTo(rightX, wheelY);
    graphics.moveTo(x - size * 0.02, y - size * 0.08);
    graphics.lineTo(x - size * 0.18, y - size * 0.28);
    graphics.moveTo(rightX, wheelY);
    graphics.lineTo(x + size * 0.12, y - size * 0.3);
    graphics.moveTo(x + size * 0.02, y - size * 0.3);
    graphics.lineTo(x + size * 0.22, y - size * 0.3);
    graphics.stroke({ color, width: strokeW, alpha: 0.98, cap: "round", join: "round" });
    return;
  }

  if (kind === "car") {
    // Compact sedan side silhouette.
    const bodyTop = y - size * 0.08;
    const roofTop = y - size * 0.34;
    const bodyBottom = y + size * 0.12;
    const left = x - size * 0.42;
    const right = x + size * 0.42;
    graphics.moveTo(left + size * 0.08, bodyTop);
    graphics.lineTo(left + size * 0.22, roofTop);
    graphics.lineTo(right - size * 0.22, roofTop);
    graphics.lineTo(right - size * 0.06, bodyTop);
    graphics.lineTo(right, bodyTop);
    graphics.lineTo(right, bodyBottom);
    graphics.lineTo(left, bodyBottom);
    graphics.lineTo(left, bodyTop);
    graphics.closePath();
    graphics.stroke({ color, width: strokeW, alpha: 0.98, cap: "round", join: "round" });
    const wheelR = size * 0.11;
    const wheelY = bodyBottom + wheelR * 0.15;
    graphics.circle(left + size * 0.2, wheelY, wheelR);
    graphics.stroke({ color, width: strokeW * 0.9, alpha: 0.98 });
    graphics.circle(right - size * 0.2, wheelY, wheelR);
    graphics.stroke({ color, width: strokeW * 0.9, alpha: 0.98 });
    return;
  }

  // truck: cab + longer cargo box
  const ground = y + size * 0.14;
  const cabFront = x + size * 0.42;
  const cabBack = x + size * 0.08;
  const cargoBack = x - size * 0.44;
  const cabRoof = y - size * 0.22;
  const cargoRoof = y - size * 0.34;
  const bodyTop = y - size * 0.02;
  graphics.moveTo(cabFront, ground);
  graphics.lineTo(cabFront, bodyTop);
  graphics.lineTo(cabFront - size * 0.08, cabRoof);
  graphics.lineTo(cabBack, cabRoof);
  graphics.lineTo(cabBack, cargoRoof);
  graphics.lineTo(cargoBack, cargoRoof);
  graphics.lineTo(cargoBack, ground);
  graphics.closePath();
  graphics.stroke({ color, width: strokeW, alpha: 0.98, cap: "round", join: "round" });
  // cab/cargo divider
  graphics.moveTo(cabBack, cargoRoof);
  graphics.lineTo(cabBack, ground);
  graphics.stroke({ color, width: strokeW * 0.85, alpha: 0.9, cap: "round" });
  const wheelR = size * 0.1;
  const wheelY = ground + wheelR * 0.1;
  graphics.circle(x - size * 0.28, wheelY, wheelR);
  graphics.stroke({ color, width: strokeW * 0.85, alpha: 0.98 });
  graphics.circle(x - size * 0.02, wheelY, wheelR);
  graphics.stroke({ color, width: strokeW * 0.85, alpha: 0.98 });
  graphics.circle(x + size * 0.28, wheelY, wheelR);
  graphics.stroke({ color, width: strokeW * 0.85, alpha: 0.98 });
}

function isVirtualSceneObject(value: { is_virtual?: boolean | null } | null | undefined): boolean {
  return value?.is_virtual === true;
}

function virtualSceneStyle(): {
  fill: number;
  stroke: number;
  alpha: number;
  width: number;
} {
  return { fill: virtualObjectFill, stroke: virtualObjectStroke, alpha: 0.34, width: 2.4 };
}

function predictionObstacleColor(
  frame: SafetyGuardianDebugFrame,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): { fill: number; stroke: number; alpha: number; width: number } {
  if (isVirtualSceneObject(obstacle)) {
    return virtualSceneStyle();
  }
  const severity = riskSeverityForTarget(frame, "COLLISION", String(obstacle.id));
  if (severity != null) {
    const color = severityColorNumber(severity);
    return { fill: color, stroke: color, alpha: 0.24, width: 3 };
  }
  switch (obstacle.classification) {
    case "static":
    case "static_fallback":
      return { fill: 0x22d3ee, stroke: 0x0891b2, alpha: 0.13, width: 1.7 };
    case "dynamic":
    case "dynamic_fallback":
      return { fill: 0xfb923c, stroke: 0xc2410c, alpha: 0.16, width: 1.9 };
    case "unclassified":
      return { fill: 0xa78bfa, stroke: 0x7c3aed, alpha: 0.14, width: 1.5 };
    default:
      break;
  }
  return {
    fill: neutralObjectColor,
    stroke: neutralObjectStroke,
    alpha: 0.14,
    width: 1.4,
  };
}

function occPolygonColor(
  frame: SafetyGuardianDebugFrame,
  polygon: SafetyGuardianDebugFrame["occ_polygons"][number] | undefined,
  index: number,
): { fill: number; stroke: number; alpha: number; width: number } {
  if (isVirtualSceneObject(polygon)) {
    return virtualSceneStyle();
  }
  const targetId = occTargetIdForIndex(index);
  let severity = riskSeverityForTarget(frame, "OCC_COLLISION", targetId);
  if (severity == null && frame.occ_polygons.length === 1) {
    severity = riskSeverityForTarget(frame, "OCC_COLLISION", "occ_polygon");
  }
  if (severity == null) {
    const event = (frame.collision_events ?? []).find(
      (candidate) =>
        isOccCollisionSource(candidate.source) &&
        String(candidate.target_id ?? "") === targetId,
    );
    if (event != null) {
      severity = String(event.severity);
    }
  }
  if (severity != null) {
    const color = severityColorNumber(severity);
    return { fill: color, stroke: color, alpha: 0.22, width: 2.6 };
  }
  return {
    fill: 0x38bdf8,
    stroke: 0x0369a1,
    alpha: 0.12,
    width: 1.8,
  };
}

function rawOccPolygonColor(): {
  fill: number;
  stroke: number;
  alpha: number;
  width: number;
} {
  return {
    fill: neutralObjectColor,
    stroke: neutralObjectStroke,
    alpha: 0.08,
    width: 1.0,
  };
}

function occSourceLayerKey(
  source: string | null | undefined,
): "occInner" | "occObstacle" | "occTarget" {
  if (source === "/perception/em/inner/occ_polygons") {
    return "occInner";
  }
  if (
    source === "/perception/em/occ_polygons" ||
    source === "/pnc/virtual_scene/occ"
  ) {
    return "occObstacle";
  }
  if (source === "/perception/em/occ_polygons_target") {
    return "occTarget";
  }
  return "occInner";
}

function rawOccSourceStyle(source: string | null | undefined): {
  fill: number;
  stroke: number;
  alpha: number;
  width: number;
} {
  switch (occSourceLayerKey(source)) {
    case "occInner":
      return { fill: 0x94a3b8, stroke: 0x475569, alpha: 0.08, width: 1.0 };
    case "occObstacle":
      return { fill: 0x60a5fa, stroke: 0x2563eb, alpha: 0.08, width: 1.15 };
    case "occTarget":
      return { fill: 0x14b8a6, stroke: 0x0f766e, alpha: 0.1, width: 1.35 };
    default:
      return rawOccPolygonColor();
  }
}

function classifiedOccStyle(kind: "static" | "dynamic"): {
  fill: number;
  stroke: number;
  alpha: number;
  width: number;
} {
  if (kind === "dynamic") {
    return { fill: 0xfb923c, stroke: 0xc2410c, alpha: 0.18, width: 2.2 };
  }
  return { fill: 0x22d3ee, stroke: 0x0891b2, alpha: 0.12, width: 1.6 };
}

function isOccSourceVisible(
  source: string | null | undefined,
  visibility: LayerVisibility,
): boolean {
  switch (occSourceLayerKey(source)) {
    case "occInner":
      return visibility.occInner;
    case "occObstacle":
      return visibility.occObstacle;
    case "occTarget":
      return visibility.occTarget;
    default:
      return visibility.occInner;
  }
}

function platoonObjectColor(
  frame: SafetyGuardianDebugFrame,
  objectId: string,
): { fill: number; stroke: number; alpha: number; width: number } {
  const severity =
    riskSeverityForTarget(frame, "PLATOON", objectId) ??
    riskSeverityForTarget(frame, "COLLISION", objectId);
  if (severity != null) {
    const color = severityColorNumber(severity);
    return { fill: color, stroke: color, alpha: 0.24, width: 3 };
  }
  return { fill: 0x14b8a6, stroke: leadNormalColor, alpha: 0.24, width: 3 };
}

function sourceColor(source: string): number {
  switch (source) {
    case "OCC_COLLISION":
      return 0xd93025;
    case "COLLISION":
    default:
      return 0x1f6feb;
  }
}

function laneLineStyle(type: string): {
  color: number;
  width: number;
  alpha: number;
  dashed?: boolean;
} {
  switch (type) {
    case "LANE_MARK_SOLID":
    case "LANE_MARK_DOUBLE_SOLID":
    case "LANE_MARK_DOUBLE_WHITE_YELLOW_SOLID":
      return { color: 0x111827, width: 1.2, alpha: 0.9 };
    case "LANE_MARK_DASHED":
    case "LANE_MARK_DOUBLE_DASHED":
    case "LANE_MARK_DOUBLE_WHITE_YELLOW_DASHED":
      return { color: 0x111827, width: 1.2, alpha: 0.82, dashed: true };
    case "LANE_MARK_CURB":
    case "LANE_MARK_GUARDRAIL":
    case "LEFT_ROAD_BOUNDARY":
    case "RIGHT_ROAD_BOUNDARY":
      return { color: 0xdc2626, width: 5.5, alpha: 0.95 };
    case "LANE_MARK_UNKNOWN":
      return { color: 0x111827, width: 1.1, alpha: 0.68 };
    case "LANE_MARK_BOTTS_DOTS":
      return { color: 0x111827, width: 1.1, alpha: 0.7, dashed: true };
    case "LANE_MARK_INVALID":
      return { color: 0x111827, width: 1, alpha: 0.45, dashed: true };
    case "LANE_CENTER":
      return { color: 0xdc2626, width: 1.2, alpha: 0.9 };
    case "REFERENCE_LINE_LANE":
      return { color: 0x2563eb, width: 2.2, alpha: 0.72 };
    case "REFERENCE_LINE_LEAD_VEHICLE":
    case "REFERENCE_LINE_SOCIAL_VEHICLE":
      return { color: 0xa855f7, width: 1.8, alpha: 0.68 };
    default:
      if (
        type.includes("ROAD_BOUNDARY") ||
        type.includes("CURB") ||
        type.includes("GUARDRAIL")
      ) {
        return { color: 0xdc2626, width: 5.5, alpha: 0.95 };
      }
      if (type.includes("DASH")) {
        return { color: 0x111827, width: 1.2, alpha: 0.78, dashed: true };
      }
      if (type.includes("SOLID") || type.includes("LANE_MARK")) {
        return { color: 0x111827, width: 1.2, alpha: 0.86 };
      }
      return { color: 0x94a3b8, width: 1.5, alpha: 0.65 };
  }
}

function isPncRefLaneLine(laneLine: LaneLineDebug): boolean {
  const source = String(laneLine.source ?? "");
  if (source.startsWith("pnc_ref_lines")) {
    return true;
  }
  return String(laneLine.type ?? "").startsWith("REFERENCE_LINE_");
}

function isReferenceOverlap(laneLine: LaneLineDebug): boolean {
  return (
    laneLine.type === "REFERENCE_LINE_OVERLAP" ||
    laneLine.source === "pnc_ref_lines.overlape_points" ||
    laneLine.source === "pnc_ref_lines.overlap_points"
  );
}

function drawLaneLineGraphic(
  graphics: Graphics,
  laneLine: LaneLineDebug,
  transform: ViewTransform,
): void {
  const style = laneLineStyle(laneLine.type);
  const isRoadBoundary =
    laneLine.type.includes("ROAD_BOUNDARY") ||
    (laneLine.boundary_types?.length ?? 0) > 0;
  if (isRoadBoundary) {
    drawRoadBoundaryLaneLine(graphics, laneLine, transform, style);
    return;
  }
  if (style.dashed) {
    drawDashedPolyline(
      graphics,
      laneLine.points,
      transform,
      style.color,
      style.width,
      style.alpha,
    );
  } else {
    drawPolyline(
      graphics,
      laneLine.points,
      transform,
      style.color,
      style.width,
      style.alpha,
    );
  }
}

function laneTopologyLabel(
  topology: NonNullable<LaneLineDebug["lane_topology"]>[number],
): { text: string; color: number } | null {
  if (!topology.valid) {
    return null;
  }
  if (topology.lane_split) {
    return { text: "SPLIT", color: 0x2563eb };
  }
  if (topology.lane_merge) {
    return { text: "MERGE", color: 0x16a34a };
  }
  if (topology.lane_cross) {
    return { text: "CROSS", color: 0xdc2626 };
  }
  if (topology.lane_overlap) {
    return { text: "OVERLAP", color: 0x7c3aed };
  }
  return null;
}

const kRssUnsetDistanceM = 1.0e8;
const kRssMarkerWidthM = 0.2;
const kRssMarkerHalfLengthM = 2.0;
const kRssMarkerFill = 0xef4444;
const kRssMarkerStroke = 0xb91c1c;

function finiteRssDistanceM(value: number | null | undefined): number | null {
  const distance = finiteNumber(value);
  if (distance == null || distance <= 0 || distance >= kRssUnsetDistanceM) {
    return null;
  }
  return distance;
}

function frontCollisionRssDistanceM(
  frame: SafetyGuardianDebugFrame,
): number | null {
  let best: number | null = null;
  const considerEvidence = (
    evidence:
      | Pick<RiskEvidenceDebug, "details" | "direction">
      | Partial<RiskEvidenceDebug>
      | null
      | undefined,
  ) => {
    if (evidence == null) {
      return;
    }
    const direction = String(
      evidence.details?.direction ?? evidence.direction ?? "",
    );
    if (direction !== "" && direction !== "FRONT") {
      return;
    }
    const distance = finiteRssDistanceM(evidence.details?.d_rss_m);
    if (distance == null) {
      return;
    }
    if (best == null || distance < best) {
      best = distance;
    }
  };
  considerEvidence(frame.safety_codriver?.highest_risk);
  for (const evidence of frame.risk_evidences ?? []) {
    considerEvidence(evidence);
  }
  return best;
}

function leadReferenceLinePoints(frame: SafetyGuardianDebugFrame): Point2D[] {
  const line = (frame.lane_lines ?? []).find(
    (laneLine) => String(laneLine.type ?? "") === "REFERENCE_LINE_LEAD_VEHICLE",
  );
  return line == null ? [] : validPoints(line.points);
}

interface PolylinePose {
  x: number;
  y: number;
  heading: number;
}

interface EgoViewPointWithS {
  x: number;
  y: number;
  s: number | null;
}

function leadHistoryEgoPointsWithS(
  points:
    | Array<{ x?: number | null; y?: number | null; s?: number | null }>
    | null
    | undefined,
  egoWorldPose: ReturnType<typeof resolveEgoWorldPoseFromDebugFrame>,
): EgoViewPointWithS[] {
  if (points == null || points.length === 0) {
    return [];
  }
  const mapped: EgoViewPointWithS[] = [];
  for (const point of points) {
    const x = finiteNumber(point.x);
    const y = finiteNumber(point.y);
    if (x == null || y == null) {
      continue;
    }
    const local =
      egoWorldPose == null
        ? { x, y }
        : worldToEgoLocalCoordinates({ x, y }, egoWorldPose);
    mapped.push({ ...local, s: finiteNumber(point.s) });
  }
  return mapped;
}

function polylinePoseAtArcLength(
  points: Point2D[],
  arcLengthM: number,
): PolylinePose | null {
  const drawable: NumericPoint2D[] = validPoints(points).map((point) => ({
    x: finiteOr(point.x, 0),
    y: finiteOr(point.y, 0),
  }));
  if (drawable.length === 0 || !Number.isFinite(arcLengthM)) {
    return null;
  }
  if (drawable.length === 1) {
    return { x: drawable[0].x, y: drawable[0].y, heading: 0 };
  }
  let remaining = Math.max(0, arcLengthM);
  let heading = 0;
  for (let index = 1; index < drawable.length; ++index) {
    const start = drawable[index - 1];
    const end = drawable[index];
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const segmentLength = Math.hypot(dx, dy);
    if (segmentLength <= 1.0e-6) {
      continue;
    }
    heading = Math.atan2(dy, dx);
    if (remaining <= segmentLength) {
      const ratio = remaining / segmentLength;
      return {
        x: start.x + ratio * dx,
        y: start.y + ratio * dy,
        heading,
      };
    }
    remaining -= segmentLength;
  }
  const last = drawable[drawable.length - 1];
  return { x: last.x, y: last.y, heading };
}

function polylinePoseAtS(
  points: EgoViewPointWithS[],
  targetS: number,
): PolylinePose | null {
  const drawable = points.filter(
    (point): point is { x: number; y: number; s: number } =>
      Number.isFinite(point.s),
  );
  if (drawable.length < 2 || !Number.isFinite(targetS)) {
    return null;
  }
  for (let index = 1; index < drawable.length; ++index) {
    const start = drawable[index - 1];
    const end = drawable[index];
    const minS = Math.min(start.s, end.s);
    const maxS = Math.max(start.s, end.s);
    const onLastSegment = index === drawable.length - 1;
    if (targetS > maxS && !onLastSegment) {
      continue;
    }
    if (targetS < minS && index !== 1) {
      continue;
    }
    const ds = end.s - start.s;
    const ratio =
      Math.abs(ds) <= 1.0e-9
        ? 0
        : clamp((targetS - start.s) / ds, 0, 1);
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    return {
      x: start.x + ratio * dx,
      y: start.y + ratio * dy,
      heading: Math.atan2(dy, dx),
    };
  }
  return null;
}

function egoArcLengthOnPolyline(points: Point2D[]): number | null {
  const drawable: NumericPoint2D[] = validPoints(points).map((point) => ({
    x: finiteOr(point.x, 0),
    y: finiteOr(point.y, 0),
  }));
  if (drawable.length < 2) {
    return null;
  }
  let bestDistance = Number.POSITIVE_INFINITY;
  let bestArc = 0;
  let arcFromStart = 0;
  for (let index = 1; index < drawable.length; ++index) {
    const start = drawable[index - 1];
    const end = drawable[index];
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const lengthSq = dx * dx + dy * dy;
    if (lengthSq <= 1.0e-12) {
      continue;
    }
    const segmentLength = Math.sqrt(lengthSq);
    const t = clamp((-start.x * dx - start.y * dy) / lengthSq, 0, 1);
    const closestX = start.x + t * dx;
    const closestY = start.y + t * dy;
    const distance = Math.hypot(closestX, closestY);
    if (distance < bestDistance) {
      bestDistance = distance;
      bestArc = arcFromStart + t * segmentLength;
    }
    arcFromStart += segmentLength;
  }
  return Number.isFinite(bestArc) ? bestArc : null;
}

function rssMarkerPoseOnPolyline(
  points: Point2D[],
  dRssM: number,
): PolylinePose | null {
  const egoArc = egoArcLengthOnPolyline(points);
  if (egoArc == null) {
    return null;
  }
  return polylinePoseAtArcLength(points, egoArc + dRssM);
}

function resolveRssMarker(
  frame: SafetyGuardianDebugFrame,
  egoWorldPose: ReturnType<typeof resolveEgoWorldPoseFromDebugFrame>,
  dRssM: number,
): { pose: PolylinePose; source: "lead_history_path" | "lead_reference_line" } | null {
  const history = leadHistoryEgoPointsWithS(
    frame.lead_history_path?.points,
    egoWorldPose,
  );
  if (history.some((point) => point.s != null) && history.length >= 2) {
    const pose = polylinePoseAtS(history, dRssM);
    if (pose != null) {
      return { pose, source: "lead_history_path" };
    }
  }
  if (history.length >= 2) {
    const pose = rssMarkerPoseOnPolyline(history, dRssM);
    if (pose != null) {
      return { pose, source: "lead_history_path" };
    }
  }
  const leadRef = leadReferenceLinePoints(frame);
  if (leadRef.length >= 2) {
    const pose = rssMarkerPoseOnPolyline(leadRef, dRssM);
    if (pose != null) {
      return { pose, source: "lead_reference_line" };
    }
  }
  return null;
}

function rssMarkerPolygon(pose: PolylinePose): Point2D[] {
  const halfAlong = kRssMarkerWidthM * 0.5;
  const tx = Math.cos(pose.heading);
  const ty = Math.sin(pose.heading);
  const nx = -ty;
  const ny = tx;
  return [
    {
      x: pose.x - halfAlong * tx - kRssMarkerHalfLengthM * nx,
      y: pose.y - halfAlong * ty - kRssMarkerHalfLengthM * ny,
    },
    {
      x: pose.x + halfAlong * tx - kRssMarkerHalfLengthM * nx,
      y: pose.y + halfAlong * ty - kRssMarkerHalfLengthM * ny,
    },
    {
      x: pose.x + halfAlong * tx + kRssMarkerHalfLengthM * nx,
      y: pose.y + halfAlong * ty + kRssMarkerHalfLengthM * ny,
    },
    {
      x: pose.x - halfAlong * tx + kRssMarkerHalfLengthM * nx,
      y: pose.y - halfAlong * ty + kRssMarkerHalfLengthM * ny,
    },
  ];
}

function rssMarkerCrossbar(pose: PolylinePose): Point2D[] {
  const nx = -Math.sin(pose.heading);
  const ny = Math.cos(pose.heading);
  return [
    {
      x: pose.x - kRssMarkerHalfLengthM * nx,
      y: pose.y - kRssMarkerHalfLengthM * ny,
    },
    {
      x: pose.x + kRssMarkerHalfLengthM * nx,
      y: pose.y + kRssMarkerHalfLengthM * ny,
    },
  ];
}

function laneLinePointAtDistance(
  points: Point2D[],
  distanceM: number,
): Point2D | null {
  if (points.length === 0 || !Number.isFinite(distanceM)) {
    return null;
  }
  if (points.length === 1 || distanceM <= 0) {
    return points[0] ?? null;
  }
  let accumulated = 0;
  for (let index = 1; index < points.length; ++index) {
    const start = points[index - 1];
    const end = points[index];
    const startX = finiteOr(start.x, 0);
    const startY = finiteOr(start.y, 0);
    const endX = finiteOr(end.x, 0);
    const endY = finiteOr(end.y, 0);
    const segmentLength = Math.hypot(endX - startX, endY - startY);
    if (!Number.isFinite(segmentLength) || segmentLength <= 1.0e-6) {
      continue;
    }
    if (accumulated + segmentLength >= distanceM) {
      const ratio = Math.max(
        0,
        Math.min(1, (distanceM - accumulated) / segmentLength),
      );
      return {
        x: startX + ratio * (endX - startX),
        y: startY + ratio * (endY - startY),
      };
    }
    accumulated += segmentLength;
  }
  return points[points.length - 1] ?? null;
}

function egoToLanePointDistance(
  ego: Point2D,
  point: Point2D | null | undefined,
): number | null {
  if (point == null || ego.x == null || ego.y == null) {
    return null;
  }
  const egoX = finiteOr(ego.x, NaN);
  const egoY = finiteOr(ego.y, NaN);
  const pointX = finiteOr(point.x, NaN);
  const pointY = finiteOr(point.y, NaN);
  if (
    !Number.isFinite(egoX) ||
    !Number.isFinite(egoY) ||
    !Number.isFinite(pointX) ||
    !Number.isFinite(pointY)
  ) {
    return null;
  }
  return Math.hypot(pointX - egoX, pointY - egoY);
}

interface LaneSlCoordinate {
  s: number;
  l: number;
}

interface LaneTopologySlCoordinates {
  start: LaneSlCoordinate;
  end: LaneSlCoordinate;
}

const kMaxLanePointJumpM = 20.0;

function normalizeLaneComponent(
  component: NumericPoint2D[],
): NumericPoint2D[] | null {
  if (component.length < 2) {
    return null;
  }
  const unique: NumericPoint2D[] = [];
  component.forEach((point) => {
    const previous = unique[unique.length - 1];
    if (
      previous == null ||
      Math.hypot(point.x - previous.x, point.y - previous.y) > 1.0e-6
    ) {
      unique.push(point);
    }
  });
  if (unique.length < 2) {
    return null;
  }

  let increasing = false;
  let decreasing = false;
  for (let index = 1; index < unique.length; ++index) {
    const dx = unique[index].x - unique[index - 1].x;
    increasing = increasing || dx > 1.0e-6;
    decreasing = decreasing || dx < -1.0e-6;
  }
  if (increasing && decreasing) {
    return null;
  }
  return decreasing ? unique.reverse() : unique;
}

function polylineLength(points: NumericPoint2D[]): number {
  let length = 0;
  for (let index = 1; index < points.length; ++index) {
    length += Math.hypot(
      points[index].x - points[index - 1].x,
      points[index].y - points[index - 1].y,
    );
  }
  return length;
}

function normalizedLanePoints(points: Point2D[]): NumericPoint2D[] {
  const finitePoints = validPoints(points)
    .map((point) => ({
      x: finiteOr(point.x, NaN),
      y: finiteOr(point.y, NaN),
    }));
  const components: NumericPoint2D[][] = [];
  let component: NumericPoint2D[] = [];
  finitePoints.forEach((point) => {
    const previous = component[component.length - 1];
    if (
      previous != null &&
      Math.hypot(point.x - previous.x, point.y - previous.y) >
        kMaxLanePointJumpM
    ) {
      components.push(component);
      component = [];
    }
    component.push(point);
  });
  if (component.length > 0) {
    components.push(component);
  }

  let best: NumericPoint2D[] = [];
  let bestLength = 0;
  components.forEach((candidate) => {
    const normalized = normalizeLaneComponent(candidate);
    if (normalized == null) {
      return;
    }
    const length = polylineLength(normalized);
    if (length > bestLength) {
      best = normalized;
      bestLength = length;
    }
  });
  return best;
}

function projectPointToLaneSl(
  point: Point2D,
  lanePoints: Point2D[],
): LaneSlCoordinate | null {
  const pointX = finiteOr(point.x, NaN);
  const pointY = finiteOr(point.y, NaN);
  if (!Number.isFinite(pointX) || !Number.isFinite(pointY)) {
    return null;
  }
  const points = normalizedLanePoints(lanePoints);
  if (points.length < 2) {
    return null;
  }

  let accumulatedS = 0;
  let best: { distance: number; coordinate: LaneSlCoordinate } | null = null;
  for (let index = 1; index < points.length; ++index) {
    const start = points[index - 1];
    const end = points[index];
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const segmentLength = Math.hypot(dx, dy);
    if (!Number.isFinite(segmentLength) || segmentLength <= 1.0e-6) {
      continue;
    }
    const ratio = clamp(
      ((pointX - start.x) * dx + (pointY - start.y) * dy) /
        (segmentLength * segmentLength),
      0,
      1,
    );
    const projectedX = start.x + ratio * dx;
    const projectedY = start.y + ratio * dy;
    const relativeX = pointX - projectedX;
    const relativeY = pointY - projectedY;
    const distance = Math.hypot(relativeX, relativeY);
    const lateral = (dx * relativeY - dy * relativeX) / segmentLength;
    const candidate = {
      distance,
      coordinate: {
        s: accumulatedS + ratio * segmentLength,
        l: lateral,
      },
    };
    if (best == null || candidate.distance < best.distance) {
      best = candidate;
    }
    accumulatedS += segmentLength;
  }
  return best?.coordinate ?? null;
}

function laneTopologySlCoordinates(
  laneLine: LaneLineDebug,
  topology: NonNullable<LaneLineDebug["lane_topology"]>[number],
  ego: Point2D,
): LaneTopologySlCoordinates | null {
  if (!topology.valid) {
    return null;
  }
  const egoSl = projectPointToLaneSl(ego, laneLine.points);
  if (egoSl == null) {
    return null;
  }
  const start = {
    s: topology.start_s - egoSl.s,
    l: -egoSl.l,
  };
  const end = {
    s: topology.end_s - egoSl.s,
    l: -egoSl.l,
  };
  return { start, end };
}

function formatSlCoordinate(coordinate: LaneSlCoordinate | null): string {
  return coordinate == null
    ? "-"
    : "s=" +
        formatMetric(coordinate.s, 2, "m") +
        ",l=" +
        formatMetric(coordinate.l, 2, "m");
}

function formatMetric(
  value: number | null | undefined,
  digits: number,
  suffix: string,
): string {
  if (value == null || !Number.isFinite(value) || Math.abs(value) > 1.0e8) {
    return "-";
  }
  return `${Number(value).toFixed(digits)}${suffix}`;
}

function formatValue(value: number | string | null | undefined): string {
  if (typeof value === "number") {
    return formatMetric(value, 2, "");
  }
  if (value == null || value === "") {
    return "-";
  }
  return String(value);
}

function formatValidationState(
  value: boolean | null | undefined,
  validLabel = "valid",
  invalidLabel = "invalid",
): string {
  if (value == null) {
    return "-";
  }
  return value ? validLabel : invalidLabel;
}

function triggerColor(severity: string): number {
  switch (severity) {
    case "CRITICAL":
      return 0xd93025;
    case "IMMINENT":
      return 0xd66436;
    case "WARNING":
      return 0xd99a00;
    default:
      return 0x1f6feb;
  }
}

function colorNumberToCss(color: number): string {
  return `#${color.toString(16).padStart(6, "0")}`;
}

function distance2D(
  left: { x: number; y: number },
  right: { x: number; y: number },
): number {
  return Math.hypot(left.x - right.x, left.y - right.y);
}

function pointToSegmentDistance(
  point: NumericPoint2D,
  start: NumericPoint2D,
  end: NumericPoint2D,
): { distance: number; closest: NumericPoint2D } {
  const dx = end.x - start.x;
  const dy = end.y - start.y;
  const lengthSq = dx * dx + dy * dy;
  if (lengthSq <= 1.0e-6) {
    return { distance: distance2D(point, start), closest: start };
  }
  const t = clamp(
    ((point.x - start.x) * dx + (point.y - start.y) * dy) / lengthSq,
    0,
    1,
  );
  const closest = { x: start.x + dx * t, y: start.y + dy * t };
  return { distance: distance2D(point, closest), closest };
}

function closestPolylinePoint(
  points: Point2D[],
  transform: ViewTransform,
  screenPoint: NumericPoint2D,
): { distance: number; closest: NumericPoint2D; segmentIndex: number } | null {
  if (points.length < 2) {
    return null;
  }
  let best: {
    distance: number;
    closest: NumericPoint2D;
    segmentIndex: number;
  } | null = null;
  for (let index = 1; index < points.length; ++index) {
    const start = points[index - 1];
    const end = points[index];
    if (!isFinitePoint(start) || !isFinitePoint(end)) {
      continue;
    }
    const startScreen = toScreen(start, transform);
    const endScreen = toScreen(end, transform);
    const candidate = pointToSegmentDistance(
      screenPoint,
      { x: finiteOr(startScreen.x, 0), y: finiteOr(startScreen.y, 0) },
      { x: finiteOr(endScreen.x, 0), y: finiteOr(endScreen.y, 0) },
    );
    if (best == null || candidate.distance < best.distance) {
      best = {
        distance: candidate.distance,
        closest: candidate.closest,
        segmentIndex: index - 1,
      };
    }
  }
  return best;
}

function roadBoundaryTypeLabel(type: string | null | undefined): string {
  switch (String(type ?? "").toLowerCase()) {
    case "none":
      return "无道路边界 (none)";
    case "curb":
      return "路缘石 (curb)";
    case "barrier":
      return "护栏 (barrier)";
    case "natural":
      return "自然边界 (natural)";
    case "virtual":
      return "虚拟边界 (virtual)";
    case "ditch":
      return "沟渠 (ditch)";
    case "unknown":
      return "未知 (unknown)";
    default:
      return type == null || String(type).trim() === ""
        ? "-"
        : String(type);
  }
}

function isSoftRoadBoundaryType(type: string | null | undefined): boolean {
  const normalized = String(type ?? "").toLowerCase();
  return normalized === "none" || normalized === "virtual";
}

/** NONE / VIRTUAL → gray; curb / barrier / natural / ditch → red. */
function roadBoundarySegmentColor(type: string | null | undefined): number {
  return isSoftRoadBoundaryType(type) ? 0x94a3b8 : 0xdc2626;
}

function drawRoadBoundaryLaneLine(
  graphics: Graphics,
  laneLine: LaneLineDebug,
  transform: ViewTransform,
  baseStyle: { color: number; width: number; alpha: number },
): void {
  const points = laneLine.points ?? [];
  const types = laneLine.boundary_types ?? [];
  if (points.length < 2) {
    return;
  }
  if (types.length === 0) {
    drawPolyline(
      graphics,
      points,
      transform,
      baseStyle.color,
      baseStyle.width,
      baseStyle.alpha,
    );
    return;
  }

  let runStart = 0;
  let runColor = roadBoundarySegmentColor(types[0]);
  const flush = (runEnd: number) => {
    if (runEnd - runStart < 1) {
      return;
    }
    drawPolyline(
      graphics,
      points.slice(runStart, runEnd + 1),
      transform,
      runColor,
      baseStyle.width,
      baseStyle.alpha,
    );
  };
  for (let index = 1; index < points.length; ++index) {
    const segmentColor = roadBoundarySegmentColor(
      types[Math.min(index - 1, types.length - 1)],
    );
    if (segmentColor !== runColor) {
      flush(index - 1);
      runStart = index - 1;
      runColor = segmentColor;
    }
  }
  flush(points.length - 1);
}

function roadBoundaryTypeAtSegment(
  laneLine: LaneLineDebug,
  segmentIndex: number,
  closestScreen: NumericPoint2D,
  transform: ViewTransform,
): string | null {
  const types = laneLine.boundary_types ?? [];
  if (types.length === 0) {
    return null;
  }
  const points = laneLine.points ?? [];
  const start = points[segmentIndex];
  const end = points[segmentIndex + 1];
  if (start == null || end == null) {
    return types[Math.min(segmentIndex, types.length - 1)] ?? null;
  }
  const startScreen = toScreen(start, transform);
  const endScreen = toScreen(end, transform);
  const distStart = distance2D(closestScreen, {
    x: finiteOr(startScreen.x, 0),
    y: finiteOr(startScreen.y, 0),
  });
  const distEnd = distance2D(closestScreen, {
    x: finiteOr(endScreen.x, 0),
    y: finiteOr(endScreen.y, 0),
  });
  const index = distStart <= distEnd ? segmentIndex : segmentIndex + 1;
  return types[Math.min(index, types.length - 1)] ?? null;
}

function closestScatterPoint(
  points: Point2D[],
  transform: ViewTransform,
  screenPoint: NumericPoint2D,
): { distance: number; closest: NumericPoint2D } | null {
  const drawablePoints = validPoints(points);
  if (drawablePoints.length === 0) {
    return null;
  }
  let best: { distance: number; closest: NumericPoint2D } | null = null;
  drawablePoints.forEach((point) => {
    const screen = toScreen(point, transform);
    const closest = {
      x: finiteOr(screen.x, 0),
      y: finiteOr(screen.y, 0),
    };
    const distance = distance2D(screenPoint, closest);
    if (best == null || distance < best.distance) {
      best = { distance, closest };
    }
  });
  return best;
}

function isScreenPointInPolygon(
  screenPoint: NumericPoint2D,
  polygon: Point2D[],
  transform: ViewTransform,
): boolean {
  const points = validPoints(polygon).map((point) => toScreen(point, transform));
  if (points.length < 3) {
    return false;
  }
  let inside = false;
  for (let i = 0, j = points.length - 1; i < points.length; j = i++) {
    const xi = finiteOr(points[i].x, 0);
    const yi = finiteOr(points[i].y, 0);
    const xj = finiteOr(points[j].x, 0);
    const yj = finiteOr(points[j].y, 0);
    const intersects =
      yi > screenPoint.y !== yj > screenPoint.y &&
      screenPoint.x < ((xj - xi) * (screenPoint.y - yi)) / (yj - yi) + xi;
    if (intersects) {
      inside = !inside;
    }
  }
  return inside;
}

function screenDistanceToPolygon(
  screenPoint: NumericPoint2D,
  polygon: Point2D[],
  transform: ViewTransform,
): number | null {
  const drawablePoints = validPoints(polygon);
  if (drawablePoints.length < 2) {
    return null;
  }
  const closedPolygon =
    drawablePoints.length >= 3
      ? [...drawablePoints, drawablePoints[0]]
      : drawablePoints;
  return closestPolylinePoint(closedPolygon, transform, screenPoint)?.distance ?? null;
}

function objectScreenCenter(
  point: Point2D,
  transform: ViewTransform,
): NumericPoint2D {
  const screen = toScreen(point, transform);
  return { x: finiteOr(screen.x, 0), y: finiteOr(screen.y, 0) };
}

function polygonScreenCentroid(
  points: Point2D[],
  transform: ViewTransform,
): NumericPoint2D | null {
  let sumX = 0;
  let sumY = 0;
  let count = 0;
  for (const point of points) {
    if (!isFinitePoint(point)) {
      continue;
    }
    const screen = objectScreenCenter(point, transform);
    sumX += screen.x;
    sumY += screen.y;
    count += 1;
  }
  if (count === 0) {
    return null;
  }
  return { x: sumX / count, y: sumY / count };
}

interface TimedPose {
  x: number;
  y: number;
  theta: number;
  v?: number | null;
  relative_time: number;
}

interface ObstaclePredictionPose {
  pose: TimedPose;
  probability: number;
  maneuver: number;
  extrapolated: boolean;
}

type RawTimedPoint = {
  x: number | null;
  y: number | null;
  theta?: number | null;
  v?: number | null;
  relative_time: number | null;
};

function buildConstantVelocityTrajectoryPoints(
  x: number,
  y: number,
  heading: number,
  vx: number,
  vy: number,
  horizonSec: number,
  sampleDtSec = 0.5,
): RawTimedPoint[] {
  const speed = Math.hypot(vx, vy);
  const theta = speed > 1.0e-6 ? Math.atan2(vy, vx) : heading;
  const horizon = Math.max(0, horizonSec);
  const dt = sampleDtSec > 1.0e-6 ? sampleDtSec : Math.max(horizon, 1.0e-6);
  const sampleCount = horizon <= 1.0e-6 ? 1 : Math.floor(horizon / dt + 1.0e-6) + 1;
  const points: RawTimedPoint[] = [];
  for (let index = 0; index < sampleCount; ++index) {
    const t = index + 1 >= sampleCount ? horizon : index * dt;
    points.push({
      x: x + vx * t,
      y: y + vy * t,
      theta,
      v: speed,
      relative_time: t,
    });
    if (t >= horizon - 1.0e-6) {
      break;
    }
  }
  return points;
}

const kPauseMotionSpeedEpsMps = 0.1;

function frozenObstacleHeading(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): number {
  return finiteOr(obstacle.heading, 0);
}

/** Pause-scrub kinematic pose: p + (vx,vy)*t. Heading stays published so boxes do not spin. */
function constantVelocityObstaclePoseAtTime(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  timeSec: number,
): TimedPose {
  const t = Math.max(0, timeSec);
  const x = finiteOr(obstacle.x, 0);
  const y = finiteOr(obstacle.y, 0);
  const vx = finiteOr(obstacle.vx, 0);
  const vy = finiteOr(obstacle.vy, 0);
  const speed = Math.hypot(vx, vy);
  const heading = frozenObstacleHeading(obstacle);
  if (obstacle.is_static === true || speed < kPauseMotionSpeedEpsMps) {
    return { x, y, theta: heading, v: speed, relative_time: t };
  }
  return {
    x: x + vx * t,
    y: y + vy * t,
    theta: heading,
    v: speed,
    relative_time: t,
  };
}

function obstacleTrajectoryPointsForViz(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  trajectory: {
    maneuver_type: number;
    points: RawTimedPoint[];
  },
  horizonSec: number,
): RawTimedPoint[] {
  const timed = normalizeTimedPoses(trajectory.points ?? []);
  if (timed.length === 0) {
    return buildConstantVelocityTrajectoryPoints(
      finiteOr(obstacle.x, 0),
      finiteOr(obstacle.y, 0),
      finiteOr(obstacle.heading, 0),
      finiteOr(obstacle.vx, 0),
      finiteOr(obstacle.vy, 0),
      horizonSec,
    );
  }
  const clipped = timed.filter(
    (point) => point.relative_time <= horizonSec + 1.0e-6,
  );
  if (clipped.length === 0) {
    return [];
  }
  const last = clipped[clipped.length - 1];
  if (
    last.relative_time < horizonSec - 1.0e-6 &&
    timed.some((point) => point.relative_time > horizonSec + 1.0e-6)
  ) {
    const next = timed.find((point) => point.relative_time > horizonSec);
    if (next != null) {
      const dt = next.relative_time - last.relative_time;
      const ratio =
        dt > 1.0e-6 ? (horizonSec - last.relative_time) / dt : 0.0;
      clipped.push({
        x: last.x + (next.x - last.x) * ratio,
        y: last.y + (next.y - last.y) * ratio,
        theta: last.theta,
        v: last.v,
        relative_time: horizonSec,
      });
    }
  }
  return clipped.map((point) => ({
    x: point.x,
    y: point.y,
    theta: point.theta,
    v: point.v,
    relative_time: point.relative_time,
  }));
}

function normalizeTimedPoses(
  points: {
    x: number | null;
    y: number | null;
    theta?: number | null;
    v?: number | null;
    relative_time: number | null;
  }[],
  fallbackSpeedMps = 0,
): TimedPose[] {
  const valid = points
    .filter(
      (point) =>
        Number.isFinite(point.x) &&
        Number.isFinite(point.y),
    )
    .map((point) => ({
      x: Number(point.x),
      y: Number(point.y),
      theta: finiteOr(point.theta ?? 0, 0),
      v: point.v,
      raw_time: Number.isFinite(point.relative_time)
        ? Number(point.relative_time)
        : null,
    }));
  if (valid.length === 0) {
    return [];
  }
  const finiteTimes = valid
    .map((point) => point.raw_time)
    .filter((time): time is number => Number.isFinite(time));
  const minTime = finiteTimes.length > 0 ? Math.min(...finiteTimes) : 0;
  const maxTime = finiteTimes.length > 0 ? Math.max(...finiteTimes) : 0;
  if (finiteTimes.length === valid.length && maxTime - minTime > 1.0e-6) {
    const offset = minTime > 1.0 ? minTime : 0.0;
    return valid
      .map((point) => ({
        x: point.x,
        y: point.y,
        theta: point.theta,
        v: point.v,
        relative_time: finiteOr(point.raw_time, 0) - offset,
      }))
      .sort((left, right) => left.relative_time - right.relative_time);
  }

  let accumulatedTime = 0.0;
  return valid.map((point, index) => {
    if (index > 0) {
      const previous = valid[index - 1];
      const segmentDistance = Math.hypot(point.x - previous.x, point.y - previous.y);
      const speed = Math.max(
        0.1,
        finiteOr(point.v, finiteOr(previous.v, fallbackSpeedMps)),
      );
      accumulatedTime += segmentDistance / speed;
    }
    return {
      x: point.x,
      y: point.y,
      theta: point.theta,
      v: point.v,
      relative_time: accumulatedTime,
    };
  });
}

function normalizeAngle(angle: number): number {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

/** Shortest-path angle lerp — avoids ±π wraps swinging heading through 0. */
function lerpAngle(from: number, to: number, ratio: number): number {
  return normalizeAngle(from + normalizeAngle(to - from) * ratio);
}

function interpolateTimedPose(
  points: RawTimedPoint[],
  timeSec: number,
  fallbackSpeedMps = 0,
): TimedPose | null {
  const valid = normalizeTimedPoses(points, fallbackSpeedMps);
  if (valid.length === 0) {
    return null;
  }
  if (timeSec <= valid[0].relative_time) {
    return valid[0];
  }
  const last = valid[valid.length - 1];
  if (timeSec >= last.relative_time) {
    return last;
  }
  for (let index = 1; index < valid.length; ++index) {
    const previous = valid[index - 1];
    const next = valid[index];
    if (previous.relative_time <= timeSec && timeSec <= next.relative_time) {
      const span = Math.max(1.0e-6, next.relative_time - previous.relative_time);
      const ratio = (timeSec - previous.relative_time) / span;
      return {
        x: previous.x + (next.x - previous.x) * ratio,
        y: previous.y + (next.y - previous.y) * ratio,
        theta: lerpAngle(previous.theta, next.theta, ratio),
        v:
          Number.isFinite(previous.v) && Number.isFinite(next.v)
            ? Number(previous.v) + (Number(next.v) - Number(previous.v)) * ratio
            : previous.v,
        relative_time: timeSec,
      };
    }
  }
  return last;
}

function buildFootprint(
  pose: TimedPose,
  halfLength: number,
  halfWidth: number,
): Point2D[] {
  const cosHeading = Math.cos(pose.theta);
  const sinHeading = Math.sin(pose.theta);
  const corners = [
    { x: halfLength, y: halfWidth },
    { x: halfLength, y: -halfWidth },
    { x: -halfLength, y: -halfWidth },
    { x: -halfLength, y: halfWidth },
  ];
  return corners.map((corner) => ({
    x: pose.x + corner.x * cosHeading - corner.y * sinHeading,
    y: pose.y + corner.x * sinHeading + corner.y * cosHeading,
  }));
}

function transformPolygonBetweenPoses(
  polygon: Point2D[],
  sourceCenter: Point2D,
  sourceHeading: number,
  targetPose: TimedPose,
): Point2D[] {
  const sourceCos = Math.cos(sourceHeading);
  const sourceSin = Math.sin(sourceHeading);
  const targetCos = Math.cos(targetPose.theta);
  const targetSin = Math.sin(targetPose.theta);
  return validPoints(polygon).map((point) => {
    const dx = finiteOr(point.x, 0) - finiteOr(sourceCenter.x, 0);
    const dy = finiteOr(point.y, 0) - finiteOr(sourceCenter.y, 0);
    const localX = dx * sourceCos + dy * sourceSin;
    const localY = -dx * sourceSin + dy * sourceCos;
    return {
      x: targetPose.x + localX * targetCos - localY * targetSin,
      y: targetPose.y + localX * targetSin + localY * targetCos,
    };
  });
}

function egoPredictionPose(
  frame: SafetyGuardianDebugFrame,
  predictionTimeSec: number,
): TimedPose | null {
  const trajectory = egoPredictionTrajectory(frame).map((point) => ({
    x: point.x,
    y: point.y,
    theta: point.theta,
    v: point.v,
    relative_time: point.relative_time,
  }));
  if (
    !normalizeTimedPoses(trajectory).some(
      (point) => point.relative_time >= predictionTimeSec,
    )
  ) {
    return null;
  }
  return interpolateTimedPose(trajectory, predictionTimeSec);
}

/** Nearest ego predicted trajectory samples sample by relative_time; null if unavailable. */
function egoTrajectorySampleAtTime(
  frame: SafetyGuardianDebugFrame,
  predictionTimeSec: number,
): EgoPredictedTrajectorySampleDebug | null {
  const samples = frame.ego_predicted_trajectory?.trajectory_samples ?? [];
  if (samples.length === 0) {
    return null;
  }
  let best: EgoPredictedTrajectorySampleDebug | null = null;
  let bestDt = Number.POSITIVE_INFINITY;
  for (const sample of samples) {
    const t = finiteOr(sample.relative_time, Number.NaN);
    if (!Number.isFinite(t)) {
      continue;
    }
    const dt = Math.abs(t - predictionTimeSec);
    if (dt < bestDt) {
      bestDt = dt;
      best = sample;
    }
  }
  return best;
}

function egoPolygonsForPredictionStep(
  frame: SafetyGuardianDebugFrame,
  predictionTimeSec: number,
  futureSnapshotMode: boolean,
  transform: ViewTransform,
): {
  tractorPolygon: Point2D[];
  trailerPolygon: Point2D[];
  hitchPoint: Point2D | null;
  trailerValid: boolean;
  egoCenter: Point2D;
  usedOccupancy: boolean;
} {
  const currentEgoCenter = egoCenterForView(transform);
  const currentEgoHeading = finiteOr(frame.ego.heading, 0);
  const currentTractor = egoPolygonForView(frame);
  const currentTrailer = egoTrailerPolygonForView(frame);

  if (futureSnapshotMode) {
    const occupancy = egoTrajectorySampleAtTime(frame, predictionTimeSec);
    const tractorFromOcc = occupancy?.tractor_polygon ?? [];
    if (tractorFromOcc.length >= 3) {
      const trailerFromOcc = occupancy?.trailer_polygon ?? [];
      const trailerValid =
        occupancy?.trailer_valid === true && trailerFromOcc.length >= 3;
      const hitchPoint = null;
      const egoCenter = {
        x:
          tractorFromOcc.reduce((sum, p) => sum + finiteOr(p.x, 0), 0) /
          tractorFromOcc.length,
        y:
          tractorFromOcc.reduce((sum, p) => sum + finiteOr(p.y, 0), 0) /
          tractorFromOcc.length,
      };
      return {
        tractorPolygon: tractorFromOcc,
        trailerPolygon: trailerValid ? trailerFromOcc : [],
        hitchPoint,
        trailerValid,
        egoCenter,
        usedOccupancy: true,
      };
    }

    const futureEgoPose = egoPredictionPose(frame, predictionTimeSec);
    if (futureEgoPose != null) {
      const tractorPolygon = transformPolygonBetweenPoses(
        currentTractor,
        currentEgoCenter,
        currentEgoHeading,
        futureEgoPose,
      );
      const trailerPolygon = transformPolygonBetweenPoses(
        currentTrailer,
        currentEgoCenter,
        currentEgoHeading,
        futureEgoPose,
      );
      const hitchPoint =
        frame.ego.hitch_point != null && isFinitePoint(frame.ego.hitch_point)
          ? transformPolygonBetweenPoses(
              [frame.ego.hitch_point],
              currentEgoCenter,
              currentEgoHeading,
              futureEgoPose,
            )[0]
          : null;
      return {
        tractorPolygon,
        trailerPolygon,
        hitchPoint,
        trailerValid:
          frame.ego.trailer_valid === true && trailerPolygon.length >= 3,
        egoCenter: { x: futureEgoPose.x, y: futureEgoPose.y },
        usedOccupancy: false,
      };
    }
  }

  return {
    tractorPolygon: currentTractor,
    trailerPolygon: currentTrailer,
    hitchPoint:
      frame.ego.hitch_point != null && isFinitePoint(frame.ego.hitch_point)
        ? frame.ego.hitch_point
        : null,
    trailerValid:
      frame.ego.trailer_valid === true && currentTrailer.length >= 3,
    egoCenter: currentEgoCenter,
    usedOccupancy: false,
  };
}

function buildAsymmetricFootprint(
  pose: TimedPose,
  frontOffset: number,
  rearOffset: number,
  halfWidth: number,
): Point2D[] {
  const cosHeading = Math.cos(pose.theta);
  const sinHeading = Math.sin(pose.theta);
  const corners = [
    { x: frontOffset, y: halfWidth },
    { x: frontOffset, y: -halfWidth },
    { x: -rearOffset, y: -halfWidth },
    { x: -rearOffset, y: halfWidth },
  ];
  return corners.map((corner) => ({
    x: pose.x + corner.x * cosHeading - corner.y * sinHeading,
    y: pose.y + corner.x * sinHeading + corner.y * cosHeading,
  }));
}

function hasValidObstacleDimensions(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): boolean {
  return (
    Number.isFinite(obstacle.length) &&
    Number.isFinite(obstacle.width) &&
    finiteOr(obstacle.length, 0) > 1.0e-3 &&
    finiteOr(obstacle.width, 0) > 1.0e-3
  );
}

function collisionObstacleHalfExtents(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): { halfLength: number; halfWidth: number } {
  if (!hasValidObstacleDimensions(obstacle)) {
    return { halfLength: 0, halfWidth: 0 };
  }
  return {
    halfLength: finiteOr(obstacle.length, 0) * 0.5,
    halfWidth: finiteOr(obstacle.width, 0) * 0.5,
  };
}

function collisionObstacleFootprint(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): Point2D[] {
  const extents = collisionObstacleHalfExtents(obstacle);
  if (extents.halfLength <= 0 || extents.halfWidth <= 0) {
    return [];
  }
  return buildFootprint(
    {
      x: finiteOr(obstacle.x, 0),
      y: finiteOr(obstacle.y, 0),
      theta: finiteOr(obstacle.heading, 0),
      relative_time: 0,
    },
    extents.halfLength,
    extents.halfWidth,
  );
}

function collisionObstacleLabel(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): string {
  return `#${obstacle.id}`;
}

function predictionTimeMax(frame: SafetyGuardianDebugFrame | null): number {
  if (frame == null) {
    return 0;
  }
  let maxTime = 0;
  normalizeTimedPoses(egoPredictionTrajectory(frame)).forEach((point) => {
    maxTime = Math.max(maxTime, point.relative_time);
  });
  lateralEscapeCandidatesForDraw(frame).forEach((candidate) => {
    normalizeTimedPoses(candidate.avoidance_path ?? []).forEach((point) => {
      maxTime = Math.max(maxTime, point.relative_time);
    });
  });
  frame.prediction_obstacles.forEach((obstacle) => {
    const obstacleSpeed = Math.hypot(
      finiteOr(obstacle.vx, 0),
      finiteOr(obstacle.vy, 0),
    );
    const horizonSec = predictionHorizonSec(frame);
    (obstacle.prediction_trajectories ?? []).forEach((trajectory) => {
      normalizeTimedPoses(
        obstacleTrajectoryPointsForViz(obstacle, trajectory, horizonSec),
        obstacleSpeed,
      ).forEach((point) => {
        maxTime = Math.max(maxTime, point.relative_time);
      });
    });
  });
  (frame.platoon_objects ?? []).forEach((object) => {
    const fallbackSpeed = finiteOr(object.speed_mps, 0);
    (object.prediction_trajectories ?? []).forEach((trajectory) => {
      normalizeTimedPoses(trajectory.points, fallbackSpeed).forEach((point) => {
        maxTime = Math.max(maxTime, point.relative_time);
      });
    });
  });
  const trajectoryHorizon = finiteOr(
    frame.ego_predicted_trajectory?.horizon_sec,
    Number.NaN,
  );
  if (Number.isFinite(trajectoryHorizon)) {
    maxTime = Math.max(maxTime, trajectoryHorizon);
  }
  (frame.ego_predicted_trajectory?.trajectory_samples ?? []).forEach((sample) => {
    maxTime = Math.max(maxTime, finiteOr(sample.relative_time, 0));
  });
  return maxTime;
}

function egoPredictionTrajectory(
  frame: SafetyGuardianDebugFrame,
): SafetyGuardianDebugFrame["planning_trajectory"] {
  const samples = frame.ego_predicted_trajectory?.trajectory_samples ?? [];
  if (samples.length > 0) {
    return samples.map((sample) => ({
      x: sample.x,
      y: sample.y,
      theta: sample.theta ?? null,
      s: sample.path_s ?? null,
      v: sample.v ?? null,
      relative_time: sample.relative_time ?? null,
    }));
  }
  return [];
}

function egoPredictionPath(
  frame: SafetyGuardianDebugFrame,
): SafetyGuardianDebugFrame["planning_trajectory"] {
  const predicted = frame.ego_predicted_trajectory?.path_points ?? [];
  if (predicted.length > 0) {
    return predicted.map((point) => ({
      x: point.x,
      y: point.y,
      theta: point.theta,
      s: point.s,
      v: null,
      relative_time: null,
    }));
  }
  const adjusted = frame.control_adjusted_planning_trajectory ?? [];
  return adjusted.length > 0 ? adjusted : frame.planning_trajectory;
}

function hasControlAdjustedTrajectory(frame: SafetyGuardianDebugFrame): boolean {
  return (frame.control_adjusted_planning_trajectory ?? []).length > 0;
}

function bestObstaclePredictionTrajectory(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  horizonSec: number,
): Point2D[] {
  let bestProbability = -Infinity;
  let bestPoints: Point2D[] = [];
  const trajectories = obstacle.prediction_trajectories ?? [];
  trajectories.forEach((trajectory) => {
    if ((trajectory.points ?? []).length === 0) {
      return;
    }
    const points = validPoints(
      obstacleTrajectoryPointsForViz(obstacle, trajectory, horizonSec),
    );
    if (points.length < 2) {
      return;
    }
    const probability = finiteOr(trajectory.probability, 0);
    if (probability > bestProbability) {
      bestProbability = probability;
      bestPoints = points;
    }
  });
  return bestPoints;
}

function bestObstaclePredictionPose(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  predictionTimeSec: number,
  _horizonSec: number,
  useKinematicTrajectory = false,
): ObstaclePredictionPose | null {
  if (!Number.isFinite(obstacle.x) || !Number.isFinite(obstacle.y)) {
    return null;
  }
  const heading = frozenObstacleHeading(obstacle);
  if (obstacle.collision_prediction_source === "static") {
    return { pose: { x: obstacle.x!, y: obstacle.y!, theta: heading, relative_time: predictionTimeSec }, probability: 1, maneuver: 0, extrapolated: false };
  }
  if (obstacle.collision_prediction_trajectories?.length) {
    let selected: ObstaclePredictionPose | null = null;
    for (const trajectory of obstacle.collision_prediction_trajectories) {
      const points = normalizeTimedPoses(trajectory.points, 0);
      const pose = interpolateTimedPose(points, predictionTimeSec, 0);
      const probability = finiteOr(trajectory.probability, 0);
      if (pose && (!selected || probability > selected.probability)) {
        selected = { pose, probability, maneuver: trajectory.maneuver_type, extrapolated: false };
      }
    }
    return selected;
  }
  const trajectories = obstacle.prediction_trajectories ?? [];
  const hasPredictionPoints = trajectories.some(
    (trajectory) => (trajectory.points ?? []).length > 0,
  );
  const useKinematic = useKinematicTrajectory || !hasPredictionPoints;
  if (useKinematic) {
    return {
      pose: constantVelocityObstaclePoseAtTime(obstacle, predictionTimeSec),
      probability: 1,
      maneuver: 0,
      extrapolated: true,
    };
  }

  let best: ObstaclePredictionPose | null = null;
  const speed = Math.hypot(finiteOr(obstacle.vx, 0), finiteOr(obstacle.vy, 0));
  trajectories.forEach((trajectory) => {
    const points = normalizeTimedPoses(trajectory.points ?? [], speed).map(
      (point) => ({
        x: point.x,
        y: point.y,
        theta: heading,
        v: point.v,
        relative_time: point.relative_time,
      }),
    );
    if (points.length === 0) {
      return;
    }
    if (finiteOr(points[0].relative_time, 0) > 1.0e-6) {
      points.unshift({
        x: finiteOr(obstacle.x, 0),
        y: finiteOr(obstacle.y, 0),
        theta: heading,
        v: speed,
        relative_time: 0,
      });
    }
    const pose = interpolateTimedPose(points, predictionTimeSec, speed);
    const probability = finiteOr(trajectory.probability, 0);
    if (pose != null && (best == null || probability > best.probability)) {
      best = {
        pose: { ...pose, theta: heading },
        probability,
        maneuver: trajectory.maneuver_type,
        extrapolated: false,
      };
    }
  });
  return (
    best ?? {
      pose: constantVelocityObstaclePoseAtTime(obstacle, predictionTimeSec),
      probability: 1,
      maneuver: 0,
      extrapolated: true,
    }
  );
}

function bestPlatoonObjectPredictionTrajectory(
  object: PlatoonObjectDebug,
): Point2D[] {
  let bestProbability = -Infinity;
  let bestPoints: Point2D[] = [];
  (object.prediction_trajectories ?? []).forEach((trajectory) => {
    const points = validPoints(trajectory.points);
    if (points.length < 2) {
      return;
    }
    const probability = finiteOr(trajectory.probability, 0);
    if (probability > bestProbability) {
      bestProbability = probability;
      bestPoints = points;
    }
  });
  return bestPoints;
}

function bestPlatoonObjectPredictionPose(
  object: PlatoonObjectDebug,
  predictionTimeSec: number,
): ObstaclePredictionPose | null {
  let best: ObstaclePredictionPose | null = null;
  const fallbackSpeed = finiteOr(object.speed_mps, 0);
  (object.prediction_trajectories ?? []).forEach((trajectory) => {
    const pose = interpolateTimedPose(
      trajectory.points,
      predictionTimeSec,
      fallbackSpeed,
    );
    const probability = finiteOr(trajectory.probability, 0);
    if (pose != null && (best == null || probability > best.probability)) {
      best = {
        pose,
        probability,
        maneuver: trajectory.maneuver_type,
        extrapolated: false,
      };
    }
  });
  const trajectoryCoversTime = (object.prediction_trajectories ?? []).some(
    (trajectory) =>
      normalizeTimedPoses(trajectory.points, fallbackSpeed).some(
        (point) => point.relative_time >= predictionTimeSec,
      ),
  );
  return trajectoryCoversTime ? best : null;
}

function platoonObjectHalfExtents(
  object: PlatoonObjectDebug,
): { halfLength: number; halfWidth: number } {
  const heading = finiteOr(object.heading, 0);
  const cosHeading = Math.cos(heading);
  const sinHeading = Math.sin(heading);
  const centerX = finiteOr(object.x, 0);
  const centerY = finiteOr(object.y, 0);
  let halfLength = 2.4;
  let halfWidth = 1.1;
  if (object.polygon.length >= 3) {
    let maxLongitudinal = 0;
    let maxLateral = 0;
    object.polygon.forEach((point) => {
      if (!isFinitePoint(point)) {
        return;
      }
      const dx = finiteOr(point.x, centerX) - centerX;
      const dy = finiteOr(point.y, centerY) - centerY;
      maxLongitudinal = Math.max(
        maxLongitudinal,
        Math.abs(dx * cosHeading + dy * sinHeading),
      );
      maxLateral = Math.max(
        maxLateral,
        Math.abs(-dx * sinHeading + dy * cosHeading),
      );
    });
    halfLength = maxLongitudinal > 0.1 ? maxLongitudinal : halfLength;
    halfWidth = maxLateral > 0.1 ? maxLateral : halfWidth;
  }
  return { halfLength, halfWidth };
}

function velocityFromPose(pose: TimedPose, fallbackSpeed: number): NumericPoint2D {
  const speed = finiteOr(pose.v, fallbackSpeed);
  return {
    x: Math.cos(pose.theta) * speed,
    y: Math.sin(pose.theta) * speed,
  };
}

function computeFuturePlatoonMetrics(
  egoPose: TimedPose,
  leadPose: TimedPose,
  egoHalfLength: number,
  leadHalfLength: number,
  leadFallbackSpeed: number,
): { gapM: number; thwSec: number | null; ttcSec: number | null } {
  const dx = leadPose.x - egoPose.x;
  const dy = leadPose.y - egoPose.y;
  const centerDistance = Math.hypot(dx, dy);
  const gapM = Math.max(0, centerDistance - egoHalfLength - leadHalfLength);
  const egoSpeed = finiteOr(egoPose.v, 0);
  const thwSec = egoSpeed > 0.1 ? gapM / egoSpeed : null;
  if (centerDistance <= 1.0e-6) {
    return { gapM, thwSec, ttcSec: 0 };
  }
  const unitX = dx / centerDistance;
  const unitY = dy / centerDistance;
  const egoVelocity = velocityFromPose(egoPose, egoSpeed);
  const leadVelocity = velocityFromPose(leadPose, leadFallbackSpeed);
  const closingSpeed =
    (egoVelocity.x - leadVelocity.x) * unitX +
    (egoVelocity.y - leadVelocity.y) * unitY;
  const ttcSec = closingSpeed > 0.1 ? gapM / closingSpeed : null;
  return { gapM, thwSec, ttcSec };
}

function addLabel(
  labels: Container,
  text: string,
  point: Point2D,
  transform: ViewTransform,
  color: number,
  offsetX = 8,
  offsetY = -8,
): void {
  const screen = toScreen(point, transform);
  const label = new Text({
    text,
    style: {
      fontFamily: "Inter, ui-sans-serif, system-ui, sans-serif",
      fontSize: 12,
      fontWeight: "700",
      fill: color,
      stroke: { color: 0xffffff, width: 4 },
    },
  });
  label.x = finiteOr(screen.x, 0) + offsetX;
  label.y = finiteOr(screen.y, 0) + offsetY;
  labels.addChild(label);
}

function drawCross(
  graphics: Graphics,
  point: Point2D,
  transform: ViewTransform,
  color: number,
  size = 7,
): void {
  const screen = toScreen(point, transform);
  const x = finiteOr(screen.x, 0);
  const y = finiteOr(screen.y, 0);
  graphics.moveTo(x - size, y - size);
  graphics.lineTo(x + size, y + size);
  graphics.moveTo(x + size, y - size);
  graphics.lineTo(x - size, y + size);
  graphics.stroke({ color, width: 3, alpha: 0.95 });
}

function drawRiskHalo(
  graphics: Graphics,
  point: Point2D,
  transform: ViewTransform,
  color: number,
  radius = 14,
): void {
  const screen = toScreen(point, transform);
  const x = finiteOr(screen.x, 0);
  const y = finiteOr(screen.y, 0);
  graphics.circle(x, y, radius);
  graphics.fill({ color, alpha: 0.12 });
  graphics.circle(x, y, radius);
  graphics.stroke({ color, width: 3, alpha: 0.85 });
  graphics.circle(x, y, radius * 1.55);
  graphics.stroke({ color, width: 1.5, alpha: 0.28 });
}

function drawDot(
  graphics: Graphics,
  point: Point2D,
  transform: ViewTransform,
  color: number,
  radius = 4,
): void {
  const screen = toScreen(point, transform);
  graphics.circle(finiteOr(screen.x, 0), finiteOr(screen.y, 0), radius);
  graphics.fill({ color, alpha: 0.95 });
}

function drawArrow(
  graphics: Graphics,
  start: Point2D,
  end: Point2D,
  transform: ViewTransform,
  color: number,
  width = 4,
): void {
  const startScreen = toScreen(start, transform);
  const endScreen = toScreen(end, transform);
  const sx = finiteOr(startScreen.x, 0);
  const sy = finiteOr(startScreen.y, 0);
  const ex = finiteOr(endScreen.x, 0);
  const ey = finiteOr(endScreen.y, 0);
  graphics.moveTo(sx, sy);
  graphics.lineTo(ex, ey);
  graphics.stroke({ color, width, alpha: 0.92, cap: "round" });

  const angle = Math.atan2(ey - sy, ex - sx);
  const headLength = 13;
  const headAngle = Math.PI / 6;
  graphics.moveTo(ex, ey);
  graphics.lineTo(
    ex - headLength * Math.cos(angle - headAngle),
    ey - headLength * Math.sin(angle - headAngle),
  );
  graphics.moveTo(ex, ey);
  graphics.lineTo(
    ex - headLength * Math.cos(angle + headAngle),
    ey - headLength * Math.sin(angle + headAngle),
  );
  graphics.stroke({ color, width, alpha: 0.92, cap: "round" });
}

/** Yellow solid shaft + arrowhead for (vx, vy); segment length = speed × tHorizonSec. */
function drawVelocityArrow(
  graphics: Graphics,
  origin: Point2D,
  vx: number,
  vy: number,
  transform: ViewTransform,
  tHorizonSec: number,
  color = 0xeab308,
  width = 2.0,
): void {
  const speed = Math.hypot(vx, vy);
  if (
    !Number.isFinite(origin.x) ||
    !Number.isFinite(origin.y) ||
    !Number.isFinite(speed) ||
    !Number.isFinite(tHorizonSec) ||
    speed < 1.0e-3 ||
    tHorizonSec <= 0.0
  ) {
    return;
  }
  drawArrow(
    graphics,
    origin,
    {
      x: Number(origin.x) + vx * tHorizonSec,
      y: Number(origin.y) + vy * tHorizonSec,
    },
    transform,
    color,
    width,
  );
}

/** Straight CV segment from origin; spatial length = speed × tHorizonSec (= v×t). */
function constantVelocitySegment(
  origin: Point2D,
  vx: number,
  vy: number,
  tHorizonSec: number,
): Point2D[] {
  const speed = Math.hypot(vx, vy);
  if (
    !Number.isFinite(origin.x) ||
    !Number.isFinite(origin.y) ||
    !Number.isFinite(speed) ||
    !Number.isFinite(tHorizonSec) ||
    speed < 1.0e-3 ||
    tHorizonSec <= 0.0
  ) {
    return [];
  }
  return [
    origin,
    {
      x: Number(origin.x) + vx * tHorizonSec,
      y: Number(origin.y) + vy * tHorizonSec,
    },
  ];
}

/** Sample polyline at ~spacingMeters (densify CV 2-point paths; thin dense predictions). */
function densifyPolyline(
  points: Point2D[],
  spacingMeters = 0.8,
): Point2D[] {
  const valid = validPoints(points);
  if (valid.length === 0) {
    return [];
  }
  if (valid.length === 1 || spacingMeters <= 1.0e-3) {
    return valid.map((point) => ({ x: Number(point.x), y: Number(point.y) }));
  }

  const out: Point2D[] = [
    { x: Number(valid[0].x), y: Number(valid[0].y) },
  ];
  let distSinceLast = 0.0;
  for (let index = 1; index < valid.length; ++index) {
    const previous = valid[index - 1];
    const current = valid[index];
    const px = Number(previous.x);
    const py = Number(previous.y);
    const cx = Number(current.x);
    const cy = Number(current.y);
    const segmentLength = Math.hypot(cx - px, cy - py);
    if (segmentLength <= 1.0e-6) {
      continue;
    }
    let pos = 0.0;
    while (distSinceLast + (segmentLength - pos) >= spacingMeters - 1.0e-9) {
      const need = spacingMeters - distSinceLast;
      pos += need;
      const ratio = pos / segmentLength;
      out.push({
        x: px + (cx - px) * ratio,
        y: py + (cy - py) * ratio,
      });
      distSinceLast = 0.0;
    }
    distSinceLast += segmentLength - pos;
  }
  const last = valid[valid.length - 1];
  const tail = out[out.length - 1];
  if (
    Math.hypot(Number(last.x) - Number(tail.x), Number(last.y) - Number(tail.y)) >
    1.0e-3
  ) {
    out.push({ x: Number(last.x), y: Number(last.y) });
  }
  return out;
}

function drawTrajectoryDots(
  graphics: Graphics,
  points: Point2D[],
  transform: ViewTransform,
  color: number,
  radius = 2.2,
  alpha = 0.9,
): void {
  densifyPolyline(points).forEach((point) => {
    const screen = toScreen(point, transform);
    graphics.circle(finiteOr(screen.x, 0), finiteOr(screen.y, 0), radius);
    graphics.fill({ color, alpha });
  });
}

function drawConstantVelocityMotion(
  graphics: Graphics,
  origin: Point2D,
  vx: number,
  vy: number,
  transform: ViewTransform,
  tHorizonSec: number,
): void {
  const segment = constantVelocitySegment(origin, vx, vy, tHorizonSec);
  if (segment.length >= 2) {
    drawTrajectoryDots(graphics, segment, transform, 0x22c55e, 2.2, 0.9);
  }
  drawVelocityArrow(graphics, origin, vx, vy, transform, tHorizonSec);
}

function obstacleMotionGreenTrajectory(
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  origin: Point2D,
  tHorizonSec: number,
): Point2D[] {
  const predicted = validPoints(
    bestObstaclePredictionTrajectory(obstacle, tHorizonSec),
  );
  if (predicted.length < 2) {
    return [];
  }
  const path: Point2D[] = [origin];
  predicted.forEach((point) => {
    const last = path[path.length - 1];
    if (
      Math.hypot(
        finiteOr(point.x, 0) - finiteOr(last.x, 0),
        finiteOr(point.y, 0) - finiteOr(last.y, 0),
      ) > 0.02
    ) {
      path.push(point);
    }
  });
  return path.length >= 2 ? path : [];
}

function drawObstacleMotionOverlay(
  graphics: Graphics,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  origin: Point2D,
  transform: ViewTransform,
  tHorizonSec: number,
  showPrediction = true,
  showKalman = true,
  selectedKinematic = false,
  selectedPrediction = false,
): void {
  const greenTrajectory = obstacleMotionGreenTrajectory(
    obstacle,
    origin,
    tHorizonSec,
  );
  if (showPrediction && greenTrajectory.length >= 2) {
    drawTrajectoryDots(graphics, greenTrajectory, transform, 0x22c55e,
      selectedPrediction ? 3.8 : 2.2, 0.9);
  }
  if (showKalman) drawVelocityArrow(
    graphics,
    origin,
    finiteOr(obstacle.kalman_vx, 0),
    finiteOr(obstacle.kalman_vy, 0),
    transform,
    tHorizonSec,
    0xeab308,
    selectedKinematic && obstacle.direction_source === "kalman" ? 3.4 : 2.0,
  );
}

const NATIVE_VELOCITY_COLOR = 0x38bdf8;
const HEADING_DIRECTION_COLOR = 0x34d399;
const KALMAN_VELOCITY_COLOR = 0xeab308;
const FITTED_HISTORY_COLOR = 0xa855f7;

function isRawDirectionSource(
  source: string | null | undefined,
): boolean {
  return source === "native" || source === "heading";
}

/** Cyan arrow for perception native (vx, vy) — diagnostic, not the selected direction. */
function drawObstacleNativeVelocityOverlay(
  graphics: Graphics,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  origin: Point2D,
  transform: ViewTransform,
  tHorizonSec: number,
  width = 2.0,
): void {
  drawVelocityArrow(
    graphics,
    origin,
    finiteOr(obstacle.native_vx, 0),
    finiteOr(obstacle.native_vy, 0),
    transform,
    tHorizonSec,
    NATIVE_VELOCITY_COLOR,
    width,
  );
}

/**
 * Native / fitted-fallback selected direction after history referee:
 * obstacle.vx/vy (native speed × chosen heading or native unit). Draws the CV
 * trajectory used by kinematic collision plus a thickened direction arrow.
 */
function drawObstacleSelectedRawDirectionOverlay(
  graphics: Graphics,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  origin: Point2D,
  transform: ViewTransform,
  tHorizonSec: number,
): void {
  const vx = finiteOr(obstacle.vx, 0);
  const vy = finiteOr(obstacle.vy, 0);
  const color =
    obstacle.direction_source === "heading"
      ? HEADING_DIRECTION_COLOR
      : NATIVE_VELOCITY_COLOR;
  const segment = constantVelocitySegment(origin, vx, vy, tHorizonSec);
  if (segment.length >= 2) {
    drawTrajectoryDots(graphics, segment, transform, color, 3.2, 0.85);
  }
  drawVelocityArrow(
    graphics,
    origin,
    vx,
    vy,
    transform,
    tHorizonSec,
    color,
    3.4,
  );
}

/** Purple history samples and native speed along the fitted motion direction. */
function drawObstacleFittedHistoryOverlay(
  graphics: Graphics,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
  origin: Point2D,
  transform: ViewTransform,
  tHorizonSec: number,
  showHistory = true,
  showVelocity = true,
): void {
  const history = validPoints(obstacle.history_ego_frame ?? []);
  if (showHistory && history.length >= 2) {
    drawPolyline(graphics, history, transform, FITTED_HISTORY_COLOR, 1.6, 0.7);
  }
  if (showHistory) history.forEach((point) => {
    drawDot(graphics, point, transform, FITTED_HISTORY_COLOR, 3.2);
  });
  if (!showVelocity || obstacle.has_fitted_direction !== true) {
    return;
  }
  const speed = Math.hypot(
    finiteOr(obstacle.native_vx, finiteOr(obstacle.vx, 0)),
    finiteOr(obstacle.native_vy, finiteOr(obstacle.vy, 0)),
  );
  const heading = finiteOr(obstacle.fitted_heading, 0);
  const vx = speed * Math.cos(heading);
  const vy = speed * Math.sin(heading);
  const segment = constantVelocitySegment(origin, vx, vy, tHorizonSec);
  if (segment.length >= 2) {
    drawTrajectoryDots(graphics, segment, transform, FITTED_HISTORY_COLOR, 3.2, 0.85);
  }
  drawVelocityArrow(
    graphics,
    origin,
    vx,
    vy,
    transform,
    tHorizonSec,
    FITTED_HISTORY_COLOR,
    3.4,
  );
}

const DEFAULT_TIME_DOMAIN_SEC = 4.0;
const TIME_DOMAIN_OPTIONS_SEC = [1, 2, 4, 6, 8] as const;

function predictionHorizonSec(frame: SafetyGuardianDebugFrame): number {
  const horizon = finiteOr(frame.ego_predicted_trajectory?.horizon_sec, Number.NaN);
  return Number.isFinite(horizon) && horizon > 0 ? horizon : DEFAULT_TIME_DOMAIN_SEC;
}

/** Collision config; pause-time obstacle pose follows this source, not the drawn polyline. */
function useKinematicTrajectoryForCollision(
  frame: SafetyGuardianDebugFrame | null | undefined,
): boolean {
  const collision = frame?.prediction_obstacle_collision;
  if (collision?.use_kinematic_trajectory != null) {
    return collision.use_kinematic_trajectory === true;
  }
  if (collision?.use_constant_velocity_trajectory != null) {
    return collision.use_constant_velocity_trajectory === true;
  }
  return true;
}

function obstacleUsesKinematicPrediction(
  frame: SafetyGuardianDebugFrame,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): boolean {
  if (obstacle.collision_prediction_source) return obstacle.collision_prediction_source === "kinematic";
  return useKinematicTrajectoryForCollision(frame) ||
    !(obstacle.prediction_trajectories ?? []).some((trajectory) => trajectory.points.length > 0);
}

function severityShort(severity: string | null | undefined): string {
  switch (normalizeSeverity(severity)) {
    case "CRITICAL":
      return "CRIT";
    case "IMMINENT":
      return "IMM";
    case "WARNING":
      return "WARN";
    default:
      return "";
  }
}

function occTriggerShort(triggerType: string | null | undefined): string {
  switch (triggerType) {
    case "BODY_OVERLAP":
      return "BODY";
    case "BUFFER_OVERLAP":
      return "BUFFER";
    case "STOP_CORRIDOR_OVERLAP":
      return "STOP";
    case "NEAR_PATH":
      return "NEAR";
    default:
      return "OCC";
  }
}

function occTriggerColor(triggerType: string | null | undefined): number {
  switch (triggerType) {
    case "BODY_OVERLAP":
      return 0xdc2626;
    case "BUFFER_OVERLAP":
      return 0xf97316;
    case "STOP_CORRIDOR_OVERLAP":
      return 0x0891b2;
    case "NEAR_PATH":
      return 0xeab308;
    default:
      return 0xd93025;
  }
}

function trajectorySegmentForSRange(
  trajectory: SafetyGuardianDebugFrame["planning_trajectory"],
  sBegin: number | null | undefined,
  sEnd: number | null | undefined,
): Point2D[] {
  if (
    sBegin == null ||
    sEnd == null ||
    !Number.isFinite(sBegin) ||
    !Number.isFinite(sEnd)
  ) {
    return [];
  }
  const lower = Math.min(sBegin, sEnd);
  const upper = Math.max(sBegin, sEnd);
  const points: Point2D[] = [];
  trajectory.forEach((point) => {
    const s = finiteNumber(point.s);
    if (s == null) {
      return;
    }
    if (s >= lower - 1.0e-6 && s <= upper + 1.0e-6) {
      points.push({ x: point.x, y: point.y });
    }
  });
  if (points.length >= 2) {
    return points;
  }
  let before: Point2D | null = null;
  let after: Point2D | null = null;
  trajectory.forEach((point) => {
    const s = finiteNumber(point.s);
    if (s == null) {
      return;
    }
    if (s <= lower) {
      before = { x: point.x, y: point.y };
    }
    if (after == null && s >= upper) {
      after = { x: point.x, y: point.y };
    }
  });
  const candidates: Array<Point2D | null> = [before, after];
  return candidates.filter((point): point is Point2D => point != null);
}

function egoCenterForView(transform: ViewTransform): Point2D {
  return { x: transform.egoX, y: transform.egoY };
}

function egoPolygonForView(frame: SafetyGuardianDebugFrame): Point2D[] {
  return frame.ego.polygon;
}

function egoTrailerPolygonForView(frame: SafetyGuardianDebugFrame): Point2D[] {
  return frame.ego.trailer_polygon ?? [];
}

function egoFrontBumperDistanceM(
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
): number {
  const center = egoCenterForView(transform);
  const heading = finiteOr(frame.ego.heading, 0);
  const cosHeading = Math.cos(heading);
  const sinHeading = Math.sin(heading);
  let maxLongitudinal = 0;
  for (const point of egoPolygonForView(frame)) {
    if (!isFinitePoint(point)) {
      continue;
    }
    const dx = finiteOr(point.x, 0) - finiteOr(center.x, 0);
    const dy = finiteOr(point.y, 0) - finiteOr(center.y, 0);
    maxLongitudinal = Math.max(
      maxLongitudinal,
      dx * cosHeading + dy * sinHeading,
    );
  }
  return maxLongitudinal > 0.1 ? maxLongitudinal : 4.0;
}

/** Light green = passable, dark green = lat_search. Narrow strip at rear-axle s on the lead. */
function drawSearchSpacePassable(
  graphics: Graphics,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
): void {
  const freeL =
    frame.search_space?.lateral_free_l ?? frame.lateral_free_l ?? null;
  if (freeL?.valid !== true) {
    return;
  }
  const passable = freeL.passable;
  const latSearch = freeL.lat_search_space;
  if (
    (passable == null || passable.length === 0) &&
    (latSearch == null || latSearch.length === 0)
  ) {
    return;
  }

  const leadPoints = leadReferenceLinePoints(frame);
  const leadEgoS =
    finiteNumber(freeL.ego_s_m) ?? egoArcLengthOnPolyline(leadPoints);
  const leadPose =
    leadPoints.length >= 2 && leadEgoS != null
      ? polylinePoseAtArcLength(leadPoints, leadEgoS)
      : null;
  const halfThickness = 0.5;
  const heading =
    leadPose != null ? leadPose.heading : finiteOr(frame.ego.heading, 0);
  const origin =
    leadPose != null
      ? { x: leadPose.x, y: leadPose.y }
      : egoCenterForView(transform);
  const forwardX = Math.cos(heading);
  const forwardY = Math.sin(heading);
  const leftX = -Math.sin(heading);
  const leftY = Math.cos(heading);
  const lOrigin = leadPose != null ? 0 : finiteOr(freeL.ego_l_m, 0);

  const drawIntervals = (
    intervals: typeof passable,
    fillColor: number,
    strokeColor: number,
    alpha: number,
  ) => {
    if (intervals == null) {
      return;
    }
    for (const interval of intervals) {
      const lMin = finiteNumber(interval.l_min);
      const lMax = finiteNumber(interval.l_max);
      if (lMin == null || lMax == null || lMax <= lMin) {
        continue;
      }
      const y0 = lMin - lOrigin;
      const y1 = lMax - lOrigin;
      const polygon: Point2D[] = [
        {
          x: origin.x - halfThickness * forwardX + y1 * leftX,
          y: origin.y - halfThickness * forwardY + y1 * leftY,
        },
        {
          x: origin.x + halfThickness * forwardX + y1 * leftX,
          y: origin.y + halfThickness * forwardY + y1 * leftY,
        },
        {
          x: origin.x + halfThickness * forwardX + y0 * leftX,
          y: origin.y + halfThickness * forwardY + y0 * leftY,
        },
        {
          x: origin.x - halfThickness * forwardX + y0 * leftX,
          y: origin.y - halfThickness * forwardY + y0 * leftY,
        },
      ];
      drawPolygon(graphics, polygon, transform, fillColor, strokeColor, alpha, 2.5);
    }
  };

  drawIntervals(passable, 0x86efac, 0x4ade80, 0.4);
  drawIntervals(latSearch, 0x166534, 0x14532d, 0.7);
}

function drawGrid(
  layer: Graphics,
  width: number,
  height: number,
  transform: ViewTransform,
): void {
  const graphics = layer;
  const gridMeters = 10;
  const xMin = transform.centerX - transform.originX / transform.scale;
  const xMax =
    transform.centerX + (width - transform.originX) / transform.scale;
  const yMin =
    transform.centerY - (height - transform.originY) / transform.scale;
  const yMax = transform.centerY + transform.originY / transform.scale;
  const startX = Math.floor(xMin / gridMeters) * gridMeters;
  const endX = Math.ceil(xMax / gridMeters) * gridMeters;
  const startY = Math.floor(yMin / gridMeters) * gridMeters;
  const endY = Math.ceil(yMax / gridMeters) * gridMeters;

  for (let x = startX; x <= endX; x += gridMeters) {
    const top = egoLocalToScreen({ x, y: yMax }, transform);
    const bottom = egoLocalToScreen({ x, y: yMin }, transform);
    graphics.moveTo(finiteOr(top.x, 0), finiteOr(top.y, 0));
    graphics.lineTo(finiteOr(bottom.x, 0), finiteOr(bottom.y, 0));
  }
  for (let y = startY; y <= endY; y += gridMeters) {
    const left = egoLocalToScreen({ x: xMin, y }, transform);
    const right = egoLocalToScreen({ x: xMax, y }, transform);
    graphics.moveTo(finiteOr(left.x, 0), finiteOr(left.y, 0));
    graphics.lineTo(finiteOr(right.x, 0), finiteOr(right.y, 0));
  }
  graphics.stroke({ color: 0xd6dce5, width: 1, alpha: 0.7 });

  const xAxisStart = egoLocalToScreen({ x: xMin, y: 0 }, transform);
  const xAxisEnd = egoLocalToScreen({ x: xMax, y: 0 }, transform);
  graphics.moveTo(finiteOr(xAxisStart.x, 0), finiteOr(xAxisStart.y, 0));
  graphics.lineTo(finiteOr(xAxisEnd.x, 0), finiteOr(xAxisEnd.y, 0));
  graphics.stroke({ color: 0x8792a2, width: 2, alpha: 0.8 });
}

function drawPlatoonObjects(
  graphics: Graphics,
  labels: Container,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
  futureSnapshotMode: boolean,
  predictionTimeSec: number,
): void {
  const futureEgoPose = futureSnapshotMode
    ? egoPredictionPose(frame, predictionTimeSec)
    : null;
  const egoCenter = futureEgoPose ?? egoCenterForView(transform);
  (frame.platoon_objects ?? []).forEach((object) => {
    if (!object.valid) {
      return;
    }
    const currentCenter = { x: finiteOr(object.x, 0), y: finiteOr(object.y, 0) };
    const ownPrediction = futureSnapshotMode
      ? bestPlatoonObjectPredictionPose(object, predictionTimeSec)
      : null;
    const objectId = Number.parseInt(object.id, 10);
    const fallbackPrediction =
      ownPrediction == null && futureSnapshotMode && Number.isFinite(objectId)
        ? frame.prediction_obstacles.find((obstacle) => obstacle.id === objectId) ?? null
        : null;
    const futurePrediction =
      ownPrediction ??
      (fallbackPrediction == null
        ? null
        : bestObstaclePredictionPose(
            fallbackPrediction,
            predictionTimeSec,
            predictionHorizonSec(frame),
            useKinematicTrajectoryForCollision(frame),
          ));
    const displayPose = futurePrediction?.pose ?? null;
    const objectCenter = displayPose ?? currentCenter;
    const objectStyle = platoonObjectColor(frame, object.id);
    const objectColor = objectStyle.stroke;
    const currentTractorPolygon =
      (object.tractor_polygon ?? []).length >= 3
        ? object.tractor_polygon ?? []
        : object.polygon;
    const currentTrailerPolygon = object.trailer_polygon ?? [];
    const sourceHeading = finiteOr(object.heading, 0);
    const tractorPolygon =
      displayPose != null && currentTractorPolygon.length >= 3
        ? transformPolygonBetweenPoses(
            currentTractorPolygon,
            currentCenter,
            sourceHeading,
            displayPose,
          )
        : currentTractorPolygon;
    const trailerPolygon =
      displayPose != null && currentTrailerPolygon.length >= 3
        ? transformPolygonBetweenPoses(
            currentTrailerPolygon,
            currentCenter,
            sourceHeading,
            displayPose,
          )
        : currentTrailerPolygon;
    const hitchPoint =
      displayPose != null && object.hitch_point != null && isFinitePoint(object.hitch_point)
        ? transformPolygonBetweenPoses(
            [object.hitch_point],
            currentCenter,
            sourceHeading,
            displayPose,
          )[0]
        : object.hitch_point;
    if (object.trailer_valid === true && trailerPolygon.length >= 3) {
      drawPolygon(
        graphics,
        trailerPolygon,
        transform,
        trailerFillColor,
        trailerStrokeColor,
        trailerFillAlpha,
        objectStyle.width,
      );
      if (hitchPoint != null && isFinitePoint(hitchPoint)) {
        const trailerFrontCenter = {
          x: (finiteOr(trailerPolygon[0]?.x, 0) +
              finiteOr(trailerPolygon[1]?.x, 0)) * 0.5,
          y: (finiteOr(trailerPolygon[0]?.y, 0) +
              finiteOr(trailerPolygon[1]?.y, 0)) * 0.5,
        };
        drawPolyline(
          graphics,
          [hitchPoint, trailerFrontCenter],
          transform,
          trailerStrokeColor,
          Math.max(1.5, objectStyle.width),
          0.9,
        );
        drawDot(graphics, hitchPoint, transform, trailerStrokeColor, 3);
      }
    }
    if (tractorPolygon.length >= 2) {
      drawPolygon(
        graphics,
        tractorPolygon,
        transform,
        objectStyle.fill,
        objectStyle.stroke,
        objectStyle.alpha,
        objectStyle.width,
      );
    } else if (displayPose != null) {
      const extents = platoonObjectHalfExtents(object);
      drawPolygon(
        graphics,
        buildFootprint(displayPose, extents.halfLength, extents.halfWidth),
        transform,
        objectStyle.fill,
        objectStyle.stroke,
        objectStyle.alpha,
        objectStyle.width,
      );
    } else {
      const screen = toScreen(objectCenter, transform);
      graphics.circle(finiteOr(screen.x, 0), finiteOr(screen.y, 0), 8);
      graphics.fill({ color: objectStyle.fill, alpha: objectStyle.alpha });
      graphics.stroke({ color: objectStyle.stroke, width: objectStyle.width, alpha: 0.95 });
    }

    const predictionTrajectory = bestPlatoonObjectPredictionTrajectory(object);
    if (predictionTrajectory.length >= 2) {
      drawTrajectoryDots(
        graphics,
        predictionTrajectory,
        transform,
        objectStyle.stroke,
        2.2,
        0.7,
      );
    }

    drawDot(graphics, objectCenter, transform, objectColor, 4);

    const geometricDistance = Math.hypot(
      finiteOr(objectCenter.x, 0) - finiteOr(egoCenter.x, 0),
      finiteOr(objectCenter.y, 0) - finiteOr(egoCenter.y, 0),
    );
    const distance = futureSnapshotMode
      ? geometricDistance
      : frame.platoon?.inter_distance_m ?? geometricDistance;
    const midPoint = {
      x: (finiteOr(egoCenter.x, 0) + finiteOr(objectCenter.x, 0)) * 0.5,
      y: (finiteOr(egoCenter.y, 0) + finiteOr(objectCenter.y, 0)) * 0.5,
    };
    addLabel(
      labels,
      [
        `gap=${formatMetric(distance, 1, "m")}`,
        `THW=${formatMetric(frame.platoon?.thw_sec, 1, "s")}`,
      ]
        .filter(Boolean)
        .join("  "),
      midPoint,
      transform,
      objectColor,
      8,
      -10,
    );

    const roleLabel = object.role === "TARGET_LEAD" ? "LEAD" : object.role || "TARGET";
    addLabel(
      labels,
      object.acceleration_mps2 == null
        ? roleLabel
        : `${roleLabel}  a=${formatMetric(object.acceleration_mps2, 2, "m/s²")}`,
      objectCenter,
      transform,
      objectColor,
      10,
      -20,
    );
  });
}

function candidateIdForDraw(candidate: LateralEscapeSideDebug): string {
  return (
    candidate.candidate_id ??
    `${candidate.direction ?? "CAND"}:${formatMetric(candidate.lateral_shift_m, 2, "m")}`
  );
}

function lateralEscapeCandidatesForDraw(
  frame: SafetyGuardianDebugFrame,
): LateralEscapeSideDebug[] {
  const lateralEscape = frame.lateral_escape;
  const candidates = lateralEscape?.candidates ?? [];
  if (candidates.length > 0) {
    return candidates;
  }
  return [lateralEscape?.left, lateralEscape?.right].filter(
    (candidate): candidate is LateralEscapeSideDebug => candidate != null,
  );
}

function normalizedActionType(action: string | null | undefined): string {
  return String(action ?? "").toUpperCase();
}

function selectedSteeringActionType(frame: SafetyGuardianDebugFrame): string {
  return frame.action.decelerate_isvalid && frame.action.steering_isvalid
    ? "BRAKE_AND_STEER"
    : "";
}

function actionColor(actionType: string): number {
  switch (normalizedActionType(actionType)) {
    case "BRAKE":
      return 0xdc2626;
    case "STEER":
      return 0x2563eb;
    case "BRAKE_AND_STEER":
      return 0x7c3aed;
    default:
      return 0x0f766e;
  }
}

function actionLabel(actionType: string): string {
  switch (normalizedActionType(actionType)) {
    case "BRAKE":
      return "BRAKE";
    case "STEER":
      return "STEER";
    case "BRAKE_AND_STEER":
      return "BRAKE+STEER";
    default:
      return normalizedActionType(actionType) || "ACTION";
  }
}

function drawLateralEscape(
  graphics: Graphics,
  labels: Container,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
  predictionTimeSec: number,
  isPlaying: boolean,
  selectedCandidateId: string | null | undefined,
): void {
  const lateralEscape = frame.lateral_escape;
  if (lateralEscape == null || lateralEscape.evaluated !== true) {
    return;
  }
  const candidates = lateralEscapeCandidatesForDraw(frame);
  const selectedSteerAction = selectedSteeringActionType(frame);
  const activeCandidate =
    candidates.find((candidate) => candidateIdForDraw(candidate) === selectedCandidateId) ??
    candidates.find((candidate) => candidate.selected === true) ??
    candidates.find((candidate) => candidate.valid === true) ??
    null;
  const egoCenter = egoCenterForView(transform);
  const heading = finiteOr(frame.ego.heading, 0);
  const forward = { x: Math.cos(heading), y: Math.sin(heading) };
  const leftNormal = { x: -Math.sin(heading), y: Math.cos(heading) };
  const arrowBase = {
    x: finiteOr(egoCenter.x, 0) + forward.x * 3.4,
    y: finiteOr(egoCenter.y, 0) + forward.y * 3.4,
  };
  candidates.forEach((candidate) => {
    const valid = candidate.valid === true;
    const id = candidateIdForDraw(candidate);
    const direction = candidate.direction ?? "";
    const sign = direction === "RIGHT" ? -1 : 1;
    const isActive = activeCandidate != null && id === candidateIdForDraw(activeCandidate);
    const isFinal = candidate.selected === true;
    const actionType =
      isFinal && selectedSteerAction !== ""
        ? selectedSteerAction
        : "STEER";
    const color = valid ? actionColor(actionType) : 0x94a3b8;
    const alpha = isFinal ? 0.94 : isActive ? 0.82 : valid ? 0.3 : 0.55;
    const width = isFinal ? 5.2 : isActive ? 3.2 : valid ? 1.35 : 2.0;
    const avoidancePath = (candidate.avoidance_path ?? []).map((point) => ({
      x: finiteOr(point.x, 0),
      y: finiteOr(point.y, 0),
    }));
    if (avoidancePath.length >= 2) {
      if (valid) {
        drawPolyline(graphics, avoidancePath, transform, color, width, alpha);
      } else {
        drawDashedPolyline(
          graphics,
          avoidancePath,
          transform,
          isActive ? 0xdc2626 : 0x94a3b8,
          width,
          alpha,
        );
      }
    }
    if (!isActive && !isFinal) {
      return;
    }
    const arrowLength = Math.max(0.8, finiteOr(candidate.lateral_shift_m, 0));
    const start = {
      x: arrowBase.x + leftNormal.x * sign * 0.8,
      y: arrowBase.y + leftNormal.y * sign * 0.8,
    };
    const end = {
      x: arrowBase.x + leftNormal.x * sign * arrowLength,
      y: arrowBase.y + leftNormal.y * sign * arrowLength,
    };
    drawArrow(graphics, start, end, transform, color, isActive ? 4.8 : 4);
    const isFollowed = id.startsWith("FOLLOWED:");
    const idBody = isFollowed ? id.slice("FOLLOWED:".length) : id;
    addLabel(
      labels,
      `${isFollowed ? "FOLLOWED" : isFinal ? "FINAL PLAN" : "ESC CAND"} ${idBody}`,
      end,
      transform,
      color,
      10,
      sign > 0 ? -18 : 18,
    );
  });
  if (
    activeCandidate != null &&
    !isPlaying &&
    predictionTimeSec > 0.0
  ) {
    const pose = interpolateTimedPose(
      activeCandidate.avoidance_path ?? [],
      predictionTimeSec,
      finiteOr(frame.ego.speed_mps, 0),
    );
    if (pose != null) {
      drawPolygon(
        graphics,
        buildFootprint(pose, 2.4, 1.3),
        transform,
        0x2563eb,
        0x1d4ed8,
        0.18,
        2.2,
      );
      drawDot(graphics, pose, transform, 0x1d4ed8, 4);
      addLabel(
        labels,
        `escape +${predictionTimeSec.toFixed(1)}s`,
        pose,
        transform,
        0x1d4ed8,
        10,
        -24,
      );
    }
  }
}

function drawRiskTriggers(
  graphics: Graphics,
  labels: Container,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
): void {
  (frame.risk_triggers ?? []).forEach((trigger) => {
    if (isOccCollisionSource(trigger.source)) {
      return;
    }
    const point = { x: trigger.x, y: trigger.y };
    if (!isFinitePoint(point)) {
      return;
    }
    const color = triggerColor(String(trigger.severity));
    drawRiskHalo(graphics, point, transform, color, 13);
    drawCross(graphics, point, transform, color, 6);
    const labelParts = [
      severityShort(String(trigger.severity)),
      String(trigger.target_id ?? "").trim(),
    ].filter((part) => part.length > 0);
    const label = labelParts.join(" ");
    if (label !== "") {
      addLabel(labels, label, point, transform, color, 8, -18);
    }
  });
}

function drawCollisionEvents(
  graphics: Graphics,
  labels: Container,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
): void {
  (frame.collision_events ?? []).forEach((event) => {
    if (event.valid === false) {
      return;
    }
    const contactPoint: Point2D = {
      x: event.contact_x ?? null,
      y: event.contact_y ?? null,
    };
    if (event.contact_valid === false || !isFinitePoint(contactPoint)) {
      return;
    }
    const source = String(event.source ?? "");
    const color =
      source === "OCC_COLLISION"
        ? occTriggerColor(event.trigger_type)
        : colorToNumber(severityColor(normalizeSeverity(event.severity)));
    const pathSegment = trajectorySegmentForSRange(
      egoPredictionPath(frame),
      event.path_s_begin,
      event.path_s_end,
    );
    if (pathSegment.length >= 2) {
      drawPolyline(graphics, pathSegment, transform, color, 8, 0.5);
      drawPolyline(graphics, pathSegment, transform, color, 3.5, 0.95);
    }
    drawRiskHalo(graphics, contactPoint, transform, color, 16);
    drawDot(graphics, contactPoint, transform, color, 4);
    const risk = severityShort(String(event.severity));
    const label =
      source === "OCC_COLLISION"
        ? `${risk} ${occTriggerShort(event.trigger_type)}`
        : event.overlap === true
          ? `${risk} COLL ${
              finiteOr(collisionEventTtcSec(event), 0) <= 0.05
                ? "NOW"
                : `+${formatMetric(collisionEventTtcSec(event), 1, "s")}`
            }`
          : `${risk} NEAR distance=${formatMetric(event.risk_distance_m, 1, "m")}`;
    addLabel(labels, label, contactPoint, transform, color, 10, -12);
  });
}

function drawMeasurement(
  graphics: Graphics,
  labels: Container,
  measurement: MeasurementState,
  transform: ViewTransform,
): void {
  clearLayer(graphics);
  measurement.segments.forEach((segment, index) => {
    drawPolyline(
      graphics,
      [segment.start, segment.end],
      transform,
      0x111827,
      2.4,
      0.95,
    );
    drawDot(graphics, segment.start, transform, 0x111827, 5);
    drawDot(graphics, segment.end, transform, 0x111827, 5);
    const distanceM = Math.hypot(
      segment.end.x - segment.start.x,
      segment.end.y - segment.start.y,
    );
    const midpoint = {
      x: (segment.start.x + segment.end.x) * 0.5,
      y: (segment.start.y + segment.end.y) * 0.5,
    };
    addLabel(
      labels,
      `#${index + 1} ${distanceM.toFixed(2)} m`,
      midpoint,
      transform,
      0x111827,
      11,
      -18,
    );
  });

  if (measurement.start == null) {
    return;
  }
  drawDot(graphics, measurement.start, transform, 0x111827, 5);
  const end = measurement.preview;
  if (end == null) {
    addLabel(
      labels,
      "measure start",
      measurement.start,
      transform,
      0x111827,
      9,
      -20,
    );
    return;
  }
  drawPolyline(
    graphics,
    [measurement.start, end],
    transform,
    0x111827,
    2.2,
    0.75,
  );
  drawDot(graphics, end, transform, 0x64748b, 4.5);
  const distanceM = Math.hypot(
    end.x - measurement.start.x,
    end.y - measurement.start.y,
  );
  const midpoint = {
    x: (measurement.start.x + end.x) * 0.5,
    y: (measurement.start.y + end.y) * 0.5,
  };
  addLabel(
    labels,
    `${distanceM.toFixed(2)} m`,
    midpoint,
    transform,
    0x334155,
    11,
    -18,
  );
}

function measurementReadout(measurement: MeasurementState): string {
  const completed = measurement.segments.length;
  if (measurement.start != null) {
    const end = measurement.preview;
    if (end == null) {
      return completed > 0 ? `${completed} lines · pick end` : "pick end";
    }
    const live = Math.hypot(
      end.x - measurement.start.x,
      end.y - measurement.start.y,
    );
    return completed > 0
      ? `${completed} lines · ${live.toFixed(2)} m`
      : `${live.toFixed(2)} m`;
  }
  if (completed === 0) {
    return "measure";
  }
  const totalM = measurement.segments.reduce(
    (sum, segment) =>
      sum +
      Math.hypot(
        segment.end.x - segment.start.x,
        segment.end.y - segment.start.y,
      ),
    0,
  );
  return `${completed} lines · Σ ${totalM.toFixed(2)} m`;
}

function hasMeasurementGeometry(measurement: MeasurementState): boolean {
  return measurement.segments.length > 0 || measurement.start != null;
}

function isOccCollisionSource(source: unknown): boolean {
  const value = String(source ?? "");
  return value === "OCC" || value === "OCC_COLLISION";
}

function hasOccCollisionEvent(frame: SafetyGuardianDebugFrame): boolean {
  return (frame.collision_events ?? []).some(
    (event) => event.valid !== false && isOccCollisionSource(event.source),
  );
}

function buildTransform(
  app: Application,
  frame: SafetyGuardianDebugFrame | null,
  viewState: EgoViewState,
): ViewTransform {
  const width = app.renderer.width;
  const height = app.renderer.height;
  const egoX = finiteOr(frame?.ego.x, 0);
  const egoY = finiteOr(frame?.ego.y, 0);
  const egoHeading = finiteOr(frame?.ego.heading, 0);
  const baseScale = Math.max(5, Math.min(width, height) / 90) * defaultZoomScale;
  const zoom = clamp(viewState.zoom, minZoom, maxZoom);
  return {
    originX: width * 0.22,
    originY: height * 0.55,
    baseScale,
    scale: baseScale * zoom,
    centerX: viewState.followEgo ? 0 : viewState.centerX,
    centerY: viewState.followEgo ? 0 : viewState.centerY,
    egoX,
    egoY,
    egoHeading,
  };
}

const DIRECTIONAL_COLLISION_ALARM_LON_STRIP_M = 2.0;
const DIRECTIONAL_COLLISION_ALARM_LAT_STRIP_M = 0.6;
const DIRECTIONAL_COLLISION_ALARM_FILL = 0xd93025;
const DIRECTIONAL_COLLISION_ALARM_STROKE = 0x8b1510;
const DIRECTIONAL_COLLISION_ALARM_FILL_ALPHA = 0.45;

type DirectionalCollisionAlarmSide = "front" | "left" | "right" | "rear";

function localAxisAlignedBounds(
  polygons: Point2D[][],
  transform: ViewTransform,
): { minX: number; maxX: number; minY: number; maxY: number } | null {
  let minX = Number.POSITIVE_INFINITY;
  let maxX = Number.NEGATIVE_INFINITY;
  let minY = Number.POSITIVE_INFINITY;
  let maxY = Number.NEGATIVE_INFINITY;
  let hasPoint = false;
  polygons.forEach((polygon) => {
    validPoints(polygon).forEach((point) => {
      const local = worldToEgoLocal(point, transform);
      minX = Math.min(minX, local.x);
      maxX = Math.max(maxX, local.x);
      minY = Math.min(minY, local.y);
      maxY = Math.max(maxY, local.y);
      hasPoint = true;
    });
  });
  if (!hasPoint || !(minX < maxX) || !(minY < maxY)) {
    return null;
  }
  return { minX, maxX, minY, maxY };
}

function localRectToWorldPolygon(
  minX: number,
  maxX: number,
  minY: number,
  maxY: number,
  transform: ViewTransform,
): Point2D[] {
  return [
    egoLocalToWorld({ x: maxX, y: maxY }, transform),
    egoLocalToWorld({ x: maxX, y: minY }, transform),
    egoLocalToWorld({ x: minX, y: minY }, transform),
    egoLocalToWorld({ x: minX, y: maxY }, transform),
  ];
}

function directionalCollisionAlarmStripPolygon(
  side: DirectionalCollisionAlarmSide,
  bounds: { minX: number; maxX: number; minY: number; maxY: number },
  stripM: number,
  transform: ViewTransform,
): Point2D[] {
  switch (side) {
    case "front":
      return localRectToWorldPolygon(
        bounds.maxX,
        bounds.maxX + stripM,
        bounds.minY,
        bounds.maxY,
        transform,
      );
    case "rear":
      return localRectToWorldPolygon(
        bounds.minX - stripM,
        bounds.minX,
        bounds.minY,
        bounds.maxY,
        transform,
      );
    case "left":
      return localRectToWorldPolygon(
        bounds.minX,
        bounds.maxX,
        bounds.maxY,
        bounds.maxY + stripM,
        transform,
      );
    case "right":
      return localRectToWorldPolygon(
        bounds.minX,
        bounds.maxX,
        bounds.minY - stripM,
        bounds.minY,
        transform,
      );
    default:
      return [];
  }
}

/** Red strips on ego front/left/right/rear when directional warn lamps are active. */
function drawDirectionalCollisionAlarmIndicators(
  graphics: Graphics,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
  tractorPolygon: Point2D[],
  trailerPolygon: Point2D[],
  trailerValid: boolean,
): void {
  const alarms = frame.safety_codriver?.alarms;
  if (alarms == null) {
    return;
  }
  const activeSides: DirectionalCollisionAlarmSide[] = [];
  if (alarms.front_warn === true) {
    activeSides.push("front");
  }
  if (alarms.left_warn === true) {
    activeSides.push("left");
  }
  if (alarms.right_warn === true) {
    activeSides.push("right");
  }
  if (alarms.rear_warn === true) {
    activeSides.push("rear");
  }
  if (activeSides.length === 0) {
    return;
  }
  const polygons = [tractorPolygon];
  if (trailerValid && trailerPolygon.length >= 3) {
    polygons.push(trailerPolygon);
  }
  const bounds = localAxisAlignedBounds(polygons, transform);
  if (bounds == null) {
    return;
  }
  activeSides.forEach((side) => {
    const stripM =
      side === "front" || side === "rear"
        ? DIRECTIONAL_COLLISION_ALARM_LON_STRIP_M
        : DIRECTIONAL_COLLISION_ALARM_LAT_STRIP_M;
    drawPolygon(
      graphics,
      directionalCollisionAlarmStripPolygon(side, bounds, stripM, transform),
      transform,
      DIRECTIONAL_COLLISION_ALARM_FILL,
      DIRECTIONAL_COLLISION_ALARM_STROKE,
      DIRECTIONAL_COLLISION_ALARM_FILL_ALPHA,
      2,
    );
  });
}

function drawEgoRegionMap(
  graphics: Graphics,
  frame: SafetyGuardianDebugFrame,
  transform: ViewTransform,
  visibility: LayerVisibility["egoRegionMap"],
): void {
  if (!visibility.enabled || frame.ego_region_map?.valid !== true) {
    return;
  }
  for (const polygon of frame.ego_region_map.polygons ?? []) {
    const regionName = String(polygon.name ?? "");
    if (!isKnownEgoRegionName(regionName) || visibility.regions[regionName] !== true) {
      continue;
    }
    const isMirror = regionName === "mirror_polygon";
    drawPolygon(
      graphics,
      polygon.points ?? [],
      transform,
      isMirror ? 0xff3300 : EGO_REGION_FILL_COLOR,
      isMirror ? 0xaa1100 : EGO_REGION_STROKE_COLOR,
      isMirror ? 0.45 : EGO_REGION_FILL_ALPHA,
      EGO_REGION_STROKE_WIDTH,
    );
  }
}

function isSelectedPredictionSource(
  frame: SafetyGuardianDebugFrame,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): boolean {
  if (obstacle.collision_prediction_source) {
    return obstacle.collision_prediction_source === "prediction";
  }
  return !obstacleUsesKinematicPrediction(frame, obstacle);
}

function isSelectedKinematicSource(
  frame: SafetyGuardianDebugFrame,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): boolean {
  return obstacleUsesKinematicPrediction(frame, obstacle);
}

function isSelectedHistoryFitSource(
  frame: SafetyGuardianDebugFrame,
  obstacle: SafetyGuardianDebugFrame["prediction_obstacles"][number],
): boolean {
  if (obstacle.collision_prediction_source) {
    return obstacle.collision_prediction_source.startsWith("history_");
  }
  const fit = obstacle.frenet_fit;
  const frenet = fit?.valid === true && fit.mode === "FRENET";
  return (
    !frenet &&
    obstacle.direction_source === "fitted" &&
    obstacleUsesKinematicPrediction(frame, obstacle)
  );
}

function drawFrame(
  app: Application,
  layers: PixiLayers,
  frame: SafetyGuardianDebugFrame | null,
  isPlaying: boolean,
  visibility: LayerVisibility,
  viewState: EgoViewState,
  predictionTimeSec: number,
  selectedLateralEscapeCandidateId: string | null | undefined,
  timeDomainHorizonSec = DEFAULT_TIME_DOMAIN_SEC,
  takeoverPathOverlay: Array<{ x: number; y: number }> | null = null,
  kinematicPredictOverlay: Array<{ x: number; y: number }> | null = null,
): void {
  clearLayer(layers.grid);
  clearLayer(layers.lane);
  clearLayer(layers.refLines);
  clearLayer(layers.lateralEscape);
  clearLayer(layers.platoon);
  clearLayer(layers.freespace);
  clearLayer(layers.planning);
  clearLayer(layers.yawRatePredictedTrajectory);
  clearLayer(layers.egoLaneCenterlineTrajectory);
  clearLayer(layers.egoHistoryPath);
  clearLayer(layers.leadHistoryPath);
  clearLayer(layers.egoPredictedTrajectory);
  clearLayer(layers.egoPredictedTrajectorySamples);
  clearLayer(layers.coarseEnvelope);
  clearLayer(layers.egoRegionMap);
  clearLayer(layers.occInner);
  clearLayer(layers.occObstacle);
  clearLayer(layers.occTarget);
  clearLayer(layers.occStatic);
  clearLayer(layers.occDynamic);
  clearLayer(layers.prediction);
  clearLayer(layers.predictionStep);
  clearLayer(layers.evidence);
  clearLayer(layers.ego);
  clearLayer(layers.measure);
  clearLayer(layers.takeoverPath);
  clearLayer(layers.kinematicPredict);
  clearLabels(layers.labels);
  const width = app.renderer.width;
  const height = app.renderer.height;
  const transform = buildTransform(app, frame, viewState);

  if (visibility.grid) {
    drawGrid(layers.grid, width, height, transform);
  }
  if (frame == null) {
    return;
  }
  const futureSnapshotMode = !isPlaying && predictionTimeSec > 0.0;

  if (visibility.lane || visibility.refLines) {
    (frame.lane_lines ?? []).forEach((laneLine) => {
      if (isReferenceOverlap(laneLine)) {
        return;
      }
      const isRefLine = isPncRefLaneLine(laneLine);
      if (isRefLine && !visibility.refLines) {
        return;
      }
      if (!isRefLine && !visibility.lane) {
        return;
      }
      drawLaneLineGraphic(
        isRefLine ? layers.refLines : layers.lane,
        laneLine,
        transform,
      );
      if (!isRefLine && visibility.lane) {
        (laneLine.lane_topology ?? []).forEach((topology, index) => {
          const label = laneTopologyLabel(topology);
          if (label == null) {
            return;
          }
          const anchor = laneLinePointAtDistance(
            normalizedLanePoints(laneLine.points),
            (topology.start_s + topology.end_s) * 0.5,
          );
          if (anchor == null) {
            return;
          }
          const topologySl = laneTopologySlCoordinates(laneLine, topology, {
            x: frame.ego.x,
            y: frame.ego.y,
          });
          const range =
            "start{" +
            formatSlCoordinate(topologySl?.start ?? null) +
            "} end{" +
            formatSlCoordinate(topologySl?.end ?? null) +
            "}";
          addLabel(
            layers.labels,
            label.text + " " + range,
            anchor,
            transform,
            label.color,
            8,
            -22 - index * 16,
          );
        });
      }
    });
  }

  if (visibility.freespace) {
    drawFreeSpace(layers.freespace, frame, transform);
  }

  if (visibility.planning) {
    drawPolyline(
      layers.planning,
      frame.planning_trajectory.map((point) => ({
        x: finiteOr(point.x, 0),
        y: finiteOr(point.y, 0),
      })),
      transform,
      0x1f6feb,
      4,
      0.95,
    );
    if (hasControlAdjustedTrajectory(frame)) {
      drawPolyline(
        layers.planning,
        (frame.control_adjusted_planning_trajectory ?? []).map((point) => ({
          x: finiteOr(point.x, 0),
          y: finiteOr(point.y, 0),
        })),
        transform,
        0x06b6d4,
        2.2,
        0.9,
      );
    }
  }

  if (
    visibility.yawRatePredictedTrajectory.enabled &&
    frame.yaw_rate_predicted_trajectory?.valid === true
  ) {
    const yawTrajectory = frame.yaw_rate_predicted_trajectory;
    const yawSamples = yawTrajectory.points ?? [];
    if (visibility.yawRatePredictedTrajectory.occupancyBox) {
      const horizonSec = finiteOr(
        yawTrajectory.horizon_sec,
        yawSamples[yawSamples.length - 1]?.relative_time ?? 0,
      );
      const stride =
        isPlaying && yawSamples.length > 60
          ? Math.ceil(yawSamples.length / 60)
          : 1;
      yawSamples.forEach((sample, index) => {
        if (index % stride !== 0) {
          return;
        }
        const timeSec = finiteOr(sample.relative_time, 0);
        const fade =
          horizonSec > 0 ? 1 - Math.min(1, timeSec / horizonSec) * 0.55 : 0.45;
        const alpha = 0.08 + fade * 0.12;
        if ((sample.tractor_polygon?.length ?? 0) >= 3) {
          drawPolygon(
            layers.yawRatePredictedTrajectory,
            sample.tractor_polygon ?? [],
            transform,
            yawRateTrajectoryColor,
            yawRateTrajectoryColor,
            alpha,
            1.2,
          );
        }
        if (sample.trailer_valid && (sample.trailer_polygon?.length ?? 0) >= 3) {
          drawPolygon(
            layers.yawRatePredictedTrajectory,
            sample.trailer_polygon ?? [],
            transform,
            0xa78bfa,
            0xa78bfa,
            alpha * 0.9,
            1.0,
          );
        }
      });
    }
    const yawPoints = yawSamples.map((point) => ({
      x: finiteOr(point.x, 0),
      y: finiteOr(point.y, 0),
    }));
    drawDashedPolyline(
      layers.yawRatePredictedTrajectory,
      yawPoints,
      transform,
      0xffffff,
      8,
      1,
      18,
      10,
    );
    drawDashedPolyline(
      layers.yawRatePredictedTrajectory,
      yawPoints,
      transform,
      yawRateTrajectoryColor,
      4.5,
      1,
      18,
      10,
    );
  }

  if (
    visibility.yawRatePredictedTrajectory.enabled &&
    visibility.yawRatePredictedTrajectory.constOccupancyBox === true &&
    frame.yaw_rate_const_predicted_trajectory?.valid === true
  ) {
    const constTrajectory = frame.yaw_rate_const_predicted_trajectory;
    const constSamples = constTrajectory.points ?? [];
    const horizonSec = finiteOr(
      constTrajectory.horizon_sec,
      constSamples[constSamples.length - 1]?.relative_time ?? 0,
    );
    const stride =
      isPlaying && constSamples.length > 60
        ? Math.ceil(constSamples.length / 60)
        : 1;
    constSamples.forEach((sample, index) => {
      if (index % stride !== 0) {
        return;
      }
      const timeSec = finiteOr(sample.relative_time, 0);
      const fade =
        horizonSec > 0 ? 1 - Math.min(1, timeSec / horizonSec) * 0.55 : 0.45;
      const alpha = 0.08 + fade * 0.12;
      if ((sample.tractor_polygon?.length ?? 0) >= 3) {
        drawPolygon(
          layers.yawRatePredictedTrajectory,
          sample.tractor_polygon ?? [],
          transform,
          yawRateConstOccupancyColor,
          yawRateConstOccupancyColor,
          alpha,
          1.2,
        );
      }
      if (sample.trailer_valid && (sample.trailer_polygon?.length ?? 0) >= 3) {
        drawPolygon(
          layers.yawRatePredictedTrajectory,
          sample.trailer_polygon ?? [],
          transform,
          0xc8cdd6,
          0xc8cdd6,
          alpha * 0.9,
          1.0,
        );
      }
    });
  }

  if (
    visibility.egoLaneCenterlineTrajectory &&
    frame.ego_lane_centerline_trajectory?.valid === true
  ) {
    const centerlinePoints = (
      frame.ego_lane_centerline_trajectory.points ?? []
    ).map((point) => ({ x: finiteOr(point.x, 0), y: finiteOr(point.y, 0) }));
    drawPolyline(
      layers.egoLaneCenterlineTrajectory,
      centerlinePoints,
      transform,
      0x111827,
      8,
      1,
    );
    drawPolyline(
      layers.egoLaneCenterlineTrajectory,
      centerlinePoints,
      transform,
      egoLaneCenterlineTrajectoryColor,
      4.5,
      1,
    );
  }

  const egoWorldPose = resolveEgoWorldPoseFromDebugFrame(frame);

  if (visibility.egoHistoryPath) {
    const historyPoints = historyPointsToEgoView(
      frame.ego_history_path?.points,
      egoWorldPose,
    );
    if (historyPoints.length >= 2) {
      drawPolyline(
        layers.egoHistoryPath,
        historyPoints,
        transform,
        0x9ca3af,
        2.2,
        0.75,
      );
    }
    historyPoints.forEach((point) => {
      drawDot(layers.egoHistoryPath, point, transform, 0x9ca3af, 3.5);
    });
  }

  if (takeoverPathOverlay != null && takeoverPathOverlay.length >= 1) {
    const pathPoints = takeoverPathOverlay.map((point) => ({
      x: finiteOr(point.x, 0),
      y: finiteOr(point.y, 0),
    }));
    if (pathPoints.length >= 2) {
      drawPolyline(
        layers.takeoverPath,
        pathPoints,
        transform,
        0xdc2626,
        7,
        0.98,
      );
    }
    pathPoints.forEach((point, index) => {
      const isEndpoint = index === 0 || index === pathPoints.length - 1;
      drawDot(
        layers.takeoverPath,
        point,
        transform,
        0xdc2626,
        isEndpoint ? 8.5 : 6.5,
      );
    });
  }

  if (kinematicPredictOverlay != null && kinematicPredictOverlay.length >= 1) {
    kinematicPredictOverlay.forEach((point, index) => {
      const isEndpoint =
        index === 0 || index === kinematicPredictOverlay.length - 1;
      drawDot(
        layers.kinematicPredict,
        { x: finiteOr(point.x, 0), y: finiteOr(point.y, 0) },
        transform,
        0xeab308,
        isEndpoint ? 10 : 8.5,
      );
    });
  }

  if (visibility.leadHistoryPath) {
    const historyPoints = historyPointsToEgoView(
      frame.lead_history_path?.points,
      egoWorldPose,
    );
    if (historyPoints.length >= 2) {
      drawPolyline(
        layers.leadHistoryPath,
        historyPoints,
        transform,
        0xef4444,
        2.2,
        0.75,
      );
    }
    historyPoints.forEach((point) => {
      drawDot(layers.leadHistoryPath, point, transform, 0xef4444, 3.5);
    });
  }

  if (visibility.leadHistoryPath || visibility.refLines) {
    const rssDistanceM = frontCollisionRssDistanceM(frame);
    const rssMarker =
      rssDistanceM == null
        ? null
        : resolveRssMarker(frame, egoWorldPose, rssDistanceM);
    if (rssDistanceM != null && rssMarker != null) {
      const rssLayer = visibility.leadHistoryPath
        ? layers.leadHistoryPath
        : layers.refLines;
      drawPolygon(
        rssLayer,
        rssMarkerPolygon(rssMarker.pose),
        transform,
        kRssMarkerFill,
        kRssMarkerStroke,
        0.9,
        1,
      );
      addLabel(
        layers.labels,
        `d_rss ${rssDistanceM.toFixed(1)}m`,
        rssMarker.pose,
        transform,
        kRssMarkerFill,
        8,
        -16,
      );
    }
  }

  if (visibility.egoPredictedTrajectory.enabled) {
    const predictedPoints = egoPredictionTrajectory(frame);
    if (predictedPoints.length >= 2) {
      drawPolyline(
        layers.egoPredictedTrajectory,
        predictedPoints.map((point) => ({
          x: finiteOr(point.x, 0),
          y: finiteOr(point.y, 0),
        })),
        transform,
        0x22c55e,
        14,
        0.28,
      );
    }

    if (visibility.egoPredictedTrajectory.occupancyBox) {
      const trajectorySamples =
        frame.ego_predicted_trajectory?.trajectory_samples ?? [];
      const horizonSec = finiteOr(
        frame.ego_predicted_trajectory?.horizon_sec,
        trajectorySamples[trajectorySamples.length - 1]?.relative_time ?? 0,
      );
      const trajectoryStride =
        isPlaying && trajectorySamples.length > 60
          ? Math.ceil(trajectorySamples.length / 60)
          : 1;
      trajectorySamples.forEach((sample, index) => {
        if (index % trajectoryStride !== 0) {
          return;
        }
        const timeSec = finiteOr(sample.relative_time, 0);
        const fade =
          horizonSec > 0 ? 1 - Math.min(1, timeSec / horizonSec) * 0.55 : 0.45;
        const tractorAlpha = 0.08 + fade * 0.12;
        if ((sample.tractor_polygon?.length ?? 0) >= 3) {
          drawPolygon(
            layers.egoPredictedTrajectorySamples,
            sample.tractor_polygon ?? [],
            transform,
            0x38bdf8,
            0x38bdf8,
            tractorAlpha,
            1.2,
          );
        }
        if (sample.trailer_valid && (sample.trailer_polygon?.length ?? 0) >= 3) {
          drawPolygon(
            layers.egoPredictedTrajectorySamples,
            sample.trailer_polygon ?? [],
            transform,
            0xa78bfa,
            0xa78bfa,
            tractorAlpha * 0.9,
            1.0,
          );
        }
      });
    }
  }

  if (visibility.coarseEnvelope.enabled) {
    drawCoarseEnvelopes(
      layers.coarseEnvelope,
      frame,
      transform,
      visibility.coarseEnvelope,
    );
  }

  frame.occ_polygons.forEach((polygon) => {
    const key = occSourceLayerKey(polygon.source);
    const shouldDraw =
      (key === "occInner" && visibility.occInner) ||
      (key === "occObstacle" && visibility.occObstacle) ||
      (key === "occTarget" && visibility.occTarget);
    if (!shouldDraw) {
      return;
    }
    const targetLayer =
      key === "occInner"
        ? layers.occInner
        : key === "occObstacle"
          ? layers.occObstacle
          : layers.occTarget;
    const occStyle = isVirtualSceneObject(polygon)
      ? virtualSceneStyle()
      : rawOccSourceStyle(polygon.source);
    const futurePolygon = futureSnapshotMode
      ? predictedOccPolygon(polygon, predictionTimeSec)
      : null;
    const displayPoints = futurePolygon ?? polygon.points;
    drawHatchedPolygon(
      targetLayer,
      displayPoints,
      transform,
      occStyle.fill,
      occStyle.stroke,
      occStyle.alpha,
      occStyle.width,
    );
    if (polygon.has_velocity === true) {
      const motionOrigin = centerOfPoints(polygon.points);
      if (motionOrigin != null) {
        drawConstantVelocityMotion(
          targetLayer,
          motionOrigin,
          finiteOr(polygon.vx, 0),
          finiteOr(polygon.vy, 0),
          transform,
          timeDomainHorizonSec,
        );
      }
    }
  });

  const drawClassifiedOccPolygons = (
    polygons: SafetyGuardianDebugFrame["occ_polygons"],
    kind: "static" | "dynamic",
    layer: Graphics,
  ) => {
    polygons.forEach((polygon, index) => {
      const isVirtual = isVirtualSceneObject(polygon);
      const occStyle = isVirtual ? virtualSceneStyle() : classifiedOccStyle(kind);
      const futurePolygon =
        futureSnapshotMode && kind === "dynamic"
          ? predictedOccPolygon(polygon, predictionTimeSec)
          : null;
      const displayPolygon = futurePolygon ?? polygon.points;
      drawHatchedPolygon(
        layer,
        displayPolygon,
        transform,
        occStyle.fill,
        occStyle.stroke,
        occStyle.alpha,
        occStyle.width,
      );
      const displayCenter = centerOfPoints(displayPolygon);
      const motionOrigin = centerOfPoints(polygon.points);
      if (
        motionOrigin != null &&
        kind === "dynamic" &&
        polygon.has_velocity === true
      ) {
        drawConstantVelocityMotion(
          layer,
          motionOrigin,
          finiteOr(polygon.vx, 0),
          finiteOr(polygon.vy, 0),
          transform,
          timeDomainHorizonSec,
        );
      }
      if (displayCenter != null && (isVirtual || kind === "dynamic")) {
        const idText =
          polygon.has_id && polygon.id != null
            ? String(polygon.id)
            : String(index);
        addLabel(
          layers.labels,
          isVirtual ? `虚拟 occ ${idText}` : `dynamic occ ${idText}`,
          displayCenter,
          transform,
          occStyle.stroke,
          8,
          -20,
        );
      }
    });
  };

  if (visibility.occStatic) {
    drawClassifiedOccPolygons(
      classifiedOccPolygons(frame, "static"),
      "static",
      layers.occStatic,
    );
  }
  if (visibility.occDynamic) {
    drawClassifiedOccPolygons(
      classifiedOccPolygons(frame, "dynamic"),
      "dynamic",
      layers.occDynamic,
    );
  }

  if (visibility.obstacleOverlays !== false) {
    frame.prediction_obstacles.forEach((obstacle) => {
      const fit = obstacle.frenet_fit;
      if (fit == null || fit.prediction.length < 2) return;
      const selected = isSelectedHistoryFitSource(frame, obstacle);
      if (visibility.historyFit !== true && !selected) {
        return;
      }
      const frenet = fit.valid && fit.mode === "FRENET";
      const color = 0xeab308;
      const points = fit.prediction.filter((p) =>
        isFinitePoint(p) && p.t <= timeDomainHorizonSec + 1e-6);
      drawTrajectoryDots(layers.prediction, points, transform, color, selected ? 4 : 2.5, 0.95);
      if (frenet) {
        const source = fit.reference_type === "REFERENCE_LINE_LANE" ? "车道" : "领航车";
        addLabel(layers.labels,
          `${obstacle.id} Frenet Fit · ${source} ${fit.reference_id}`,
          fit.prediction[0], transform, color, 8, 12);
      } else {
        addLabel(layers.labels, `${obstacle.id} XY Fit`,
          fit.prediction[0], transform, color, 8, 12);
      }
      if (fit.truncated && frenet && points.length > 0) {
        drawDot(layers.prediction, points[points.length - 1], transform, 0xef4444, 4);
      }
      if (futureSnapshotMode) {
        const next = fit.prediction.findIndex((p) => p.t >= predictionTimeSec);
        if (next < 0) return; // Never extend beyond the emitted trajectory.
        const b = fit.prediction[next];
        const a = fit.prediction[Math.max(0, next - 1)];
        const ratio = b.t > a.t ? (predictionTimeSec - a.t) / (b.t - a.t) : 0;
        const center = { x: finiteOr(a.x, 0) + ratio * (finiteOr(b.x, 0) - finiteOr(a.x, 0)),
          y: finiteOr(a.y, 0) + ratio * (finiteOr(b.y, 0) - finiteOr(a.y, 0)) };
        drawDot(layers.prediction, center, transform, color, 5);
      }
    });
    // Yaw-rate relief path: only cancels collisions of the fit above.
    frame.prediction_obstacles.forEach((obstacle) => {
      const fit = obstacle.yaw_rate_fit;
      if (fit == null || !fit.valid || fit.prediction.length < 2) return;
      const relieved = obstacle.collision_info?.yaw_rate_relieved === true;
      if (visibility.historyFit !== true && !relieved) return;
      const color = 0x22c55e;
      const points = fit.prediction.filter((p) =>
        isFinitePoint(p) && p.t <= timeDomainHorizonSec + 1e-6);
      drawTrajectoryDots(layers.prediction, points, transform, color, relieved ? 4 : 2.5, 0.95);
      addLabel(layers.labels,
        `${obstacle.id} YawRate ω=${(fit.yaw_rate_radps ?? 0).toFixed(2)}${relieved ? " 排除碰撞" : ""}`,
        fit.prediction[0], transform, color, 8, 26);
    });
  }
  if (visibility.prediction) {
    const snapshotHorizonSec = predictionHorizonSec(frame);
    frame.prediction_obstacles.forEach((obstacle) => {
      const obstacleStyle = predictionObstacleColor(frame, obstacle);
      const futurePrediction = futureSnapshotMode
        ? bestObstaclePredictionPose(
            obstacle,
            predictionTimeSec,
            snapshotHorizonSec,
            useKinematicTrajectoryForCollision(frame),
          )
        : null;
      const displayPose = futurePrediction?.pose ?? null;
      const hasValidDimensions = hasValidObstacleDimensions(obstacle);
      const halfLength = finiteOr(obstacle.length, 0) * 0.5;
      const halfWidth = finiteOr(obstacle.width, 0) * 0.5;
      const displayPolygon =
        displayPose != null && hasValidDimensions
          ? buildFootprint(displayPose, halfLength, halfWidth)
          : obstacle.polygon;
      const currentCenter = {
        x: finiteOr(obstacle.x, 0),
        y: finiteOr(obstacle.y, 0),
      };
      const displayCenter = displayPose ?? currentCenter;
      drawPolygon(
        layers.prediction,
        displayPolygon,
        transform,
        obstacleStyle.fill,
        obstacleStyle.stroke,
        obstacleStyle.alpha,
        obstacleStyle.width,
      );
      drawObstacleContour(
        layers.prediction,
        obstacleContourAtPose(obstacle, displayPose),
        transform,
        obstacleStyle.stroke,
      );
      const iconKind = obstacleIconKind(obstacle);
      if (iconKind != null) {
        drawObstacleTypeIconInBox(
          layers.prediction,
          displayCenter,
          displayPolygon,
          transform,
          iconKind,
          obstacleStyle.stroke,
        );
      }
      if (visibility.obstacleOverlays !== false) {
      const selectedKinematic = isSelectedKinematicSource(frame, obstacle);
      const selectedPrediction = isSelectedPredictionSource(frame, obstacle);
      const selectedFittedDirection =
        selectedKinematic && obstacle.direction_source === "fitted";
      // Native option or fitted gates failed → history referee → native|heading.
      const selectedRawDirection =
        selectedKinematic && isRawDirectionSource(obstacle.direction_source);
      const showNativeDiagnostic =
        visibility.obstacleNativeVelocity === true;
      const showKalman =
        visibility.obstacleKalmanVelocity === true ||
        (selectedKinematic && obstacle.direction_source === "kalman");
      const showPrediction =
        visibility.obstaclePrediction === true || selectedPrediction;
      const showHistory =
        visibility.obstacleHistory === true;
      // Selected raw direction first (the trajectory/arrow actually used).
      if (selectedRawDirection) {
        drawObstacleSelectedRawDirectionOverlay(
          layers.prediction,
          obstacle,
          currentCenter,
          transform,
          timeDomainHorizonSec,
        );
      }
      // Raw native diagnostic: always available via toggle; when heading won,
      // keep a thin cyan arrow so it can be compared with the emerald selected.
      if (
        showNativeDiagnostic &&
        !(selectedRawDirection && obstacle.direction_source === "native")
      ) {
        drawObstacleNativeVelocityOverlay(
          layers.prediction,
          obstacle,
          currentCenter,
          transform,
          timeDomainHorizonSec,
          2.0,
        );
      }
      drawObstacleFittedHistoryOverlay(
        layers.prediction,
        obstacle,
        currentCenter,
        transform,
        timeDomainHorizonSec,
        showHistory,
        selectedFittedDirection,
      );
      drawObstacleMotionOverlay(
        layers.prediction,
        obstacle,
        currentCenter,
        transform,
        timeDomainHorizonSec,
        showPrediction,
        showKalman,
        selectedKinematic,
        selectedPrediction,
      );
      }
      const predictionClass = String(obstacle.classification ?? "").replace(
        "_fallback",
        "",
      );
      const isVirtual = isVirtualSceneObject(obstacle);
      if (obstacle.is_oncoming_vehicle === true) {
        addLabel(
          layers.labels,
          "对向",
          displayCenter,
          transform,
          obstacleStyle.stroke,
          8,
          -36,
        );
      }
      if (isVirtual || (!isPlaying && predictionClass.length > 0)) {
        const labelParts = [
          isVirtual ? "虚拟" : "",
          predictionClass,
          String(obstacle.id),
        ].filter((part) => part.length > 0);
        addLabel(
          layers.labels,
          labelParts.join(" "),
          displayCenter,
          transform,
          obstacleStyle.stroke,
          8,
          -20,
        );
      }
    });
  }

  if (visibility.platoon) {
    drawPlatoonObjects(
      layers.platoon,
      layers.labels,
      frame,
      transform,
      futureSnapshotMode,
      predictionTimeSec,
    );
  }

  drawSearchSpacePassable(
    layers.lateralEscape,
    frame,
    transform,
  );

  if (visibility.lateralEscape) {
    drawLateralEscape(
      layers.lateralEscape,
      layers.labels,
      frame,
      transform,
      predictionTimeSec,
      isPlaying,
      selectedLateralEscapeCandidateId,
    );
  }

  drawEgoRegionMap(layers.egoRegionMap, frame, transform, visibility.egoRegionMap);

  if (visibility.ego && frame.ego.valid) {
    const riskColor = colorToNumber(severityColor(frame.risk.severity));
    const {
      tractorPolygon,
      trailerPolygon,
      hitchPoint,
      trailerValid,
    } = egoPolygonsForPredictionStep(
      frame,
      predictionTimeSec,
      futureSnapshotMode,
      transform,
    );
    if (trailerValid && trailerPolygon.length >= 3) {
      drawPolygon(
        layers.ego,
        trailerPolygon,
        transform,
        trailerFillColor,
        trailerStrokeColor,
        trailerFillAlpha,
        2,
      );
      if (hitchPoint != null && isFinitePoint(hitchPoint)) {
        const trailerFrontCenter = {
          x: (finiteOr(trailerPolygon[0]?.x, 0) +
              finiteOr(trailerPolygon[1]?.x, 0)) * 0.5,
          y: (finiteOr(trailerPolygon[0]?.y, 0) +
              finiteOr(trailerPolygon[1]?.y, 0)) * 0.5,
        };
        drawPolyline(
          layers.ego,
          [hitchPoint, trailerFrontCenter],
          transform,
          trailerStrokeColor,
          2,
          0.9,
        );
        drawDot(layers.ego, hitchPoint, transform, trailerStrokeColor, 3);
      }
    }
    drawPolygon(
      layers.ego,
      tractorPolygon,
      transform,
      riskColor,
      0x203040,
      0.62,
      2,
    );
    drawDirectionalCollisionAlarmIndicators(
      layers.ego,
      frame,
      transform,
      tractorPolygon,
      trailerPolygon,
      trailerValid,
    );
  }

  if (visibility.evidence) {
    const occCollisionEventVisible = hasOccCollisionEvent(frame);
    const futureEvidenceEgoPose = futureSnapshotMode
      ? egoPredictionPose(frame, predictionTimeSec)
      : null;
    const evidenceEgoCenter =
      futureEvidenceEgoPose ?? egoCenterForView(transform);
    (frame.risk_evidences ?? []).forEach((evidence) => {
      const color = colorToNumber(severityColor(evidence.severity));
      const targetId = Number.parseInt(evidenceTargetId(evidence), 10);
      if (Number.isFinite(targetId)) {
        frame.prediction_obstacles
          .filter((obstacle) => obstacle.id === targetId)
          .forEach((obstacle) => {
            const currentEvidencePolygon =
              evidenceType(evidence) === "COLLISION" ||
                evidenceType(evidence) === "FRONT_VEHICLE"
                ? collisionObstacleFootprint(obstacle)
                : obstacle.polygon;
            const futurePrediction = futureSnapshotMode
              ? bestObstaclePredictionPose(
                  obstacle,
                  predictionTimeSec,
                  predictionHorizonSec(frame),
                  useKinematicTrajectoryForCollision(frame),
                )
              : null;
            const evidencePolygon =
              futurePrediction != null
                ? transformPolygonBetweenPoses(
                    currentEvidencePolygon,
                    { x: obstacle.x, y: obstacle.y },
                    finiteOr(obstacle.heading, 0),
                    futurePrediction.pose,
                  )
                : currentEvidencePolygon;
            const evidenceCenter = futurePrediction?.pose ?? {
              x: finiteOr(obstacle.x, 0),
              y: finiteOr(obstacle.y, 0),
            };
            drawEvidenceTarget(layers.evidence, evidencePolygon, transform, color);
            if (!isPlaying) {
              addLabel(
                layers.labels,
                collisionObstacleLabel(obstacle),
                evidenceCenter,
                transform,
                color,
                10,
                24,
              );
            }
            drawPolyline(
              layers.evidence,
              [
                evidenceEgoCenter,
                evidenceCenter,
              ],
              transform,
              color,
              2,
              0.65,
            );
          });
      } else if (
        isOccCollisionSource(evidenceType(evidence)) &&
        !occCollisionEventVisible
      ) {
        const occIndex = occIndexFromTargetId(evidenceTargetId(evidence));
        const occEvidencePolygons = frame.occ_polygons;
        const fallbackSingleOcc =
          occIndex == null && occEvidencePolygons.length === 1 ? 0 : null;
        const targetOccIndex = occIndex ?? fallbackSingleOcc;
        if (targetOccIndex != null) {
          const polygon = occEvidencePolygons[targetOccIndex];
          if (polygon != null) {
            const futurePolygon = futureSnapshotMode
              ? predictedOccPolygon(polygon, predictionTimeSec)
              : null;
            drawEvidenceTarget(
              layers.evidence,
              futurePolygon ?? polygon.points,
              transform,
              color,
            );
          }
        }
      }
    });
    drawRiskTriggers(layers.evidence, layers.labels, frame, transform);
    drawCollisionEvents(layers.evidence, layers.labels, frame, transform);
  }
}

function inspectFrameAt(
  app: Application,
  frame: SafetyGuardianDebugFrame | null,
  infoFrame: SafetyGuardianDebugFrame | null,
  visibility: LayerVisibility,
  viewState: EgoViewState,
  isPlaying: boolean,
  predictionTimeSec: number,
  screenX: number,
  screenY: number,
  matchPinKey: string | null = null,
): InspectionTarget | null {
  if (frame == null) {
    return null;
  }
  const transform = buildTransform(app, frame, viewState);
  const futureSnapshotMode = !isPlaying && predictionTimeSec > 0.0;
  const pointer = { x: screenX, y: screenY };
  let bestScore = Number.POSITIVE_INFINITY;
  let bestTarget: InspectionTarget | null = null;
  let pinnedMatch: InspectionTarget | null = null;

  const consider = (
    distance: number,
    priority: number,
    maxDistance: number,
    target: InspectionTarget,
  ) => {
    const resolved: InspectionTarget = {
      ...target,
      pinKey: resolveInspectionPinKey(target),
    };
    if (matchPinKey != null) {
      if (resolved.pinKey === matchPinKey) {
        pinnedMatch = resolved;
      }
      return;
    }
    if (!Number.isFinite(distance) || distance > maxDistance) {
      return;
    }
    const score = distance + priority;
    if (score < bestScore) {
      bestScore = score;
      bestTarget = resolved;
    }
  };

  if (visibility.evidence) {
    (frame.risk_triggers ?? []).forEach((trigger) => {
      if (isOccCollisionSource(trigger.source)) {
        return;
      }
      const point = { x: trigger.x, y: trigger.y };
      if (!isFinitePoint(point)) {
        return;
      }
      const center = objectScreenCenter(point, transform);
      const color = triggerColor(String(trigger.severity));
      consider(distance2D(pointer, center), 0, 22, {
        kind: "Risk Trigger",
        title: trigger.label || String(trigger.source),
        color: colorNumberToCss(color),
        screenX: center.x,
        screenY: center.y,
        pinKey: `risk:${formatValue(trigger.source)}:${formatValue(trigger.target_id)}:${trigger.label ?? ""}`,
        fields: [
          { label: "source", value: formatValue(trigger.source) },
          { label: "severity", value: formatValue(trigger.severity) },
          { label: "target", value: formatValue(trigger.target_id) },
          { label: "x", value: formatValue(trigger.x) },
          { label: "y", value: formatValue(trigger.y) },
        ],
      });
    });
  }

  if (visibility.platoon) {
    (frame.platoon_objects ?? []).forEach((object) => {
      if (!object.valid) {
        return;
      }
      const currentCenter = { x: finiteOr(object.x, 0), y: finiteOr(object.y, 0) };
      const ownPrediction = futureSnapshotMode
        ? bestPlatoonObjectPredictionPose(object, predictionTimeSec)
        : null;
      const objectId = Number.parseInt(object.id, 10);
      const fallbackObstacle =
        ownPrediction == null && futureSnapshotMode && Number.isFinite(objectId)
          ? frame.prediction_obstacles.find((obstacle) => obstacle.id === objectId) ?? null
          : null;
      const futurePrediction =
        ownPrediction ??
        (fallbackObstacle == null
          ? null
          : bestObstaclePredictionPose(
              fallbackObstacle,
              predictionTimeSec,
              predictionHorizonSec(frame),
              useKinematicTrajectoryForCollision(frame),
            ));
      const displayPose = futurePrediction?.pose ?? null;
      const displayCenter = displayPose ?? currentCenter;
      const center = objectScreenCenter(displayCenter, transform);
      const currentTractorPolygon =
        (object.tractor_polygon ?? []).length >= 3
          ? object.tractor_polygon ?? []
          : object.polygon;
      const currentTrailerPolygon = object.trailer_polygon ?? [];
      const sourceHeading = finiteOr(object.heading, 0);
      const tractorPolygon =
        displayPose != null && currentTractorPolygon.length >= 3
          ? transformPolygonBetweenPoses(
              currentTractorPolygon,
              currentCenter,
              sourceHeading,
              displayPose,
            )
          : currentTractorPolygon;
      const trailerPolygon =
        displayPose != null && currentTrailerPolygon.length >= 3
          ? transformPolygonBetweenPoses(
              currentTrailerPolygon,
              currentCenter,
              sourceHeading,
              displayPose,
            )
          : currentTrailerPolygon;
      const displayTractorPolygon =
        displayPose != null && tractorPolygon.length < 3
          ? buildFootprint(
              displayPose,
              platoonObjectHalfExtents(object).halfLength,
              platoonObjectHalfExtents(object).halfWidth,
            )
          : tractorPolygon;
      const inside =
        (displayTractorPolygon.length >= 3 &&
          isScreenPointInPolygon(pointer, displayTractorPolygon, transform)) ||
        (object.trailer_valid === true &&
          trailerPolygon.length >= 3 &&
          isScreenPointInPolygon(pointer, trailerPolygon, transform));
      consider(inside ? 0 : distance2D(pointer, center), 3, 28, {
        kind: "Platoon Object",
        title: `${object.role || "TARGET"} ${object.id || ""}`.trim(),
        color: "#0891b2",
        screenX: center.x,
        screenY: center.y,
        pinKey: `platoon:${object.id || object.role || "target"}`,
        fields: [
          { label: "id", value: formatValue(object.id) },
          { label: "role", value: formatValue(object.role) },
          { label: "source", value: formatValue(object.source) },
          { label: "speed", value: formatMetric(object.speed_mps, 2, "m/s") },
          {
            label: "trailer",
            value: object.trailer_valid === true ? "valid" : "hidden",
          },
          {
            label: "articulation",
            value: formatMetric(
              object.trailer_valid === true && Number.isFinite(object.trailer_heading)
                ? finiteOr(object.trailer_heading, 0) - finiteOr(object.heading, 0)
                : null,
              3,
              "rad",
            ),
          },
          {
            label: "longitudinal gap",
            value: formatMetric(frame.platoon?.inter_distance_m, 2, "m"),
          },
          { label: "THW", value: formatMetric(frame.platoon?.thw_sec, 2, "s") },
          { label: "TTC", value: formatMetric(frame.platoon?.ttc_sec, 2, "s") },
        ],
      });
    });
  }

  if (visibility.ego && frame.ego.valid) {
    const {
      tractorPolygon: egoPolygon,
      trailerPolygon,
      trailerValid,
      egoCenter: egoWorldCenter,
      usedOccupancy,
    } = egoPolygonsForPredictionStep(
      frame,
      predictionTimeSec,
      futureSnapshotMode,
      transform,
    );
    const egoCenter = objectScreenCenter(egoWorldCenter, transform);
    const inside =
      isScreenPointInPolygon(pointer, egoPolygon, transform) ||
      (trailerValid &&
        trailerPolygon.length >= 3 &&
        isScreenPointInPolygon(pointer, trailerPolygon, transform));
    consider(inside ? 0 : distance2D(pointer, egoCenter), 5, 26, {
      kind: "Ego",
      title: "ego vehicle",
      color: severityColor(effectiveRiskSeverity(frame)),
      screenX: egoCenter.x,
      screenY: egoCenter.y,
      pinKey: "ego",
      fields: [
        { label: "speed", value: formatMetric(frame.ego.speed_mps, 2, "m/s") },
        {
          label: "risk",
          value: formatValue(effectiveRiskSeverity(frame)),
        },
        { label: "source", value: formatValue(effectiveRiskSource(frame)) },
        {
          label: "trailer",
          value: trailerValid ? "valid" : "hidden",
        },
        {
          label: "predict pose",
          value: usedOccupancy
            ? "occupancy"
            : futureSnapshotMode
              ? "rigid path"
              : "current",
        },
        {
          label: "articulation",
          value: formatMetric(
            trailerValid &&
              Number.isFinite(frame.ego.trailer_heading)
              ? finiteOr(frame.ego.trailer_heading, 0) -
                  finiteOr(frame.ego.heading, 0)
              : null,
            3,
            "rad",
          ),
        },
        { label: "x", value: formatValue(frame.ego.x) },
        { label: "y", value: formatValue(frame.ego.y) },
      ],
    });
  }

  if (visibility.prediction) {
    const horizonSec = predictionHorizonSec(frame);
    frame.prediction_obstacles.forEach((obstacle) => {
      const futurePrediction = futureSnapshotMode
        ? bestObstaclePredictionPose(
            obstacle,
            predictionTimeSec,
            horizonSec,
            useKinematicTrajectoryForCollision(frame),
          )
        : null;
      const displayPose = futurePrediction?.pose ?? null;
      const hasValidDimensions = hasValidObstacleDimensions(obstacle);
      const halfLength = finiteOr(obstacle.length, 0) * 0.5;
      const halfWidth = finiteOr(obstacle.width, 0) * 0.5;
      const displayPolygon =
        displayPose != null && hasValidDimensions
          ? buildFootprint(displayPose, halfLength, halfWidth)
          : obstacle.polygon;
      const center = objectScreenCenter(
        displayPose ?? { x: obstacle.x, y: obstacle.y },
        transform,
      );
      const obstacleStyle = predictionObstacleColor(frame, obstacle);
      const rawObstacle = rawObstacleById(infoFrame, obstacle.id) ?? obstacle;
      const obstacleFields = obstacleInfoFields(rawObstacle, [], {
        useKinematicTrajectory: useKinematicTrajectoryForCollision(frame),
      }).map((field) => {
        if (field.label === "type") {
          return { ...field, value: obsTypeLabel(rawObstacle.type) };
        }
        if (field.label === "sub_type") {
          return { ...field, value: obsSubTypeLabel(rawObstacle.sub_type) };
        }
        return field;
      });
      const displayContour = obstacleContourAtPose(obstacle, displayPose);
      const insideBox =
        displayPolygon.length >= 3 &&
        isScreenPointInPolygon(pointer, displayPolygon, transform);
      const insideContour =
        displayContour.length >= 3 &&
        isScreenPointInPolygon(pointer, displayContour, transform);
      const inside = insideBox || insideContour;
      consider(inside ? 0 : distance2D(pointer, center), 8, 26, {
        kind: isVirtualSceneObject(obstacle) ? "Virtual" : "Prediction",
        title: isVirtualSceneObject(obstacle)
          ? `虚拟 obstacle ${obstacle.id}`
          : `obstacle ${obstacle.id}`,
        color: colorNumberToCss(obstacleStyle.stroke),
        screenX: center.x,
        screenY: center.y,
        fields: obstacleFields,
        selection: {
          kind: "prediction_obstacle",
          id: String(obstacle.id),
          title: `prediction obstacle ${obstacle.id}`,
          targetId: String(obstacle.id),
          index: obstacle.id,
          fields: obstacleFields,
        },
      });
    });
  }

  if (visibility.lane || visibility.refLines) {
    (frame.lane_lines ?? []).forEach((laneLine) => {
      if (isReferenceOverlap(laneLine)) {
        return;
      }
      const isRefLine = isPncRefLaneLine(laneLine);
      if (isRefLine && !visibility.refLines) {
        return;
      }
      if (!isRefLine && !visibility.lane) {
        return;
      }
      const closest = closestPolylinePoint(laneLine.points, transform, pointer);
      if (closest == null) {
        return;
      }
      const style = laneLineStyle(laneLine.type);
      const boundaryType = roadBoundaryTypeAtSegment(
        laneLine,
        closest.segmentIndex,
        closest.closest,
        transform,
      );
      const fields = [
        { label: "id", value: formatValue(laneLine.id) },
        { label: "type", value: formatValue(laneLine.type) },
        { label: "source", value: formatValue(laneLine.source) },
        { label: "points", value: String(laneLine.points.length) },
      ];
      if (!isRefLine && laneLine.type !== "LANE_CENTER") {
        fields.push({
          label: "ego_to_lane_start",
          value: formatMetric(
            egoToLanePointDistance(
              { x: frame.ego.x, y: frame.ego.y },
              laneLine.points[0],
            ),
            2,
            "m",
          ),
        });
        fields.push({
          label: "ego_to_lane_end",
          value: formatMetric(
            egoToLanePointDistance(
              { x: frame.ego.x, y: frame.ego.y },
              laneLine.points[laneLine.points.length - 1],
            ),
            2,
            "m",
          ),
        });
      }
      if (!isRefLine && laneLine.lane_topology != null) {
        const topologyText = laneLine.lane_topology
          .map((topology) => {
            let state = topology.lane_overlap ? "OVERLAP" : "NO_OVERLAP";
            if (topology.lane_split) {
              state = "SPLIT";
            } else if (topology.lane_merge) {
              state = "MERGE";
            } else if (topology.lane_cross) {
              state = "CROSS";
            }
            const partner =
              topology.overlap_lane_id !== 0
                ? " lane=" + String(topology.overlap_lane_id)
                : "";
            if (!topology.valid) {
              return state + partner;
            }
            const topologySl = laneTopologySlCoordinates(laneLine, topology, {
              x: frame.ego.x,
              y: frame.ego.y,
            });
            return (
              state +
              partner +
              " [start{" +
              formatSlCoordinate(topologySl?.start ?? null) +
              "}, end{" +
              formatSlCoordinate(topologySl?.end ?? null) +
              "}]"
            );
          })
          .join("; ");
        fields.push({ label: "lane_topology", value: topologyText });
      }
      if (boundaryType != null) {
        fields.splice(2, 0, {
          label: "boundary",
          value: roadBoundaryTypeLabel(boundaryType),
        });
      }
      const swatchColor =
        boundaryType != null
          ? colorNumberToCss(roadBoundarySegmentColor(boundaryType))
          : colorNumberToCss(style.color);
      consider(closest.distance, 10, 12, {
        kind: isRefLine ? "Reference Line" : "Lane Line",
        title: laneLine.id || laneLine.type,
        color: swatchColor,
        screenX: closest.closest.x,
        screenY: closest.closest.y,
        pinKey: `lane:${isRefLine ? "ref" : "lane"}:${laneLine.id || laneLine.type}:${laneLine.source ?? ""}`,
        fields,
      });
    });
  }

  if (visibility.planning) {
    const planningPoints = frame.planning_trajectory.map((point) => ({
      x: point.x,
      y: point.y,
    }));
    const closest = closestPolylinePoint(planningPoints, transform, pointer);
    if (closest != null) {
      const sValues = frame.planning_trajectory
        .map((point) => point.s)
        .filter((value): value is number => Number.isFinite(value));
      const horizon =
        sValues.length > 0 ? Math.max(...sValues) - Math.min(...sValues) : null;
      consider(closest.distance, 13, 12, {
        kind: "Planning",
        title: "planning trajectory",
        color: "#1f6feb",
        screenX: closest.closest.x,
        screenY: closest.closest.y,
        pinKey: "planning",
        fields: [
          { label: "points", value: String(frame.planning_trajectory.length) },
          { label: "horizon", value: formatMetric(horizon, 2, "m") },
          {
            label: "type",
            value: formatValue(frame.planning_status?.trajectory_type),
          },
          { label: "lane", value: formatValue(frame.planning_status?.path_id) },
        ],
      });
    }
  }

  if (visibility.egoHistoryPath) {
    const historyPoints = historyPointsToEgoView(
      frame.ego_history_path?.points,
      resolveEgoWorldPoseFromDebugFrame(frame),
    );
    const closest = closestScatterPoint(historyPoints, transform, pointer);
    if (closest != null) {
      const sValues = (frame.ego_history_path?.points ?? [])
        .map((point) => point.s)
        .filter((value): value is number => Number.isFinite(value));
      const length =
        sValues.length > 0 ? Math.max(...sValues) - Math.min(...sValues) : null;
      consider(closest.distance, 13, 11, {
        kind: "Ego History Path",
        title: "ego history path",
        color: "#9ca3af",
        screenX: closest.closest.x,
        screenY: closest.closest.y,
        pinKey: "ego_history",
        fields: [
          {
            label: "path points",
            value: String(frame.ego_history_path?.points?.length ?? 0),
          },
          {
            label: "valid",
            value: frame.ego_history_path?.valid === true ? "true" : "false",
          },
          { label: "length", value: formatMetric(length, 2, "m") },
        ],
      });
    }
  }

  if (visibility.leadHistoryPath) {
    const historyPoints = historyPointsToEgoView(
      frame.lead_history_path?.points,
      resolveEgoWorldPoseFromDebugFrame(frame),
    );
    const closest = closestScatterPoint(historyPoints, transform, pointer);
    if (closest != null) {
      const sValues = (frame.lead_history_path?.points ?? [])
        .map((point) => point.s)
        .filter((value): value is number => Number.isFinite(value));
      const length =
        sValues.length > 0 ? Math.max(...sValues) - Math.min(...sValues) : null;
      consider(closest.distance, 13, 11, {
        kind: "Lead History Path",
        title: "lead history path",
        color: "#ef4444",
        screenX: closest.closest.x,
        screenY: closest.closest.y,
        pinKey: `lead_history:${formatValue(frame.lead_history_path?.id)}`,
        fields: [
          {
            label: "points",
            value: String(frame.lead_history_path?.points?.length ?? 0),
          },
          {
            label: "id",
            value: formatValue(frame.lead_history_path?.id),
          },
          {
            label: "valid",
            value: frame.lead_history_path?.valid === true ? "true" : "false",
          },
          { label: "length", value: formatMetric(length, 2, "m") },
        ],
      });
    }
  }

  if (visibility.leadHistoryPath || visibility.refLines) {
    const rssDistanceM = frontCollisionRssDistanceM(frame);
    const rssMarker =
      rssDistanceM == null
        ? null
        : resolveRssMarker(
            frame,
            resolveEgoWorldPoseFromDebugFrame(frame),
            rssDistanceM,
          );
    if (rssDistanceM != null && rssMarker != null) {
      const closest = closestPolylinePoint(
        rssMarkerCrossbar(rssMarker.pose),
        transform,
        pointer,
      );
      if (closest != null) {
        consider(closest.distance, 3, 18, {
          kind: "RSS Distance",
          title: "d_rss_m",
          color: "#ef4444",
          screenX: closest.closest.x,
          screenY: closest.closest.y,
          pinKey: "rss",
          fields: [
            { label: "d_rss_m", value: formatMetric(rssDistanceM, 3, "m") },
            { label: "path", value: rssMarker.source },
          ],
        });
      }
    }
  }

  if (visibility.egoPredictedTrajectory.enabled) {
    const predictedPoints = egoPredictionTrajectory(frame).map((point) => ({
      x: point.x ?? 0,
      y: point.y ?? 0,
    }));
    const closest = closestPolylinePoint(predictedPoints, transform, pointer);
    if (closest != null) {
      const pathSValues = (frame.ego_predicted_trajectory?.trajectory_samples ?? [])
        .map((sample) => sample.path_s)
        .filter((value): value is number => Number.isFinite(value));
      const pathDistance =
        pathSValues.length > 0
          ? Math.max(...pathSValues) - Math.min(...pathSValues)
          : null;
      consider(closest.distance, 13, 11, {
        kind: "Ego Predicted Path",
        title: "ego predicted trajectory",
        color: "#22c55e",
        screenX: closest.closest.x,
        screenY: closest.closest.y,
        pinKey: "ego_predicted",
        fields: [
          {
            label: "trajectory_samples",
            value: String(frame.ego_predicted_trajectory?.trajectory_samples?.length ?? 0),
          },
          { label: "source", value: formatValue(frame.ego_predicted_trajectory?.source) },
          {
            label: "trajectory valid",
            value:
              frame.ego_predicted_trajectory?.trajectory_valid === true
                ? "true"
                : "false",
          },
          {
            label: "horizon",
            value: formatMetric(frame.ego_predicted_trajectory?.horizon_sec, 2, "s"),
          },
          { label: "path distance", value: formatMetric(pathDistance, 2, "m") },
        ],
      });
    }
  }

  if (visibility.lateralEscape) {
    lateralEscapeCandidatesForDraw(frame).forEach((candidate, index) => {
      const points = (candidate.avoidance_path ?? []).map((point) => ({
        x: point.x,
        y: point.y,
      }));
      const closest = closestPolylinePoint(points, transform, pointer);
      if (closest == null) {
        return;
      }
      const id = candidateIdForDraw(candidate);
      const selected = candidate.selected === true;
      const valid = candidate.valid === true;
      const color = selected
        ? actionColor(selectedSteeringActionType(frame) || "STEER")
        : valid
          ? actionColor("STEER")
          : 0x94a3b8;
      const fields: InspectionField[] = [
        { label: "id", value: id },
        { label: "direction", value: formatValue(candidate.direction) },
        { label: "selected", value: selected ? "true" : "false" },
        { label: "valid", value: valid ? "true" : "false" },
        {
          label: "shift",
          value: formatMetric(candidate.lateral_shift_m, 2, "m"),
        },
        ...(selected
          ? [
              {
                label: "target_l",
                value: formatMetric(frame.lateral_escape?.sticky_target_l_m, 2, "m"),
              },
              {
                label: "current_target_l",
                value: formatMetric(
                  frame.lateral_escape?.current_target_l_m,
                  2,
                  "m",
                ),
              },
              {
                label: "dl",
                value: formatMetric(
                  frame.lateral_escape?.current_target_dl_m,
                  2,
                  "m",
                ),
              },
            ]
          : []),
        {
          label: "obstacle clearance",
          value: formatMetric(candidate.obstacle_clearance_m, 2, "m"),
        },
        {
          label: "line clearance",
          value: formatMetric(candidate.restricted_line_clearance_m, 2, "m"),
        },
        {
          label: "dynamics",
          value: formatValidationState(candidate.dynamics_valid),
        },
        {
          label: "trailer trajectory",
          value: formatValidationState(candidate.trailer_trajectory_valid),
        },
        {
          label: "横向加速度峰值",
          value: formatMetric(candidate.max_lateral_acceleration_mps2, 3, "m/s²"),
        },
        {
          label: "steering feedforward",
          value: formatMetric(
            candidate.max_abs_steering_feedforward_deg,
            1,
            "deg",
          ),
        },
        {
          label: "max articulation",
          value: formatMetric(
            candidate.max_abs_articulation_angle_deg,
            1,
            "deg",
          ),
        },
        { label: "path points", value: String(candidate.avoidance_path?.length ?? 0) },
        { label: "reason", value: formatValue(candidate.blocked_reason) },
      ];
      consider(closest.distance, selected ? 2 : 4, 14, {
        kind: "Lateral Escape Candidate",
        title: `${selected ? "final " : ""}${id}`,
        color: colorNumberToCss(color),
        screenX: closest.closest.x,
        screenY: closest.closest.y,
        fields,
        selection: {
          kind: "lateral_escape_candidate",
          id,
          title: `${selected ? "final " : ""}${id}`,
          candidateId: id,
          index,
          fields,
        },
      });
    });

  }

  frame.occ_polygons.forEach((polygon, index) => {
    if (!isOccSourceVisible(polygon.source, visibility)) {
      return;
    }
    const futurePolygon = futureSnapshotMode
      ? predictedOccPolygon(polygon, predictionTimeSec)
      : null;
    const displayPolygon = futurePolygon ?? polygon.points;
    const inside = isScreenPointInPolygon(pointer, displayPolygon, transform);
    const edgeDistance = screenDistanceToPolygon(pointer, displayPolygon, transform);
    const currentHit = inside || (edgeDistance != null && edgeDistance <= 8);
    const layerKey = occSourceLayerKey(polygon.source);
    const inspectionPriority =
      layerKey === "occTarget" ? 6 : layerKey === "occObstacle" ? 7 : 8;
    const inspectionKind =
      layerKey === "occTarget"
        ? "OCC Target"
        : layerKey === "occObstacle"
          ? "OCC Obstacle"
          : "OCC Inner";
    const occStyle = isVirtualSceneObject(polygon)
      ? virtualSceneStyle()
      : rawOccSourceStyle(polygon.source);
    const rawPolygon =
      rawOccPolygonAtIndex(infoFrame, "occ_polygons", index) ?? polygon;
    const occFields = occPolygonInfoFields(
      rawPolygon,
      [{ label: "index", value: String(index) }],
      {
        egoRegionMap: infoFrame?.ego_region_map,
        egoPolygon: infoFrame?.ego?.polygon,
      },
    );
    const occAnchor = polygonScreenCentroid(displayPolygon, transform);
    const occLabel =
      matchPinKey != null && occAnchor != null
        ? occAnchor
        : { x: screenX, y: screenY };
    if (currentHit || matchPinKey != null) {
      consider(inside ? 0 : finiteOr(edgeDistance, 8), inspectionPriority, 8, {
        kind: inspectionKind,
        title:
          polygon.has_id && polygon.id != null
            ? `${inspectionKind.toLowerCase()} ${polygon.id}`
            : `${inspectionKind.toLowerCase()} polygon ${index}`,
        color: colorNumberToCss(occStyle.stroke),
        screenX: occLabel.x,
        screenY: occLabel.y,
        fields: occFields,
        selection: {
          kind: "occ_polygon",
          id: occTargetIdForIndex(index),
          title:
            polygon.has_id && polygon.id != null
              ? `${inspectionKind.toLowerCase()} ${polygon.id}`
              : `${inspectionKind.toLowerCase()} polygon ${index}`,
          targetId: occTargetIdForIndex(index),
          source: formatValue(polygon.source),
          index,
          fields: occFields,
        },
      });
    }
  });

  const inspectClassifiedOccGroup = (
    kind: "static" | "dynamic",
    visible: boolean,
    priority: number,
  ) => {
    if (!visible) {
      return;
    }
    classifiedOccEntries(frame, kind).forEach(({ polygon, index, list }) => {
      const isVirtual = isVirtualSceneObject(polygon);
      const occStyle = isVirtual ? virtualSceneStyle() : classifiedOccStyle(kind);
      const futurePolygon =
        futureSnapshotMode && kind === "dynamic"
          ? predictedOccPolygon(polygon, predictionTimeSec)
          : null;
      const displayPolygon = futurePolygon ?? polygon.points;
      const inside = isScreenPointInPolygon(pointer, displayPolygon, transform);
      const edgeDistance = screenDistanceToPolygon(
        pointer,
        displayPolygon,
        transform,
      );
      const currentHit = inside || (edgeDistance != null && edgeDistance <= 8);
      const rawPolygon =
        rawOccPolygonAtIndex(infoFrame, list, index) ?? polygon;
      const fields = occPolygonInfoFields(
        rawPolygon,
        [
          { label: "class", value: kind },
          { label: "index", value: String(index) },
        ],
        {
          includeGuardrailClearance: kind === "static",
          egoRegionMap: infoFrame?.ego_region_map,
          egoPolygon: infoFrame?.ego?.polygon,
        },
      );
      const occAnchor = polygonScreenCentroid(displayPolygon, transform);
      const occLabel =
        matchPinKey != null && occAnchor != null
          ? occAnchor
          : { x: screenX, y: screenY };
      if (currentHit || matchPinKey != null) {
        consider(inside ? 0 : finiteOr(edgeDistance, 8), priority, 8, {
          kind: isVirtual
            ? "Virtual OCC"
            : kind === "dynamic"
              ? "Dynamic OCC"
              : "Static OCC",
          title:
            polygon.has_id && polygon.id != null
              ? `${isVirtual ? "虚拟" : kind} occ ${polygon.id}`
              : `${isVirtual ? "虚拟" : kind} occ ${index}`,
          color: colorNumberToCss(occStyle.stroke),
          screenX: occLabel.x,
          screenY: occLabel.y,
          fields,
          selection: {
            kind: kind === "dynamic" ? "dynamic_occ_polygon" : "static_occ_polygon",
            id: `${kind}_occ:${index}`,
            title:
              polygon.has_id && polygon.id != null
                ? `${kind} occ ${polygon.id}`
                : `${kind} occ ${index}`,
            targetId: occTargetIdForIndex(index),
            source: formatValue(polygon.source),
            index,
            fields,
          },
        });
      }
    });
  };

  inspectClassifiedOccGroup("static", visibility.occStatic, 4.4);
  inspectClassifiedOccGroup("dynamic", visibility.occDynamic, 4.0);

  return matchPinKey != null ? pinnedMatch : bestTarget;
}

export const PixiWorldView = forwardRef<PixiWorldViewHandle, Props>(
function PixiWorldView(
  {
    frame,
    infoFrame = null,
    frames = [],
    currentIndex = 0,
    onSelectFrame,
    isPlaying,
    layers,
    onSelectDebugTarget,
    selectedLateralEscapeCandidateId,
    predictionTimeResetToken = 0,
    takeoverPathOverlay = null,
    kinematicPredictOverlay = null,
  },
  ref,
): JSX.Element {
  const hostRef = useRef<HTMLDivElement | null>(null);
  const appRef = useRef<Application | null>(null);
  const layersRef = useRef<PixiLayers | null>(null);
  const latestFrameRef = useRef<SafetyGuardianDebugFrame | null>(frame);
  const latestInfoFrameRef = useRef<SafetyGuardianDebugFrame | null>(
    infoFrame ?? frame,
  );
  const latestIsPlayingRef = useRef(isPlaying);
  const latestLayersRef = useRef<LayerVisibility>(layers);
  const latestTakeoverPathOverlayRef = useRef<Array<{ x: number; y: number }> | null>(
    takeoverPathOverlay,
  );
  const latestKinematicPredictOverlayRef = useRef<
    Array<{ x: number; y: number }> | null
  >(kinematicPredictOverlay);
  const selectedLateralEscapeCandidateIdRef = useRef<
    string | null | undefined
  >(selectedLateralEscapeCandidateId);
  const onSelectDebugTargetRef = useRef<
    ((target: DebugSelectionTarget | null) => void) | undefined
  >(onSelectDebugTarget);
  const predictionTimeRef = useRef(0);
  const pinnedInspectionRef = useRef(false);
  const pinnedInspectionKeyRef = useRef<string | null>(null);
  const inspectionRef = useRef<InspectionTarget | null>(null);
  const [inspectionPinned, setInspectionPinned] = useState(false);
  const measurementRef = useRef<MeasurementState>({
    enabled: false,
    segments: [],
    start: null,
    preview: null,
  });
  const viewStateRef = useRef<EgoViewState>({
    zoom: 1,
    centerX: 0,
    centerY: 0,
    followEgo: true,
  });
  const dragRef = useRef<{
    pointerId: number;
    startX: number;
    startY: number;
    startCenterX: number;
    startCenterY: number;
    scale: number;
    moved: boolean;
  } | null>(null);
  const [viewZoom, setViewZoom] = useState(1);
  const [inspection, setInspection] = useState<InspectionTarget | null>(null);
  const inspectorRef = useRef<HTMLDivElement | null>(null);
  inspectionRef.current = inspection;
  const [inspectorPos, setInspectorPos] = useState({ left: 8, top: 8 });
  const [predictionTimeSec, setPredictionTimeSec] = useState(0);
  const [predictionStepSec, setPredictionStepSec] = useState(0.2);
  const [timeDomainHorizonSec, setTimeDomainHorizonSec] = useState(
    DEFAULT_TIME_DOMAIN_SEC,
  );
  const [measurement, setMeasurement] = useState<MeasurementState>(
    measurementRef.current,
  );
  const [legendCollapsed, setLegendCollapsed] = useState(() => {
    try {
      const raw = window.localStorage.getItem(
        "sg-visualizer.world-legend-collapsed",
      );
      return raw === "1" || raw === "true";
    } catch {
      return false;
    }
  });
  const timeDomainHorizonRef = useRef(timeDomainHorizonSec);

  useEffect(() => {
    try {
      window.localStorage.setItem(
        "sg-visualizer.world-legend-collapsed",
        legendCollapsed ? "1" : "0",
      );
    } catch {
      // ignore storage failures
    }
  }, [legendCollapsed]);

  const [obstacleLegendCollapsed, setObstacleLegendCollapsed] = useState(false);
  const legendGroups = useMemo(() => {
    type LegendStyle =
      | "line"
      | "dashed-line"
      | "thin-line"
      | "thick-line"
      | "thick-line-dots"
      | "dots"
      | "thick-dots";
    const items: Array<{
      color: string;
      label: string;
      style: LegendStyle;
    }> = [];
    const obstacleItems: typeof items = [];
    if (layers.lane) {
      items.push({
        color: "#dc2626",
        label: "道路边界",
        style: "thick-line",
      });
    }
    if (layers.refLines) {
      items.push({
        color: "#2563eb",
        label: "车道参考线",
        style: "line",
      });
      items.push({
        color: "#a855f7",
        label: "前车参考线",
        style: "thin-line",
      });
    }
    if (layers.planning) {
      items.push({ color: "#1f6feb", label: "规划轨迹", style: "line" });
      items.push({
        color: "#06b6d4",
        label: "控制调整轨迹",
        style: "thin-line",
      });
    }
    if (layers.egoLaneCenterlineTrajectory) {
      items.push({
        color: colorNumberToCss(egoLaneCenterlineTrajectoryColor),
        label: "自车道中心线轨迹",
        style: "thick-line",
      });
    }
    if (layers.yawRatePredictedTrajectory.enabled) {
      items.push({
        color: colorNumberToCss(yawRateTrajectoryColor),
        label: "横摆角速度预测轨迹",
        style: "dashed-line",
      });
      if (layers.yawRatePredictedTrajectory.occupancyBox) {
        items.push({
          color: colorNumberToCss(yawRateTrajectoryColor),
          label: "横摆预测占位框",
          style: "thin-line",
        });
      }
      if (layers.yawRatePredictedTrajectory.constOccupancyBox === true) {
        items.push({
          color: colorNumberToCss(yawRateConstOccupancyColor),
          label: "恒定YawRate占位框",
          style: "thin-line",
        });
      }
    }
    if (layers.egoPredictedTrajectory.enabled) {
      items.push({
        color: "#22c55e",
        label: "自车预测轨迹",
        style: "thick-line",
      });
      if (layers.egoPredictedTrajectory.occupancyBox) {
        items.push({
          color: "#38bdf8",
          label: "预测占位框",
          style: "thin-line",
        });
      }
    }
    if (layers.egoHistoryPath) {
      items.push({
        color: "#9ca3af",
        label: "自车历史路径",
        style: "dots",
      });
    }
    if (layers.leadHistoryPath) {
      items.push({
        color: "#ef4444",
        label: "前车历史路径",
        style: "dots",
      });
    }
    {
    const items = obstacleItems;
    if (layers.obstacleOverlays !== false) {
    items.push({ color: "#64748b", label: "自动显示碰撞检测选用的预测或方向（加粗 / 加大点）", style: "thick-line" });
    if (layers.prediction) {
      if (layers.obstacleNativeVelocity === true) items.push({
        color: colorNumberToCss(NATIVE_VELOCITY_COLOR),
        label: "障碍物原始速度方向（细箭头）",
        style: "thin-line",
      });
      if (layers.obstacleKalmanVelocity === true) items.push({
        color: colorNumberToCss(KALMAN_VELOCITY_COLOR),
        label: "障碍物 Kalman 速度方向（细箭头）",
        style: "thin-line",
      });
      if (layers.obstacleHistory === true) items.push({
        color: colorNumberToCss(FITTED_HISTORY_COLOR),
        label: "障碍物历史位置",
        style: "dots",
      });
      if (layers.obstaclePrediction === true) items.push({
        color: "#22c55e",
        label: "障碍物现有预测轨迹",
        style: "dots",
      });
    }
    if (layers.historyFit) {
      items.push({ color: "#eab308", label: "History Fit（标注 Frenet Fit / XY Fit）", style: "dots" });
      items.push({ color: "#ef4444", label: "History Fit 参考线截断点", style: "dots" });
    }
    if (layers.prediction || layers.historyFit) {
      items.push({ color: "#64748b", label: "碰撞检测实际选用项加粗 / 加大点", style: "thick-line" });
    }
    }
    }
    if (takeoverPathOverlay != null && takeoverPathOverlay.length > 0) {
      items.push({
        color: "#dc2626",
        label: "未来自车实际轨迹",
        style: "thick-line-dots",
      });
    }
    if (kinematicPredictOverlay != null && kinematicPredictOverlay.length > 0) {
      items.push({
        color: "#eab308",
        label: "自车状态预测轨迹",
        style: "thick-dots",
      });
    }
    const freeL =
      frame?.search_space?.lateral_free_l ?? frame?.lateral_free_l ?? null;
    if (freeL?.valid === true) {
      if ((freeL.passable?.length ?? 0) > 0) {
        items.push({
          color: "#86efac",
          label: "可通行 l",
          style: "thick-line",
        });
      }
      if ((freeL.lat_search_space?.length ?? 0) > 0) {
        items.push({
          color: "#166534",
          label: "lat_search l",
          style: "thick-line",
        });
      }
    }
    return [
      { id: "scene", title: "自车与道路图例", items },
      { id: "obstacle", title: "障碍物预测与方向图例", items: obstacleItems },
    ];
  }, [frame, layers, takeoverPathOverlay, kinematicPredictOverlay]);

  latestFrameRef.current = frame;
  latestInfoFrameRef.current = infoFrame ?? frame;
  latestIsPlayingRef.current = isPlaying;
  latestLayersRef.current = layers;
  latestTakeoverPathOverlayRef.current = takeoverPathOverlay;
  latestKinematicPredictOverlayRef.current = kinematicPredictOverlay;
  selectedLateralEscapeCandidateIdRef.current =
    selectedLateralEscapeCandidateId;
  onSelectDebugTargetRef.current = onSelectDebugTarget;
  predictionTimeRef.current = predictionTimeSec;
  timeDomainHorizonRef.current = timeDomainHorizonSec;

  useLayoutEffect(() => {
    if (inspection == null) {
      return;
    }
    const host = hostRef.current;
    const el = inspectorRef.current;
    if (host == null || el == null) {
      return;
    }

    const place = () => {
      const margin = 8;
      const offset = 14;
      const hostRect = host.getBoundingClientRect();
      const width = Math.max(1, el.offsetWidth || 260);
      const height = Math.max(1, el.offsetHeight || 190);
      const anchorX = hostRect.left + inspection.screenX;
      const anchorY = hostRect.top + inspection.screenY;
      const viewportW = window.innerWidth;
      const viewportH = window.innerHeight;

      let left = anchorX + offset;
      let top = anchorY + offset;
      if (left + width > viewportW - margin) {
        left = anchorX - offset - width;
      }
      if (top + height > viewportH - margin) {
        top = anchorY - offset - height;
      }
      left = clamp(left, margin, Math.max(margin, viewportW - width - margin));
      top = clamp(top, margin, Math.max(margin, viewportH - height - margin));
      setInspectorPos((prev) =>
        prev.left === left && prev.top === top ? prev : { left, top },
      );
    };

    place();
    const observer = new ResizeObserver(() => place());
    observer.observe(el);
    window.addEventListener("resize", place);
    return () => {
      observer.disconnect();
      window.removeEventListener("resize", place);
    };
  }, [inspection]);

  const applyPinnedInspection = (
    target: InspectionTarget | null,
    pinned: boolean,
  ) => {
    const nextPinned = pinned && target != null;
    pinnedInspectionRef.current = nextPinned;
    pinnedInspectionKeyRef.current =
      nextPinned && target != null ? resolveInspectionPinKey(target) : null;
    setInspectionPinned(nextPinned);
    inspectionRef.current = target;
    setInspection(target);
    if (nextPinned && target != null) {
      onSelectDebugTargetRef.current?.(target.selection ?? null);
    } else if (target == null) {
      onSelectDebugTargetRef.current?.(null);
    }
  };

  const refreshPinnedInspection = () => {
    if (!pinnedInspectionRef.current || pinnedInspectionKeyRef.current == null) {
      return;
    }
    const host = hostRef.current;
    const app = appRef.current;
    if (host == null || app == null) {
      return;
    }
    const prev = inspectionRef.current;
    const next = inspectFrameAt(
      app,
      latestFrameRef.current,
      latestInfoFrameRef.current,
      latestLayersRef.current,
      viewStateRef.current,
      latestIsPlayingRef.current,
      predictionTimeRef.current,
      prev?.screenX ?? host.clientWidth * 0.5,
      prev?.screenY ?? host.clientHeight * 0.5,
      pinnedInspectionKeyRef.current,
    );
    if (next != null) {
      inspectionRef.current = next;
      setInspection(next);
      onSelectDebugTargetRef.current?.(next.selection ?? null);
    }
  };

  const togglePinnedInspection = (
    event: React.MouseEvent<HTMLButtonElement>,
  ) => {
    event.preventDefault();
    event.stopPropagation();
    const current = inspectionRef.current;
    if (current == null) {
      return;
    }
    applyPinnedInspection(current, !pinnedInspectionRef.current);
  };

  const redraw = () => {
    if (appRef.current && layersRef.current) {
      drawFrame(
        appRef.current,
        layersRef.current,
        latestFrameRef.current,
        latestIsPlayingRef.current,
        latestLayersRef.current,
        viewStateRef.current,
        predictionTimeRef.current,
        selectedLateralEscapeCandidateIdRef.current,
        timeDomainHorizonRef.current,
        latestTakeoverPathOverlayRef.current,
        latestKinematicPredictOverlayRef.current,
      );
      drawMeasurement(
        layersRef.current.measure,
        layersRef.current.labels,
        measurementRef.current,
        buildTransform(appRef.current, latestFrameRef.current, viewStateRef.current),
      );
    }
    refreshPinnedInspection();
  };

  const updateMeasurement = (nextMeasurement: MeasurementState) => {
    measurementRef.current = nextMeasurement;
    setMeasurement(nextMeasurement);
    redraw();
  };

  const clearMeasurement = () => {
    updateMeasurement({
      enabled: measurementRef.current.enabled,
      segments: [],
      start: null,
      preview: null,
    });
  };

  const updateViewState = (nextState: EgoViewState) => {
    const zoom = clamp(nextState.zoom, minZoom, maxZoom);
    viewStateRef.current = { ...nextState, zoom };
    setViewZoom(zoom);
    redraw();
  };

  const zoomAt = (screenX: number, screenY: number, factor: number) => {
    const app = appRef.current;
    if (app == null) {
      return;
    }
    const transform = buildTransform(app, latestFrameRef.current, viewStateRef.current);
    const nextZoom = clamp(viewStateRef.current.zoom * factor, minZoom, maxZoom);
    const anchor = screenToEgoLocal(screenX, screenY, transform);
    const nextScale = transform.baseScale * nextZoom;
    updateViewState(zoomEgoView(viewStateRef.current, {
      zoom: nextZoom,
      anchorX: anchor.x,
      anchorY: anchor.y,
      screenX,
      screenY,
      originX: transform.originX,
      originY: transform.originY,
      nextScale,
    }));
  };

  const resetView = () => {
    updateViewState(recenterEgoView(viewStateRef.current));
  };

  useImperativeHandle(ref, () => ({
    recenterOnEgo: resetView,
  }));

  const updatePredictionTime = (nextTimeSec: number) => {
    const maxTime = predictionTimeMax(latestFrameRef.current);
    const clamped = clamp(nextTimeSec, 0, Math.max(0, maxTime));
    predictionTimeRef.current = clamped;
    setPredictionTimeSec(clamped);
    redraw();
  };

  const applyTimeDomainHorizon = (horizonSec: number) => {
    const nextHorizon = Math.max(0, horizonSec);
    timeDomainHorizonRef.current = nextHorizon;
    setTimeDomainHorizonSec(nextHorizon);
    redraw();
  };

  const inspectAt = (clientX: number, clientY: number, pin: boolean) => {
    const host = hostRef.current;
    const app = appRef.current;
    if (host == null || app == null) {
      return;
    }
    const rect = host.getBoundingClientRect();
    const screenX = clientX - rect.left;
    const screenY = clientY - rect.top;
    const target = inspectFrameAt(
      app,
      latestFrameRef.current,
      latestInfoFrameRef.current,
      latestLayersRef.current,
      viewStateRef.current,
      latestIsPlayingRef.current,
      predictionTimeRef.current,
      screenX,
      screenY,
    );
    if (pin) {
      applyPinnedInspection(target, target != null);
      return;
    }
    if (!pinnedInspectionRef.current) {
      inspectionRef.current = target;
      setInspection(target);
    }
  };

  useEffect(() => {
    const host = hostRef.current;
    if (host == null) {
      return;
    }

    let disposed = false;
    const app = new Application();

    void app
      .init({
        antialias: true,
        background: "#f6f8fb",
        resizeTo: host,
      })
      .then(() => {
        if (disposed) {
          app.destroy();
          return;
        }
        host.appendChild(app.canvas);
        const nextLayers: PixiLayers = {
          grid: new Graphics(),
          lane: new Graphics(),
          refLines: new Graphics(),
          lateralEscape: new Graphics(),
          platoon: new Graphics(),
          freespace: new Graphics(),
          planning: new Graphics(),
          yawRatePredictedTrajectory: new Graphics(),
          egoLaneCenterlineTrajectory: new Graphics(),
          egoHistoryPath: new Graphics(),
          leadHistoryPath: new Graphics(),
          egoPredictedTrajectory: new Graphics(),
          egoPredictedTrajectorySamples: new Graphics(),
          coarseEnvelope: new Graphics(),
          egoRegionMap: new Graphics(),
          occInner: new Graphics(),
          occObstacle: new Graphics(),
          occTarget: new Graphics(),
          occStatic: new Graphics(),
          occDynamic: new Graphics(),
          prediction: new Graphics(),
          predictionStep: new Graphics(),
          evidence: new Graphics(),
          ego: new Graphics(),
          measure: new Graphics(),
          takeoverPath: new Graphics(),
          kinematicPredict: new Graphics(),
          labels: new Container(),
        };
        app.stage.addChild(
          nextLayers.grid,
          nextLayers.lane,
          nextLayers.refLines,
          nextLayers.freespace,
          nextLayers.planning,
          nextLayers.egoHistoryPath,
          nextLayers.leadHistoryPath,
          nextLayers.egoPredictedTrajectory,
          nextLayers.egoPredictedTrajectorySamples,
          nextLayers.coarseEnvelope,
          nextLayers.egoRegionMap,
          nextLayers.occInner,
          nextLayers.occObstacle,
          nextLayers.occTarget,
          nextLayers.occStatic,
          nextLayers.occDynamic,
          nextLayers.prediction,
          nextLayers.predictionStep,
          nextLayers.egoLaneCenterlineTrajectory,
          nextLayers.yawRatePredictedTrajectory,
          nextLayers.platoon,
          nextLayers.lateralEscape,
          nextLayers.evidence,
          nextLayers.ego,
          nextLayers.takeoverPath,
          nextLayers.kinematicPredict,
          nextLayers.measure,
          nextLayers.labels,
        );
        appRef.current = app;
        layersRef.current = nextLayers;
        drawFrame(
          app,
          nextLayers,
          latestFrameRef.current,
          latestIsPlayingRef.current,
          latestLayersRef.current,
          viewStateRef.current,
          predictionTimeRef.current,
          selectedLateralEscapeCandidateIdRef.current,
          timeDomainHorizonRef.current,
          latestTakeoverPathOverlayRef.current,
          latestKinematicPredictOverlayRef.current,
        );
        drawMeasurement(
          nextLayers.measure,
          nextLayers.labels,
          measurementRef.current,
          buildTransform(app, latestFrameRef.current, viewStateRef.current),
        );
      });

    const handleWheel = (event: WheelEvent) => {
      event.preventDefault();
      const rect = host.getBoundingClientRect();
      const screenX = event.clientX - rect.left;
      const screenY = event.clientY - rect.top;
      const factor = Math.exp(-event.deltaY * 0.0015);
      zoomAt(screenX, screenY, factor);
    };

    const handlePointerDown = (event: PointerEvent) => {
      if (
        (event.target as Element | null)?.closest(
          ".world-zoom-controls, .world-prediction-controls, .world-measure-controls, .world-inspector",
        )
      ) {
        return;
      }
      const app = appRef.current;
      if (app == null) {
        return;
      }
      const transform = buildTransform(app, latestFrameRef.current, viewStateRef.current);
      if (measurementRef.current.enabled) {
        const rect = host.getBoundingClientRect();
        const point = toWorld(event.clientX - rect.left, event.clientY - rect.top, transform);
        const current = measurementRef.current;
        const nextMeasurement =
          current.start == null
            ? { ...current, start: point, preview: null }
            : {
                ...current,
                segments: [
                  ...current.segments,
                  { start: current.start, end: point },
                ],
                start: null,
                preview: null,
              };
        updateMeasurement(nextMeasurement);
        applyPinnedInspection(null, false);
        return;
      }
      dragRef.current = {
        pointerId: event.pointerId,
        startX: event.clientX,
        startY: event.clientY,
        startCenterX: transform.centerX,
        startCenterY: transform.centerY,
        scale: transform.scale,
        moved: false,
      };
      host.setPointerCapture(event.pointerId);
      host.classList.add("is-panning");
    };

    const handlePointerMove = (event: PointerEvent) => {
      if ((event.target as Element | null)?.closest(".world-inspector")) {
        return;
      }
      const drag = dragRef.current;
      if (measurementRef.current.enabled) {
        if (measurementRef.current.start != null) {
          const app = appRef.current;
          if (app != null) {
            const rect = host.getBoundingClientRect();
            const transform = buildTransform(
              app,
              latestFrameRef.current,
              viewStateRef.current,
            );
            updateMeasurement({
              ...measurementRef.current,
              preview: toWorld(
                event.clientX - rect.left,
                event.clientY - rect.top,
                transform,
              ),
            });
          }
        }
        // Keep object hover inspector while measuring.
        inspectAt(event.clientX, event.clientY, false);
        return;
      }
      if (drag == null || drag.pointerId !== event.pointerId) {
        inspectAt(event.clientX, event.clientY, false);
        return;
      }
      const dx = event.clientX - drag.startX;
      const dy = event.clientY - drag.startY;
      if (Math.hypot(dx, dy) > 3) {
        drag.moved = true;
      }
      updateViewState({
        zoom: viewStateRef.current.zoom,
        centerX: drag.startCenterX - dx / drag.scale,
        centerY: drag.startCenterY + dy / drag.scale,
        followEgo: false,
      });
    };

    const handlePointerUp = (event: PointerEvent) => {
      const drag = dragRef.current;
      if (drag?.pointerId === event.pointerId) {
        dragRef.current = null;
        host.releasePointerCapture(event.pointerId);
        host.classList.remove("is-panning");
        if (!drag.moved) {
          inspectAt(event.clientX, event.clientY, true);
        }
      }
    };

    const handlePointerLeave = (event: PointerEvent) => {
      if (pinnedInspectionRef.current) {
        return;
      }
      const related = event.relatedTarget as Node | null;
      if (related != null && inspectorRef.current?.contains(related)) {
        return;
      }
      setInspection(null);
    };

    const handleResize = () => {
      redraw();
    };
    host.addEventListener("wheel", handleWheel, { passive: false });
    host.addEventListener("pointerdown", handlePointerDown);
    host.addEventListener("pointermove", handlePointerMove);
    host.addEventListener("pointerup", handlePointerUp);
    host.addEventListener("pointercancel", handlePointerUp);
    host.addEventListener("pointerleave", handlePointerLeave);
    window.addEventListener("resize", handleResize);

    return () => {
      disposed = true;
      host.removeEventListener("wheel", handleWheel);
      host.removeEventListener("pointerdown", handlePointerDown);
      host.removeEventListener("pointermove", handlePointerMove);
      host.removeEventListener("pointerup", handlePointerUp);
      host.removeEventListener("pointercancel", handlePointerUp);
      host.removeEventListener("pointerleave", handlePointerLeave);
      window.removeEventListener("resize", handleResize);
      appRef.current?.destroy();
      appRef.current = null;
      layersRef.current = null;
    };
  }, []);

  useEffect(() => {
    predictionTimeRef.current = 0;
    setPredictionTimeSec(0);
    redraw();
  }, [predictionTimeResetToken]);

  useEffect(() => {
    if (isPlaying) {
      predictionTimeRef.current = 0;
      setPredictionTimeSec(0);
    } else {
      const maxTime = predictionTimeMax(frame);
      if (predictionTimeRef.current > maxTime) {
        predictionTimeRef.current = maxTime;
        setPredictionTimeSec(maxTime);
      }
    }
    redraw();
  }, [
    frame,
    isPlaying,
    layers,
    selectedLateralEscapeCandidateId,
    takeoverPathOverlay,
    kinematicPredictOverlay,
  ]);

  return (
    <div className="world-view" ref={hostRef}>
      <VehicleStatePanel frame={infoFrame ?? frame} />
      <div className="world-zoom-controls">
        <button
          onClick={() => {
            const host = hostRef.current;
            if (host != null) {
              zoomAt(host.clientWidth * 0.5, host.clientHeight * 0.5, 1.25);
            }
          }}
          title="zoom in"
          type="button"
        >
          <ZoomIn size={17} />
        </button>
        <button
          onClick={() => {
            const host = hostRef.current;
            if (host != null) {
              zoomAt(host.clientWidth * 0.5, host.clientHeight * 0.5, 0.8);
            }
          }}
          title="zoom out"
          type="button"
        >
          <ZoomOut size={17} />
        </button>
        <button onClick={resetView} title="reset follow view" type="button">
          <Crosshair size={17} />
        </button>
        <button
          onClick={() =>
            updateViewState(resetEgoViewZoom(viewStateRef.current))
          }
          title="reset zoom"
          type="button"
        >
          <RotateCcw size={17} />
        </button>
        <div className="zoom-readout">{Math.round(viewZoom * 100)}%</div>
      </div>
      <div className="world-measure-controls">
        <button
          className={measurement.enabled ? "active" : ""}
          onClick={() =>
            updateMeasurement({
              ...measurementRef.current,
              enabled: !measurementRef.current.enabled,
              preview: null,
            })
          }
          title="measure distance"
          type="button"
        >
          <Ruler size={16} />
        </button>
        <button
          disabled={!hasMeasurementGeometry(measurement)}
          onClick={clearMeasurement}
          title="clear all measurements"
          type="button"
        >
          <X size={16} />
        </button>
        <div className="measure-readout">{measurementReadout(measurement)}</div>
      </div>
      {!isPlaying ? (
        <div className="world-prediction-controls">
          <button
            onClick={() => updatePredictionTime(predictionTimeSec - predictionStepSec)}
            title="previous prediction step"
            type="button"
          >
            <ChevronLeft size={16} />
          </button>
          <button
            onClick={() => updatePredictionTime(0)}
            title="reset prediction time"
            type="button"
          >
            0s
          </button>
          <div className="prediction-time-readout">
            +{predictionTimeSec.toFixed(1)}s
          </div>
          <button
            onClick={() => updatePredictionTime(predictionTimeSec + predictionStepSec)}
            title="next prediction step"
            type="button"
          >
            <ChevronRight size={16} />
          </button>
          <select
            onChange={(event) => setPredictionStepSec(Number(event.target.value))}
            title="prediction step size"
            value={predictionStepSec}
          >
            <option value={0.1}>step 0.1s</option>
            <option value={0.2}>step 0.2s</option>
            <option value={0.5}>step 0.5s</option>
            <option value={1.0}>step 1.0s</option>
          </select>
          <select
            onChange={(event) =>
              applyTimeDomainHorizon(Number(event.target.value))
            }
            title="trajectory / velocity line length = v × t (default 4s)"
            value={timeDomainHorizonSec}
          >
            {TIME_DOMAIN_OPTIONS_SEC.map((sec) => (
              <option key={sec} value={sec}>
                轨迹 {sec}s (v×t)
              </option>
            ))}
          </select>
        </div>
      ) : null}
      {inspection != null ? (
        <div
          className={`world-inspector${inspectionPinned ? " is-pinned" : ""}`}
          ref={inspectorRef}
          style={{
            left: `${inspectorPos.left}px`,
            top: `${inspectorPos.top}px`,
          }}
          onPointerDown={(event) => event.stopPropagation()}
        >
          <div className="world-inspector-head">
            <span
              className="world-inspector-swatch"
              style={{ background: inspection.color }}
            />
            <div>
              <div className="world-inspector-kind">{inspection.kind}</div>
              <div className="world-inspector-title">{inspection.title}</div>
            </div>
            <button
              className={`world-inspector-pin${inspectionPinned ? " is-pinned" : ""}`}
              onClick={togglePinnedInspection}
              title={inspectionPinned ? "取消钉住" : "钉住常显"}
              type="button"
            >
              <Pin
                size={14}
                fill={inspectionPinned ? "currentColor" : "none"}
              />
            </button>
          </div>
          <dl className="world-inspector-kv">
            {inspection.fields.map((field) => (
              <div key={`${field.label}-${field.value}`}>
                <dt>{field.label}</dt>
                <dd>{field.value}</dd>
              </div>
            ))}
          </dl>
        </div>
      ) : null}
      <div className="world-legend-stack">
      {legendGroups.map((group) => {
        const legendItems = group.items;
        const collapsed = group.id === "obstacle" ? obstacleLegendCollapsed : legendCollapsed;
        const toggle = group.id === "obstacle" ? setObstacleLegendCollapsed : setLegendCollapsed;
        return legendItems.length > 0 ? (
        <div
          key={group.id}
          className={`world-legend${collapsed ? " is-collapsed" : ""}`}
          aria-label={group.title}
        >
          <button
            className="world-legend-toggle"
            onClick={() => toggle((value) => !value)}
            title={`${collapsed ? "展开" : "折叠"}${group.title}`}
            aria-expanded={!collapsed}
            type="button"
          >
            <span className="world-legend-title">{group.title}</span>
            {collapsed ? (
              <span className="world-legend-count">{legendItems.length}</span>
            ) : null}
            {collapsed ? (
              <ChevronRight size={12} />
            ) : (
              <ChevronDown size={12} />
            )}
          </button>
          {collapsed ? null : (
            <ul className="world-legend-list">
              {legendItems.map((item) => (
                <li key={item.label} title={item.label}>
                  <svg
                    aria-hidden
                    className="world-legend-sample"
                    height="10"
                    viewBox="0 0 36 10"
                    width="36"
                  >
                    {item.style === "dots" ? (
                      [5, 13, 21, 29].map((x) => (
                        <circle
                          cx={x}
                          cy={5}
                          fill={item.color}
                          key={x}
                          r={1.7}
                        />
                      ))
                    ) : null}
                    {item.style === "thick-dots" ? (
                      [5, 14, 23, 32].map((x) => (
                        <circle
                          cx={x}
                          cy={5}
                          fill={item.color}
                          key={x}
                          r={2.4}
                        />
                      ))
                    ) : null}
                    {item.style === "line" ? (
                      <line
                        stroke={item.color}
                        strokeLinecap="round"
                        strokeWidth={3}
                        x1={2}
                        x2={34}
                        y1={5}
                        y2={5}
                      />
                    ) : null}
                    {item.style === "dashed-line" ? (
                      <line
                        stroke={item.color}
                        strokeDasharray="8 4"
                        strokeLinecap="round"
                        strokeWidth={3.5}
                        x1={2}
                        x2={34}
                        y1={5}
                        y2={5}
                      />
                    ) : null}
                    {item.style === "thin-line" ? (
                      <line
                        stroke={item.color}
                        strokeLinecap="round"
                        strokeWidth={1.8}
                        x1={2}
                        x2={34}
                        y1={5}
                        y2={5}
                      />
                    ) : null}
                    {item.style === "thick-line" ? (
                      <line
                        stroke={item.color}
                        strokeLinecap="round"
                        strokeWidth={4}
                        x1={2}
                        x2={34}
                        y1={5}
                        y2={5}
                      />
                    ) : null}
                    {item.style === "thick-line-dots" ? (
                      <>
                        <line
                          stroke={item.color}
                          strokeLinecap="round"
                          strokeWidth={4.2}
                          x1={2}
                          x2={34}
                          y1={5}
                          y2={5}
                        />
                        {[5, 18, 31].map((x) => (
                          <circle
                            cx={x}
                            cy={5}
                            fill={item.color}
                            key={x}
                            r={x === 31 ? 2.3 : 1.8}
                            stroke="#fff"
                            strokeWidth={0.6}
                          />
                        ))}
                      </>
                    ) : null}
                  </svg>
                  <span>{item.label}</span>
                </li>
              ))}
            </ul>
          )}
        </div>
      ) : null;
      })}
      </div>
      {frames.length > 0 ? (
        <ActionRequestCurvesPanel
          currentIndex={currentIndex}
          frames={frames}
          onSelectFrame={onSelectFrame}
        />
      ) : null}
    </div>
  );
});
