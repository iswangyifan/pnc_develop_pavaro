import type {
  CollisionInfoDebug,
  OccPolygonDebug,
  ObstacleDebug,
} from "../data/debugFrame";

export interface InspectionField {
  label: string;
  value: string;
}

function finite(value: number | null | undefined): number | null {
  return Number.isFinite(value) ? Number(value) : null;
}

function formatMetric(
  value: number | null | undefined,
  digits = 2,
  unit = "",
): string {
  const numeric = finite(value);
  if (numeric == null || Math.abs(numeric) > 1.0e8) {
    return "-";
  }
  const rendered = numeric.toFixed(digits);
  return unit === "" ? rendered : `${rendered}${unit}`;
}

function formatValue(value: unknown): string {
  if (value == null || value === "") {
    return "-";
  }
  return String(value);
}

function collisionInfoFields(
  collision: CollisionInfoDebug | null | undefined,
): InspectionField[] {
  if (collision == null) {
    return [{ label: "collision", value: "-" }];
  }
  const fields: InspectionField[] = [
    {
      label: "evaluated",
      value: collision.evaluated == null ? "-" : String(collision.evaluated),
    },
    {
      label: "colliding",
      value:
        collision.has_collision == null
          ? "-"
          : String(collision.has_collision),
    },
  ];
  if (collision.has_collision) {
    fields.push(
      { label: "coll_ttc", value: formatMetric(collision.ttc_sec, 2, "s") },
      {
        label: "coll_region",
        value: formatValue(collision.contact_region),
      },
      { label: "coll_body", value: formatValue(collision.contact_body) },
      { label: "coll_x", value: formatMetric(collision.collision_x, 2, "m") },
      { label: "coll_y", value: formatMetric(collision.collision_y, 2, "m") },
      { label: "coll_s", value: formatMetric(collision.path_s, 2, "m") },
    );
  }
  return fields;
}

export function occPolygonInfoFields(
  polygon: OccPolygonDebug,
  extras: InspectionField[] = [],
): InspectionField[] {
  return [
    ...extras,
    { label: "source", value: formatValue(polygon.source) },
    { label: "id", value: polygon.has_id ? formatValue(polygon.id) : "-" },
    {
      label: "class",
      value:
        polygon.is_static == null
          ? "-"
          : polygon.is_static
            ? "static"
            : "dynamic",
    },
    {
      label: "speed",
      value: polygon.has_velocity
        ? formatMetric(
            Math.hypot(finite(polygon.vx) ?? 0, finite(polygon.vy) ?? 0),
            2,
            "m/s",
          )
        : "-",
    },
    {
      label: "vx",
      value: polygon.has_velocity ? formatMetric(polygon.vx, 2, "m/s") : "-",
    },
    {
      label: "vy",
      value: polygon.has_velocity ? formatMetric(polygon.vy, 2, "m/s") : "-",
    },
    { label: "type", value: formatValue(polygon.type) },
    { label: "sub_type", value: formatValue(polygon.sub_type) },
    {
      label: "tracking",
      value: formatMetric(polygon.tracking_time, 2, "s"),
    },
    { label: "points", value: String(polygon.points?.length ?? 0) },
    ...collisionInfoFields(polygon.collision_info),
  ];
}

export function obstacleInfoFields(
  obstacle: ObstacleDebug,
  extras: InspectionField[] = [],
): InspectionField[] {
  return [
    ...extras,
    { label: "id", value: formatValue(obstacle.id) },
    { label: "class", value: formatValue(obstacle.classification) },
    { label: "type", value: formatValue(obstacle.type) },
    { label: "sub_type", value: formatValue(obstacle.sub_type) },
    { label: "x", value: formatMetric(obstacle.x, 2, "m") },
    { label: "y", value: formatMetric(obstacle.y, 2, "m") },
    { label: "heading", value: formatMetric(obstacle.heading, 3, "rad") },
    {
      label: "speed",
      value: formatMetric(
        Math.hypot(finite(obstacle.vx) ?? 0, finite(obstacle.vy) ?? 0),
        2,
        "m/s",
      ),
    },
    { label: "vx", value: formatMetric(obstacle.vx, 2, "m/s") },
    { label: "vy", value: formatMetric(obstacle.vy, 2, "m/s") },
    { label: "length", value: formatMetric(obstacle.length, 2, "m") },
    { label: "width", value: formatMetric(obstacle.width, 2, "m") },
    {
      label: "trajectories",
      value: String((obstacle.prediction_trajectories ?? []).length),
    },
    {
      label: "tracking",
      value: formatMetric(obstacle.tracking_time, 2, "s"),
    },
    ...collisionInfoFields(obstacle.collision_info),
  ];
}

export function rawOccPolygonAtIndex(
  infoFrame: SafetyGuardianDebugFrameLike | null,
  list: "occ_polygons" | "processed_occ_polygons" | "static_occ_polygons" | "dynamic_occ_polygons",
  index: number,
): OccPolygonDebug | null {
  if (infoFrame == null) {
    return null;
  }
  const polygons =
    list === "occ_polygons"
      ? infoFrame.occ_polygons
      : list === "processed_occ_polygons"
        ? infoFrame.processed_occ_polygons
        : list === "static_occ_polygons"
          ? infoFrame.static_occ_polygons
          : infoFrame.dynamic_occ_polygons;
  return polygons?.[index] ?? null;
}

export function rawObstacleById(
  infoFrame: SafetyGuardianDebugFrameLike | null,
  obstacleId: number,
): ObstacleDebug | null {
  if (infoFrame == null) {
    return null;
  }
  return (
    infoFrame.prediction_obstacles.find((obstacle) => obstacle.id === obstacleId) ??
    null
  );
}

interface SafetyGuardianDebugFrameLike {
  occ_polygons: OccPolygonDebug[];
  processed_occ_polygons?: OccPolygonDebug[];
  static_occ_polygons?: OccPolygonDebug[];
  dynamic_occ_polygons?: OccPolygonDebug[];
  prediction_obstacles: ObstacleDebug[];
}
