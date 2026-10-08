import type {
  CollisionInfoDebug,
  OccPolygonDebug,
  ObstacleDebug,
  ObstacleRegionDebug,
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

function formatMetricPair(
  first: number | null | undefined,
  second: number | null | undefined,
  digits = 2,
  unit = "",
): string {
  return formatMetricTuple([first, second], digits, unit);
}

function formatMetricTuple(
  values: Array<number | null | undefined>,
  digits = 2,
  unit = "",
): string {
  const rendered = values.map((value) => formatMetric(value, digits));
  if (rendered.every((value) => value === "-")) {
    return "-";
  }
  const pair = `(${rendered.join(", ")})`;
  return unit === "" ? pair : `${pair} ${unit}`;
}

function formatValue(value: unknown): string {
  if (value == null || value === "") {
    return "-";
  }
  return String(value);
}

/** EmObstacle.fusion_state bitmask: 1=fuod, 2=radar, 4=lod, 8=occ, 16=v2v, 32=camera. */
export function fusionStateLabel(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  const n = Math.trunc(Number(value));
  if (n === 0) {
    return "0 (reserve)";
  }
  if (n === 63) {
    return "63 (全部传感器)";
  }
  const parts: string[] = [];
  if (n & 1) {
    parts.push("fuod");
  }
  if (n & 2) {
    parts.push("radar");
  }
  if (n & 4) {
    parts.push("lod");
  }
  if (n & 8) {
    parts.push("occ");
  }
  if (n & 16) {
    parts.push("v2v");
  }
  if (n & 32) {
    parts.push("camera");
  }
  if (parts.length === 0) {
    return String(n);
  }
  if (parts.length === 1) {
    return `${n} (仅${parts[0]})`;
  }
  return `${n} (${parts.join("+")})`;
}

/** EmObstacle.is_debug_obstacle: 0=reserve, 1=主功能目标, 2=被过滤目标. */
export function isDebugObstacleLabel(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  const n = Math.trunc(Number(value));
  const names: Record<number, string> = {
    0: "reserve",
    1: "原有的主功能目标",
    2: "被过滤掉的目标",
  };
  return names[n] != null ? `${n} (${names[n]})` : String(n);
}

/** Active ego-region flags for prediction obstacles (raw JSONL). */
export function obstacleRegionLabel(
  region: ObstacleRegionDebug | null | undefined,
): string {
  if (region == null) {
    return "-";
  }
  const names: Array<keyof ObstacleRegionDebug> = [
    "front_driving_area",
    "front_blind_area",
    "ego_body_area",
    "ego_rear_area",
    "ego_left_area",
    "ego_right_area",
    "ego_left_high_risk_area",
    "ego_right_high_risk_area",
    "left_crossing_area",
    "right_crossing_area",
    "left_front_cut_in_area",
    "right_front_cut_in_area",
  ];
  const active = names.filter((name) => region[name] === true);
  return active.length > 0 ? active.join("+") : "-";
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
    {
      label: "coll_stage",
      value: formatValue(collision.decision_stage),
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
      {
        label: "(coll_x,coll_y,coll_s)",
        value: formatMetricTuple(
          [collision.collision_x, collision.collision_y, collision.path_s],
          2,
          "m",
        ),
      },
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
      label: "virtual",
      value: polygon.is_virtual === true ? "yes" : "no",
    },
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

function drawnTrajectorySourceLabel(obstacle: ObstacleDebug): string {
  const trajs = obstacle.prediction_trajectories ?? [];
  if (trajs.some((trajectory) => (trajectory.points ?? []).length > 0)) {
    return "prediction";
  }
  return "kinematic fallback";
}

function obstacleTrajectorySourceLabel(
  obstacle: ObstacleDebug,
  useKinematicTrajectory?: boolean | null,
): string {
  if (useKinematicTrajectory === true) {
    return "kinematic(v,a)";
  }
  if (useKinematicTrajectory === false) {
    const trajs = obstacle.prediction_trajectories ?? [];
    return trajs.length === 0 ? "kinematic(v,a) fallback" : "prediction";
  }
  return drawnTrajectorySourceLabel(obstacle);
}

export function obstacleInfoFields(
  obstacle: ObstacleDebug,
  extras: InspectionField[] = [],
  options: { useKinematicTrajectory?: boolean | null } = {},
): InspectionField[] {
  return [
    ...extras,
    { label: "id", value: formatValue(obstacle.id) },
    {
      label: "virtual",
      value: obstacle.is_virtual === true ? "yes" : "no",
    },
    {
      label: "自车车道内",
      value: obstacle.is_in_ego_lane === true ? "是" : "否",
    },
    { label: "class", value: formatValue(obstacle.classification) },
    { label: "region", value: obstacleRegionLabel(obstacle.region) },
    {
      label: "fusion_state",
      value: fusionStateLabel(obstacle.fusion_state),
    },
    {
      label: "is_debug_obstacle",
      value: isDebugObstacleLabel(obstacle.is_debug_obstacle),
    },
    { label: "type", value: formatValue(obstacle.type) },
    { label: "sub_type", value: formatValue(obstacle.sub_type) },
    { label: "(x,y)", value: formatMetricPair(obstacle.x, obstacle.y, 2, "m") },
    { label: "(s,l)", value: formatMetricPair(obstacle.s, obstacle.l, 2, "m") },
    {
      label: "(s_dot,l_dot)",
      value: formatMetricPair(obstacle.s_dot, obstacle.l_dot, 2, "m/s"),
    },
    { label: "heading", value: formatMetric(obstacle.heading, 3, "rad") },
    {
      label: "speed",
      value: formatMetric(
        Math.hypot(finite(obstacle.vx) ?? 0, finite(obstacle.vy) ?? 0),
        2,
        "m/s",
      ),
    },
    {
      label: "(vx,vy)",
      value: formatMetricPair(obstacle.vx, obstacle.vy, 2, "m/s"),
    },
    {
      label: "v_source",
      value: formatValue(obstacle.velocity_source),
    },
    {
      label: "(native_vx,vy)",
      value: formatMetricPair(obstacle.native_vx, obstacle.native_vy, 2, "m/s"),
    },
    {
      label: "(kalman_vx,vy)",
      value: formatMetricPair(obstacle.kalman_vx, obstacle.kalman_vy, 2, "m/s"),
    },
    {
      label: "(fitted_vx,vy)",
      value: formatMetricPair(obstacle.fitted_vx, obstacle.fitted_vy, 2, "m/s"),
    },
    {
      label: "fitted_heading",
      value: formatMetric(obstacle.fitted_heading, 3, "rad"),
    },
    {
      label: "has_fitted",
      value:
        obstacle.has_fitted_velocity == null
          ? "-"
          : String(obstacle.has_fitted_velocity),
    },
    {
      label: "history_n",
      value: String((obstacle.history_ego_frame ?? []).length),
    },
    {
      label: "has_acceleration",
      value:
        obstacle.has_acceleration == null
          ? "-"
          : String(obstacle.has_acceleration),
    },
    {
      label: "(ax,ay)",
      value: formatMetricPair(obstacle.ax, obstacle.ay, 2, "m/s2"),
    },
    {
      label: "(ax_rel,ay_rel)",
      value: formatMetricPair(
        obstacle.accel_x_rel,
        obstacle.accel_y_rel,
        2,
        "m/s2",
      ),
    },
    {
      label: "raw_speed",
      value:
        obstacle.raw_vx == null && obstacle.raw_vy == null
          ? "-"
          : formatMetric(
              Math.hypot(finite(obstacle.raw_vx) ?? 0, finite(obstacle.raw_vy) ?? 0),
              2,
              "m/s",
            ),
    },
    {
      label: "(raw_vx,raw_vy)",
      value: formatMetricPair(obstacle.raw_vx, obstacle.raw_vy, 2, "m/s"),
    },
    {
      label: "raw_has_acceleration",
      value:
        obstacle.raw_has_acceleration == null
          ? "-"
          : String(obstacle.raw_has_acceleration),
    },
    {
      label: "(raw_ax,raw_ay)",
      value:
        obstacle.raw_has_acceleration === true
          ? formatMetricPair(obstacle.raw_ax, obstacle.raw_ay, 2, "m/s2")
          : "-",
    },
    {
      label: "(length,width)",
      value: formatMetricPair(obstacle.length, obstacle.width, 2, "m"),
    },
    {
      label: "polygon_points",
      value: String((obstacle.polygon_points ?? []).length),
    },
    {
      label: "trajectories",
      value: String((obstacle.prediction_trajectories ?? []).length),
    },
    {
      label: "collision_traj",
      value: obstacleTrajectorySourceLabel(
        obstacle,
        options.useKinematicTrajectory,
      ),
    },
    {
      label: "drawn_traj",
      value: drawnTrajectorySourceLabel(obstacle),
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
