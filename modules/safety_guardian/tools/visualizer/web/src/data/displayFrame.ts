import type {
  OccPolygonDebug,
  ObstacleDebug,
  PlatoonObjectDebug,
  Point2D,
  PredictionTrajectoryDebug,
  SafetyGuardianDebugFrame,
  TrajectoryPointDebug,
  TrajectorySeriesDebug,
} from "./debugFrame";

export type DisplayFrameStatus =
  | "world"
  | "vehicle_to_world"
  | "ego_unavailable";

export interface DisplayFrameResult {
  frame: SafetyGuardianDebugFrame;
  status: DisplayFrameStatus;
  message: string;
}

interface EgoPose {
  x: number;
  y: number;
  heading: number;
}

function finite(value: number | null | undefined): number | null {
  return Number.isFinite(value) ? Number(value) : null;
}

function egoPose(frame: SafetyGuardianDebugFrame): EgoPose | null {
  const x = finite(frame.ego.x);
  const y = finite(frame.ego.y);
  const heading = finite(frame.ego.heading);
  return frame.ego.valid === true && x != null && y != null && heading != null
    ? { x, y, heading }
    : null;
}

function normalizeAngle(angle: number): number {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

/** Keep consecutive headings continuous across the ±π seam. */
function unwrapHeadingSequence(
  headings: Array<number | null | undefined>,
): Array<number | null | undefined> {
  if (headings.length === 0) {
    return headings;
  }
  const unwrapped: Array<number | null | undefined> = [headings[0]];
  for (let index = 1; index < headings.length; ++index) {
    const previous = unwrapped[index - 1];
    const current = headings[index];
    if (
      previous == null ||
      !Number.isFinite(previous) ||
      current == null ||
      !Number.isFinite(current)
    ) {
      unwrapped.push(current);
      continue;
    }
    unwrapped.push(previous + normalizeAngle(current - previous));
  }
  return unwrapped;
}

function pointToWorld(point: Point2D, pose: EgoPose): Point2D {
  const x = finite(point.x);
  const y = finite(point.y);
  if (x == null || y == null) {
    return { ...point };
  }
  const cosine = Math.cos(pose.heading);
  const sine = Math.sin(pose.heading);
  return {
    x: pose.x + cosine * x - sine * y,
    y: pose.y + sine * x + cosine * y,
  };
}

function pointsToWorld(points: Point2D[] | undefined, pose: EgoPose): Point2D[] {
  return (points ?? []).map((point) => pointToWorld(point, pose));
}

function headingToWorld(value: number | null | undefined, pose: EgoPose): number | null {
  const heading = finite(value);
  return heading == null ? value ?? null : normalizeAngle(heading + pose.heading);
}

function velocityToWorld(
  vx: number | null | undefined,
  vy: number | null | undefined,
  pose: EgoPose,
): { vx: number | null; vy: number | null } {
  const x = finite(vx);
  const y = finite(vy);
  if (x == null || y == null) {
    return { vx: x, vy: y };
  }
  const cosine = Math.cos(pose.heading);
  const sine = Math.sin(pose.heading);
  return {
    vx: cosine * x - sine * y,
    vy: sine * x + cosine * y,
  };
}

function trajectoryToWorld(
  trajectory: PredictionTrajectoryDebug,
  pose: EgoPose,
): PredictionTrajectoryDebug {
  const worldPoints = trajectory.points.map((point) => {
    const world = pointToWorld(point, pose);
    return {
      ...point,
      ...world,
      theta: headingToWorld(point.theta, pose),
    };
  });
  const unwrappedThetas = unwrapHeadingSequence(
    worldPoints.map((point) => point.theta),
  );
  return {
    ...trajectory,
    points: worldPoints.map((point, index) => ({
      ...point,
      theta: unwrappedThetas[index] ?? point.theta,
    })),
  };
}

function trajectoryPointToWorld(
  point: TrajectoryPointDebug,
  pose: EgoPose,
): TrajectoryPointDebug {
  const world = pointToWorld(point, pose);
  return {
    ...point,
    ...world,
    theta: headingToWorld(point.theta, pose),
  };
}

function planningTrajectoryToWorldUnwrapped(
  points: TrajectoryPointDebug[] | undefined,
  pose: EgoPose,
): TrajectoryPointDebug[] | undefined {
  if (points == null) {
    return points;
  }
  const worldPoints = points.map((point) => trajectoryPointToWorld(point, pose));
  const unwrappedThetas = unwrapHeadingSequence(
    worldPoints.map((point) => point.theta),
  );
  return worldPoints.map((point, index) => ({
    ...point,
    theta: unwrappedThetas[index] ?? point.theta,
  }));
}

function trajectorySeriesToDisplayWorld(
  trajectory: TrajectorySeriesDebug | undefined,
  pose: EgoPose,
): TrajectorySeriesDebug | undefined {
  if (
    trajectory == null ||
    trajectory.coordinate_frame !== "EGO_VEHICLE" ||
    trajectory.points == null
  ) {
    return trajectory;
  }
  const worldPoints = planningTrajectoryToWorldUnwrapped(
    trajectory.points,
    pose,
  ) ?? trajectory.points;
  return {
    ...trajectory,
    coordinate_frame: "WORLD",
    points: worldPoints.map((point, index) => ({
      ...point,
      tractor_polygon: pointsToWorld(
        trajectory.points?.[index]?.tractor_polygon,
        pose,
      ),
      trailer_polygon: pointsToWorld(
        trajectory.points?.[index]?.trailer_polygon,
        pose,
      ),
    })),
  };
}

function finitePoints(points: Point2D[]): Point2D[] {
  return points.filter((point) => finite(point.x) != null && finite(point.y) != null);
}

function looksVehicleFrameTrajectory(
  points: Point2D[] | undefined,
  pose: EgoPose,
): boolean {
  const validPoints = finitePoints(points ?? []);
  if (validPoints.length === 0) {
    return false;
  }
  const egoMagnitude = Math.hypot(pose.x, pose.y);
  // Near the map origin, vehicle-frame and world-frame near-field coincide.
  if (egoMagnitude < 1.0e-3) {
    return false;
  }
  const sampleCount = Math.min(validPoints.length, 12);
  let localLikeCount = 0;
  for (let index = 0; index < sampleCount; ++index) {
    const point = validPoints[index];
    const x = finite(point.x) ?? 0;
    const y = finite(point.y) ?? 0;
    const pointMagnitude = Math.hypot(x, y);
    const distanceToEgo = Math.hypot(x - pose.x, y - pose.y);
    // Planning in vehicle frame sits near the vehicle origin while ego pose is
    // elsewhere. Relative gap covers both local ENU (|ego|~tens, e.g. ~19m)
    // and UTM. Avoid a hard 20m floor — that missed frames where |ego|≈19.
    if (
      pointMagnitude < 500.0 &&
      distanceToEgo > Math.max(5.0, egoMagnitude * 0.5) &&
      distanceToEgo > pointMagnitude + 5.0
    ) {
      localLikeCount += 1;
    }
  }
  return localLikeCount >= Math.ceil(sampleCount * 0.6);
}

function planningTrajectoryToDisplayWorld(
  points: TrajectoryPointDebug[] | undefined,
  pose: EgoPose,
): TrajectoryPointDebug[] | undefined {
  if (points == null || !looksVehicleFrameTrajectory(points, pose)) {
    return points;
  }
  return planningTrajectoryToWorldUnwrapped(points, pose);
}

function egoPredictedPathToDisplayWorld(
  points: NonNullable<SafetyGuardianDebugFrame["ego_predicted_trajectory"]>["path_points"],
  pose: EgoPose,
): NonNullable<SafetyGuardianDebugFrame["ego_predicted_trajectory"]>["path_points"] {
  if (points == null || !looksVehicleFrameTrajectory(points, pose)) {
    return points;
  }
  const worldPoints = points.map((point) => ({
    ...point,
    ...pointToWorld(point, pose),
    theta: headingToWorld(point.theta, pose),
    theta_sub: headingToWorld(point.theta_sub, pose),
  }));
  const unwrappedThetas = unwrapHeadingSequence(
    worldPoints.map((point) => point.theta),
  );
  return worldPoints.map((point, index) => ({
    ...point,
    theta: unwrappedThetas[index] ?? point.theta,
  }));
}

function egoPredictedTrajectoryToDisplayWorld(
  path: SafetyGuardianDebugFrame["ego_predicted_trajectory"],
  pose: EgoPose,
): SafetyGuardianDebugFrame["ego_predicted_trajectory"] {
  if (path == null) {
    return path;
  }
  const pathPoints = egoPredictedPathToDisplayWorld(path.path_points, pose);
  const samples = path.trajectory_samples?.map((sample) => ({
    ...sample,
    ...pointToWorld(sample, pose),
    theta: headingToWorld(sample.theta, pose),
    tractor_polygon: pointsToWorld(sample.tractor_polygon, pose),
    mirror_polygon: sample.mirror_polygon?.map((poly) =>
      pointsToWorld(poly, pose),
    ),
    trailer_polygon: pointsToWorld(sample.trailer_polygon, pose),
    tractor_coarse_envelope: pointsToWorld(sample.tractor_coarse_envelope, pose),
    trailer_coarse_envelope: pointsToWorld(sample.trailer_coarse_envelope, pose),
  }));
  if (pathPoints === path.path_points && samples === path.trajectory_samples) {
    return path;
  }
  return {
    ...path,
    path_points: pathPoints,
    trajectory_samples: samples ?? path.trajectory_samples,
  };
}

function obstacleToWorld(obstacle: ObstacleDebug, pose: EgoPose): ObstacleDebug {
  const center = pointToWorld(obstacle, pose);
  const velocity = velocityToWorld(obstacle.vx, obstacle.vy, pose);
  const nativeVelocity = velocityToWorld(obstacle.native_vx, obstacle.native_vy, pose);
  const kalmanVelocity = velocityToWorld(obstacle.kalman_vx, obstacle.kalman_vy, pose);
  const acceleration = velocityToWorld(obstacle.ax, obstacle.ay, pose);
  return {
    ...obstacle,
    ...center,
    heading: headingToWorld(obstacle.heading, pose),
    vx: velocity.vx,
    vy: velocity.vy,
    native_vx: nativeVelocity.vx,
    native_vy: nativeVelocity.vy,
    kalman_vx: kalmanVelocity.vx,
    kalman_vy: kalmanVelocity.vy,
    fitted_heading: headingToWorld(obstacle.fitted_heading, pose),
    ax: acceleration.vx,
    ay: acceleration.vy,
    polygon: pointsToWorld(obstacle.polygon, pose),
    polygon_points: pointsToWorld(obstacle.polygon_points, pose),
    history_ego_frame: pointsToWorld(obstacle.history_ego_frame, pose),
    collision_prediction_trajectories: obstacle.collision_prediction_trajectories?.map((trajectory) =>
      trajectoryToWorld(trajectory, pose),
    ),
    frenet_fit: obstacle.frenet_fit == null ? undefined : {
      ...obstacle.frenet_fit,
      history: obstacle.frenet_fit.history.map((p) => ({ ...p, ...pointToWorld(p, pose) })),
      reference: obstacle.frenet_fit.reference.map((p) => ({ ...p, ...pointToWorld(p, pose) })),
      prediction: obstacle.frenet_fit.prediction.map((p) => ({ ...p, ...pointToWorld(p, pose) })),
    },
    yaw_rate_fit: obstacle.yaw_rate_fit == null ? undefined : {
      ...obstacle.yaw_rate_fit,
      history: obstacle.yaw_rate_fit.history.map((p) => ({ ...p, ...pointToWorld(p, pose) })),
      reference: obstacle.yaw_rate_fit.reference.map((p) => ({ ...p, ...pointToWorld(p, pose) })),
      prediction: obstacle.yaw_rate_fit.prediction.map((p) => ({ ...p, ...pointToWorld(p, pose) })),
    },
    prediction_trajectories: obstacle.prediction_trajectories?.map((trajectory) =>
      trajectoryToWorld(trajectory, pose),
    ),
  };
}

function occPolygonToWorld(polygon: OccPolygonDebug, pose: EgoPose): OccPolygonDebug {
  return {
    ...polygon,
    ...velocityToWorld(polygon.vx, polygon.vy, pose),
    points: pointsToWorld(polygon.points, pose),
  };
}

function platoonObjectToWorld(
  object: PlatoonObjectDebug,
  pose: EgoPose,
): PlatoonObjectDebug {
  const center = pointToWorld(object, pose);
  return {
    ...object,
    ...center,
    heading: headingToWorld(object.heading, pose),
    polygon: pointsToWorld(object.polygon, pose),
    tractor_polygon: pointsToWorld(object.tractor_polygon, pose),
    hitch_point:
      object.hitch_point == null ? object.hitch_point : pointToWorld(object.hitch_point, pose),
    trailer_heading: headingToWorld(object.trailer_heading, pose),
    trailer_polygon: pointsToWorld(object.trailer_polygon, pose),
    prediction_trajectories: object.prediction_trajectories?.map((trajectory) =>
      trajectoryToWorld(trajectory, pose),
    ),
  };
}

function freespaceToWorld(
  freespace: SafetyGuardianDebugFrame["freespace"],
  pose: EgoPose,
): SafetyGuardianDebugFrame["freespace"] {
  if (freespace == null) {
    return freespace;
  }
  return {
    ...freespace,
    samples: (freespace.samples ?? []).map((sample) => {
      const center = pointToWorld(
        { x: sample.x ?? null, y: sample.y ?? null },
        pose,
      );
      return {
        ...sample,
        ...center,
        theta: headingToWorld(sample.theta, pose),
      };
    }),
  };
}

function optionalPointToWorld(
  x: number | null | undefined,
  y: number | null | undefined,
  pose: EgoPose,
): { x: number | null; y: number | null } {
  const world = pointToWorld({ x: x ?? null, y: y ?? null }, pose);
  return { x: finite(world.x), y: finite(world.y) };
}

function collisionEventToWorld(
  event: NonNullable<SafetyGuardianDebugFrame["collision_events"]>[number],
  pose: EgoPose,
): NonNullable<SafetyGuardianDebugFrame["collision_events"]>[number] {
  const contact = optionalPointToWorld(event.contact_x, event.contact_y, pose);
  const ego = optionalPointToWorld(event.ego_x, event.ego_y, pose);
  const obstacle = optionalPointToWorld(event.obstacle_x, event.obstacle_y, pose);
  return {
    ...event,
    contact_x: contact.x ?? event.contact_x,
    contact_y: contact.y ?? event.contact_y,
    ego_x: ego.x ?? event.ego_x,
    ego_y: ego.y ?? event.ego_y,
    ego_heading: headingToWorld(event.ego_heading, pose) ?? event.ego_heading,
    obstacle_x: obstacle.x ?? event.obstacle_x,
    obstacle_y: obstacle.y ?? event.obstacle_y,
    obstacle_heading:
      headingToWorld(event.obstacle_heading, pose) ?? event.obstacle_heading,
  };
}

function riskTriggerToWorld(
  trigger: NonNullable<SafetyGuardianDebugFrame["risk_triggers"]>[number],
  pose: EgoPose,
): NonNullable<SafetyGuardianDebugFrame["risk_triggers"]>[number] {
  const world = optionalPointToWorld(trigger.x, trigger.y, pose);
  return {
    ...trigger,
    x: world.x ?? trigger.x,
    y: world.y ?? trigger.y,
  };
}

function collisionGeometryToWorld(
  frame: SafetyGuardianDebugFrame,
  pose: EgoPose,
): Pick<
  SafetyGuardianDebugFrame,
  "risk_triggers" | "collision_events"
> {
  return {
    risk_triggers: frame.risk_triggers?.map((trigger) =>
      riskTriggerToWorld(trigger, pose),
    ),
    collision_events: frame.collision_events?.map((event) =>
      collisionEventToWorld(event, pose),
    ),
  };
}

function isVehicleFrameEmLane(source: string | null | undefined): boolean {
  return String(source ?? "").startsWith("perception_em_lanes.");
}

export function classifiedOccPolygons(
  frame: SafetyGuardianDebugFrame,
  kind: "static" | "dynamic",
): OccPolygonDebug[] {
  return classifiedOccEntries(frame, kind).map((entry) => entry.polygon);
}

export function classifiedOccEntries(
  frame: SafetyGuardianDebugFrame,
  kind: "static" | "dynamic",
): Array<{ polygon: OccPolygonDebug; index: number; list: "processed_occ_polygons" | "static_occ_polygons" | "dynamic_occ_polygons" }> {
  const processed = frame.processed_occ_polygons;
  if (processed != null && processed.length > 0) {
    return processed
      .map((polygon, index) => ({
        polygon,
        index,
        list: "processed_occ_polygons" as const,
      }))
      .filter(({ polygon }) =>
        kind === "static"
          ? polygon.is_static !== false
          : polygon.is_static === false,
      );
  }
  const list =
    kind === "static"
      ? ("static_occ_polygons" as const)
      : ("dynamic_occ_polygons" as const);
  const legacy =
    kind === "static"
      ? frame.static_occ_polygons ?? []
      : frame.dynamic_occ_polygons ?? [];
  return legacy.map((polygon, index) => ({ polygon, index, list }));
}

function hasVehicleFrameGeometry(frame: SafetyGuardianDebugFrame): boolean {
  return (
    (frame.lane_lines?.some((line) => isVehicleFrameEmLane(line.source)) ?? false) ||
    frame.ego_lane_centerline_trajectory?.coordinate_frame === "EGO_VEHICLE" ||
    frame.prediction_obstacles.length > 0 ||
    frame.occ_polygons.length > 0 ||
    (frame.processed_occ_polygons?.length ?? 0) > 0 ||
    (frame.static_occ_polygons?.length ?? 0) > 0 ||
    (frame.dynamic_occ_polygons?.length ?? 0) > 0 ||
    (frame.platoon_objects?.length ?? 0) > 0
  );
}

// Debug inputs from EM/prediction/OCC/platoon are expressed in the ego vehicle
// frame. Localization / ego polygons are world. Planning is usually world, but
// on this platform it may still be vehicle-frame; the adapter detects that case
// and promotes it for display only.
//
// IMPORTANT: adaptDisplayFrame is for geometry rendering only. OCC / obstacle
// scalar fields shown in the UI must stay on the raw debug frame — see
// ../../PRINCIPLES.md ("OCC / Obstacle 信息必须展示原始值").
export function adaptDisplayFrame(
  rawFrame: SafetyGuardianDebugFrame,
): DisplayFrameResult {
  const pose = egoPose(rawFrame);
  if (pose == null) {
    return {
      frame: rawFrame,
      status: "ego_unavailable",
      message: hasVehicleFrameGeometry(rawFrame)
        ? "Display warning: ego localization is unavailable; vehicle-frame inputs cannot be placed in world coordinates."
        : "Display warning: ego localization is unavailable.",
    };
  }

  if (!hasVehicleFrameGeometry(rawFrame)) {
    const planningTrajectory = planningTrajectoryToDisplayWorld(
      rawFrame.planning_trajectory,
      pose,
    );
    const controlAdjustedPlanningTrajectory = planningTrajectoryToDisplayWorld(
      rawFrame.control_adjusted_planning_trajectory,
      pose,
    );
    const egoPredictedTrajectory = egoPredictedTrajectoryToDisplayWorld(
      rawFrame.ego_predicted_trajectory,
      pose,
    );
    const yawRatePredictedTrajectory = trajectorySeriesToDisplayWorld(
      rawFrame.yaw_rate_predicted_trajectory,
      pose,
    );
    const yawRateConstPredictedTrajectory = trajectorySeriesToDisplayWorld(
      rawFrame.yaw_rate_const_predicted_trajectory,
      pose,
    );
    const egoLaneCenterlineTrajectory = trajectorySeriesToDisplayWorld(
      rawFrame.ego_lane_centerline_trajectory,
      pose,
    );
    const planningConverted =
      planningTrajectory !== rawFrame.planning_trajectory ||
      controlAdjustedPlanningTrajectory !==
        rawFrame.control_adjusted_planning_trajectory ||
      egoPredictedTrajectory !== rawFrame.ego_predicted_trajectory ||
      yawRatePredictedTrajectory !== rawFrame.yaw_rate_predicted_trajectory ||
      yawRateConstPredictedTrajectory !==
        rawFrame.yaw_rate_const_predicted_trajectory ||
      egoLaneCenterlineTrajectory !== rawFrame.ego_lane_centerline_trajectory;
    if (!planningConverted) {
      return {
        frame: rawFrame,
        status: "world",
        message: "Display frame: all visible geometry is already in world coordinates.",
      };
    }
    return {
      frame: {
        ...rawFrame,
        planning_trajectory: planningTrajectory ?? rawFrame.planning_trajectory,
        control_adjusted_planning_trajectory: controlAdjustedPlanningTrajectory,
        ego_predicted_trajectory: egoPredictedTrajectory,
        yaw_rate_predicted_trajectory: yawRatePredictedTrajectory,
        yaw_rate_const_predicted_trajectory: yawRateConstPredictedTrajectory,
        ego_lane_centerline_trajectory: egoLaneCenterlineTrajectory,
        // Collision markers are produced in the same frame as planning.
        ...collisionGeometryToWorld(rawFrame, pose),
      },
      status: "vehicle_to_world",
      message: "Display frame: planning trajectory transformed into ego-localization world coordinates.",
    };
  }

  return {
    frame: {
      ...rawFrame,
      planning_trajectory:
        planningTrajectoryToDisplayWorld(rawFrame.planning_trajectory, pose) ??
        rawFrame.planning_trajectory,
      control_adjusted_planning_trajectory: planningTrajectoryToDisplayWorld(
        rawFrame.control_adjusted_planning_trajectory,
        pose,
      ),
      ego_predicted_trajectory: egoPredictedTrajectoryToDisplayWorld(
        rawFrame.ego_predicted_trajectory,
        pose,
      ),
      yaw_rate_predicted_trajectory: trajectorySeriesToDisplayWorld(
        rawFrame.yaw_rate_predicted_trajectory,
        pose,
      ),
      yaw_rate_const_predicted_trajectory: trajectorySeriesToDisplayWorld(
        rawFrame.yaw_rate_const_predicted_trajectory,
        pose,
      ),
      ego_lane_centerline_trajectory: trajectorySeriesToDisplayWorld(
        rawFrame.ego_lane_centerline_trajectory,
        pose,
      ),
      lane_lines: rawFrame.lane_lines?.map((line) => ({
        ...line,
        points: isVehicleFrameEmLane(line.source)
          ? pointsToWorld(line.points, pose)
          : line.points,
      })),
      prediction_obstacles: rawFrame.prediction_obstacles.map((obstacle) =>
        obstacleToWorld(obstacle, pose),
      ),
      occ_polygons: rawFrame.occ_polygons.map((polygon) =>
        occPolygonToWorld(polygon, pose),
      ),
      processed_occ_polygons: rawFrame.processed_occ_polygons?.map((polygon) =>
        occPolygonToWorld(polygon, pose),
      ),
      static_occ_polygons: rawFrame.static_occ_polygons?.map((polygon) =>
        occPolygonToWorld(polygon, pose),
      ),
      dynamic_occ_polygons: rawFrame.dynamic_occ_polygons?.map((polygon) =>
        occPolygonToWorld(polygon, pose),
      ),
      freespace: freespaceToWorld(rawFrame.freespace, pose),
      platoon_objects: rawFrame.platoon_objects?.map((object) =>
        platoonObjectToWorld(object, pose),
      ),
      ...collisionGeometryToWorld(rawFrame, pose),
    },
    status: "vehicle_to_world",
    message: "Display frame: EM lanes, prediction, OCC, and platoon vehicle coordinates transformed into ego-localization world coordinates.",
  };
}
