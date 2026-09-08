export interface CartesianPoint {
  x: number;
  y: number;
}

export interface EgoViewPose extends CartesianPoint {
  heading: number;
}

export function worldToEgoLocal(
  point: CartesianPoint,
  ego: EgoViewPose,
): CartesianPoint {
  const dx = point.x - ego.x;
  const dy = point.y - ego.y;
  const cosine = Math.cos(ego.heading);
  const sine = Math.sin(ego.heading);
  return {
    x: cosine * dx + sine * dy,
    y: -sine * dx + cosine * dy,
  };
}

export function egoLocalToWorld(
  point: CartesianPoint,
  ego: EgoViewPose,
): CartesianPoint {
  const cosine = Math.cos(ego.heading);
  const sine = Math.sin(ego.heading);
  return {
    x: ego.x + cosine * point.x - sine * point.y,
    y: ego.y + sine * point.x + cosine * point.y,
  };
}

function finiteNumber(value: number | null | undefined): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

/**
 * Debug ego.x/y/heading are vehicle-origin (usually 0). History paths are stored
 * in localization/world frame; the last ego_history point is the current ego
 * world pose used to project history into the view frame.
 */
export function resolveEgoWorldPoseFromDebugFrame(frame: {
  ego?: {
    valid?: boolean;
    x?: number | null;
    y?: number | null;
    heading?: number | null;
  } | null;
  ego_history_path?: {
    points?: Array<{
      x?: number | null;
      y?: number | null;
      theta?: number | null;
    }> | null;
  } | null;
} | null | undefined): EgoViewPose | null {
  if (frame == null) {
    return null;
  }
  const history = frame.ego_history_path?.points ?? [];
  if (history.length > 0) {
    const last = history[history.length - 1];
    const x = finiteNumber(last?.x);
    const y = finiteNumber(last?.y);
    const heading = finiteNumber(last?.theta);
    if (x != null && y != null) {
      return { x, y, heading: heading ?? 0 };
    }
  }
  const x = finiteNumber(frame.ego?.x);
  const y = finiteNumber(frame.ego?.y);
  const heading = finiteNumber(frame.ego?.heading);
  if (frame.ego?.valid === true && x != null && y != null) {
    return { x, y, heading: heading ?? 0 };
  }
  return null;
}

/** Project world/localization history points into the current ego-local view. */
export function historyPointsToEgoView(
  points: Array<{ x?: number | null; y?: number | null }> | null | undefined,
  egoWorld: EgoViewPose | null,
): CartesianPoint[] {
  if (points == null || points.length === 0) {
    return [];
  }
  const mapped: CartesianPoint[] = [];
  for (const point of points) {
    const x = finiteNumber(point.x);
    const y = finiteNumber(point.y);
    if (x == null || y == null) {
      continue;
    }
    mapped.push(
      egoWorld == null ? { x, y } : worldToEgoLocal({ x, y }, egoWorld),
    );
  }
  return mapped;
}
