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
