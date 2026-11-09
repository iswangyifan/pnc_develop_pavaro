import type { EgoRegionMapLayerVisibility } from "./debugFrame";

export const EGO_REGION_NAMES = [
  "tractor_polygon",
  "mirror_polygon",
  "trailer_polygon",
  "front_blind_area",
  "front_driving_area",
  "ego_rear_area",
  "ego_left_area",
  "ego_right_area",
  "ego_left_high_risk_area",
  "ego_right_high_risk_area",
  "left_crossing_area",
  "right_crossing_area",
  "left_front_cut_in_area",
  "right_front_cut_in_area",
] as const;

export type EgoRegionName = (typeof EGO_REGION_NAMES)[number];

export const EGO_REGION_LABELS: Record<EgoRegionName, string> = {
  tractor_polygon: "tractor body",
  mirror_polygon: "side mirrors",
  trailer_polygon: "trailer body",
  front_blind_area: "front blind area",
  front_driving_area: "front driving area",
  ego_rear_area: "rear area",
  ego_left_area: "left side area",
  ego_right_area: "right side area",
  ego_left_high_risk_area: "left high risk",
  ego_right_high_risk_area: "right high risk",
  left_crossing_area: "left crossing",
  right_crossing_area: "right crossing",
  left_front_cut_in_area: "left front cut-in",
  right_front_cut_in_area: "right front cut-in",
};

export const EGO_REGION_FILL_COLOR = 0xeab308;
export const EGO_REGION_STROKE_COLOR = 0xca8a04;
export const EGO_REGION_FILL_ALPHA = 0.16;
export const EGO_REGION_STROKE_WIDTH = 1.4;

export function createDefaultEgoRegionMapLayers(): EgoRegionMapLayerVisibility {
  return {
    enabled: false,
    regions: Object.fromEntries(
      EGO_REGION_NAMES.map((name) => [name, false]),
    ) as Record<EgoRegionName, boolean>,
  };
}

export function isKnownEgoRegionName(name: string): name is EgoRegionName {
  return (EGO_REGION_NAMES as readonly string[]).includes(name);
}
