export interface EgoViewState {
  zoom: number;
  centerX: number;
  centerY: number;
  followEgo: boolean;
}

export interface PointerZoomRequest {
  zoom: number;
  anchorX: number;
  anchorY: number;
  screenX: number;
  screenY: number;
  originX: number;
  originY: number;
  nextScale: number;
}

export function zoomEgoView(
  view: EgoViewState,
  request: PointerZoomRequest,
): EgoViewState {
  if (view.followEgo) {
    return { ...view, zoom: request.zoom, centerX: 0, centerY: 0 };
  }
  return {
    ...view,
    zoom: request.zoom,
    centerX: request.anchorX - (request.screenX - request.originX) / request.nextScale,
    centerY: request.anchorY - (request.originY - request.screenY) / request.nextScale,
  };
}

export function resetEgoViewZoom(view: EgoViewState): EgoViewState {
  return { ...view, zoom: 1 };
}

export function recenterEgoView(view: EgoViewState): EgoViewState {
  return { ...view, centerX: 0, centerY: 0, followEgo: true };
}
