export const VIRTUAL_SCENE_PANEL = "virtual-scene";

export function isVirtualScenePanel(): boolean {
  if (typeof window === "undefined") {
    return false;
  }
  return new URLSearchParams(window.location.search).get("panel") === VIRTUAL_SCENE_PANEL;
}

export function virtualSceneUrl(): string {
  const url = new URL(window.location.href);
  url.searchParams.set("panel", VIRTUAL_SCENE_PANEL);
  return url.toString();
}

export function virtualScenePopupFeatures(): string {
  return "popup=yes,width=1320,height=920,left=80,top=40,resizable=yes,scrollbars=yes";
}
