import {
  ControlAnalysisLayoutConfig,
  defaultControlAnalysisLayout,
  normalizeControlAnalysisLayout,
} from "./controlAnalysis";

export const CONTROL_ANALYSIS_SETTINGS_STORAGE_KEY = "sg-control-analysis-settings";
export const CONTROL_ANALYSIS_WINDOW_DEFAULTS_VERSION = 2;

export interface ControlAnalysisWindowSettings {
  width: number;
  height: number;
  left: number | null;
  top: number | null;
  layout: ControlAnalysisLayoutConfig;
  defaultsVersion?: number;
}

export const defaultControlAnalysisWindowSettings: ControlAnalysisWindowSettings = {
  width: 960,
  height: 600,
  left: null,
  top: null,
  layout: defaultControlAnalysisLayout(),
  defaultsVersion: CONTROL_ANALYSIS_WINDOW_DEFAULTS_VERSION,
};

function clampDimension(
  value: unknown,
  fallback: number,
  min: number,
  max: number,
): number {
  const parsed = Number(value);
  if (!Number.isFinite(parsed)) {
    return fallback;
  }
  return Math.min(max, Math.max(min, Math.round(parsed)));
}

function optionalScreenCoord(value: unknown): number | null {
  const parsed = Number(value);
  return Number.isFinite(parsed) ? Math.round(parsed) : null;
}

function looksLikeOldFactoryDefault(
  parsed: Partial<ControlAnalysisWindowSettings>,
): boolean {
  const version = Number(parsed.defaultsVersion);
  if (version >= CONTROL_ANALYSIS_WINDOW_DEFAULTS_VERSION) {
    return false;
  }
  return Number(parsed.width) === 1100 && Number(parsed.height) === 720;
}

export function loadControlAnalysisWindowSettings(): ControlAnalysisWindowSettings {
  try {
    const raw = window.localStorage.getItem(CONTROL_ANALYSIS_SETTINGS_STORAGE_KEY);
    if (raw == null || raw.trim().length === 0) {
      return { ...defaultControlAnalysisWindowSettings };
    }
    const parsed = JSON.parse(raw) as Partial<ControlAnalysisWindowSettings>;
    if (looksLikeOldFactoryDefault(parsed)) {
      return {
        ...defaultControlAnalysisWindowSettings,
        layout: normalizeControlAnalysisLayout(parsed.layout),
      };
    }
    return {
      width: clampDimension(
        parsed.width,
        defaultControlAnalysisWindowSettings.width,
        560,
        10000,
      ),
      height: clampDimension(
        parsed.height,
        defaultControlAnalysisWindowSettings.height,
        380,
        10000,
      ),
      left: optionalScreenCoord(parsed.left),
      top: optionalScreenCoord(parsed.top),
      layout: normalizeControlAnalysisLayout(parsed.layout),
      defaultsVersion: CONTROL_ANALYSIS_WINDOW_DEFAULTS_VERSION,
    };
  } catch {
    return { ...defaultControlAnalysisWindowSettings };
  }
}

export function saveControlAnalysisWindowSettings(
  settings: ControlAnalysisWindowSettings,
): void {
  try {
    window.localStorage.setItem(
      CONTROL_ANALYSIS_SETTINGS_STORAGE_KEY,
      JSON.stringify({
        ...settings,
        defaultsVersion: CONTROL_ANALYSIS_WINDOW_DEFAULTS_VERSION,
      }),
    );
  } catch {
    // Ignore quota / private-mode failures.
  }
}

export function patchControlAnalysisWindowSettings(
  patch: Partial<ControlAnalysisWindowSettings>,
): ControlAnalysisWindowSettings {
  const next = {
    ...loadControlAnalysisWindowSettings(),
    ...patch,
    defaultsVersion: CONTROL_ANALYSIS_WINDOW_DEFAULTS_VERSION,
  };
  saveControlAnalysisWindowSettings(next);
  return next;
}

function clampCoord(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, Math.round(value)));
}

export function resolveControlAnalysisPopupPlacement(
  settings: ControlAnalysisWindowSettings = loadControlAnalysisWindowSettings(),
  opener: Window = window,
): { width: number; height: number; left: number; top: number } {
  const width = settings.width;
  const height = settings.height;
  const availLeft = opener.screen.availLeft || 0;
  const availTop = opener.screen.availTop || 0;
  const availWidth = opener.screen.availWidth || opener.screen.width;
  const availHeight = opener.screen.availHeight || opener.screen.height;
  const fallbackLeft = opener.screenX + Math.round(opener.outerWidth * 0.18);
  const fallbackTop =
    opener.screenY + Math.round(Math.max(40, opener.outerHeight * 0.1));
  return {
    width,
    height,
    left: clampCoord(
      settings.left ?? fallbackLeft,
      availLeft,
      Math.max(availLeft, availLeft + availWidth - width),
    ),
    top: clampCoord(
      settings.top ?? fallbackTop,
      availTop,
      Math.max(availTop, availTop + availHeight - height),
    ),
  };
}

export function controlAnalysisPopupFeatures(
  settings: ControlAnalysisWindowSettings = loadControlAnalysisWindowSettings(),
): string {
  const placed = resolveControlAnalysisPopupPlacement(settings);
  return [
    "popup=yes",
    `width=${placed.width}`,
    `height=${placed.height}`,
    `left=${placed.left}`,
    `top=${placed.top}`,
    "resizable=yes",
    "scrollbars=yes",
  ].join(",");
}

export function captureControlAnalysisPopupBounds(): Partial<ControlAnalysisWindowSettings> {
  return {
    width: clampDimension(
      window.innerWidth,
      defaultControlAnalysisWindowSettings.width,
      560,
      10000,
    ),
    height: clampDimension(
      window.innerHeight,
      defaultControlAnalysisWindowSettings.height,
      380,
      10000,
    ),
    left: optionalScreenCoord(window.screenX),
    top: optionalScreenCoord(window.screenY),
  };
}
