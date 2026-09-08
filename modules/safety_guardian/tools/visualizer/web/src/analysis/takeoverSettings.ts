export const TAKEOVER_SETTINGS_STORAGE_KEY = "sg-takeover-analysis-settings";

export interface TakeoverWindowSettings {
  beforeSec: number;
  afterSec: number;
  width: number;
  height: number;
  left: number | null;
  top: number | null;
  /** Draw actual ego path from current frame forward on the main scene. */
  showFutureEgoPath: boolean;
  /** Horizon seconds for future actual ego path. */
  futureEgoPathSec: number;
  /**
   * Bumped when default overlay visibility changes. v2 = trajectory overlays
   * default off (must enable in takeover analysis page).
   */
  overlayPrefsVersion?: number;
}

export const TAKEOVER_OVERLAY_PREFS_VERSION = 2;

export const defaultTakeoverWindowSettings: TakeoverWindowSettings = {
  beforeSec: 10,
  afterSec: 10,
  width: 980,
  height: 820,
  left: null,
  top: null,
  showFutureEgoPath: false,
  futureEgoPathSec: 4,
  overlayPrefsVersion: TAKEOVER_OVERLAY_PREFS_VERSION,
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

export function loadTakeoverWindowSettings(): TakeoverWindowSettings {
  try {
    const raw = window.localStorage.getItem(TAKEOVER_SETTINGS_STORAGE_KEY);
    if (raw == null || raw.trim().length === 0) {
      return { ...defaultTakeoverWindowSettings };
    }
    const parsed = JSON.parse(raw) as Partial<TakeoverWindowSettings> & {
      overlayPrefsVersion?: number;
    };
    const beforeSec = Number(parsed.beforeSec);
    const afterSec = Number(parsed.afterSec);
    const futureEgoPathSec = Number(parsed.futureEgoPathSec);
    const prefsVersion = Number(parsed.overlayPrefsVersion);
    const prefsMigrated = prefsVersion >= TAKEOVER_OVERLAY_PREFS_VERSION;
    return {
      beforeSec:
        Number.isFinite(beforeSec) && beforeSec >= 0
          ? beforeSec
          : defaultTakeoverWindowSettings.beforeSec,
      afterSec:
        Number.isFinite(afterSec) && afterSec >= 0
          ? afterSec
          : defaultTakeoverWindowSettings.afterSec,
      width: clampDimension(
        parsed.width,
        defaultTakeoverWindowSettings.width,
        480,
        10000,
      ),
      height: clampDimension(
        parsed.height,
        defaultTakeoverWindowSettings.height,
        360,
        10000,
      ),
      left: optionalScreenCoord(parsed.left),
      top: optionalScreenCoord(parsed.top),
      // One-time migrate old default-on overlay prefs to off.
      showFutureEgoPath: prefsMigrated
        ? parsed.showFutureEgoPath === true
        : false,
      futureEgoPathSec:
        Number.isFinite(futureEgoPathSec) && futureEgoPathSec >= 0
          ? futureEgoPathSec
          : defaultTakeoverWindowSettings.futureEgoPathSec,
      overlayPrefsVersion: TAKEOVER_OVERLAY_PREFS_VERSION,
    };
  } catch {
    return { ...defaultTakeoverWindowSettings };
  }
}

export function saveTakeoverWindowSettings(
  settings: TakeoverWindowSettings,
): void {
  try {
    window.localStorage.setItem(
      TAKEOVER_SETTINGS_STORAGE_KEY,
      JSON.stringify(settings),
    );
  } catch {
    // Ignore quota / private-mode failures.
  }
}

export function patchTakeoverWindowSettings(
  patch: Partial<TakeoverWindowSettings>,
): TakeoverWindowSettings {
  const next = {
    ...loadTakeoverWindowSettings(),
    ...patch,
    overlayPrefsVersion: TAKEOVER_OVERLAY_PREFS_VERSION,
  };
  saveTakeoverWindowSettings(next);
  return next;
}

export function takeoverPopupFeatures(
  settings: TakeoverWindowSettings = loadTakeoverWindowSettings(),
): string {
  const parts = [
    "popup=yes",
    `width=${settings.width}`,
    `height=${settings.height}`,
    "resizable=yes",
    "scrollbars=yes",
  ];
  if (settings.left != null) {
    parts.push(`left=${settings.left}`);
  }
  if (settings.top != null) {
    parts.push(`top=${settings.top}`);
  }
  return parts.join(",");
}

export function captureTakeoverPopupBounds(): Partial<TakeoverWindowSettings> {
  return {
    width: clampDimension(
      window.outerWidth,
      defaultTakeoverWindowSettings.width,
      480,
      10000,
    ),
    height: clampDimension(
      window.outerHeight,
      defaultTakeoverWindowSettings.height,
      360,
      10000,
    ),
    left: optionalScreenCoord(window.screenX),
    top: optionalScreenCoord(window.screenY),
  };
}
