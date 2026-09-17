export const TASK_TIMING_SETTINGS_STORAGE_KEY = "sg-task-timing-settings";
export const TASK_TIMING_WINDOW_DEFAULTS_VERSION = 2;

export interface TaskTimingWindowSettings {
  width: number;
  height: number;
  left: number | null;
  top: number | null;
  defaultsVersion?: number;
}

export const defaultTaskTimingWindowSettings: TaskTimingWindowSettings = {
  width: 1080,
  height: 640,
  left: null,
  top: null,
  defaultsVersion: TASK_TIMING_WINDOW_DEFAULTS_VERSION,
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
  parsed: Partial<TaskTimingWindowSettings>,
): boolean {
  const version = Number(parsed.defaultsVersion);
  if (version >= TASK_TIMING_WINDOW_DEFAULTS_VERSION) {
    return false;
  }
  return Number(parsed.width) === 1280 && Number(parsed.height) === 820;
}

export function loadTaskTimingWindowSettings(): TaskTimingWindowSettings {
  try {
    const raw = window.localStorage.getItem(TASK_TIMING_SETTINGS_STORAGE_KEY);
    if (raw == null || raw.trim().length === 0) {
      return { ...defaultTaskTimingWindowSettings };
    }
    const parsed = JSON.parse(raw) as Partial<TaskTimingWindowSettings>;
    if (looksLikeOldFactoryDefault(parsed)) {
      return { ...defaultTaskTimingWindowSettings };
    }
    return {
      width: clampDimension(
        parsed.width,
        defaultTaskTimingWindowSettings.width,
        640,
        10000,
      ),
      height: clampDimension(
        parsed.height,
        defaultTaskTimingWindowSettings.height,
        420,
        10000,
      ),
      left: optionalScreenCoord(parsed.left),
      top: optionalScreenCoord(parsed.top),
      defaultsVersion: TASK_TIMING_WINDOW_DEFAULTS_VERSION,
    };
  } catch {
    return { ...defaultTaskTimingWindowSettings };
  }
}

export function saveTaskTimingWindowSettings(
  settings: TaskTimingWindowSettings,
): void {
  try {
    window.localStorage.setItem(
      TASK_TIMING_SETTINGS_STORAGE_KEY,
      JSON.stringify({
        ...settings,
        defaultsVersion: TASK_TIMING_WINDOW_DEFAULTS_VERSION,
      }),
    );
  } catch {
    // Ignore quota / private-mode failures.
  }
}

export function patchTaskTimingWindowSettings(
  patch: Partial<TaskTimingWindowSettings>,
): TaskTimingWindowSettings {
  const next = {
    ...loadTaskTimingWindowSettings(),
    ...patch,
    defaultsVersion: TASK_TIMING_WINDOW_DEFAULTS_VERSION,
  };
  saveTaskTimingWindowSettings(next);
  return next;
}

function clampCoord(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, Math.round(value)));
}

export function resolveTaskTimingPopupPlacement(
  settings: TaskTimingWindowSettings = loadTaskTimingWindowSettings(),
  opener: Window = window,
): { width: number; height: number; left: number; top: number } {
  const width = settings.width;
  const height = settings.height;
  const availLeft = opener.screen.availLeft || 0;
  const availTop = opener.screen.availTop || 0;
  const availWidth = opener.screen.availWidth || opener.screen.width;
  const availHeight = opener.screen.availHeight || opener.screen.height;
  const fallbackLeft = opener.screenX + Math.round(opener.outerWidth * 0.22);
  const fallbackTop =
    opener.screenY + Math.round(Math.max(40, opener.outerHeight * 0.12));
  const left = clampCoord(
    settings.left ?? fallbackLeft,
    availLeft,
    Math.max(availLeft, availLeft + availWidth - width),
  );
  const top = clampCoord(
    settings.top ?? fallbackTop,
    availTop,
    Math.max(availTop, availTop + availHeight - height),
  );
  return { width, height, left, top };
}

export function taskTimingPopupFeatures(
  settings: TaskTimingWindowSettings = loadTaskTimingWindowSettings(),
): string {
  const placed = resolveTaskTimingPopupPlacement(settings);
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

export function captureTaskTimingPopupBounds(): Partial<TaskTimingWindowSettings> {
  return {
    width: clampDimension(
      window.innerWidth,
      defaultTaskTimingWindowSettings.width,
      640,
      10000,
    ),
    height: clampDimension(
      window.innerHeight,
      defaultTaskTimingWindowSettings.height,
      420,
      10000,
    ),
    left: optionalScreenCoord(window.screenX),
    top: optionalScreenCoord(window.screenY),
    defaultsVersion: TASK_TIMING_WINDOW_DEFAULTS_VERSION,
  };
}
