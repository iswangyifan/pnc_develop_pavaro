import { DEFAULT_EGO_KINEMATIC_PREDICT_SEC } from "./egoKinematicPredict";

export const EGO_KINEMATIC_PREDICT_SETTINGS_KEY =
  "sg-ego-kinematic-predict-settings";

export interface EgoKinematicPredictSettings {
  enabled: boolean;
  horizonSec: number;
}

export const defaultEgoKinematicPredictSettings: EgoKinematicPredictSettings = {
  enabled: false,
  horizonSec: DEFAULT_EGO_KINEMATIC_PREDICT_SEC,
};

function parseHorizonSec(value: unknown, fallback: number): number {
  const parsed = Number(value);
  if (!Number.isFinite(parsed)) {
    return fallback;
  }
  return Math.min(60, Math.max(0.5, parsed));
}

export function loadEgoKinematicPredictSettings(): EgoKinematicPredictSettings {
  try {
    const raw = localStorage.getItem(EGO_KINEMATIC_PREDICT_SETTINGS_KEY);
    if (raw == null || raw.trim().length === 0) {
      return { ...defaultEgoKinematicPredictSettings };
    }
    const parsed = JSON.parse(raw) as Partial<EgoKinematicPredictSettings>;
    return {
      enabled: parsed.enabled === true,
      horizonSec: parseHorizonSec(
        parsed.horizonSec,
        defaultEgoKinematicPredictSettings.horizonSec,
      ),
    };
  } catch {
    return { ...defaultEgoKinematicPredictSettings };
  }
}

export function saveEgoKinematicPredictSettings(
  settings: EgoKinematicPredictSettings,
): void {
  const next: EgoKinematicPredictSettings = {
    enabled: settings.enabled === true,
    horizonSec: parseHorizonSec(
      settings.horizonSec,
      defaultEgoKinematicPredictSettings.horizonSec,
    ),
  };
  localStorage.setItem(EGO_KINEMATIC_PREDICT_SETTINGS_KEY, JSON.stringify(next));
}

export function patchEgoKinematicPredictSettings(
  patch: Partial<EgoKinematicPredictSettings>,
): EgoKinematicPredictSettings {
  const next = {
    ...loadEgoKinematicPredictSettings(),
    ...patch,
  };
  saveEgoKinematicPredictSettings(next);
  return loadEgoKinematicPredictSettings();
}
