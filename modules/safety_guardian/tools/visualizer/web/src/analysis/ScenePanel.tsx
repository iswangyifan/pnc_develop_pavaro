import { MapPin } from "lucide-react";

import {
  DebugSceneContext,
  DebugSceneMark,
  SceneState,
} from "../data/debugFrame";

interface ScenePanelProps {
  sceneContext: DebugSceneContext | null;
}

const sceneStateColor: Record<string, string> = {
  UNKNOWN: "#6b7280",
  APPROACH: "#d99a00",
  ON: "#d66436",
  EXIT: "#2563eb",
};

function stateColor(state: string): string {
  return sceneStateColor[state] ?? "#6b7280";
}

function formatDistance(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  return `${value.toFixed(1)} m`;
}

function formatAge(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  return `${value.toFixed(3)} s`;
}

function SceneMarkRow({
  label,
  mark,
  isPrimary,
}: {
  label: string;
  mark: DebugSceneMark;
  isPrimary: boolean;
}): JSX.Element {
  const color = stateColor(mark.state);
  return (
    <tr style={{ fontWeight: isPrimary ? 600 : 400 }}>
      <td style={{ display: "flex", alignItems: "center", gap: 6 }}>
        {isPrimary && <MapPin size={12} style={{ color }} />}
        {label}
      </td>
      <td>
        <span
          style={{
            color,
            background: `${color}1a`,
            padding: "1px 6px",
            borderRadius: 3,
            fontSize: 12,
          }}
        >
          {mark.state}
        </span>
      </td>
      <td>{mark.distance_valid ? formatDistance(mark.distance_m) : "-"}</td>
      <td>{formatAge(mark.age_sec)}</td>
    </tr>
  );
}

export function ScenePanel({ sceneContext }: ScenePanelProps): JSX.Element {
  if (sceneContext == null) {
    return (
      <div className="info-panel" aria-label="scene recognition">
        <h3>Scene Recognition</h3>
        <div className="empty-state">no scene context available</div>
      </div>
    );
  }

  const scenes: Array<{
    label: string;
    mark: DebugSceneMark;
    type: string;
  }> = [
    {
      label: "Toll Station",
      mark: sceneContext.toll_station,
      type: "TOLL_STATION",
    },
    {
      label: "Intersection",
      mark: sceneContext.intersection,
      type: "INTERSECTION",
    },
    { label: "Ramp", mark: sceneContext.ramp, type: "RAMP" },
    { label: "Tunnel", mark: sceneContext.tunnel, type: "TUNNEL" },
  ];

  return (
    <div className="info-panel" aria-label="scene recognition">
      <h3>Scene Recognition</h3>
      <div className="subtle" style={{ marginBottom: 8 }}>
        valid: {sceneContext.valid ? "yes" : "no"} · source:{" "}
        {sceneContext.primary_source ?? "-"} · data age:{" "}
        {formatAge(sceneContext.age_sec)}
      </div>
      <div style={{ marginBottom: 8, display: "flex", gap: 8 }}>
        <span className="subtle">Primary:</span>
        <span
          style={{
            color: stateColor(sceneContext.primary_state),
            fontWeight: 600,
          }}
        >
          {sceneContext.primary_scene} / {sceneContext.primary_state}
        </span>
        {sceneContext.primary_distance_valid && (
          <span className="subtle">
            {formatDistance(sceneContext.primary_distance_m)}
          </span>
        )}
      </div>
      <table style={{ width: "100%", fontSize: 13 }}>
        <thead>
          <tr className="subtle">
            <th style={{ textAlign: "left" }}>Scene</th>
            <th style={{ textAlign: "left" }}>State</th>
            <th style={{ textAlign: "left" }}>Distance</th>
            <th style={{ textAlign: "left" }}>Age</th>
          </tr>
        </thead>
        <tbody>
          {scenes.map((s) => (
            <SceneMarkRow
              key={s.type}
              label={s.label}
              mark={s.mark}
              isPrimary={s.type === sceneContext.primary_scene}
            />
          ))}
        </tbody>
      </table>
    </div>
  );
}
