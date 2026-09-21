import { ChevronDown, ChevronRight, ExternalLink } from "lucide-react";
import { useMemo, useState } from "react";

import {
  ALARM_CHANNEL_LABELS,
  LateralEscapeSideDebug,
  RiskDetailsDebug,
  RiskEvidenceDebug,
  RiskSeverity,
  SafetyGuardianDebugFrame,
  SuggestedActionDebug,
  detectedRiskSeverity,
  detectedRiskSource,
  evidenceTargetId,
  evidenceTtcSec,
  evidenceType,
  severityColor,
} from "../data/debugFrame";
import {
  buildTaskTraceGroups,
  taskTraceChildName,
  taskTraceGroupDurationMs,
  taskTraceGroupMeta,
  taskTraceGroupSuccess,
} from "./taskTimingAnalysis";

export type InspectorTab = "model" | "risk" | "action" | "other";

interface InspectorPanelProps {
  currentFrame: SafetyGuardianDebugFrame | null;
  activeLateralEscapeCandidateId: string | null;
  onSelectLateralEscapeCandidate: (id: string) => void;
  onOpenTaskTiming?: () => void;
}

const hiddenTopicNames = new Set<string>([
  "/perception/em/inner/occ_polygons",
  "/perception/em/occ_polygons_target",
]);

const tabLabels: Record<InspectorTab, string> = {
  model: "MODEL",
  risk: "RISK",
  action: "ACTION",
  other: "other",
};

const tabHints: Record<InspectorTab, string> = {
  model: "前置处理",
  risk: "风险与告警",
  action: "候选轨迹",
  other: "任务耗时",
};

function formatNumber(value: number | null | undefined, digits = 2): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  return value.toFixed(digits);
}

function formatText(value: string | null | undefined): string {
  if (value == null || value === "") {
    return "-";
  }
  return value;
}

function formatBoolean(value: boolean | null | undefined): string {
  if (value == null) {
    return "-";
  }
  return value ? "true" : "false";
}

function formatLogTime(value: number | null | undefined): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  return value.toFixed(3);
}

function topicShortName(name: string): string {
  const parts = name.split("/");
  return parts[parts.length - 1] || name;
}

function topicStateClass(
  received: boolean | null | undefined,
  stale: boolean | null | undefined,
): string {
  if (received !== true) {
    return "topic-row missing";
  }
  if (stale === true) {
    return "topic-row stale";
  }
  return "topic-row live";
}

function sideStateClass(valid: boolean | null | undefined): string {
  if (valid === true) {
    return "escape-side valid";
  }
  if (valid === false) {
    return "escape-side blocked";
  }
  return "escape-side";
}

function sideStateText(
  evaluated: boolean | null | undefined,
  valid: boolean | null | undefined,
): string {
  if (evaluated !== true) {
    return "idle";
  }
  return valid === true ? "valid" : "blocked";
}

function candidateLabel(candidate: LateralEscapeSideDebug): string {
  return (
    candidate.candidate_id ||
    candidate.direction ||
    "candidate"
  ).toString();
}

function candidateId(candidate: LateralEscapeSideDebug, index: number): string {
  return String(candidate.candidate_id ?? `${candidate.direction ?? "side"}-${index}`);
}

function lateralEscapeCandidates(
  frame: SafetyGuardianDebugFrame | null,
): LateralEscapeSideDebug[] {
  if (frame?.lateral_escape?.candidates != null) {
    return frame.lateral_escape.candidates;
  }
  // Older logs without candidates[]: only surface sides that were actually evaluated.
  const sides: LateralEscapeSideDebug[] = [];
  if (frame?.lateral_escape?.left?.evaluated === true) {
    sides.push(frame.lateral_escape.left);
  }
  if (frame?.lateral_escape?.right?.evaluated === true) {
    sides.push(frame.lateral_escape.right);
  }
  return sides;
}

function hasLateralEscapeEvaluation(
  frame: SafetyGuardianDebugFrame | null,
): boolean {
  const escape = frame?.lateral_escape;
  if (escape == null) {
    return false;
  }
  if (escape.evaluated === true) {
    return true;
  }
  if ((escape.candidates?.length ?? 0) > 0) {
    return true;
  }
  return (
    escape.left?.evaluated === true || escape.right?.evaluated === true
  );
}

function firstFiniteMetric(
  ...values: Array<number | null | undefined>
): number | null {
  for (const value of values) {
    if (value != null && Number.isFinite(value)) {
      return value;
    }
  }
  return null;
}

function isMeaningfulMetric(value: number | null | undefined): boolean {
  return value != null && Number.isFinite(value) && value < 1.0e8;
}

function evidenceCollisionTimeSec(
  evidence: RiskEvidenceDebug,
): number | null {
  const nested = evidenceTtcSec(evidence);
  if (isMeaningfulMetric(nested)) {
    return nested;
  }
  if (isMeaningfulMetric(evidence.time_to_overlap_sec)) {
    return evidence.time_to_overlap_sec ?? null;
  }
  if (isMeaningfulMetric(evidence.details?.time_to_overlap_sec)) {
    return evidence.details?.time_to_overlap_sec ?? null;
  }
  return null;
}

function formatEvidenceMetric(
  value: number | null | undefined,
  digits = 2,
  unit = "",
): string {
  if (!isMeaningfulMetric(value)) {
    return "-";
  }
  const text = Number(value).toFixed(digits);
  return unit ? `${text} ${unit}` : text;
}

type EvidenceFieldEntry = {
  label: string;
  value: string;
};

function detailKindFields(details: RiskDetailsDebug | null | undefined): EvidenceFieldEntry[] {
  if (details == null) {
    return [];
  }
  const kind = String(details.kind ?? "");
  if (kind === "ObstacleCollisionDetails") {
    return [
      { label: "obstacle_id", value: formatText(details.obstacle_id?.toString()) },
      { label: "target_id", value: formatText(details.target_id) },
      { label: "obstacle_type", value: formatText(details.obstacle_type?.toString()) },
      { label: "direction", value: formatText(details.direction) },
      { label: "ttc_sec", value: formatEvidenceMetric(details.ttc_sec, 3, "s") },
      {
        label: "time_to_overlap_sec",
        value: formatEvidenceMetric(details.time_to_overlap_sec, 3, "s"),
      },
      {
        label: "longitudinal_distance_m",
        value: formatEvidenceMetric(details.longitudinal_distance_m, 3, "m"),
      },
      {
        label: "lateral_distance_m",
        value: formatEvidenceMetric(details.lateral_distance_m, 3, "m"),
      },
      {
        label: "center_distance_m",
        value: formatEvidenceMetric(details.center_distance_m, 3, "m"),
      },
      { label: "confidence", value: formatEvidenceMetric(details.confidence, 3) },
    ];
  }
  if (kind === "ObstacleNearDetails") {
    return [
      { label: "obstacle_id", value: formatText(details.obstacle_id?.toString()) },
      { label: "target_id", value: formatText(details.target_id) },
      { label: "obstacle_type", value: formatText(details.obstacle_type?.toString()) },
      { label: "hit_left", value: formatBoolean(details.hit_left) },
      { label: "hit_right", value: formatBoolean(details.hit_right) },
      { label: "gap_m", value: formatEvidenceMetric(details.gap_m, 3, "m") },
      { label: "ttc_lat_sec", value: formatEvidenceMetric(details.ttc_lat_sec, 3, "s") },
      { label: "v_close_mps", value: formatEvidenceMetric(details.v_close_mps, 3, "m/s") },
      {
        label: "longitudinal_distance_m",
        value: formatEvidenceMetric(details.longitudinal_distance_m, 3, "m"),
      },
      {
        label: "lateral_distance_m",
        value: formatEvidenceMetric(details.lateral_distance_m, 3, "m"),
      },
      { label: "confidence", value: formatEvidenceMetric(details.confidence, 3) },
    ];
  }
  if (kind === "EgoPlanningDetails") {
    return [
      { label: "side", value: formatText(details.side) },
      { label: "metric_name", value: formatText(details.metric_name) },
      {
        label: "metric_value",
        value: formatEvidenceMetric(
          details.metric_value,
          3,
          details.metric_unit ?? "",
        ),
      },
      { label: "metric_unit", value: formatText(details.metric_unit) },
      {
        label: "duration_sec",
        value: formatEvidenceMetric(details.duration_sec, 3, "s"),
      },
      {
        label: "oscillation_count",
        value: formatText(details.oscillation_count?.toString()),
      },
    ];
  }
  if (kind === "EgoDynamicsDetails") {
    return [
      { label: "metric_name", value: formatText(details.metric_name) },
      {
        label: "metric_value",
        value: formatEvidenceMetric(
          details.metric_value,
          3,
          details.metric_unit ?? "",
        ),
      },
      { label: "metric_unit", value: formatText(details.metric_unit) },
      {
        label: "duration_sec",
        value: formatEvidenceMetric(details.duration_sec, 3, "s"),
      },
    ];
  }
  return Object.entries(details)
    .filter(([key]) => key !== "kind")
    .map(([label, value]) => ({
      label,
      value:
        typeof value === "number"
          ? formatEvidenceMetric(value, 3)
          : formatText(value == null ? null : String(value)),
    }));
}

function suggestedActionFields(
  action: SuggestedActionDebug | null | undefined,
  evidence: RiskEvidenceDebug,
): EvidenceFieldEntry[] {
  return [
    {
      label: "lateral_not_action",
      value: formatText(action?.lateral_not_action ?? evidence.lateral_not_action),
    },
    {
      label: "lon_not_action",
      value: formatText(action?.lon_not_action ?? evidence.lon_not_action),
    },
    {
      label: "min_lateral_offset_m",
      value: formatEvidenceMetric(
        action?.min_lateral_offset_m ?? evidence.min_lateral_offset_m,
        3,
        "m",
      ),
    },
    {
      label: "target_deceleration_mps2",
      value: formatEvidenceMetric(
        action?.target_deceleration_mps2 ?? evidence.target_deceleration_mps2,
        3,
        "m/s²",
      ),
    },
  ];
}

function evidenceStableKey(evidence: RiskEvidenceDebug, index: number): string {
  const key = String(evidence.evidence_key ?? "").trim();
  if (key.length > 0) {
    return key;
  }
  const type = evidenceType(evidence);
  const target = evidenceTargetId(evidence);
  return `${type}:${target || index}`;
}

function EvidenceNestedSection({
  title,
  subtitle,
  fields,
  open,
  onToggle,
}: {
  title: string;
  subtitle?: string;
  fields: EvidenceFieldEntry[];
  open: boolean;
  onToggle: (open: boolean) => void;
}): JSX.Element {
  return (
    <details
      className="evidence-nested"
      open={open}
      onToggle={(event) => {
        event.stopPropagation();
        onToggle((event.currentTarget as HTMLDetailsElement).open);
      }}
    >
      <summary>
        <span className="evidence-nested-title">{title}</span>
        {subtitle ? <span className="evidence-nested-sub">{subtitle}</span> : null}
      </summary>
      <div className="key-evidence-grid">
        {fields.map((field) => (
          <div className="key-evidence-field" key={field.label}>
            <span>{field.label}</span>
            <strong>{field.value}</strong>
          </div>
        ))}
      </div>
    </details>
  );
}

function EvidenceItem({
  evidence,
  open,
  detailsOpen,
  actionOpen,
  onOpenChange,
  onDetailsOpenChange,
  onActionOpenChange,
}: {
  evidence: RiskEvidenceDebug;
  open: boolean;
  detailsOpen: boolean;
  actionOpen: boolean;
  onOpenChange: (open: boolean) => void;
  onDetailsOpenChange: (open: boolean) => void;
  onActionOpenChange: (open: boolean) => void;
}): JSX.Element {
  const metric = evidencePrimaryMetric(evidence);
  const collisionTimeSec = evidenceCollisionTimeSec(evidence);
  const severity = (evidence.severity ?? "NONE") as RiskSeverity;
  const targetId = evidenceTargetId(evidence);
  const details = evidence.details;
  const detailsKind = String(details?.kind ?? "Unknown");
  const detailFields = detailKindFields(details);
  const actionFields = suggestedActionFields(evidence.suggested_action, evidence);

  return (
    <details
      className="evidence-item expandable"
      open={open}
      onToggle={(event) => {
        onOpenChange((event.currentTarget as HTMLDetailsElement).open);
      }}
    >
      <summary className="evidence-head">
        <span className="evidence-head-main">
          <span className="evidence-head-type">{evidenceType(evidence)}</span>
          <span className="evidence-head-meta">
            {formatText(targetId || evidence.evidence_key)} · {metric.label}{" "}
            {formatEvidenceMetric(metric.value, 2, metric.unit)} · TTC{" "}
            {formatEvidenceMetric(collisionTimeSec, 2, "s")}
          </span>
        </span>
        <span style={{ color: severityColor(severity) }}>{evidence.severity}</span>
      </summary>
      <div className="evidence-detail">
        <div className="key-evidence-grid">
          <div className="key-evidence-field">
            <span>evidence_id</span>
            <strong>{formatText(evidence.evidence_id)}</strong>
          </div>
          <div className="key-evidence-field">
            <span>evidence_key</span>
            <strong>{formatText(evidence.evidence_key)}</strong>
          </div>
          <div className="key-evidence-field">
            <span>type</span>
            <strong>{formatText(evidenceType(evidence))}</strong>
          </div>
          <div className="key-evidence-field">
            <span>severity</span>
            <strong style={{ color: severityColor(severity) }}>
              {formatText(evidence.severity)}
            </strong>
          </div>
        </div>
        <EvidenceNestedSection
          title="details"
          subtitle={detailsKind}
          fields={detailFields}
          open={detailsOpen}
          onToggle={onDetailsOpenChange}
        />
        <EvidenceNestedSection
          title="suggested_action"
          fields={actionFields}
          open={actionOpen}
          onToggle={onActionOpenChange}
        />
        <pre className="evidence-reason">{formatText(evidence.reason)}</pre>
      </div>
    </details>
  );
}

function evidencePrimaryMetric(evidence: RiskEvidenceDebug): {
  label: string;
  value: number | null;
  unit: string;
} {
  const details = evidence.details;
  if (details?.kind === "EgoPlanningDetails" || details?.kind === "EgoDynamicsDetails") {
    return {
      label: details.metric_name || "metric",
      value: details.metric_value ?? null,
      unit: details.metric_unit || "",
    };
  }
  if (details?.kind === "ObstacleNearDetails") {
    return {
      label: "gap",
      value: firstFiniteMetric(details.gap_m, details.lateral_distance_m),
      unit: "m",
    };
  }
  if (details?.kind === "ObstacleCollisionDetails") {
    return {
      label: "center distance",
      value: firstFiniteMetric(
        details.center_distance_m,
        details.longitudinal_distance_m,
      ),
      unit: "m",
    };
  }
  switch (evidenceType(evidence)) {
    case "COLLISION":
      return {
        label: isMeaningfulMetric(evidence.buffered_contour_distance_m)
          ? "buffered contour distance"
          : "contour distance",
        value: firstFiniteMetric(
          evidence.buffered_contour_distance_m,
          evidence.contour_distance_m,
          evidence.center_distance_m,
        ),
        unit: "m",
      };
    case "OCC_COLLISION":
      return {
        label: "buffered contour distance",
        value: firstFiniteMetric(
          evidence.buffered_contour_distance_m,
          evidence.contour_distance_m,
        ),
        unit: "m",
      };
    case "PLATOON":
    case "PLATOON_LEAD_FCW":
      return {
        label: "longitudinal distance",
        value: evidence.longitudinal_distance_m ?? null,
        unit: "m",
      };
    case "SIDE_SQUEEZE":
    case "SIDE_MERGING":
    case "SIDE_VRU":
    case "POTENTIAL_CUT_IN":
      return {
        label: "gap",
        value: firstFiniteMetric(evidence.gap_m, evidence.lateral_distance_m),
        unit: "m",
      };
    default:
      return {
        label: "primary metric",
        value: firstFiniteMetric(
          evidence.center_distance_m,
          evidence.contour_distance_m,
          evidence.longitudinal_distance_m,
        ),
        unit: "m",
      };
  }
}

function taskTraceDurationClass(
  durationMs: number | null | undefined,
): string {
  if (durationMs == null || !Number.isFinite(durationMs)) {
    return "normal";
  }
  if (durationMs >= 100) {
    return "critical";
  }
  if (durationMs >= 50) {
    return "high";
  }
  if (durationMs >= 20) {
    return "warn";
  }
  return "normal";
}

function ModelTab({
  frame,
}: {
  frame: SafetyGuardianDebugFrame | null;
}): JSX.Element {
  const topicStates = (frame?.topic_states ?? []).filter(
    (topic) => !hiddenTopicNames.has(topic.name),
  );

  return (
    <>
      <div className="panel-block">
        <div className="panel-title">Raw Topics</div>
        <div className="topic-list">
          {topicStates.length === 0 ? (
            <div className="empty-state">no topic metadata</div>
          ) : (
            topicStates.map((topic) => (
              <div
                className={topicStateClass(topic.received, topic.stale)}
                key={topic.name}
                title={topic.name}
              >
                <div className="topic-row-head">
                  <span>{topicShortName(topic.name)}</span>
                  <span>
                    {topic.received !== true
                      ? "missing"
                      : topic.stale === true
                        ? "stale"
                        : "live"}
                  </span>
                </div>
                <dl className="kv compact">
                  <div>
                    <dt>count</dt>
                    <dd>{formatNumber(topic.element_count, 0)}</dd>
                  </div>
                  <div>
                    <dt>delay</dt>
                    <dd>{formatNumber(topic.delay_ms, 0)} ms</dd>
                  </div>
                  <div>
                    <dt>stamp</dt>
                    <dd>{formatLogTime(topic.message_timestamp_sec)}</dd>
                  </div>
                </dl>
              </div>
            ))
          )}
        </div>
      </div>
    </>
  );
}

function RiskTab({
  frame,
}: {
  frame: SafetyGuardianDebugFrame | null;
}): JSX.Element {
  const evidences = frame?.risk_evidences ?? [];
  const alarms = frame?.safety_codriver?.alarms;
  const detectedSeverity = frame != null ? detectedRiskSeverity(frame) : "NONE";
  const detectedSource = frame != null ? detectedRiskSource(frame) : "NONE";
  const outputSeverity = frame?.risk?.severity ?? "NONE";
  const outputDiffers =
    frame != null &&
    detectedSeverity !== "NONE" &&
    detectedSeverity !== outputSeverity;

  const [expandedEvidenceKeys, setExpandedEvidenceKeys] = useState<
    Record<string, boolean>
  >({});
  const [expandedDetailsKeys, setExpandedDetailsKeys] = useState<
    Record<string, boolean>
  >({});
  const [expandedActionKeys, setExpandedActionKeys] = useState<
    Record<string, boolean>
  >({});
  const [showAllAlarms, setShowAllAlarms] = useState(false);

  const activeAlarmChannels = useMemo(
    () =>
      alarms == null
        ? []
        : ALARM_CHANNEL_LABELS.filter((channel) => alarms[channel.key] === true),
    [alarms],
  );

  const setEvidenceOpen = (key: string, open: boolean) => {
    setExpandedEvidenceKeys((previous) => ({ ...previous, [key]: open }));
  };
  const setDetailsOpen = (key: string, open: boolean) => {
    setExpandedDetailsKeys((previous) => ({ ...previous, [key]: open }));
  };
  const setActionOpen = (key: string, open: boolean) => {
    setExpandedActionKeys((previous) => ({ ...previous, [key]: open }));
  };

  return (
    <div className="risk-tab-layout">
      <div className="panel-block risk-tab-top">
        <div className="panel-title">Risk summary</div>
        <details className="evidence-item expandable risk-summary-item">
          <summary className="evidence-head risk-summary-head">
            <span
              className="risk-summary-head-detected"
              style={{ color: severityColor(detectedSeverity as RiskSeverity) }}
            >
              {detectedSeverity} · {String(detectedSource)}
            </span>
            <span className="risk-summary-head-meta">
              {outputDiffers ? "mismatch · " : null}
              out {outputSeverity} · {String(frame?.risk?.source ?? "NONE")}
            </span>
          </summary>
          <dl className="kv compact risk-summary-detail">
            <div>
              <dt>detected</dt>
              <dd style={{ color: severityColor(detectedSeverity as RiskSeverity) }}>
                {detectedSeverity} · {String(detectedSource)}
              </dd>
            </div>
            <div>
              <dt>output</dt>
              <dd>
                {outputSeverity} · {String(frame?.risk?.source ?? "NONE")}
              </dd>
            </div>
            <div>
              <dt>evidences</dt>
              <dd>{evidences.length}</dd>
            </div>
          </dl>
          {outputDiffers ? (
            <div className="risk-readable-summary risk-summary-note">
              Detected {detectedSeverity} but Guardian output is {outputSeverity}
              — usually no response trajectory was selected this frame.
            </div>
          ) : null}
        </details>
      </div>

      <div className="panel-block risk-tab-alarms">
        <div className="panel-title">
          Alarms
          <span className="panel-count">{activeAlarmChannels.length} active</span>
        </div>
        {alarms == null ? (
          <div className="risk-readable-summary alarm-idle">
            No alarms field in this log (re-run logsim to refresh JSONL)
          </div>
        ) : (
          <>
            <div className="alarm-chip-row">
              {activeAlarmChannels.length === 0 ? (
                <span className="alarm-idle-label">无报警</span>
              ) : (
                activeAlarmChannels.map((channel) => (
                  <span className="alarm-chip" key={channel.key}>
                    {channel.label}
                  </span>
                ))
              )}
            </div>
            <details
              className="alarm-all-channels"
              open={showAllAlarms}
              onToggle={(event) =>
                setShowAllAlarms((event.currentTarget as HTMLDetailsElement).open)
              }
            >
              <summary>
                {showAllAlarms ? "收起全部通道" : "展开全部通道"}
              </summary>
              <div className="alarm-channel-list">
                {ALARM_CHANNEL_LABELS.map((channel) => {
                  const active = alarms[channel.key] === true;
                  return (
                    <div
                      className={`alarm-channel ${active ? "active" : "idle"}`}
                      key={channel.key}
                    >
                      <div className="alarm-channel-row">
                        <span className="alarm-status-dot" aria-hidden />
                        <span className="alarm-channel-label">{channel.label}</span>
                        <span className="alarm-channel-state">
                          {active ? "报警" : "正常"}
                        </span>
                      </div>
                    </div>
                  );
                })}
              </div>
            </details>
          </>
        )}
      </div>

      <div className="panel-block risk-tab-evidence">
        <div className="panel-title">
          Evidence <span className="panel-count">{evidences.length}</span>
        </div>
        <div className="evidence-list">
          {evidences.length === 0 ? (
            <div className="empty-state">none</div>
          ) : (
            evidences.map((evidence, index) => {
              const stableKey = evidenceStableKey(evidence, index);
              return (
                <EvidenceItem
                  evidence={evidence}
                  key={stableKey}
                  open={expandedEvidenceKeys[stableKey] === true}
                  detailsOpen={expandedDetailsKeys[stableKey] === true}
                  actionOpen={expandedActionKeys[stableKey] === true}
                  onOpenChange={(open) => setEvidenceOpen(stableKey, open)}
                  onDetailsOpenChange={(open) => setDetailsOpen(stableKey, open)}
                  onActionOpenChange={(open) => setActionOpen(stableKey, open)}
                />
              );
            })
          )}
        </div>
      </div>
    </div>
  );
}

function formatIntervals(
  intervals: Array<{ l_min?: number | null; l_max?: number | null }> | null | undefined,
): string {
  if (intervals == null || intervals.length === 0) {
    return "-";
  }
  return intervals
    .map(
      (interval) =>
        `[${formatNumber(interval.l_min)}, ${formatNumber(interval.l_max)}]`,
    )
    .join(" ");
}

function preferDirectionText(direction: number | null | undefined): string {
  if (direction == null || !Number.isFinite(direction) || direction === 0) {
    return "none";
  }
  return direction > 0 ? "left" : "right";
}

function SearchFlag({
  label,
  on,
  deny,
}: {
  label: string;
  on: boolean | null | undefined;
  deny?: string | null;
}): JSX.Element {
  const denied = deny != null && deny !== "" && deny !== "ok";
  return (
    <span className={`search-space-flag ${on === true ? "on" : "off"}`}>
      {label}
      {denied ? `/${deny}` : ""}
    </span>
  );
}

function ActionTab({
  frame,
  activeLateralEscapeCandidateId,
  onSelectLateralEscapeCandidate,
}: {
  frame: SafetyGuardianDebugFrame | null;
  activeLateralEscapeCandidateId: string | null;
  onSelectLateralEscapeCandidate: (id: string) => void;
}): JSX.Element {
  const candidates = lateralEscapeCandidates(frame);
  const escapeActive = hasLateralEscapeEvaluation(frame);
  const evaluatedSides = (["left", "right"] as const).filter(
    (side) => frame?.lateral_escape?.[side]?.evaluated === true,
  );
  const space = frame?.search_space;
  const freeL = space?.lateral_free_l;

  return (
    <>
      <div className="panel-block">
        <div className="panel-title">搜索空间</div>
        {space == null ? (
          <div className="empty-row">no search space</div>
        ) : (
          <>
            <dl className="kv">
              <div>
                <dt>valid</dt>
                <dd>{formatBoolean(space.valid)}</dd>
              </div>
              <div>
                <dt>search</dt>
                <dd>{formatBoolean(space.search_required)}</dd>
              </div>
              <div>
                <dt>warning only</dt>
                <dd>{formatBoolean(space.warning_only)}</dd>
              </div>
              <div>
                <dt>primary</dt>
                <dd>{formatText(space.primary_evidence_id)}</dd>
              </div>
              <div>
                <dt>severity</dt>
                <dd>{formatText(space.severity)}</dd>
              </div>
              <div>
                <dt>source</dt>
                <dd>{formatText(space.source)}</dd>
              </div>
              <div>
                <dt>target</dt>
                <dd>{formatText(space.target_id)}</dd>
              </div>
              <div>
                <dt>prefer</dt>
                <dd>{preferDirectionText(space.prefer_direction)}</dd>
              </div>
            </dl>
            <div className="search-space-flags">
              <SearchFlag label="brake" on={space.allow_brake} />
              <SearchFlag label="small brake" on={space.allow_small_brake} />
              <SearchFlag
                deny={space.in_lane_left_deny_code}
                label="in-lane L"
                on={space.allow_in_lane_left}
              />
              <SearchFlag
                deny={space.in_lane_right_deny_code}
                label="in-lane R"
                on={space.allow_in_lane_right}
              />
              <SearchFlag
                deny={space.neighbor_left_deny_code}
                label="neighbor L"
                on={space.allow_neighbor_left}
              />
              <SearchFlag
                deny={space.neighbor_right_deny_code}
                label="neighbor R"
                on={space.allow_neighbor_right}
              />
            </div>
            <dl className="kv">
              <div>
                <dt>in-lane shift</dt>
                <dd>
                  {formatNumber(space.in_lane_shift_min_m)}–
                  {formatNumber(space.in_lane_shift_max_m)} m
                </dd>
              </div>
              <div>
                <dt>neighbor shift</dt>
                <dd>
                  {formatNumber(space.neighbor_shift_min_m)}–
                  {formatNumber(space.neighbor_shift_max_m)} m
                </dd>
              </div>
              <div>
                <dt>decel</dt>
                <dd>
                  {formatNumber(space.deceleration_min_mps2)}–
                  {formatNumber(space.deceleration_max_mps2)} m/s2
                </dd>
              </div>
              <div>
                <dt>small decel</dt>
                <dd>{formatNumber(space.small_deceleration_mps2)} m/s2</dd>
              </div>
              <div>
                <dt>horizon</dt>
                <dd>{formatNumber(space.horizon_sec)} s</dd>
              </div>
              <div>
                <dt>clearance</dt>
                <dd>{formatNumber(space.required_clearance_m)} m</dd>
              </div>
              <div>
                <dt>freespace</dt>
                <dd>{formatText(space.freespace_status)}</dd>
              </div>
            </dl>
            <div className="search-space-free-l">
              <div className="escape-head">
                <span>可通行 l</span>
                <span>
                  {freeL?.valid === true
                    ? `${freeL.passable?.length ?? 0} gaps`
                    : formatText(freeL?.invalid_reason)}
                </span>
              </div>
              <dl className="kv compact">
                <div>
                  <dt>window</dt>
                  <dd>
                    -{formatNumber(freeL?.window_back_m)} / +
                    {formatNumber(freeL?.window_front_m)} m
                  </dd>
                </div>
                <div>
                  <dt>half_w / buffer / min</dt>
                  <dd>
                    {formatNumber(freeL?.ego_half_width_m)} /{" "}
                    {formatNumber(freeL?.lat_search_buffer_m)} /{" "}
                    {formatNumber(freeL?.lat_search_min_width_m)} m
                  </dd>
                </div>
                <div>
                  <dt>passable</dt>
                  <dd>{formatIntervals(freeL?.passable)}</dd>
                </div>
                <div>
                  <dt>lat_search</dt>
                  <dd>{formatIntervals(freeL?.lat_search_space)}</dd>
                </div>
                <div>
                  <dt>occupied</dt>
                  <dd>{formatIntervals(freeL?.occupied)}</dd>
                </div>
              </dl>
            </div>
            <details className="raw-reason compact">
              <summary>search reason</summary>
              <pre>{formatText(space.reason)}</pre>
            </details>
          </>
        )}
      </div>
      <div className="panel-block">
        <div className="panel-title">候选轨迹</div>
        <dl className="kv">
          <div>
            <dt>enabled</dt>
            <dd>{formatBoolean(frame?.lateral_escape?.enabled)}</dd>
          </div>
          <div>
            <dt>evaluated</dt>
            <dd>{formatBoolean(frame?.lateral_escape?.evaluated)}</dd>
          </div>
          <div>
            <dt>selected</dt>
            <dd>{formatText(frame?.lateral_escape?.selected_direction)}</dd>
          </div>
          <div>
            <dt>trajectory id</dt>
            <dd>
              {formatNumber(frame?.action_trace?.selected_trajectory_id, 0)}
            </dd>
          </div>
        </dl>
        {!escapeActive ? (
          <div className="empty-row">lateral escape not evaluated</div>
        ) : (
          <>
            {evaluatedSides.length > 0 ? (
              <div className="escape-grid">
                {evaluatedSides.map((side) => {
                  const data = frame?.lateral_escape?.[side];
                  return (
                    <div className={sideStateClass(data?.valid)} key={side}>
                      <div className="escape-head">
                        <span>{side.toUpperCase()}</span>
                        <span>
                          {sideStateText(data?.evaluated, data?.valid)}
                        </span>
                      </div>
                      <dl className="kv compact">
                        <div>
                          <dt>shift</dt>
                          <dd>{formatNumber(data?.lateral_shift_m)} m</dd>
                        </div>
                        <div>
                          <dt>obs</dt>
                          <dd>{formatNumber(data?.obstacle_clearance_m)} m</dd>
                        </div>
                        <div>
                          <dt>path</dt>
                          <dd>{data?.avoidance_path?.length ?? 0}</dd>
                        </div>
                        <div>
                          <dt>lat acc</dt>
                          <dd>
                            {formatNumber(data?.max_lateral_acceleration_mps2)}{" "}
                            m/s2
                          </dd>
                        </div>
                      </dl>
                      <details className="raw-reason compact">
                        <summary>{side.toUpperCase()} reason</summary>
                        <pre>{formatText(data?.blocked_reason)}</pre>
                      </details>
                    </div>
                  );
                })}
              </div>
            ) : null}
            <div className="escape-candidate-list">
              {candidates.length === 0 ? (
                <div className="empty-row">no candidates</div>
              ) : (
                candidates.map((candidate, index) => {
                  const id = candidateId(candidate, index);
                  const isActive = id === activeLateralEscapeCandidateId;
                  return (
                    <button
                      className={[
                        "escape-candidate",
                        candidate.valid === true ? "valid" : "blocked",
                        candidate.selected === true ? "final" : "",
                        isActive ? "active" : "",
                      ]
                        .filter(Boolean)
                        .join(" ")}
                      key={id}
                      onClick={() => onSelectLateralEscapeCandidate(id)}
                      title={formatText(candidate.blocked_reason)}
                      type="button"
                    >
                      <span>{candidateLabel(candidate)}</span>
                      <span>
                        {candidate.selected === true
                          ? "FINAL"
                          : sideStateText(candidate.evaluated, candidate.valid)}
                      </span>
                    </button>
                  );
                })
              )}
            </div>
          </>
        )}
      </div>
    </>
  );
}

function OtherTab({
  frame,
  onOpenTaskTiming,
}: {
  frame: SafetyGuardianDebugFrame | null;
  onOpenTaskTiming?: () => void;
}): JSX.Element {
  const [collapsedStages, setCollapsedStages] = useState<Record<string, boolean>>(
    {},
  );
  const taskTraceGroups = useMemo(
    () => buildTaskTraceGroups(frame?.task_trace ?? []),
    [frame],
  );

  const toggleStage = (stageName: string) => {
    setCollapsedStages((current) => ({
      ...current,
      [stageName]: !current[stageName],
    }));
  };

  const totalMs = taskTraceGroups.reduce((sum, group) => {
    const duration = taskTraceGroupDurationMs(group);
    return sum + (duration ?? 0);
  }, 0);
  const failedCount = taskTraceGroups.filter(
    (group) => !taskTraceGroupSuccess(group),
  ).length;

  return (
    <div className="panel-block">
      <div className="panel-title frame-summary-title">
        <span>Task 运行时长</span>
        <button
          className="text-button task-timing-open"
          disabled={onOpenTaskTiming == null}
          onClick={() => onOpenTaskTiming?.()}
          title="打开任务耗时曲线窗口"
          type="button"
        >
          <ExternalLink size={14} />
          <span>曲线</span>
        </button>
      </div>
      <div className="risk-readable-summary">
        {taskTraceGroups.length === 0
          ? "No task trace data"
          : `${taskTraceGroups.length} stages · ${failedCount} failed · total ${formatNumber(
              totalMs,
              3,
            )} ms`}
      </div>
      <div className="task-trace-list">
        {taskTraceGroups.length === 0 ? (
          <div className="empty-state">no task trace data</div>
        ) : (
          taskTraceGroups.map((group) => {
            const groupDurationMs = taskTraceGroupDurationMs(group);
            const groupSuccess = taskTraceGroupSuccess(group);
            const groupDurationClass = taskTraceDurationClass(groupDurationMs);
            const hasChildren = group.children.length > 0;
            const isCollapsed = collapsedStages[group.name] === true;
            return (
              <div
                className={`task-trace-stage-group ${
                  groupSuccess ? "pass" : "fail"
                } latency-${groupDurationClass}`}
                key={group.name}
              >
                <button
                  className="task-trace-stage-toggle"
                  disabled={!hasChildren}
                  onClick={() => toggleStage(group.name)}
                  type="button"
                >
                  <span className="task-trace-stage-head">
                    <span className="task-trace-stage-name">
                      {hasChildren ? (
                        isCollapsed ? (
                          <ChevronRight size={14} />
                        ) : (
                          <ChevronDown size={14} />
                        )
                      ) : (
                        <span className="task-trace-stage-icon-spacer" />
                      )}
                      {group.name}
                    </span>
                    <span
                      className={`task-trace-duration latency-${groupDurationClass}`}
                    >
                      {formatNumber(groupDurationMs, 3)} ms
                    </span>
                  </span>
                  <span className="task-trace-stage-meta">
                    <span>{taskTraceGroupMeta(group)}</span>
                    {group.stageTrace != null ? (
                      <>
                        <span>
                          evidence {group.stageTrace.evidence_before}→
                          {group.stageTrace.evidence_after}
                        </span>
                        <span>
                          trajectories {group.stageTrace.trajectories_before}→
                          {group.stageTrace.trajectories_after}
                        </span>
                      </>
                    ) : null}
                  </span>
                  {group.stageTrace?.summary ? (
                    <small>{group.stageTrace.summary}</small>
                  ) : null}
                </button>
                {!isCollapsed && hasChildren ? (
                  <div className="task-trace-children">
                    {group.children.map((task, index) => {
                      const childDurationClass = taskTraceDurationClass(
                        task.duration_ms,
                      );
                      return (
                        <div
                          className={`task-trace-row ${
                            task.success ? "pass" : "fail"
                          } latency-${childDurationClass}`}
                          key={`${task.name}-${index}`}
                        >
                          <div className="task-trace-head">
                            <span>{taskTraceChildName(task.name)}</span>
                            <span
                              className={`task-trace-duration latency-${childDurationClass}`}
                            >
                              {formatNumber(task.duration_ms, 3)} ms
                            </span>
                          </div>
                          <div className="task-trace-meta">
                            <span>{task.success ? "PASS" : "FAIL"}</span>
                            <span>
                              evidence {task.evidence_before}→
                              {task.evidence_after}
                            </span>
                            <span>
                              trajectories {task.trajectories_before}→
                              {task.trajectories_after}
                            </span>
                          </div>
                          {task.summary ? <small>{task.summary}</small> : null}
                        </div>
                      );
                    })}
                  </div>
                ) : null}
              </div>
            );
          })
        )}
      </div>
    </div>
  );
}

export function InspectorPanel({
  currentFrame,
  activeLateralEscapeCandidateId,
  onSelectLateralEscapeCandidate,
  onOpenTaskTiming,
}: InspectorPanelProps): JSX.Element {
  const [tab, setTab] = useState<InspectorTab>("model");

  return (
    <aside className="inspector-panel">
      <nav className="inspector-owner-nav inspector-tab-nav" aria-label="debug tabs">
        {(["model", "risk", "action", "other"] as const).map((owner) => (
          <button
            aria-pressed={tab === owner}
            className={tab === owner ? "active" : ""}
            key={owner}
            onClick={() => setTab(owner)}
            title={tabHints[owner]}
            type="button"
          >
            <span className="inspector-tab-label">{tabLabels[owner]}</span>
            <span className="inspector-tab-hint">{tabHints[owner]}</span>
          </button>
        ))}
      </nav>

      <div className="inspector-tab-body">
        {tab === "model" ? <ModelTab frame={currentFrame} /> : null}
        {tab === "risk" ? <RiskTab frame={currentFrame} /> : null}
        {tab === "action" ? (
          <ActionTab
            activeLateralEscapeCandidateId={activeLateralEscapeCandidateId}
            frame={currentFrame}
            onSelectLateralEscapeCandidate={onSelectLateralEscapeCandidate}
          />
        ) : null}
        {tab === "other" ? (
          <OtherTab frame={currentFrame} onOpenTaskTiming={onOpenTaskTiming} />
        ) : null}
      </div>
    </aside>
  );
}
