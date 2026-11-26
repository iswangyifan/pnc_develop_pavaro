import { ChevronDown, ChevronRight, ExternalLink } from "lucide-react";
import { useLayoutEffect, useMemo, useRef, useState } from "react";
import { ObstacleSpeedAccelPanel } from "./ObstacleSpeedAccelPanel";

import {
  ALARM_CHANNEL_LABELS,
  ActionDebug,
  CollisionEventDebug,
  LateralEscapeSideDebug,
  RiskDetailsDebug,
  RiskEvidenceDebug,
  RiskSeverity,
  SafetyGuardianDebugFrame,
  SuggestedActionDebug,
  activeAlarmChannels,
  evidenceTargetId,
  evidenceTtcSec,
  collisionEventTtcSec,
  evidenceType,
  severityColor,
  suppressedAlarmChannels,
} from "../data/debugFrame";
import {
  buildTaskTraceGroups,
  frameProcessTimeMs,
  taskTraceChildName,
  taskTraceGroupDurationMs,
  taskTraceGroupMeta,
  taskTraceGroupSuccess,
} from "./taskTimingAnalysis";

export type InspectorTab = "model" | "risk" | "action" | "other";

interface InspectorPanelProps {
  frames: SafetyGuardianDebugFrame[];
  currentIndex: number;
  onSelectFrame: (index: number) => void;
  accelerationObstacleId: number | null;
  onSelectAccelerationObstacle: (id: number) => void;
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
  model: "Model",
  risk: "Risk",
  action: "Action",
  other: "Other",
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

function candidateBlockedReason(
  candidate: LateralEscapeSideDebug,
): string {
  const reason = formatText(candidate.blocked_reason);
  if (candidate.valid === true) {
    return "valid";
  }
  if (reason === "-") {
    return "blocked";
  }
  return reason.length > 48 ? `${reason.slice(0, 48)}…` : reason;
}

function candidateLabel(candidate: LateralEscapeSideDebug): string {
  const id = (candidate.candidate_id || candidate.direction || "candidate").toString();
  if (id.startsWith("FOLLOWED:")) {
    return id;
  }
  return id;
}

function isFollowedCandidate(candidate: LateralEscapeSideDebug): boolean {
  return String(candidate.candidate_id ?? "").startsWith("FOLLOWED:");
}

function avoidanceFsmState(
  frame: SafetyGuardianDebugFrame | null,
): "IDLE" | "ACTIVE" | "" {
  const raw = String(frame?.lateral_escape?.avoidance_state ?? "")
    .trim()
    .toUpperCase();
  if (raw === "ACTIVE" || raw.startsWith("ACTIVE/")) {
    return "ACTIVE";
  }
  if (raw === "IDLE") {
    return "IDLE";
  }
  return "";
}

function avoidanceFsmMode(
  frame: SafetyGuardianDebugFrame | null,
): "SEARCH" | "HOLD" | "BRAKE_ONLY" | "" {
  if (avoidanceFsmState(frame) !== "ACTIVE") {
    return "";
  }
  const raw = String(frame?.lateral_escape?.avoidance_mode ?? "")
    .trim()
    .toUpperCase();
  if (raw === "HOLD") {
    return "HOLD";
  }
  if (raw === "SEARCH") {
    return "SEARCH";
  }
  if (raw === "BRAKE_ONLY") {
    return "BRAKE_ONLY";
  }
  return "";
}

function AvoidanceFsmBlock({
  frame,
}: {
  frame: SafetyGuardianDebugFrame | null;
}): JSX.Element {
  const state = avoidanceFsmState(frame);
  const mode = avoidanceFsmMode(frame);
  const reason = formatText(frame?.lateral_escape?.avoidance_reason);
  const confirmCount = frame?.lateral_escape?.planning_clear_exit_count;

  return (
    <div className="panel-block">
      <div className="panel-title">横向避让状态机</div>
      <div className="avoidance-fsm" aria-label="lateral avoidance state machine">
        <div
          className={[
            "avoidance-fsm-node",
            "idle",
            state === "IDLE" ? "current" : "",
          ]
            .filter(Boolean)
            .join(" ")}
        >
          <strong>IDLE</strong>
          <span>不搜不跟</span>
        </div>
        <div className="avoidance-fsm-edges">
          <div
            className={[
              "avoidance-fsm-edge",
              "enter",
              state === "ACTIVE" ? "hot" : "",
            ]
              .filter(Boolean)
              .join(" ")}
          >
            ≥IMM →
          </div>
          <div
            className={[
              "avoidance-fsm-edge",
              "exit",
              state === "IDLE" ? "hot" : "",
            ]
              .filter(Boolean)
              .join(" ")}
          >
            ← 规划清 N 帧
          </div>
        </div>
        <div
          className={[
            "avoidance-fsm-node",
            "active",
            state === "ACTIVE" ? "current" : "",
          ]
            .filter(Boolean)
            .join(" ")}
        >
          <strong>ACTIVE</strong>
          <div className="avoidance-fsm-sub">
            <div
              className={[
                "avoidance-fsm-subnode",
                mode === "BRAKE_ONLY" ? "current" : "",
              ]
                .filter(Boolean)
                .join(" ")}
            >
              <strong>BRAKE_ONLY</strong>
              <span>只纵向</span>
            </div>
            <div
              className={[
                "avoidance-fsm-subnode",
                mode === "SEARCH" ? "current" : "",
              ]
                .filter(Boolean)
                .join(" ")}
            >
              <strong>SEARCH</strong>
              <span>搜横向</span>
            </div>
            <div
              className={[
                "avoidance-fsm-subnode",
                mode === "HOLD" ? "current" : "",
              ]
                .filter(Boolean)
                .join(" ")}
            >
              <strong>HOLD</strong>
              <span>跟逃逸</span>
            </div>
          </div>
        </div>
      </div>
      <dl className="kv compact avoidance-fsm-meta">
        <div>
          <dt>mode</dt>
          <dd>{mode || "-"}</dd>
        </div>
        <div>
          <dt>reason</dt>
          <dd>{reason}</dd>
        </div>
        <div>
          <dt>confirm</dt>
          <dd>
            {confirmCount != null && Number.isFinite(confirmCount)
              ? `${confirmCount}`
              : "-"}
          </dd>
        </div>
      </dl>
    </div>
  );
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
    // Hide target_id / longitudinal_distance_m / center_distance_m /
    // time_to_overlap_sec from the Evidence panel (still in JSONL if written).
    const fields: EvidenceFieldEntry[] = [
      { label: "obstacle_id", value: formatText(details.obstacle_id?.toString()) },
      { label: "gate", value: formatText(details.gate) },
      { label: "obstacle_type", value: formatText(details.obstacle_type?.toString()) },
      { label: "direction", value: formatText(details.direction) },
      { label: "ttc_sec", value: formatEvidenceMetric(details.ttc_sec, 3, "s") },
      { label: "gap_m", value: formatEvidenceMetric(details.gap_m, 3, "m") },
      {
        label: "lateral_distance_m",
        value: formatEvidenceMetric(details.lateral_distance_m, 3, "m"),
      },
      {
        label: "d_rss_m",
        value: formatEvidenceMetric(details.d_rss_m, 3, "m"),
      },
      {
        label: "req_decel_mps2",
        value: formatEvidenceMetric(details.req_decel_mps2, 3, "m/s²"),
      },
      { label: "confidence", value: formatEvidenceMetric(details.confidence, 3) },
      { label: "capped", value: formatBoolean(details.capped) },
      {
        label: "cap_reason",
        value: formatText(
          details.cap_reason != null && String(details.cap_reason).length > 0
            ? details.cap_reason
            : "-",
        ),
      },
    ];
    if (details.ttc_hit != null || details.gap_hit != null || details.decel_hit != null) {
      fields.splice(
        2,
        0,
        { label: "ttc_hit", value: formatBoolean(details.ttc_hit) },
        { label: "gap_hit", value: formatBoolean(details.gap_hit) },
        { label: "decel_hit", value: formatBoolean(details.decel_hit) },
      );
    }
    if (details.contact != null && String(details.contact).length > 0) {
      const contactAt = fields.findIndex((field) => field.label === "obstacle_type");
      fields.splice(contactAt < 0 ? 2 : contactAt, 0, {
        label: "contact",
        value: formatText(details.contact),
      });
    }
    if (details.opening_exempt != null) {
      fields.push({
        label: "opening_exempt",
        value: formatBoolean(details.opening_exempt),
      });
    }
    return fields;
  }
  if (kind === "ObstacleNearDetails") {
    const fields: EvidenceFieldEntry[] = [
      { label: "gate", value: formatText(details.gate) },
      { label: "obstacle_id", value: formatText(details.obstacle_id?.toString()) },
      { label: "hit_left", value: formatBoolean(details.hit_left) },
      { label: "hit_right", value: formatBoolean(details.hit_right) },
      { label: "gap_m", value: formatEvidenceMetric(details.gap_m, 3, "m") },
      { label: "ttc_lat_sec", value: formatEvidenceMetric(details.ttc_lat_sec, 3, "s") },
      { label: "v_close_mps", value: formatEvidenceMetric(details.v_close_mps, 3, "m/s") },
      { label: "capped", value: formatBoolean(details.capped) },
      {
        label: "cap_reason",
        value: formatText(
          details.cap_reason != null && String(details.cap_reason).length > 0
            ? details.cap_reason
            : "-",
        ),
      },
      { label: "lon_departing", value: formatBoolean(details.lon_departing) },
      { label: "cutout", value: formatBoolean(details.cutout) },
      {
        label: "imm_rear_mode",
        value: formatText(
          details.imm_rear_mode != null && String(details.imm_rear_mode).length > 0
            ? details.imm_rear_mode
            : "-",
        ),
      },
      {
        label: "behind_imm_rear",
        value: formatBoolean(details.behind_imm_rear),
      },
    ];
    if (details.contact != null && String(details.contact).length > 0) {
      fields.splice(1, 0, {
        label: "contact",
        value: formatText(details.contact),
      });
    }
    if (isMeaningfulMetric(details.ttc_coll_sec)) {
      fields.splice(fields.findIndex((f) => f.label === "ttc_lat_sec") + 1, 0, {
        label: "ttc_coll_sec",
        value: formatEvidenceMetric(details.ttc_coll_sec, 3, "s"),
      });
    }
    if (isMeaningfulMetric(details.body_gap_m)) {
      fields.splice(fields.findIndex((f) => f.label === "gap_m") + 1, 0, {
        label: "body_gap_m",
        value: formatEvidenceMetric(details.body_gap_m, 3, "m"),
      });
    }
    if (isMeaningfulMetric(details.lon_gap_rate_mps)) {
      fields.push({
        label: "lon_gap_rate_mps",
        value: formatEvidenceMetric(details.lon_gap_rate_mps, 3, "m/s"),
      });
    }
    fields.push({
      label: "obstacle_type",
      value: formatText(details.obstacle_type?.toString()),
    });
    if (details.confidence != null && Number(details.confidence) > 0) {
      fields.push({
        label: "confidence",
        value: formatEvidenceMetric(details.confidence, 3),
      });
    }
    return fields;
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
      value: formatText(
        action?.lateral_not_action ?? evidence.lateral_not_action,
      ),
    },
    {
      label: "lon_not_action",
      value: formatText(
        action?.lon_not_action ?? evidence.lon_not_action,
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
  const nearSide =
    details?.kind === "ObstacleNearDetails"
      ? details.hit_left && details.hit_right
        ? "LR"
        : details.hit_left
          ? "L"
          : details.hit_right
            ? "R"
            : null
      : null;
  const evidenceGate =
    details?.gate != null && String(details.gate).length > 0
      ? String(details.gate)
      : null;
  const gradeArms =
    details?.ttc_hit != null || details?.gap_hit != null || details?.decel_hit != null
      ? `ttc_hit=${details?.ttc_hit === true ? "Y" : "N"} gap_hit=${
          details?.gap_hit === true ? "Y" : "N"
        } decel_hit=${details?.decel_hit === true ? "Y" : "N"}`
      : null;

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
            {formatText(targetId || evidence.evidence_key)}
            {evidenceGate ? ` · ${evidenceGate}` : ""}
            {gradeArms ? ` · ${gradeArms}` : ""}
            {nearSide ? ` · ${nearSide}` : ""} · {metric.label}{" "}
            {formatEvidenceMetric(metric.value, 2, metric.unit)} · TTC{" "}
            {formatEvidenceMetric(collisionTimeSec, 2, "s")}
          </span>
        </span>
        <span style={{ color: severityColor(severity) }}>
          {evidence.severity}
          {evidence.upgraded_by_observer_emergency === true ? " · 手动" : null}
        </span>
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
          <div className="key-evidence-field">
            <span>upgraded_by_observer_emergency</span>
            <strong>
              {evidence.upgraded_by_observer_emergency === true
                ? "true"
                : "false"}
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

function collisionEventStableKey(
  event: CollisionEventDebug,
  index: number,
): string {
  const source = String(event.source ?? "NONE").trim() || "NONE";
  const target = String(event.target_id ?? "").trim();
  const trigger = String(event.trigger_type ?? "").trim();
  if (target.length > 0) {
    return `${source}:${target}:${trigger}`;
  }
  return `${source}:${index}:${trigger}`;
}

function collisionEventFields(event: CollisionEventDebug): EvidenceFieldEntry[] {
  return [
    {
      label: "trajectory_source",
      value: formatText(event.trajectory_source),
    },
    { label: "source", value: formatText(event.source) },
    { label: "severity", value: formatText(event.severity) },
    { label: "target_id", value: formatText(event.target_id) },
    { label: "ttc_sec", value: formatEvidenceMetric(collisionEventTtcSec(event), 3, "s") },
    {
      label: "track_duration_sec",
      value: formatEvidenceMetric(event.track_duration_sec, 2, "s"),
    },
    { label: "contact_valid", value: formatBoolean(event.contact_valid) },
    { label: "contact_region", value: formatText(event.contact_region) },
    { label: "contact_body", value: formatText(event.contact_body) },
    { label: "contact_x", value: formatEvidenceMetric(event.contact_x, 2, "m") },
    { label: "contact_y", value: formatEvidenceMetric(event.contact_y, 2, "m") },
    { label: "ego_s", value: formatEvidenceMetric(event.ego_s, 2, "m") },
    {
      label: "path_s_begin",
      value: formatEvidenceMetric(event.path_s_begin, 2, "m"),
    },
    {
      label: "path_s_end",
      value: formatEvidenceMetric(event.path_s_end, 2, "m"),
    },
    {
      label: "obstacle_x",
      value: formatEvidenceMetric(event.obstacle_x, 2, "m"),
    },
    {
      label: "obstacle_y",
      value: formatEvidenceMetric(event.obstacle_y, 2, "m"),
    },
    {
      label: "obstacle_heading",
      value: formatEvidenceMetric(event.obstacle_heading, 3, "rad"),
    },
    { label: "overlap", value: formatBoolean(event.overlap) },
    { label: "trigger_type", value: formatText(event.trigger_type) },
    {
      label: "contour_distance_m",
      value: formatEvidenceMetric(event.contour_distance_m, 2, "m"),
    },
    {
      label: "buffered_contour_distance_m",
      value: formatEvidenceMetric(event.buffered_contour_distance_m, 2, "m"),
    },
    {
      label: "risk_distance_m",
      value: formatEvidenceMetric(event.risk_distance_m, 2, "m"),
    },
  ];
}

function CollisionEventItem({
  event,
  open,
  onOpenChange,
}: {
  event: CollisionEventDebug;
  open: boolean;
  onOpenChange: (open: boolean) => void;
}): JSX.Element {
  const detailsRef = useRef<HTMLDetailsElement>(null);
  const severity = (event.severity ?? "NONE") as RiskSeverity;
  const source = String(event.source ?? "NONE");
  const targetId = String(event.target_id ?? "").trim();
  const region = String(event.contact_region ?? "").trim();
  const fields = collisionEventFields(event);

  useLayoutEffect(() => {
    const node = detailsRef.current;
    if (node != null && node.open !== open) {
      node.open = open;
    }
  });

  return (
    <details ref={detailsRef} className="evidence-item expandable" open={open}>
      <summary
        className="evidence-head"
        onClick={(clickEvent) => {
          clickEvent.preventDefault();
          onOpenChange(!open);
        }}
      >
        <span className="evidence-head-main">
          <span className="evidence-head-type">{source}</span>
          <span className="evidence-head-meta">
            {formatText(targetId)} · TTC{" "}
            {formatEvidenceMetric(collisionEventTtcSec(event), 2, "s")} · track{" "}
            {formatEvidenceMetric(event.track_duration_sec, 2, "s")}
            {region ? ` · ${region}` : ""}
            {event.overlap ? " · overlap" : ""}
          </span>
        </span>
        <span style={{ color: severityColor(severity) }}>
          {event.severity ?? "NONE"}
        </span>
      </summary>
      <div className="evidence-detail">
        <div className="key-evidence-grid">
          {fields.map((field) => (
            <div className="key-evidence-field" key={field.label}>
              <span>{field.label}</span>
              <strong
                style={
                  field.label === "severity"
                    ? { color: severityColor(severity) }
                    : undefined
                }
              >
                {field.value}
              </strong>
            </div>
          ))}
        </div>
        <pre className="evidence-reason">{formatText(event.reason)}</pre>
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
      value: firstFiniteMetric(details.gap_m),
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
    case "SIDE_VRU":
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

function formatYawRateSanitizeHint(
  ego: SafetyGuardianDebugFrame["ego"] | null | undefined,
): string | null {
  if (
    ego == null ||
    ego.yaw_rate_sanitize_valid !== true ||
    ego.yaw_rate_sanitize_clamped !== true
  ) {
    return null;
  }
  const raw = ego.yaw_rate_sanitize_raw_radps;
  const ema = ego.yaw_rate_sanitize_ema_radps;
  const rmv = ego.yaw_rate_sanitize_result_radps;
  if (
    raw == null ||
    ema == null ||
    rmv == null ||
    !Number.isFinite(raw) ||
    !Number.isFinite(ema) ||
    !Number.isFinite(rmv)
  ) {
    return null;
  }
  // Show when sanitize changed raw → rmv (before EMA).
  if (Math.abs(raw - rmv) < 1.0e-9) {
    return null;
  }
  const toDps = (radps: number) => ((radps * 180) / Math.PI).toFixed(2);
  return `剔除 RAW=${toDps(raw)} RMV=${toDps(rmv)} EMA=${toDps(ema)} °/s`;
}

// Geometry source of the curve gate (mirrors CurveGateState::source).
const CURVE_GATE_SOURCE_LABELS: Record<number, string> = {
  1: "lane_center",
  2: "reference_line",
  3: "right_boundary",
  4: "left_boundary",
  5: "projected",
  6: "planning_path",
  7: "motion",
};

function finiteOrNull(value: number | null | undefined): number | null {
  return value != null && Number.isFinite(value) ? value : null;
}

/** TTC text: "-" when absent (>=1e8 is the "no hit" sentinel). */
function ttcText(value: number | null | undefined): string {
  const ttc = finiteOrNull(value);
  if (ttc == null || ttc >= 1.0e8) {
    return "-";
  }
  return ttc.toFixed(2);
}

/**
 * 道路偏离判定原因（曲线门控 + 主功能轨迹交叉验证）。
 *
 * 只描述"本帧为什么报/为什么没升级"，不重复 evidence.reason 的几何细节。
 */
function roadDepartureDecisionText(
  frame: SafetyGuardianDebugFrame | null,
): string {
  const rd = frame?.road_departure;
  if (rd == null) {
    return "-";
  }
  const parts: string[] = [];
  if (rd.lane_quality_untrusted === true) {
    return (
      `车道线质量无效（${rd.lane_mark_invalid_count ?? 0}/${rd.lane_mark_count ?? 0} 条 quality=0），` +
      "本帧道路边界整体不可用，道路偏离完全抑制（不报警、不升级、ELKA 不 arm）"
    );
  }
  if (rd.plan_cross_check_enabled !== true) {
    parts.push("主功能交叉验证未启用");
  } else if (rd.plan_available !== true) {
    parts.push("主功能轨迹不可用，按原逻辑处理");
  } else if (rd.plan_tracking_ok === false) {
    parts.push("主功能跟踪误差过大，其判定不采信");
  } else if (rd.escalate_deferred === true) {
    parts.push("主功能轨迹判为更安全，本帧只报 WARNING（ELKA 不 arm）");
  } else if (rd.plan_risk === true) {
    parts.push("主功能轨迹同样越界，按原 TTC 阈值升级");
  } else if (rd.predicted_hit === true) {
    // Plan was the safer verdict but the TTC already reached the release point,
    // so the delay is over and the hit escalates -- capped at IMMINENT.
    parts.push(
      `主功能轨迹无风险，预测 TTC=${ttcText(rd.predicted_ttc_sec)}s 已到延缓释放点，` +
        (rd.severity_capped_at_imminent === true
          ? "按 IMMINENT 升级（不给 CRITICAL）"
          : "按正常阈值升级"),
    );
  } else {
    parts.push("主功能轨迹无风险，本帧预测通道无命中");
  }
  if (rd.cap_reason != null && rd.cap_reason !== "" && rd.cap_reason !== "off") {
    parts.push(`弯道门控=${rd.cap_reason}`);
  }
  if (rd.geometry_untrusted === true) {
    parts.push("边界不可信（领航车已越过），封顶 WARNING");
  }
  return parts.join("；");
}

function RoadDepartureDecisionBlock({
  frame,
}: {
  frame: SafetyGuardianDebugFrame | null;
}): JSX.Element | null {
  const rd = frame?.road_departure;
  if (rd == null) {
    return null;
  }
  const radius = finiteOrNull(rd.radius_m);
  const planTtcText = ttcText(rd.plan_ttc_sec);
  const trackingError = finiteOrNull(rd.plan_tracking_error_m);
  const predictedExceed = finiteOrNull(rd.predicted_exceed_m);
  const escalationTtc = ttcText(rd.predicted_escalation_ttc_sec);
  const sourceLabel =
    rd.geometry_source != null
      ? CURVE_GATE_SOURCE_LABELS[rd.geometry_source] ?? `source ${rd.geometry_source}`
      : "-";
  const sideText =
    rd.inside_side === 1 ? "left" : rd.inside_side === -1 ? "right" : "-";
  return (
    <details className="panel-block risk-tab-road-departure">
      <summary className="panel-title">
        道路偏离判定
        <span className="panel-count">
          门控 {rd.gate_active === true ? "on" : "off"} · 交叉验证{" "}
          {rd.plan_cross_check_enabled === true ? "on" : "off"}
        </span>
      </summary>
      <div className="risk-readable-summary risk-summary-note">
        {roadDepartureDecisionText(frame)}
      </div>
      <dl className="kv compact risk-summary-detail">
        <div>
          <dt>lane quality</dt>
          <dd>
            {rd.lane_quality_gate_enabled === true ? "gate on" : "gate off"} ·
            invalid {rd.lane_mark_invalid_count ?? 0}/{rd.lane_mark_count ?? 0}
            {rd.lane_quality_untrusted === true ? " · 本帧完全抑制" : ""}
          </dd>
        </div>
        <div>
          <dt>curve gate</dt>
          <dd>
            {rd.cap_reason ?? "-"}
            {radius != null ? ` · R=${radius.toFixed(0)}m` : ""}
            {` · ${sourceLabel}`}
            {` · inside=${sideText}`}
          </dd>
        </div>
        <div>
          <dt>plan trajectory</dt>
          <dd>
            {rd.plan_available === true ? "available" : "unavailable"} · risk{" "}
            {rd.plan_risk === true ? "yes" : "no"} · TTC {planTtcText}
          </dd>
        </div>
        <div>
          <dt>plan trust</dt>
          <dd>
            {rd.plan_tracking_ok === true ? "ok" : "rejected"}
            {trackingError != null
              ? ` · tracking_error=${trackingError.toFixed(3)}m`
              : ""}
          </dd>
        </div>
        <div>
          <dt>yaw-rate TTC</dt>
          <dd>
            {ttcText(rd.predicted_ttc_sec)}s
            {predictedExceed != null
              ? ` · exceed=${predictedExceed.toFixed(3)}m`
              : ""}
            {rd.current_body_hit === true ? " · 当前车身已越界" : ""}
          </dd>
        </div>
        <div>
          <dt>escalation</dt>
          <dd>
            {rd.escalate_deferred === true
              ? "deferred → WARNING"
              : `normal (TTC ${escalationTtc}s)${
                  rd.severity_capped_at_imminent === true
                    ? " · 封顶 IMMINENT"
                    : " · 可到 CRITICAL"
                }`}
          </dd>
        </div>
      </dl>
    </details>
  );
}

function RiskTab({
  frame,
}: {
  frame: SafetyGuardianDebugFrame | null;
}): JSX.Element {
  const evidences = frame?.risk_evidences ?? [];
  const collisionEvents = frame?.collision_events ?? [];
  const alarms = frame?.safety_codriver?.alarms;
  const publishedAlarms = frame?.safety_codriver?.published_alarms;
  const yawRateSanitizeHint = formatYawRateSanitizeHint(frame?.ego);

  const [expandedEvidenceKeys, setExpandedEvidenceKeys] = useState<
    Record<string, boolean>
  >({});
  const [expandedDetailsKeys, setExpandedDetailsKeys] = useState<
    Record<string, boolean>
  >({});
  const [expandedActionKeys, setExpandedActionKeys] = useState<
    Record<string, boolean>
  >({});
  const [expandedCollisionKeys, setExpandedCollisionKeys] = useState<
    Record<string, boolean>
  >({});
  const [showAllAlarms, setShowAllAlarms] = useState(false);

  const computedAlarmChannels = useMemo(
    () => activeAlarmChannels(alarms),
    [alarms],
  );
  const publishedAlarmChannels = useMemo(
    () => activeAlarmChannels(publishedAlarms),
    [publishedAlarms],
  );
  const suppressedChannels = useMemo(
    () => suppressedAlarmChannels(alarms, publishedAlarms),
    [alarms, publishedAlarms],
  );
  const hasPublishedAlarms = publishedAlarms != null;

  const setEvidenceOpen = (key: string, open: boolean) => {
    setExpandedEvidenceKeys((previous) => ({ ...previous, [key]: open }));
  };
  const setDetailsOpen = (key: string, open: boolean) => {
    setExpandedDetailsKeys((previous) => ({ ...previous, [key]: open }));
  };
  const setActionOpen = (key: string, open: boolean) => {
    setExpandedActionKeys((previous) => ({ ...previous, [key]: open }));
  };
  const setCollisionOpen = (key: string, open: boolean) => {
    setExpandedCollisionKeys((previous) => ({ ...previous, [key]: open }));
  };

  return (
    <div className="risk-tab-layout">
      <RoadDepartureDecisionBlock frame={frame} />

      <div className="panel-block risk-tab-alarms">
        <div className="panel-title">
          Alarms
          <span className="panel-count">
            计算 {computedAlarmChannels.length}
            {hasPublishedAlarms
              ? ` · 输出 ${publishedAlarmChannels.length}`
              : ""}
          </span>
        </div>
        {alarms == null ? (
          <div className="risk-readable-summary alarm-idle">
            No alarms field in this log (re-run logsim to refresh JSONL)
          </div>
        ) : (
          <>
            <div className="alarm-chip-row">
              {computedAlarmChannels.length === 0 ? (
                <span className="alarm-idle-label">无报警</span>
              ) : (
                computedAlarmChannels.map((channel) => {
                  const publishedOff =
                    hasPublishedAlarms &&
                    suppressedChannels.some((item) => item.key === channel.key);
                  return (
                    <span
                      className={`alarm-chip${publishedOff ? " suppressed" : ""}`}
                      key={channel.key}
                    >
                      {channel.label}
                      {publishedOff ? " · 输出被裁" : ""}
                    </span>
                  );
                })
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
                  const computed = alarms[channel.key] === true;
                  const published = hasPublishedAlarms
                    ? publishedAlarms[channel.key] === true
                    : null;
                  const suppressed = computed && published === false;
                  return (
                    <div
                      className={`alarm-channel ${
                        computed ? "active" : "idle"
                      }${suppressed ? " suppressed" : ""}`}
                      key={channel.key}
                    >
                      <div className="alarm-channel-row">
                        <span className="alarm-status-dot" aria-hidden />
                        <span className="alarm-channel-label">{channel.label}</span>
                        <span className="alarm-channel-state">
                          计算 {computed ? "on" : "off"}
                          {published == null
                            ? ""
                            : ` / 输出 ${published ? "on" : "off"}`}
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

      <div className="panel-block risk-tab-collision-events">
        <div className="panel-title">
          Collision Events{" "}
          <span className="panel-count">{collisionEvents.length}</span>
          {yawRateSanitizeHint != null ? (
            <span className="panel-inline-hint" title="横摆舵角变化额度限幅">
              {yawRateSanitizeHint}
            </span>
          ) : null}
        </div>
        <div className="evidence-list">
          {collisionEvents.length === 0 ? (
            <div className="empty-state">none</div>
          ) : (
            collisionEvents.map((event, index) => {
              const stableKey = collisionEventStableKey(event, index);
              return (
                <CollisionEventItem
                  event={event}
                  key={stableKey}
                  open={expandedCollisionKeys[stableKey] === true}
                  onOpenChange={(open) => setCollisionOpen(stableKey, open)}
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

function hasIntervals(
  intervals: Array<{ l_min?: number | null; l_max?: number | null }> | null | undefined,
): boolean {
  return intervals != null && intervals.length > 0;
}

function actionFlag(
  snapshot: Partial<ActionDebug> | null | undefined,
  key: "emergency_brake" | "emergency_steering" | "decelerate_isvalid" | "steering_isvalid",
): string {
  return formatBoolean(snapshot?.[key]);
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
  const computedAction = frame?.safety_codriver?.action_snapshot;
  const publishedAction = frame?.safety_codriver?.final_output_snapshot ?? frame?.action;

  return (
    <>
      <div className="panel-block">
        <div className="panel-title">控制 · 计算 / 输出</div>
        <div className="alarm-legend">
          <span>计算 = action_snapshot</span>
          <span>输出 = final_output_snapshot</span>
        </div>
        <dl className="kv compact">
          <div>
            <dt>brake</dt>
            <dd>
              计算 {actionFlag(computedAction, "emergency_brake")} / 输出{" "}
              {actionFlag(publishedAction, "emergency_brake")}
            </dd>
          </div>
          <div>
            <dt>steer</dt>
            <dd>
              计算 {actionFlag(computedAction, "emergency_steering")} / 输出{" "}
              {actionFlag(publishedAction, "emergency_steering")}
            </dd>
          </div>
          <div>
            <dt>decelerate</dt>
            <dd>
              计算 {formatNumber(computedAction?.decelerate)} / 输出{" "}
              {formatNumber(publishedAction?.decelerate)}
            </dd>
          </div>
          <div>
            <dt>steering</dt>
            <dd>
              计算 {formatNumber(computedAction?.steering)} / 输出{" "}
              {formatNumber(publishedAction?.steering)}
            </dd>
          </div>
        </dl>
      </div>
      <div className="panel-block">
        <div className="panel-title">搜索空间</div>
        {freeL?.valid === true ? (
          <div className="search-space-free-l">
            <div className="escape-head">
              <span>可通行 l</span>
              <span>{freeL.passable?.length ?? 0} gaps</span>
            </div>
            <dl className="kv compact">
              {hasIntervals(freeL.passable) ? (
                <div>
                  <dt>passable</dt>
                  <dd>{formatIntervals(freeL.passable)}</dd>
                </div>
              ) : null}
              <div>
                <dt>lat_search</dt>
                <dd>{formatIntervals(freeL.lat_search_space)}</dd>
              </div>
              {hasIntervals(freeL.occupied) ? (
                <div>
                  <dt>occupied</dt>
                  <dd>{formatIntervals(freeL.occupied)}</dd>
                </div>
              ) : null}
            </dl>
          </div>
        ) : (
          <div className="empty-row">no free-l</div>
        )}
      </div>
      <AvoidanceFsmBlock frame={frame} />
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
            <dt>target_l</dt>
            <dd>{formatNumber(frame?.lateral_escape?.sticky_target_l_m)} m</dd>
          </div>
          <div>
            <dt>current_target_l</dt>
            <dd>{formatNumber(frame?.lateral_escape?.current_target_l_m)} m</dd>
          </div>
          <div>
            <dt>dl</dt>
            <dd>{formatNumber(frame?.lateral_escape?.current_target_dl_m)} m</dd>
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
                          <dt>横向加速度峰值</dt>
                          <dd>
                            {formatNumber(data?.max_lateral_acceleration_mps2, 3)}{" "}
                            m/s²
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
                        {isFollowedCandidate(candidate)
                          ? "FOLLOWED"
                          : candidate.selected === true
                          ? "FINAL"
                          : candidateBlockedReason(candidate)}
                      </span>
                      <span className="escape-candidate-peak">
                        横向加速度峰值{" "}
                        {formatNumber(candidate.max_lateral_acceleration_mps2, 3)} m/s²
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

  const totalMs = frameProcessTimeMs(frame) ?? 0;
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
  frames,
  currentIndex,
  onSelectFrame,
  accelerationObstacleId,
  onSelectAccelerationObstacle,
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
        {tab === "model" ? <><ObstacleSpeedAccelPanel frames={frames} currentIndex={currentIndex}
          onSelectFrame={onSelectFrame} selectedId={accelerationObstacleId}
          onSelectObstacle={onSelectAccelerationObstacle} /><ModelTab frame={currentFrame} /></> : null}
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
