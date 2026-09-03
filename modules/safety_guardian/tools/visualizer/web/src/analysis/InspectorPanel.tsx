import { ChevronDown, ChevronRight } from "lucide-react";
import { useMemo, useState } from "react";

import {
  ALARM_CHANNEL_LABELS,
  LateralEscapeSideDebug,
  RiskEvidenceDebug,
  RiskSeverity,
  SafetyGuardianDebugFrame,
  TaskTraceDebug,
  detectedRiskSeverity,
  detectedRiskSource,
  severityColor,
} from "../data/debugFrame";
import { VehicleStatePanel } from "./VehicleStatePanel";

export type InspectorTab = "model" | "risk" | "action" | "other";

interface InspectorPanelProps {
  currentFrame: SafetyGuardianDebugFrame | null;
  activeLateralEscapeCandidateId: string | null;
  onSelectLateralEscapeCandidate: (id: string) => void;
}

interface TaskTraceGroup {
  name: string;
  stageTrace: TaskTraceDebug | null;
  children: TaskTraceDebug[];
  order: number;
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
  if (isMeaningfulMetric(evidence.ttc_sec)) {
    return evidence.ttc_sec ?? null;
  }
  if (isMeaningfulMetric(evidence.time_to_overlap_sec)) {
    return evidence.time_to_overlap_sec ?? null;
  }
  return null;
}

function evidencePrimaryMetric(evidence: RiskEvidenceDebug): {
  label: string;
  value: number | null;
  unit: string;
} {
  switch (String(evidence.source ?? "")) {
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
      return {
        label: "longitudinal distance",
        value: evidence.longitudinal_distance_m ?? null,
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

function taskTraceChildName(taskName: string): string {
  const slashIndex = taskName.indexOf("/");
  return slashIndex >= 0 ? taskName.slice(slashIndex + 1) : taskName;
}

function taskTraceGroupDurationMs(group: TaskTraceGroup): number | null {
  if (group.stageTrace?.duration_ms != null) {
    return group.stageTrace.duration_ms;
  }
  const childDurations = group.children
    .map((child) => child.duration_ms)
    .filter((value): value is number => Number.isFinite(value));
  if (childDurations.length === 0) {
    return null;
  }
  return childDurations.reduce((sum, value) => sum + value, 0);
}

function taskTraceGroupSuccess(group: TaskTraceGroup): boolean {
  if (group.stageTrace != null) {
    return group.stageTrace.success;
  }
  return group.children.every((child) => child.success);
}

function taskTraceGroupMeta(group: TaskTraceGroup): string {
  const childText =
    group.children.length === 1 ? "1 child" : `${group.children.length} children`;
  const statusText = taskTraceGroupSuccess(group) ? "PASS" : "FAIL";
  return `${statusText} / ${childText}`;
}

function buildTaskTraceGroups(traces: TaskTraceDebug[]): TaskTraceGroup[] {
  const groups = new Map<string, TaskTraceGroup>();
  const ensureGroup = (name: string, order: number): TaskTraceGroup => {
    const existing = groups.get(name);
    if (existing != null) {
      existing.order = Math.min(existing.order, order);
      return existing;
    }
    const group: TaskTraceGroup = {
      name,
      stageTrace: null,
      children: [],
      order,
    };
    groups.set(name, group);
    return group;
  };

  traces.forEach((trace, index) => {
    const slashIndex = trace.name.indexOf("/");
    if (slashIndex > 0) {
      const stageName = trace.name.slice(0, slashIndex);
      ensureGroup(stageName, index).children.push(trace);
      return;
    }
    ensureGroup(trace.name, index).stageTrace = trace;
  });

  return [...groups.values()].sort((left, right) => left.order - right.order);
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
      <VehicleStatePanel frame={frame} />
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

  return (
    <>
      <div className="panel-block">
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

      <div className="panel-block">
        <div className="panel-title">Alarms</div>
        {alarms == null ? (
          <div className="risk-readable-summary alarm-idle">
            No alarms field in this log (re-run logsim to refresh JSONL)
          </div>
        ) : (
          <div className="alarm-channel-list">
            {ALARM_CHANNEL_LABELS.map((channel) => {
              const active = alarms[channel.key] === true;
              return (
                <details
                  className={`alarm-channel ${active ? "active" : "idle"}`}
                  key={channel.key}
                >
                  <summary>
                    <span className="alarm-status-dot" aria-hidden />
                    <span className="alarm-channel-label">{channel.label}</span>
                    <span className="alarm-channel-state">
                      {active ? "报警" : "正常"}
                    </span>
                  </summary>
                  <div className="alarm-channel-detail">
                    <dl className="kv compact">
                      <div>
                        <dt>channel</dt>
                        <dd>{channel.key}</dd>
                      </div>
                      <div>
                        <dt>active</dt>
                        <dd>{formatBoolean(active)}</dd>
                      </div>
                      <div>
                        <dt>severity hint</dt>
                        <dd>{active ? "WARNING+" : "NONE"}</dd>
                      </div>
                    </dl>
                  </div>
                </details>
              );
            })}
          </div>
        )}
      </div>

      <div className="panel-block">
        <div className="panel-title">
          Evidence <span className="panel-count">{evidences.length}</span>
        </div>
        <div className="evidence-list">
          {evidences.length === 0 ? (
            <div className="empty-state">none</div>
          ) : (
            evidences.map((evidence, index) => {
              const metric = evidencePrimaryMetric(evidence);
              const collisionTimeSec = evidenceCollisionTimeSec(evidence);
              const severity = (evidence.severity ?? "NONE") as RiskSeverity;
              return (
                <details
                  className="evidence-item expandable"
                  key={`${index}-${evidence.source}`}
                >
                  <summary className="evidence-head">
                    <span>{evidence.source}</span>
                    <span style={{ color: severityColor(severity) }}>
                      {evidence.severity}
                    </span>
                  </summary>
                  <div className="evidence-summary">
                    {evidence.source} · {metric.label}{" "}
                    {formatNumber(metric.value)} {metric.unit} · TTC{" "}
                    {formatNumber(collisionTimeSec)} s
                  </div>
                  <div className="key-evidence-grid compact-grid">
                    <div className="key-evidence-field">
                      <span>target</span>
                      <strong>{formatText(evidence.target_id)}</strong>
                    </div>
                    <div className="key-evidence-field">
                      <span>{metric.label}</span>
                      <strong>
                        {formatNumber(metric.value)} {metric.unit}
                      </strong>
                    </div>
                    <div className="key-evidence-field">
                      <span>TTC</span>
                      <strong>{formatNumber(collisionTimeSec)} s</strong>
                    </div>
                  </div>
                  <pre className="evidence-reason">
                    {formatText(evidence.reason)}
                  </pre>
                </details>
              );
            })
          )}
        </div>
      </div>
    </>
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

  return (
    <>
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
}: {
  frame: SafetyGuardianDebugFrame | null;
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
      <div className="panel-title">Task 运行时长</div>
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
        {tab === "other" ? <OtherTab frame={currentFrame} /> : null}
      </div>
    </aside>
  );
}
