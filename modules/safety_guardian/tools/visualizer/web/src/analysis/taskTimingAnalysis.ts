import type {
  SafetyGuardianDebugFrame,
  TaskTraceDebug,
} from "../data/debugFrame";

export interface TaskTraceGroup {
  name: string;
  stageTrace: TaskTraceDebug | null;
  children: TaskTraceDebug[];
  order: number;
}

export interface TaskTimingItem {
  id: string;
  name: string;
  stage: string;
  kind: "total" | "stage" | "task";
  parentId: string | null;
  color: string;
}

export interface TaskTimingSeriesItem extends TaskTimingItem {
  durationMs: Array<number | null>;
  percent: Array<number | null>;
}

export interface TaskTimingSeries {
  frameIndex: number[];
  timestampSec: Array<number | null>;
  items: TaskTimingSeriesItem[];
}

const TASK_TIMING_COLORS = [
  "#2563eb",
  "#dc2626",
  "#059669",
  "#d97706",
  "#7c3aed",
  "#db2777",
  "#0891b2",
  "#65a30d",
  "#ea580c",
  "#4f46e5",
  "#0f766e",
  "#9333ea",
];

export function taskTraceChildName(taskName: string): string {
  const slashIndex = taskName.indexOf("/");
  return slashIndex >= 0 ? taskName.slice(slashIndex + 1) : taskName;
}

export function taskTraceGroupDurationMs(group: TaskTraceGroup): number | null {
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

export function taskTraceGroupSuccess(group: TaskTraceGroup): boolean {
  if (group.stageTrace != null) {
    return group.stageTrace.success;
  }
  return group.children.every((child) => child.success);
}

export function taskTraceGroupMeta(group: TaskTraceGroup): string {
  const childText =
    group.children.length === 1 ? "1 child" : `${group.children.length} children`;
  const statusText = taskTraceGroupSuccess(group) ? "PASS" : "FAIL";
  return `${statusText} / ${childText}`;
}

export function buildTaskTraceGroups(traces: TaskTraceDebug[]): TaskTraceGroup[] {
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

export const TOTAL_TIME_ITEM_ID = "total:total_time";
export const TOTAL_TIME_ITEM_NAME = "total_time";
const TOTAL_TIME_COLOR = "#111827";

export function taskTimingItemId(kind: TaskTimingItem["kind"], name: string): string {
  return `${kind}:${name}`;
}

function colorForId(id: string): string {
  let hash = 0;
  for (let i = 0; i < id.length; i += 1) {
    hash = (hash * 31 + id.charCodeAt(i)) >>> 0;
  }
  return TASK_TIMING_COLORS[hash % TASK_TIMING_COLORS.length];
}

function finiteOrNull(value: number | null | undefined): number | null {
  return value != null && Number.isFinite(value) ? value : null;
}

export function frameProcessTimeMs(
  frame: SafetyGuardianDebugFrame,
): number | null {
  const recorded = finiteOrNull(frame.process_time_ms);
  if (recorded != null) {
    return recorded;
  }
  const groups = buildTaskTraceGroups(frame.task_trace ?? []);
  const stageDurations = groups.map((group) =>
    finiteOrNull(taskTraceGroupDurationMs(group)),
  );
  if (!stageDurations.some((value) => value != null)) {
    return null;
  }
  return stageDurations.reduce((sum, duration) => sum + (duration ?? 0), 0);
}

export function buildTaskTimingSeries(
  frames: SafetyGuardianDebugFrame[],
): TaskTimingSeries {
  const itemOrder: TaskTimingItem[] = [
    {
      id: TOTAL_TIME_ITEM_ID,
      name: TOTAL_TIME_ITEM_NAME,
      stage: TOTAL_TIME_ITEM_NAME,
      kind: "total",
      parentId: null,
      color: TOTAL_TIME_COLOR,
    },
  ];
  const seen = new Set<string>([TOTAL_TIME_ITEM_ID]);
  const ensure = (item: TaskTimingItem) => {
    if (seen.has(item.id)) {
      return;
    }
    seen.add(item.id);
    itemOrder.push(item);
  };

  frames.forEach((frame) => {
    buildTaskTraceGroups(frame.task_trace ?? []).forEach((group) => {
      ensure({
        id: taskTimingItemId("stage", group.name),
        name: group.name,
        stage: group.name,
        kind: "stage",
        parentId: null,
        color: colorForId(taskTimingItemId("stage", group.name)),
      });
      group.children.forEach((child) => {
        ensure({
          id: taskTimingItemId("task", child.name),
          name: taskTraceChildName(child.name),
          stage: group.name,
          kind: "task",
          parentId: taskTimingItemId("stage", group.name),
          color: colorForId(taskTimingItemId("task", child.name)),
        });
      });
    });
  });

  const durationById = new Map(
    itemOrder.map((item) => [item.id, frames.map(() => null as number | null)]),
  );
  const percentById = new Map(
    itemOrder.map((item) => [item.id, frames.map(() => null as number | null)]),
  );

  frames.forEach((frame, index) => {
    const groups = buildTaskTraceGroups(frame.task_trace ?? []);
    const totalDuration = frameProcessTimeMs(frame);
    durationById.get(TOTAL_TIME_ITEM_ID)![index] = totalDuration;
    percentById.get(TOTAL_TIME_ITEM_ID)![index] =
      totalDuration != null && totalDuration > 0 ? 100 : null;
    const percentOf = (duration: number | null): number | null => {
      if (duration == null || totalDuration == null || totalDuration <= 0) {
        return null;
      }
      return (100 * duration) / totalDuration;
    };
    groups.forEach((group) => {
      const stageId = taskTimingItemId("stage", group.name);
      const stageDuration = finiteOrNull(taskTraceGroupDurationMs(group));
      durationById.get(stageId)![index] = stageDuration;
      percentById.get(stageId)![index] = percentOf(stageDuration);
      group.children.forEach((child) => {
        const taskId = taskTimingItemId("task", child.name);
        const duration = finiteOrNull(child.duration_ms);
        durationById.get(taskId)![index] = duration;
        percentById.get(taskId)![index] = percentOf(duration);
      });
    });
  });

  return {
    frameIndex: frames.map((frame) => frame.frame_index),
    timestampSec: frames.map((frame) =>
      frame.timestamp_sec != null && Number.isFinite(frame.timestamp_sec)
        ? frame.timestamp_sec
        : null,
    ),
    items: itemOrder.map((item) => ({
      ...item,
      durationMs: durationById.get(item.id) ?? [],
      percent: percentById.get(item.id) ?? [],
    })),
  };
}

export function defaultSelectedTaskIds(series: TaskTimingSeries): string[] {
  const selected: string[] = [];
  if (series.items.some((item) => item.id === TOTAL_TIME_ITEM_ID)) {
    selected.push(TOTAL_TIME_ITEM_ID);
  }
  const stages = series.items
    .filter((item) => item.kind === "stage")
    .map((item) => item.id);
  if (stages.length > 0) {
    selected.push(...stages);
    return selected;
  }
  return selected.length > 0
    ? selected
    : series.items.map((item) => item.id);
}

export interface TaskTimingRankRow {
  avgMs: number | null;
  maxMs: number | null;
  avgRank: number | null;
  maxRank: number | null;
}

export function summarizeDuration(values: Array<number | null>): {
  avgMs: number | null;
  maxMs: number | null;
} {
  const finite = values.filter(
    (value): value is number => value != null && Number.isFinite(value),
  );
  if (finite.length === 0) {
    return { avgMs: null, maxMs: null };
  }
  return {
    avgMs: finite.reduce((sum, value) => sum + value, 0) / finite.length,
    maxMs: Math.max(...finite),
  };
}

export function rankDescending(
  values: Array<{ id: string; value: number | null }>,
): Map<string, number | null> {
  const ranks = new Map<string, number | null>();
  values.forEach((item) => ranks.set(item.id, null));
  const ordered = values
    .filter((item): item is { id: string; value: number } =>
      item.value != null && Number.isFinite(item.value),
    )
    .sort((left, right) => right.value - left.value || left.id.localeCompare(right.id));
  let lastValue = Number.NaN;
  let lastRank = 0;
  ordered.forEach((item, index) => {
    const rank = item.value === lastValue ? lastRank : index + 1;
    lastValue = item.value;
    lastRank = rank;
    ranks.set(item.id, rank);
  });
  return ranks;
}

export function buildTaskTimingRanks(
  series: TaskTimingSeries,
): Map<string, TaskTimingRankRow> {
  const summaries = series.items.map((item) => ({
    id: item.id,
    kind: item.kind,
    ...summarizeDuration(item.durationMs),
  }));
  const rankable = summaries.filter((item) => item.kind === "task");
  const avgRanks = rankDescending(
    rankable.map((item) => ({ id: item.id, value: item.avgMs })),
  );
  const maxRanks = rankDescending(
    rankable.map((item) => ({ id: item.id, value: item.maxMs })),
  );
  return new Map(
    summaries.map((item) => [
      item.id,
      {
        avgMs: item.avgMs,
        maxMs: item.maxMs,
        avgRank: item.kind === "task" ? avgRanks.get(item.id) ?? null : null,
        maxRank: item.kind === "task" ? maxRanks.get(item.id) ?? null : null,
      },
    ]),
  );
}

export function formatDurationMs(valueMs: number | null): string {
  if (valueMs == null || !Number.isFinite(valueMs)) {
    return "-";
  }
  if (Math.abs(valueMs) >= 100) {
    return `${valueMs.toFixed(0)}ms`;
  }
  if (Math.abs(valueMs) >= 10) {
    return `${valueMs.toFixed(1)}ms`;
  }
  return `${valueMs.toFixed(2)}ms`;
}

export function formatRankStat(
  rank: number | null,
  valueMs: number | null,
): string {
  const duration = formatDurationMs(valueMs);
  if (rank == null) {
    return duration;
  }
  return `${rank}#_${duration}`;
}

export function isTopRank(rank: number | null, topN = 5): boolean {
  return rank != null && rank <= topN;
}
