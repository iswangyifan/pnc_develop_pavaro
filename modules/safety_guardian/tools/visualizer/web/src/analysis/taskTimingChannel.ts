import type { TaskTimingSeries } from "./taskTimingAnalysis";

export const TASK_TIMING_CHANNEL_NAME = "sg-task-timing";

export type TaskTimingChannelMessage =
  | {
      type: "bootstrap";
      series: TaskTimingSeries;
      currentIndex: number;
      sourceLabel: string;
    }
  | {
      type: "state";
      currentIndex: number;
    }
  | {
      type: "seek";
      currentIndex: number;
    }
  | {
      type: "preview-start";
    }
  | {
      type: "preview";
      currentIndex: number;
    }
  | {
      type: "preview-end";
    }
  | {
      type: "request-bootstrap";
    }
  | {
      type: "closed";
    };

export function createTaskTimingChannel(): BroadcastChannel | null {
  if (typeof BroadcastChannel === "undefined") {
    return null;
  }
  return new BroadcastChannel(TASK_TIMING_CHANNEL_NAME);
}

export function isTaskTimingPanel(): boolean {
  if (typeof window === "undefined") {
    return false;
  }
  return new URLSearchParams(window.location.search).get("panel") === "task-timing";
}

export function taskTimingUrl(): string {
  const url = new URL(window.location.href);
  url.searchParams.set("panel", "task-timing");
  return url.toString();
}
