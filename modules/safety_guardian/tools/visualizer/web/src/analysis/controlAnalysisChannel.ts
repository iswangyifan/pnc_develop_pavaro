import type { ControlAnalysisSeries } from "./controlAnalysis";

export const CONTROL_ANALYSIS_CHANNEL_NAME = "sg-control-analysis";

export type ControlAnalysisChannelMessage =
  | {
      type: "bootstrap";
      series: ControlAnalysisSeries;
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

export function createControlAnalysisChannel(): BroadcastChannel | null {
  if (typeof BroadcastChannel === "undefined") {
    return null;
  }
  return new BroadcastChannel(CONTROL_ANALYSIS_CHANNEL_NAME);
}

export function isControlAnalysisPanel(): boolean {
  if (typeof window === "undefined") {
    return false;
  }
  return new URLSearchParams(window.location.search).get("panel") === "control-analysis";
}

export function controlAnalysisUrl(): string {
  const url = new URL(window.location.href);
  url.searchParams.set("panel", "control-analysis");
  return url.toString();
}
