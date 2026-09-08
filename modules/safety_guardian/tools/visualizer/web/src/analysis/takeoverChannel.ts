import type { TakeoverEvent, TakeoverSeries } from "./takeoverAnalysis";

export const TAKEOVER_CHANNEL_NAME = "sg-takeover-analysis";

export type TakeoverChannelMessage =
  | {
      type: "bootstrap";
      series: TakeoverSeries;
      events: TakeoverEvent[];
      currentIndex: number;
      selectedEventId: string | null;
      sourceLabel: string;
    }
  | {
      type: "state";
      currentIndex: number;
      selectedEventId: string | null;
    }
  | {
      type: "seek";
      currentIndex: number;
      selectedEventId?: string | null;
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
      type: "select-event";
      eventId: string | null;
      currentIndex?: number;
    }
  | {
      type: "trajectory-settings";
      showFutureEgoPath: boolean;
      futureEgoPathSec: number;
      showKinematicPredict?: boolean;
      kinematicPredictSec?: number;
    }
  | {
      type: "request-bootstrap";
    }
  | {
      type: "closed";
    };

export function createTakeoverChannel(): BroadcastChannel | null {
  if (typeof BroadcastChannel === "undefined") {
    return null;
  }
  return new BroadcastChannel(TAKEOVER_CHANNEL_NAME);
}

export function isTakeoverChartsPanel(): boolean {
  if (typeof window === "undefined") {
    return false;
  }
  return new URLSearchParams(window.location.search).get("panel") === "takeover-charts";
}

export function takeoverChartsUrl(): string {
  const url = new URL(window.location.href);
  url.searchParams.set("panel", "takeover-charts");
  return url.toString();
}
