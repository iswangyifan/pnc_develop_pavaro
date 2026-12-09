import type { ReviewContext } from "../charts/reviewAnalysis";

/** One post-activation geometric minimum-clearance sample.
 * t = timestamp_sec; d = OBB clearance in metres (negative = penetration);
 * id = closest target id (null when unattributed). */
export interface DistanceFrame {
  t: number;
  d: number;
  id: number | null;
}

export interface WorkbenchReplay extends ReviewContext {
  gzipLog: string;
  /** Closed-loop takeover → log end geometric clearance series; absent in older exports. */
  distanceFrames?: DistanceFrame[];
}

let cached: WorkbenchReplay | null | undefined;
export function workbenchReplay(): WorkbenchReplay | null {
  if (cached !== undefined) return cached;
  const node = typeof document === "undefined" ? null : document.getElementById("sg-workbench-data");
  cached = node ? JSON.parse(node.textContent || "null") as WorkbenchReplay : null;
  return cached;
}

export async function decompressWorkbenchLog(data: WorkbenchReplay): Promise<string> {
  const binary = atob(data.gzipLog);
  const bytes = Uint8Array.from(binary, ch => ch.charCodeAt(0));
  const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  return new Response(stream).text();
}
