import type { SafetyGuardianDebugFrame } from "../data/debugFrame";
import { frameTtc, replayStartIndex, type ResolutionAnalysis, type ReviewContext } from "./reviewAnalysis";

export interface ReviewChapter {
  id: "approach" | "takeover" | "after";
  title: string;
  summary: string;
  start: number;
  end: number;
  anchor: number;
  available: boolean;
}

export function reviewChapters(frames: SafetyGuardianDebugFrame[], context?: ReviewContext,
  analysis?: ResolutionAnalysis | null): ReviewChapter[] {
  const time = context?.evaluationStart;
  if (typeof time !== "number" || !Number.isFinite(time) || !frames.length) return [];
  const first = replayStartIndex(frames);
  const timed = frames.flatMap((frame, i) => i >= first && typeof frame.timestamp_sec === "number" &&
    Number.isFinite(frame.timestamp_sec) ? [{ i, t: frame.timestamp_sec }] : []);
  if (!timed.some(p => Math.abs(p.t - time) < .5)) return [];
  const closest = (t: number) => timed.reduce((a, b) => Math.abs(a.t - t) <= Math.abs(b.t - t) ? a : b).i;
  const activation = timed.find(p => p.t >= time)?.i ?? closest(time);
  const before = timed.filter(p => p.t >= time - 5 && p.t < time);
  let approachAnchor = before[before.length - 1]?.i ?? activation;
  let minimum = Infinity;
  for (const point of before) {
    const sample = frameTtc(frames[point.i]);
    if (sample && sample.value < minimum) { minimum = sample.value; approachAnchor = point.i; }
  }
  const sample = frameTtc(frames[approachAnchor]);
  const after = timed.filter(p => p.t >= time);
  const clearTime = frames.find(f => f.frame_index === analysis?.riskClearFrameIndex)?.timestamp_sec;
  const endTime = Math.max(analysis?.minSample.t ?? time, analysis?.recoverSample?.t ?? after[after.length - 1]?.t ?? time,
    clearTime ?? time) + 2;
  const post = after.filter(p => p.t <= endTime);
  let result = "未附带接管后净距序列，可查看后续风险与轨迹";
  if (analysis) {
    result = `最近净距 ${analysis.minSample.d.toFixed(2)} m`;
    result += analysis.recoverSample ? `；之后回升到 ${analysis.recoverSample.d.toFixed(1)} m` : "；尚未观察到回升至复查阈值";
  }
  const reason = context?.activationReason;
  const title = reason === "scheduled" ? "指定时刻 · 无人接管闭环"
    : reason === "guardian_warning" ? "SG WARNING 触发闭环"
    : "SG 请求触发闭环";
  const firstCollision = context?.firstCollisionTimestamp;
  const afterAnchor = typeof firstCollision === "number" && Number.isFinite(firstCollision)
    ? closest(firstCollision) : analysis ? closest(analysis.minSample.t) : activation;
  return [
    { id: "approach", title: "接管前 · 威胁逼近", start: before[0]?.i ?? activation,
      end: before[before.length - 1]?.i ?? activation, anchor: approachAnchor, available: before.length > 0,
      summary: !before.length ? "没有接管前的有效时间帧" : sample && Number.isFinite(minimum)
        ? `前 5 秒内最小 TTC ${minimum.toFixed(2)} s · 目标 ${sample.target}` : "查看接管前 5 秒的风险、目标轨迹与 TTC" },
    { id: "takeover", title, start: closest(time - .8), end: closest(time + .8),
      anchor: activation, available: true, summary: `激活帧 #${frames[activation].frame_index} · 切入不代表 SG 指令已被采用` },
    { id: "after", title: context?.status === "WARN" ? "闭环后 · 诊断净距" : "闭环后 · 净距趋势",
      start: activation, end: post[post.length - 1]?.i ?? activation,
      anchor: afterAnchor, available: after.length > 1,
      summary: context?.status === "WARN" ? `未评成，仅供诊断 · ${result}` : result },
  ];
}
