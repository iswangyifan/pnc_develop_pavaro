// 未来轨迹与规控时空曲线的纯计算层。
// virtualSceneLibrary.ts 由调用方注入：浏览器直接复用 TS 实现，Node 测试经 esbuild 后注入同一实现。
const EPS = 1e-9;
const finite = (value, fallback = 0) => Number.isFinite(value) ? value : fallback;
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
const round = (value, digits = 6) => Number(finite(value).toFixed(digits));

function libraries(deps) {
  if (typeof deps?.simulateVirtualScene !== 'function' || typeof deps?.buildStoryboard !== 'function') {
    throw new Error('future-trajectory 需要注入 simulateVirtualScene 与 buildStoryboard');
  }
  return deps;
}

function targetConfig(scene, selectedObjectId) {
  return scene?.objects?.find(object => object.id === selectedObjectId) ?? scene?.objects?.[0] ?? null;
}

function actionList(object, deps) {
  if (!object) return [];
  if (typeof deps?.objectActions === 'function') return deps.objectActions(object);
  return object.actions ?? [];
}

function poseAt(scene, egoSpeedMps, objectId, t, deps) {
  const result = deps.simulateVirtualScene(scene, Math.max(0, finite(egoSpeedMps)), Math.max(0, finite(t)));
  return result.objects.find(pose => pose.id === objectId) ?? null;
}

// 预览模型的 speed 不含横移。统一用世界系有限差分还原真实速度、航向和相对速度。
function motionAt(scene, egoSpeedMps, objectId, t, deps, suppliedPose = null) {
  const ego = Math.max(0, finite(egoSpeedMps));
  const at = Math.max(0, finite(t));
  const pose = suppliedPose ?? poseAt(scene, ego, objectId, at, deps);
  if (!pose) return null;
  const step = 0.05;
  const next = poseAt(scene, ego, objectId, at + step, deps) ?? pose;
  const vx = (next.x - pose.x) / step + ego;
  const vy = (next.y - pose.y) / step;
  const speed = Math.hypot(vx, vy);
  return {
    speedMps: finite(speed),
    relSpeedMps: finite(speed - ego),
    heading: speed > 1e-6 ? Math.atan2(vy, vx) : finite(pose.heading),
  };
}

function horizonSpan(timeSec, horizonSec, durationSec) {
  return Math.max(0, Math.min(Math.max(0, finite(horizonSec)), Math.max(0, finite(durationSec) - finite(timeSec))));
}

export function sampleGroundFuture(scene, egoSpeedMps, timeSec, horizonSec, durationSec, deps) {
  libraries(deps);
  if (!scene?.objects?.length) return { span: 0, egoPath: [], tracks: [] };
  const ego = Math.max(0, finite(egoSpeedMps));
  const base = Math.max(0, finite(timeSec));
  const span = horizonSpan(base, horizonSec, durationSec);
  const steps = span > EPS ? Math.max(1, Math.ceil(span / 0.25)) : 0;
  const frames = Array.from({ length: steps + 1 }, (_, index) => {
    const dt = index === steps ? span : Math.min(span, index * span / steps);
    const t = base + dt;
    return { dt, t, egoX: ego * dt, objects: deps.simulateVirtualScene(scene, ego, t).objects };
  });
  const egoPath = frames.map(frame => ({ dt: round(frame.dt), t: round(frame.t), x: round(frame.egoX), y: 0 }));
  const tracks = scene.objects.map((object, objectIndex) => ({
    id: object.id,
    type: object.type,
    points: frames.map(frame => {
      const pose = frame.objects[objectIndex] ?? poseAt(scene, ego, object.id, frame.t, deps);
      const motion = motionAt(scene, ego, object.id, frame.t, deps, pose);
      return {
        dt: round(frame.dt),
        t: round(frame.t),
        alive: !!pose?.alive,
        relX: round(pose?.x),
        worldX: round(finite(pose?.x) + frame.egoX),
        y: round(pose?.y),
        heading: round(motion?.heading ?? pose?.heading),
        speed: round(motion?.speedMps ?? pose?.speed),
      };
    }),
  }));
  return { span: round(span), egoPath, tracks };
}

const START_LABELS = {
  CUT_IN: '开始切入', CUT_OUT: '开始切出', ACCELERATE: '开始加速',
  DECELERATE: '开始减速', BRAKE: '开始制动', CRUISE: '开始巡航',
  CONSTANT_VELOCITY: '开始匀速', STATIC_WORLD: '开始静止', MOVE_TO: '开始移动',
  REAR_APPROACH: '开始接近',
};
const END_LABELS = {
  CUT_IN: '切入完成', CUT_OUT: '切出完成', ACCELERATE: '加速结束',
  DECELERATE: '减速结束', BRAKE: '制动结束', CRUISE: '巡航结束',
  CONSTANT_VELOCITY: '匀速结束', STATIC_WORLD: '静止结束', MOVE_TO: '移动结束',
  REAR_APPROACH: '接近结束',
};
const PHASE_LABELS = {
  CUT_IN: '切入中', CUT_OUT: '切出中', ACCELERATE: '加速中',
  DECELERATE: '减速中', BRAKE: '制动中', CRUISE: '稳态巡航',
  CONSTANT_VELOCITY: '稳态巡航', STATIC_WORLD: '静止', MOVE_TO: '移动中',
  REAR_APPROACH: '后方接近',
};

function milestoneCandidate(t, label, priority, kind) {
  return { t, label, priority, kind };
}

function speedChangeEnd(scene, egoSpeedMps, object, clip, action, deps) {
  if (!action?.has_target_speed || !['ACCELERATE', 'DECELERATE', 'BRAKE'].includes(clip.motion)) return null;
  const acceleration = clip.motion === 'ACCELERATE' ? Math.max(0, finite(action.accel_mps2)) : Math.max(0, finite(action.decelerate_mps2));
  if (acceleration < EPS) return null;
  const startPose = poseAt(scene, egoSpeedMps, object.id, clip.start, deps);
  const delta = Math.abs(finite(action.target_speed_mps) - finite(startPose?.speed));
  const t = clip.start + delta / acceleration;
  return t <= clip.end + 0.05 ? clamp(t, clip.start, clip.end) : null;
}

export function extractTrajectoryMilestones(scene, egoSpeedMps, timeSec, horizonSec, durationSec, selectedObjectId, deps) {
  libraries(deps);
  const object = targetConfig(scene, selectedObjectId);
  if (!object) return [];
  const ego = Math.max(0, finite(egoSpeedMps));
  const base = Math.max(0, finite(timeSec));
  const span = horizonSpan(base, horizonSec, durationSec);
  const begin = base + 0.35, end = base + span + EPS;
  const story = deps.buildStoryboard(scene, ego);
  const row = story.rows.find(item => item.objectId === object.id);
  const actions = actionList(object, deps);
  const candidates = [];
  for (const clip of row?.clips ?? []) {
    if (clip.kind !== 'run') continue;
    const motion = clip.motion ?? 'MOVE_TO';
    const action = actions[clip.index];
    if (clip.start >= begin && clip.start <= end) {
      const lane = motion === 'CUT_IN' || motion === 'CUT_OUT';
      candidates.push(milestoneCandidate(clip.start, START_LABELS[motion] ?? '动作开始', lane ? 70 : 30, 'start'));
    }
    const reached = speedChangeEnd(scene, ego, object, clip, action, deps);
    const eventT = reached ?? clip.end;
    // 达到目标速度即恢复同速巡航；不要把动作段剩余的保持时间误标为“加速中”。
    if (reached != null || !['ACCELERATE', 'DECELERATE', 'BRAKE'].includes(motion)) {
      if (eventT >= begin && eventT <= end) {
        const lane = motion === 'CUT_IN' || motion === 'CUT_OUT';
        candidates.push(milestoneCandidate(eventT, END_LABELS[motion] ?? '动作结束', lane ? 90 : reached != null ? 60 : 20, 'end'));
      }
    }
  }
  candidates.sort((a, b) => a.t - b.t || b.priority - a.priority);
  const merged = [];
  for (const candidate of candidates) {
    const previous = merged.at(-1);
    if (previous && Math.abs(candidate.t - previous.t) < 0.35) {
      if (candidate.priority > previous.priority) merged[merged.length - 1] = candidate;
    } else {
      merged.push(candidate);
    }
  }
  return merged.slice(0, 4).map((candidate, index) => {
    const t = clamp(candidate.t, base, base + span);
    const pose = poseAt(scene, ego, object.id, t, deps);
    const motion = motionAt(scene, ego, object.id, t, deps, pose);
    const egoWorldX = ego * (t - base);
    const gapM = finite(pose?.x);
    return {
      t: round(t), dt: round(t - base),
      label: `${t.toFixed(1)}s ${candidate.label}`,
      subLabel: `距自车 ${gapM.toFixed(1)}m`,
      worldX: round(finite(pose?.x) + egoWorldX), worldY: round(pose?.y), egoWorldX: round(egoWorldX),
      gapM: round(gapM), yM: round(pose?.y), heading: round(motion?.heading ?? pose?.heading),
      speed: round(motion?.speedMps ?? pose?.speed), tier: index % 2,
    };
  });
}

export function sampleSyncSnapshot(scene, egoSpeedMps, targetT, baseTimeSec, viewMode, selectedObjectId, deps) {
  libraries(deps);
  const egoSpeed = Math.max(0, finite(egoSpeedMps));
  const t = Math.max(0, finite(targetT));
  const base = Math.max(0, finite(baseTimeSec));
  const dt = t - base;
  const ground = viewMode !== 'ego';
  const simulation = scene ? deps.simulateVirtualScene(scene, egoSpeed, t) : { objects: [] };
  const story = scene ? deps.buildStoryboard(scene, egoSpeed) : null;
  const selectedConfig = targetConfig(scene, selectedObjectId);
  const objects = (scene?.objects ?? []).map((object, index) => {
    const pose = simulation.objects[index];
    const motion = motionAt(scene, egoSpeed, object.id, t, deps, pose);
    return {
      ...pose,
      x: finite(pose?.x) + (ground ? egoSpeed * dt : 0), y: finite(pose?.y),
      heading: motion?.heading ?? pose?.heading ?? 0,
      speedMps: motion?.speedMps ?? pose?.speed ?? 0,
      relSpeedMps: motion?.relSpeedMps ?? 0,
      type: object.type,
    };
  });
  const pose = objects.find(object => object.id === selectedConfig?.id) ?? null;
  const sourcePose = selectedConfig ? poseAt(scene, egoSpeed, selectedConfig.id, t, deps) : null;
  const motion = selectedConfig ? motionAt(scene, egoSpeed, selectedConfig.id, t, deps, sourcePose) : null;
  const row = story?.rows.find(item => item.objectId === selectedConfig?.id);
  const clip = row?.clips.find(item => t >= item.start - EPS && t < item.end - EPS);
  let phase = '稳态巡航';
  if (!sourcePose?.alive) phase = sourcePose?.trigger_state === 'waiting' ? '待触发' : '目标未出现';
  else if (clip?.kind === 'run') phase = PHASE_LABELS[clip.motion ?? ''] ?? '动作执行中';
  else if (clip) phase = '待触发';
  else if (row?.clips.length && t >= row.clips.at(-1).end) phase = '动作已结束';
  return {
    t, dt, viewMode: ground ? 'ground' : 'ego',
    ego: { x: ground ? egoSpeed * dt : 0, y: 0, speedMps: egoSpeed },
    objects,
    selected: pose && selectedConfig ? {
      ...pose,
      gapM: finite(sourcePose?.x), yM: finite(sourcePose?.y),
      speedMps: motion?.speedMps ?? 0, relSpeedMps: motion?.relSpeedMps ?? 0, phase,
    } : null,
  };
}

function paddedRange(values, fallback, minimumPadding) {
  const valid = values.filter(Number.isFinite);
  if (!valid.length) return fallback;
  let min = Math.min(...valid), max = Math.max(...valid);
  const padding = Math.max(minimumPadding, (max - min) * 0.12);
  min -= padding; max += padding;
  if (max - min < EPS) return [min - 1, max + 1];
  return [min, max];
}

export function buildSpatioTemporalSeries(scene, egoSpeedMps, durationSec, selectedObjectId, laneWidthM, deps) {
  libraries(deps);
  const ego = Math.max(0, finite(egoSpeedMps));
  const duration = Math.max(0, finite(durationSec));
  const laneHalfWidth = (Number.isFinite(laneWidthM) && laneWidthM > 0 ? laneWidthM : 3.75) / 2;
  const object = targetConfig(scene, selectedObjectId);
  if (!object) {
    return { targetId: null, targetName: '', samples: [], cutWindows: [], minGap: null, laneHalfWidth, gapRange: [-1, 1], yRange: [-laneHalfWidth - 1, laneHalfWidth + 1] };
  }
  const step = Math.max(0.15, duration / 80);
  const count = duration > EPS ? Math.max(1, Math.ceil(duration / step)) : 0;
  const samples = Array.from({ length: count + 1 }, (_, index) => {
    const t = index === count ? duration : Math.min(duration, index * duration / count);
    const pose = poseAt(scene, ego, object.id, t, deps);
    const motion = motionAt(scene, ego, object.id, t, deps, pose);
    return {
      t: round(t), alive: !!pose?.alive, gapM: round(pose?.x), yM: round(pose?.y),
      speedMps: round(motion?.speedMps ?? pose?.speed), relSpeedMps: round(motion?.relSpeedMps),
    };
  });
  const story = deps.buildStoryboard(scene, ego);
  const row = story.rows.find(item => item.objectId === object.id);
  const cutWindows = (row?.clips ?? []).filter(clip => clip.kind === 'run' && (clip.motion === 'CUT_IN' || clip.motion === 'CUT_OUT') && clip.end >= 0 && clip.start <= duration).map(clip => ({
    start: round(clamp(clip.start, 0, duration)), end: round(clamp(clip.end, 0, duration)),
    motion: clip.motion, label: clip.motion === 'CUT_IN' ? '切入窗口' : '切出窗口',
  }));
  const alive = samples.filter(sample => sample.alive);
  const minSample = alive.length ? alive.reduce((best, sample) => sample.gapM < best.gapM ? sample : best, alive[0]) : null;
  return {
    targetId: object.id, targetName: `#${object.id}`, samples, cutWindows,
    minGap: minSample ? { t: minSample.t, gapM: minSample.gapM, yM: minSample.yM } : null,
    laneHalfWidth,
    gapRange: paddedRange(alive.map(sample => sample.gapM), [-1, 1], 2),
    yRange: paddedRange([...alive.map(sample => sample.yM), -laneHalfWidth, laneHalfWidth], [-laneHalfWidth - 1, laneHalfWidth + 1], 0.5),
  };
}
