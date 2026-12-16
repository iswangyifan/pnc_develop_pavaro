// 领航车动作的唯一校验、调度与快速预览实现。
// 历史 {at, speed_kph} 在持久化层保持原样，仅在这里补默认语义。
export const LEAD_ACTION_TYPES = ['speed', 'emergency_brake', 'lane_change'];
export const LEAD_TRIGGER_TYPES = ['time', 'ego_gap', 'after_object_event'];
export const LEAD_EVENT_NAMES = ['spawn', 'fire', 'segment_start', 'segment_done', 'line_done'];
const ACTION_KEYS = ['at', 'speed_kph', 'type', 'accel_mps2', 'trigger', 'direction', 'gap_op', 'gap_m', 'min_at', 'object_id', 'event_name', 'action_index', 'delay_sec'];
const finite = (value, min, max) => typeof value === 'number' && Number.isFinite(value) && value >= min && value <= max;
const clone = value => structuredClone(value);

export function normalizeLeadAction(input) {
  const action = clone(input);
  const normalized = { ...action, type: action.type ?? 'speed', trigger: action.trigger ?? 'time' };
  if (normalized.type === 'emergency_brake') {
    normalized.speed_kph ??= 0;
    normalized.accel_mps2 ??= 6;
  }
  if (normalized.trigger === 'ego_gap') normalized.min_at ??= 0.5;
  if (normalized.trigger === 'after_object_event') {
    normalized.delay_sec ??= 0;
    if (normalized.action_index != null) normalized.event_name ??= 'segment_done';
  }
  return normalized;
}

export function validateLeadActions(actions, durationSec, leadEnabled = true) {
  if (actions === undefined) return;
  if (!Array.isArray(actions) || actions.length > 32 || (!leadEnabled && actions.length)) throw new Error('领航车动作配置无效');
  let previousTime = 0;
  for (const raw of actions) {
    if (!raw || typeof raw !== 'object' || Array.isArray(raw)) throw new Error('领航动作格式错误');
    for (const key of Object.keys(raw)) if (!ACTION_KEYS.includes(key)) throw new Error('领航动作包含当前未支持的字段 ' + key);
    const action = normalizeLeadAction(raw);
    if (!LEAD_ACTION_TYPES.includes(action.type) || !LEAD_TRIGGER_TYPES.includes(action.trigger)) throw new Error('领航动作类型或触发方式无效');
    if (action.type === 'lane_change') {
      if (!['left', 'right'].includes(action.direction)) throw new Error('领航变道必须选择 left/right 方向');
    } else {
      if (!finite(action.speed_kph, 0, 100)) throw new Error('领航目标速度必须在 0–100 km/h 范围内');
      const accelRange = action.type === 'emergency_brake' ? [3, 10] : [0.2, 10];
      if (action.accel_mps2 != null && !finite(action.accel_mps2, ...accelRange)) throw new Error(`领航加减速度必须在 ${accelRange[0]}–${accelRange[1]} m/s² 范围内`);
    }
    if (action.trigger === 'time') {
      if (!finite(action.at, 0.5, durationSec - 0.5) || action.at - previousTime < 0.5) throw new Error('定时领航动作需按时间顺序，距起止及前一定时动作至少 0.5 秒');
      previousTime = action.at;
    } else if (action.trigger === 'ego_gap') {
      if (!['lte', 'gte'].includes(action.gap_op) || !finite(action.gap_m, 5, 200) || !finite(action.min_at, 0.5, Math.max(0.5, durationSec - 0.5))) throw new Error('间距触发需选择 lte/gte，距离 5–200 m，最早时刻位于运行窗口内');
    } else {
      if (!Number.isInteger(action.object_id) || action.object_id <= 0 || !finite(action.delay_sec, 0, 600)) throw new Error('目标事件触发需要合法 object_id 与 0–600 s 延时');
      if (action.event_name != null && !LEAD_EVENT_NAMES.includes(action.event_name)) throw new Error('目标事件名称无效');
      if (action.action_index != null && (!Number.isInteger(action.action_index) || action.action_index < 0 || action.action_index > 255)) throw new Error('目标事件动作序号无效');
      if (action.event_name == null && action.action_index == null) throw new Error('目标事件触发需要 event_name 或 action_index');
      if (['segment_start', 'segment_done'].includes(action.event_name) && action.action_index == null) throw new Error('分段事件需要 action_index');
    }
  }
}

export function leadActionCommand(input, leader) {
  if (!leader || !Number.isInteger(leader.id) || leader.id <= 0) throw new Error('领航车不存在或 ID 无效');
  const action = normalizeLeadAction(input);
  if (action.type === 'lane_change') return { type: 'CHANGE_OBSTACLE_LANE', id: leader.id, direction: action.direction === 'left' ? 1 : -1 };
  const command = { type: 'SET_OBSTACLE_SPEED', id: leader.id, value: action.speed_kph / 3.6 };
  if (action.accel_mps2 > 0) command.accel = action.accel_mps2;
  return command;
}

const eventKey = (objectId, eventName, actionIndex = -1) => `${objectId}:${eventName}:${actionIndex}`;

// 从现有 buildStoryboard 结果提取事件真值时刻，预览与独立运行共用此映射。
export function storyboardEventTimes(storyboard, scene) {
  const times = {};
  const put = (id, kind, index, value) => {
    if (Number.isFinite(value)) times[eventKey(id, kind, index)] = value;
  };
  for (const row of storyboard?.rows ?? []) {
    const runs = row.clips.filter(clip => clip.kind === 'run').sort((a, b) => a.start - b.start);
    const first = runs[0], last = runs.at(-1);
    put(row.objectId, 'spawn', -1, row.spawnT ?? first?.start);
    put(row.objectId, 'fire', -1, first?.start);
    put(row.objectId, 'line_done', -1, last?.end);
    for (const clip of runs) {
      put(row.objectId, 'segment_start', clip.index, clip.start);
      put(row.objectId, 'segment_done', clip.index, clip.end);
    }
    // 无段级触发器时故事板会把整条动作线合并显示，但引擎仍逐段发事件。
    // 在合并段内按持久化动作时长展开，保持 action_index 的真实语义。
    const object = scene?.objects?.find(item => item.id === row.objectId);
    const actions = object ? (object.actions?.length ? object.actions : object.action_lines?.flatMap(line => line.actions ?? []) ?? []) : [];
    if (runs.length === 1 && actions.length > 1 && actions.every(action => !action.trigger)) {
      let at = runs[0].start;
      actions.forEach((action, index) => {
        put(row.objectId, 'segment_start', index, at);
        at += Math.max(0, action.duration_sec);
        put(row.objectId, 'segment_done', index, at);
      });
    }
  }
  return times;
}

export function resolveLeadActionAt(input, eventTimes = {}) {
  const action = normalizeLeadAction(input);
  if (action.trigger === 'time') return action.at;
  if (action.trigger === 'ego_gap') return null;
  const kind = action.event_name ?? 'segment_done';
  const index = ['segment_start', 'segment_done'].includes(kind) ? action.action_index : -1;
  const base = eventTimes[eventKey(action.object_id, kind, index)];
  if (!Number.isFinite(base)) throw new Error(`无法解析领航动作依赖：目标 #${action.object_id} ${kind}${index >= 0 ? '[' + index + ']' : ''}`);
  return base + action.delay_sec;
}

// 预览、真实运行与回放统一使用“自车后轴纵距”，不能使用车中心欧氏距离。
export function egoRearAxleLongitudinalGap(ego, leader, rearAxleOffset = 0) {
  if (!ego || !leader) return Number.NaN;
  const dx = leader.x - ego.x, dy = leader.y - ego.y, theta = ego.theta ?? 0;
  return dx * Math.cos(theta) + dy * Math.sin(theta) + rearAxleOffset;
}

function runtimeEventSpec(input) {
  const action = normalizeLeadAction(input);
  if (action.trigger !== 'after_object_event') return null;
  const kind = action.event_name ?? 'segment_done';
  // 引擎不发布 segment_start。历史配置按真实语义映射：首段开始=fire，
  // 后续段开始=前一段 segment_done，绝不退回故事板预估时间。
  if (kind === 'segment_start') {
    return action.action_index === 0
      ? { object_id: action.object_id, kind: 'fire', segment_index: -1, requested_kind: kind, action_index: action.action_index }
      : { object_id: action.object_id, kind: 'segment_done', segment_index: action.action_index - 1, requested_kind: kind, action_index: action.action_index };
  }
  return {
    object_id: action.object_id, kind,
    segment_index: kind === 'segment_done' ? action.action_index : -1,
    requested_kind: kind, action_index: action.action_index,
  };
}

export function findLeadActionSceneEvent(input, state) {
  const spec = runtimeEventSpec(input);
  if (!spec || !Array.isArray(state?.scene_event)) return undefined;
  return state.scene_event.find(event => event && event.object_id === spec.object_id && event.kind === spec.kind &&
    (spec.segment_index < 0 || event.segment_index === spec.segment_index) && Number.isFinite(event.elapsed_sec));
}

export function leadActionEventLabel(input) {
  const spec = runtimeEventSpec(input);
  if (!spec) return '';
  const suffix = spec.kind === 'segment_done' ? `[${spec.segment_index}]` : '';
  const mapped = spec.requested_kind === 'segment_start' ? `segment_start[${spec.action_index}]（映射为 ` : '';
  return `目标 #${spec.object_id} 的 ${mapped}${spec.kind}${suffix}${mapped ? '）' : ''}真实事件`;
}

export function isLeadActionReady(input, state, leader, options = {}) {
  const action = normalizeLeadAction(input);
  const elapsed = state?.elapsed_sec;
  if (!Number.isFinite(elapsed)) return false;
  if (action.trigger === 'ego_gap') {
    if (!leader || !state.ego || elapsed < action.min_at) return false;
    const gap = egoRearAxleLongitudinalGap(state.ego, leader, options.rearAxleOffset ?? 0);
    if (!Number.isFinite(gap)) return false;
    return action.gap_op === 'lte' ? gap <= action.gap_m : gap >= action.gap_m;
  }
  if (action.trigger === 'time') return elapsed >= action.at;
  if (options.mode === 'preview') return elapsed >= resolveLeadActionAt(action, options.eventTimes ?? {});
  // 默认就是真实运行模式；没有匹配的引擎事件时必须保持未触发。
  const event = findLeadActionSceneEvent(action, state);
  return !!event && elapsed >= event.elapsed_sec + action.delay_sec;
}

export function findInvalidLeadActionDependencies(actions, scene) {
  const invalid = [];
  for (const [index, raw] of (actions ?? []).entries()) {
    if (!raw || typeof raw !== 'object' || raw.trigger !== 'after_object_event') continue;
    const action = normalizeLeadAction(raw);
    const object = scene?.objects?.find(item => item.id === action.object_id);
    if (!object) {
      invalid.push({ index, object_id: action.object_id, action_index: action.action_index,
        reason: `领航动作 #${index + 1} 引用的目标 #${action.object_id} 不存在，请重新选择目标、切换触发方式或移除该动作` });
      continue;
    }
    const kind = action.event_name ?? 'segment_done';
    if (!['segment_start', 'segment_done'].includes(kind)) continue;
    const objectActions = object.actions?.length ? object.actions : object.action_lines?.flatMap(line => line.actions ?? []) ?? [];
    if (!Number.isInteger(action.action_index) || action.action_index < 0 || action.action_index >= objectActions.length) {
      invalid.push({ index, object_id: action.object_id, action_index: action.action_index,
        reason: `领航动作 #${index + 1} 引用的目标 #${action.object_id} 动作段 [${action.action_index}] 不存在，请重新选择动作段、切换触发方式或移除该动作` });
    }
  }
  return invalid;
}

export function collectUntriggeredLeadActions(schedule, cursor, state, leader, options = {}) {
  const pending = [];
  for (let index = cursor; index < (schedule?.length ?? 0); ++index) {
    const action = normalizeLeadAction(schedule[index]);
    let reason;
    if (!Number.isFinite(state?.elapsed_sec)) reason = '运行结束前未获得有效仿真状态';
    else if (action.trigger === 'after_object_event') {
      const event = findLeadActionSceneEvent(action, state);
      if (!event) reason = `未收到${leadActionEventLabel(action)}`;
      else if (state.elapsed_sec < event.elapsed_sec + action.delay_sec)
        reason = `运行窗口在${leadActionEventLabel(action)}后的 ${action.delay_sec} s 延时结束前结束`;
    } else if (action.trigger === 'ego_gap') {
      const gap = egoRearAxleLongitudinalGap(state.ego, leader, options.rearAxleOffset ?? 0);
      if (state.elapsed_sec < action.min_at) reason = `运行窗口在最早生效时刻 ${action.min_at} s 前结束`;
      else if (!leader || !Number.isFinite(gap)) reason = '未获得领航车状态，无法判断自车后轴纵距';
      else {
        const satisfied = action.gap_op === 'lte' ? gap <= action.gap_m : gap >= action.gap_m;
        if (!satisfied) reason = `自车后轴纵距未满足 ${action.gap_op === 'lte' ? '<=' : '>='} ${action.gap_m} m（结束时 ${gap.toFixed(2)} m）`;
      }
    } else if (state.elapsed_sec < action.at) reason = `运行窗口在 ${action.at} s 定时触发前结束`;
    reason ??= '触发条件已满足，但运行窗口在动作下发前结束';
    pending.push({ action_index: index, action_type: action.type, trigger: action.trigger, reason, action: clone(action) });
  }
  return pending;
}

const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
const smooth = value => { const t = clamp(value, 0, 1); return t * t * (3 - 2 * t); };

function sectionFor(action, at, previousTarget) {
  if (action.type === 'lane_change') return { kind: action.direction === 'left' ? 'lane_left' : 'lane_right', label: action.direction === 'left' ? '左变道' : '右变道' };
  if (action.type === 'emergency_brake') return { kind: 'emergency', label: `急刹 → ${action.speed_kph} km/h` };
  if (action.speed_kph === 0) return { kind: 'stop', label: '停车' };
  if (previousTarget === 0) return { kind: 'speed', label: `起步 ${action.speed_kph} km/h` };
  return { kind: 'speed', label: `调速 ${action.speed_kph} km/h` };
}

// 快速预览用 50 ms 定步长积分；只描述领航车运动学，不代表真实 PNC 结果。
export function buildLeadPreview(environment, inputActions = environment.lead_actions ?? [], eventTimes = {}, options = {}) {
  const duration = Math.max(0, options.duration_sec ?? environment.duration_sec);
  validateLeadActions(inputActions, duration, environment.lead_enabled ?? true);
  const actions = [], unresolved = [];
  for (const [index, raw] of inputActions.entries()) {
    const action = normalizeLeadAction(raw);
    if (action.trigger === 'after_object_event') {
      try { resolveLeadActionAt(action, eventTimes); }
      catch (error) {
        if (!options.allowUnresolved) throw error;
        unresolved.push({ index, action: clone(action), reason: error instanceof Error ? error.message : String(error) });
        continue;
      }
    }
    actions.push({ action, index });
  }
  const dt = options.step_sec ?? 0.05;
  const laneWidth = environment.lane_width_m ?? 3.75;
  const minY = -(Math.max(1, environment.ego_lane ?? 1) - 1) * laneWidth;
  const maxY = (Math.max(1, environment.lane_count ?? 1) - (environment.ego_lane ?? 1)) * laneWidth;
  let x = environment.lead_gap_m, y = 0, targetY = 0, transition = null;
  let speed = environment.lead_speed_mps, targetSpeed = speed, maxAccel = 2, maxDecel = 3;
  let cursor = 0;
  const samples = [], fired = [];
  const sections = [{ at: 0, kind: 'cruise', label: `巡航 ${Number((speed * 3.6).toFixed(1))} km/h`, action_index: -1 }];
  const count = Math.max(1, Math.ceil(duration / dt));
  for (let step = 0; step <= count; ++step) {
    const t = Math.min(duration, step * dt);
    if (transition) {
      y = transition.fromY + (transition.toY - transition.fromY) * smooth(transition.elapsed / 3.5);
      if (transition.elapsed >= 3.5) { y = transition.toY; transition = null; }
    }
    while (cursor < actions.length) {
      const { action, index } = actions[cursor];
      const previousTargetSpeed = targetSpeed;
      const ready = isLeadActionReady(action, { elapsed_sec: t, ego: { x: 0, y: 0, theta: 0 } }, { x, y },
        { mode: 'preview', eventTimes, rearAxleOffset: 0 });
      if (!ready) break;
      fired.push({ index, at: t, action: clone(action) });
      if (action.type === 'lane_change') {
        const toY = clamp(targetY + (action.direction === 'left' ? laneWidth : -laneWidth), minY, maxY);
        transition = { fromY: y, toY, elapsed: 0 };
        targetY = toY;
      } else {
        if (action.accel_mps2 > 0) {
          if (action.speed_kph / 3.6 >= speed) maxAccel = action.accel_mps2;
          else maxDecel = action.accel_mps2;
        } else { maxAccel = 2; maxDecel = 3; }
        targetSpeed = action.speed_kph / 3.6;
      }
      sections.push({ at: t, ...sectionFor(action, t, previousTargetSpeed * 3.6), action_index: index });
      cursor++;
    }
    samples.push({ t, x, y, speed, target_speed: targetSpeed, lane: Math.round(y / laneWidth), lane_change_direction: transition ? Math.sign(transition.toY - transition.fromY) : 0 });
    if (step === count) break;
    const nextT = Math.min(duration, (step + 1) * dt), stepDt = nextT - t;
    const diff = targetSpeed - speed;
    let nextSpeed = Math.abs(diff) < 1e-6 ? targetSpeed : speed + Math.sign(diff) * (diff > 0 ? maxAccel : maxDecel) * stepDt;
    if ((diff > 0 && nextSpeed > targetSpeed) || (diff < 0 && nextSpeed < targetSpeed) || nextSpeed < 0) nextSpeed = Math.max(0, targetSpeed);
    x += ((speed + nextSpeed) * 0.5 - environment.ego_speed_mps) * stepDt;
    speed = nextSpeed;
    if (transition && speed > 0.01) transition.elapsed += stepDt;
  }
  const timeline = sections.map((section, index) => ({ ...section, end: sections[index + 1]?.at ?? duration }));
  return { samples, fired, sections: timeline, step_sec: dt, duration_sec: duration, unresolved };
}

export function sampleLeadPreview(preview, timeSec) {
  const samples = preview.samples;
  const t = clamp(timeSec, 0, preview.duration_sec);
  let lo = 0, hi = samples.length - 1;
  while (lo + 1 < hi) { const mid = (lo + hi) >> 1; if (samples[mid].t <= t) lo = mid; else hi = mid; }
  const a = samples[lo], b = samples[hi] ?? a, ratio = b.t === a.t ? 0 : (t - a.t) / (b.t - a.t);
  const speed = a.speed + (b.speed - a.speed) * ratio;
  const y = a.y + (b.y - a.y) * ratio;
  const headingRate = hi > lo ? (b.y - a.y) / Math.max(1e-6, b.t - a.t) : 0;
  return { ...a, t, x: a.x + (b.x - a.x) * ratio, y, speed, heading: Math.atan2(headingRate, Math.max(0.1, speed)) };
}
