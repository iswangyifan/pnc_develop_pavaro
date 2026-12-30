// 场景有效性自动核对与真实闭环叠画数据提取（仅核对考题是否演到位，不替代算法团队判 PASS/FAIL）
import fs from 'node:fs';
import path from 'node:path';

const MOTION_CN = {
  CRUISE: '匀速行驶',
  CONSTANT_VELOCITY: '恒速直行',
  CUT_IN: '切入自车道',
  CUT_OUT: '切出车道',
  ACCELERATE: '加速',
  BRAKE: '制动',
  DECELERATE: '减速',
  MOVE_TO: '移动到指定点',
  STATIC_WORLD: '原地静止',
  REAR_APPROACH: '后方接近',
};

const round2 = (v) => (Number.isFinite(v) ? Number(v.toFixed(2)) : null);

function extractBalancedBlocks(text, keyword) {
  const blocks = [];
  const re = new RegExp(`\\b${keyword}\\s*\\{`, 'g');
  let m;
  while ((m = re.exec(text))) {
    const start = m.index + m[0].length;
    let depth = 1;
    let i = start;
    while (i < text.length && depth > 0) {
      if (text[i] === '{') depth++;
      else if (text[i] === '}') depth--;
      i++;
    }
    if (depth === 0) {
      blocks.push(text.slice(start, i - 1));
      re.lastIndex = i;
    }
  }
  return blocks;
}

function parseFieldNum(block, key, fallback = 0) {
  const m = block.match(new RegExp(`\\b${key}\\s*:\\s*(-?\\d+(?:\\.\\d+)?)`));
  return m ? Number(m[1]) : fallback;
}

function parseFieldStr(block, key, fallback = '') {
  const m = block.match(new RegExp(`\\b${key}\\s*:\\s*(?:"([^"]*)"|([A-Za-z0-9_]+))`));
  return m ? (m[1] ?? m[2] ?? fallback) : fallback;
}

function parseFieldBool(block, key, fallback = false) {
  const m = block.match(new RegExp(`\\b${key}\\s*:\\s*(true|false)`));
  return m ? m[1] === 'true' : fallback;
}

function parseTriggerBlock(trigBlock) {
  if (!trigBlock) return null;
  const relatives = extractBalancedBlocks(trigBlock, 'relative').map((rb) => ({
    metric: parseFieldStr(rb, 'metric', 'LONGITUDINAL_GAP'),
    direction: parseFieldStr(rb, 'direction', 'FRONT'),
    op: parseFieldStr(rb, 'op', 'LTE'),
    value: parseFieldNum(rb, 'value', 0),
  }));
  return {
    condition: parseFieldStr(trigBlock, 'condition', 'CIRCLE'),
    match_any: parseFieldBool(trigBlock, 'match_any', false),
    interrupt_prev: parseFieldBool(trigBlock, 'interrupt_prev', false),
    after_object_id: parseFieldNum(trigBlock, 'after_object_id', 0),
    after_kind: parseFieldStr(trigBlock, 'after_kind', ''),
    after_segment: parseFieldNum(trigBlock, 'after_segment', -1),
    after_delay_sec: parseFieldNum(trigBlock, 'after_delay_sec', 0),
    delay_sec: parseFieldNum(trigBlock, 'delay_sec', 0),
    has_at_sec: /\bat_sec\s*:/.test(trigBlock),
    at_sec: parseFieldNum(trigBlock, 'at_sec', 0),
    radius_m: parseFieldNum(trigBlock, 'radius_m', 30),
    effect: parseFieldStr(trigBlock, 'effect', 'START_ACTION_LINE'),
    relative: relatives,
  };
}

export function parseSceneFromPbTxt(pbtxt, sceneId) {
  if (typeof pbtxt !== 'string' || !pbtxt.trim()) return null;
  const scenarios = extractBalancedBlocks(pbtxt, 'scenario');
  let targetBlock = null;
  for (const sc of scenarios) {
    const id = parseFieldNum(sc, 'id', -1);
    if (id === sceneId) {
      targetBlock = sc;
      break;
    }
  }
  if (!targetBlock) return null;

  const eventNamesByObj = new Map();
  const nameRe = /#\s*console_event_names\s+(\d+)\s+(\d+)\s*:\s*(\[[^\n]*\])/g;
  let nm;
  while ((nm = nameRe.exec(targetBlock))) {
    if (Number(nm[1]) === sceneId) {
      try {
        const arr = JSON.parse(nm[3]);
        if (Array.isArray(arr)) eventNamesByObj.set(Number(nm[2]), arr.map(String));
      } catch {}
    }
  }

  const objects = extractBalancedBlocks(targetBlock, 'object').map((ob) => {
    const id = parseFieldNum(ob, 'id', 1);
    const spawnBlock = extractBalancedBlocks(ob, 'spawn')[0] ?? '';
    const objTrigBlock = extractBalancedBlocks(ob, 'circle_trigger')[0] ?? null;
    const names = eventNamesByObj.get(id) ?? [];
    const actions = extractBalancedBlocks(ob, 'action').map((ab, idx) => {
      const motion = parseFieldStr(ab, 'type', 'CRUISE');
      const trigBlock = extractBalancedBlocks(ab, 'trigger')[0] ?? null;
      return {
        index: idx,
        motion,
        name: names[idx] || MOTION_CN[motion] || `事件 ${idx + 1}`,
        duration_sec: parseFieldNum(ab, 'duration_sec', 0),
        target_y_m: parseFieldNum(ab, 'target_y_m', 0),
        trigger: parseTriggerBlock(trigBlock),
      };
    });
    return {
      id,
      x_m: parseFieldNum(spawnBlock, 'x_m', 0),
      y_m: parseFieldNum(spawnBlock, 'y_m', 0),
      circle_trigger: parseTriggerBlock(objTrigBlock),
      actions,
    };
  });

  return {
    id: sceneId,
    name: parseFieldStr(targetBlock, 'name', `case_${sceneId}`),
    objects,
  };
}

function readTruthRows(truthPath) {
  if (!fs.existsSync(truthPath)) return [];
  const raw = fs.readFileSync(truthPath, 'utf8');
  const rows = [];
  for (const line of raw.split('\n')) {
    const trimmed = line.trim();
    if (!trimmed) continue;
    try {
      const parsed = JSON.parse(trimmed);
      const msg = parsed?.message ?? parsed;
      if (msg && msg.ego) rows.push(msg);
    } catch {}
  }
  return rows;
}

function findObjectInFrame(obstacles, objectId) {
  if (!Array.isArray(obstacles)) return null;
  const mappedId = 1000000 + objectId;
  return (
    obstacles.find((o) => !o.is_lead && o.id === mappedId) ??
    obstacles.find((o) => !o.is_lead && o.id === objectId) ??
    null
  );
}

function computeFrameMetrics(ego, obs, x0, y0) {
  const ex = Number(ego.x ?? 0);
  const ey = Number(ego.y ?? 0);
  const ev = Number(ego.v ?? 0);
  const egoLen = Number(ego.length ?? 7.975);
  if (!obs) {
    return {
      exRel: round2(ex - x0),
      ev: Number(ev.toFixed(3)),
      oxRel: null,
      oyRel: null,
      ov: null,
      gap: null,
      rearGap: null,
      lat: null,
      dv: null,
      ttcFront: null,
      thwFront: null,
    };
  }
  const ox = Number(obs.x ?? 0);
  const oy = Number(obs.y ?? 0);
  const ov = Number(obs.v ?? 0);
  const obsLen = Number(obs.length ?? 4.5);
  const dx = ox - ex;
  const dy = oy - ey;
  const frontGap = (ox - obsLen / 2) - (ex + egoLen / 2);
  const rearGap = (ex - egoLen / 2) - (ox + obsLen / 2);
  const dv = ov - ev;
  const closingFront = ev - ov;
  const ttcFront = frontGap > 0 && closingFront > 0.05 ? frontGap / closingFront : null;
  const thwFront = frontGap > 0 && ev > 0.1 ? frontGap / ev : null;
  return {
    exRel: round2(ex - x0),
    ev: Number(ev.toFixed(3)),
    oxRel: round2(ox - x0),
    oyRel: round2(oy - y0),
    ov: Number(ov.toFixed(3)),
    gap: round2(frontGap),
    rearGap: round2(rearGap),
    lat: round2(dy),
    dv: round2(dv),
    dx,
    ttcFront: ttcFront != null ? round2(ttcFront) : null,
    thwFront: thwFront != null ? round2(thwFront) : null,
  };
}

function evaluateRuleAgainstFrames(rule, frames) {
  let everSatisfied = false;
  let minVal = Infinity;
  let maxVal = -Infinity;
  for (const f of frames) {
    if (f.oxRel == null) continue;
    let val = null;
    if (rule.metric === 'LONGITUDINAL_GAP') {
      if (rule.direction === 'REAR') {
        if (f.dx <= 0) val = Math.max(0, f.rearGap);
      } else {
        if (f.dx >= 0) val = Math.max(0, f.gap);
      }
    } else if (rule.metric === 'RELATIVE_SPEED') {
      val = f.dv;
    } else if (rule.metric === 'LATERAL_DISTANCE') {
      if (rule.direction === 'RIGHT' && f.lat <= 0) val = Math.abs(f.lat);
      else if (rule.direction === 'LEFT' && f.lat >= 0) val = Math.abs(f.lat);
      else if (rule.direction !== 'LEFT' && rule.direction !== 'RIGHT') val = Math.abs(f.lat);
    } else if (rule.metric === 'TTC') {
      val = f.ttcFront;
    } else if (rule.metric === 'THW') {
      val = f.thwFront;
    }
    if (val == null || !Number.isFinite(val)) continue;
    if (val < minVal) minVal = val;
    if (val > maxVal) maxVal = val;
    const ok = rule.op === 'LTE' ? val <= rule.value + 1e-6 : val >= rule.value - 1e-6;
    if (ok) everSatisfied = true;
  }
  return {
    everSatisfied,
    minVal: Number.isFinite(minVal) ? round2(minVal) : null,
    maxVal: Number.isFinite(maxVal) ? round2(maxVal) : null,
  };
}

function formatMetricRuleName(rule) {
  const dir = { FRONT: '前方', REAR: '后方', LEFT: '左侧', RIGHT: '右侧' }[rule.direction] ?? '';
  const unit = rule.metric === 'RELATIVE_SPEED' ? 'm/s' : rule.metric === 'TTC' || rule.metric === 'THW' ? 's' : 'm';
  const name =
    rule.metric === 'LONGITUDINAL_GAP'
      ? `${dir}净距`
      : rule.metric === 'LATERAL_DISTANCE'
        ? `${dir}横距`
        : rule.metric === 'RELATIVE_SPEED'
          ? '相对速度'
          : `${dir}${rule.metric}`;
  const op = rule.op === 'LTE' ? '≤' : '≥';
  return `${name} ${op} ${rule.value} ${unit}`;
}

// 指令成功仅代表已接收，还需在下一条同类指令前找到真值响应。
function checkLeadActions(dir, env, rows) {
  if (!env.lead_actions?.length) return [];
  const file = path.join(dir,'events.jsonl');
  const sent = new Map();
  if (fs.existsSync(file)) for (const line of fs.readFileSync(file,'utf8').split(/\r?\n/)) {
    if (!line.trim()) continue;
    const e = JSON.parse(line);
    if (e.type === 'lead_action') sent.set(e.action_index,e);
  }
  const track = rows.map(r => ({t:r.elapsed_sec, car:r.obstacle?.find(o=>o.is_lead)})).filter(r=>r.car);
  return env.lead_actions.map((action,index) => {
    const event = sent.get(index);
    const lane = action.type === 'lane_change';
    const next = env.lead_actions.findIndex((a,i)=>i>index && (a.type==='lane_change')===lane && sent.has(i));
    const end = sent.get(next)?.simulation_time ?? Infinity;
    const t = event?.simulation_time;
    const before = track.findLast(r=>r.t<=t)?.car;
    const valid = !!event && !!before && track.some(({t:time,car}) => {
      if (time<=t || time>=end || car.id!==before.id) return false;
      if (!lane) return Math.abs(car.v-(action.speed_kph??0)/3.6)<0.3;
      const dy=(car.y-before.y)*Math.cos(before.theta??0)-(car.x-before.x)*Math.sin(before.theta??0);
      return car.lane_id!=null && before.lane_id!=null && car.lane_id!==before.lane_id && car.lane_id===car.target_lane_id &&
        dy*(action.direction==='left'?1:-1)>0.5;
    });
    return {index,valid,reason:valid?'真值已响应':event?'已下发，未确认真值响应':'未下发'};
  });
}

function percentile(sorted, p) {
  if (!sorted.length) return null;
  const idx = Math.min(sorted.length - 1, Math.max(0, Math.ceil((p / 100) * sorted.length) - 1));
  return round2(sorted[idx]);
}

export function computePlanningTimingStats(runDir) {
  const planningPath = path.join(runDir, 'recording', 'planning.jsonl');
  if (!fs.existsSync(planningPath)) return null;
  const latencies = [];
  const timestamps = [];
  let frames = 0;
  let fallbackFrames = 0;
  let estopFrames = 0;
  const fd = fs.openSync(planningPath, 'r');
  try {
    const buf = Buffer.allocUnsafe(262144);
    let leftover = '';
    const processLine = (line) => {
      if (!line || !line.trim()) return;
      frames++;
      const ml = line.match(/"total_time_ms"\s*:\s*(-?\d+(?:\.\d+)?)/);
      if (ml) {
        const v = Number(ml[1]);
        if (Number.isFinite(v) && v >= 0) latencies.push(v);
      }
      const mt = line.match(/"common_header"\s*:\s*\{[^}]*"timestamp_sec"\s*:\s*(-?\d+(?:\.\d+)?)/);
      if (mt) {
        const t = Number(mt[1]);
        if (Number.isFinite(t) && t > 0) timestamps.push(t);
      }
      const mtt = line.match(/"trajectory_type"\s*:\s*(?:"([^"]+)"|(\d+))/);
      if (mtt) {
        const v = mtt[1] ?? mtt[2];
        if (v !== '0' && v !== 'NORMAL') fallbackFrames++;
      }
      if (/"is_estop"\s*:\s*true\b/.test(line)) estopFrames++;
    };
    let n;
    while ((n = fs.readSync(fd, buf, 0, buf.length, null)) > 0) {
      const chunk = leftover + buf.toString('utf8', 0, n);
      const lines = chunk.split('\n');
      leftover = lines.pop() || '';
      for (const line of lines) processLine(line);
    }
    if (leftover) processLine(leftover);
  } finally {
    fs.closeSync(fd);
  }
  if (!frames) return null;

  let latency_ms = null;
  if (latencies.length) {
    const sorted = [...latencies].sort((a, b) => a - b);
    const mean = latencies.reduce((a, b) => a + b, 0) / latencies.length;
    latency_ms = {
      mean: round2(mean),
      p95: percentile(sorted, 95),
      max: round2(sorted[sorted.length - 1]),
      over_100ms: latencies.filter((v) => v > 100).length,
    };
  }

  let publish_gap_ms = null;
  if (timestamps.length >= 2) {
    const gaps = [];
    let nonMonotonic = 0;
    for (let i = 1; i < timestamps.length; i++) {
      const dtMs = (timestamps[i] - timestamps[i - 1]) * 1000;
      if (dtMs <= 0) {
        nonMonotonic++;
      } else {
        gaps.push(dtMs);
      }
    }
    const sorted = [...gaps].sort((a, b) => a - b);
    const mean = gaps.length ? gaps.reduce((a, b) => a + b, 0) / gaps.length : 0;
    publish_gap_ms = {
      mean: gaps.length ? round2(mean) : null,
      p95: percentile(sorted, 95),
      max: sorted.length ? round2(sorted[sorted.length - 1]) : null,
      over_150ms: gaps.filter((v) => v > 150).length,
      monotonic_ok: nonMonotonic === 0,
    };
  }

  return {
    frames,
    latency_ms,
    publish_gap_ms,
    fallback_frames: fallbackFrames,
    estop_frames: estopFrames,
  };
}

export function buildRunOverlay(runDir, job = {}) {
  const casePath = path.join(runDir, 'case.json');
  const lastStatePath = path.join(runDir, 'last-state.json');
  const truthPath = path.join(runDir, 'recording', 'truth.jsonl');

  const caseData = fs.existsSync(casePath) ? JSON.parse(fs.readFileSync(casePath, 'utf8')) : null;
  const lastState = fs.existsSync(lastStatePath) ? JSON.parse(fs.readFileSync(lastStatePath, 'utf8')) : null;
  const sceneId = Number(job.scene_id ?? caseData?.id ?? 0);
  const env = job.environment ?? caseData?.environment ?? {};
  const egoV0Mps = Number(env.ego_speed_mps ?? 16.667);
  const libraryPbTxt = caseData?.library_pbtxt ?? '';

  const parsedScene = parseSceneFromPbTxt(libraryPbTxt, sceneId);
  const truthRows = readTruthRows(truthPath);
  const objects = parsedScene?.objects ?? [];
  const context = {runDir,job,lastState,sceneId,egoV0Mps,libraryPbTxt,truthRows,env};
  const checks = objects.map(obj => checkObject(context,obj));
  const first = checks[0] ?? checkObject(context,null);
  const lead = checkLeadActions(runDir, env, truthRows);
  const planning_stats = computePlanningTimingStats(runDir);
  const missing = checks.filter(c => !c.observed).map(c => c.object_id);
  const failures = [
    ...(job.status && job.status!=='completed' ? ['运行未完整结束'] : []),
    ...(!parsedScene || !truthRows.length ? ['缺少场景或真值'] : []),
    ...missing.map(id => '目标 #' + id + ' 无轨迹'),
    ...checks.filter(c => c.untriggered).map(c => '目标 #' + c.object_id + ' 有 ' + c.untriggered + ' 段未触发'),
    ...lead.filter(a => !a.valid).map(a => '领航动作 ' + (a.index+1) + ' ' + a.reason),
  ];
  const firstFailedCheck = checks.find((c) => c.diag) ?? null;
  const topDiag = first.diag
    ? { ...first.diag, objectId: first.object_id }
    : firstFailedCheck?.diag
      ? { ...firstFailedCheck.diag, objectId: firstFailedCheck.object_id }
      : null;
  return {
    ...first,
    diag: topDiag,
    environment:env,
    check_version: 4,
    valid: failures.length === 0,
    failures,
    lead_checks: lead,
    planning_stats,
    object_checks: checks.map(({object_id,observed,valid,segments,diag,untriggered,trigger_t,min_gap,samples}) =>
      ({
        object_id,
        observed,
        valid,
        segments,
        diag: diag ? { ...diag, objectId: object_id } : null,
        untriggered,
        trigger_t,
        min_gap,
        samples,
      })),
    total_segments: checks.reduce((n,c) => n+c.segments.length,0),
    untriggered: checks.reduce((n,c) => n+c.untriggered,0),
  };

}

function checkObject({runDir,job,lastState,sceneId,egoV0Mps,libraryPbTxt,truthRows,env},primaryObj) {
  const rawSceneEvents = Array.isArray(lastState?.scene_event) ? lastState.scene_event : [];
  const objEvents = primaryObj ? rawSceneEvents.filter((ev) => Number(ev.object_id) === primaryObj.id) : [];

  const x0 = truthRows[0]?.ego?.x ?? 0;
  const y0 = truthRows[0]?.ego?.y ?? 0;

  let minGap = { gap: Infinity, t: 0, ego_kph: round2(egoV0Mps * 3.6) ?? 0 };
  let minEgoKph = { v: Infinity, t: 0 };
  let minDv = Infinity;
  let maxDv = -Infinity;
  let brakeStart = null;
  let brakeEnd = null;

  const computedFrames = truthRows.map((msg, i) => {
    const t = round2(Number(msg.elapsed_sec ?? i * 0.1)) ?? 0;
    const obs = primaryObj ? findObjectInFrame(msg.obstacle, primaryObj.id) : (msg.obstacle ?? []).find((o) => !o.is_lead) ?? null;
    const fm = computeFrameMetrics(msg.ego, obs, x0, y0);
    const ekph = fm.ev * 3.6;
    if (ekph < egoV0Mps * 3.6 - 1.2) {
      if (brakeStart == null) brakeStart = t;
      brakeEnd = t;
    }
    if (ekph < minEgoKph.v) minEgoKph = { v: round2(ekph) ?? 0, t };
    if (fm.gap != null && fm.gap < minGap.gap) {
      minGap = { gap: fm.gap, t, ego_kph: round2(ekph) ?? 0 };
    }
    if (fm.dv != null) {
      if (fm.dv < minDv) minDv = fm.dv;
      if (fm.dv > maxDv) maxDv = fm.dv;
    }
    return { t, ...fm };
  });

  const durationSec = computedFrames.at(-1)?.t ?? round2(Number(job.elapsed_sec ?? env.duration_sec ?? 0)) ?? 0;
  const stride = Math.max(1, Math.ceil(computedFrames.length / 130));
  const samples = [];
  for (let i = 0; i < computedFrames.length; i++) {
    if (i % stride === 0 || i === computedFrames.length - 1) {
      const f = computedFrames[i];
      samples.push([f.t, f.exRel, f.ev, f.oxRel, f.oyRel, f.ov, f.gap]);
    }
  }

  const nearestFrame = (targetT) => {
    if (!computedFrames.length || targetT == null) return null;
    let best = computedFrames[0];
    let bestDiff = Math.abs(best.t - targetT);
    for (const f of computedFrames) {
      const d = Math.abs(f.t - targetT);
      if (d < bestDiff) {
        best = f;
        bestDiff = d;
      }
    }
    return best;
  };

  // Reconstruct per-segment real execution from C++ scene_event + truth.jsonl
  const segments = [];
  let untriggered = 0;
  let primaryTriggerT = null;
  let firstDiag = null;

  const actions = primaryObj?.actions ?? [];
  const evByKindSeg = (kind, seg) => objEvents.find((e) => e.kind === kind && Number(e.segment_index) === seg);
  const fireEv = objEvents.find((e) => e.kind === 'fire');
  const spawnEv = objEvents.find((e) => e.kind === 'spawn');

  for (let i = 0; i < actions.length; i++) {
    const act = actions[i];
    const doneEv = evByKindSeg('segment_done', i);
    const intEv = evByKindSeg('segment_interrupted', i);
    const startEv = evByKindSeg('segment_start', i);
    const prevIntEv = i > 0 ? evByKindSeg('segment_interrupted', i - 1) : null;
    const prevDoneEv = i > 0 ? evByKindSeg('segment_done', i - 1) : null;
    const prevSeg = i > 0 ? segments[i - 1] : null;

    let status = 'untriggered';
    let realT = null;
    let endT = null;

    if (intEv) {
      status = 'interrupted';
      endT = round2(intEv.elapsed_sec);
      realT = startEv
        ? round2(startEv.elapsed_sec)
        : i === 0
          ? round2(fireEv?.elapsed_sec ?? spawnEv?.elapsed_sec ?? 0)
          : round2(prevIntEv?.elapsed_sec ?? prevDoneEv?.elapsed_sec ?? 0);
    } else if (doneEv) {
      status = 'done';
      endT = round2(doneEv.elapsed_sec);
      if (startEv) {
        realT = round2(startEv.elapsed_sec);
      } else if (i === 0) {
        realT = round2(fireEv?.elapsed_sec ?? spawnEv?.elapsed_sec ?? 0);
      } else if (prevIntEv) {
        realT = round2(prevIntEv.elapsed_sec);
      } else if (act.trigger?.condition === 'RELATIVE' || act.trigger?.relative?.length) {
        realT = round2(Math.max(prevDoneEv?.elapsed_sec ?? 0, endT - act.duration_sec));
      } else {
        realT = round2(prevDoneEv?.elapsed_sec ?? Math.max(0, endT - act.duration_sec));
      }
    } else {
      // Neither done nor interrupted yet: check whether it started and ran until simulation end
      const isSimpleChain =
        i === 0
          ? !primaryObj?.circle_trigger
          : !act.trigger ||
            (act.trigger.condition === 'AFTER' &&
              act.trigger.after_kind === 'segment_done' &&
              (!act.trigger.after_object_id || act.trigger.after_object_id === primaryObj.id) &&
              act.trigger.after_segment === i - 1 &&
              !act.trigger.relative?.length);
      if (i === 0 && isSimpleChain && computedFrames.some((f) => f.oxRel != null)) {
        status = 'done';
        realT = 0;
        endT = durationSec;
      } else if (i > 0 && prevIntEv) {
        status = 'done';
        realT = round2(prevIntEv.elapsed_sec);
        endT = durationSec;
      } else if (i > 0 && isSimpleChain && prevDoneEv && prevDoneEv.elapsed_sec + (act.trigger?.after_delay_sec ?? 0) < durationSec - 0.05) {
        status = 'done';
        realT = round2(prevDoneEv.elapsed_sec + (act.trigger?.after_delay_sec ?? 0));
        endT = durationSec;
      } else {
        status = 'untriggered';
      }
    }

    if (status !== 'untriggered' && (act.motion === 'CUT_IN' || act.motion === 'CUT_OUT' || (i > 0 && act.trigger?.relative?.length)) && primaryTriggerT == null) {
      primaryTriggerT = realT;
    }

    const trigFrame = realT != null ? nearestFrame(realT) : null;
    const endFrame = endT != null ? nearestFrame(endT) : null;
    let diagText;
    let note = '';

    if (status === 'interrupted') {
      note = `被后续事件在 ${endT?.toFixed(2)} s 提前打断（segment_interrupted）`;
    } else if (status === 'done') {
      if (i > 0 && (act.trigger?.condition === 'RELATIVE' || act.trigger?.relative?.length)) {
        note = `相对条件命中（触发净距 ${trigFrame?.gap != null ? `${trigFrame.gap.toFixed(2)} m` : '—'}${trigFrame?.dv != null ? `、Δv ${trigFrame.dv.toFixed(2)} m/s` : ''}）${endFrame?.oyRel != null ? `；结束横向 y = ${endFrame.oyRel.toFixed(2)} m` : ''}`;
      } else if (i === 0) {
        note = `首段按编排执行完成（${realT?.toFixed(2)}–${endT?.toFixed(2)} s）`;
      } else {
        note = `承接前序段执行（${realT?.toFixed(2)}–${endT?.toFixed(2)} s）${minEgoKph.v < egoV0Mps * 3.6 - 1.2 ? `，真实 PNC 最低速 ${minEgoKph.v.toFixed(1)} km/h` : ''}`;
      }
    } else {
      untriggered++;
      const trig = i === 0 ? primaryObj?.circle_trigger : act.trigger;
      const rels = trig?.relative ?? [];
      if (prevSeg && prevSeg.status === 'untriggered') {
        diagText = `上游事件 ${i} 未完成，本段事件链未武装`;
        note = '随上游未触发而跳过';
      } else if (rels.length) {
        const evals = rels.map((r, ri) => ({ r, ri, ...evaluateRuleAgainstFrames(r, computedFrames) }));
        const failed = evals.find((ev) => !ev.everSatisfied) ?? evals[0];
        const passed = evals.filter((ev) => ev.everSatisfied);
        const rangeStr =
          failed.minVal != null && failed.maxVal != null
            ? `${failed.minVal} ~ ${failed.maxVal} ${failed.r.metric === 'RELATIVE_SPEED' ? 'm/s' : failed.r.metric === 'TTC' || failed.r.metric === 'THW' ? 's' : 'm'}`
            : '无有效观测值';
        const passPrefix = passed.length ? `${passed.map((p) => formatMetricRuleName(p.r)).join('、')} 已满足，但` : '';
        diagText = `${passPrefix}实测范围 ${rangeStr}，未命中「${formatMetricRuleName(failed.r)}」`;
        note = `${durationSec.toFixed(1)} s 闭环内未触发${computedFrames.at(-1)?.oyRel != null ? `，保持 y = ${computedFrames.at(-1).oyRel.toFixed(2)} m` : ''}`;
        if (!firstDiag) {
          firstDiag = {
            eventIndex: i,
            ruleIndex: failed.ri,
            summary: `事件 ${i + 1}「${act.name}」在 ${durationSec.toFixed(1)} s 闭环内未触发：${diagText}。`,
            suggestion:
              failed.r.metric === 'RELATIVE_SPEED' && failed.minVal != null
                ? `实测相对速度最低 ${failed.minVal} m/s，建议放宽该阈值（例如 ≤ -1 m/s）后重新试运行。`
                : '建议放宽该条件阈值或延长仿真时长后重新试运行。',
          };
        }
      } else {
        diagText = `在 ${durationSec.toFixed(1)} s 仿真窗口内未命中触发条件`;
        note = '未触发执行，保持等待状态';
        if (!firstDiag) {
          firstDiag = {
            eventIndex: i,
            ruleIndex: 0,
            summary: `事件 ${i + 1}「${act.name}」在 ${durationSec.toFixed(1)} s 闭环内未触发。`,
            suggestion: '请检查触发条件阈值或允许提前打断配置后重新试运行。',
          };
        }
      }
    }

    segments.push({
      index: i,
      name: act.name,
      motion: act.motion,
      status,
      real_t: realT,
      end_t: endT,
      trig_gap: trigFrame?.gap ?? null,
      trig_y: trigFrame?.oyRel ?? primaryObj?.y_m ?? 0,
      trig_dv: trigFrame?.dv ?? null,
      ...(diagText ? { diag: diagText } : {}),
      note,
    });
  }

  const runIdShort = String(job.id ?? path.basename(runDir)).slice(0, 8);
  const observed = computedFrames.some(f => f.oxRel != null);
  const valid = observed && untriggered === 0;

  return {
    object_id: primaryObj?.id, observed,
    run_id: runIdShort,
    full_run_id: job.id ?? path.basename(runDir),
    scene_id: sceneId,
    status: job.status ?? 'completed',
    trial: !!job.trial,
    created_at: job.created_at ?? null,
    source_label: `真实 PNC 闭环录包 ${runIdShort}${job.trial ? '（独立试运行）' : '（正式运行）'}`,
    duration_sec: durationSec,
    ego_v0_mps: egoV0Mps,
    valid,
    untriggered,
    trigger_t: primaryTriggerT,
    min_gap: Number.isFinite(minGap.gap) ? minGap : { gap: 0, t: 0, ego_kph: round2(egoV0Mps * 3.6) ?? 0 },
    min_ego_kph: Number.isFinite(minEgoKph.v) ? minEgoKph : { v: round2(egoV0Mps * 3.6) ?? 0, t: 0 },
    dv_range: Number.isFinite(minDv) ? [round2(minDv), round2(maxDv)] : null,
    brake_window: brakeStart != null && brakeEnd != null ? [brakeStart, brakeEnd] : null,
    diag: firstDiag,
    segments,
    samples,
    library_pbtxt: libraryPbTxt,
  };
}

export function buildCompactObjectCheck(overlay) {
  if (!overlay) return null;
  const total = overlay.total_segments ?? overlay.segments?.length ?? 0;
  const checks = Array.isArray(overlay.object_checks) ? overlay.object_checks : [];
  let globalMinGap = overlay.min_gap ?? null;
  let firstTriggerT = overlay.trigger_t ?? null;
  for (const c of checks) {
    if (c.observed && c.min_gap && Number.isFinite(c.min_gap.gap)) {
      if (!globalMinGap || c.min_gap.gap < globalMinGap.gap) {
        globalMinGap = c.min_gap;
      }
    }
    if (c.trigger_t != null && (firstTriggerT == null || c.trigger_t < firstTriggerT)) {
      firstTriggerT = c.trigger_t;
    }
  }
  return {
    valid: !!overlay.valid,
    total_segments: total,
    triggered_segments: total - (overlay.untriggered ?? 0),
    untriggered_segments: overlay.untriggered ?? 0,
    trigger_t: firstTriggerT,
    min_gap: globalMinGap,
    min_ego_kph: overlay.min_ego_kph ?? null,
    diag_summary: overlay.diag?.summary ?? (overlay.failures?.join("，") || null),
    planning_stats: overlay.planning_stats ?? null,
  };
}
