import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';
import { buildCompactObjectCheck, buildRunOverlay, computePlanningTimingStats, parseSceneFromPbTxt } from './scene-validity.mjs';

const repoRoot = path.resolve(import.meta.dirname, '../../../..');

test('parseSceneFromPbTxt parses actions, console_event_names and relative triggers', () => {
  const pb = `
scenario {
  id: 913
  name: "plntc_09_011_02_event_cut"
  object {
    id: 1
    spawn { x_m: 45 y_m: 3.4 heading_offset_rad: 0 }
    # console_event_names 913 1: ["稳态行驶","切入自车道","加速稳定"]
    action { type: CRUISE duration_sec: 5 }
    action { type: CUT_IN duration_sec: 3.4 target_y_m: 0 trigger { condition: RELATIVE interrupt_prev: true relative { metric: LONGITUDINAL_GAP direction: FRONT op: LTE value: 30 } relative { metric: RELATIVE_SPEED direction: FRONT op: LTE value: -1 } } }
    action { type: ACCELERATE duration_sec: 11.6 trigger { condition: AFTER after_object_id: 1 after_kind: "segment_done" after_segment: 1 } }
  }
}`;
  const sc = parseSceneFromPbTxt(pb, 913);
  assert.ok(sc);
  assert.equal(sc.objects.length, 1);
  assert.deepEqual(
    sc.objects[0].actions.map((a) => a.name),
    ['稳态行驶', '切入自车道', '加速稳定'],
  );
  assert.equal(sc.objects[0].actions[1].trigger.interrupt_prev, true);
  assert.equal(sc.objects[0].actions[1].trigger.relative.length, 2);
  assert.equal(sc.objects[0].actions[1].trigger.relative[1].value, -1);
});

test('buildRunOverlay accurately verifies real #913 (4db5a6a0) and diagnoses real #9914 (c21f542a)', () => {
  const run913 = path.join(repoRoot, 'outputs/relative_trigger_Rrprbbm5/4db5a6a0-b8b6-46b2-891f-54b2c1deb1aa');
  const run9914 = path.join(repoRoot, 'outputs/relative_trigger_Rrprbbm5/c21f542a-2dcb-410f-9d54-512a45d758ca');
  if (fs.existsSync(run913)) {
    const ov913 = buildRunOverlay(run913, { id: '4db5a6a0-b8b6-46b2-891f-54b2c1deb1aa', scene_id: 913, trial: true, status: 'completed' });
    assert.equal(ov913.valid, true);
    assert.equal(ov913.untriggered, 0);
    assert.equal(ov913.segments.length, 3);
    assert.equal(ov913.segments[0].status, 'interrupted');
    assert.equal(ov913.segments[1].status, 'done');
    assert.equal(ov913.segments[2].status, 'done');
    assert.ok(Math.abs(ov913.trigger_t - 2.41) < 0.05, `unexpected trigger_t=${ov913.trigger_t}`);
    assert.ok(ov913.min_gap.gap > 20 && ov913.min_gap.gap < 24);
    assert.ok(ov913.min_ego_kph.v < 54);
    assert.ok(ov913.brake_window && ov913.brake_window[1] > ov913.brake_window[0]);
    assert.ok(ov913.samples.length > 50);
    const compact = buildCompactObjectCheck(ov913);
    assert.equal(compact.valid, true);
    assert.equal(compact.triggered_segments, 3);
  }
  if (fs.existsSync(run9914)) {
    const ov9914 = buildRunOverlay(run9914, { id: 'c21f542a-2dcb-410f-9d54-512a45d758ca', scene_id: 9914, trial: false, status: 'completed' });
    assert.equal(ov9914.valid, false);
    assert.equal(ov9914.untriggered, 2);
    assert.equal(ov9914.segments[0].status, 'done');
    assert.equal(ov9914.segments[1].status, 'untriggered');
    assert.equal(ov9914.segments[2].status, 'untriggered');
    assert.ok(ov9914.diag);
    assert.equal(ov9914.diag.eventIndex, 1);
    assert.equal(ov9914.diag.ruleIndex, 1);
    assert.match(ov9914.diag.summary, /-20/);
  }
});

test('buildRunOverlay diagnoses synthetic untriggered relative gap condition', () => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'scene-validity-'));
  try {
    fs.mkdirSync(path.join(dir, 'recording'), { recursive: true });
    fs.writeFileSync(
      path.join(dir, 'case.json'),
      JSON.stringify({
        id: 701,
        environment: { ego_speed_mps: 15, duration_sec: 6 },
        library_pbtxt: `scenario { id: 701 name: "t" object { id: 1 spawn { x_m: 60 y_m: 3.4 } action { type: CRUISE duration_sec: 4 } action { type: CUT_IN duration_sec: 3 target_y_m: 0 trigger { condition: RELATIVE interrupt_prev: true relative { metric: LONGITUDINAL_GAP direction: FRONT op: LTE value: 10 } } } } }`,
      }),
    );
    fs.writeFileSync(
      path.join(dir, 'last-state.json'),
      JSON.stringify({ scene_event: [{ elapsed_sec: 4.0, object_id: 1, kind: 'segment_done', segment_index: 0 }] }),
    );
    const lines = [];
    for (let i = 0; i <= 10; i++) {
      const t = i * 0.5;
      lines.push(
        JSON.stringify({
          message: {
            elapsed_sec: t,
            ego: { x: 15 * t, y: 0, v: 15, length: 8, width: 2.5 },
            obstacle: [{ id: 1000001, x: 60 + 14 * t, y: 3.4, v: 14, length: 4.5, width: 1.8 }],
          },
        }),
      );
    }
    fs.writeFileSync(path.join(dir, 'recording', 'truth.jsonl'), lines.join('\n') + '\n');
    const ov = buildRunOverlay(dir, { id: '12345678-0000-0000-0000-000000000000', scene_id: 701, status: 'completed' });
    assert.equal(ov.valid, false);
    assert.equal(ov.untriggered, 1);
    assert.equal(ov.diag.eventIndex, 1);
    assert.equal(ov.diag.ruleIndex, 0);
    assert.match(ov.diag.summary, /前方净距 ≤ 10 m/);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

test('首车成功不能掩盖第二辆车和领航动作缺失',()=>{
  const dir=fs.mkdtempSync(path.join(os.tmpdir(),'multi-check-'));
  const put=(file,value)=>fs.writeFileSync(path.join(dir,file),JSON.stringify(value));
  try {
    fs.mkdirSync(path.join(dir,'recording'));
    put('case.json',{id:51,environment:{lead_actions:[{type:'lane_change',direction:'left',at:1}]},
      library_pbtxt:'scenario { id: 51 object { id: 1 action { type: CRUISE duration_sec: 5 } } object { id: 2 action { type: CUT_IN duration_sec: 2 } } }'});
    put('recording/truth.jsonl',{message:{elapsed_sec:0,ego:{x:0,y:0,v:10},obstacle:[{id:1000001,x:25,y:0,v:10}]}});
    put('last-state.json',{scene_event:[{object_id:1,kind:'segment_done',segment_index:0,elapsed_sec:5}]});
    const check=buildRunOverlay(dir);
    assert.equal(check.valid,false);
    assert.equal(check.object_checks[0].valid,true);
    assert.equal(check.object_checks[1].observed,false);
    assert.equal(check.lead_checks[0].valid,false);
    assert.equal(buildCompactObjectCheck(check).total_segments,2);
    assert.equal(buildCompactObjectCheck(check).triggered_segments,1);
    assert.ok(Array.isArray(check.object_checks[0].samples));
    assert.ok(Array.isArray(check.object_checks[1].samples));
  } finally {fs.rmSync(dir,{recursive:true,force:true});}
});

test('computePlanningTimingStats aggregates latency, publish gaps, fallback and estop factually', () => {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'planning-stats-'));
  try {
    fs.mkdirSync(path.join(dir, 'recording'), { recursive: true });
    const rows = [
      { message: { common_header: { timestamp_sec: 100.0 }, latency_stats: { total_time_ms: 12.5 }, trajectory_type: 0, estop: { is_estop: false } } },
      { message: { common_header: { timestamp_sec: 100.1 }, latency_stats: { total_time_ms: 20.0 }, trajectory_type: 0, estop: { is_estop: false } } },
      { message: { common_header: { timestamp_sec: 100.28 }, latency_stats: { total_time_ms: 112.4 }, trajectory_type: 2, estop: { is_estop: true } } },
      { message: { common_header: { timestamp_sec: 100.38 }, latency_stats: { total_time_ms: 15.1 }, trajectory_type: 0, estop: { is_estop: false } } },
    ];
    fs.writeFileSync(path.join(dir, 'recording', 'planning.jsonl'), rows.map((r) => JSON.stringify(r)).join('\n') + '\n');
    const st = computePlanningTimingStats(dir);
    assert.ok(st);
    assert.equal(st.frames, 4);
    assert.equal(st.latency_ms.max, 112.4);
    assert.equal(st.latency_ms.over_100ms, 1);
    assert.equal(st.publish_gap_ms.max, 180);
    assert.equal(st.publish_gap_ms.over_150ms, 1);
    assert.equal(st.publish_gap_ms.monotonic_ok, true);
    assert.equal(st.fallback_frames, 1);
    assert.equal(st.estop_frames, 1);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});
