// 与 trigger_scene_engine_test.cc 使用相同的几何口径，自车以后轴为原点占 [-1, 5] m。
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { build } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';

const packed = await build({
  entryPoints: [new URL('../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts', import.meta.url).pathname],
  bundle: true, platform: 'node', format: 'esm', write: false, logLevel: 'silent',
});
const lib = await import('data:text/javascript;base64,' + Buffer.from(packed.outputFiles[0].text).toString('base64'));
lib.setPreviewEgoGeometry(6, 1);
const row = (metric, value, direction = 'FRONT', op = 'LTE') => ({ metric, direction, op, value });
const gap = value => row('LONGITUDINAL_GAP', value);
const trigger = (relative, patch = {}) => lib.circleTriggerDefaults({ condition: 'RELATIVE', relative, ...patch });
const cruise = (speed = 7, duration_sec = 5, patch = {}) => lib.actionDefaults({
  motion: 'CRUISE', duration_sec, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: speed, frame: 'WORLD', ...patch,
});
const vehicle = (patch = {}) => lib.objectDefaults({
  id: 1, length: 4, width: 2, x_m: 16, y_m: 3, actions: [cruise()], ...patch,
});
const scene = (...objects) => ({ id: 1, name: 'relative', category: 'test', objects });
const runs = (sc, index = 0, v = 10) => lib.buildStoryboard(sc, v).rows[index].clips.filter(c => c.kind === 'run');
const close = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-8, actual + ' ≠ ' + expected);
const pose = (sc, t) => lib.simulateVirtualScene(sc, 10, t).objects[0];

test('同帧五项指标，方向、净距边界、相对速度符号与无效分母', () => {
  assert.deepEqual(lib.previewLongitudinalGap(16, 0, 4, 2), { front: true, gap: 9 });
  assert.deepEqual(lib.previewLongitudinalGap(-12, 0, 4, 2), { front: false, gap: 9 });
  close(lib.previewLongitudinalGap(16, Math.PI / 2, 4, 2).gap, 10);
  const fires = (r, patch = {}, ego = 10) => {
    const sc = scene(vehicle({ ...patch, circle_trigger: trigger([r]) }));
    return lib.simulateVirtualScene(sc, ego, 0).objects[0].trigger_state === 'running';
  };
  assert.ok(fires(gap(9)));
  assert.ok(!fires(gap(8.99)));
  assert.ok(!fires(gap(20), { x_m: -12 }));
  assert.ok(fires(row('LONGITUDINAL_GAP', 9, 'REAR', 'GTE'), { x_m: -12 }));
  assert.ok(fires(row('LONGITUDINAL_GAP', 0, 'REAR'), { x_m: 1 }));
  assert.ok(fires(row('LONGITUDINAL_GAP', 10, 'FRONT', 'GTE'), { heading_offset_rad: Math.PI / 2 }));
  assert.ok(fires(row('LATERAL_DISTANCE', 3, 'LEFT')));
  assert.ok(!fires(row('LATERAL_DISTANCE', 3, 'RIGHT')));
  assert.ok(fires(row('LATERAL_DISTANCE', 3, 'RIGHT', 'GTE'), { y_m: -3 }));
  assert.ok(fires(row('RELATIVE_SPEED', -10), { heading_offset_rad: Math.PI / 2 }));
  assert.ok(fires(row('TTC', 3)));
  assert.ok(fires(row('TTC', 3, 'REAR'), { x_m: -12, actions: [cruise(13)] }));
  assert.ok(!fires(row('TTC', 0, 'FRONT', 'GTE'), { actions: [cruise(10)] }));
  assert.ok(!fires(row('TTC', 9, 'REAR'), { x_m: -12 }));
  assert.ok(fires(row('THW', 0.9)));
  assert.ok(fires(row('THW', 9 / 13, 'REAR'), { x_m: -12, actions: [cruise(13)] }));
  assert.ok(!fires(row('THW', 0, 'FRONT', 'GTE'), {}, 0));
  assert.ok(!fires(row('THW', 99, 'REAR'), { x_m: -12, actions: [cruise(0)] }));
});

test('换车身参数清缓存，时间轴、触发状态与画布共用调度结果', () => {
  const sc = scene(vehicle({ circle_trigger: trigger([gap(6)]) }));
  close(runs(sc)[0].start, 1);
  assert.equal(pose(sc, 0.95).trigger_state, 'waiting');
  assert.equal(pose(sc, 1).trigger_state, 'running');
  assert.deepEqual(lib.simulateVirtualScene(sc, 10, 1).triggers, []);
  try {
    lib.setPreviewEgoGeometry(9, 1);
    close(runs(sc)[0].start, 0);
    assert.equal(pose(sc, 0).trigger_state, 'running');
    lib.setPreviewEgoGeometry(2, 3);
    close(runs(sc)[0].start, 0);
  } finally {
    lib.setPreviewEgoGeometry(6, 1);
  }
  close(runs(sc)[0].start, 1);
});

test('AND 不记住过期条件，OR 可由主条件或附加条件独立触发', () => {
  const schedule = (rows, options) => runs(scene(vehicle({ circle_trigger: trigger(rows, options) })));
  const incompatible = [gap(5), row('LONGITUDINAL_GAP', 7, 'FRONT', 'GTE')];
  assert.deepEqual(schedule(incompatible), []);
  close(schedule(incompatible, { match_any: true })[0].start, 0);
  const delayed = { condition: 'TIME', delay_sec: 2 };
  close(schedule([gap(6)], delayed)[0].start, 2);
  close(schedule([gap(6)], { ...delayed, match_any: true })[0].start, 1);
  close(schedule([gap(0)], { ...delayed, match_any: true })[0].start, 2);
  const circle = { condition: 'CIRCLE', center_x_m: 16, radius_m: 1 };
  close(schedule([gap(6)], circle)[0].start, 1.5);
  assert.deepEqual(schedule([gap(2)], circle), []);
  close(schedule([gap(6)], { ...circle, match_any: true })[0].start, 1);
});

test('重复触发等整组退出，OR 提前命中不能消费尚在延时的 AFTER', () => {
  const target = vehicle({ circle_trigger: trigger([row('LATERAL_DISTANCE', 3, 'LEFT')], { repeat: true }) });
  assert.equal(runs(scene(target)).length, 1);
  const source = vehicle({ circle_trigger: trigger([], { condition: 'TIME', delay_sec: 0.5 }) });
  const follower = vehicle({ id: 2, x_m: 30, actions: [cruise(30, 1)], circle_trigger: trigger([gap(13)], {
    condition: 'AFTER', after_object_id: 1, after_kind: 'fire', after_delay_sec: 2,
    match_any: true, repeat: true, wait_mode: 'STATIC',
  }) });
  const clips = runs(scene(source, follower), 1);
  close(clips[0].start, 1);
  close(clips[1].start, 2.5);
});

test('上一段提前切换，前后位置连续，不发 segment_done，画布路径同步', () => {
  for (const frame of ['WORLD', 'VEHICLE']) {
    const cut = cruise(7, 2, {
      motion: 'CUT_IN', target_y_m: 0, frame: frame === 'WORLD' ? 'VEHICLE' : 'WORLD',
      trigger: trigger([gap(6), row('TTC', 2)], { interrupt_prev: true }),
    });
    const subject = vehicle({ actions: [cruise(7, 5, { frame }), cut] });
    const after = vehicle({ id: 2, circle_trigger: trigger([], {
      condition: 'AFTER', after_object_id: 1, after_kind: 'segment_done', after_segment: 0,
    }) });
    const sc = scene(subject, after);
    const [a, b] = runs(sc);
    assert.equal(a.interrupted, true);
    close(a.end, 1);
    close(b.start, 1);
    close(b.end, 3);
    close(pose(sc, 1).x, 13);
    close(pose(sc, 2).y, 1.5);
    close(lib.objectPathInScene(sc, subject, 10, 3)[2].y, 1.5);
    assert.deepEqual(runs(sc, 1), []);
    sc.stop = lib.stopDefaults({ after_object_id: 1, after_kind: 'segment_done', after_delay_sec: 0 });
    close(lib.stopTimeSec(sc, 10), 3);
  }
});

test('不提前打断时等上段结束，恰好结束仍发完成事件，TIME 延时以武装时刻计算', () => {
  const schedule = (tr, dur = 2) => scene(vehicle({ actions: [cruise(7, dur), cruise(7, 2, { trigger: tr })] }));
  const normal = schedule(trigger([gap(6)]));
  close(runs(normal)[1].start, 2);
  assert.ok(!runs(normal)[0].interrupted);
  const exact = schedule(trigger([gap(3)], { interrupt_prev: true }));
  close(runs(exact)[1].start, 2);
  assert.ok(!runs(exact)[0].interrupted);
  const delayed = schedule(trigger([], { condition: 'TIME', delay_sec: 3, interrupt_prev: true }));
  close(runs(delayed)[1].start, 3);
  close(pose(delayed, 2.5).x, 8.5);
  const first = schedule(trigger([gap(9)], { interrupt_prev: true }));
  close(runs(first)[1].start, 0);
  const waiting = schedule(trigger([row('LATERAL_DISTANCE', 1, 'LEFT')]));
  waiting.stop = lib.stopDefaults({ after_object_id: 1 });
  assert.equal(lib.stopTimeSec(waiting, 10), null);
});

test('对拍 T24，两个距离条件仅同一帧满足，错过后不会补触发', () => {
  for (const interrupt_prev of [true, false]) {
    for (const duration of [2, 5]) {
      const cut = lib.actionDefaults({
        motion: 'CUT_IN', duration_sec: 2, frame: 'WORLD', target_y_m: 0,
        trigger: trigger([gap(10), row('LONGITUDINAL_GAP', 10, 'FRONT', 'GTE')], { interrupt_prev }),
      });
      const sc = scene(vehicle({ x_m: 21, actions: [cruise(8, duration, { frame: 'VEHICLE' }), cut] }));
      const [a, b] = runs(sc);
      const fires = interrupt_prev || duration === 2;
      assert.equal(!!a.interrupted, interrupt_prev && duration > 2);
      assert.equal(!!b, fires);
      close(pose(sc, 2).x, 17);
      close(pose(sc, 3).x, 15);
      close(pose(sc, 3).speed, 8);
      close(pose(sc, 3).y, fires ? 1.5 : 3);
    }
  }
});

test('对拍 T25，从 WORLD 巡航切入 VEHICLE 制动，延时跨过原段末尾时仍然连续', () => {
  for (const delay_sec of [0, 1, 3]) {
    const brake = lib.actionDefaults({
      motion: 'BRAKE', duration_sec: 5, decelerate_mps2: 2, frame: 'VEHICLE',
      trigger: trigger([], { condition: 'TIME', interrupt_prev: true, delay_sec }),
    });
    const sc = scene(vehicle({ x_m: 20, actions: [cruise(8, 2), brake] }));
    const [a, b] = runs(sc);
    close(b.start, delay_sec);
    assert.equal(!!a.interrupted, delay_sec < 2);
    const p = pose(sc, delay_sec + 0.5);
    close(p.x + (delay_sec + 0.5) * 10, 20 + delay_sec * 8 + 3.75);
    close(p.speed, 7);
  }
});

test('pb.txt 往返、缺省字段、旧触发器与重排首段校验', () => {
  const tr = trigger([gap(6), row('RELATIVE_SPEED', -3)], { condition: 'TIME', delay_sec: 2, interrupt_prev: true, match_any: true });
  const obj = vehicle({ circle_trigger: trigger([row('THW', 1)]), actions: [cruise(), cruise(7, 2, { trigger: tr })] });
  const sc = scene(obj);
  const text = lib.virtualSceneToPbTxt(sc);
  const imported = lib.parseVirtualSceneLibraryPbTxt(text).scenarios[0];
  assert.deepEqual(imported.objects[0].circle_trigger, obj.circle_trigger);
  assert.deepEqual(lib.objectActions(imported.objects[0])[1].trigger, tr);
  assert.throws(() => lib.remapSceneEvents(sc, 1, [1, 0]), /首段/);
  assert.throws(() => lib.remapSceneEvents(sc, 1, [1]), /首段/);
  const old = scene(vehicle({ circle_trigger: lib.circleTriggerDefaults(), actions: [cruise(7, 3, { trigger: lib.circleTriggerDefaults({ condition: 'TIME' }) })] }));
  assert.equal(runs(old)[0].trigger.condition, 'CIRCLE');
  assert.doesNotMatch(lib.virtualSceneToPbTxt(old), /relative \{|match_any:|interrupt_prev:/);
  const parse = source => lib.parseVirtualSceneLibraryPbTxt('scenario { id: 1 object { id: 1 ' + source + ' } }');
  const simple = parse('circle_trigger { condition: RELATIVE relative { value: 6 } }');
  assert.deepEqual(simple.scenarios[0].objects[0].circle_trigger.relative, [gap(6)]);
  const staleCircle = 'radius_m: 0 follow_object_id: 999 subject: OBJECT subject_object_id: 999';
  for (const condition of ['RELATIVE', 'TIME']) {
    assert.doesNotThrow(() => parse(`circle_trigger { condition: ${condition} relative { value: 6 } ${staleCircle} }`));
  }
  assert.throws(() => parse(`circle_trigger { condition: CIRCLE relative { value: 6 } ${staleCircle} }`), /半径/);
  assert.throws(() => parse('circle_trigger { condition: TIME delay_sec: -3 relative { value: 6 } }'), /延时/);
  assert.throws(() => parse('circle_trigger { condition: AFTER after_object_id: 999 relative { value: 6 } }'), /目标/);
  for (const bad of [
    'circle_trigger { condition: RELATIVE }',
    'circle_trigger { relative { value: -1 } }',
    'circle_trigger { relative { value: 1e400 } }',
    'circle_trigger { relative { metric: TTC } }',
    'circle_trigger { relative { metric: RELATIVE_SPEED value: nan } }',
    'circle_trigger { relative { op: BAD value: 1 } }',
    'circle_trigger { relative { direction: LEFT value: 1 } }',
    'circle_trigger { relative { metric: LATERAL_DISTANCE value: 1 } }',
    'circle_trigger { relative { value: 6 } effect: SPAWN }',
    'shape { kind: OCC } circle_trigger { relative { value: 6 } }',
    'action { trigger { relative { value: 6 } } }',
    'circle_trigger { interrupt_prev: true }',
    'circle_trigger { match_any: typo }',
    'action {} action { trigger { interrupt_prev: true repeat: true } }',
  ]) assert.throws(() => parse(bad), /相对|首段|阈值|目标|打断|条件|match_any|横距/);
  const draft = scene(vehicle({ circle_trigger: trigger([]) }));
  assert.doesNotThrow(() => lib.virtualSceneToPbTxt(draft));
  assert.throws(() => lib.validateRelativeTriggers(draft), /至少/);
});
