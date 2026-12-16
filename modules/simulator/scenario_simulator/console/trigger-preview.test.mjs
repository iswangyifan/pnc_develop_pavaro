// 圆形触发器预览状态机纯单元测试（与 C++ trigger_scene_engine_test 同语义对照）
// 运行：node trigger-preview.test.mjs
import assert from 'node:assert/strict';
import { build } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
const outfile = join(tmpdir(), `virtualSceneLibrary-test-${process.pid}.mjs`);
await build({
  entryPoints: [new URL('../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts', import.meta.url).pathname],
  bundle: true, format: 'esm', platform: 'node', outfile, logLevel: 'silent',
});
const {
  circleTriggerDefaults,
  objectDefaults,
  actionDefaults,
  simulateVirtualScene,
  sceneDurationSec,
  virtualSceneToPbTxt,
  parseVirtualSceneLibraryPbTxt,
  buildStoryboard,
  sceneDurationSec: M_sceneDuration,
} = await import(pathToFileURL(outfile).href);

const mkObject = (id, x, y, motion, duration, { absolute = false, speed = 0, targetY = 0, frame = 'VEHICLE' } = {}) =>
  objectDefaults({
    id, x_m: x, y_m: y,
    actions: [actionDefaults({
      has_speed: true,
      motion, duration_sec: duration, target_y_m: targetY, frame,
      speed_mode: absolute ? 'ABSOLUTE' : 'EGO_PLUS_DELTA',
      absolute_mps: absolute ? speed : 0,
      delta_mps: absolute ? 0 : speed,
    })],
  });
const mkScene = (objects) => ({ id: 1, name: 'trig', category: 'test', objects });
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} !~ ${b}`);

// 1) pb.txt 往返
{
  const obj = mkObject(1, 40, 3.5, 'CUT_IN', 3, { targetY: 0 });
  obj.circle_trigger = circleTriggerDefaults({ center_x_m: 100, center_y_m: 0, radius_m: 30, follow_object_id: -1, subject: 'OBJECT', subject_object_id: 2, wait_mode: 'STATIC', repeat: true });
  const text = virtualSceneToPbTxt(mkScene([obj]));
  const parsed = parseVirtualSceneLibraryPbTxt(text);
  const t = parsed.scenarios[0].objects[0].circle_trigger;
  assert.deepEqual(t, obj.circle_trigger, 'pb.txt 往返一致');
  console.log('[OK] 1 pb.txt 往返');
}

// 2) 无触发器 = 旧行为
{
  const scene = mkScene([mkObject(1, 40, 3.5, 'CUT_IN', 3, { targetY: 0 })]);
  const sim = simulateVirtualScene(scene, 10, 1.5);
  assert.equal(sim.triggers.length, 0);
  near(sim.objects[0].y, 1.75, 0.05, '无触发器 CUT_IN 中点');
  assert.equal(sim.objects[0].trigger_state, undefined);
  console.log('[OK] 2 无触发器旧行为');
}

// 3) 巡航待命 + 固定圆 + 自车主体（对照 C++ T1）
{
  const obj = mkObject(1, 40, 3.5, 'CUT_IN', 3, { targetY: 0 });
  obj.circle_trigger = circleTriggerDefaults({ center_x_m: 100, radius_m: 30 });
  const scene = mkScene([obj]);
  const before = simulateVirtualScene(scene, 10, 6.9);
  near(before.objects[0].x, 40, 0.05, '巡航待命自车系 x 不变');
  near(before.objects[0].y, 3.5, 1e-6, '待命不横移');
  assert.equal(before.objects[0].trigger_state, 'waiting');
  assert.equal(before.triggers[0].state, 'waiting');
  near(before.triggers[0].center_x, 100 - 69, 0.05, '固定圆心自车系换算');
  const mid = simulateVirtualScene(scene, 10, 8.5);
  near(mid.objects[0].y, 1.75, 0.06, '触发(7s)后 1.5s 切入中点');
  assert.equal(mid.objects[0].trigger_state, 'running');
  const dur = sceneDurationSec(scene, 10);
  assert.ok(dur >= 10 + 2 - 0.1, `时长覆盖触发+动作: ${dur}`);
  console.log('[OK] 3 巡航待命+固定圆, duration=' + dur.toFixed(2));
}

// 4) 静止待命（对照 C++ T2）
{
  const obj = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 2, { absolute: true, speed: 5 });
  obj.circle_trigger = circleTriggerDefaults({ center_x_m: 100, radius_m: 30, wait_mode: 'STATIC' });
  const scene = mkScene([obj]);
  const before = simulateVirtualScene(scene, 10, 5);
  near(before.objects[0].x, 40 - 50, 0.05, '静止待命自车系后退');
  near(before.objects[0].speed, 0, 1e-6, '静止待命速度0');
  const after = simulateVirtualScene(scene, 10, 9);
  near(after.objects[0].x, 50 - 90, 0.2, '触发后前进(世界x=50)');
  console.log('[OK] 4 静止待命');
}

// 5) 跟随自身 = 距离触发（对照 C++ T3）
{
  const obj = mkObject(1, 60, 0, 'CONSTANT_VELOCITY', 2, { absolute: true, speed: 5 });
  obj.circle_trigger = circleTriggerDefaults({ follow_object_id: -1, radius_m: 20 });
  const scene = mkScene([obj]);
  const before = simulateVirtualScene(scene, 10, 7.9);
  assert.equal(before.objects[0].trigger_state, 'waiting');
  const after = simulateVirtualScene(scene, 10, 8.2);
  assert.equal(after.objects[0].trigger_state, 'running');
  near(after.triggers[0].center_x, after.objects[0].x, 1e-6, '跟随圆心=目标位置');
  console.log('[OK] 5 跟随自身距离触发');
}

// 6) 指定目标主体（对照 C++ T4）
{
  const a = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 2);
  a.circle_trigger = circleTriggerDefaults({ center_x_m: 150, center_y_m: -3.5, radius_m: 10, subject: 'OBJECT', subject_object_id: 2 });
  const b = mkObject(2, 100, -3.5, 'CONSTANT_VELOCITY', 20, { absolute: true, speed: 10 });
  const scene = mkScene([a, b]);
  assert.equal(simulateVirtualScene(scene, 10, 3.9).objects[0].trigger_state, 'waiting');
  assert.equal(simulateVirtualScene(scene, 10, 4.2).objects[0].trigger_state, 'running');
  console.log('[OK] 6 指定目标主体');
}

// 7) repeat：出圆再进圆二次触发（对照 C++ T7）
{
  const obj = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 1, { absolute: true, speed: 0 });
  obj.circle_trigger = circleTriggerDefaults({ center_x_m: 0, radius_m: 30, repeat: true, wait_mode: 'STATIC' });
  const scene = mkScene([obj]);
  // t=0.1 首触发（首帧在圆内）；t=1.1 再武装；ego 出圆再回 → 二次触发
  const s1 = simulateVirtualScene(scene, 10, 0.2);
  assert.equal(s1.objects[0].trigger_state, 'running');
  const s2 = simulateVirtualScene(scene, 10, 1.5);
  assert.equal(s2.objects[0].trigger_state, 'waiting');
  console.log('[OK] 7 repeat 再武装');
}

// 8) 任意主体排除自身（对照 C++ T5b）
{
  const obj = mkObject(1, 40, 0, 'CONSTANT_VELOCITY', 30);
  obj.circle_trigger = circleTriggerDefaults({ center_x_m: 150, radius_m: 10, subject: 'ANY_OBJECT' });
  const scene = mkScene([obj]);
  assert.equal(simulateVirtualScene(scene, 10, 12).objects[0].trigger_state, 'waiting');
  console.log('[OK] 8 任意主体排除自身');
}

// 9) SPAWN 固定世界点：触发前不存在（幽灵），触发时固定点出现
{
  const obj = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 2, { absolute: true, speed: 5 });
  obj.circle_trigger = circleTriggerDefaults({ center_x_m: 100, radius_m: 30, effect: 'SPAWN' });
  const scene = mkScene([obj]);
  const before = simulateVirtualScene(scene, 10, 6.9);
  assert.equal(before.objects[0].alive, false, 'SPAWN 触发前不存在');
  assert.equal(before.objects[0].trigger_state, 'waiting');
  assert.equal(before.triggers[0].state, 'waiting');
  const after = simulateVirtualScene(scene, 10, 8);
  assert.equal(after.objects[0].alive, true);
  near(after.objects[0].x, 40 + 5 - 80, 0.2, '固定点(40)出现后走 5m/s');
  console.log('[OK] 9 SPAWN 固定世界点');
}

// 10) SPAWN 触发时刻自车系：闭环生成，快慢车生成点相对自车一致
{
  const obj = mkObject(1, -25, 8.5, 'CONSTANT_VELOCITY', 10, { absolute: true, speed: 8, frame: 'WORLD' });
  obj.circle_trigger = circleTriggerDefaults({ center_x_m: 100, radius_m: 30, effect: 'SPAWN', spawn_frame: 'TRIGGER_EGO' });
  const scene = mkScene([obj]);
  const fast = simulateVirtualScene(scene, 10, 7.5);   // fire t=7, ego 70 → spawn 45, +0.5s*8=4
  const slow = simulateVirtualScene(scene, 5, 14.5);   // fire t=14, ego 70 → spawn 45
  assert.equal(fast.objects[0].alive, true);
  assert.equal(slow.objects[0].alive, true);
  near(fast.objects[0].x + 10 * 7.5, 49, 0.3, '快车生成世界 x');
  near(slow.objects[0].x + 5 * 14.5, 49, 0.3, '慢车生成世界 x（闭环一致）');
  near(fast.objects[0].y, 8.5, 0.05, '生成 y');
  // 幽灵跟随自车（触发前）
  const ghost = simulateVirtualScene(scene, 10, 3);
  near(ghost.objects[0].x, -25, 0.05, 'TRIGGER_EGO 幽灵随自车');
  console.log('[OK] 10 SPAWN 闭环生成');
}

// 11) SPAWN repeat：结束后消失再重新生成
{
  const obj = mkObject(1, 10, 3.5, 'CONSTANT_VELOCITY', 1, { absolute: true, speed: 0 });
  obj.circle_trigger = circleTriggerDefaults({ center_x_m: 0, radius_m: 30, effect: 'SPAWN', spawn_frame: 'TRIGGER_EGO', repeat: true });
  const scene = mkScene([obj]);
  assert.equal(simulateVirtualScene(scene, 10, 0.2).objects[0].alive, true, '首帧在圆内即生成');
  assert.equal(simulateVirtualScene(scene, 10, 2.0).objects[0].alive, false, '结束后消失');
  console.log('[OK] 11 SPAWN repeat');
}

// 12) pb.txt 往返含 P0 字段
{
  const obj = mkObject(1, 40, 3.5, 'CUT_IN', 3, { targetY: 0 });
  obj.circle_trigger = circleTriggerDefaults({ effect: 'SPAWN', spawn_frame: 'RELATIVE_OBJECT', spawn_object_id: 2, center_x_m: 100, radius_m: 25 });
  const parsed = parseVirtualSceneLibraryPbTxt(virtualSceneToPbTxt(mkScene([obj])));
  assert.deepEqual(parsed.scenarios[0].objects[0].circle_trigger, obj.circle_trigger);
  console.log('[OK] 12 pb.txt P0 往返');
}

// 13) P1 TIME：delay 与 at
{
  const o1 = mkObject(1, 30, 3.5, 'CONSTANT_VELOCITY', 2, { absolute: true, speed: 5 });
  o1.circle_trigger = circleTriggerDefaults({ condition: 'TIME', delay_sec: 5, effect: 'SPAWN' });
  const o2 = mkObject(2, 60, -3.5, 'CONSTANT_VELOCITY', 2, { absolute: true, speed: 5 });
  o2.circle_trigger = circleTriggerDefaults({ condition: 'TIME', has_at_sec: true, at_sec: 8, effect: 'SPAWN' });
  const scene = mkScene([o1, o2]);
  assert.equal(simulateVirtualScene(scene, 10, 4.9).objects[0].alive, false);
  assert.equal(simulateVirtualScene(scene, 10, 5.2).objects[0].alive, true);
  assert.equal(simulateVirtualScene(scene, 10, 7.9).objects[1].alive, false);
  assert.equal(simulateVirtualScene(scene, 10, 8.2).objects[1].alive, true);
  console.log('[OK] 13 P1 时间触发');
}

// 14) P1 AFTER：B 在 A line_done+2s 生成
{
  const a = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 4, { absolute: true, speed: 8 });
  a.circle_trigger = circleTriggerDefaults({ center_x_m: 100, radius_m: 30, effect: 'SPAWN' });
  const b = mkObject(2, 80, -3.5, 'CONSTANT_VELOCITY', 3, { absolute: true, speed: 6 });
  b.circle_trigger = circleTriggerDefaults({ condition: 'AFTER', after_object_id: 1, after_kind: 'line_done', after_delay_sec: 2, effect: 'SPAWN' });
  const scene = mkScene([a, b]);
  assert.equal(simulateVirtualScene(scene, 10, 12.5).objects[1].alive, false, 'line_done+2s 前 B 不存在');
  assert.equal(simulateVirtualScene(scene, 10, 13.2).objects[1].alive, true, 'B = 7+4+2');
  console.log('[OK] 14 P1 事件链 line_done');
}

// 15) P1 AFTER+repeat 消费去重：无新事件不重复触发（预览自车匀速，多事件往返见 C++ T16）
{
  const a = mkObject(1, 10, 3.5, 'CONSTANT_VELOCITY', 1, { absolute: true, speed: 0 });
  a.circle_trigger = circleTriggerDefaults({ condition: 'TIME', delay_sec: 5, effect: 'SPAWN' });
  const b = mkObject(2, 50, -3.5, 'CONSTANT_VELOCITY', 1, { absolute: true, speed: 0 });
  b.circle_trigger = circleTriggerDefaults({ condition: 'AFTER', after_object_id: 1, after_kind: 'spawn', after_delay_sec: 3, repeat: true, effect: 'SPAWN', spawn_frame: 'TRIGGER_EGO' });
  const scene = mkScene([a, b]);
  const aliveAt = t => simulateVirtualScene(scene, 10, t).objects[1].alive;
  assert.equal(aliveAt(7.5), false, '5+3 前不触发');
  assert.equal(aliveAt(8.5), true, 'fire=8');
  assert.equal(aliveAt(9.5), false, '动作线结束消失');
  assert.equal(aliveAt(12), false, '无新 spawn 事件不重复');
  assert.equal(aliveAt(15), false, '消费去重');
  console.log('[OK] 15 P1 AFTER+repeat 消费去重');
}

// 16) P1 pb.txt 往返
{
  const o = mkObject(1, 40, 3.5, 'CUT_IN', 3, { targetY: 0 });
  o.circle_trigger = circleTriggerDefaults({ condition: 'AFTER', after_object_id: 2, after_kind: 'line_done', after_delay_sec: 2.5 });
  const parsed = parseVirtualSceneLibraryPbTxt(virtualSceneToPbTxt(mkScene([o])));
  assert.deepEqual(parsed.scenarios[0].objects[0].circle_trigger, o.circle_trigger);
  console.log('[OK] 16 P1 pb.txt 往返');
}

// 17) P2a 段级圆触发+滑行（镜像 C++ T18）
{
  const o = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 3, { absolute: true, speed: 8, frame: 'WORLD' });
  o.actions.push(actionDefaults({ motion: 'DECELERATE', duration_sec: 10, decelerate_mps2: 2, has_target_speed: true, target_speed_mps: 0, frame: 'WORLD',
    trigger: circleTriggerDefaults({ center_x_m: 100, radius_m: 30 }) }));
  const scene = mkScene([o]);
  const at = t => simulateVirtualScene(scene, 10, t).objects[0];
  near(at(5).x + 50, 80, 0.3, '17 滑行 x');
  near(at(6.9).speed, 8, 0.1, '17 进圆前不减速');
  near(at(9).speed, 4, 0.3, '17 进圆后减速');
  near(at(12).speed, 0, 0.1, '17 刹停');
  console.log('[OK] 17 P2a 段级圆触发');
}

// 18) P2a 段级 TIME 从武装起算（镜像 T19）
{
  const o = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 3, { absolute: true, speed: 8, frame: 'WORLD' });
  o.actions.push(actionDefaults({ motion: 'DECELERATE', duration_sec: 10, decelerate_mps2: 2, has_target_speed: true, target_speed_mps: 0, frame: 'WORLD',
    trigger: circleTriggerDefaults({ condition: 'TIME', delay_sec: 2 }) }));
  const scene = mkScene([o]);
  const at = t => simulateVirtualScene(scene, 10, t).objects[0];
  near(at(4.5).speed, 8, 0.1, '18 delay 内滑行');
  near(at(6).speed, 6, 0.3, '18 arm+2s 减速');
  console.log('[OK] 18 P2a 段级 TIME');
}

// 19) P2a 段级 AFTER 跨目标（镜像 T20）
{
  const a = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 4, { absolute: true, speed: 8, frame: 'WORLD' });
  const b = mkObject(2, 60, -3.5, 'CONSTANT_VELOCITY', 2, { absolute: true, speed: 8, frame: 'WORLD' });
  b.actions.push(actionDefaults({ motion: 'DECELERATE', duration_sec: 10, decelerate_mps2: 2, has_target_speed: true, target_speed_mps: 0, frame: 'WORLD',
    trigger: circleTriggerDefaults({ condition: 'AFTER', after_object_id: 1, after_kind: 'line_done', after_delay_sec: 1 }) }));
  const scene = mkScene([a, b]);
  const at = t => simulateVirtualScene(scene, 10, t).objects[1];
  near(at(4).speed, 8, 0.1, '19 事件前滑行');
  near(at(6).speed, 6, 0.3, '19 line_done+1s 减速');
  console.log('[OK] 19 P2a 段级 AFTER');
}

// 20) P2a pb.txt 段触发往返
{
  const o = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 3, { absolute: true, speed: 8, frame: 'WORLD' });
  o.actions.push(actionDefaults({ motion: 'DECELERATE', duration_sec: 5, frame: 'WORLD',
    trigger: circleTriggerDefaults({ condition: 'AFTER', after_object_id: 2, after_kind: 'segment_done', after_segment: 0, after_delay_sec: 1.5 }) }));
  const parsed = parseVirtualSceneLibraryPbTxt(virtualSceneToPbTxt(mkScene([o])));
  assert.deepEqual(parsed.scenarios[0].objects[0].actions[1].trigger, o.actions[1].trigger);
  console.log('[OK] 20 P2a pb.txt 段触发往返');
}

// 21) P2b 故事板数据：分段 kinds/时刻/依赖
{
  const o = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 3, { absolute: true, speed: 8, frame: 'WORLD' });
  o.actions.push(actionDefaults({ motion: 'DECELERATE', duration_sec: 10, decelerate_mps2: 2, has_target_speed: true, target_speed_mps: 0, frame: 'WORLD',
    trigger: circleTriggerDefaults({ center_x_m: 100, radius_m: 30 }) }));
  const sb = buildStoryboard(mkScene([o]), 10);
  const kinds = sb.rows[0].clips.map(c => c.kind).join(',');
  assert.equal(kinds, 'run,coast,run', 'kinds: ' + kinds);
  near(sb.rows[0].clips[1].start, 3, 0.05, 'coast start');
  near(sb.rows[0].clips[2].start, 7, 0.1, 'run1 start');
  assert.equal(sb.deps.length, 2, 'enter dep + same-row coast dep');
  assert.equal(sb.deps[0].fromObject, 0, 'dep from ego');
  assert.equal(sb.deps[0].toSeg, 1);
  assert.equal(sb.deps[1].fromKind, 'segment_done', 'same-row coast->run dep');
  assert.equal(sb.deps[1].fromObject, 1);
  console.log('[OK] 21 P2b 故事板数据');
}

// 22) P2b stop 条件生效于预览时长
{
  const o = mkObject(1, 40, 3.5, 'CONSTANT_VELOCITY', 3, { absolute: true, speed: 8, frame: 'WORLD' });
  o.actions.push(actionDefaults({ motion: 'DECELERATE', duration_sec: 10, decelerate_mps2: 2, has_target_speed: true, target_speed_mps: 0, frame: 'WORLD',
    trigger: circleTriggerDefaults({ center_x_m: 100, radius_m: 30 }) }));
  const scene = mkScene([o]);
  const full = M_sceneDuration(scene);
  scene.stop = { kind: 'time', after_object_id: 0, after_kind: 'line_done', after_delay_sec: 5, at_sec: 10 };
  const capped = M_sceneDuration(scene);
  assert.ok(capped < full, `stop caps duration: ${capped} < ${full}`);
  near(capped, 12, 0.01, 'time stop 10 + tail 2');
  const sb = buildStoryboard(scene, 10);
  assert.ok(sb.stop && Math.abs(sb.stop.t - 10) < 1e-6, 'storyboard stop t');
  console.log('[OK] 22 P2b stop 条件');
}

// 达到目标速度后仍需扣除自车位移，参照 virtual_scene_motion.cc 的 AdvanceLonSpeed。
for(const frame of ['VEHICLE','WORLD']){
  for(const [motion,target,expected] of [['ACCELERATE',12,48],['DECELERATE',8,32]]){
    const o=mkObject(1,40,0,'CRUISE',1,{absolute:true,speed:10,frame});
    o.actions.push(actionDefaults({motion,frame,duration_sec:10,accel_mps2:1,decelerate_mps2:1,has_target_speed:true,target_speed_mps:target}));
    const scene=mkScene([o]);
    near(simulateVirtualScene(scene,10,6).objects[0].x,expected,.01,frame+' '+motion+' 达速后纵距');
  }
}

// 23) 无段级触发器：故事板按动作拆条（显示层展开，调度器/位姿不变）
{
  const o = mkObject(1, 45, 3.6, 'ACCELERATE', 5.48, { absolute: true, speed: 16.6667 });
  o.actions[0].accel_mps2 = 1.2; o.actions[0].has_target_speed = true; o.actions[0].target_speed_mps = 70;
  o.actions.push(actionDefaults({ motion: 'CUT_IN', target_y_m: 1, duration_sec: 3 }));
  o.actions.push(actionDefaults({ motion: 'DECELERATE', decelerate_mps2: 1.5, duration_sec: 20 }));
  const sb = buildStoryboard(mkScene([o]), 16.6667);
  const runs = sb.rows[0].clips.filter(c => c.kind === 'run');
  assert.equal(runs.length, 3, '无触发三动作拆三条');
  assert.deepEqual(runs.map(c => c.index), [0, 1, 2]);
  near(runs[0].start, 0, 1e-9, 'seg0 start');
  near(runs[1].start, 5.48, 1e-9, 'seg1 start');
  near(runs[2].start, 8.48, 1e-9, 'seg2 start');
  near(runs[2].end, 28.48, 1e-9, 'seg2 end');
  assert.deepEqual(runs.map(c => c.motion), ['ACCELERATE', 'CUT_IN', 'DECELERATE']);
  assert.equal(sb.deps.length, 0, '无触发无依赖');
  const o2 = mkObject(2, 45, 3.6, 'CRUISE', 4, { absolute: true, speed: 12 });
  o2.actions.push(actionDefaults({ motion: 'DECELERATE', decelerate_mps2: 1.5, duration_sec: 6 }));
  o2.circle_trigger = circleTriggerDefaults({ center_x_m: 0, radius_m: 30 });
  const sb2 = buildStoryboard(mkScene([o2]), 16.6667);
  const runs2 = sb2.rows[0].clips.filter(c => c.kind === 'run');
  assert.equal(runs2.length, 2, '对象级触发+无段级触发拆两条');
  const enter = sb2.deps.find(d => d.fromKind === 'enter');
  assert.ok(enter && enter.toSeg === 0, 'enter 依赖挂首条');
  console.log('[OK] 23 无触发故事板按动作拆条');
}

// 24) 无段级触发器 + 晚触发越过视界：按 seg.end 截断，不越界撑大总时长
{
  // horizon = max(60, base + 120) = max(60, 20 + 120) = 140
  const o = mkObject(1, 45, 3.6, 'CRUISE', 4, { absolute: true, speed: 12 });
  o.actions.push(actionDefaults({ motion: 'CUT_IN', target_y_m: 0, duration_sec: 6 }));
  o.actions.push(actionDefaults({ motion: 'DECELERATE', decelerate_mps2: 1.5, duration_sec: 10 }));
  o.circle_trigger = circleTriggerDefaults({ condition: 'TIME', has_at_sec: true, at_sec: 135 });
  const sb = buildStoryboard(mkScene([o]), 10);
  const runs = sb.rows[0].clips.filter(c => c.kind === 'run');
  assert.equal(runs.length, 2, '越过 horizon(140) 仅展开前两段');
  near(runs[0].start, 135, 1e-6, 'seg0 start');
  near(runs[0].end, 139, 1e-6, 'seg0 end');
  near(runs[1].start, 139, 1e-6, 'seg1 start');
  near(runs[1].end, 140, 1e-6, 'seg1 clamped to horizon');
  near(sb.duration, 140, 1e-6, 'duration 不被截断动作撑大');
  console.log('[OK] 24 合并段展开按 seg.end 截断');
}

// 25) 跨目标 AFTER(segment_done)：源目标无段级触发器时也能按段触发目标 B
{
  const a = mkObject(1, 40, 3.5, 'CRUISE', 4, { absolute: true, speed: 8, frame: 'WORLD' });
  a.actions.push(actionDefaults({ motion: 'CRUISE', duration_sec: 6, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: 8, frame: 'WORLD' }));
  // 目标 B：段级 AFTER 等 A.segment_done[0] + 1s (= 5s)
  const b = mkObject(2, 60, -3.5, 'CONSTANT_VELOCITY', 2, { absolute: true, speed: 8, frame: 'WORLD' });
  b.actions.push(actionDefaults({
    motion: 'DECELERATE', duration_sec: 10, decelerate_mps2: 2, has_target_speed: true, target_speed_mps: 0, frame: 'WORLD',
    trigger: circleTriggerDefaults({ condition: 'AFTER', after_object_id: 1, after_kind: 'segment_done', after_segment: 0, after_delay_sec: 1 }),
  }));
  // 目标 C：对象级 AFTER 等 A.segment_done[0] + 0.5s (= 4.5s)
  const c = mkObject(3, 80, 0, 'CRUISE', 5, { absolute: true, speed: 8, frame: 'WORLD' });
  c.circle_trigger = circleTriggerDefaults({
    condition: 'AFTER', effect: 'SPAWN', after_object_id: 1, after_kind: 'segment_done', after_segment: 0, after_delay_sec: 0.5,
  });
  const scene = mkScene([a, b, c]);
  const sb = buildStoryboard(scene, 10);
  const bRun1 = sb.rows[1].clips.find(clip => clip.kind === 'run' && clip.index === 1);
  assert.ok(bRun1, 'B 段 1 应触发');
  near(bRun1.start, 5, 0.1, 'B 段 1 在 A.segment_done[0]+1s 触发');
  const cRun0 = sb.rows[2].clips.find(clip => clip.kind === 'run' && clip.index === 0);
  assert.ok(cRun0, 'C 应按对象级 segment_done[0] 生成');
  near(cRun0.start, 4.5, 0.1, 'C 在 A.segment_done[0]+0.5s 生成');
  near(simulateVirtualScene(scene, 10, 6).objects[1].speed, 6, 0.3, 'B 6s 已减速 1s');
  console.log('[OK] 25 跨目标 AFTER(segment_done) 对无触发源目标生效');
}

// 26) stopTimeSec 对无触发多动作目标按展开后段边界解析 segment_done / spawn
{
  const a = mkObject(1, 45, 3.6, 'CRUISE', 5, { absolute: true, speed: 12 });
  a.actions.push(actionDefaults({ motion: 'CUT_IN', target_y_m: 0, duration_sec: 3 }));
  a.actions.push(actionDefaults({ motion: 'CRUISE', duration_sec: 12 }));
  a.circle_trigger = circleTriggerDefaults({ condition: 'TIME', has_at_sec: true, at_sec: 2 });
  const sceneSeg = { ...mkScene([a]), stop: { kind: 'after', after_object_id: 1, after_kind: 'segment_done', after_delay_sec: 1, at_sec: 60 } };
  near(buildStoryboard(sceneSeg, 10).stop.t, 8, 1e-6, 'segment_done(2+5) + 1 = 8s');
  const sceneSpawn = { ...mkScene([a]), stop: { kind: 'after', after_object_id: 1, after_kind: 'spawn', after_delay_sec: 1, at_sec: 60 } };
  near(buildStoryboard(sceneSpawn, 10).stop.t, 3, 1e-6, 'spawn(2) + 1 = 3s');
  const sceneLine = { ...mkScene([a]), stop: { kind: 'after', after_object_id: 1, after_kind: 'line_done', after_delay_sec: 1, at_sec: 60 } };
  near(buildStoryboard(sceneLine, 10).stop.t, 23, 1e-6, 'line_done(2+20) + 1 = 23s');
  console.log('[OK] 26 stopTimeSec 无触发多动作按段边界解析');
}

console.log('PASS: trigger-preview.test.mjs 全部通过');
