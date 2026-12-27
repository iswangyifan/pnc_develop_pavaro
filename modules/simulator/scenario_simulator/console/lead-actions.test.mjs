import assert from 'node:assert/strict';
import { build } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { CaseManager, validateCase } from './case-manager.mjs';
import {
  normalizeLeadAction, validateLeadActions, leadActionCommand, storyboardEventTimes,
  resolveLeadActionAt, isLeadActionReady, buildLeadPreview, sampleLeadPreview,
  egoRearAxleLongitudinalGap, findLeadActionSceneEvent, findInvalidLeadActionDependencies,
  collectUntriggeredLeadActions,
} from './lead-actions.mjs';
import { resolveSceneEventTimes } from './scene-event-times.mjs';

const dir = await mkdtemp(join(tmpdir(), 'pnc-lead-actions-'));
try {
  const outfile = join(dir, 'library.mjs');
  await build({ entryPoints: [new URL('../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts', import.meta.url).pathname], bundle: true, format: 'esm', platform: 'node', outfile, logLevel: 'silent' });
  const lib = await import(pathToFileURL(outfile).href);
  const legacy = { at: 2, speed_kph: 0 };
  assert.deepEqual(normalizeLeadAction(legacy), { ...legacy, type: 'speed', trigger: 'time' });
  assert.deepEqual(leadActionCommand(legacy, { id: 99990 }), { type: 'SET_OBSTACLE_SPEED', id: 99990, value: 0 });
  assert.deepEqual(leadActionCommand({ at: 3, type: 'emergency_brake' }, { id: 99990 }), { type: 'SET_OBSTACLE_SPEED', id: 99990, value: 0, accel: 6 });
  assert.deepEqual(leadActionCommand({ at: 3, type: 'speed', speed_kph: 72, accel_mps2: 1.2 }, { id: 99990 }), { type: 'SET_OBSTACLE_SPEED', id: 99990, value: 20, accel: 1.2 });
  assert.equal(leadActionCommand({ at: 3, type: 'lane_change', direction: 'left' }, { id: 99990 }).direction, 1);
  assert.equal(leadActionCommand({ at: 3, type: 'lane_change', direction: 'right' }, { id: 99990 }).direction, -1);
  assert.doesNotThrow(() => validateLeadActions([legacy, { at: 4, speed_kph: 60 }], 10));
  assert.doesNotThrow(() => validateLeadActions([
    { type: 'emergency_brake', trigger: 'ego_gap', gap_op: 'lte', gap_m: 35 },
    { type: 'lane_change', trigger: 'after_object_event', object_id: 1, event_name: 'line_done', direction: 'right', delay_sec: 1 },
  ], 20));
  for (const action of [
    { at: 2, speed_kph: 50, unexpected: true },
    { at: 2, type: 'emergency_brake', accel_mps2: 2 },
    { at: 2, type: 'speed', speed_kph: 50, accel_mps2: 0.1 },
    { at: 2, type: 'lane_change', direction: 'up' },
    { trigger: 'ego_gap', gap_op: 'lt', gap_m: 30, speed_kph: 0 },
    { trigger: 'after_object_event', object_id: 1, speed_kph: 0 },
  ]) assert.throws(() => validateLeadActions([action], 10), /领航|目标事件|分段|间距/);
  assert.throws(() => validateLeadActions(Array.from({ length: 33 }, (_, i) => ({ at: i * 0.5 + 0.5, speed_kph: 50 })), 30), /32|无效/);

  const environment = {
    road: 'straight', road_length_m: 3000, lane_count: 3, lane_width_m: 3.75,
    ego_lane: 2, ego_s_m: 50, ego_speed_mps: 70 / 3.6, with_trailer: false,
    mass_ton: 40, control_mode: 't', lead_enabled: true, lead_gap_m: 100,
    lead_speed_mps: 70 / 3.6, platoon_speed_kph: 70, duration_sec: 20,
    initialization: 'cold_start', algorithm_profile: 'current_frozen', control: true,
    safety: true, safety_monitor: true, record_ebag: false,
  };
  const wrap = lead_actions => ({ schema_version: 1, id: 1, name: 'lead_schema', library_pbtxt: 'scenario { id:1 }', source_case_id: '', parameters_confirmed: true, notes: '', revision: 0, environment: { ...environment, lead_actions } });
  assert.deepEqual(validateCase(wrap([legacy])).environment.lead_actions, [legacy], '旧快照必须原样保留');
  assert.doesNotThrow(() => validateCase(wrap([{ at: 2, type: 'emergency_brake' }])));
  assert.doesNotThrow(() => validateCase(wrap([{ type: 'lane_change', trigger: 'ego_gap', direction: 'left', gap_op: 'gte', gap_m: 120, min_at: 1 }])));

  const gapAction = { type: 'emergency_brake', trigger: 'ego_gap', gap_op: 'lte', gap_m: 35, min_at: 2 };
  assert.equal(isLeadActionReady(gapAction, { elapsed_sec: 1.9, ego: { x: 0, y: 0 } }, { x: 30, y: 0 }), false);
  assert.equal(isLeadActionReady(gapAction, { elapsed_sec: 2, ego: { x: 0, y: 0 } }, { x: 30, y: 0 }), true);
  assert.equal(isLeadActionReady(gapAction, { elapsed_sec: 3, ego: { x: 0, y: 0 } }, { x: 36, y: 0 }), false);
  assert.equal(isLeadActionReady({ ...gapAction, gap_op: 'gte' }, { elapsed_sec: 3, ego: { x: 0, y: 0 } }, { x: 36, y: 0 }), true);

  const first = lib.actionDefaults({ name: '稳态', motion: 'CRUISE', duration_sec: 3, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: 10 });
  const second = lib.actionDefaults({ name: '汇入', motion: 'CUT_IN', duration_sec: 2, target_y_m: 0 });
  const rawScene = { id: 1, name: 'event_source', category: 'test', objects: [lib.objectDefaults({ id: 7, x_m: -18, y_m: 3.5, actions: [first, second] })] };
  const scene = lib.parseVirtualSceneLibraryPbTxt(lib.virtualSceneToPbTxt(rawScene)).scenarios[0];
  const storyboard = lib.buildStoryboard(scene, 70 / 3.6);
  const eventTimes = storyboardEventTimes(storyboard, scene);
  const after = { type: 'lane_change', trigger: 'after_object_event', object_id: 7, action_index: 0, direction: 'left', delay_sec: 0.5 };
  assert.equal(resolveLeadActionAt(after, eventTimes), 3.5);
  assert.equal(isLeadActionReady(after, { elapsed_sec: 3.49 }, { x: 100, y: 0 }, { mode: 'preview', eventTimes }), false);
  assert.equal(isLeadActionReady(after, { elapsed_sec: 3.5 }, { x: 100, y: 0 }, { mode: 'preview', eventTimes }), true);
  const runtimeEvent = { elapsed_sec: 3, object_id: 7, kind: 'segment_done', segment_index: 0 };
  assert.equal(isLeadActionReady(after, { elapsed_sec: 100, scene_event: [] }, { x: 100, y: 0 }, { mode: 'runtime', eventTimes }), false,
    '真实运行即使预估时刻已过，没有 scene_event 也绝不能触发');
  assert.equal(isLeadActionReady(after, { elapsed_sec: 3.49, scene_event: [runtimeEvent] }, { x: 100, y: 0 }, { mode: 'runtime' }), false);
  assert.equal(isLeadActionReady(after, { elapsed_sec: 3.5, scene_event: [runtimeEvent] }, { x: 100, y: 0 }, { mode: 'runtime' }), true);
  assert.deepEqual(findLeadActionSceneEvent(after, { scene_event: [runtimeEvent] }), runtimeEvent);
  assert.equal(isLeadActionReady(after, { elapsed_sec: 100, scene_event: [{ ...runtimeEvent, segment_index: 1 }] }, { x: 100, y: 0 }, { mode: 'runtime' }), false);
  const legacySegmentStart = { ...after, event_name: 'segment_start', action_index: 1, delay_sec: 0 };
  const interrupted = { ...runtimeEvent, kind: 'segment_interrupted' };
  assert.equal(findLeadActionSceneEvent(legacySegmentStart,{scene_event:[interrupted]}),interrupted);
  assert.equal(findLeadActionSceneEvent(after,{scene_event:[interrupted]}),undefined);
  const truncated = storyboardEventTimes({rows:[{objectId:7,clips:[{kind:'run',index:0,start:0,end:1,interrupted:true}]}]},scene);
  assert.equal(truncated['7:segment_done:0'],undefined);
  assert.equal(truncated['7:line_done:-1'],undefined);
  const waiting = storyboardEventTimes({rows:[{objectId:7,clips:[{kind:'run',index:0,start:0,end:3}]}]},scene);
  assert.equal(waiting['7:line_done:-1'],undefined);
  assert.equal(isLeadActionReady(legacySegmentStart, { elapsed_sec: 3, scene_event: [runtimeEvent] }, { x: 100, y: 0 }, { mode: 'runtime' }), true,
    '历史第二段开始应映射到第一段 segment_done');
  assert.equal(isLeadActionReady({ ...legacySegmentStart, action_index: 0 }, { elapsed_sec: 3, scene_event: [{ elapsed_sec: 1, object_id: 7, kind: 'fire', segment_index: -1 }] }, { x: 100, y: 0 }, { mode: 'runtime' }), true,
    '历史首段开始应映射到 fire');
  const pbtxt = lib.virtualSceneLibraryToPbTxt({ scenarios: [scene], active_scenario_id: 1, categories: ['test'] });
  assert.deepEqual(await resolveSceneEventTimes(pbtxt, 1, 70 / 3.6), eventTimes, 'Node 运行网关与前端故事板事件时刻一致');

  const previewEnv = { ...environment, lead_actions: [
    { at: 4, type: 'emergency_brake' },
    { at: 10, type: 'speed', speed_kph: 70, accel_mps2: 2 },
    { at: 12, type: 'lane_change', direction: 'left' },
    { at: 13.8, type: 'lane_change', direction: 'right' },
  ] };
  const preview = buildLeadPreview(previewEnv);
  const initialSpeed = previewEnv.lead_speed_mps;
  assert.ok(Math.abs(sampleLeadPreview(preview, 3.99).speed - initialSpeed) < 1e-9);
  assert.ok(sampleLeadPreview(preview, 4.05).speed < initialSpeed && sampleLeadPreview(preview, 4.05).speed > initialSpeed - 0.4, '急刹应渐进减速而非瞬间跳变');
  assert.ok(sampleLeadPreview(preview, 7.3).speed < 0.01, '6 m/s² 应急刹停车');
  assert.ok(sampleLeadPreview(preview, 10.1).speed > 0, '后续正速度可恢复起步');
  assert.ok(sampleLeadPreview(preview, 13.7).y > 1 && sampleLeadPreview(preview, 13.7).y < 3.75, '变道横向应平滑过渡');
  assert.ok(Math.abs(sampleLeadPreview(preview, 17.5).y) < 1e-6, '反向指令应支持中途折返');
  assert.ok(preview.sections.some(section => section.kind === 'emergency'));
  assert.ok(preview.sections.some(section => section.kind === 'lane_left'));
  assert.ok(preview.sections.some(section => section.kind === 'lane_right'));

  const rearGapAction = { type: 'emergency_brake', trigger: 'ego_gap', gap_op: 'lte', gap_m: 48, min_at: 0.5 };
  const runtimeEgo = { x: 2.5, y: 0, theta: 0 }, runtimeLeader = { x: 50, y: 0 };
  assert.equal(egoRearAxleLongitudinalGap(runtimeEgo, runtimeLeader, 2.5), 50);
  assert.equal(egoRearAxleLongitudinalGap({ x: 0, y: 0, theta: 0 }, runtimeLeader, 0), 50);
  assert.equal(isLeadActionReady(rearGapAction, { elapsed_sec: 2, ego: runtimeEgo }, runtimeLeader, { mode: 'runtime', rearAxleOffset: 2.5 }), false,
    '车中心 47.5 m 不得误触发，后轴纵距仍应为 50 m');

  const missingAfter = { type: 'speed', speed_kph: 0, trigger: 'after_object_event', object_id: 999, event_name: 'segment_done', action_index: 0 };
  const unresolvedEnv = { ...previewEnv, lead_actions: [missingAfter, { at: 2, speed_kph: 50 }] };
  assert.throws(() => buildLeadPreview(unresolvedEnv), /无法解析/);
  const tolerant = buildLeadPreview(unresolvedEnv, unresolvedEnv.lead_actions, {}, { allowUnresolved: true });
  assert.equal(tolerant.unresolved.length, 1);
  assert.equal(tolerant.unresolved[0].index, 0);
  assert.deepEqual(tolerant.fired.map(item => item.index), [1], '失效动作跳过，后续合法动作仍正常执行');
  const invalidDependencies = findInvalidLeadActionDependencies([missingAfter, { ...missingAfter, object_id: 7, action_index: 99 }], scene);
  assert.equal(invalidDependencies.length, 2);
  assert.match(invalidDependencies[0].reason, /目标 #999 不存在/);
  assert.match(invalidDependencies[1].reason, /动作段 \[99\] 不存在/);
  const libraryWithTarget = lib.virtualSceneLibraryToPbTxt({ scenarios: [scene], active_scenario_id: 1, categories: ['test'] });
  const missingTargetCase = wrap([missingAfter]);
  missingTargetCase.library_pbtxt = libraryWithTarget;
  assert.throws(() => validateCase(missingTargetCase), /目标 #999 不存在/);
  const missingSegmentCase = wrap([{ ...missingAfter, object_id: 7, action_index: 99 }]);
  missingSegmentCase.library_pbtxt = libraryWithTarget;
  assert.throws(() => validateCase(missingSegmentCase), /动作段 \[99\] 不存在/);
  const validEventCase = wrap([{ ...missingAfter, object_id: 7 }]);
  validEventCase.library_pbtxt = libraryWithTarget;
  assert.doesNotThrow(() => validateCase(validEventCase));

  const pending = collectUntriggeredLeadActions([after, rearGapAction], 0,
    { elapsed_sec: 10, ego: runtimeEgo, scene_event: [] }, runtimeLeader, { mode: 'runtime', rearAxleOffset: 2.5 });
  assert.equal(pending.length, 2);
  assert.match(pending[0].reason, /未收到目标 #7.*segment_done\[0\]/);
  assert.match(pending[1].reason, /自车后轴纵距未满足 <= 48 m/);
  const recorder = Object.create(CaseManager.prototype);
  const recorded = [];
  recorder.event = (job, type, detail) => recorded.push({ type, ...detail });
  const job = { scene_check: { commands: 0 } };
  recorder.recordUntriggeredLeadActions(job, [after], { elapsed_sec: 10, scene_event: [] }, null, { mode: 'runtime' });
  assert.equal(recorded[0].type, 'lead_action_untriggered');
  assert.match(recorded[0].reason, /未收到/);
  assert.equal(job.scene_check.untriggered_lead_actions.count, 1);
  assert.match(job.scene_check.untriggered_lead_actions.items[0].reason, /未收到/);
  console.log('PASS: 真实 scene_event 触发/延时/历史映射、后轴纵距、失效依赖容错与校验、未触发留证、加减速/折返预览');
} finally {
  await rm(dir, { recursive: true, force: true });
}
