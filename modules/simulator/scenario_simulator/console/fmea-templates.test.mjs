import assert from 'node:assert/strict';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { build } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import { validateCase } from './case-manager.mjs';
import { templateBlockState, TEMPLATE_BLOCKED_MESSAGE } from './run-blockers.mjs';
import { findInvalidLeadActionDependencies } from './lead-actions.mjs';

const dir = await mkdtemp(join(tmpdir(), 'pnc-fmea-templates-'));
try {
  await build({
    entryPoints: [
      new URL('./fmeaTemplates.ts', import.meta.url).pathname,
      new URL('./ObjectPanel.tsx', import.meta.url).pathname,
    ],
    bundle: true, format: 'esm', platform: 'node', outdir: dir, outExtension: { '.js': '.mjs' }, logLevel: 'silent',
    nodePaths: [new URL('../../../safety_guardian/tools/visualizer/web/node_modules', import.meta.url).pathname],
  });
  const templates = await import(pathToFileURL(join(dir, 'fmeaTemplates.mjs')).href);
  const { sceneWarnings } = await import(pathToFileURL(join(dir, 'ObjectPanel.mjs')).href);
  const library = await buildLibrary();

  async function buildLibrary() {
    const outfile = join(dir, 'library.mjs');
    await build({
      entryPoints: [new URL('../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts', import.meta.url).pathname],
      bundle: true, format: 'esm', platform: 'node', outfile, logLevel: 'silent',
    });
    return import(pathToFileURL(outfile).href);
  }

  const baseEnvironment = {
    road: 'straight', road_length_m: 3000, lane_count: 3, lane_width_m: 3.75,
    ego_lane: 2, ego_s_m: 50, ego_speed_mps: 60 / 3.6, with_trailer: false,
    mass_ton: 18, control_mode: 'k', lead_enabled: false, lead_actions: [],
    lead_gap_m: 100, lead_speed_mps: 60 / 3.6, platoon_speed_kph: 60,
    duration_sec: 20, initialization: 'cold_start', algorithm_profile: 'current_frozen',
    control: true, safety: true, safety_monitor: true, record_ebag: false,
  };
  const environment = patch => ({ ...baseEnvironment, ...patch });
  const custom = {
    platoon_follow: { ego_speed_kph: 72, lead_gap_m: 80, lead_speed_kph: 50, platoon_speed_kph: 65, lead_speed_change_enabled: true, lead_slow_at_sec: 6, lead_slow_speed_kph: 35, lead_recovery_at_sec: 12 },
    adjacent_cut_in: { ego_speed_kph: 65, lead_enabled: false, lead_gap_m: 90, target_distance_m: 55, target_speed_kph: 55, cut_in_start_sec: 6, cut_in_duration_sec: 2.8, post_cut_in_speed_kph: 65, direction: 'right' },
    lead_hard_brake: { lead_enabled: true, lead_gap_m: 150, target_distance_m: 70, target_speed_kph: 55, brake_start_sec: 4, brake_duration_sec: 5, brake_target_speed_kph: 10, deceleration_mps2: 3 },
    workzone_borrow: { ego_speed_kph: 45, passable_side: 'right_open', workzone_distance_m: 75, cone_count: 4, cone_spacing_m: 5, neighbor_vehicle_count: '2', neighbor_speed_kph: 50, lead_enabled: false, duration_sec: 30 },
    workzone_narrow_corridor: { ego_speed_kph: 25, corridor_start_m: 65, min_clear_width_m: 2.8, cones_per_side: 5, cone_spacing_m: 6, front_vehicle_enabled: true, front_vehicle_speed_kph: 30, lead_enabled: true, duration_sec: 30 },
    trailer_side_interaction: { ego_speed_kph: 65, interaction_mode: 'close_parallel', direction: 'right', target_longitudinal_m: 8, target_lateral_m: 3.9, target_speed_kph: 50, target_vehicle_type: 'car', lead_enabled: false, duration_sec: 22 },
    lead_cut_out: { target_distance_m: 55, target_speed_kph: 55, cut_out_start_sec: 4, cut_out_duration_sec: 2.5, direction: 'right', reveal_static_enabled: true, static_distance_m: 120 },
    static_obstacle: { ego_speed_kph: 50, obstacle_distance_m: 65, lateral_offset_m: 0.5, obstacle_type: 'barrier', obstacle_length_m: 3, obstacle_width_m: 0.5, obstacle_height_m: 1 },
    pedestrian_crossing: { ego_speed_kph: 40, pedestrian_distance_m: 60, start_side: 'right', crossing_start_sec: 4, crossing_duration_sec: 3 },
    ramp_merge: { merge_initial_distance_m: 440, merge_initial_speed_kph: 0, merge_start_sec: 50, merge_duration_sec: 18, merge_speed_kph: 30 },
    multi_vehicle_interaction: { front_distance_m: 100, front_speed_kph: 35, neighbor_distance_m: 55, neighbor_speed_kph: 45, cut_in_start_sec: 6, cut_in_duration_sec: 3, post_cut_in_speed_kph: 55, direction: 'right' },
    platoon_lead_lane_change: { ego_speed_kph: 80, gap_scenario: 'rear_closing', direction: 'right', lead_gap_m: 110, lead_speed_kph: 75, lane_change_at_sec: 6, platoon_speed_kph: 75, duration_sec: 28 },
    platoon_lane_change_merge: { ego_speed_kph: 75, direction: 'right', lane_change_at_sec: 4.5, merge_initial_longitudinal_m: -20, merge_initial_lateral_m: 3.75, merge_relative_speed_mps: 5, merge_start_sec: 5, duration_sec: 25 },
  };
  assert.equal(templates.FMEA_TEMPLATES.length, 13);
  assert.deepEqual(templates.FMEA_TEMPLATES.map(item => item.id), [
    'platoon_lead_lane_change', 'platoon_lane_change_merge', 'adjacent_cut_in', 'lead_hard_brake', 'workzone_borrow', 'workzone_narrow_corridor',
    'trailer_side_interaction', 'platoon_follow', 'ramp_merge', 'lead_cut_out',
    'static_obstacle', 'pedestrian_crossing', 'multi_vehicle_interaction',
  ]);
  assert.ok(templates.FMEA_TEMPLATES.every(item => item.fmeaTag.length > 0));
  assert.equal(templates.defaultTemplateParams('adjacent_cut_in').behavior_mode, 'cut_in', '历史参数必须默认走原切入行为');
  let generated = 0;
  for (const definition of templates.FMEA_TEMPLATES) {
    for (const [mode, params] of [['default', {}], ['custom', custom[definition.id]]]) {
      const result = templates.buildSceneFromTemplate(definition.id, params, {
        existingScenes: [{ id: 1 }, { id: 913 }], reservedSceneIds: [2, 914],
      });
      generated += 1;
      assert.ok(![1, 2, 913, 914].includes(result.scene.id), `${definition.id} ${mode}: scene id collision`);
      assert.equal(result.scene.category, definition.category);
      assert.ok(result.scene.name.endsWith(String(result.scene.id)));
      assert.ok(result.summary.length > 10);
      assert.deepEqual(sceneWarnings(result.scene.objects, environment(result.environmentPatch)), [], `${definition.id} ${mode}: scene warnings`);
      for (const object of result.scene.objects) {
        assert.ok(object.actions.length > 0);
        for (const action of object.actions) {
          assert.ok(Number.isFinite(action.duration_sec) && action.duration_sec > 0, `${definition.id}: action duration`);
          assert.ok(library.MOTION_TYPES.includes(action.motion));
          if (action.trigger) assert.ok(['TIME', 'AFTER', 'CIRCLE'].includes(action.trigger.condition));
        }
      }
      const pbtxt = library.virtualSceneLibraryToPbTxt({ scenarios: [result.scene], active_scenario_id: result.scene.id, categories: [result.scene.category] });
      const restored = library.parseVirtualSceneLibraryPbTxt(pbtxt).scenarios[0];
      assert.deepEqual(restored, result.scene, `${definition.id} ${mode}: pb.txt round trip`);
      const completeCase = validateCase({
        schema_version: 1, id: result.scene.id, name: result.scene.name, source_case_id: '',
        parameters_confirmed: true, notes: '模板单元测试', revision: 0,
        library_pbtxt: pbtxt, environment: environment(result.environmentPatch),
      });
      assert.equal(completeCase.environment.duration_sec, result.environmentPatch.duration_sec);
    }
  }
  assert.equal(generated, 26);
  console.log('[OK] 13 个模板默认/自定义参数生成、告警检查及 pb.txt 往返（26 组）');

  const blocked = templateBlockState({ templateId: 'static_obstacle' }, '速度超出范围');
  assert.equal(blocked.blocked, true);
  assert.equal(blocked.message, TEMPLATE_BLOCKED_MESSAGE);
  assert.equal(templateBlockState(undefined, '旧错误').blocked, false, '没有模板会话时不得误阻断');
  assert.equal(templateBlockState({ templateId: 'static_obstacle' }, '').blocked, false, '校验通过后必须解除阻断');
  const dependent = { type: 'speed', speed_kph: 0, trigger: 'after_object_event', object_id: 999, event_name: 'segment_done', action_index: 0 };
  assert.match(sceneWarnings([], environment({ lead_enabled: true, lead_actions: [dependent] })).join('；'), /领航动作 #1 引用的目标 #999 不存在/);
  assert.equal(findInvalidLeadActionDependencies([dependent], { objects: [] })[0].index, 0);
  console.log('[OK] P1-03 删除目标后的中文告警；P2-01 模板校验失败阻断与恢复');

  const plntcParams = {
    ego_speed_kph: 60, lead_enabled: true, lead_gap_m: 100, lead_speed_kph: 60,
    target_distance_m: 45, target_speed_kph: 50, cut_in_start_sec: 5,
    cut_in_duration_sec: 3.4, post_cut_in_speed_kph: 60, direction: 'left',
    initial_lateral_offset_m: 3.4, lane_count: 3, lane_width_m: 3.75,
    ego_lane: 2, duration_sec: 20, platoon_speed_kph: 60,
  };
  const plntc = templates.buildSceneFromTemplate('adjacent_cut_in', plntcParams, { sceneId: 913, name: 'PLNTC_09_011_02_cut_in' });
  const target = plntc.scene.objects[0];
  assert.equal(plntc.scene.id, 913);
  assert.equal(target.x_m, 45);
  assert.equal(target.y_m, 3.4);
  assert.equal(target.length, 4.5);
  assert.equal(target.width, 1.8);
  assert.equal(target.fusion_state, 5);
  assert.deepEqual(target.actions.map(action => action.name), ['稳态行驶', '切入自车道', '加速稳定']);
  assert.equal(target.actions[0].motion, 'CRUISE');
  assert.equal(target.actions[0].duration_sec, 5);
  assert.ok(Math.abs(target.actions[0].absolute_mps - 50 / 3.6) < 1e-9);
  assert.equal(target.actions[1].motion, 'CUT_IN');
  assert.equal(target.actions[1].duration_sec, 3.4);
  assert.equal(target.actions[1].target_y_m, 0);
  assert.equal(target.actions[2].motion, 'ACCELERATE');
  assert.equal(target.actions[2].accel_mps2, 1);
  assert.equal(target.actions[2].target_speed_mps, 60 / 3.6);
  assert.equal(target.actions[2].trigger.after_segment, 1);
  assert.equal(plntc.environmentPatch.lead_enabled, true);
  assert.equal(plntc.environmentPatch.lead_gap_m, 100);
  assert.equal(plntc.environmentPatch.lead_speed_mps, 60 / 3.6);
  assert.equal(plntc.environmentPatch.platoon_speed_kph, 60);
  assert.equal(plntc.environmentPatch.with_trailer, true);
  assert.equal(plntc.environmentPatch.mass_ton, 40);
  assert.equal(plntc.environmentPatch.control_mode, 't');
  assert.deepEqual(sceneWarnings(plntc.scene.objects, environment(plntc.environmentPatch)), []);
  const centered = templates.buildSceneFromTemplate('adjacent_cut_in', {}, {}).scene.objects[0];
  assert.equal(centered.y_m, 3.75, '通用邻道车默认位于车道中心');
  const right = templates.buildSceneFromTemplate('adjacent_cut_in', { direction: 'right' }, {}).scene.objects[0];
  assert.equal(right.y_m, -3.75);
  console.log('[OK] PLNTC-09-011-02 / #913 坐标、领航、切入事件链及零告警；邻道中心对齐');

  const keepLane = templates.buildSceneFromTemplate('adjacent_cut_in', { behavior_mode: 'keep_lane', lead_enabled: false }, { sceneId: 914 });
  assert.equal(keepLane.scene.id, 914);
  assert.deepEqual(keepLane.scene.objects[0].actions.map(action => action.name), ['邻道保持']);
  assert.equal(keepLane.scene.objects[0].actions[0].motion, 'CRUISE');
  assert.equal(keepLane.scene.objects[0].actions[0].duration_sec, 20);
  assert.equal(keepLane.scene.objects[0].y_m, 3.75);
  assert.deepEqual(sceneWarnings(keepLane.scene.objects, environment(keepLane.environmentPatch)), [], '#914 邻道保持零告警');
  const driftAway = templates.buildSceneFromTemplate('adjacent_cut_in', { behavior_mode: 'drift_away' }, {});
  assert.deepEqual(driftAway.scene.objects[0].actions.map(action => action.name), ['稳态行驶', '向外驶离', '邻道保持']);
  assert.equal(driftAway.scene.objects[0].actions[1].motion, 'CUT_OUT');
  assert.equal(driftAway.scene.objects[0].actions[1].duration_sec, 3.4);
  assert.ok(Math.abs(driftAway.scene.objects[0].actions[1].target_y_m - 9.375) < 1e-9);
  assert.deepEqual(sceneWarnings(driftAway.scene.objects, environment(driftAway.environmentPatch)), []);
  console.log('[OK] S03 / #913 切入、#914 邻道保持、向外驶离三态事件链');

  function assertNoInitialOverlap(objects, label) {
    for (let i = 0; i < objects.length; ++i) {
      for (let j = 0; j < i; ++j) {
        const a = objects[i], b = objects[j];
        assert.ok(Math.abs(a.x_m - b.x_m) >= (a.length + b.length) / 2 || Math.abs(a.y_m - b.y_m) >= (a.width + b.width) / 2,
          `${label}: #${a.id} 与 #${b.id} 初始包围框重叠`);
      }
    }
  }
  function assertCone(cone, label) {
    assert.equal(cone.type, 3, `${label}: BARRIER`);
    assert.equal(cone.sub_type, 11, `${label}: ST_TRAFFIC_CONE`);
    assert.equal(cone.length, 0.6);
    assert.equal(cone.width, 0.6);
    assert.equal(cone.height, 0.8);
    assert.equal(cone.actions[0].motion, 'STATIC_WORLD');
  }
  for (const side of ['left_open', 'right_open', 'both_blocked']) {
    const result = templates.buildSceneFromTemplate('workzone_borrow', {
      passable_side: side, workzone_distance_m: 25, cone_count: 4, cone_spacing_m: 2,
      neighbor_vehicle_count: '2', lead_enabled: false,
    }, {});
    const cones = result.scene.objects.filter(object => object.type === 3);
    const neighbors = result.scene.objects.filter(object => object.type === 1);
    assert.equal(cones.length, side === 'both_blocked' ? 12 : 4, `${side}: 锥桶排数`);
    cones.forEach(cone => assertCone(cone, side));
    assert.deepEqual(neighbors.map(object => object.x_m), [40, 80]);
    assert.ok(neighbors.every(object => object.y_m === (side === 'right_open' ? -3.75 : 3.75)));
    assert.deepEqual(cones.filter(cone => cone.y_m === 0).map(cone => cone.x_m), [25, 27, 29, 31]);
    assertNoInitialOverlap(result.scene.objects, side);
    assert.deepEqual(sceneWarnings(result.scene.objects, environment(result.environmentPatch)), [], `${side}: 零告警`);
  }
  console.log('[OK] S06/S08 左借道、右借道、双侧封堵的锥桶坐标、邻道车及零重叠');

  for (const width of [3.4, 3.0, 2.8]) {
    const result = templates.buildSceneFromTemplate('workzone_narrow_corridor', {
      min_clear_width_m: width, front_vehicle_enabled: false,
    }, {});
    const cones = result.scene.objects;
    assert.equal(cones.length, 8);
    cones.forEach(cone => assertCone(cone, `净宽 ${width}`));
    const clearWidths = [];
    for (let i = 0; i < 4; ++i) {
      const left = cones[i * 2], right = cones[i * 2 + 1];
      assert.equal(left.x_m, 50 + i * 8);
      assert.equal(right.x_m, left.x_m);
      assert.ok(Math.abs(left.y_m + right.y_m) < 1e-9, `净宽 ${width}: 左右对称`);
      clearWidths.push(Math.abs(left.y_m - right.y_m) - 0.6);
    }
    assert.ok(Math.abs(clearWidths[0] - (width + 0.8)) < 1e-9);
    assert.ok(Math.abs(clearWidths[3] - width) < 1e-9, `净宽 ${width}: 末端实测净宽`);
    assert.ok(clearWidths.every((value, index) => index === 0 || value < clearWidths[index - 1]), '通道应逐对收窄');
    assertNoInitialOverlap(cones, `净宽 ${width}`);
    assert.deepEqual(sceneWarnings(cones, environment(result.environmentPatch)), []);
  }
  const corridorFront = templates.buildSceneFromTemplate('workzone_narrow_corridor', {}, {}).scene.objects.at(-1);
  assert.equal(corridorFront.type, 1);
  assert.equal(corridorFront.x_m, 89);
  assert.equal(corridorFront.actions[0].frame, 'WORLD');
  console.log('[OK] S07 3.4 / 3.0 / 2.8 m 净宽、逐对对称收窄及出口前车');

  const sideInteraction = templates.buildSceneFromTemplate('trailer_side_interaction', {}, {});
  const sideTarget = sideInteraction.scene.objects[0];
  const sideAction = sideTarget.actions[0];
  const driftAngle = 4 * Math.PI / 180;
  const driftTravel = 55 / 3.6 * 20;
  assert.equal(sideInteraction.environmentPatch.with_trailer, true);
  assert.equal(sideInteraction.environmentPatch.mass_ton, 49);
  assert.equal(sideInteraction.environmentPatch.control_mode, 't');
  assert.equal(sideTarget.sub_type, 5);
  assert.equal(sideTarget.length, 12);
  assert.equal(sideTarget.width, 2.55);
  assert.equal(sideTarget.height, 3.8);
  assert.equal(sideTarget.x_m, -4);
  assert.equal(sideTarget.y_m, 3.6);
  assert.ok(Math.abs(sideTarget.heading_offset_rad - driftAngle) < 1e-12);
  assert.equal(sideAction.motion, 'MOVE_TO');
  assert.equal(sideAction.frame, 'WORLD');
  assert.ok(Math.abs((sideAction.target_x_m - sideTarget.x_m) - driftTravel * Math.cos(driftAngle)) < 1e-9);
  assert.ok(Math.abs((sideAction.target_y_m - sideTarget.y_m) - driftTravel * Math.sin(driftAngle)) < 1e-9);
  assert.ok(Math.abs(Math.atan2(sideAction.target_y_m - sideTarget.y_m, sideAction.target_x_m - sideTarget.x_m) - driftAngle) < 1e-12);
  const driftEnd = library.simulateVirtualScene(sideInteraction.scene, sideInteraction.environmentPatch.ego_speed_mps, 20).objects[0];
  assert.ok(Math.abs(driftEnd.y - sideAction.target_y_m) < 1e-9);
  assert.ok(Math.abs(driftEnd.heading - driftAngle) < 1e-12);
  assert.ok(Math.abs(driftEnd.speed - 55 / 3.6) < 1e-9);
  const closeParallel = templates.buildSceneFromTemplate('trailer_side_interaction', {
    interaction_mode: 'close_parallel', direction: 'right', target_vehicle_type: 'car',
  }, {});
  assert.equal(closeParallel.scene.objects[0].heading_offset_rad, 0);
  assert.equal(closeParallel.scene.objects[0].sub_type, 1);
  assert.equal(closeParallel.scene.objects[0].actions[0].motion, 'CRUISE');
  assert.equal(closeParallel.scene.objects[0].y_m, -3.6);
  console.log('[OK] S10 49 t 带挂、货运挂车尺寸、4° 航向/位移一致性与贴近并行');

  const platoon = templates.buildSceneFromTemplate('platoon_follow', {}, {});
  assert.deepEqual(platoon.environmentPatch.lead_actions, [], '未启用调速时不得自动生成恢复动作');
  const ramp = templates.buildSceneFromTemplate('ramp_merge', {}, {});
  assert.ok(Object.values(ramp.environmentPatch).every(value => typeof value !== 'number' || Number.isFinite(value)), '匝道环境不得包含 NaN');
  const rampStart = library.simulateVirtualScene(ramp.scene, ramp.environmentPatch.ego_speed_mps, 54).objects[0];
  const rampEnd = library.simulateVirtualScene(ramp.scene, ramp.environmentPatch.ego_speed_mps, 72).objects[0];
  assert.ok(Math.abs(rampStart.x) < 1e-6 && Math.abs(rampStart.y + 10.3923045) < 1e-6, '匝道汇入起点与自车/OSM 对齐');
  assert.ok(Math.abs(rampEnd.x) < 1e-6 && Math.abs(rampEnd.y) < 1e-6, '匝道汇入终点与自车/OSM 对齐');
  const pedestrian = templates.buildSceneFromTemplate('pedestrian_crossing', {}, {});
  const pedestrianMid = library.simulateVirtualScene(pedestrian.scene, pedestrian.environmentPatch.ego_speed_mps, 6.25).objects[0];
  assert.ok(Math.abs(pedestrianMid.x - (80 - 40 / 3.6 * 6.25)) < 0.06, '行人世界纵向位置固定');
  assert.ok(Math.abs(pedestrianMid.y) < 0.08, '行人横穿中点到达自车道中心');
  const reveal = templates.buildSceneFromTemplate('lead_cut_out', { reveal_static_enabled: true }, {});
  assert.equal(library.simulateVirtualScene(reveal.scene, reveal.environmentPatch.ego_speed_mps, 7.9).objects[1].alive, false);
  assert.equal(library.simulateVirtualScene(reveal.scene, reveal.environmentPatch.ego_speed_mps, 8.2).objects[1].alive, true);
  const slower = templates.buildSceneFromTemplate('adjacent_cut_in', { post_cut_in_speed_kph: 40 }, {}).scene.objects[0].actions[2];
  assert.equal(slower.motion, 'BRAKE');
  assert.equal(slower.target_speed_mps, 40 / 3.6);
  console.log('[OK] 领航调速开关、匝道 OSM 运动、行人世界坐标、静止车生成与切入后减速');

  const s04Defaults = templates.buildSceneFromTemplate('platoon_lead_lane_change', {}, {});
  assert.deepEqual(s04Defaults.scene.objects.map(object => [object.x_m, object.y_m]), [[45, 3.75], [-35, 3.75]]);
  assert.deepEqual(s04Defaults.environmentPatch.lead_actions, [{ at: 5, type: 'lane_change', trigger: 'time', direction: 'left' }]);
  const s04Open = templates.buildSceneFromTemplate('platoon_lead_lane_change', { gap_scenario: 'insufficient_then_open' }, {});
  assert.deepEqual(s04Open.scene.objects.map(object => object.x_m), [30, -12]);
  assert.deepEqual(s04Open.scene.objects[1].actions.map(action => action.name), ['间隙不足时保持', '后车减速开放间隙', '间隙恢复后保持']);
  assert.equal(s04Open.scene.objects[1].actions[1].motion, 'BRAKE');
  assert.equal(s04Open.scene.objects[1].actions[1].target_speed_mps, (70 - 36) / 3.6);
  const s04Closing = templates.buildSceneFromTemplate('platoon_lead_lane_change', { gap_scenario: 'rear_closing', ego_speed_kph: 80 }, {});
  assert.equal(s04Closing.scene.objects[1].x_m, -25);
  assert.ok(Math.abs(s04Closing.scene.objects[1].actions[0].absolute_mps - (80 / 3.6 + 6)) < 1e-9, '后车必须保持 +6 m/s 相对接近');
  const s04Cancel = templates.buildSceneFromTemplate('platoon_lead_lane_change', { gap_scenario: 'cancel_and_recover', direction: 'right' }, {});
  assert.deepEqual(s04Cancel.environmentPatch.lead_actions.map(action => [action.at, action.direction]), [[5, 'right'], [6.8, 'left'], [11, 'right']]);
  for (const mode of ['sufficient', 'insufficient_then_open', 'rear_closing', 'cancel_and_recover']) {
    const result = templates.buildSceneFromTemplate('platoon_lead_lane_change', { gap_scenario: mode }, {});
    assert.deepEqual(sceneWarnings(result.scene.objects, environment(result.environmentPatch)), [], `S04 ${mode} 零告警`);
  }
  console.log('[OK] S04 四种间隙模式、+6 m/s 接近、1.8 s 折返及 6 s 后再换道');

  const s05 = templates.buildSceneFromTemplate('platoon_lane_change_merge', {}, {});
  const merge = s05.scene.objects[0];
  assert.equal(s05.scene.objects.length, 1);
  assert.equal(merge.x_m, -18);
  assert.equal(merge.y_m, 3.5);
  assert.deepEqual(merge.actions.map(action => action.name), ['侧后方接近', '汇入自车车道', '汇入后保持']);
  assert.deepEqual(merge.actions.map(action => action.duration_sec), [4, 3.5, 14.5]);
  assert.ok(Math.abs(merge.actions[0].absolute_mps - (70 / 3.6 + 4)) < 1e-9);
  assert.equal(merge.actions[1].motion, 'CUT_IN');
  assert.equal(merge.actions[1].target_y_m, 0);
  assert.deepEqual(s05.environmentPatch.lead_actions, [{ at: 4, type: 'lane_change', trigger: 'time', direction: 'left' }]);
  const s05Right = templates.buildSceneFromTemplate('platoon_lane_change_merge', { direction: 'right', merge_initial_lateral_m: 3.75 }, {});
  assert.equal(s05Right.scene.objects[0].y_m, -3.75);
  assert.deepEqual(sceneWarnings(s05Right.scene.objects, environment(s05Right.environmentPatch)), []);
  console.log('[OK] S05 侧后车位置/相对速度/汇入事件链与领航换道联动');

  const allocated = templates.buildSceneFromTemplate('static_obstacle', {}, { existingScenes: [{ id: 1 }], reservedSceneIds: [2, 3] });
  assert.equal(allocated.scene.id, 4);
  const replaced = templates.buildSceneFromTemplate('static_obstacle', { obstacle_distance_m: 90 }, {
    existingScenes: [{ id: 4 }], reservedSceneIds: [4], replaceSceneId: 4,
  });
  assert.equal(replaced.scene.id, 4);
  assert.equal(replaced.scene.objects[0].x_m, 90);
  assert.throws(() => templates.buildSceneFromTemplate('static_obstacle', {}, { sceneId: 2, reservedSceneIds: [2] }), /已存在/);
  assert.throws(() => templates.buildSceneFromTemplate('missing', {}), /未知/);
  assert.throws(() => templates.buildSceneFromTemplate('static_obstacle', { ego_speed_kph: Number.NaN }), /有限数值/);
  assert.throws(() => templates.buildSceneFromTemplate('static_obstacle', { ego_speed_kph: 120 }), /应在/);
  assert.throws(() => templates.buildSceneFromTemplate('static_obstacle', { unsupported: 1 }), /不支持参数/);
  assert.throws(() => templates.buildSceneFromTemplate('adjacent_cut_in', { cut_in_start_sec: 19, cut_in_duration_sec: 3.4 }), /预留/);
  assert.throws(() => templates.buildSceneFromTemplate('adjacent_cut_in', { direction: 'right', ego_lane: 1 }), /右侧没有/);
  assert.throws(() => templates.buildSceneFromTemplate('static_obstacle', { lateral_offset_m: 1.5, obstacle_width_m: 1.8 }), /超出自车车道/);
  assert.throws(() => templates.buildSceneFromTemplate('pedestrian_crossing', { crossing_start_sec: 19, crossing_duration_sec: 2 }), /超出运行时长/);
  assert.throws(() => templates.buildSceneFromTemplate('ramp_merge', { merge_speed_kph: 60 }), /汇入结束点/);
  assert.throws(() => templates.buildSceneFromTemplate('workzone_borrow', { cone_count: 3.5 }), /必须是整数/);
  assert.throws(() => templates.buildSceneFromTemplate('workzone_borrow', { passable_side: 'both_blocked', ego_lane: 1 }), /左右均有邻车道/);
  assert.throws(() => templates.buildSceneFromTemplate('workzone_narrow_corridor', { cones_per_side: 4.5 }), /必须是整数/);
  assert.throws(() => templates.buildSceneFromTemplate('trailer_side_interaction', { target_lateral_m: 6 }), /超出道路范围/);
  assert.match(templates.validateTemplateParams('platoon_follow', { lead_speed_change_enabled: true, lead_slow_at_sec: 10, lead_recovery_at_sec: 10 }).join(''), /至少 0.5 s/);
  console.log('[OK] 场景 ID 分配/更新、未知模板、非法数值/选项、时间与几何约束防御');

  console.log(`PASS: ${generated} 组模板生成 + S03/S04/S05/S06/S07/S08/S10 专项 + #913/#914 + ID/序列化/非法参数防御全部通过。`);
} finally {
  await rm(dir, { recursive: true, force: true });
}
