import assert from 'node:assert/strict';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { build } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import { validateCase } from './case-manager.mjs';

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
    lead_cut_out: { target_distance_m: 55, target_speed_kph: 55, cut_out_start_sec: 4, cut_out_duration_sec: 2.5, direction: 'right', reveal_static_enabled: true, static_distance_m: 120 },
    static_obstacle: { ego_speed_kph: 50, obstacle_distance_m: 65, lateral_offset_m: 0.5, obstacle_type: 'barrier', obstacle_length_m: 3, obstacle_width_m: 0.5, obstacle_height_m: 1 },
    pedestrian_crossing: { ego_speed_kph: 40, pedestrian_distance_m: 60, start_side: 'right', crossing_start_sec: 4, crossing_duration_sec: 3 },
    ramp_merge: { merge_initial_distance_m: 440, merge_initial_speed_kph: 0, merge_start_sec: 50, merge_duration_sec: 18, merge_speed_kph: 30 },
    multi_vehicle_interaction: { front_distance_m: 100, front_speed_kph: 35, neighbor_distance_m: 55, neighbor_speed_kph: 45, cut_in_start_sec: 6, cut_in_duration_sec: 3, post_cut_in_speed_kph: 55, direction: 'right' },
  };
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
  assert.equal(generated, 16);
  console.log('[OK] 8 个模板默认/自定义参数生成、告警检查及 pb.txt 往返（16 组）');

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
  assert.match(templates.validateTemplateParams('platoon_follow', { lead_speed_change_enabled: true, lead_slow_at_sec: 10, lead_recovery_at_sec: 10 }).join(''), /至少 0.5 s/);
  console.log('[OK] 场景 ID 分配/更新、未知模板、非法数值/选项、时间与几何约束防御');

  console.log(`PASS: ${generated} 组模板生成 + #913 专项 + ID/序列化/非法参数防御全部通过。`);
} finally {
  await rm(dir, { recursive: true, force: true });
}
