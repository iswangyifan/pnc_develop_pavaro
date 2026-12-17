// 未来轨迹、事件旗标、同步快照与规控时空双图纯单元测试。
// 运行：node future-trajectory.test.mjs
import assert from 'node:assert/strict';
import { build } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
import {
  sampleGroundFuture,
  extractTrajectoryMilestones,
  sampleSyncSnapshot,
  buildSpatioTemporalSeries,
} from './future-trajectory.mjs';

const suffix = `${process.pid}-${Date.now()}`;
const libraryOut = join(tmpdir(), `virtualSceneLibrary-future-${suffix}.mjs`);
const templateOut = join(tmpdir(), `fmeaTemplates-future-${suffix}.mjs`);
const root = new URL('.', import.meta.url);
await build({
  entryPoints: [new URL('../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts', root).pathname],
  bundle: true, format: 'esm', platform: 'node', outfile: libraryOut, logLevel: 'silent',
});
await build({
  entryPoints: [new URL('./fmeaTemplates.ts', root).pathname],
  bundle: true, format: 'esm', platform: 'node', outfile: templateOut, logLevel: 'silent',
});
const library = await import(pathToFileURL(libraryOut).href);
const templates = await import(pathToFileURL(templateOut).href);
const deps = {
  simulateVirtualScene: library.simulateVirtualScene,
  buildStoryboard: library.buildStoryboard,
  objectActions: library.objectActions,
};
const near = (actual, expected, tolerance, message) => assert.ok(Math.abs(actual - expected) <= tolerance, `${message}: ${actual} !~ ${expected}`);
const monotonic = values => values.every((value, index) => index === 0 || value >= values[index - 1] - 1e-7);

const plntcParams = {
  ego_speed_kph: 60, lead_enabled: true, lead_gap_m: 100, lead_speed_kph: 60,
  target_distance_m: 45, target_speed_kph: 50, cut_in_start_sec: 5,
  cut_in_duration_sec: 3.4, post_cut_in_speed_kph: 60, direction: 'left',
  initial_lateral_offset_m: 3.4, lane_count: 3, lane_width_m: 3.75,
  ego_lane: 2, duration_sec: 20, platoon_speed_kph: 60,
};
const scene913 = templates.buildSceneFromTemplate('adjacent_cut_in', plntcParams, {
  sceneId: 913, name: 'PLNTC_09_011_02_cut_in',
}).scene;
const ego913 = 60 / 3.6;

// 1) 地面前进视角：自车与慢车的世界纵坐标均向前，相对纵距则持续缩小。
{
  const result = sampleGroundFuture(scene913, ego913, 0, 9, 20, deps);
  assert.equal(result.span, 9);
  assert.ok(result.egoPath.length >= 37, '0.25 s 左右采样');
  assert.ok(monotonic(result.egoPath.map(point => point.x)), '自车地面轨迹单调向前');
  near(result.egoPath.at(-1).x, 150, 1e-6, '9 秒自车前进距离');
  const track = result.tracks.find(item => item.id === 1);
  assert.ok(monotonic(track.points.map(point => point.worldX)), '慢车地面轨迹同样单调向前');
  assert.ok(track.points.at(-1).relX < track.points[0].relX, '慢车相对自车后退');
  assert.ok(track.points.at(-1).worldX > track.points[0].worldX, '慢车不是向世界后方行驶');
  assert.ok(track.points.every(point => Number.isFinite(point.heading) && Number.isFinite(point.speed)));
  console.log('[OK] 1 地面前进轨迹单调性与慢车世界运动方向');
}

// 2) #913 关键节点：切入起止与实际加速结束，纵距与验收原型一致。
{
  const milestones = extractTrajectoryMilestones(scene913, ego913, 0, 12, 20, 1, deps);
  const cutStart = milestones.find(item => item.label.includes('开始切入'));
  const cutEnd = milestones.find(item => item.label.includes('切入完成'));
  const accelEnd = milestones.find(item => item.label.includes('加速结束'));
  assert.ok(cutStart && cutEnd && accelEnd, milestones.map(item => item.label).join(' / '));
  near(cutStart.t, 5, 1e-6, '开始切入时刻');
  near(cutStart.gapM, 31.111111, 0.02, '开始切入纵距');
  near(cutEnd.t, 8.4, 1e-6, '切入完成时刻');
  near(cutEnd.gapM, 21.666667, 0.02, '切入完成纵距');
  near(accelEnd.t, 11.2, 0.06, '实际加速结束时刻');
  near(accelEnd.gapM, 17.8, 0.2, '同速稳定纵距');
  assert.ok(milestones.length <= 4);
  assert.deepEqual(milestones.map(item => item.tier), milestones.map((_, index) => index % 2), '旗标错层');
  assert.ok(milestones.every(item => Number.isFinite(item.worldX) && Number.isFinite(item.egoWorldX)));
  console.log('[OK] 2 #913 5.0s/8.4s/11.2s 节点、纵距与错层');
}

// 3) 悬停同步快照：ground 与 ego 仅改变展示坐标，相对纵距/横向真值不变。
{
  const ground = sampleSyncSnapshot(scene913, ego913, 6.7, 2, 'ground', 1, deps);
  const ego = sampleSyncSnapshot(scene913, ego913, 6.7, 2, 'ego', 1, deps);
  near(ground.ego.x, ego913 * 4.7, 1e-6, 'ground 自车位置');
  near(ego.ego.x, 0, 1e-9, 'ego 自车固定');
  near(ground.selected.x - ego.selected.x, ground.ego.x, 1e-6, '两视角目标展示坐标差');
  near(ground.selected.gapM, ego.selected.gapM, 1e-9, '纵距真值不随视角改变');
  near(ground.selected.yM, ego.selected.yM, 1e-9, '横向真值不随视角改变');
  assert.equal(ground.selected.phase, '切入中');
  assert.ok(Number.isFinite(ground.selected.relSpeedMps));
  console.log('[OK] 3 任意时刻同步位姿、双视角换算与阶段读数');
}

// 4) 时空双图：全程采样、切入窗口、最小间距和车道参考范围。
{
  const series = buildSpatioTemporalSeries(scene913, ego913, 20, 1, 3.75, deps);
  assert.equal(series.targetId, 1);
  assert.equal(series.samples[0].t, 0);
  assert.equal(series.samples.at(-1).t, 20);
  assert.ok(series.samples.length <= 82 && series.samples.length >= 75, '约 80 个均匀采样点');
  assert.deepEqual(series.cutWindows.map(window => window.motion), ['CUT_IN']);
  near(series.cutWindows[0].start, 5, 1e-6, '切入窗口开始');
  near(series.cutWindows[0].end, 8.4, 1e-6, '切入窗口结束');
  near(series.minGap.gapM, 17.8, 0.2, '最小稳定纵距');
  near(series.minGap.t, 11.2, 0.2, '最小纵距时刻');
  assert.equal(series.laneHalfWidth, 1.875);
  assert.ok(series.gapRange[0] < series.minGap.gapM && series.gapRange[1] > 45);
  assert.ok(series.yRange[0] <= -1.875 && series.yRange[1] >= 3.4);
  assert.ok(series.samples.every(sample => Object.values(sample).every(value => typeof value !== 'number' || Number.isFinite(value))), '无 NaN');
  console.log('[OK] 4 规控时空双图采样、窗口、最小间距与范围');
}

// 5) 快车超车切入：世界速度和相对速度方向均正确。
{
  const fastObject = library.objectDefaults({
    id: 8, x_m: 20, y_m: 3.75,
    actions: [
      library.actionDefaults({ motion: 'CRUISE', duration_sec: 2, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: 80 / 3.6 }),
      library.actionDefaults({ motion: 'CUT_IN', duration_sec: 2, target_y_m: 0, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: 80 / 3.6 }),
    ],
  });
  const fastScene = { id: 5, name: 'fast_cut_in', category: 'test', objects: [fastObject] };
  const future = sampleGroundFuture(fastScene, ego913, 0, 4, 4, deps);
  const track = future.tracks[0];
  assert.ok(track.points.at(-1).relX > track.points[0].relX, '快车相对自车向前');
  assert.ok(monotonic(track.points.map(point => point.worldX)), '快车地面轨迹向前');
  const sync = sampleSyncSnapshot(fastScene, ego913, 1, 0, 'ground', 8, deps);
  assert.ok(sync.selected.relSpeedMps > 5, '快车相对速度为正');
  const series = buildSpatioTemporalSeries(fastScene, ego913, 4, 8, 3.75, deps);
  assert.equal(series.cutWindows[0].motion, 'CUT_IN');
  assert.ok(series.samples.at(-1).gapM > series.samples[0].gapM);
  console.log('[OK] 5 快车超车切入的正相对速度与世界轨迹');
}

// 6) 空目标、零车速、零时长与缺省车道宽均安全退化。
{
  const empty = { id: 0, name: 'empty', category: 'test', objects: [] };
  assert.deepEqual(sampleGroundFuture(empty, 0, 0, 9, 0, deps), { span: 0, egoPath: [], tracks: [] });
  assert.deepEqual(extractTrajectoryMilestones(empty, 0, 0, 9, 0, null, deps), []);
  assert.equal(sampleSyncSnapshot(empty, 0, 0, 0, 'ground', null, deps).selected, null);
  const emptySeries = buildSpatioTemporalSeries(empty, 0, 0, null, undefined, deps);
  assert.equal(emptySeries.targetId, null);
  assert.equal(emptySeries.samples.length, 0);
  assert.equal(emptySeries.laneHalfWidth, 1.875);
  const zeroObject = library.objectDefaults({ id: 2, x_m: 10, y_m: 0, actions: [library.actionDefaults({ motion: 'STATIC_WORLD', frame: 'WORLD', duration_sec: 0 })] });
  const zeroScene = { id: 2, name: 'zero', category: 'test', objects: [zeroObject] };
  const zeroFuture = sampleGroundFuture(zeroScene, 0, 0, 0, 0, deps);
  assert.equal(zeroFuture.span, 0);
  assert.equal(zeroFuture.egoPath.length, 1);
  const zeroSeries = buildSpatioTemporalSeries(zeroScene, 0, 0, 2, 0, deps);
  assert.equal(zeroSeries.samples.length, 1);
  assert.ok(zeroSeries.gapRange.every(Number.isFinite) && zeroSeries.yRange.every(Number.isFinite));
  console.log('[OK] 6 空目标、零车速、零时长容错');
}

console.log('PASS: future-trajectory 6 组测试全部通过。');
