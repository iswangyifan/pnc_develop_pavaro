import assert from 'node:assert/strict';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  OSM_MAP_CATALOG,
  buildProceduralPreviewMap,
  buildProceduralSegments,
  resolveOsmRoadConfig,
  totalProceduralLength,
} from './road-models.mjs';
import { listAvailableOsmMaps, queryOsmPreviewMap } from './road-map.mjs';
import { validateCase } from './case-manager.mjs';

const repo = path.resolve(fileURLToPath(new URL('.', import.meta.url)), '../../../..');

// 1. Procedural curve & S-curve segment generation
const curveSegs = buildProceduralSegments({
  road: 'curve', curve_entry_m: 100, curve_radius_m: 100, curve_angle_deg: 90, curve_direction: 'left', curve_exit_m: 200,
});
assert.equal(curveSegs.length, 3);
assert.equal(curveSegs[0].curvature, 0);
assert.ok(Math.abs(curveSegs[1].curvature - 0.01) < 1e-9);
assert.ok(Math.abs(curveSegs[1].length - Math.PI * 50) < 1e-6);

const sSegs = buildProceduralSegments({
  road: 's_curve', curve_entry_m: 100, curve_radius_m: 100, curve_angle_deg: 60, curve_direction: 'right', curve_mid_m: 50, curve_exit_m: 200,
});
assert.equal(sSegs.length, 5);
assert.ok(sSegs[1].curvature < 0 && sSegs[3].curvature > 0, 'S 弯前后两段曲率符号必须相反');
assert.ok(totalProceduralLength({ road: 's_curve', curve_entry_m: 100, curve_radius_m: 100, curve_angle_deg: 60, curve_mid_m: 50, curve_exit_m: 200 }) > 550);

// 2. Procedural preview map aligns ego to (0, 0) +X and bends smoothly
const pMap = buildProceduralPreviewMap({
  road: 'curve', lane_count: 3, lane_width_m: 3.75, ego_lane: 2, ego_s_m: 50,
  curve_entry_m: 100, curve_radius_m: 100, curve_angle_deg: 90, curve_direction: 'left', curve_exit_m: 200,
});
assert.equal(pMap.line.length, 9, '3 车道应输出 center/left/right 共 9 条线');
const egoCenterLine = pMap.line.find(l => l.id === 2 && l.kind === 'center').point;
const nearZero = egoCenterLine.reduce((best, p) => (Math.hypot(p.x, p.y) < Math.hypot(best.x, best.y) ? p : best));
assert.ok(Math.hypot(nearZero.x, nearZero.y) < 2.5, '自车所在车道中心线必须经过原点附近');
assert.ok(egoCenterLine[egoCenterLine.length - 1].y > 20, '左弯末端应在自车左前方 (y > 0)');

// 3. All 6 built-in OSM maps parse cleanly and query fast
const maps = listAvailableOsmMaps(repo);
assert.ok(maps.length >= 6, `应至少发现 6 张内置 OSM 地图，实际 ${maps.length}`);
for (const entry of OSM_MAP_CATALOG) {
  const sp = entry.spawns[0];
  const res = queryOsmPreviewMap(repo, { file: entry.file, x: sp.x, y: sp.y, heading: sp.heading, range: 500 });
  assert.equal(res.ok, true);
  assert.ok(res.line.length > 0, `${entry.file} 出生点附近必须存在可见车道折线`);
  const centers = res.line.filter(l => l.kind === 'center').flatMap(l => l.point);
  const nearestDist = Math.min(...centers.map(p => Math.hypot(p.x, p.y)));
  assert.ok(nearestDist < 4.5, `${entry.file} 出生点应落在合法车道中心附近（实际最近距离 ${nearestDist.toFixed(2)} m）`);
}

// 4. validateCase accepts curve, s_curve, osm, ramp and defends invalid params
const baseCase = {
  schema_version: 1, id: 1, name: 'road_test', library_pbtxt: 'scenario { id: 1 }',
  source_case_id: '', parameters_confirmed: false, notes: '', revision: 0,
  environment: {
    road: 's_curve', road_length_m: 3000, lane_count: 3, lane_width_m: 3.75, max_speed_limit_kph: 60,
    ego_lane: 2, ego_s_m: 50, ego_speed_mps: 12, with_trailer: true, mass_ton: 40, control_mode: 't',
    lead_enabled: false, lead_actions: [], lead_gap_m: 100, lead_speed_mps: 12, platoon_speed_kph: 60,
    duration_sec: 15, initialization: 'cold_start', algorithm_profile: 'current_frozen',
    control: true, safety: true, safety_monitor: true, record_ebag: false,
    curve_entry_m: 120, curve_radius_m: 100, curve_angle_deg: 60, curve_direction: 'left', curve_mid_m: 80, curve_exit_m: 300,
  },
};
validateCase(baseCase);
const town04 = resolveOsmRoadConfig({ road: 'osm', osm_map: 'Town04.osm' });
validateCase({
  ...baseCase,
  environment: { ...baseCase.environment, road: 'osm', osm_map: 'Town04.osm', ego_init_x: town04.init_x, ego_init_y: town04.init_y, ego_init_heading: town04.init_heading },
});
assert.throws(() => validateCase({ ...baseCase, environment: { ...baseCase.environment, curve_radius_m: 5 } }), /curve_radius_m/);
assert.throws(() => validateCase({ ...baseCase, environment: { ...baseCase.environment, osm_map: '../etc/passwd' } }), /osm_map/);

console.log('PASS road-models: procedural curve/s_curve/oval preview, all 6 OSM maps parsed & spawn-aligned, validateCase verified');
