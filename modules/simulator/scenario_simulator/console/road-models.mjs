// 统一道路模型（程序化多段道路 + OSM 高精路网目录与预设），前后端共用。

export const PROCEDURAL_ROADS = ['straight', 'curve', 's_curve', 'oval'];
export const OSM_ROADS = ['ramp', 'osm'];
export const ALL_ROAD_TYPES = [...PROCEDURAL_ROADS, ...OSM_ROADS];

export const OSM_MAP_CATALOG = [
  {
    file: 'synthetic_ramp.osm',
    label: '匝道汇入 · 合成高速',
    summary: '双车道主路 + 右侧出口再汇入匝道（S17）',
    defaultSpeedLimitKph: 30.2,
    spawns: [
      { id: 'main_start', label: '主路起点（默认）', x: 50, y: 0, heading: 0 },
      { id: 'merge_approach', label: '汇流区前 150 m', x: 350, y: 0, heading: 0 },
    ],
  },
  {
    file: 'Town04.osm',
    label: 'Town04 · 高速 4 车道与互通匝道',
    summary: '4 车道高速 8 字环 + 大半径高速弯道 + 互通匝道（卡车高速弯道/匝道首选）',
    defaultSpeedLimitKph: 70,
    spawns: [
      { id: 'highway_straight', label: '高速 4 车道直道入口', x: -352.77, y: -29.99, heading: 0.0063 },
      { id: 'highway_curve', label: '高速 4 车道大弯道（564 m）', x: -95.46, y: -380.98, heading: -2.5713 },
    ],
  },
  {
    file: 'Town05.osm',
    label: 'Town05 · 多车道高架与网格城区',
    summary: '4 车道高架外环 + 多车道双向城区网格路口',
    defaultSpeedLimitKph: 50,
    spawns: [
      { id: 'arterial_straight', label: '4 车道主干直道', x: -348.81, y: -8.98, heading: 3.1403 },
      { id: 'outer_ring_curve', label: '4 车道外环大弯（616 m）', x: -497.61, y: -312.82, heading: -1.1846 },
    ],
  },
  {
    file: 'Town03.osm',
    label: 'Town03 · 环岛与复杂城区',
    summary: '含大型环岛、多车道主干弯道与复杂十字交叉口',
    defaultSpeedLimitKph: 30,
    spawns: [
      { id: 'south_arterial', label: '南侧主干弯道（318 m）', x: 170.39, y: -205.95, heading: 0.1469 },
      { id: 'east_arterial', label: '东侧主干弯道（250 m）', x: 248.56, y: 149.01, heading: 1.6669 },
    ],
  },
  {
    file: 'Town01.osm',
    label: 'Town01 · 低速城镇直角路口',
    summary: '双向两车道小镇 + R9 m 急转路口（适合低速挂车扫掠，建议 ≤18 km/h）',
    defaultSpeedLimitKph: 18,
    spawns: [
      { id: 'official_entry', label: '官方入口 · 路口前', x: 2.01, y: -317.6, heading: 1.5709 },
      { id: 'long_street', label: '南侧长直街区（224 m）', x: 291.62, y: -326.61, heading: 3.1415 },
    ],
  },
  {
    file: 'Town02.osm',
    label: 'Town02 · 紧凑小镇路口',
    summary: '紧凑双向两车道小镇 T 字 / 十字路口（低速）',
    defaultSpeedLimitKph: 18,
    spawns: [
      { id: 'north_street', label: '北侧主街（177 m）', x: 47.51, y: -109.4, heading: 0.0036 },
      { id: 'south_street', label: '南侧主街（128 m）', x: 137.66, y: -302.56, heading: -3.1413 },
    ],
  },
];

export function isOsmRoad(road) {
  return road === 'ramp' || road === 'osm';
}

export function isCurvedProceduralRoad(road) {
  return road === 'curve' || road === 's_curve' || road === 'oval';
}

export function getOsmMapEntry(osmFile) {
  const name = String(osmFile || 'synthetic_ramp.osm').split('/').pop();
  return OSM_MAP_CATALOG.find(item => item.file === name) ?? OSM_MAP_CATALOG[0];
}

export function resolveOsmRoadConfig(env = {}) {
  const file = env.road === 'ramp' && !env.osm_map ? 'synthetic_ramp.osm' : (env.osm_map || 'synthetic_ramp.osm');
  const entry = getOsmMapEntry(file);
  const spawn = entry.spawns[0];
  const initX = typeof env.ego_init_x === 'number' && Number.isFinite(env.ego_init_x) ? env.ego_init_x : spawn.x;
  const initY = typeof env.ego_init_y === 'number' && Number.isFinite(env.ego_init_y) ? env.ego_init_y : spawn.y;
  const initHeading = typeof env.ego_init_heading === 'number' && Number.isFinite(env.ego_init_heading) ? env.ego_init_heading : spawn.heading;
  return {
    file: entry.file,
    osm_file: `simulator/hdmap/${entry.file}`,
    entry,
    init_x: initX,
    init_y: initY,
    init_heading: initHeading,
  };
}

export function defaultRoadSpeedLimitKph(env = {}) {
  if (isOsmRoad(env.road)) {
    return resolveOsmRoadConfig(env).entry.defaultSpeedLimitKph;
  }
  return 80;
}

export function normalizeCurveParams(env = {}) {
  const entry = typeof env.curve_entry_m === 'number' && Number.isFinite(env.curve_entry_m) ? env.curve_entry_m : 120;
  const radius = typeof env.curve_radius_m === 'number' && Number.isFinite(env.curve_radius_m) ? env.curve_radius_m : 100;
  const angleDeg = typeof env.curve_angle_deg === 'number' && Number.isFinite(env.curve_angle_deg)
    ? env.curve_angle_deg
    : (env.road === 's_curve' ? 60 : 90);
  const direction = env.curve_direction === 'right' ? 'right' : 'left';
  const mid = typeof env.curve_mid_m === 'number' && Number.isFinite(env.curve_mid_m) ? env.curve_mid_m : 80;
  const exit = typeof env.curve_exit_m === 'number' && Number.isFinite(env.curve_exit_m) ? env.curve_exit_m : 400;
  return {
    curve_entry_m: entry,
    curve_radius_m: radius,
    curve_angle_deg: angleDeg,
    curve_direction: direction,
    curve_mid_m: mid,
    curve_exit_m: exit,
  };
}

// 生成与 C++ ProceduralLaneSource 完全一致的 RoadSegment 序列
export function buildProceduralSegments(env = {}) {
  if (env.road === 'oval') {
    const arcLen = Math.PI * 500;
    return [
      { length: 1000, curvature: 0 },
      { length: arcLen, curvature: 1 / 500 },
      { length: 1000, curvature: 0 },
      { length: arcLen, curvature: 1 / 500 },
    ];
  }
  if (env.road === 'curve' || env.road === 's_curve') {
    const p = normalizeCurveParams(env);
    const sign = p.curve_direction === 'right' ? -1 : 1;
    const arcLen = p.curve_radius_m * (p.curve_angle_deg * Math.PI / 180);
    const segments = [
      { length: p.curve_entry_m, curvature: 0 },
      { length: arcLen, curvature: sign / p.curve_radius_m },
    ];
    if (env.road === 's_curve') {
      if (p.curve_mid_m > 0) segments.push({ length: p.curve_mid_m, curvature: 0 });
      segments.push({ length: arcLen, curvature: -sign / p.curve_radius_m });
    }
    segments.push({ length: p.curve_exit_m, curvature: 0 });
    return segments;
  }
  const len = typeof env.road_length_m === 'number' && Number.isFinite(env.road_length_m) ? env.road_length_m : 3000;
  return [{ length: len, curvature: 0 }];
}

export function totalProceduralLength(env = {}) {
  return buildProceduralSegments(env).reduce((sum, seg) => sum + seg.length, 0);
}

// 按与 ProceduralLaneSource::PoseAt 相同的弧长积分求取世界系位姿
function poseAtSegments(starts, s) {
  const total = starts[starts.length - 1].endS;
  const clamped = Math.max(0, Math.min(total, s));
  let seg = starts[starts.length - 1];
  for (const item of starts) {
    if (clamped <= item.endS + 1e-9) { seg = item; break; }
  }
  const ds = Math.max(0, clamped - seg.startS);
  const { x0, y0, h0, curvature: k } = seg;
  if (Math.abs(k) < 1e-9) {
    return { x: x0 + ds * Math.cos(h0), y: y0 + ds * Math.sin(h0), heading: h0 };
  }
  const h = h0 + k * ds;
  const r = 1 / k;
  return {
    x: x0 + r * (Math.sin(h) - Math.sin(h0)),
    y: y0 + r * (Math.cos(h0) - Math.cos(h)),
    heading: h,
  };
}

// 为编排画布生成程序化弯道/S弯/环道的自车初始系 2D 车道折线（起点自车恒在 (0,0) 朝向 +X）
export function buildProceduralPreviewMap(env = {}, options = {}) {
  const segments = buildProceduralSegments(env);
  const starts = [];
  let x = 0, y = 0, h = 0, sAcc = 0;
  for (const seg of segments) {
    const startS = sAcc;
    const endS = sAcc + seg.length;
    starts.push({ startS, endS, length: seg.length, curvature: seg.curvature, x0: x, y0: y, h0: h });
    const endPose = poseAtSegments([starts[starts.length - 1]], endS);
    x = endPose.x; y = endPose.y; h = endPose.heading; sAcc = endS;
  }
  const total = sAcc;
  const laneCount = Math.max(1, Math.min(6, Math.round(env.lane_count ?? 3)));
  const laneWidth = typeof env.lane_width_m === 'number' && Number.isFinite(env.lane_width_m) ? env.lane_width_m : 3.75;
  const egoLane = Math.max(1, Math.min(laneCount, Math.round(env.ego_lane ?? 2)));
  const egoS = Math.max(0, Math.min(total, typeof env.ego_s_m === 'number' && Number.isFinite(env.ego_s_m) ? env.ego_s_m : 50));

  // 自车中心相对道路参考线的横向偏移（lane 1 在最右）
  const laneOffset = (order) => (order - (laneCount + 1) / 2) * laneWidth;
  const egoCenter = poseAtSegments(starts, egoS);
  const egoLat = laneOffset(egoLane);
  const egoX = egoCenter.x - egoLat * Math.sin(egoCenter.heading);
  const egoY = egoCenter.y + egoLat * Math.cos(egoCenter.heading);
  const cosH = Math.cos(egoCenter.heading);
  const sinH = Math.sin(egoCenter.heading);
  const toEgo = (wx, wy) => {
    const dx = wx - egoX;
    const dy = wy - egoY;
    return { x: dx * cosH + dy * sinH, y: -dx * sinH + dy * cosH };
  };

  const backRange = options.backRange ?? 220;
  const fwdRange = options.fwdRange ?? 900;
  const isLoop = env.road === 'oval';
  const step = options.step ?? 4;
  const sValues = [];
  if (isLoop) {
    for (let ds = -backRange; ds <= fwdRange; ds += step) {
      let s = (egoS + ds) % total;
      if (s < 0) s += total;
      sValues.push(s);
    }
  } else {
    const sMin = Math.max(0, egoS - backRange);
    const sMax = Math.min(total, egoS + fwdRange);
    for (let s = sMin; s < sMax; s += step) sValues.push(s);
    sValues.push(sMax);
  }

  const samples = sValues.map(s => poseAtSegments(starts, s));
  const line = [];
  for (let order = 1; order <= laneCount; ++order) {
    const cOff = laneOffset(order);
    const lOff = cOff + laneWidth / 2;
    const rOff = cOff - laneWidth / 2;
    const centerPts = [];
    const leftPts = [];
    const rightPts = [];
    for (const p of samples) {
      const nx = -Math.sin(p.heading);
      const ny = Math.cos(p.heading);
      centerPts.push(toEgo(p.x + cOff * nx, p.y + cOff * ny));
      leftPts.push(toEgo(p.x + lOff * nx, p.y + lOff * ny));
      rightPts.push(toEgo(p.x + rOff * nx, p.y + rOff * ny));
    }
    line.push({ id: order, kind: 'center', point: centerPts });
    line.push({ id: order, kind: 'left', point: leftPts });
    line.push({ id: order, kind: 'right', point: rightPts });
  }
  return { lane_width: laneWidth, line };
}
