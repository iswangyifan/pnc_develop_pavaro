// 本地 OSM 高精路网解析与内存缓存：为编排画布提供零依赖、按自车局部系对齐的真实路网折线。
import fs from 'node:fs';
import path from 'node:path';
import { OSM_MAP_CATALOG } from './road-models.mjs';

const parsedCache = new Map();

export function resolveHdmapDir(repoRoot) {
  const candidates = [
    path.join(repoRoot, 'output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/hdmap'),
    path.join(repoRoot, 'modules/configs/simulator/hdmap'),
  ];
  for (const dir of candidates) {
    if (fs.existsSync(dir)) return dir;
  }
  return candidates[0];
}

export function listAvailableOsmMaps(repoRoot) {
  const dir = resolveHdmapDir(repoRoot);
  const diskFiles = fs.existsSync(dir)
    ? fs.readdirSync(dir).filter(name => name.endsWith('.osm')).sort()
    : [];
  const byFile = new Map(OSM_MAP_CATALOG.map(item => [item.file, item]));
  const ordered = [];
  for (const preset of OSM_MAP_CATALOG) {
    if (diskFiles.includes(preset.file)) ordered.push(preset);
  }
  for (const file of diskFiles) {
    if (!byFile.has(file)) {
      ordered.push({
        file,
        label: file.replace(/\.osm$/, ''),
        summary: `自定义 OSM 地图（${file}）`,
        defaultSpeedLimitKph: 30,
        spawns: [{ id: 'origin', label: '地图默认起点', x: 0, y: 0, heading: 0 }],
      });
    }
  }
  return ordered;
}

function downsamplePolyline(pts, minStep = 2.0) {
  if (pts.length <= 2) return pts;
  const out = [pts[0]];
  let prev = pts[0];
  for (let i = 1; i < pts.length - 1; ++i) {
    const p = pts[i];
    if (Math.hypot(p.x - prev.x, p.y - prev.y) >= minStep) {
      out.push(p);
      prev = p;
    }
  }
  out.push(pts[pts.length - 1]);
  return out;
}

function parseOsmXml(text) {
  const nodes = new Map();
  const nodeRe = /<node\b[^>]*\bid="([^"]+)"[^>]*>([\s\S]*?)<\/node>/g;
  let m;
  while ((m = nodeRe.exec(text)) !== null) {
    const id = m[1];
    const body = m[2];
    const xm = body.match(/k="local_x"\s+v="([^"]+)"/);
    const ym = body.match(/k="local_y"\s+v="([^"]+)"/);
    if (xm && ym) {
      const x = Number(xm[1]);
      const y = Number(ym[1]);
      if (Number.isFinite(x) && Number.isFinite(y)) {
        nodes.set(id, { x, y });
      }
    }
  }

  const ways = new Map();
  const wayRe = /<way\b[^>]*\bid="([^"]+)"[^>]*>([\s\S]*?)<\/way>/g;
  while ((m = wayRe.exec(text)) !== null) {
    const id = m[1];
    const body = m[2];
    const refs = [];
    const ndRe = /<nd\b[^>]*\bref="([^"]+)"/g;
    let nm;
    while ((nm = ndRe.exec(body)) !== null) refs.push(nm[1]);
    ways.set(id, refs);
  }

  const lanelets = [];
  let widthSum = 0;
  let widthCount = 0;
  const relRe = /<relation\b[^>]*\bid="([^"]+)"[^>]*>([\s\S]*?)<\/relation>/g;
  while ((m = relRe.exec(text)) !== null) {
    const id = Number(m[1]);
    const body = m[2];
    if (!/k="type"\s+v="lanelet"/.test(body)) continue;
    let leftRef = null;
    let rightRef = null;
    const memRe = /<member\b([^>]+)\/?>/g;
    let mm;
    while ((mm = memRe.exec(body)) !== null) {
      const attrs = mm[1];
      if (!/\btype="way"/.test(attrs)) continue;
      const roleM = attrs.match(/\brole="([^"]+)"/);
      const refM = attrs.match(/\bref="([^"]+)"/);
      if (!roleM || !refM) continue;
      if (roleM[1] === 'left') leftRef = refM[1];
      else if (roleM[1] === 'right') rightRef = refM[1];
    }
    if (!leftRef || !rightRef) continue;
    const lRefs = ways.get(leftRef);
    const rRefs = ways.get(rightRef);
    if (!lRefs || !rRefs) continue;
    let lPts = lRefs.map(r => nodes.get(r)).filter(Boolean);
    let rPts = rRefs.map(r => nodes.get(r)).filter(Boolean);
    if (lPts.length < 2 || rPts.length < 2) continue;

    // 对齐左右边界方向，保持与 C++ OsmLaneSource 一致
    const dSame = Math.hypot(lPts[0].x - rPts[0].x, lPts[0].y - rPts[0].y)
      + Math.hypot(lPts[lPts.length - 1].x - rPts[rPts.length - 1].x, lPts[lPts.length - 1].y - rPts[rPts.length - 1].y);
    const dRev = Math.hypot(lPts[0].x - rPts[rPts.length - 1].x, lPts[0].y - rPts[rPts.length - 1].y)
      + Math.hypot(lPts[lPts.length - 1].x - rPts[0].x, lPts[lPts.length - 1].y - rPts[0].y);
    if (dRev < dSame) rPts = [...rPts].reverse();

    const n = Math.min(lPts.length, rPts.length);
    const cPts = [];
    for (let i = 0; i < n; ++i) {
      const lp = lPts[Math.round(i * (lPts.length - 1) / (n - 1))];
      const rp = rPts[Math.round(i * (rPts.length - 1) / (n - 1))];
      cPts.push({ x: (lp.x + rp.x) / 2, y: (lp.y + rp.y) / 2 });
    }
    const w = Math.hypot(lPts[0].x - rPts[0].x, lPts[0].y - rPts[0].y);
    if (Number.isFinite(w) && w > 1 && w < 10) {
      widthSum += w;
      widthCount += 1;
    }

    const dsLeft = downsamplePolyline(lPts, 2.0);
    const dsRight = downsamplePolyline(rPts, 2.0);
    const dsCenter = downsamplePolyline(cPts, 2.0);
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const p of dsCenter) {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }
    lanelets.push({ id, left: dsLeft, right: dsRight, center: dsCenter, minX, maxX, minY, maxY });
  }

  return {
    lane_width: widthCount > 0 ? Number((widthSum / widthCount).toFixed(2)) : 3.75,
    lanelets,
  };
}

export function loadParsedOsm(repoRoot, fileName) {
  const safeName = path.basename(String(fileName || 'synthetic_ramp.osm'));
  if (!safeName.endsWith('.osm') || !/^[A-Za-z0-9_.-]+$/.test(safeName)) {
    throw new Error('非法的 OSM 地图文件名');
  }
  const fullPath = path.join(resolveHdmapDir(repoRoot), safeName);
  if (!fs.existsSync(fullPath)) {
    throw new Error(`找不到 OSM 地图文件：${safeName}`);
  }
  const stat = fs.statSync(fullPath);
  const cached = parsedCache.get(fullPath);
  if (cached && cached.mtimeMs === stat.mtimeMs && cached.size === stat.size) {
    return cached.data;
  }
  const data = parseOsmXml(fs.readFileSync(fullPath, 'utf8'));
  parsedCache.set(fullPath, { mtimeMs: stat.mtimeMs, size: stat.size, data });
  return data;
}

export function queryOsmPreviewMap(repoRoot, { file, x = 0, y = 0, heading = 0, range = 550 }) {
  const parsed = loadParsedOsm(repoRoot, file);
  const r = Math.max(100, Math.min(2000, Number(range) || 550));
  const cosH = Math.cos(heading);
  const sinH = Math.sin(heading);
  const toLocal = (pt) => {
    const dx = pt.x - x;
    const dy = pt.y - y;
    return {
      x: Number((dx * cosH + dy * sinH).toFixed(2)),
      y: Number((-dx * sinH + dy * cosH).toFixed(2)),
    };
  };

  const line = [];
  for (const ll of parsed.lanelets) {
    if (ll.maxX < x - r || ll.minX > x + r || ll.maxY < y - r || ll.minY > y + r) continue;
    line.push({ id: ll.id, kind: 'left', point: ll.left.map(toLocal) });
    line.push({ id: ll.id, kind: 'right', point: ll.right.map(toLocal) });
    line.push({ id: ll.id, kind: 'center', point: ll.center.map(toLocal) });
  }
  return {
    ok: true,
    osm_file: path.basename(String(file || 'synthetic_ramp.osm')),
    lane_width: parsed.lane_width,
    anchor: { x, y, heading },
    line,
  };
}
