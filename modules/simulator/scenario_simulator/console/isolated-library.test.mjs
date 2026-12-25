import assert from 'node:assert/strict';
import http from 'node:http';
import fs from 'node:fs';
import { mkdtemp, rm } from 'node:fs/promises';
import os from 'node:os';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { createIsolatedLibrary } from './isolated-library.mjs';
import { parseLibraryPbTxt } from './scene-event-times.mjs';

const consoleDir = path.dirname(fileURLToPath(import.meta.url));
const sampleBasePb = `categories: "front"

scenario {
  id: 1
  name: "base_front"
  category: "front"
  object {
    id: 1
    kind: PREDICTION
    type: 1
    sub_type: 1
    x_m: 50
    y_m: 0
    action {
      name: "巡航"
      motion: CRUISE
      duration_sec: 10
      absolute_mps: 15
    }
  }
}
`;

const makeSingleScenePb = (id, name, category) => `categories: "${category}"

scenario {
  id: ${id}
  name: "${name}"
  category: "${category}"
  object {
    id: 1
    kind: PREDICTION
    type: 1
    sub_type: 1
    x_m: -18
    y_m: 3.5
    action {
      name: "接近"
      motion: CRUISE
      duration_sec: 10
      absolute_mps: 20
    }
  }
}
`;

const makeEnv = () => ({
  road: 'straight', road_length_m: 3000, lane_count: 3, lane_width_m: 3.75,
  max_speed_limit_kph: 80, ego_lane: 2, ego_s_m: 50, ego_speed_mps: 70 / 3.6,
  with_trailer: true, mass_ton: 40, control_mode: 't',
  lead_enabled: true, lead_actions: [], lead_gap_m: 100, lead_speed_mps: 70 / 3.6,
  platoon_speed_kph: 70, duration_sec: 22, initialization: 'cold_start',
  algorithm_profile: 'current_frozen', control: true, safety: true,
  safety_monitor: true, record_ebag: true,
});

const tmpRoot = await mkdtemp(path.join(os.tmpdir(), 'pnc-isolated-lib-'));
try {
  // 1. Unit tests for createIsolatedLibrary
  const unitRoot = path.join(tmpRoot, 'unit');
  fs.mkdirSync(path.join(unitRoot, 'saved'), { recursive: true });
  fs.writeFileSync(path.join(unitRoot, 'saved', '941.json'), JSON.stringify({
    schema_version: 1, id: 941, name: 'plntc_08_009_01_base_merge',
    source_case_id: 'PLNTC-08-009-01', parameters_confirmed: false, notes: '', revision: 1,
    library_pbtxt: sampleBasePb + '\n' + makeSingleScenePb(941, 'plntc_08_009_01_base_merge', 'fmea_platoon_lane_merge'),
    environment: makeEnv(),
  }));

  let upstreamGets = 0;
  const iso = createIsolatedLibrary({
    resultsRoot: unitRoot,
    fetchUpstreamText: async () => { upstreamGets += 1; return sampleBasePb; },
  });

  const seededText = await iso.readLibrary();
  assert.equal(upstreamGets, 1, '首次初始化只应拉取上游 1 次');
  const seeded = parseLibraryPbTxt(seededText);
  assert.deepEqual(seeded.scenarios.map(s => s.id), [1, 941], '首次初始化应自动合并 saved/*.json 中缺失场景');
  assert.ok(seeded.categories.includes('fmea_platoon_lane_merge'), '合并场景的 category 应写入 categories');

  // Re-reading must not re-fetch upstream
  await iso.readLibrary();
  assert.equal(upstreamGets, 1, '二次读取不应重复拉取上游');

  // Deleting scene #941 via writeLibrary must persist (not resurrected on readLibrary)
  await iso.writeLibrary(sampleBasePb);
  const afterDelete = parseLibraryPbTxt(await iso.readLibrary());
  assert.deepEqual(afterDelete.scenarios.map(s => s.id), [1], '显式保存删除后的场景不应自动复活');

  // Invalid payloads must fail with 400 and keep disk file unchanged
  for (const [label, bad] of [
    ['空正文', '   '],
    ['未闭合花括号', 'scenario { id: 1 name: "x" '],
    ['无场景', 'categories: "front"\n'],
    ['重复ID', sampleBasePb + '\n' + makeSingleScenePb(1, 'dup', 'front')],
  ]) {
    await assert.rejects(() => iso.writeLibrary(bad), err => err.status === 400, `非法输入应返 400: ${label}`);
  }
  assert.equal(await iso.readLibrary(), sampleBasePb, '非法写入失败后原文件应保持不变');

  // upsertSceneFromPackage appends new and updates existing
  await iso.upsertSceneFromPackage({
    id: 954,
    library_pbtxt: makeSingleScenePb(954, 'plntc_01_002_01_cutin_4', 'fmea_cut_in'),
  });
  let afterUpsert = parseLibraryPbTxt(await iso.readLibrary());
  assert.deepEqual(afterUpsert.scenarios.map(s => s.id), [1, 954]);
  assert.equal(afterUpsert.scenarios.find(s => s.id === 954).name, 'plntc_01_002_01_cutin_4');

  await iso.upsertSceneFromPackage({
    id: 954,
    library_pbtxt: makeSingleScenePb(954, 'plntc_01_002_01_cutin_4_v2', 'fmea_cut_in'),
  });
  afterUpsert = parseLibraryPbTxt(await iso.readLibrary());
  assert.deepEqual(afterUpsert.scenarios.map(s => s.id), [1, 954]);
  assert.equal(afterUpsert.scenarios.find(s => s.id === 954).name, 'plntc_01_002_01_cutin_4_v2');
  console.log('[OK] createIsolatedLibrary 单元测试全过');

  // 2. End-to-end HTTP test with mock upstream + isolated serve.mjs
  let upstreamPutCount = 0;
  let upstreamGetCount = 0;
  const mockUpstream = http.createServer((req, res) => {
    if (req.url === '/virtual-scene-library' && req.method === 'GET') {
      upstreamGetCount += 1;
      res.writeHead(200, { 'Content-Type': 'text/plain; charset=utf-8' });
      res.end(sampleBasePb);
      return;
    }
    if (req.method === 'PUT') upstreamPutCount += 1;
    res.writeHead(404, { 'Content-Type': 'application/json' });
    res.end(JSON.stringify({ ok: false }));
  });
  await new Promise(resolve => mockUpstream.listen(0, '127.0.0.1', resolve));
  const upstreamPort = mockUpstream.address().port;

  // Pick a free port for serve.mjs
  const probe = http.createServer();
  await new Promise(resolve => probe.listen(0, '127.0.0.1', resolve));
  const servePort = probe.address().port;
  await new Promise(resolve => probe.close(resolve));

  const httpRoot = path.join(tmpRoot, 'http-results');
  fs.mkdirSync(path.join(httpRoot, 'saved'), { recursive: true });
  fs.writeFileSync(path.join(httpRoot, 'saved', '941.json'), JSON.stringify({
    schema_version: 1, id: 941, name: 'plntc_08_009_01_base_merge',
    source_case_id: 'PLNTC-08-009-01', parameters_confirmed: false, notes: '', revision: 1,
    library_pbtxt: makeSingleScenePb(941, 'plntc_08_009_01_base_merge', 'fmea_platoon_lane_merge'),
    environment: makeEnv(),
  }));

  const child = spawn(process.execPath, [path.join(consoleDir, 'serve.mjs')], {
    cwd: consoleDir,
    env: {
      ...process.env,
      SIM_CONSOLE_PORT: String(servePort),
      SIM_CONSOLE_UPSTREAM: `http://127.0.0.1:${upstreamPort}`,
      SIM_CASE_RESULTS: httpRoot,
      SIM_DISABLE_PREWARM: '1',
    },
    stdio: ['ignore', 'pipe', 'pipe'],
  });
  try {
    await new Promise((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error('serve.mjs 启动超时')), 10000);
      let out = '';
      child.stdout.on('data', chunk => {
        out += chunk.toString();
        if (out.includes(`127.0.0.1:${servePort}`)) { clearTimeout(timer); resolve(); }
      });
      child.stderr.on('data', chunk => { out += chunk.toString(); });
      child.once('exit', code => { clearTimeout(timer); reject(new Error(`serve.mjs 提前退出 (${code}): ${out}`)); });
    });

    const base = `http://127.0.0.1:${servePort}`;
    const expectedPath = path.resolve(httpRoot, 'virtual_scene_library.pb.txt');

    const pathRes = await fetch(`${base}/virtual-scene-library-path`);
    assert.equal(pathRes.status, 200);
    assert.equal(await pathRes.text(), expectedPath);

    const getRes = await fetch(`${base}/virtual-scene-library`);
    assert.equal(getRes.status, 200);
    assert.equal(getRes.headers.get('x-sg-library-path'), expectedPath);
    const lib0 = parseLibraryPbTxt(await getRes.text());
    assert.deepEqual(lib0.scenarios.map(s => s.id), [1, 941]);

    // PUT invalid -> 400
    const badPut = await fetch(`${base}/virtual-scene-library`, { method: 'PUT', body: 'scenario { id: 1' });
    assert.equal(badPut.status, 400);

    // PUT valid -> 200 & persists locally
    const putBody = sampleBasePb + '\n' + makeSingleScenePb(941, 'plntc_08_009_01_edited', 'fmea_platoon_lane_merge');
    const goodPut = await fetch(`${base}/virtual-scene-library`, { method: 'PUT', body: putBody });
    assert.equal(goodPut.status, 200);
    assert.equal(goodPut.headers.get('x-sg-library-path'), expectedPath);
    assert.equal((await goodPut.json()).ok, true);

    // PUT /api/case-packages -> automatically upserts #954 into isolated virtual_scene_library.pb.txt
    const pkgRes = await fetch(`${base}/api/case-packages`, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        schema_version: 1, id: 954, name: 'plntc_01_002_01_cutin_4',
        source_case_id: 'PLNTC-01-002-01', parameters_confirmed: false, notes: 'test', revision: 0,
        library_pbtxt: makeSingleScenePb(954, 'plntc_01_002_01_cutin_4', 'fmea_cut_in'),
        environment: makeEnv(),
      }),
    });
    assert.equal(pkgRes.status, 200);

    const afterPkgText = await (await fetch(`${base}/virtual-scene-library`)).text();
    const afterPkgLib = parseLibraryPbTxt(afterPkgText);
    assert.deepEqual(afterPkgLib.scenarios.map(s => s.id), [1, 941, 954]);
    assert.equal(afterPkgLib.scenarios.find(s => s.id === 941).name, 'plntc_08_009_01_edited');

    assert.equal(upstreamGetCount, 1, 'mock upstream 全程仅应收到 1 次初始 GET');
    assert.equal(upstreamPutCount, 0, 'mock upstream 绝不能收到任何 PUT 写入');
    console.log('[OK] serve.mjs 隔离场景库端到端 HTTP 验证全过（upstream PUT=0）');
  } finally {
    child.kill('SIGTERM');
    await new Promise(resolve => child.once('exit', resolve));
    await new Promise(resolve => mockUpstream.close(resolve));
  }
} finally {
  await rm(tmpRoot, { recursive: true, force: true });
}
