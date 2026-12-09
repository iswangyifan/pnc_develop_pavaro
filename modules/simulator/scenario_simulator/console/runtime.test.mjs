import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import net from 'node:net';

// 仅对明确指定的隔离实例运行：测试会重置仿真、暂停并暂时改写测试场景库。
const base = process.env.SYNTHETIC_CONSOLE_TEST_URL;
if (!base) throw new Error('请设置隔离实例 SYNTHETIC_CONSOLE_TEST_URL');
const pb = readFileSync(new URL('./virtual_scene_library.pb.txt', import.meta.url), 'utf8');
const delay = ms => new Promise(resolve => setTimeout(resolve, ms));
async function request(path, method = 'GET', body) {
  const response = await fetch(base + path, {method, body});
  return {status: response.status, data: await response.json()};
}
const command = value => request('/api/cmd', 'POST', JSON.stringify(value));
const original = await (await fetch(base + '/virtual-scene-library')).text();
assert.equal((await request('/api/virtual-scene/status')).data.active, false, '请先停止隔离实例的场景库目标');
try {
  assert.equal((await request('/api/virtual-scene/run/1', 'POST', pb)).data.ok, true);
  await delay(350);
  let state = (await request('/api/state')).data;
  assert(state.planning_point.length > 0, '真实 Planning 轨迹');
  assert(state.obstacle.some(item => item.id === 1000001), '场景目标进入真实状态');
  await command({type: 'SET_PAUSED', value: 1});
  await delay(100);
  const paused = (await request('/api/state')).data;
  await delay(400);
  state = (await request('/api/state')).data;
  assert.equal(state.elapsed_sec, paused.elapsed_sec);
  assert.deepEqual(state.obstacle, paused.obstacle, '暂停时动作不漂移');

  for (const invalid of ['', 'scenario { id: 1', pb + pb, pb.replace('x_m: 40', 'x_m: nan')]) {
    assert.equal((await request('/virtual-scene-library', 'PUT', invalid)).status, 400);
    assert.equal(await (await fetch(base + '/virtual-scene-library')).text(), original);
  }
  // 真实 socket 半关闭：合法 protobuf 前缀也不能被当作完整场景库保存。
  const address = new URL(base);
  const raw = async (length, body) => await new Promise((resolve, reject) => {
    const socket = net.connect(Number(address.port || 80), address.hostname);
    let text = '';
    socket.setTimeout(3000, () => socket.destroy(new Error('HTTP test timeout')));
    socket.on('error', reject);
    socket.on('data', chunk => { text += chunk; });
    socket.on('end', () => resolve(text));
    socket.on('connect', () => socket.end(`PUT /virtual-scene-library HTTP/1.1\r\nHost: localhost\r\nContent-Length: ${length}\r\n\r\n${body}`));
  });
  assert.match(await raw(999, 'scenario { id:1 }\n'), /^HTTP\/1.1 400/);
  assert.match(await raw(2 ** 21, ''), /^HTTP\/1.1 413/);
  assert.equal(await (await fetch(base + '/virtual-scene-library')).text(), original, '截断/超限不改文件');
  assert.equal((await request('/virtual-scene-library', 'PUT', pb)).data.ok, true);
  assert.equal(await (await fetch(base + '/virtual-scene-library')).text(), pb);
  assert.equal((await request('/api/virtual-scene/run/87654', 'POST', pb)).status, 400);
  assert.equal((await request('/api/virtual-scene/status')).data.id, 1, '失败不替换运行场景');
  assert.equal((await request('/api/virtual-scene/run/1', 'POST', pb.replace('shape {', 'shape { kind: OCC '))).status, 400);
  await command({type: 'RESET_SCENARIO'});
  assert.equal((await request('/api/state')).data.elapsed_sec, 0);
  await command({type: 'SET_PAUSED', value: 0});
  await delay(350);
  assert((await request('/api/state')).data.obstacle.some(item => item.id === 1000001));
  await request('/api/virtual-scene/stop', 'POST');

  const consumer = 'scenario { id:42 name:"consumer_check" object {id:123 shape {type:1 sub_type:1 length:4.5 width:1.8 height:1.5 is_debug_obstacle:1 fusion_state:5} spawn {x_m:55 y_m:0} action {type:STATIC_WORLD duration_sec:20 frame:WORLD} lifetime_sec:20}}';
  await request('/api/virtual-scene/run/42', 'POST', consumer);
  let decision = '';
  for (let i = 0; i < 30; ++i) {
    await delay(100);
    decision = (await request('/api/state')).data.planning_info;
    if (decision.includes('1000123')) break;
  }
  assert(decision.includes('1000123'), 'Planning 实际消费者对场景库目标做出决策');
  console.log('PASS: Planning consumer, run, pause, reset/retrigger, save/reload, invalid/duplicate/non-finite/truncated/oversized preservation, missing case, OCC rejection, stop');
} finally {
  await request('/api/virtual-scene/stop', 'POST');
  await command({type: 'SET_PAUSED', value: 0});
  await request('/virtual-scene-library', 'PUT', original);
}
