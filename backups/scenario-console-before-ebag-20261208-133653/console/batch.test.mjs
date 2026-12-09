import assert from 'node:assert/strict';

// 会复位世界并暂时改写测试库，只针对明确指定的隔离实例。
const base = process.env.SYNTHETIC_CONSOLE_TEST_URL;
if (!base) throw new Error('请指定隔离实例 SYNTHETIC_CONSOLE_TEST_URL');
const wait = ms => new Promise(resolve => setTimeout(resolve, ms));
async function request(path, method = 'GET', body) {
  const response = await fetch(base + path, {method, body});
  return {status: response.status, data: await response.json()};
}
const batch = async () => (await request('/api/virtual-scene/batch')).data;
const command = value => request('/api/cmd', 'POST', JSON.stringify(value));
const names = ['batch_10', '用例 "20"', 'batch_30'];
const ids = [10, 20, 30];
const actions = [
  'action {type:STATIC_WORLD duration_sec:0.15} action {type:STATIC_WORLD duration_sec:0.15}',
  'action_line {action {type:STATIC_WORLD duration_sec:0.2} action {type:STATIC_WORLD duration_sec:0.1}}',
  'motion {type:STATIC_WORLD duration_sec:0.3}',
];
const library = ids.map((id, index) => `scenario { id:${id} name:${JSON.stringify(names[index])} object {id:${101 + index} shape {type:1 sub_type:1 length:4.5 width:1.8 height:1.5} spawn {x_m:80 y_m:4} ${actions[index]} lifetime_sec:1}}`).join('\n');
const original = await (await fetch(base + '/virtual-scene-library')).text();
assert.equal((await batch()).active, false, '请先停止当前隔离实例的批跑');
const before = (await request('/api/state')).data;
try {
  // 启动前验证整批：坏case在末尾时也不能先运行前面的case。
  assert.equal((await request('/api/virtual-scene/batch', 'POST', library + '\nscenario {id:99}')).status, 400);
  assert.equal((await batch()).active, false);
  assert.equal((await request('/api/virtual-scene/batch', 'POST', library.replace('shape {', 'shape {kind:OCC '))).status, 400);

  const started = await request('/api/virtual-scene/batch', 'POST', library);
  assert.equal(started.status, 200);
  assert.equal(started.data.total, 3);
  assert.deepEqual(started.data.cases.map(item => item.id), ids);
  assert.deepEqual(started.data.cases.map(item => item.name), names);
  for (const item of started.data.cases) assert(Math.abs(item.duration_sec - 2.3) < 1e-9);
  assert.equal((await request('/api/virtual-scene/batch', 'POST', library)).status, 409);
  assert.equal((await request('/api/virtual-scene/run/10', 'POST', library)).status, 409);
  assert.equal((await command({type:'RESET_SCENARIO'})).data.ok, false);

  // 后续保存不改变正在执行的内存快照。
  assert.equal((await request('/virtual-scene-library', 'PUT', library.replaceAll('batch_30', 'changed_after_start'))).data.ok, true);
  const prepared = new Map(), seen = new Set(), transitions = [];
  let pausedChecked = false, done;
  const deadline = Date.now() + 25000;
  while (Date.now() < deadline) {
    const status = await batch();
    assert.equal(status.cases[2].name, 'batch_30');
    const current = status.cases[status.current_index];
    if (status.active && current) {
      const state = (await request('/api/state')).data;
      if (status.status === 'preparing' && state.paused) {
        prepared.set(current.id, [state.ego.x, state.ego.y, state.ego.theta]);
        assert.equal(state.elapsed_sec, 0, '每例从仿真0秒开始');
        assert(!state.obstacle.some(item => [1000101,1000102,1000103].includes(item.id)), '无上例遗留目标');
      }
      if (status.status === 'running') {
        if (transitions.at(-1) !== current.id) transitions.push(current.id);
        for (const target of state.obstacle) seen.add(target.id);
        if (!pausedChecked && current.id === 10 && current.elapsed_sec > 0.4) {
          assert.equal((await command({type:'SET_PAUSED', value:1})).data.ok, true);
          const stoppedTime = (await request('/api/state')).data.elapsed_sec;
          await wait(400);
          assert.equal((await request('/api/state')).data.elapsed_sec, stoppedTime);
          assert.equal((await batch()).current_index, 0);
          await command({type:'SET_PAUSED', value:0});
          pausedChecked = true;
        }
      }
    }
    if (!status.active) {done = status; break;}
    await wait(45);
  }
  assert.equal(done?.status, 'completed');
  assert.equal(done.completed, 3);
  assert(done.cases.every(item => item.status === 'completed'));
  assert.deepEqual(transitions, ids, '严格顺序执行');
  assert.equal(prepared.size, 3);
  assert.deepEqual(prepared.get(10), prepared.get(20));
  assert.deepEqual(prepared.get(10), prepared.get(30));
  for (const id of [1000101, 1000102, 1000103]) assert(seen.has(id), `真实目标 ${id} 已产生`);
  assert.equal((await request('/api/virtual-scene/status')).data.active, false);
  assert.equal((await request('/api/state')).data.paused, true);

  // 停止后不得在下一次定时器回调里悄悄启动后续case。
  await request('/api/virtual-scene/batch', 'POST', library);
  const stopped = (await request('/api/virtual-scene/batch/stop', 'POST')).data;
  assert.equal(stopped.status, 'stopped');
  assert.deepEqual(stopped.cases.map(item => item.status), ['stopped','skipped','skipped']);
  await wait(1300);
  assert.equal((await batch()).status, 'stopped');
  assert.equal((await request('/api/state')).data.elapsed_sec, 0);
  console.log('PASS batch: 3 real cases in order; per-case reset; action/legacy duration; actual targets; pause/resume; snapshot; conflict rejection; completion cleanup; stop/no restart; invalid batch atomic rejection');
} finally {
  await request('/api/virtual-scene/batch/stop', 'POST');
  await request('/api/virtual-scene/stop', 'POST');
  await request('/virtual-scene-library', 'PUT', original);
  await command({type:'SET_PAUSED', value:before.paused ? 1 : 0});
}
