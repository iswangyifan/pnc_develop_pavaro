// 完整用例批量队列集成测试：必须指向隔离工作台（如 18590 验收网关），不触碰主控制台数据。
import assert from 'node:assert/strict';
const base=process.env.SIM_CASE_TEST_URL;
if(!base)throw new Error('请指定隔离工作台 SIM_CASE_TEST_URL；测试会创建独立运行和保存平台样例');
const pause=ms=>new Promise(r=>setTimeout(r,ms));
async function request(p,method='GET',value){const r=await fetch(base+p,{method,headers:value?{'Content-Type':'application/json'}:undefined,body:value?JSON.stringify(value):undefined});return {status:r.status,data:await r.json()};}
const environment={road:'straight',road_length_m:1000,lane_count:3,lane_width_m:3.75,ego_lane:2,ego_s_m:50,ego_speed_mps:10,with_trailer:false,mass_ton:17.964,control_mode:'p',lead_enabled:false,lead_gap_m:40,lead_speed_mps:10,platoon_speed_kph:36,duration_sec:2,initialization:'cold_start',algorithm_profile:'current_frozen',control:false,safety:false,safety_monitor:false};
const make=(id,name,extra={})=>({schema_version:1,id,name,source_case_id:'',parameters_confirmed:true,notes:'平台功能验证，不是FMEA已确认参数',revision:0,library_pbtxt:`scenario {id:${id} name:"${name}"}`,environment,...extra});
async function save(c){const r=await request('/api/case-packages','PUT',c);if(r.status===409){const old=(await request('/api/case-packages')).data.find(p=>p.id===c.id);c.revision=old.revision;assert.equal((await request('/api/case-packages','PUT',c)).status,200);}else assert.equal(r.status,200);return c;}
async function runDetail(id){return (await request('/api/case-runs/'+id)).data;}
async function waitQueue(id,timeout=300000){const limit=Date.now()+timeout;while(Date.now()<limit){const q=(await request('/api/case-queues/'+id)).data;if(q.status!=='running')return q;await pause(300);}throw new Error('queue timeout');}
async function waitRunTerminal(id,timeout=120000){const limit=Date.now()+timeout;while(Date.now()<limit){const r=await runDetail(id);if(!['preparing','running','finalizing'].includes(r.status))return r;await pause(300);}throw new Error('run timeout');}

const a=await save(make(973,'P0_queue_baseline_a'));
await save(make(974,'P0_queue_baseline_b',{environment:{...environment,ego_speed_mps:6}}));
await save(make(975,'P0_queue_long',{environment:{...environment,duration_sec:30}}));
await save(make(976,'P0_queue_unconfirmed',{source_case_id:'PLNTC-09-011-02',parameters_confirmed:false}));

// 非法请求：空队列、不存在用例、未确认来源、未知字段
assert.equal((await request('/api/case-queues','POST',{package_ids:[]})).status,400);
assert.equal((await request('/api/case-queues','POST',{package_ids:[999999]})).status,400);
assert.equal((await request('/api/case-queues','POST',{package_ids:[973,976]})).status,400);
assert.equal((await request('/api/case-queues','POST',{package_ids:[973],extra:1})).status,400);

// 创建队列（含重复用例，验证逐例独立运行）
const created=await request('/api/case-queues','POST',{package_ids:[973,974,973]});
assert.equal(created.status,202,JSON.stringify(created.data));
const queueId=created.data.queue.id;
assert.equal(created.data.queue.total,3);
// 队列执行期间：单例与第二个队列都被拒绝
assert.equal((await request('/api/case-runs','POST',a)).status,409);
assert.equal((await request('/api/case-queues','POST',{package_ids:[973]})).status,409);
let sawRunning=false,q;
const limit=Date.now()+300000;
while(Date.now()<limit){
  q=(await request('/api/case-queues/'+queueId)).data;
  const activeRuns=(await request('/api/case-runs')).data.filter(r=>['preparing','running','finalizing'].includes(r.status));
  assert(activeRuns.length<=1,'同一时刻只允许一个独立运行进程');
  if(activeRuns.length===1)sawRunning=true;
  if(q.status!=='running')break;
  await pause(300);
}
assert(sawRunning,'应观察到真实运行阶段');
assert.equal(q.status,'completed',JSON.stringify(q));
assert.deepEqual(q.items.map(i=>i.status),['completed','completed','completed']);
const runIds=q.items.map(i=>i.run_id);
assert.equal(new Set(runIds).size,3,'每例必须是独立运行记录');
const runs=await Promise.all(runIds.map(runDetail));
for(let i=1;i<runs.length;i++)assert(runs[i].created_at>=runs[i-1].finished_at,'后一例必须在前一例收尾后创建');
for(const r of runs){
  assert.equal(r.status,'completed',JSON.stringify(r));
  assert.equal(r.cleaned,true);
  assert.equal(r.queue_id,queueId);
  assert.equal(r.algorithm_result,'not_evaluated');
  assert.deepEqual(r.data_checks.errors,[]);
  assert(r.window_counts.planning>0&&r.window_counts.truth>0&&r.window_counts.inputs>0);
}
assert.equal(runs[0].initial_state.speed_mps,10);
assert.equal(runs[1].initial_state.speed_mps,6,'每例使用自己的环境快照');
assert((await request('/api/case-queues')).data.some(x=>x.id===queueId));

// 停止队列：当前例停止、剩余例跳过
const stopped=await request('/api/case-queues','POST',{package_ids:[975,973]});
assert.equal(stopped.status,202);
const stopId=stopped.data.queue.id;
const t=Date.now()+60000;let current;
while(Date.now()<t){current=(await request('/api/case-queues/'+stopId)).data;if(current.items[0].run_id&&current.items[0].run_status==='running')break;await pause(200);}
assert(current.items[0].run_id,'首例应已启动');
assert.equal((await request(`/api/case-queues/${stopId}/stop`,'POST')).status,200);
const sq=await waitQueue(stopId,120000);
assert.equal(sq.status,'stopped',JSON.stringify(sq));
assert.equal(sq.items[0].status,'stopped');
assert.equal(sq.items[1].status,'skipped');
assert.equal(sq.items[1].run_id,null);
const sr=await runDetail(sq.items[0].run_id);
assert.equal(sr.status,'stopped');assert.equal(sr.cleaned,true);

// 队列结束后互斥解除：可再次单例运行
const after=await request('/api/case-runs','POST',a);
assert.equal(after.status,202,JSON.stringify(after.data));
await request(`/api/case-runs/${after.data.run.id}/stop`,'POST');
const ar=await waitRunTerminal(after.data.run.id);
assert.equal(ar.status,'stopped');assert.equal(ar.cleaned,true);
assert.equal((await request('/api/case-queues/00000000-0000-0000-0000-000000000000')).status,404);
console.log('PASS queue: invalid/unconfirmed rejection; sequential isolated runs with per-case environment and evidence; duplicate case independent runs; single-active invariant; mutual exclusion with single run; stop skips remaining; guard release after queue; 404.');
console.log(JSON.stringify({queue:queueId,stopped:stopId,runs:runIds}));
