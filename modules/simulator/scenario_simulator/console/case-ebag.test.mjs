// 必须指向隔离工作台；本测试不操作主控制台的用例和任务。
import assert from 'node:assert/strict';
import crypto from 'node:crypto';
const base=process.env.SIM_CASE_TEST_URL;
if(!base)throw new Error('请指定隔离工作台 SIM_CASE_TEST_URL');
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function request(p,method='GET',value){
  const response=await fetch(base+p,{method,headers:value?{'Content-Type':'application/json'}:undefined,body:value?JSON.stringify(value):undefined});
  const data=await response.json();
  return {status:response.status,data};
}
async function terminal(id){
  const deadline=Date.now()+120000;
  while(Date.now()<deadline){
    const {data:run}=await request('/api/case-runs/'+id);
    if(!['preparing','running','finalizing'].includes(run.status))return run;
    await pause(200);
  }
  throw new Error('任务收尾超时');
}
const environment={road:'straight',road_length_m:1000,lane_count:3,lane_width_m:3.75,ego_lane:2,ego_s_m:50,ego_speed_mps:8,with_trailer:false,mass_ton:17.964,control_mode:'t',lead_enabled:false,lead_gap_m:40,lead_speed_mps:8,platoon_speed_kph:28.8,duration_sec:2,initialization:'cold_start',algorithm_profile:'current_frozen',control:true,safety:true,safety_monitor:true};
const make=(id,record)=>({
  schema_version:1,id,name:'ebag_platform_'+id,source_case_id:'',parameters_confirmed:true,
  notes:'仅验证平台录包功能',revision:0,library_pbtxt:`scenario{id:${id} name:"ebag_platform_${id}"}`,
  environment:{...environment,...(record===undefined?{}:{record_ebag:record})},
});
async function verifyBag(run){
  assert.equal(run.cleaned,true);
  assert.equal(run.ebag.status,'ready',JSON.stringify(run));
  assert(run.ebag.files.length>0);
  for(const file of run.ebag.files){
    assert(run.files.includes(file.name));
    const response=await fetch(base+`/api/case-runs/${run.id}/files/${encodeURIComponent(file.name)}`);
    assert.equal(response.status,200);
    assert.match(response.headers.get('content-disposition'),/attachment/);
    const digest=crypto.createHash('sha256');
    let size=0;
    for await(const chunk of response.body){size+=chunk.length;digest.update(chunk);}
    assert.equal(size,file.size_bytes);
    assert.equal(digest.digest('hex'),file.sha256);
  }
}
assert.equal((await request('/api/case-validate','POST',make(991,'true'))).status,400);
assert.equal((await request('/api/case-validate','POST',make(991))).status,200);
// 队列必须使用每例已保存的录制选择。
for(const c of [make(991,true),make(992,false)]){
  const old=(await request('/api/case-packages')).data.find(p=>p.id===c.id);
  if(old)c.revision=old.revision;
  assert.equal((await request('/api/case-packages','PUT',c)).status,200);
}
const created=await request('/api/case-queues','POST',{package_ids:[991,992]});
assert.equal(created.status,202,JSON.stringify(created));
let queue;
const queueDeadline=Date.now()+180000;
do{
  queue=(await request('/api/case-queues/'+created.data.queue.id)).data;
  if(queue.status!=='running')break;
  if(Date.now()>queueDeadline)throw new Error('队列超时');
  await pause(250);
}while(true);
assert.equal(queue.status,'completed',JSON.stringify(queue));
const recorded=await terminal(queue.items[0].run_id);
assert.equal(recorded.status,'completed',JSON.stringify(recorded));
await verifyBag(recorded);
const disabled=await terminal(queue.items[1].run_id);
assert.equal(disabled.status,'completed',JSON.stringify(disabled));
assert.equal(disabled.ebag.status,'disabled');
assert.equal(disabled.files.some(name=>name.startsWith('ebag/')),false);
assert.equal((await request(`/api/case-runs/${disabled.id}/files/ebag%2Fmissing.ebag`)).status,404);
// 主动停止同样要等原生录制器关闭，再发布下载。
const c=make(993,true);c.environment.duration_sec=30;c.environment.road_length_m=2000;
const started=await request('/api/case-runs','POST',c);
assert.equal(started.status,202);
const stopId=started.data.run.id;
for(let i=0;i<300;i++){
  const run=(await request('/api/case-runs/'+stopId)).data;
  assert(['preparing','running'].includes(run.status),JSON.stringify(run));
  assert.equal(run.files.some(name=>name.startsWith('ebag/')),false,'运行中不发布未关闭的包');
  if(run.status==='running'){await pause(600);break;}
  await pause(200);
}
assert.equal((await request('/api/case-runs/'+stopId+'/stop','POST')).status,200);
const stopped=await terminal(stopId);
assert.equal(stopped.status,'stopped',JSON.stringify(stopped));
await verifyBag(stopped);
console.log('PASS ebag: 配置类型/旧用例兼容；队列逐例启停录制；原生封包与下载大小/SHA256；运行中不发布下载；主动停止后封包并清理。');
console.log(JSON.stringify({recorded:recorded.id,disabled:disabled.id,stopped:stopped.id}));
