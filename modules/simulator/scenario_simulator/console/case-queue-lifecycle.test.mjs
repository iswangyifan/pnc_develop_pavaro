// 队列生命周期测试：自起隔离网关，验证强制中断恢复与正常退出；结果目录必须在仓库 tmp 下且无其他控制器。
import assert from 'node:assert/strict';
import net from 'node:net';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawn } from 'node:child_process';
const repo=path.resolve(fileURLToPath(new URL('.',import.meta.url)),'../../../..');
const results=process.env.SIM_CASE_QUEUE_LIFECYCLE_RESULTS;
if(!results||!path.resolve(results).startsWith(path.join(repo,'tmp')+path.sep))throw new Error('必须指定仓库 tmp 下的隔离结果目录 SIM_CASE_QUEUE_LIFECYCLE_RESULTS');
const listener=net.createServer();await new Promise(resolve=>listener.listen(0,'127.0.0.1',resolve));const port=listener.address().port;await new Promise(resolve=>listener.close(resolve));
const base=`http://127.0.0.1:${port}`,delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));let child;
async function start(){
  child=spawn(process.execPath,[path.join(repo,'modules/simulator/scenario_simulator/console/serve.mjs')],{env:{...process.env,SIM_CONSOLE_PORT:String(port),SIM_CASE_RESULTS:results},stdio:['ignore','ignore','pipe']});
  child.stderr.on('data',data=>process.stderr.write(data));
  for(let i=0;i<300;i++){try{const r=await fetch(base+'/api/case-runs');if(r.ok)return;}catch{}if(child.exitCode!==null)throw new Error('isolated gateway exited');await delay(100);}throw new Error('isolated gateway startup timeout');
}
async function close(signal){const actor=child;const exited=new Promise(resolve=>actor.once('exit',resolve));actor.kill(signal);await Promise.race([exited,new Promise((_,reject)=>setTimeout(()=>reject(new Error('gateway stop timeout')),90000).unref())]);child=null;}
async function send(p,method,value){const r=await fetch(base+p,{method,headers:{'Content-Type':'application/json'},body:value?JSON.stringify(value):undefined});const data=await r.json();assert(r.ok,JSON.stringify(data));return data;}
async function firstRunning(queueId){for(let i=0;i<600;i++){const q=await(await fetch(base+'/api/case-queues/'+queueId)).json();if(q.items[0].run_id&&q.items[0].run_status==='running')return q;if(q.status!=='running')throw new Error(JSON.stringify(q));await delay(100);}throw new Error('queue startup timeout');}
const sample={schema_version:1,id:981,name:'P0_queue_lifecycle',source_case_id:'',parameters_confirmed:true,notes:'仅平台队列生命周期验证',revision:0,library_pbtxt:'scenario{id:981 name:"P0_queue_lifecycle"}',environment:{road:'straight',road_length_m:2000,lane_count:3,lane_width_m:3.75,ego_lane:2,ego_s_m:50,ego_speed_mps:5,with_trailer:false,mass_ton:17.964,control_mode:'p',lead_enabled:false,lead_gap_m:40,lead_speed_mps:5,platoon_speed_kph:18,duration_sec:30,initialization:'cold_start',algorithm_profile:'current_frozen',control:false,safety:false,safety_monitor:false}};
try{
  await start();
  await send('/api/case-packages','PUT',sample);
  const first=(await send('/api/case-queues','POST',{package_ids:[981,981]})).queue;
  await firstRunning(first.id);
  await close('SIGKILL');
  await start();
  const recovered=await(await fetch(base+'/api/case-queues/'+first.id)).json();
  assert.equal(recovered.status,'interrupted');
  assert.equal(recovered.items[0].status,'interrupted');
  assert.equal(recovered.items[1].status,'skipped');
  assert.equal(recovered.items[1].run_id,null);
  const run=await(await fetch(base+'/api/case-runs/'+recovered.items[0].run_id)).json();
  assert.equal(run.status,'interrupted');assert.equal(run.cleaned,true);assert.equal(run.algorithm_result,'not_evaluated');
  const second=(await send('/api/case-queues','POST',{package_ids:[981,981]})).queue;
  await firstRunning(second.id);
  await close('SIGTERM');
  await start();
  const stopped=await(await fetch(base+'/api/case-queues/'+second.id)).json();
  assert.equal(stopped.status,'stopped');
  assert.equal(stopped.items[0].status,'stopped');
  assert.equal(stopped.items[1].status,'skipped');
  const run2=await(await fetch(base+'/api/case-runs/'+stopped.items[0].run_id)).json();
  assert.equal(run2.status,'stopped');assert.equal(run2.cleaned,true);
  await close('SIGTERM');
  console.log('PASS queue lifecycle: abrupt gateway death -> queue interrupted, running item interrupted+cleaned, pending skipped; graceful shutdown -> queue stopped, current stopped+cleaned, pending skipped; never claimed completed.');
}finally{if(child&&child.exitCode===null)await close('SIGTERM');}
