import assert from 'node:assert/strict';
import net from 'node:net';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawn } from 'node:child_process';
const repo=path.resolve(fileURLToPath(new URL('.',import.meta.url)),'../../../..');
const results=process.env.SIM_CASE_LIFECYCLE_RESULTS;
if(!results||!path.resolve(results).startsWith(path.join(repo,'tmp')+path.sep))throw new Error('必须指定仓库 tmp 下的隔离结果目录 SIM_CASE_LIFECYCLE_RESULTS');
const listener=net.createServer();await new Promise(resolve=>listener.listen(0,'127.0.0.1',resolve));const port=listener.address().port;await new Promise(resolve=>listener.close(resolve));
const base=`http://127.0.0.1:${port}`,delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));let child;
async function start(){
  child=spawn(process.execPath,[path.join(repo,'modules/simulator/scenario_simulator/console/serve.mjs')],{env:{...process.env,SIM_CONSOLE_PORT:String(port),SIM_CASE_RESULTS:results},stdio:['ignore','ignore','pipe']});
  child.stderr.on('data',data=>process.stderr.write(data));
  for(let i=0;i<300;i++){try{const r=await fetch(base+'/api/case-runs');if(r.ok)return;}catch{}if(child.exitCode!==null)throw new Error('isolated gateway exited');await delay(100);}throw new Error('isolated gateway startup timeout');
}
async function close(signal){const actor=child;const exited=new Promise(resolve=>actor.once('exit',resolve));actor.kill(signal);await Promise.race([exited,new Promise((_,reject)=>setTimeout(()=>reject(new Error('gateway stop timeout')),90000).unref())]);child=null;}
async function post(p,value){const r=await fetch(base+p,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(value)});const data=await r.json();assert(r.ok,JSON.stringify(data));return data;}
async function running(id){for(let i=0;i<600;i++){const r=await(await fetch(base+'/api/case-runs/'+id)).json();if(r.status==='running')return;if(['failed','incomplete'].includes(r.status))throw new Error(JSON.stringify(r));await delay(100);}throw new Error('run startup timeout');}
const sample={schema_version:1,id:980,name:'P0_lifecycle_platform_test',source_case_id:'',parameters_confirmed:true,notes:'仅平台生命周期验证',revision:0,library_pbtxt:'scenario{id:980 name:"P0_lifecycle_platform_test"}',environment:{road:'straight',road_length_m:2000,lane_count:3,lane_width_m:3.75,ego_lane:2,ego_s_m:50,ego_speed_mps:5,with_trailer:false,mass_ton:17.964,control_mode:'p',lead_enabled:false,lead_gap_m:40,lead_speed_mps:5,platoon_speed_kph:18,duration_sec:30,initialization:'cold_start',algorithm_profile:'current_frozen',control:false,safety:false,safety_monitor:false}};
try{
  await start();const first=(await post('/api/case-runs',sample)).run;await running(first.id);await close('SIGKILL');
  await start();const recovered=await(await fetch(base+'/api/case-runs/'+first.id)).json();assert.equal(recovered.status,'interrupted');assert.equal(recovered.cleaned,true);assert.equal(recovered.algorithm_result,'not_evaluated');
  const summary=await(await fetch(base+`/api/case-runs/${first.id}/files/summary.json`)).json();assert.equal(summary.status,'interrupted');
  const second=(await post('/api/case-runs',sample)).run;await running(second.id);await close('SIGTERM');
  await start();const stopped=await(await fetch(base+'/api/case-runs/'+second.id)).json();assert.equal(stopped.status,'stopped');assert.equal(stopped.cleaned,true);await close('SIGTERM');
  console.log('PASS actual lifecycle: abrupt gateway death -> restart marks interrupted, preserves evidence and cleans owned process; graceful shutdown -> stopped/cleaned, never completed');
}finally{if(child&&child.exitCode===null)await close('SIGTERM');}
