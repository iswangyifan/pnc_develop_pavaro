import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {Readable} from 'node:stream';
import {CaseManager,validateCase} from './case-manager.mjs';
import {freezeSoftware,freezeSoftwareAsync,prewarmSoftwareCache} from './frozen-software.mjs';

// Exercise the HTTP contract without acquiring a controller lock or spawning a worker.
const id='11223344-1234-5678-1234-000000000000';
const input={schema_version:1,id:1,name:'trial',library_pbtxt:'scenario { id:1 }',source_case_id:'draft',parameters_confirmed:false,notes:'',revision:0,
  environment:{road:'straight',road_length_m:3000,lane_count:3,lane_width_m:3.75,ego_lane:2,ego_s_m:50,ego_speed_mps:10,with_trailer:false,mass_ton:40,control_mode:'t',lead_enabled:true,lead_gap_m:60,lead_speed_mps:10,platoon_speed_kph:60,duration_sec:10,initialization:'cold_start',algorithm_profile:'current_frozen',control:true,safety:true,safety_monitor:true,record_ebag:true}};
const scheduled=lead_actions=>validateCase({...input,environment:{...input.environment,lead_actions}});
const stop={at:2,speed_kph:0},resume={at:5,speed_kph:60};
assert.deepEqual(scheduled([stop,resume]).environment.lead_actions,[stop,resume]);
for(const invalid of [[resume,stop],[stop,stop],[{...stop,at:10}],[{...stop,speed_kph:-1}],[{...stop,at:'2'}]])
  assert.throws(()=>scheduled(invalid),/领航/);
assert.throws(()=>validateCase({...input,environment:{...input.environment,lead_enabled:false,lead_actions:[stop]}}),/领航/);
assert.equal(validateCase({...input,environment:{...input.environment,max_speed_limit_kph:65}}).environment.max_speed_limit_kph,65);
for(const badLimit of [0,4,131,'80',NaN])
  assert.throws(()=>validateCase({...input,environment:{...input.environment,max_speed_limit_kph:badLimit}}),/max_speed_limit_kph/);
const commands=[];
const manager=Object.assign(Object.create(CaseManager.prototype),{
  jobs:new Map(),event(){},public:j=>j,
  startRun(c,q,trial){const job={id,trial,status:'running',origin:'isolated',environment:c.environment};this.jobs.set(id,job);this.active=id;return {job};},
  async fetchWorker(job,url,options){assert.equal(job.origin,'isolated');assert.equal(url,'/api/cmd');commands.push(JSON.parse(options.body));return {ok:true};}
});
async function post(path){
  const req=Readable.from([Buffer.from(JSON.stringify(input))]);req.method='POST';
  const res={writeHead(n){this.status=n;},end(s){this.body=JSON.parse(s);}};
  await manager.handle(req,res,{pathname:'/api/'+path});return res;
}
assert.equal((await post('case-runs')).status,400);
const trial=await post('case-trials');
assert.equal(trial.status,202);
assert.deepEqual(trial.body.run.environment,{...input.environment,record_ebag:false});
assert.equal((await post('case-trials')).status,409);
const prefix='case-runs/'+id+'/';
for(const action of ['pause','resume'])assert.equal((await post(prefix+action)).status,200);
assert.deepEqual(commands,[{type:'SET_PAUSED',value:1},{type:'SET_PAUSED',value:0}]);
manager.jobs.get(id).status='completed';
assert.equal((await post(prefix+'pause')).status,409);
manager.active=null;input.parameters_confirmed=true;
const formal=await post('case-runs');
assert.equal(formal.body.run.environment.record_ebag,true);
assert.equal((await post(prefix+'pause')).status,409);
assert.equal(commands.length,2);

// 1. Verify /proxy/api/state reuses fresh in-memory job.last_state without hammering worker HTTP
let stateFetchCount=0;
const proxyManager=Object.assign(Object.create(CaseManager.prototype),{
  jobs:new Map([[id,{id,trial:true,status:'running',origin:'isolated',last_state:{elapsed_sec:3.2,ego:{x:100,v:15}},last_state_at:Date.now()}]]),
  async fetchWorker(job,url){stateFetchCount++;return {elapsed_sec:3.5,ego:{x:105,v:15}};},
});
async function getProxy(pathname){
  const req=Readable.from([]);req.method='GET';
  const res={writeHead(n){this.status=n;},end(s){this.body=JSON.parse(s);}};
  await proxyManager.handle(req,res,{pathname});return res;
}
const freshState=await getProxy('/api/case-runs/'+id+'/proxy/api/state');
assert.equal(freshState.status,200);
assert.equal(freshState.body.elapsed_sec,3.2);
assert.equal(freshState.body.read_only_run,true);
assert.equal(stateFetchCount,0,'新鲜内存态不应重复穿透容器 HTTP');
proxyManager.jobs.get(id).last_state_at=Date.now()-1000;
const staleState=await getProxy('/api/case-runs/'+id+'/proxy/api/state');
assert.equal(staleState.status,200);
assert.equal(staleState.body.elapsed_sec,3.5);
assert.equal(stateFetchCount,1,'过期内存态应回退拉取容器 HTTP');

assert.throws(()=>validateCase({...input,library_pbtxt:'scenario { id:1 object { id:1 circle_trigger { condition: RELATIVE } } }'}),/至少需要一条相对条件/);

// 2. Verify prewarmSoftwareCache + freezeSoftwareAsync parity with sync freezeSoftware
const tmp=fs.mkdtempSync(path.join(os.tmpdir(),'pnc-freeze-async-'));
try{
  const fakeBase=path.join(tmp,'base'),fakeBuild=path.join(tmp,'modules/simulator/scenario_simulator'),fakeRoot=path.join(tmp,'root');
  fs.mkdirSync(path.join(fakeBase,'bin'),{recursive:true});
  fs.mkdirSync(path.join(fakeBase,'lib'),{recursive:true});
  fs.mkdirSync(fakeBuild,{recursive:true});
  fs.writeFileSync(path.join(fakeBase,'bin','pavaro'),'pavaro-bin');
  fs.writeFileSync(path.join(fakeBase,'lib','libplanning_component.so'),'plan-so');
  fs.writeFileSync(path.join(fakeBuild,'libscenario_simulator_component.so.0.1'),'sim-so');
  fs.writeFileSync(path.join(fakeBuild,'scene_case_setup'),'setup-bin');
  const proto=path.join(tmp,'modules/common/proto');
  fs.mkdirSync(proto,{recursive:true});
  fs.writeFileSync(path.join(fakeBase,'lib/libpnc_proto.so.0.1'),'installed');
  fs.writeFileSync(path.join(proto,'libpnc_proto.so.0.1'),'built');
  const pre=await prewarmSoftwareCache(fakeRoot,fakeBase,fakeBuild);
  assert.equal(pre.skipped,false);
  assert.ok(fs.existsSync(path.join(fakeRoot,'_software','index.json')));
  const rtAsync=path.join(tmp,'rt-async'),rtSync=path.join(tmp,'rt-sync');
  const mAsync=await freezeSoftwareAsync(fakeRoot,fakeBase,rtAsync,fakeBuild);
  const mSync=freezeSoftware(fakeRoot,fakeBase,rtSync,fakeBuild);
  assert.deepEqual(mAsync,mSync,'异步软件快照清单必须与同步版逐字段一致');
  assert.equal(fs.readFileSync(path.join(rtAsync,'lib/libpnc_proto.so.0.1'),'utf8'),'built');
  assert.equal(fs.readFileSync(path.join(fakeBase,'lib/libpnc_proto.so.0.1'),'utf8'),'installed');
  assert.equal(fs.statSync(path.join(rtAsync,'bin','pavaro')).ino,fs.statSync(path.join(rtSync,'bin','pavaro')).ino,'硬链接应命中同一只读缓存 inode');
}finally{fs.rmSync(tmp,{recursive:true,force:true});}

console.log('PASS trial isolation, pause/resume, concurrency, memory proxy cache, async prewarm and formal recording settings');
