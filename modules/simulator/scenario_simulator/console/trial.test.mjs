import assert from 'node:assert/strict';
import {Readable} from 'node:stream';
import {CaseManager,validateCase} from './case-manager.mjs';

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
console.log('PASS trial isolation, pause/resume, concurrency and formal recording settings');
