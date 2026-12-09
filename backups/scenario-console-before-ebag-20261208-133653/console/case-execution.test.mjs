import assert from 'node:assert/strict';
const base=process.env.SIM_CASE_TEST_URL;
if(!base)throw new Error('请指定隔离工作台 SIM_CASE_TEST_URL；测试会创建独立运行和保存平台样例');
const pause=ms=>new Promise(r=>setTimeout(r,ms));
async function request(p,method='GET',value){const r=await fetch(base+p,{method,headers:value?{'Content-Type':'application/json'}:undefined,body:value?JSON.stringify(value):undefined});return {status:r.status,data:await r.json()};}
const environment={road:'straight',road_length_m:1000,lane_count:3,lane_width_m:3.75,ego_lane:2,ego_s_m:50,ego_speed_mps:10,with_trailer:false,mass_ton:17.964,control_mode:'p',lead_enabled:false,lead_gap_m:40,lead_speed_mps:10,platoon_speed_kph:36,duration_sec:2,initialization:'cold_start',algorithm_profile:'current_frozen',control:false,safety:false,safety_monitor:false};
const baseline={schema_version:1,id:971,name:'P0_platform_baseline',source_case_id:'',parameters_confirmed:true,notes:'平台功能验证，不是FMEA已确认参数',revision:0,library_pbtxt:'scenario {id:971 name:"P0_platform_baseline"}',environment};
async function finished(id){const limit=Date.now()+180000;while(Date.now()<limit){const result=(await request('/api/case-runs/'+id)).data;if(!['preparing','running','finalizing'].includes(result.status))return result;await pause(200);}throw new Error('independent case timeout');}
async function file(id,name){const r=await fetch(`${base}/api/case-runs/${id}/files/${name}`);assert.equal(r.status,200,name);return await r.text();}
const saved=await request('/api/case-packages','PUT',baseline);
// 可重跑：存在旧样例时先读取其修订，不能绕过并发保护。
if(saved.status===409){const old=(await request('/api/case-packages')).data.find(c=>c.id===baseline.id);baseline.revision=old.revision;assert.equal((await request('/api/case-packages','PUT',baseline)).status,200);}else assert.equal(saved.status,200);
const stored=(await request('/api/case-packages')).data.find(c=>c.id===baseline.id);assert.deepEqual(stored.environment,environment);
assert.equal((await request('/api/case-packages','PUT',{...baseline,revision:0})).status,409);
assert.equal((await request('/api/case-runs','POST',{...baseline,environment:{...environment,initialization:'reset_world'}})).status,400);
assert.equal((await request('/api/case-runs','POST',{...baseline,source_case_id:'PLNTC-09-011-02',parameters_confirmed:false})).status,400);
const concurrent=await Promise.all([request('/api/case-runs','POST',baseline),request('/api/case-runs','POST',baseline)]);
assert.deepEqual(concurrent.map(r=>r.status).sort(),[202,409]);
const first=await finished(concurrent.find(r=>r.status===202).data.run.id);
assert.equal(first.status,'completed',JSON.stringify(first));assert.equal(first.cleaned,true);assert.equal(first.initial_state.speed_mps,10);assert.equal(first.algorithm_result,'not_evaluated');
assert(first.window_counts.planning>0&&first.window_counts.truth>0&&first.window_counts.inputs>0);
assert.deepEqual(first.data_checks.errors,[]);
assert.equal(first.recording.finalized,true);
for(const stream of ['planning','truth','inputs'])assert.equal(first.recording[stream],first.data_checks.counts[stream],stream+' closed stream count');
const effective=JSON.parse(await file(first.id,'effective-config.json'));assert.equal(effective.scenario.ego.init_speed,10);assert.equal(effective.scenario.lane_source.lane_num,3);assert.equal(effective.scenario.lane_source.segment[0].curvature,0);assert.equal(effective.truck.default_mass,17.964);
const software=JSON.parse(await file(first.id,'software.json'));assert(software.files['bin/pavaro'].sha256);assert(Object.keys(software.files).some(k=>k.includes('libplanning_component.so')));
const inputLines=(await file(first.id,'inputs.jsonl')).trim().split('\n').map(JSON.parse);assert(inputLines.some(l=>l.topic==='/data_interface/chassis/vehicle_body'&&l.message.vehicle_mass===17.964));
const monitor=(await request(`/api/case-runs/${first.id}/proxy/api/state`)).data;assert.equal(monitor.read_only_run,true);assert.equal(monitor.run_completed,true);
assert.equal((await request(`/api/case-runs/${first.id}/proxy/api/cmd`,'POST',{type:'RESET_SCENARIO'})).status,409);
const secondCase={...baseline,id:972,name:'P0_torque_trailer_lead',library_pbtxt:'scenario {id:972 name:"P0_torque_trailer_lead" object {id:12 spawn{x_m:55 y_m:3.75} action{type:STATIC_WORLD duration_sec:3 frame:WORLD}}}',environment:{...environment,control_mode:'t',with_trailer:true,mass_ton:25,ego_speed_mps:8,lead_enabled:true,lead_speed_mps:7,platoon_speed_kph:28.8,duration_sec:2,control:true,safety:true,safety_monitor:true}};
const start=await request('/api/case-runs','POST',secondCase);assert.equal(start.status,202);const second=await finished(start.data.run.id);
assert.equal(second.status,'completed',JSON.stringify(second));assert.equal(second.cleaned,true);assert.equal(second.initial_state.with_trailer,true);assert.equal(second.initial_state.platoon_active,true);assert.equal(second.initial_state.speed_mps,8);
assert.equal(second.recording.finalized,true);
for(const stream of ['planning','truth','inputs','control','safety','safety_monitor'])assert.equal(second.recording[stream],second.data_checks.counts[stream],stream+' closed stream count');
for(const stream of ['control','safety','safety_monitor']){assert(second.window_counts[stream]>0,stream);assert((await file(second.id,stream+'.jsonl')).length>0);}
const initial=JSON.parse(await file(second.id,'initial-state.json'));assert.equal(initial.obstacle.find(o=>o.is_lead).v,7);
const pending=await request('/api/case-runs','POST',{...baseline,environment:{...environment,duration_sec:30}});assert.equal(pending.status,202);await request(`/api/case-runs/${pending.data.run.id}/stop`,'POST');const stopped=await finished(pending.data.run.id);assert.equal(stopped.status,'stopped');assert.equal(stopped.cleaned,true);
const invalid=await request('/api/case-runs','POST',{...baseline,library_pbtxt:'scenario {id:971 object{spawn{x_m:nan}}}'});assert.equal(invalid.status,202);const rejected=await finished(invalid.data.run.id);assert.equal(rejected.status,'failed');assert.equal(rejected.cleaned,true);
console.log('PASS complete-case round-trip/revision; unsupported/unconfirmed rejection; concurrent start; empty baseline; real initial speed/straight road/mass; immutable software; torque/trailer/lead + Control/Safety raw outputs; JSONL integrity; readonly monitor; stop cleanup; invalid native case rejection.');
console.log(JSON.stringify({baseline:first.id,torque:second.id,stopped:stopped.id,rejected:rejected.id}));
