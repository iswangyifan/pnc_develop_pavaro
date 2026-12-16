import assert from 'node:assert/strict';
import {build} from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import {observeBag} from './topic-observations.mjs';
import {buildLeadPreview,sampleLeadPreview} from './lead-actions.mjs';

const {outputFiles}=await build({entryPoints:[new URL('./comparisonData.ts',import.meta.url).pathname],bundle:true,format:'esm',platform:'node',write:false});
const {relative,loadComparison,buildLeadComparisonPreview,expectedLeadPosition}=await import('data:text/javascript;base64,'+Buffer.from(outputFiles[0].contents).toString('base64'));
const templateBuild=await build({entryPoints:[new URL('./fmeaTemplates.ts',import.meta.url).pathname],bundle:true,format:'esm',platform:'node',write:false});
const templates=await import('data:text/javascript;base64,'+Buffer.from(templateBuild.outputFiles[0].contents).toString('base64'));
const ego={x:10,y:20,theta:Math.PI/2};
const p=relative(ego,{x:7,y:30},2);
assert.ok(Math.abs(p.x-12)<1e-8&&Math.abs(p.y-3)<1e-8);
const event={elapsed_sec:1,object_id:1,kind:'segment_done',segment_index:0};
const object={id:1000001,x:7,y:30};
const frame=(elapsed_sec,paused,obstacle,scene_event=[])=>JSON.stringify({message:{elapsed_sec,paused,obstacle,scene_event,ego}});
const files={
  'effective-config.json':JSON.stringify({truck:{tractor_config:{length:6,back_overhang_length:1}}}),
  'case.json':JSON.stringify({id:1,environment:{road:'straight',ego_speed_mps:10},library_pbtxt:'scenario { id:1 name:"test" object { id:1 spawn { x_m:12 y_m:3 } } }'}),
  'truth.jsonl':[frame(0,true,[]),frame(.1,false,[object]),frame(.2,false,[]),frame(1,false,[object],[event]),frame(1,true,[],[event])].join('\n')
};
const previous=globalThis.fetch;
try{
  globalThis.fetch=async url=>new Response(files[url.split('/').at(-1)]);
  const data=await loadComparison('/run',new AbortController().signal);
  assert.deepEqual(data.events,[event]);
  assert.equal(data.targets[0].id,1000001);
  assert.deepEqual(data.compare(1000001).map(s=>s.actual),[p,undefined,p]);
  files['effective-config.json']='{}';
  await assert.rejects(loadComparison('/run',new AbortController().signal),/后轴/);
  await assert.rejects(observeBag({ebag:{status:'disabled'}},'/tmp'),/已封包/);
}finally{globalThis.fetch=previous;}
const baseEnvironment={road:'straight',road_length_m:3000,lane_count:3,lane_width_m:3.75,ego_lane:2,ego_s_m:50,ego_speed_mps:70/3.6,with_trailer:true,mass_ton:40,control_mode:'t',lead_enabled:true,lead_actions:[],lead_gap_m:110,lead_speed_mps:75/3.6,platoon_speed_kph:75,duration_sec:28,initialization:'cold_start',algorithm_profile:'current_frozen',control:true,safety:true,safety_monitor:true,record_ebag:false};
for(const templateId of ['platoon_lead_lane_change','platoon_lane_change_merge']){
  const generated=templates.buildSceneFromTemplate(templateId,{},{});
  const environment={...baseEnvironment,...generated.environmentPatch};
  const comparisonPreview=buildLeadComparisonPreview(generated.scene,environment);
  const expected=expectedLeadPosition(comparisonPreview,10);
  assert.ok(Number.isFinite(expected.x),templateId+' 第 10 s 纵距不得为 NaN');
  assert.ok(Math.abs(expected.y-3.75)<1e-9,templateId+' 第 10 s 横向应完成到 3.75 m');
  const editorSample=sampleLeadPreview(buildLeadPreview(environment),10);
  assert.deepEqual(expected,{x:editorSample.x,y:editorSample.y},templateId+' 运行核对与编辑器必须复用同一轨迹');
}
console.log('PASS rear axle, rotation, paused frames, gaps, events, S04/S05 lead comparison, absent geometry and disabled bag');
