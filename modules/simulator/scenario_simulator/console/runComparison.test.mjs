import assert from 'node:assert/strict';
import {build} from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import {observeBag} from './topic-observations.mjs';

const {outputFiles}=await build({entryPoints:[new URL('./comparisonData.ts',import.meta.url).pathname],bundle:true,format:'esm',platform:'node',write:false});
const {relative,loadComparison}=await import('data:text/javascript;base64,'+Buffer.from(outputFiles[0].contents).toString('base64'));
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
console.log('PASS rear axle, rotation, paused frames, gaps, events, absent geometry and disabled bag');
