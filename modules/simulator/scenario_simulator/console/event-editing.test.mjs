import assert from 'node:assert/strict';
import { build } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
const dir=await mkdtemp(join(tmpdir(),'pnc-event-edit-'));
try{
 const file=join(dir,'library.mjs');
 await build({entryPoints:[new URL('../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts',import.meta.url).pathname],bundle:true,format:'esm',platform:'node',outfile:file,logLevel:'silent'});
 const m=await import(pathToFileURL(file));
 const a=(name,motion,extra={})=>m.actionDefaults({name,motion,...extra});
 const scene={id:1,name:'cut_in_test',category:'test',objects:[m.objectDefaults({id:1,x_m:45,y_m:3.4,actions:[a('稳态行驶','CRUISE',{duration_sec:5,has_speed:true,speed_mode:'ABSOLUTE',absolute_mps:13.889}),a('切入自车道','CUT_IN',{duration_sec:3.4,target_y_m:0}),a('加速稳定','ACCELERATE',{duration_sec:11.6,accel_mps2:1,has_target_speed:true,target_speed_mps:16.667,trigger:m.circleTriggerDefaults({condition:'AFTER',after_object_id:1,after_kind:'segment_done',after_segment:1})})]})]};
 const text=m.virtualSceneToPbTxt(scene),restored=m.parseVirtualSceneLibraryPbTxt(text).scenarios[0];
 assert.deepEqual(m.objectActions(restored.objects[0]).map(a=>a.name),['稳态行驶','切入自车道','加速稳定']);
 assert.equal(m.objectActions(restored.objects[0])[2].trigger.after_segment,1);
 assert.doesNotThrow(()=>m.parseVirtualSceneLibraryPbTxt(text.replace(/# console_event_names[^\n]+/,'# console_event_names 1 1: invalid')));
 const reordered=m.remapSceneEvents(scene,1,[1,0,2]);assert.equal(m.objectActions(reordered.objects[0])[2].trigger.after_segment,0);
 assert.throws(()=>m.remapSceneEvents(scene,1,[0,2,1]),/后续/);
 assert.throws(()=>m.remapSceneEvents(scene,1,[0,2]),/依赖/);
 const control=m.deriveNeighborControl(scene,2);assert.equal(control.id,2);assert.equal(m.objectActions(scene.objects[0])[1].motion,'CUT_IN');assert.equal(m.objectActions(control.objects[0])[1].motion,'CONSTANT_VELOCITY');
 for(const t of [0,4.9,5.1,6.7,8.5,10,15,19]){
   const left=m.simulateVirtualScene(scene,16.667,t).objects[0],right=m.simulateVirtualScene(control,16.667,t).objects[0];
   assert.ok(Math.abs(left.x-right.x)<1e-7,'longitudinal position must match at '+t);
   assert.ok(Math.abs(left.speed-right.speed)<1e-7,'longitudinal speed must match at '+t);
   assert.ok(Math.abs(right.y-3.4)<1e-7,'control remains in neighboring lane');
 }
 assert.throws(()=>m.deriveNeighborControl(control,3),/一个切入/);
 console.log('PASS: label persistence, malformed metadata, dependency remapping and invalid edits, paired longitudinal invariance, original preserved.');
}finally{await rm(dir,{recursive:true,force:true});}
