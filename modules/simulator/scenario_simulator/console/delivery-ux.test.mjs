import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {build} from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import {compareToolRoot,observeBag} from './topic-observations.mjs';

assert.equal(compareToolRoot({SIM_EBAG_TOOL_ROOT:'/tmp/legacy-ebag-root'}),path.resolve('/tmp/legacy-ebag-root'));
assert.equal(compareToolRoot({SIM_COMPARE_ROOT:'/tmp/new-root',SIM_EBAG_TOOL_ROOT:'/tmp/old-root'}),path.resolve('/tmp/new-root'));
const temp=fs.mkdtempSync(path.join(os.tmpdir(),'pnc-delivery-ux-'));
const oldEnv={...process.env};
try{
  // 用实际 observeBag 调用验证旧变量会进入 PYTHONPATH；Python 由测试替身代替，不解析真实 ebag。
  const compare=path.join(temp,'compare'),dir=path.join(temp,'run'),capture=path.join(temp,'pythonpath');
  fs.mkdirSync(path.join(compare,'ebag_tool'),{recursive:true});fs.writeFileSync(path.join(compare,'ebag_tool','ebag_reader.py'),'# test marker\n');
  fs.mkdirSync(path.join(dir,'recording','ebag'),{recursive:true});
  const bag=Buffer.from('mock bag');fs.writeFileSync(path.join(dir,'recording','ebag','test.ebag'),bag);
  const python=path.join(temp,'fake-python');fs.writeFileSync(python,'#!/bin/sh\nprintf %s "$PYTHONPATH" > "$SIM_TEST_CAPTURE"\nprintf \'%s\' \'{"counts":{"prediction":1,"obstacles":1,"safety_related_obstacles":1},"targets":{}}\'\n');fs.chmodSync(python,0o755);
  Object.assign(process.env,{SIM_COMPARE_PYTHON:python,SIM_TEST_CAPTURE:capture,SIM_EBAG_TOOL_ROOT:compare});delete process.env.SIM_COMPARE_ROOT;
  const report=await observeBag({id:'legacy-env',ebag:{status:'ready',files:[{name:'ebag/test.ebag',size_bytes:bag.length}]}},dir);
  assert.equal(report.counts.obstacles,1);assert(fs.readFileSync(capture,'utf8').split(path.delimiter).includes(compare));

  const {outputFiles}=await build({entryPoints:[new URL('./Observation.tsx',import.meta.url).pathname],bundle:true,format:'esm',platform:'node',write:false,jsx:'automatic',nodePaths:[new URL('../../../safety_guardian/tools/visualizer/web/node_modules',import.meta.url).pathname],logLevel:'silent'});
  const {runEvidence}=await import('data:text/javascript;base64,'+Buffer.from(outputFiles[0].contents).toString('base64'));
  const run={status:'completed',cleaned:true,scene_check:{samples:20,lead_samples:19,targets:[1,2],commands:2},environment:{lead_actions:[{},{}]},ebag:{enabled:true,status:'ready',files:[{name:'ebag/a.ebag',size_bytes:1048576}]}};
  let cards=runEvidence(run,{report:{counts:{prediction:3,obstacles:3,safety_related_obstacles:3},targets:{'1':{only:0,missing_normal:0,missing_safety:0,trajectory:2}}}});
  assert.deepEqual(cards.map(card=>card.id),['execution','scene','ebag','algorithm']);
  assert.equal(cards[0].tone,'success');assert.match(cards[0].lines.join(' '),/已完成/);assert.match(cards[0].lines.join(' '),/容器已清理/);
  assert.equal(cards[1].tone,'success');assert.match(cards[1].lines.join(' '),/2 个/);assert.match(cards[1].lines.join(' '),/2\/2/);
  assert.equal(cards[2].tone,'success');assert.match(cards[2].lines.join(' '),/1.00 MB/);assert.match(cards[2].lines.join(' '),/only=0、missing_normal=0/);
  assert.match(cards[3].lines[0],/交由算法团队判断（本平台不自动判定 PASS\/FAIL）/);
  cards=runEvidence({...run,scene_check:{...run.scene_check,untriggered_lead_actions:{count:1,items:[{action_index:1,reason:'等待事件'}]}}},{report:{counts:{},targets:{'1':{only:1,missing_normal:2,missing_safety:0,trajectory:2}}}});
  assert.equal(cards[1].tone,'warning');assert.match(cards[1].lines.join(' '),/等待事件/);assert.equal(cards[2].tone,'warning');assert.match(cards[2].lines.join(' '),/missing_normal=2/);
  cards=runEvidence({...run,status:'running',cleaned:false,ebag:{enabled:true,status:'recording',files:[]}});
  assert.equal(cards[0].tone,'active');assert.match(cards[0].lines.join(' '),/运行中/);assert.match(cards[0].lines.join(' '),/待清理/);assert.equal(cards[2].tone,'active');
  cards=runEvidence({...run,status:'failed',ebag:{enabled:true,status:'failed',error:'封盘失败',files:[]}});
  assert.equal(cards[0].tone,'error');assert.equal(cards[2].tone,'error');assert.match(cards[2].lines.join(' '),/封盘失败/);
  cards=runEvidence({...run,trial:true,ebag:{enabled:false,status:'disabled',files:[]}});
  assert.match(cards[2].lines.join(' '),/试运行不录包/);
  cards=runEvidence(run,{error:'工具缺失'});assert.equal(cards[2].tone,'warning');assert.match(cards[2].lines.join(' '),/核对失败：工具缺失/);
  console.log('PASS delivery UX: SIM_EBAG_TOOL_ROOT 实际兼容、变量优先级、四态摘要正常/警告/活跃/失败/试运行/核对错误');
}finally{
  for(const key of Object.keys(process.env))if(!(key in oldEnv))delete process.env[key];
  Object.assign(process.env,oldEnv);fs.rmSync(temp,{recursive:true,force:true});
}
