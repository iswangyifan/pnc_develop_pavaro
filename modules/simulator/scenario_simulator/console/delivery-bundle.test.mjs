import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import http from 'node:http';
import crypto from 'node:crypto';
import {spawn} from 'node:child_process';
import {fileURLToPath} from 'node:url';

const repo=path.resolve(fileURLToPath(new URL('.',import.meta.url)),'../../../..');
fs.mkdirSync(path.join(repo,'tmp'),{recursive:true});
const results=fs.mkdtempSync(path.join(repo,'tmp','delivery-bundle-test-'));
process.env.SIM_CASE_RESULTS=results;
const {CaseManager}=await import('./case-manager.mjs');
const manager=new CaseManager();await manager.ready;
let server;
function tar(args,input){
  return new Promise((resolve,reject)=>{
    const child=spawn('tar',args,{stdio:['pipe','pipe','pipe']}),chunks=[];let error='';
    child.stdout.on('data',chunk=>chunks.push(chunk));child.stderr.on('data',chunk=>error+=chunk);
    child.on('error',reject);child.on('close',code=>code?reject(new Error(error||`tar exit ${code}`)):resolve(Buffer.concat(chunks)));
    child.stdin.end(input);
  });
}
function job(id,status){
  return {id,scene_id:913,name:'TASK04_交付测试',source_case_id:'L4-TASK04',status,cleaned:true,created_at:'2026-12-16T01:00:00.000Z',finished_at:status==='completed'?'2026-12-16T01:00:20.000Z':undefined,
    requested_duration_sec:20,elapsed_sec:20,environment:{road:'straight',lane_count:3,lane_width_m:3.75,ego_speed_mps:60/3.6,with_trailer:true,mass_ton:40,control_mode:'t',control:true,safety:true,safety_monitor:true,lead_enabled:true,lead_gap_m:100,lead_speed_mps:60/3.6,lead_actions:[{at:5}],duration_sec:20},
    scene_check:{samples:200,lead_samples:199,targets:[1,2],commands:0,untriggered_lead_actions:{count:1,items:[{action_index:0,action_type:'speed',trigger:'time',reason:'运行结束时仍在等待'}]}},
    ebag:{enabled:true,status:'ready',files:[]}};
}
try{
  const completed=job(crypto.randomUUID(),'completed'),dir=path.join(results,completed.id);
  fs.mkdirSync(path.join(dir,'recording','ebag'),{recursive:true});
  fs.writeFileSync(path.join(dir,'case.json'),JSON.stringify({id:913,name:completed.name}));
  fs.writeFileSync(path.join(dir,'effective-config.json'),'{"truck":{}}');
  fs.writeFileSync(path.join(dir,'events.jsonl'),'{"type":"run_finished"}\n');
  fs.writeFileSync(path.join(dir,'summary.json'),'{"status":"completed"}');
  const bag=Buffer.from('mock-ebag-for-archive-test');fs.writeFileSync(path.join(dir,'recording','ebag','case_record.ebag'),bag);
  completed.ebag.files=[{name:'ebag/case_record.ebag',size_bytes:bag.length,sha256:crypto.createHash('sha256').update(bag).digest('hex')}];
  const active=job(crypto.randomUUID(),'running');active.ebag={enabled:true,status:'recording',files:[]};
  manager.jobs.set(completed.id,completed);manager.jobs.set(active.id,active);manager.active=active.id;
  server=http.createServer((req,res)=>void manager.handle(req,res,new URL(req.url,'http://localhost')));
  await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
  const base=`http://127.0.0.1:${server.address().port}`;
  const blocked=await fetch(`${base}/api/case-runs/${active.id}/delivery-bundle`);
  assert.equal(blocked.status,409);assert.match((await blocked.json()).message,/结束后才能导出/);
  const response=await fetch(`${base}/api/case-runs/${completed.id}/delivery-bundle`);
  assert.equal(response.status,200);assert.equal(response.headers.get('content-type'),'application/gzip');
  assert.equal(response.headers.get('content-disposition'),`attachment; filename="delivery-913-${completed.id.slice(0,8)}.tar.gz"`);
  const archive=Buffer.from(await response.arrayBuffer());
  const entries=(await tar(['-tzf','-'],archive)).toString('utf8').trim().split('\n').sort();
  assert.deepEqual(entries,['case.json','effective-config.json','events.jsonl','recording/ebag/case_record.ebag','summary.json','场景说明.md'].sort());
  const description=(await tar(['-xOzf','-','场景说明.md'],archive)).toString('utf8');
  assert.match(description,/TASK04_交付测试/);assert.match(description,/L4-TASK04/);assert.match(description,/未触发领航动作：1 个/);
  assert.match(description,/不代表算法 PASS，算法表现由算法团队评判/);
  assert.deepEqual(await tar(['-xOzf','-','recording/ebag/case_record.ebag'],archive),bag);
  assert.equal((await tar(['-xOzf','-','case.json'],archive)).toString(),JSON.stringify({id:913,name:completed.name}));
  console.log('PASS delivery-bundle: 活跃任务 409；tar.gz 流式下载；说明/快照/事件/摘要/ebag 归档内容与文件名验证');
}finally{
  if(server)await new Promise(resolve=>server.close(resolve));
  await manager.shutdown();fs.rmSync(results,{recursive:true,force:true});
}
