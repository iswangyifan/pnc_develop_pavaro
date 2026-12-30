import {transitionError,transitionOsm} from './lane-transition.mjs';
import fs from 'node:fs';
import path from 'node:path';
import http from 'node:http';
import crypto from 'node:crypto';
import os from 'node:os';
import { execFile, spawn } from 'node:child_process';
import { promisify } from 'node:util';
import { fileURLToPath } from 'node:url';
import readline from 'node:readline';
import { freezeSoftwareAsync, prewarmSoftwareCache } from './frozen-software.mjs';
import {observeBag} from './topic-observations.mjs';
import {validateLeadActions,normalizeLeadAction,leadActionCommand,isLeadActionReady,findLeadActionSceneEvent,findInvalidLeadActionDependencies,collectUntriggeredLeadActions} from './lead-actions.mjs';
import {parseCaseScene} from './scene-event-times.mjs';
import {ALL_ROAD_TYPES,isOsmRoad,resolveOsmRoadConfig,buildProceduralSegments,totalProceduralLength,defaultRoadSpeedLimitKph} from './road-models.mjs';
import {buildCompactObjectCheck,buildRunOverlay} from './scene-validity.mjs';

const exec=promisify(execFile),here=fileURLToPath(new URL('.',import.meta.url));
const repo=path.resolve(here,'../../../..');
const base=path.resolve(process.env.SIM_CASE_BASE??path.join(repo,'output/acu-linux-x86_64/debug/pnc'));
const root=path.resolve(process.env.SIM_CASE_RESULTS??path.join(repo,'outputs/pnc_case_runs'));
// The generic build symlink may point to a J6 cross-build while x86 tests run.
const build=path.resolve(process.env.SIM_CASE_NATIVE_BUILD??path.join(repo,'build_acu-linux-x86_64/pavaro_alog/build/modules/simulator/scenario_simulator'));
const files={'planning.jsonl':'recording/planning.jsonl','control.jsonl':'recording/control.jsonl','safety.jsonl':'recording/safety.jsonl','safety_monitor.jsonl':'recording/safety_monitor.jsonl','truth.jsonl':'recording/truth.jsonl','inputs.jsonl':'recording/inputs.jsonl','case.json':'case.json','effective-config.json':'effective-config.json','initial-state.json':'initial-state.json','last-state.json':'last-state.json','events.jsonl':'events.jsonl','summary.json':'summary.json','software.json':'software.json','planning.log':'runtime/log/pnc.planning.log','runtime.log':'runtime/log/pnc.log'};
files['diagnostic.log']='diagnostic.log';
files['loaded-software.json']='loaded-software.json';
const development=process.env.SIM_CASE_DEV_CONTAINER??`x86_dev_${path.basename(repo)}_container`;
const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));
const json=(res,data,status=200)=>{res.writeHead(status,{'Content-Type':'application/json; charset=utf-8','Cache-Control':'no-store'});res.end(JSON.stringify(data));};
const write=(file,data)=>{fs.mkdirSync(path.dirname(file),{recursive:true});const tmp=file+'.'+crypto.randomUUID()+'.tmp';fs.writeFileSync(tmp,typeof data==='string'?data:JSON.stringify(data,null,2));fs.renameSync(tmp,file);};
const writeAsync=async (file,data)=>{await fs.promises.mkdir(path.dirname(file),{recursive:true});const tmp=file+'.'+crypto.randomUUID()+'.tmp';await fs.promises.writeFile(tmp,typeof data==='string'?data:JSON.stringify(data,null,2));await fs.promises.rename(tmp,file);};
const hash=file=>crypto.createHash('sha256').update(fs.readFileSync(file)).digest('hex');
const quote=s=>"'"+s.replaceAll("'","'\\''")+"'";
const containerPath=file=>{const relative=path.relative(repo,file);if(relative.startsWith('..')||path.isAbsolute(relative))throw new Error('用例文件必须位于仓库内');return '/workspace/'+relative.split(path.sep).join('/');};
const command=async args=>(await exec('docker',args,{timeout:60000,maxBuffer:1024*1024})).stdout.trim();
const body=async req=>{const chunks=[];let bytes=0;for await(const chunk of req){bytes+=chunk.length;if(bytes>1024*1024)throw new Error('完整用例超过 1 MiB');chunks.push(chunk);}return JSON.parse(Buffer.concat(chunks).toString('utf8'));};
const activeRun=job=>['preparing','running','stopping','finalizing'].includes(job.status);
const markdown=value=>String(value??'—').replace(/[\r\n]+/g,' ');
export function deliveryDescription(job){
  const e=job.environment??{},check=job.scene_check,targets=check?.targets??[],bags=job.ebag?.files??[];
  const lines=[
    '# 场景交付说明','',
    '## 任务信息','',
    `- 场景名称：${markdown(job.name)}`,
    `- 场景 ID：#${markdown(job.scene_id)}`,
    `- 来源用例：${markdown(job.source_case_id||'无（平台样例）')}`,
    `- 运行 ID：${markdown(job.id)}`,
    `- 运行类型：${job.trial?'试运行':'正式运行'}`,
    `- 运行状态：${markdown(job.status)}`,
    `- 创建时间：${markdown(job.created_at)}`,
    `- 结束时间：${markdown(job.finished_at)}`,'',
    '## 环境关键参数','',
    `- 道路 / 车道：${markdown(e.road)}${isOsmRoad(e.road)?` (${markdown(resolveOsmRoadConfig(e).file)})`:` / ${markdown(e.lane_count)} 车道，宽 ${markdown(e.lane_width_m)} m`}，限速 ${markdown(Number.isFinite(e.max_speed_limit_kph)?e.max_speed_limit_kph:defaultRoadSpeedLimitKph(e))} km/h`,
    `- 自车：初速 ${markdown(Number.isFinite(e.ego_speed_mps)?(e.ego_speed_mps*3.6).toFixed(1):undefined)} km/h，${e.with_trailer?'带挂':'无挂'}，质量 ${markdown(e.mass_ton)} t`,
    `- 控制模型：${markdown(e.control_mode)}；Control / Safety / SafetyMonitor：${e.control?'开':'关'} / ${e.safety?'开':'关'} / ${e.safety_monitor?'开':'关'}`,
    `- 领航车：${e.lead_enabled?`启用，初始间距 ${markdown(e.lead_gap_m)} m，初速 ${markdown(Number.isFinite(e.lead_speed_mps)?(e.lead_speed_mps*3.6).toFixed(1):undefined)} km/h`:'未启用'}`,
    `- 请求仿真时长：${markdown(job.requested_duration_sec??e.duration_sec)} s；实际仿真时长：${markdown(job.elapsed_sec)} s`,'',
    '## 场景抽样与领航动作','',
  ];
  if(e.lane_transition){
    const t=e.lane_transition;
    lines.push(`- ${t.side==='left'?'左':'右'}侧车道自前方 ${t.start_m} m 起，经过 ${t.length_m} m ${t.end_width_m===0?'消失':'收窄至 '+t.end_width_m+' m'}`);
  }
  if(check){
    lines.push(`- 仿真状态抽样：${check.samples??0} 帧；普通目标 ${targets.length} 个${targets.length?`（ID ${targets.join('、')}）`:''}`);
    lines.push(`- 领航车抽样：${check.lead_samples??0} 帧；已下发动作 ${check.commands??0} 个`);
    const pending=check.untriggered_lead_actions;
    if(pending?.count){
      lines.push(`- 未触发领航动作：${pending.count} 个`);
      for(const item of pending.items??[])lines.push(`  - 动作 #${item.action_index+1}（${markdown(item.action_type)} / ${markdown(item.trigger)}）：${markdown(item.reason)}`);
    }else lines.push('- 未记录未触发领航动作');
  }else lines.push('- 本任务没有场景抽样记录');
  lines.push('','## ebag 录包','');
  if(job.ebag?.status==='ready'){
    lines.push(`- 状态：ready；文件 ${bags.length} 个，总大小 ${(bags.reduce((sum,file)=>sum+file.size_bytes,0)/1048576).toFixed(2)} MB`);
    for(const file of bags)lines.push(`  - recording/${markdown(file.name)}（${file.size_bytes} bytes，SHA256 ${markdown(file.sha256)}）`);
  }else lines.push(`- 状态：${markdown(job.ebag?.status??'disabled')}${job.ebag?.error?`；${markdown(job.ebag.error)}`:''}`);
  lines.push('','## 评价边界','','执行完成仅表示仿真与录包状态，不代表算法 PASS，算法表现由算法团队评判。','本交付包用于场景复现和证据核对，不包含平台自动算法结论。','');
  return lines.join('\n');
}
function deliveryEntries(job,dir){
  const entries=[];
  for(const name of ['case.json','effective-config.json','events.jsonl','summary.json']){
    const source=path.join(dir,name);if(fs.existsSync(source)&&fs.lstatSync(source).isFile())entries.push({name,source});
  }
  if(job.ebag?.status==='ready'){
    const root=path.join(dir,'recording','ebag');
    const visit=folder=>{
      if(!fs.existsSync(folder))return;
      for(const entry of fs.readdirSync(folder,{withFileTypes:true})){
        const source=path.join(folder,entry.name);
        if(entry.isDirectory())visit(source);
        else if(entry.isFile()&&entry.name.endsWith('.ebag'))entries.push({name:path.relative(dir,source).split(path.sep).join('/'),source});
      }
    };
    visit(root);
  }
  return entries.sort((a,b)=>a.name.localeCompare(b.name));
}
function strictKeys(value,keys,name){if(!value||typeof value!=='object'||Array.isArray(value))throw new Error(name+'格式错误');for(const key of Object.keys(value))if(!keys.includes(key))throw new Error(name+'包含当前未支持的字段 '+key);}
export function requireCurrentScene(c, libraryFile) {
  if (!libraryFile) return;
  const saved = parseCaseScene(c.library_pbtxt, c.id);
  const current = parseCaseScene(fs.readFileSync(libraryFile, 'utf8'), c.id);
  if (JSON.stringify(current) !== JSON.stringify(saved)) {
    throw new Error('场景 #' + c.id + ' 与磁盘场景库版本不一致。请核对事件和参数，点击「保存用例快照」后重新运行。');
  }
}

export function validateCase(c){
  strictKeys(c,['schema_version','id','name','source_case_id','parameters_confirmed','notes','revision','library_pbtxt','environment'],'case');
  if(c.schema_version!==1||!Number.isInteger(c.id)||c.id<=0||typeof c.name!=='string'||!c.name.trim()||c.name.length>120)throw new Error('用例版本、ID 或名称无效');
  if(typeof c.library_pbtxt!=='string'||c.library_pbtxt.length===0||Buffer.byteLength(c.library_pbtxt)>900000)throw new Error('缺少合法场景库快照');
  if(typeof c.source_case_id!=='string'||c.source_case_id.length>100||typeof c.notes!=='string'||c.notes.length>4000||typeof c.parameters_confirmed!=='boolean')throw new Error('用例来源、参数确认或备注无效');
  const e=c.environment;
  strictKeys(e,['road','lane_transition','road_length_m','lane_count','lane_width_m','max_speed_limit_kph','ego_lane','ego_s_m','ego_speed_mps','with_trailer','mass_ton','control_mode','lead_enabled','lead_actions','lead_gap_m','lead_speed_mps','platoon_speed_kph','duration_sec','initialization','algorithm_profile','control','safety','safety_monitor','record_ebag','osm_map','ego_init_x','ego_init_y','ego_init_heading','curve_entry_m','curve_radius_m','curve_angle_deg','curve_direction','curve_mid_m','curve_exit_m'],'environment');
  if(e.lane_transition)strictKeys(e.lane_transition,['side','start_m','length_m','end_width_m'],'lane_transition');
  if(transitionError(e))throw new Error(transitionError(e));
  if(e.lead_actions!==undefined)validateLeadActions(e.lead_actions,e.duration_sec,e.lead_enabled);
  // 入口统一解析，直接提交快照也能在冷启动前拒绝无效的触发组合。
  const scene=parseCaseScene(c.library_pbtxt,c.id);
  if(e.lead_actions?.some(action=>action?.trigger==='after_object_event')){
    const invalid=findInvalidLeadActionDependencies(e.lead_actions,scene);
    if(invalid.length)throw new Error(invalid.map(item=>item.reason).join('；'));
  }
  const numeric={road_length_m:[200,10000],lane_count:[1,6],lane_width_m:[2.5,5],ego_lane:[1,6],ego_s_m:[0,5000],ego_speed_mps:[0,100/3.6],mass_ton:[1,100],lead_gap_m:[8,200],lead_speed_mps:[0,100/3.6],platoon_speed_kph:[0,100],duration_sec:[1,600]};
  for(const [key,[min,max]] of Object.entries(numeric))if(typeof e[key]!=='number'||!Number.isFinite(e[key])||e[key]<min||e[key]>max)throw new Error(key+` 必须在 ${min}–${max} 范围内`);
  if(e.max_speed_limit_kph!==undefined&&(typeof e.max_speed_limit_kph!=='number'||!Number.isFinite(e.max_speed_limit_kph)||e.max_speed_limit_kph<5||e.max_speed_limit_kph>130))throw new Error('max_speed_limit_kph 必须在 5–130 范围内');
  const optionalNumeric={curve_entry_m:[20,2000],curve_radius_m:[15,1500],curve_angle_deg:[15,270],curve_mid_m:[0,1000],curve_exit_m:[50,5000]};
  for(const [key,[min,max]] of Object.entries(optionalNumeric))if(e[key]!==undefined&&(typeof e[key]!=='number'||!Number.isFinite(e[key])||e[key]<min||e[key]>max))throw new Error(key+` 必须在 ${min}–${max} 范围内`);
  if(e.curve_direction!==undefined&&!['left','right'].includes(e.curve_direction))throw new Error('curve_direction 必须为 left 或 right');
  if(e.osm_map!==undefined&&(typeof e.osm_map!=='string'||!/^[A-Za-z0-9_.-]+\.osm$/.test(e.osm_map)))throw new Error('osm_map 必须是合法的 .osm 文件名');
  for(const key of ['ego_init_x','ego_init_y','ego_init_heading'])if(e[key]!==undefined&&(typeof e[key]!=='number'||!Number.isFinite(e[key])))throw new Error(key+' 必须是有限数值');
  if(!Number.isInteger(e.lane_count)||!Number.isInteger(e.ego_lane)||e.ego_lane>e.lane_count)throw new Error('起始车道不在道路范围内');
  for(const key of ['with_trailer','lead_enabled','control','safety','safety_monitor'])if(typeof e[key]!=='boolean')throw new Error(key+'必须明确选择');
  if(e.record_ebag!==undefined&&typeof e.record_ebag!=='boolean')throw new Error('record_ebag 必须为布尔值');
  if(!ALL_ROAD_TYPES.includes(e.road)||!['p','k','t'].includes(e.control_mode))throw new Error('不支持的道路或控制模式');
  if(e.initialization!=='cold_start')throw new Error('P0 仅支持独立冷启动，不会静默替换初始化策略');
  if(e.algorithm_profile!=='current_frozen')throw new Error('P0 仅支持当前已安装算法配置快照');
  if(e.control_mode!=='p'&&!e.control)throw new Error('运动学/扭矩模式必须启用 Control');
  if(e.road==='straight'&&e.ego_s_m+e.duration_sec*100/3.6+100>e.road_length_m)throw new Error('直道长度不足以覆盖运行时长，请增加长度或缩短时长');
  if((e.road==='curve'||e.road==='s_curve')&&e.ego_s_m+100>totalProceduralLength(e))throw new Error('弯道总长不足以覆盖起始里程，请增加直道/弯道长度');
  return structuredClone(c);
}

// 关闭句柄不代表留证完整；保护触发后必须保留明确的不完整状态。
export function requireRecording(status,{final=false}={}){
  if(status?.error||(status?.complete===false&&final)||!status||
     (final?!status.finalized:!status.enabled)){
    const error=new Error(status?.error||'录制未开启或已提前停止，留证不完整');
    error.code='RECORDING_INCOMPLETE';throw error;
  }
  return status;
}

export class CaseManager {
  jobs=new Map();active=null;defaultsPromise=null;tasks=new Map();closing=false;queues=new Map();activeQueue=null;
  constructor(options={}){
    this.libraryFile=options.libraryFile;
    this.onPackageSaved=typeof options?.onPackageSaved==='function'?options.onPackageSaved:null;
    fs.mkdirSync(path.join(root,'saved'),{recursive:true});
    this.lock=path.join(root,'.controller.lock');this.nonce=crypto.randomUUID();
    try{fs.mkdirSync(this.lock);}catch(error){
      if(error.code!=='EEXIST')throw error;
      const ownerFile=path.join(this.lock,'owner.json');
      if(!fs.existsSync(ownerFile))throw new Error('结果目录控制器锁尚未完成，请稍后重试');
      const owner=JSON.parse(fs.readFileSync(ownerFile));
      if(!Number.isInteger(owner.pid)||owner.pid<=0)throw new Error('控制器锁异常，未覆盖');
      let alive=true;try{process.kill(owner.pid,0);}catch(error){if(error.code==='ESRCH')alive=false;}
      if(alive)throw new Error('该结果目录已有控制器运行（PID '+owner.pid+'），请使用已有入口或另设结果目录');
      fs.renameSync(this.lock,this.lock+'.stale-'+crypto.randomUUID());fs.mkdirSync(this.lock);
    }
    write(path.join(this.lock,'owner.json'),{pid:process.pid,nonce:this.nonce});
    this.ready=this.recover();
    if(options?.prewarm&&process.env.SIM_DISABLE_PREWARM!=='1'){
      this.prewarmTask=prewarmSoftwareCache(root,base,build,{shouldStop:()=>this.closing}).catch(error=>{console.error('软件缓存预热未完成：',error instanceof Error?error.message:error);});
    }
  }
  async recover(){
    for(const id of fs.readdirSync(root).filter(id=>/^[a-f0-9-]{36}$/.test(id))){
      const file=path.join(root,id,'run.json');if(!fs.existsSync(file))continue;
      const job=JSON.parse(fs.readFileSync(file));this.jobs.set(id,job);
      if(job.id!==id)throw new Error('运行记录 ID 与目录不一致，未自动处理：'+id);
      if(['preparing','running','stopping','finalizing'].includes(job.status)||job.cleanup_error&&!job.cleaned){
        job.status='interrupted';job.error='工作台服务中断，未宣称运行完成';
        try{await this.cleanup(job);job.cleaned=true;delete job.cleanup_error;}catch(error){job.cleaned=false;job.cleanup_error=error.message;this.active=job.id;}
        try{job.data_checks=await this.checkFiles(job);}catch(error){job.data_error=error.message;}
        job.finished_at=new Date().toISOString();job.algorithm_result='not_evaluated';
        this.event(job,'service_recovered',{status:job.status,cleaned:!!job.cleaned});
        const summary={...job};delete summary.last_state;write(path.join(root,job.id,'summary.json'),summary);
        this.persist(job);
      }
    }
    const queuesDir=path.join(root,'queues');
    if(fs.existsSync(queuesDir))for(const id of fs.readdirSync(queuesDir).filter(name=>/^[a-f0-9-]{36}$/.test(name))){
      const file=path.join(queuesDir,id,'queue.json');if(!fs.existsSync(file))continue;
      const queue=JSON.parse(fs.readFileSync(file));
      if(queue.id!==id)throw new Error('队列 ID 与目录不一致，未自动处理：'+id);
      this.queues.set(id,queue);
      if(queue.status!=='running')continue;
      queue.status='interrupted';queue.error='工作台服务中断，队列未宣称完成';
      for(const item of queue.items){
        if(item.status==='running'&&item.run_id&&this.jobs.has(item.run_id))item.status=this.jobs.get(item.run_id).status;
        if(item.status==='pending'||item.status==='running')item.status='skipped';
      }
      queue.finished_at=new Date().toISOString();this.persistQueue(queue);
    }
  }
  persist(job){const data={...job};delete data.last_state;delete data.last_state_at;write(path.join(root,job.id,'run.json'),data);}
  persistAsync(job){const data={...job};delete data.last_state;delete data.last_state_at;return writeAsync(path.join(root,job.id,'run.json'),data);}
  event(job,type,detail={}){fs.appendFileSync(path.join(root,job.id,'events.jsonl'),JSON.stringify({wall_time:new Date().toISOString(),type,...detail})+'\n');}
  public(job){
    const data={...job};delete data.last_state;delete data.last_state_at;
    const available=Object.entries(files).filter(([,file])=>fs.existsSync(path.join(root,job.id,file))).map(([name])=>name);
    if(job.ebag?.status==='ready')available.push(...job.ebag.files.map(file=>file.name));
    return {...data,legacy_evidence:job.status==='completed'&&!job.data_checks,monitor_url:`/?run=${job.id}`+(job.trial?`&trial=1&gap=${job.environment.lead_enabled?job.environment.lead_gap_m:0}`:""),files:available};
  }
  async image(){const source=process.env.SIM_CASE_IMAGE??await command(['inspect',development,'--format','{{.Image}}']);return command(['image','inspect',source,'--format','{{.Id}}']);}
  async defaults(){
    if(!this.defaultsPromise)this.defaultsPromise=(async()=>{
      if(!fs.existsSync(path.join(build,'scene_case_setup')))throw new Error('请先构建 scene_case_setup 原生配置校验工具');
      const script=`source ${quote(containerPath(path.join(base,'setup.bash')))}; exec ${quote(containerPath(path.join(build,'scene_case_setup')))} --describe ${quote(containerPath(path.join(base,'conf/pnc/simulator/scenarios/oval_3lane.pb.txt')))} ${quote(containerPath(path.join(base,'conf/pnc/common/truck_config.pb.txt')))}`;
      return JSON.parse(await command(['run','--rm','--network','none','--ipc','private','-v',`${repo}:/workspace`,'--entrypoint','/bin/bash',await this.image(),'-lc',script]));
    })().catch(error=>{this.defaultsPromise=null;throw error;});
    return this.defaultsPromise;
  }
  async cleanup(job){
    for(const name of [`pnc-setup-${job.id}`,`pnc-run-${job.id}`]){
      let label;try{label=await command(['inspect',name,'--format','{{index .Config.Labels "pnc.case_run"}}']);}catch(error){if(/No such (?:object|container)/i.test(error.stderr??error.message))continue;throw error;}
      if(label!==job.id)throw new Error('容器归属不匹配，未清理 '+name);
      await command(['stop','--time',job.ebag?.enabled?'15':'3',name]);
      if(job.ebag?.enabled&&name===`pnc-run-${job.id}`){
        const state=JSON.parse(await command(['inspect',name,'--format','{{json .State}}']));
        if(state.ExitCode===137||state.OOMKilled)job.ebag.error='录包进程被强制结束，未确认正常落盘';
      }
      await command(['rm',name]);
    }
    if(job.ebag?.enabled)await this.finalizeEbag(job);
  }
  async finalizeEbag(job){
    const directory=path.join(root,job.id,'recording','ebag');
    const recorded=[];
    async function visit(folder){
      for(const entry of fs.readdirSync(folder,{withFileTypes:true})){
        const file=path.join(folder,entry.name);
        if(entry.isDirectory())await visit(file);
        else if(entry.isFile()&&entry.name.endsWith('.ebag')&&fs.statSync(file).size>0){
          const digest=crypto.createHash('sha256');
          for await(const chunk of fs.createReadStream(file))digest.update(chunk);
          recorded.push({name:'ebag/'+path.relative(directory,file).split(path.sep).join('/'),size_bytes:fs.statSync(file).size,sha256:digest.digest('hex')});
        }
      }
    }
    if(fs.existsSync(directory))await visit(directory);
    job.ebag.files=recorded;
    if(!recorded.length&&!job.ebag.error)job.ebag.error='未生成非空 ebag 文件，请检查录包组件日志';
    job.ebag.status=job.ebag.error?'failed':'ready';
  }
  async shutdown(){
    this.closing=true;await this.ready;
    for(const job of this.jobs.values())if(['preparing','running'].includes(job.status)){job.stop_requested=true;this.persist(job);}
    for(const queue of this.queues.values())if(queue.status==='running'){queue.stop_requested=true;this.persistQueue(queue);}
    await Promise.allSettled([...this.tasks.values(),...(this.prewarmTask?[this.prewarmTask]:[])]);
    for(const job of this.jobs.values())if(!job.cleaned&&job.cleanup_error){await this.cleanup(job);job.cleaned=true;delete job.cleanup_error;this.persist(job);}
    const owner=JSON.parse(fs.readFileSync(path.join(this.lock,'owner.json')));
    if(owner.pid!==process.pid||owner.nonce!==this.nonce)throw new Error('控制器锁归属变化，未移除');
    fs.unlinkSync(path.join(this.lock,'owner.json'));fs.rmdirSync(this.lock);
  }
  async checkFiles(job){
    const counts={},errors=[],sha256={};
    if(job.ebag?.enabled&&job.ebag.status!=='ready')errors.push('ebag: '+(job.ebag.error||'未完成落盘'));
    const fullCheckStreams=job.trial?new Set(['planning','truth']):null;
    for(const name of ['planning','control','safety','safety_monitor','inputs','truth']){
      const file=path.join(root,job.id,'recording',name+'.jsonl');counts[name]=0;
      if(!fs.existsSync(file)){errors.push(name+' 缺失');continue;}
      if(fullCheckStreams&&!fullCheckStreams.has(name)){
        const stat=await fs.promises.stat(file);
        if(stat.size<=0)errors.push(name+' 文件为空');
        counts[name]=Number(job.recording?.[name]??0);
        continue;
      }
      const stream=fs.createReadStream(file),digest=crypto.createHash('sha256');stream.on('data',chunk=>digest.update(chunk));
      for await(const line of readline.createInterface({input:stream,crlfDelay:Infinity})){
        try{const data=JSON.parse(line);if(!Number.isFinite(data.receive_time_sec)||typeof data.topic!=='string'||!data.message)throw new Error('invalid envelope');++counts[name];}catch{errors.push(name+' JSONL 记录不完整');}
      }
      sha256[name]=digest.digest('hex');
    }
    return {counts,errors,sha256};
  }
  async fetchWorker(job,p,options={}){
    const response=await fetch(job.origin+p,{...options,signal:AbortSignal.timeout(5000)});
    const text=await response.text();if(!response.ok)throw new Error(`仿真接口 ${p}: ${response.status} ${text.slice(0,180)}`);return JSON.parse(text);
  }
  recordUntriggeredLeadActions(job,schedule,state,leader,options={}){
    const cursor=job.scene_check?.commands??0;
    const pending=collectUntriggeredLeadActions(schedule,cursor,state,leader,options);
    if(job.scene_check)job.scene_check.untriggered_lead_actions={count:pending.length,items:pending.map(({action_index,action_type,trigger,reason})=>({action_index,action_type,trigger,reason}))};
    for(const item of pending)this.event(job,'lead_action_untriggered',{simulation_time:state?.elapsed_sec??job.elapsed_sec??0,...item});
    return pending;
  }
  async loadedSoftware(job,runtime,frozen){
    const maps=await command(['exec',`pnc-run-${job.id}`,'cat','/proc/1/maps']);
    const loaded=[];const prefix=containerPath(runtime)+'/';
    for(const line of maps.split('\n')){
      const entry=line.match(/^\S+\s+\S+\s+\S+\s+\S+\s+(\d+)\s+(\/.*)$/);if(!entry)continue;
      const filename=entry[2];if(!filename.includes('.so')&&!filename.endsWith('/pavaro'))continue;
      if(filename.startsWith('/workspace/')){
        if(!filename.startsWith(prefix))throw new Error('检测到从共享可变目录加载软件，正式运行已阻断：'+filename);
        const relative=filename.slice(prefix.length);if(!frozen[relative])throw new Error('加载的软件不在本轮冻结清单中：'+relative);
        if(fs.statSync(path.join(runtime,relative)).ino!==Number(entry[1]))throw new Error('加载文件 inode 与快照不一致');
        loaded.push({file:relative,sha256:frozen[relative].sha256});
      }
    }
    const unique=[...new Map(loaded.map(item=>[item.file,item])).values()];
    if(!unique.some(item=>item.file==='bin/pavaro')||!unique.some(item=>item.file.includes('libplanning_component')))throw new Error('未确认实际加载的Pavaro/Planning软件快照');
    write(path.join(root,job.id,'loaded-software.json'),{verified:true,files:unique,image:job.software.image});
  }
  async execute(job,c){
    const dir=path.join(root,job.id),runtime=path.join(dir,'runtime'),e=c.environment;
    const schedule=(e.lead_actions??[]).map(normalizeLeadAction);
    let rearAxleOffset=0;
    try{
      const image=await this.image();
      for(const folder of ['conf','module','message'])await fs.promises.cp(path.join(base,folder),path.join(runtime,folder),{recursive:true,dereference:true});
      const frozen=await freezeSoftwareAsync(root,base,runtime,build);
      const simulator=path.join(runtime,'lib/libscenario_simulator_component.so');
      fs.copyFileSync(path.join(base,'setup.bash'),path.join(runtime,'setup.bash'));
      fs.mkdirSync(path.join(runtime,'dag'),{recursive:true});fs.mkdirSync(path.join(dir,'recording'),{recursive:true});
      let dag=fs.readFileSync(path.join(repo,'dag/test_sim.dag'),'utf8');
      for(const module of ['debug_tool','lichtblick_bridge'])dag=dag.replace(new RegExp(`^\\s*module\\s*:\\s*"module/${module}\\.module"`,'m'),`    # module : "module/${module}.module"`);
      for(const [module,on] of [['planning',true],['control',e.control],['safety',e.safety],['safety_monitor',e.safety_monitor]])if(on)dag=dag.replace(new RegExp(`#\\s*module\\s*:\\s*"module/${module}\\.module"`),`module : "module/${module}.module"`);
      if(e.record_ebag){
        if(!fs.existsSync(path.join(runtime,'lib/librecord_ebag.so'))||!fs.existsSync(path.join(runtime,'module/base/record_ebag.module')))throw new Error('当前软件包缺少原生 ebag 录制组件');
        if(!/modules\s*\{/.test(dag))throw new Error('DAG 缺少 modules 段，无法启用 ebag 录制');
        dag=dag.replace(/modules\s*\{/, 'modules {\n    module : "module/base/record_ebag.module"');
        const destination=path.join(dir,'recording','ebag');
        fs.mkdirSync(destination,{recursive:true});
        write(path.join(runtime,'conf/base/record_ebag.config'),`recorder {
    ebag_name : "case_record"
    save_path : "${containerPath(destination)}"
    time_threshold : 3600
    flush_size_threshold : 1
    record_local : true
}
`);
      }
      write(path.join(runtime,'dag/case.dag'),dag);write(path.join(dir,'library.pb.txt'),c.library_pbtxt);
      const osmRoad=isOsmRoad(e.road);
      const osmCfg=osmRoad?resolveOsmRoadConfig(e):null;
      const isCurveRoad=e.road==='curve'||e.road==='s_curve';
      const maxSpeedLimitMps=typeof e.max_speed_limit_kph==='number'&&Number.isFinite(e.max_speed_limit_kph)?e.max_speed_limit_kph/3.6:undefined;
      const overrides={road:e.road,road_length_m:e.road_length_m,mass_ton:e.mass_ton,scenario:{http_port:8090,web_root:'',lane_source:osmRoad?{type:'OSM',osm_file:osmCfg.osm_file,max_speed_limit:maxSpeedLimitMps??(osmCfg.entry.defaultSpeedLimitKph/3.6),min_speed_limit:0}:{type:'PROCEDURAL',lane_num:e.lane_count,lane_width:e.lane_width_m,...(isCurveRoad?{segment:buildProceduralSegments(e)}:{}),...(maxSpeedLimitMps!==undefined?{max_speed_limit:maxSpeedLimitMps}:{})},ego:osmRoad?{use_init_pose:true,init_x:osmCfg.init_x,init_y:osmCfg.init_y,init_heading:osmCfg.init_heading,init_speed:e.ego_speed_mps,with_trailer:e.with_trailer,control_mode:e.control_mode}:{use_init_pose:false,init_lane_order:e.ego_lane,init_s:e.ego_s_m,init_speed:e.ego_speed_mps,with_trailer:e.with_trailer,control_mode:e.control_mode},lead_vehicle:osmRoad?(osmCfg.file==='synthetic_ramp.osm'&&osmCfg.init_heading===0?{enable:e.lead_enabled,use_pose:true,x:osmCfg.init_x+e.lead_gap_m,y:osmCfg.init_y,init_gap:e.lead_gap_m,cruise_speed:e.lead_speed_mps}:{enable:e.lead_enabled,use_pose:false,init_gap:e.lead_gap_m,cruise_speed:e.lead_speed_mps,init_lane_order:0}):{enable:e.lead_enabled,init_gap:e.lead_gap_m,cruise_speed:e.lead_speed_mps,init_lane_order:0},platoon:{vehicle_pos:e.lead_enabled?1:0,target_speed_kph:e.platoon_speed_kph,vehicle_weight_ton:e.mass_ton}}};
      if(e.lane_transition){
        const file='simulator/hdmap/lane_transition.osm';
        const map=transitionOsm(e);
        write(path.join(runtime,'conf/pnc',file),map);
        write(path.join(dir,'lane_transition.osm'),map);
        overrides.road='osm';
        overrides.scenario.lane_source={type:'OSM',osm_file:file,min_speed_limit:0,max_speed_limit:maxSpeedLimitMps??defaultRoadSpeedLimitKph(e)/3.6};
        overrides.scenario.ego={use_init_pose:true,init_x:e.ego_s_m,init_y:0,init_heading:0,init_speed:e.ego_speed_mps,with_trailer:e.with_trailer,control_mode:e.control_mode};
      }
      overrides.scenario.name=c.name;
      write(path.join(dir,'overrides.json'),overrides);
      const setup=`source setup.bash; exec bin/scene_case_setup ${quote(containerPath(path.join(runtime,'conf/pnc/simulator/scenarios/oval_3lane.pb.txt')))} ${quote(containerPath(path.join(runtime,'conf/pnc/common/truck_config.pb.txt')))} ${quote(containerPath(path.join(dir,'overrides.json')))} ${quote(containerPath(path.join(dir,'library.pb.txt')))} ${quote(containerPath(runtime))} ${c.id}`;
      this.event(job,'preparing',{initialization:e.initialization});
      await command(['run','--rm','--name',`pnc-setup-${job.id}`,'--label',`pnc.case_run=${job.id}`,'--network','none','--ipc','private','-v',`${repo}:/workspace`,'--workdir',containerPath(runtime),'--entrypoint','/bin/bash',image,'-lc',setup]);
      if(job.stop_requested)throw new Error('用户停止');
      fs.copyFileSync(path.join(runtime,'effective-config.json'),path.join(dir,'effective-config.json'));
      const tractor=JSON.parse(fs.readFileSync(path.join(dir,'effective-config.json'))).truck?.tractor_config;
      rearAxleOffset=tractor?.length/2-tractor?.back_overhang_length;
      if(schedule.some(action=>action.trigger==='ego_gap')&&!Number.isFinite(rearAxleOffset))throw new Error('缺少自车后轴偏移，无法按统一纵距口径执行领航动作');
      const fingerprint={image,version:JSON.parse(fs.readFileSync(path.join(repo,'version.json'))).version,simulator_sha256:hash(simulator),dag_sha256:hash(path.join(runtime,'dag/case.dag')),case_sha256:hash(path.join(dir,'case.json')),algorithm_config_sha256:hash(path.join(runtime,'conf/pnc/planning/planning.conf'))};
      fingerprint.simulator_sha256=hash(path.join(runtime,'lib/libscenario_simulator_component.so'));
      if(e.record_ebag)fingerprint.ebag_config_sha256=hash(path.join(runtime,'conf/base/record_ebag.config'));
      write(path.join(dir,'software.json'),{...fingerprint,files:frozen});job.software=fingerprint;this.persist(job);
      const recordingLimits=['SIM_CASE_RECORD_MAX_BYTES','SIM_CASE_RECORD_MIN_FREE_BYTES'].filter(key=>process.env[key]!==undefined).flatMap(key=>['-e',`${key}=${process.env[key]}`]);
      await command(['run','-d','--name',`pnc-run-${job.id}`,'--label',`pnc.case_run=${job.id}`,'--network','bridge','--ipc','private','-p','127.0.0.1::8090','-v',`${repo}:/workspace`,'--workdir',containerPath(runtime),'-e','SIM_CASE_STRICT=1','-e','SIM_CASE_START_PAUSED=1','-e',`SIM_CASE_MASS_KG=${e.mass_ton*1000}`,'-e',`SIM_CASE_RECORD_DIR=${containerPath(path.join(dir,'recording'))}`,...recordingLimits,'--entrypoint','/bin/bash',image,'-lc','source setup.bash; exec bin/pavaro -c dag/case.dag']);
      const info=JSON.parse(await command(['inspect',`pnc-run-${job.id}`]));job.origin='http://127.0.0.1:'+info[0].NetworkSettings.Ports['8090/tcp'][0].HostPort;job.process_host_pid=info[0].State.Pid;
      let state;const startupDeadline=Date.now()+30000;while(Date.now()<startupDeadline){if(job.stop_requested)throw new Error('用户停止');try{state=await this.fetchWorker(job,'/api/state');break;}catch{await sleep(150);}}
      if(!state?.ego)throw new Error('仿真器启动失败');
      await this.loadedSoftware(job,runtime,frozen);
      if(state.paused!==true||state.elapsed_sec!==0||Math.abs(state.ego.v-e.ego_speed_mps)>1e-6||!!state.trailer!==e.with_trailer||!!state.platoon_active!==e.lead_enabled)throw new Error('实际初态与请求不一致，运行已阻断');
      const leader=(state.obstacle??[]).find(o=>o.is_lead);
      if(e.lead_enabled&&(!leader||Math.abs(leader.v-e.lead_speed_mps)>1e-6))throw new Error('实际领航初速与请求不一致');
      job.last_state=state;job.last_state_at=Date.now();
      write(path.join(dir,'initial-state.json'),state);write(path.join(dir,'map.json'),await this.fetchWorker(job,'/api/map'));job.initial_state={speed_mps:state.ego.v,with_trailer:!!state.trailer,platoon_active:state.platoon_active};
      const recordReadyDeadline=Date.now()+1500,recordMinWait=Date.now()+250;
      let recStart;
      while(true){
        if(job.stop_requested)throw new Error('用户停止');
        recStart=await this.fetchWorker(job,'/api/recording/status');
        if(recStart?.enabled&&Date.now()>=recordMinWait&&((recStart.planning??0)>0&&(recStart.truth??0)>0||Date.now()>=recordReadyDeadline))break;
        if(Date.now()>=recordReadyDeadline)break;
        await sleep(100);
      }
      job.recording_start=recStart;
      job.recording=job.recording_start;requireRecording(job.recording);
      await this.fetchWorker(job,`/api/virtual-scene/run/${c.id}`,{method:'POST',body:c.library_pbtxt});
      job.status='running';job.started_at=new Date().toISOString();this.event(job,'run_started',{simulation_time:0});this.persist(job);
      let deadline=Date.now()+e.duration_sec*5000+30000,lastPersist=0,pausedSince=0;
      const persistIntervalMs=job.trial?1500:1000;
      const seen=job.scene_check={samples:0,lead_samples:0,targets:[],commands:0};
      while(!job.stop_requested){
        state=await this.fetchWorker(job,'/api/state');job.elapsed_sec=state.elapsed_sec;job.last_state=state;job.last_state_at=Date.now();
        if(!state.paused){
          seen.samples++;
          const obstacles=state.obstacle??[];
          if(obstacles.some(o=>o.is_lead))seen.lead_samples++;
          for(const o of obstacles)if(!o.is_lead&&!seen.targets.includes(o.id))seen.targets.push(o.id);
          const currentLeader=obstacles.find(o=>o.is_lead&&o.id===leader?.id);
          let action=schedule[seen.commands];
          while(action&&isLeadActionReady(action,state,currentLeader,{mode:'runtime',rearAxleOffset})){
            if(!currentLeader||state.elapsed_sec>=e.duration_sec)throw new Error('领航车缺失或错过动作窗口');
            const command=leadActionCommand(action,currentLeader);
            const response=await this.fetchWorker(job,'/api/cmd',{method:'POST',body:JSON.stringify(command)});
            if(!response.ok)throw new Error(response.message||'领航动作下发失败');
            const matched=findLeadActionSceneEvent(action,state);
            this.event(job,'lead_action',{simulation_time:state.elapsed_sec,action_index:seen.commands,action_type:action.type,trigger:action.trigger,
              trigger_source:action.trigger==='after_object_event'?'scene_event':action.trigger,
              ...(matched?{matched_scene_event:{elapsed_sec:matched.elapsed_sec,object_id:matched.object_id,kind:matched.kind,segment_index:matched.segment_index}}:{}),action,command});
            seen.commands++;
            action=schedule[seen.commands];
          }
        }
        if(Date.now()-lastPersist>persistIntervalMs){
          job.recording=await this.fetchWorker(job,'/api/recording/status');requireRecording(job.recording);
          await Promise.all([writeAsync(path.join(dir,'last-state.json'),state),this.persistAsync(job)]);lastPersist=Date.now();
        }
        if(job.trial){
          job.paused=!!state.paused;
          if(job.paused){
            pausedSince ||= Date.now();
            // 暂停仍会发布 Topic，限制无人值守时占用独立实例和录制空间的时间。
            if(Date.now()-pausedSince>=60000){job.stop_requested=true;job.error='试运行暂停已达 60 秒，已自动停止';break;}
            await sleep(150);continue;
          }
          if(pausedSince){deadline+=Date.now()-pausedSince;pausedSince=0;}
        }
        if(state.elapsed_sec>=e.duration_sec)break;
        if(Date.now()>deadline)throw new Error('仿真时间未按期推进，执行超时');await sleep(100);
      }
      await this.fetchWorker(job,'/api/cmd',{method:'POST',body:JSON.stringify({type:'SET_PAUSED',value:1})});
      await sleep(150);
      job.recording=await this.fetchWorker(job,'/api/recording/finalize',{method:'POST'});
      requireRecording(job.recording,{final:true});
      job.status=job.stop_requested?'stopped':'completed';
      job.window_counts={};
      for(const stream of ['planning','truth','inputs',...(e.control?['control']:[]),...(e.safety?['safety']:[]),...(e.safety_monitor?['safety_monitor']:[])]){
        job.window_counts[stream]=(job.recording[stream]??0)-(job.recording_start[stream]??0);
        if(!job.stop_requested&&job.window_counts[stream]<=0){job.status='incomplete';job.error='正式运行窗口缺少启用的数据流：'+stream;}
      }
    }catch(error){
      const recordingIncomplete=error.code==='RECORDING_INCOMPLETE';
      job.status=recordingIncomplete?'incomplete':job.stop_requested?'stopped':'failed';
      write(path.join(dir,'diagnostic.log'),error.stack??error.message);
      if(recordingIncomplete||!job.stop_requested)job.error=(error.stderr?.trim()||error.message).slice(-900);
    }
    finally{
      let terminal=job.status;job.status='finalizing';this.persist(job);
      try{
        const state=job.last_state;
        const currentLeader=state?.obstacle?.find(o=>o.is_lead);
        this.recordUntriggeredLeadActions(job,schedule,state,currentLeader,{mode:'runtime',rearAxleOffset});
      }catch(error){terminal='incomplete';job.error='领航未触发留证失败：'+error.message;}
      try{await this.cleanup(job);job.cleaned=true;}catch(error){job.cleaned=false;job.cleanup_error=error.message;terminal='incomplete';}
      try{job.data_checks=await this.checkFiles(job);if(job.data_checks.errors.length&&terminal==='completed')terminal='incomplete';}catch(error){job.data_error=error.message;terminal='incomplete';}
      job.finished_at=new Date().toISOString();job.algorithm_result='not_evaluated';
      this.event(job,'run_finished',{status:terminal,error:job.error??'',elapsed_sec:job.elapsed_sec??0});
      if(job.last_state)write(path.join(dir,'last-state.json'),job.last_state);
      try{
        const overlay=buildRunOverlay(dir,{...job,status:terminal});
        write(path.join(dir,'overlay.json'),overlay);
        if(job.scene_check)job.scene_check.object_check=buildCompactObjectCheck(overlay);
      }catch{}
      const summary={...job,status:terminal};delete summary.last_state;delete summary.last_state_at;write(path.join(dir,'summary.json'),summary);job.status=terminal;this.persist(job);if(job.cleaned)this.active=null;
    }
  }
  persistQueue(queue){write(path.join(root,'queues',queue.id,'queue.json'),queue);}
  publicQueue(queue){
    const items=queue.items.map(item=>{const job=item.run_id?this.jobs.get(item.run_id):null;return {index:item.index,scene_id:item.case.id,name:item.case.name,source_case_id:item.case.source_case_id,revision:item.case.revision,duration_sec:item.case.environment.duration_sec,run_id:item.run_id,status:item.status,error:item.error??null,run_status:job?.status??null,elapsed_sec:job?.elapsed_sec??null};});
    const counts={};for(const item of items)counts[item.status]=(counts[item.status]??0)+1;
    return {id:queue.id,created_at:queue.created_at,finished_at:queue.finished_at??null,status:queue.status,stop_requested:!!queue.stop_requested,error:queue.error??null,total:items.length,counts,items};
  }
  startRun(c,queueId,trial=false){
    if(!fs.existsSync(path.join(build,'scene_case_setup'))||!fs.existsSync(path.join(build,'libscenario_simulator_component.so')))throw new Error('原生组件/配置工具尚未构建');
    const job={id:crypto.randomUUID(),...(trial?{trial:true,paused:false}:{}),scene_id:c.id,name:c.name,source_case_id:c.source_case_id,created_at:new Date().toISOString(),status:'preparing',requested_duration_sec:c.environment.duration_sec,elapsed_sec:0,stop_requested:false,environment:c.environment,case_revision:c.revision,ebag:{enabled:!!c.environment.record_ebag,status:c.environment.record_ebag?'recording':'disabled',files:[],scope:'all_local_topics'},...(queueId?{queue_id:queueId}:{})};
    fs.mkdirSync(path.join(root,job.id),{recursive:true});write(path.join(root,job.id,'case.json'),c);this.jobs.set(job.id,job);this.active=job.id;this.persist(job);
    const task=this.execute(job,c).catch(async error=>{
      job.status='incomplete';job.error='收尾失败：'+error.message;
      try{await this.cleanup(job);job.cleaned=true;if(this.active===job.id)this.active=null;}catch(cleanupError){job.cleaned=false;job.cleanup_error=cleanupError.message;}
      try{this.persist(job);}catch{}
    }).finally(()=>this.tasks.delete(job.id));this.tasks.set(job.id,task);
    return {job,task};
  }
  async runQueue(queue){
    let blocked=false;
    try{
      for(const item of queue.items){
        if(item.status!=='pending')continue;
        if(queue.stop_requested||this.closing){item.status='skipped';this.persistQueue(queue);continue;}
        const {job,task}=this.startRun(item.case,queue.id);
        item.run_id=job.id;item.status='running';this.persistQueue(queue);
        await task;
        item.status=job.status;item.error=job.error??null;this.persistQueue(queue);
        if(!job.cleaned&&job.cleanup_error){blocked=true;queue.error='第 '+(item.index+1)+' 例归属进程清理未完成，队列已阻断：'+job.cleanup_error;break;}
      }
    }catch(error){
      blocked=true;queue.error=(error.stderr?.trim()||error.message||String(error)).slice(-900);
    }finally{
      for(const item of queue.items)if(item.status==='pending')item.status='skipped';
      queue.status=queue.stop_requested||this.closing?'stopped':blocked?'incomplete':'completed';
      queue.finished_at=new Date().toISOString();this.persistQueue(queue);
      if(this.activeQueue===queue.id)this.activeQueue=null;
    }
  }
  deliveryBundle(job,dir,res){
    const entries=deliveryEntries(job,dir),stage=fs.mkdtempSync(path.join(os.tmpdir(),'pnc-delivery-'));
    for(const {name,source} of entries){
      const target=path.join(stage,name);fs.mkdirSync(path.dirname(target),{recursive:true});fs.symlinkSync(source,target);
    }
    fs.writeFileSync(path.join(stage,'场景说明.md'),deliveryDescription(job));
    const child=spawn('tar',['-czf','-','--dereference','-C',stage,'场景说明.md',...entries.map(entry=>entry.name)],{stdio:['ignore','pipe','pipe']});
    let cleaned=false,stderr='';
    const cleanup=()=>{if(!cleaned){cleaned=true;fs.rmSync(stage,{recursive:true,force:true});}};
    child.stderr.on('data',chunk=>{stderr=(stderr+chunk.toString()).slice(-4000);});
    res.writeHead(200,{'Content-Type':'application/gzip','Content-Disposition':`attachment; filename="delivery-${job.scene_id}-${job.id.slice(0,8)}.tar.gz"`,'Cache-Control':'no-store'});
    res.on('close',()=>{if(child.exitCode===null&&child.signalCode===null)child.kill('SIGTERM');cleanup();});
    child.on('error',error=>{cleanup();res.destroy(error);});
    child.on('close',code=>{cleanup();if(code!==0&&!res.writableEnded)res.destroy(new Error(stderr||'交付包生成失败'));});
    child.stdout.on('error',error=>{cleanup();res.destroy(error);});
    child.stdout.pipe(res);
  }
  async handle(req,res,url){
    const p=url.pathname;
    if(!p.startsWith('/api/case-'))return false;
    try{
      await this.ready;
      if(p==='/api/case-quick-defaults'&&req.method==='GET'){
        // 预览代理可能只提供示例默认值。独立运行必须能挂载实际结果目录。
        containerPath(root);
        json(res,await this.defaults());return true;
      }
      if(p==='/api/case-defaults'&&req.method==='GET'){json(res,await this.defaults());return true;}
      if(p==='/api/case-validate'&&req.method==='POST'){json(res,{ok:true,case:validateCase(await body(req))});return true;}
      if(p==='/api/case-packages'&&req.method==='GET'){
        json(res,fs.readdirSync(path.join(root,'saved')).filter(f=>/^\d+\.json$/.test(f)).map(f=>JSON.parse(fs.readFileSync(path.join(root,'saved',f)))));return true;
      }
      if(p==='/api/case-packages'&&req.method==='PUT'){
        const c=validateCase(await body(req)),file=path.join(root,'saved',c.id+'.json');
        const old=fs.existsSync(file)?JSON.parse(fs.readFileSync(file)):null;
        if(old&&(c.revision??0)!==old.revision){json(res,{ok:false,message:'该完整用例已被其他页面更新，请重载后再保存'},409);return true;}
        if(old)fs.copyFileSync(file,file+'.'+crypto.randomUUID()+'.bak');c.revision=(old?.revision??0)+1;write(file,c);
        if(this.onPackageSaved){try{await this.onPackageSaved(c);}catch(error){if(old)write(file,old);else fs.unlinkSync(file);throw new Error('同步隔离场景库失败，快照已回退：'+error.message);}}
        json(res,{ok:true,case:c});return true;
      }
      if(p==='/api/case-runs'&&req.method==='GET'){json(res,[...this.jobs.values()].map(j=>this.public(j)).sort((a,b)=>b.created_at.localeCompare(a.created_at)));return true;}
      if((p==='/api/case-runs'||p==='/api/case-trials')&&req.method==='POST'){
        const trial=p==='/api/case-trials';
        if(this.closing){json(res,{ok:false,message:'服务正在停止，不接受新任务'},503);return true;}
        if(this.activeQueue){json(res,{ok:false,message:'批量队列正在执行，请先停止队列'},409);return true;}
        if(this.active){json(res,{ok:false,message:'独立运行正在执行，请先停止'},409);return true;}
        const c=validateCase(await body(req));
        if(trial)c.environment.record_ebag=false;
        if(!trial&&c.source_case_id&&!c.parameters_confirmed)throw new Error('来源用例的场景参数尚未确认，禁止当作正式复现运行');
        if(this.closing){json(res,{ok:false,message:'服务正在停止，不接受新任务'},503);return true;}
        if(this.activeQueue){json(res,{ok:false,message:'批量队列正在执行，请先停止队列'},409);return true;}
        if(this.active){json(res,{ok:false,message:'独立运行正在执行，请先停止'},409);return true;}
        const {job}=this.startRun(c,undefined,trial);
        json(res,{ok:true,run:this.public(job)},202);return true;
      }
      if(p==='/api/case-queues'&&req.method==='GET'){json(res,[...this.queues.values()].map(q=>this.publicQueue(q)).sort((a,b)=>b.created_at.localeCompare(a.created_at)));return true;}
      if(p==='/api/case-queues'&&req.method==='POST'){
        if(this.closing){json(res,{ok:false,message:'服务正在停止，不接受新任务'},503);return true;}
        if(this.activeQueue){json(res,{ok:false,message:'批量队列正在执行，请先停止队列'},409);return true;}
        if(this.active){json(res,{ok:false,message:'独立运行正在执行，请先停止'},409);return true;}
        const request=await body(req);strictKeys(request,['package_ids'],'队列请求');
        const ids=request.package_ids;
        if(!Array.isArray(ids)||ids.length<1||ids.length>50)throw new Error('队列需要 1–50 个已保存完整用例');
        const cases=ids.map(id=>{
          if(!Number.isInteger(id)||id<=0)throw new Error('队列用例 ID 无效');
          const file=path.join(root,'saved',id+'.json');
          if(!fs.existsSync(file))throw new Error('已保存完整用例不存在：#'+id);
          const c=validateCase(JSON.parse(fs.readFileSync(file)));
          if(c.source_case_id&&!c.parameters_confirmed)throw new Error('用例 #'+id+' 的来源参数尚未确认，禁止进入正式队列');
          requireCurrentScene(c,this.libraryFile);
          return c;
        });
        if(this.closing){json(res,{ok:false,message:'服务正在停止，不接受新任务'},503);return true;}
        if(this.activeQueue||this.active){json(res,{ok:false,message:'已有独立任务在执行，请先停止'},409);return true;}
        if(!fs.existsSync(path.join(build,'scene_case_setup'))||!fs.existsSync(path.join(build,'libscenario_simulator_component.so')))throw new Error('原生组件/配置工具尚未构建');
        const queue={id:crypto.randomUUID(),created_at:new Date().toISOString(),status:'running',stop_requested:false,items:cases.map((c,index)=>({index,case:c,run_id:null,status:'pending',error:null}))};
        this.queues.set(queue.id,queue);this.activeQueue=queue.id;this.persistQueue(queue);
        const task=this.runQueue(queue).catch(error=>{queue.status='incomplete';queue.error='队列收尾失败：'+error.message;queue.finished_at=new Date().toISOString();try{this.persistQueue(queue);}catch{}if(this.activeQueue===queue.id)this.activeQueue=null;}).finally(()=>this.tasks.delete('queue:'+queue.id));
        this.tasks.set('queue:'+queue.id,task);
        json(res,{ok:true,queue:this.publicQueue(queue)},202);return true;
      }
      const qmatch=p.match(/^\/api\/case-queues\/([a-f0-9-]{36})(?:\/(stop))?$/);
      if(qmatch){
        if(!this.queues.has(qmatch[1])){json(res,{ok:false,message:'队列不存在'},404);return true;}
        const queue=this.queues.get(qmatch[1]);
        if(!qmatch[2]&&req.method==='GET'){json(res,this.publicQueue(queue));return true;}
        if(qmatch[2]==='stop'&&req.method==='POST'){
          if(queue.status==='running'){
            queue.stop_requested=true;
            const current=queue.items.find(item=>item.status==='running');
            const job=current?.run_id?this.jobs.get(current.run_id):null;
            if(job&&['preparing','running'].includes(job.status)){job.stop_requested=true;this.persist(job);}
            this.persistQueue(queue);
          }
          json(res,{ok:true,queue:this.publicQueue(queue)});return true;
        }
        json(res,{ok:false,message:'不支持的队列操作'},405);return true;
      }
      const match=p.match(/^\/api\/case-runs\/([a-f0-9-]{36})(?:\/(.*))?$/);
      if(!match||!this.jobs.has(match[1])){json(res,{ok:false,message:'运行记录不存在'},404);return true;}
      const job=this.jobs.get(match[1]),dir=path.join(root,job.id),suffix=match[2];
      if(!suffix&&req.method==='GET'){json(res,this.public(job));return true;}
      if((suffix==='pause'||suffix==='resume')&&req.method==='POST'){
        if(!job.trial||job.id!==this.active||job.status!=='running'||job.stop_requested||!job.origin){
          json(res,{ok:false,message:'仅允许暂停或继续正在执行的独立试运行'},409);return true;
        }
        const pause=suffix==='pause';
        const result=await this.fetchWorker(job,'/api/cmd',{method:'POST',body:JSON.stringify({type:'SET_PAUSED',value:pause?1:0})});
        if(!result.ok)throw new Error(result.message||'仿真器未接受暂停或继续请求');
        this.event(job,suffix,{elapsed_sec:job.elapsed_sec});
        json(res,{ok:true});return true;
      }
      if(suffix==='stop'&&req.method==='POST'){if(['preparing','running'].includes(job.status)){job.stop_requested=true;this.persist(job);}json(res,{ok:true,run:this.public(job)});return true;}
      if(suffix==='cleanup'&&req.method==='POST'){
        if(['preparing','running','finalizing'].includes(job.status)){json(res,{ok:false,message:'请先停止运行并等待收尾'},409);return true;}
        await this.cleanup(job);job.cleaned=true;delete job.cleanup_error;this.persist(job);
        if(this.active===job.id)this.active=null;json(res,{ok:true,run:this.public(job)});return true;
      }
      if(suffix==='topic-observations'&&req.method==='GET'){json(res,await observeBag(job,dir));return true;}
      if(suffix==='overlay'&&req.method==='GET'){
        const cached=path.join(dir,'overlay.json');
        const done=!activeRun(job);
        if(done&&fs.existsSync(cached)){
          try{const data=JSON.parse(fs.readFileSync(cached,'utf8'));if(data.check_version===3){json(res,data);return true;}}catch{}
        }
        const overlay=buildRunOverlay(dir,job);
        if(done&&!fs.existsSync(cached)){try{write(cached,overlay);}catch{}}
        json(res,overlay);return true;
      }
      if(suffix==='delivery-bundle'&&req.method==='GET'){
        if(activeRun(job)){json(res,{ok:false,message:'任务仍在执行或收尾，结束后才能导出交付包'},409);return true;}
        this.deliveryBundle(job,dir,res);return true;
      }
      if(suffix==='bundle'&&req.method==='GET'){
        const entries=Object.entries(files).filter(([,file])=>fs.existsSync(path.join(dir,file)));
        if(!entries.length){json(res,{ok:false,message:'尚无证据文件可打包'},404);return true;}
        const chunks=[],central=[];let offset=0;
        const crcTable=[...Array(256)].map((_,n)=>{let c=n;for(let k=0;k<8;k++)c=c&1?0xEDB88320^(c>>>1):c>>>1;return c>>>0;});
        const crc32=buf=>{let c=0xFFFFFFFF;for(const b of buf)c=crcTable[(c^b)&0xFF]^(c>>>8);return (c^0xFFFFFFFF)>>>0;};
        for(const [name,file] of entries){
          const data=fs.readFileSync(path.join(dir,file)),nameBuf=Buffer.from(name),crc=crc32(data);
          const local=Buffer.alloc(30);
          local.writeUInt32LE(0x04034b50,0);local.writeUInt16LE(20,4);local.writeUInt16LE(0,6);local.writeUInt16LE(0,8);
          local.writeUInt16LE(0,10);local.writeUInt16LE(0,12);local.writeUInt32LE(crc,14);local.writeUInt32LE(data.length,18);local.writeUInt32LE(data.length,22);local.writeUInt16LE(nameBuf.length,26);local.writeUInt16LE(0,28);
          chunks.push(local,nameBuf,data);
          const cen=Buffer.alloc(46);
          cen.writeUInt32LE(0x02014b50,0);cen.writeUInt16LE(20,4);cen.writeUInt16LE(20,6);cen.writeUInt16LE(0,8);cen.writeUInt16LE(0,10);
          cen.writeUInt16LE(0,12);cen.writeUInt16LE(0,14);cen.writeUInt32LE(crc,16);cen.writeUInt32LE(data.length,20);cen.writeUInt32LE(data.length,24);cen.writeUInt16LE(nameBuf.length,28);
          cen.writeUInt32LE(offset,42);
          central.push(Buffer.concat([cen,nameBuf]));
          offset+=local.length+nameBuf.length+data.length;
        }
        const centralBuf=Buffer.concat(central),eocd=Buffer.alloc(22);
        eocd.writeUInt32LE(0x06054b50,0);eocd.writeUInt16LE(entries.length,8);eocd.writeUInt16LE(entries.length,10);eocd.writeUInt32LE(centralBuf.length,12);eocd.writeUInt32LE(offset,16);
        const zip=Buffer.concat([...chunks,centralBuf,eocd]);
        res.writeHead(200,{'Content-Type':'application/zip','Content-Disposition':`attachment; filename="case-run-${job.id.slice(0,8)}.zip"`,'Content-Length':zip.length});
        res.end(zip);return true;
      }
      if(suffix?.startsWith('files/')&&req.method==='GET'){
        const name=suffix.slice(6);
        const decoded=decodeURIComponent(name);
        const bag=job.ebag?.status==='ready'&&job.ebag.files.find(file=>file.name===decoded);
        const relative=bag?path.join('recording',bag.name):files[name];
        if(!relative){json(res,{ok:false,message:'文件尚未生成'},404);return true;}
        const target=path.resolve(dir,relative),real=fs.existsSync(target)?fs.realpathSync(target):'';
        if(!real.startsWith(dir+path.sep)||!fs.statSync(real).isFile()){json(res,{ok:false,message:'文件尚未生成'},404);return true;}
        res.writeHead(200,{'Content-Type':'application/octet-stream','Content-Length':fs.statSync(real).size,'Content-Disposition':`attachment; filename*=UTF-8''${encodeURIComponent(path.basename(decoded))}`});
        const stream=fs.createReadStream(real);
        res.on('close',()=>stream.destroy());
        stream.on('error',error=>res.destroy(error));
        stream.pipe(res);return true;
      }
      if(suffix?.startsWith('proxy/')){
        const target='/'+suffix.slice(6);
        if(req.method!=='GET'){json(res,{ok:false,message:'独立运行的监控只读；请在用例面板停止任务'},409);return true;}
        if(!['/api/state','/api/map','/api/virtual-scene/status','/api/virtual-scene/batch'].includes(target)){json(res,{ok:false,message:'独立监控不提供该接口'},404);return true;}
        if(target==='/api/state'){
          let state;
          if(['running','preparing'].includes(job.status)&&job.last_state&&Date.now()-(job.last_state_at??0)<500)state=job.last_state;
          else if(['running','preparing'].includes(job.status)&&job.origin)state=await this.fetchWorker(job,target);
          else if(fs.existsSync(path.join(dir,'last-state.json')))state=JSON.parse(fs.readFileSync(path.join(dir,'last-state.json')));
          else if(fs.existsSync(path.join(dir,'initial-state.json')))state=JSON.parse(fs.readFileSync(path.join(dir,'initial-state.json')));
          if(!state)throw new Error('独立运行尚无状态');json(res,{...state,read_only_run:true,run_completed:!['running','preparing'].includes(job.status),run_context_id:job.id});return true;
        }
        if(target==='/api/map'){if(!fs.existsSync(path.join(dir,'map.json')))throw new Error('地图尚未生成');json(res,JSON.parse(fs.readFileSync(path.join(dir,'map.json'))));return true;}
        if(target.endsWith('/batch'))json(res,{active:false,status:'idle',completed:0,total:0,cases:[]});else json(res,{active:job.status==='running',running:job.status==='running',id:job.scene_id,count:job.last_state?.obstacle?.length??0});return true;
      }
      json(res,{ok:false,message:'不支持的用例操作'},405);return true;
    }catch(error){if(!res.headersSent)json(res,{ok:false,message:error.message},400);return true;}
  }
}
