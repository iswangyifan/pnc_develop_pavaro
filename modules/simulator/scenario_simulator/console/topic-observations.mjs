import {execFile} from 'node:child_process';
import {promisify} from 'node:util';
import {fileURLToPath} from 'node:url';
import path from 'node:path';
import fs from 'node:fs';

const exec=promisify(execFile);
const here=path.dirname(fileURLToPath(import.meta.url));
let pending;

export function compareToolRoot(env=process.env){
  return path.resolve(env.SIM_COMPARE_ROOT??env.SIM_EBAG_TOOL_ROOT??path.join(here,'../../../../../compare'));
}

export async function observeBag(job,dir){
  if(job.ebag?.status!=='ready'||!job.ebag.files?.length)throw new Error('没有已封包的 ebag');
  if(pending){
    if(pending.id===job.id)return pending.result;
    throw new Error('正在核对其他录包，请稍后重试');
  }
  const compare=compareToolRoot();
  if(!fs.existsSync(path.join(compare,'ebag_tool/ebag_reader.py')))throw new Error('当前工作台未安装 ebag_tool');
  const bags=job.ebag.files.map(file=>{
    const bag=fs.realpathSync(path.resolve(dir,'recording',file.name));
    const stat=fs.statSync(bag);
    if(!bag.startsWith(path.join(dir,'recording/ebag')+path.sep)||!stat.isFile()||stat.size!==file.size_bytes)
      throw new Error('录包路径或大小与清单不一致');
    return bag;
  });
  const result=exec(process.env.SIM_COMPARE_PYTHON??'python3',[path.join(here,'topic-observations.py'),...bags],{
    timeout:90000,maxBuffer:2**20,env:{...process.env,PYTHONPATH:[compare,path.join(compare,'protos'),process.env.PYTHONPATH].filter(Boolean).join(path.delimiter)}
  }).then(({stdout})=>JSON.parse(stdout)).catch(()=>{throw new Error('录包核对未完成，请检查 ebag_tool、消息定义和录包文件');});
  pending={id:job.id,result};
  try{return await result;}finally{pending=undefined;}
}
