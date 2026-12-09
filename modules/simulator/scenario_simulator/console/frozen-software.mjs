import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';

// 内容寻址只读软件快照；每轮硬链接到缓存，不复制整套依赖，也不链接可变安装目录。
export function freezeSoftware(root,base,runtime,build,toContainerPath){
  const cache=path.join(root,'_software');fs.mkdirSync(cache,{recursive:true});
  const indexFile=path.join(cache,'index.json');const index=fs.existsSync(indexFile)?JSON.parse(fs.readFileSync(indexFile)):{};
  const manifest={};
  const captured=new Map();
  function freezeFile(source,destination,relative){
    const real=fs.realpathSync(source),before=fs.statSync(real);
    const signature=[before.dev,before.ino,before.size,before.mtimeMs,before.ctimeMs].join(':');
    captured.set(real,signature);
    let entry=index[real];
    if(entry&&(!/^[a-f0-9]{64}$/.test(entry.sha256)||entry.cache!==path.join(cache,entry.sha256)))throw new Error('软件缓存索引异常，未修改：'+real);
    if(entry?.signature===signature&&fs.existsSync(entry.cache)){
      const stat=fs.statSync(entry.cache);
      if(stat.size!==entry.size||stat.mtimeMs!==entry.cache_mtime)throw new Error('软件缓存被改动，未覆盖：'+entry.cache);
    }else{
      const temporary=path.join(cache,crypto.randomUUID()+'.tmp');
      fs.copyFileSync(real,temporary,fs.constants.COPYFILE_FICLONE);
      const after=fs.statSync(real);
      if(signature!==[after.dev,after.ino,after.size,after.mtimeMs,after.ctimeMs].join(':')){fs.unlinkSync(temporary);throw new Error('软件正在变化，请等待编译/安装结束后重试');}
      const sha=crypto.createHash('sha256').update(fs.readFileSync(temporary)).digest('hex'),file=path.join(cache,sha);
      if(fs.existsSync(file)){
        if(crypto.createHash('sha256').update(fs.readFileSync(file)).digest('hex')!==sha){fs.unlinkSync(temporary);throw new Error('软件缓存哈希不匹配，未覆盖：'+file);}
        fs.unlinkSync(temporary);
      }else{fs.chmodSync(temporary,before.mode&0o111?0o555:0o444);fs.renameSync(temporary,file);}
      entry={signature,cache:file,size:before.size,sha256:sha,cache_mtime:fs.statSync(file).mtimeMs};index[real]=entry;
    }
    fs.mkdirSync(path.dirname(destination),{recursive:true});if(fs.existsSync(destination))fs.unlinkSync(destination);
    fs.linkSync(entry.cache,destination);manifest[relative]={sha256:entry.sha256,size:entry.size};
  }
  function tree(source,destination,relative,parents=new Set()){
    const real=fs.realpathSync(source),stat=fs.statSync(real);
    if(stat.isDirectory()){
      if(parents.has(real))throw new Error('软件目录存在循环链接：'+source);
      const next=new Set(parents);next.add(real);fs.mkdirSync(destination,{recursive:true});
      for(const name of fs.readdirSync(real))tree(path.join(real,name),path.join(destination,name),relative+'/'+name,next);
    }else if(stat.isFile())freezeFile(real,destination,relative);else throw new Error('不支持的软件文件类型：'+source);
  }
  for(const folder of ['bin','proto','lib'])if(fs.existsSync(path.join(base,folder)))tree(path.join(base,folder),path.join(runtime,folder),folder);
  for(const name of fs.readdirSync(build).filter(name=>/^libscenario_simulator_component\.so/.test(name)))freezeFile(path.join(build,name),path.join(runtime,'lib',name),'lib/'+name);
  freezeFile(path.join(build,'scene_case_setup'),path.join(runtime,'bin/scene_case_setup'),'bin/scene_case_setup');
  for(const [file,signature] of captured){const stat=fs.statSync(file);if(signature!==[stat.dev,stat.ino,stat.size,stat.mtimeMs,stat.ctimeMs].join(':'))throw new Error('软件快照期间检测到安装/编译变化，请稍后重试');}
  const temporary=indexFile+'.'+crypto.randomUUID()+'.tmp';fs.writeFileSync(temporary,JSON.stringify(index));fs.renameSync(temporary,indexFile);
  return manifest;
}
