// 独立工作台入口：静态资源来自源码构建目录，API 透传至已有合成仿真器。
import http from 'node:http';
import { createReadStream, statSync } from 'node:fs';
import { resolve, extname, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import { CaseManager } from './case-manager.mjs';
const root = fileURLToPath(new URL('../web/', import.meta.url));
const upstream = new URL(process.env.SIM_CONSOLE_UPSTREAM ?? 'http://127.0.0.1:18090');
const port = Number(process.env.SIM_CONSOLE_PORT ?? 18190);
const caseManager = new CaseManager();
const types = {'.html':'text/html; charset=utf-8','.js':'application/javascript; charset=utf-8','.css':'text/css; charset=utf-8','.svg':'image/svg+xml'};
const server=http.createServer(async (req,res) => {
  const url = new URL(req.url, 'http://localhost');
  const pathname = url.pathname;
  if (await caseManager.handle(req,res,url)) return;
  if (pathname.startsWith('/api/') || pathname.startsWith('/virtual-scene-library')) {
    const proxy = http.request(new URL(req.url,upstream), {method:req.method,headers:{...req.headers,host:upstream.host}}, response => {
      res.writeHead(response.statusCode ?? 502, response.headers);response.pipe(res);
    });
    proxy.setTimeout(5000,()=>proxy.destroy(new Error('upstream timeout')));
    proxy.on('error',()=>{if(!res.headersSent)res.writeHead(502,{'Content-Type':'application/json'});res.end(JSON.stringify({ok:false,message:'仿真器未连接，请检查运行服务'}));});
    req.on('aborted',()=>proxy.destroy());req.pipe(proxy);return;
  }
  try {
    const file=resolve(root,pathname==='/'?'index.html':decodeURIComponent(pathname).replace(/^\//,''));
    if(!file.startsWith(root.endsWith(sep)?root:root+sep)||!statSync(file).isFile())throw new Error('not found');
    res.writeHead(200,{'Content-Type':types[extname(file)]??'application/octet-stream','Cache-Control':'no-store'});
    if(req.method==='HEAD')res.end();else createReadStream(file).pipe(res);
  } catch {res.writeHead(404);res.end('not found');}
}).listen(port,'127.0.0.1',()=>console.log(`Scene workbench: http://127.0.0.1:${port}/ ; upstream ${upstream.origin}`));
let stopping=false;
for(const signal of ['SIGTERM','SIGINT'])process.on(signal,()=>{
  if(stopping)return;stopping=true;server.close();
  void caseManager.shutdown().then(()=>process.exit(0)).catch(error=>{console.error('独立任务清理未完成：'+error.message);process.exit(1);});
});
