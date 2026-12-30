// 独立工作台入口：静态资源来自源码构建目录，API 透传至已有合成仿真器。
import http from 'node:http';
import { createReadStream, existsSync, mkdirSync, readFileSync, renameSync, statSync, writeFileSync } from 'node:fs';
import { dirname, resolve, extname, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import crypto from 'node:crypto';
import { CaseManager } from './case-manager.mjs';
import { createIsolatedLibrary } from './isolated-library.mjs';
import { listAvailableOsmMaps, queryOsmPreviewMap } from './road-map.mjs';
import { normalizeCatalogPayload } from './scene-catalog.mjs';
const root = process.env.SIM_WEB_ROOT ?? fileURLToPath(new URL('../web/', import.meta.url));
const repo = resolve(fileURLToPath(new URL('.', import.meta.url)), '../../../..');
const resultsRoot = resolve(process.env.SIM_CASE_RESULTS ?? resolve(repo, 'outputs/pnc_case_runs'));
const catalogFile = resolve(resultsRoot, 'scene-catalog.json');
const upstream = new URL(process.env.SIM_CONSOLE_UPSTREAM ?? 'http://127.0.0.1:18090');
const host = process.env.SIM_CONSOLE_HOST || '127.0.0.1';
const port = Number(process.env.SIM_CONSOLE_PORT ?? 18190);
const isolatedLibraryEnabled = process.env.SIM_ISOLATED_LIBRARY === '1' || (process.env.SIM_ISOLATED_LIBRARY !== '0' && port !== 18190);
const isolatedLibrary = isolatedLibraryEnabled
  ? createIsolatedLibrary({
      resultsRoot,
      fetchUpstreamText: async () => {
        const response = await fetch(new URL('/virtual-scene-library', upstream), {
          cache: 'no-store',
          signal: AbortSignal.timeout(5000),
        });
        if (!response.ok) {
          throw new Error(`上游场景库读取失败 (${response.status})`);
        }
        return response.text();
      },
    })
  : null;
const caseManager = new CaseManager({
  prewarm: true,
  libraryFile: isolatedLibrary?.libraryFile,
  onPackageSaved: isolatedLibrary ? (c) => isolatedLibrary.upsertSceneFromPackage(c) : null,
});
const types = {'.html':'text/html; charset=utf-8','.js':'application/javascript; charset=utf-8','.css':'text/css; charset=utf-8','.svg':'image/svg+xml'};
const sendJson = (res, data, status = 200) => {
  res.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8', 'Cache-Control': 'no-store' });
  res.end(JSON.stringify(data));
};
const server=http.createServer(async (req,res) => {
  const url = new URL(req.url, 'http://localhost');
  const pathname = url.pathname;
  if (pathname === '/api/road-maps' && req.method === 'GET') {
    sendJson(res, { ok: true, maps: listAvailableOsmMaps(repo) });
    return;
  }
  if (pathname === '/api/road-map' && req.method === 'GET') {
    try {
      const file = url.searchParams.get('osm') ?? 'synthetic_ramp.osm';
      const x = Number(url.searchParams.get('x') ?? 0);
      const y = Number(url.searchParams.get('y') ?? 0);
      const heading = Number(url.searchParams.get('heading') ?? 0);
      const range = Number(url.searchParams.get('range') ?? 550);
      if (![x, y, heading, range].every(Number.isFinite)) {
        sendJson(res, { ok: false, message: '地图查询坐标参数无效' }, 400);
        return;
      }
      sendJson(res, queryOsmPreviewMap(repo, { file, x, y, heading, range }));
    } catch (error) {
      sendJson(res, { ok: false, message: error instanceof Error ? error.message : 'OSM 地图读取失败' }, 400);
    }
    return;
  }
  if (pathname === '/api/scene-catalog') {
    try {
      if (req.method === 'GET') {
        if (!existsSync(catalogFile)) {
          sendJson(res, { ok: true, exists: false, catalog: null });
          return;
        }
        const parsed = JSON.parse(readFileSync(catalogFile, 'utf8'));
        sendJson(res, { ok: true, exists: true, catalog: normalizeCatalogPayload(parsed) });
        return;
      }
      if (req.method === 'PUT') {
        const chunks = [];
        let bytes = 0;
        for await (const chunk of req) {
          bytes += chunk.length;
          if (bytes > 256 * 1024) {
            sendJson(res, { ok: false, message: '目录配置超过 256 KiB 上限' }, 413);
            return;
          }
          chunks.push(chunk);
        }
        const parsed = JSON.parse(Buffer.concat(chunks).toString('utf8'));
        const normalized = normalizeCatalogPayload(parsed?.catalog ?? parsed);
        mkdirSync(dirname(catalogFile), { recursive: true });
        const tmp = `${catalogFile}.${crypto.randomUUID()}.tmp`;
        writeFileSync(tmp, JSON.stringify(normalized, null, 2), 'utf8');
        renameSync(tmp, catalogFile);
        sendJson(res, { ok: true, catalog: normalized });
        return;
      }
      sendJson(res, { ok: false, message: 'Method Not Allowed' }, 405);
    } catch (error) {
      sendJson(res, { ok: false, message: error instanceof Error ? error.message : '目录配置读写失败' }, 400);
    }
    return;
  }
  if (isolatedLibrary && pathname === '/virtual-scene-library-path') {
    if (req.method !== 'GET') {
      sendJson(res, { ok: false, message: 'Method Not Allowed' }, 405);
      return;
    }
    res.writeHead(200, {
      'Content-Type': 'text/plain; charset=utf-8',
      'Cache-Control': 'no-store',
      'X-SG-Library-Path': isolatedLibrary.libraryFile,
    });
    res.end(isolatedLibrary.libraryFile);
    return;
  }
  if (isolatedLibrary && pathname === '/virtual-scene-library') {
    try {
      if (req.method === 'GET') {
        const text = await isolatedLibrary.readLibrary();
        res.writeHead(200, {
          'Content-Type': 'text/plain; charset=utf-8',
          'Cache-Control': 'no-store',
          'X-SG-Library-Path': isolatedLibrary.libraryFile,
        });
        res.end(text);
        return;
      }
      if (req.method === 'PUT') {
        const chunks = [];
        let bytes = 0;
        for await (const chunk of req) {
          bytes += chunk.length;
          if (bytes > 2 * 1024 * 1024) {
            sendJson(res, { ok: false, message: '场景库超过 2 MiB 上限' }, 413);
            return;
          }
          chunks.push(chunk);
        }
        const body = Buffer.concat(chunks).toString('utf8');
        const result = await isolatedLibrary.writeLibrary(body);
        res.writeHead(200, {
          'Content-Type': 'application/json; charset=utf-8',
          'Cache-Control': 'no-store',
          'X-SG-Library-Path': isolatedLibrary.libraryFile,
        });
        res.end(JSON.stringify(result));
        return;
      }
      sendJson(res, { ok: false, message: 'Method Not Allowed' }, 405);
    } catch (error) {
      const status = Number.isInteger(error?.status) ? error.status : (req.method === 'GET' ? 502 : 400);
      sendJson(res, { ok: false, message: error instanceof Error ? error.message : '隔离场景库操作失败' }, status);
    }
    return;
  }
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
}).listen(port,host,()=>console.log(`Scene workbench: http://${host}:${port}/ ; upstream ${upstream.origin}`));
let stopping=false;
for(const signal of ['SIGTERM','SIGINT'])process.on(signal,()=>{
  if(stopping)return;stopping=true;server.close();
  void caseManager.shutdown().then(()=>process.exit(0)).catch(error=>{console.error('独立任务清理未完成：'+error.message);process.exit(1);});
});
