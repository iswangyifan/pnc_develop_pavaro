// 合成场景控制中心 后端：场景库 CRUD + 生成 sim_regression case + 容器批跑 + 结果。
import http from "node:http";
import { readFileSync, writeFileSync, existsSync, statSync, readdirSync, mkdirSync, unlinkSync } from "node:fs";
import { resolve, join, extname } from "node:path";
import { fileURLToPath } from "node:url";
import { execFile } from "node:child_process";
const __dirname = fileURLToPath(new URL(".", import.meta.url));
const ROOT = join(__dirname, "web8090");
const SCEN_DIR = join(__dirname, "scenarios");
const REPO = resolve(__dirname, "../../../..");           // pnc_develop_pavaro
const SIMREG = join(REPO, "tools/sim_regression");
const CONTAINER = process.env.VS_CONTAINER ?? "x86_dev_pnc_develop_pavaro_container";
const PORT = Number(process.env.VS_CONSOLE_PORT ?? 5180);
if (!existsSync(SCEN_DIR)) mkdirSync(SCEN_DIR, { recursive: true });
const MIME = { ".html":"text/html; charset=utf-8", ".js":"text/javascript; charset=utf-8", ".css":"text/css; charset=utf-8", ".json":"application/json" };
const slug = (s)=>String(s).replace(/[^\w\u4e00-\u9fa5-]+/g,"_").slice(0,40);
const readJson = (p,d)=>{ try{ return JSON.parse(readFileSync(p,"utf8")); }catch{ return d; } };
const send = (res,obj,code=200)=>{ res.statusCode=code; res.setHeader("Content-Type","application/json; charset=utf-8"); res.end(JSON.stringify(obj)); };
const body = (req)=>new Promise(r=>{ const c=[]; req.on("data",d=>c.push(d)); req.on("end",()=>r(Buffer.concat(c).toString("utf8"))); });

// ---- 批跑状态 ----
const runState = { running:false, queue:[], results:{}, log:[], stopRequested:false };
function genCase(sc){
  const name = "ui_"+slug(sc.name);
  const egoKph = (sc.egoSpeed??10)*3.6;
  const lines = [];
  lines.push(`from . import case, settle`);
  lines.push(`from checks import MinClearance, Comfort`);
  lines.push(`@case("${name}", tier="P1", scenario="oval_3lane", platoon=${sc.lead?.enable?"True":"False"}, control_mode="k", desc="UI: ${sc.name}")`);
  lines.push(`def ${name}(s):`);
  lines.push(`    settle(s, kph=${egoKph.toFixed(1)}, leader_mps=${(sc.egoSpeed??10).toFixed(1)})`);
  lines.push(`    s.mark("measure")`);
  const ids=[];
  (sc.objects||[]).forEach((o,i)=>{
    const lane = 2 + Math.round((o.spawn?.y_m??0)/3.75);
    const speed = o.speed?.mode==="ABSOLUTE" ? o.speed.absolute_mps : (sc.egoSpeed??10)+(o.speed?.delta_mps??0);
    lines.push(`    o${i} = s.spawn(lane_order=${lane}, s_rel=${(o.spawn?.x_m??30).toFixed(1)}, speed=${speed.toFixed(1)}, use_idm=False)`);
    ids.push([i,o]);
  });
  lines.push(`    s.wait(2)`);
  for(const [i,o] of ids){
    const m=(o.actions||[])[0];
    if(m && (m.type==="CUT_IN"||m.type==="CUT_OUT")){
      const dir = (o.spawn?.y_m??0)>0 ? -1 : 1;
      lines.push(`    s.change_lane(o${i}, ${m.type==="CUT_IN"?dir:-dir})`);
    }
  }
  lines.push(`    s.wait(${Math.max(5,(sc.duration??15))})`);
  lines.push(`    return [MinClearance(0.5), Comfort(max_decel=-4.0)]`);
  return { name, code: lines.join("\n")+"\n" };
}
function runBatch(names){
  if(runState.running) return;
  runState.running=true; runState.queue=[...names]; runState.log=[];
  const step=()=>{
    const name=runState.queue.shift();
    if(!name||runState.stopRequested){ runState.running=false; runState.stopRequested=false; runState.queue=[]; return; }
    const sc=readJson(join(SCEN_DIR, slug(name)+".json"), null);
    if(!sc){ runState.results[name]={status:"ERROR",note:"scenario not found"}; return step(); }
    const { name:caseName, code } = genCase(sc);
    writeFileSync(join(SIMREG,"cases",caseName+".py"), code);
    const outFile = join(SIMREG, "out_"+caseName+".json");
    runState.results[name]={status:"RUNNING"};
    runState.log.push(`run ${name}`);
    execFile("docker",["exec","-u","developer",CONTAINER,"bash","-lc",
      `cd /workspace/tools/sim_regression && python3 runner.py --case ${caseName} --out /workspace/tools/sim_regression/out_${caseName}.json`],
      { timeout: 300000 }, (err,stdout,stderr)=>{
        const rows = readJson(outFile, []);
        const row = Array.isArray(rows)? rows.find(r=>r.name===caseName) || rows[0] : null;
        runState.results[name]= row? {status:row.status, metrics:row.metrics||row.summary||{}, note:row.note||""} : {status:"ERROR", note:(stderr||String(err)).slice(0,200)};
        runState.log.push(`${name} -> ${runState.results[name].status}`);
        step();
      });
  };
  step();
}

http.createServer(async (req,res)=>{
  const p = new URL(req.url, `http://${req.headers.host}`).pathname;
  if (p==="/api/scenarios" && req.method==="GET"){
    const list = readdirSync(SCEN_DIR).filter(f=>f.endsWith(".json")).map(f=>{ const j=readJson(join(SCEN_DIR,f),{}); return {file:f, name:j.name||f.replace(/\.json$/,""), category:j.category||"", status:(runState.results[j.name]||{}).status||""}; });
    return send(res,list);
  }
  if (p==="/api/scenarios" && req.method==="POST"){ const j=JSON.parse(await body(req)); const f=slug(j.name)+".json"; writeFileSync(join(SCEN_DIR,f), JSON.stringify(j,null,2)); return send(res,{ok:true,file:f}); }
  if (p==="/api/scenarios" && req.method==="DELETE"){ const n=new URL(req.url,`http://${req.headers.host}`).searchParams.get("name"); const f=slug(n)+".json"; if(existsSync(join(SCEN_DIR,f)))unlinkSync(join(SCEN_DIR,f)); return send(res,{ok:true}); }
  if (p==="/api/scenario" && req.method==="GET"){ const n=new URL(req.url,`http://${req.headers.host}`).searchParams.get("name"); return send(res, readJson(join(SCEN_DIR,slug(n)+".json"), null)); }
  if (p==="/api/stop" && req.method==="POST"){ runState.stopRequested=true; runState.queue=[]; return send(res,{ok:true}); }
  if (p==="/api/run" && req.method==="POST"){ const j=JSON.parse(await body(req)); runBatch(j.names||[]); return send(res,{ok:true,running:true}); }
  if (p==="/api/run/status") return send(res,{running:runState.running, queue:runState.queue, results:runState.results, log:runState.log.slice(-30)});
  if (p==="/virtual-scene-library"){ // 兼容：导出当前全部场景为 pb.txt 供组件
    if(req.method==="POST"){ const t=await body(req); writeFileSync(resolve(__dirname,"../conf/virtual_scene_library.pb.txt"), t); return res.end("ok"); }
    res.setHeader("Content-Type","text/plain; charset=utf-8"); return res.end(existsSync(resolve(__dirname,"../conf/virtual_scene_library.pb.txt"))?readFileSync(resolve(__dirname,"../conf/virtual_scene_library.pb.txt"),"utf8"):"");
  }
  let fp = join(ROOT, p==="/" ? "/index.html" : p);
  if(!fp.startsWith(ROOT)){res.statusCode=403;return res.end();}
  if(!existsSync(fp)||statSync(fp).isDirectory()) fp=join(ROOT,"index.html");
  res.setHeader("Content-Type", MIME[extname(fp)] ?? "application/octet-stream");
  res.end(readFileSync(fp));
}).listen(PORT,"127.0.0.1",()=>console.log(`合成场景控制中心: http://127.0.0.1:${PORT}/  容器=${CONTAINER}`));
