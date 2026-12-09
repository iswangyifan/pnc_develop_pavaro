import "./style.css";
import { defaultLibrary, defaultObject, fromPbTxt, toPbTxt, MOTIONS, TYPES, type VLibrary, type VObject, type Motion } from "./library";
import { drawScene } from "./preview";

let lib: VLibrary = defaultLibrary();
let activeId = 1;
let libraryPath = "";
let t = 0;
let playing = true;
let egoSpeed = 15;
let lastFrame = performance.now();

const app = document.getElementById("app")!;
app.innerHTML = `
  <header>
    <h1>虚拟场景控制台 <span class="sub">独立 · 零 SG 依赖</span></h1>
    <div class="actions">
      <button id="reload">从文件加载</button>
      <button id="save" class="primary">保存到组件库</button>
      <span id="status"></span>
    </div>
    <div class="path" id="libpath"></div>
  </header>
  <main>
    <section class="left">
      <div class="scenbar">
        <label>场景 <select id="scenSel"></select></label>
        <button id="addScen">+场景</button>
        <label>id <input id="scenId" type="number" style="width:56px"></label>
        <label>名 <input id="scenName" style="width:110px"></label>
      </div>
      <div class="hint">触发延迟由组件 env <code>VIRTUAL_SCENE_DELAY_SEC</code> 控制（默认2s）；保存后重启 <code>./vs.sh</code> 生效。</div>
      <div id="objects"></div>
      <button id="addObj" class="primary">+ 添加目标</button>
    </section>
    <section class="right">
      <div class="previewbar">
        <button id="play">暂停</button>
        <label>时间 <input id="time" type="range" min="0" max="20" step="0.1" value="0"></label>
        <label>自车速 <input id="egoSpeed" type="number" step="0.5" value="15" style="width:64px"> m/s</label>
      </div>
      <canvas id="cv" width="560" height="560"></canvas>
      <details><summary>pb.txt（只读预览）</summary><pre id="pbtxt"></pre></details>
    </section>
  </main>
`;

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const status = (msg: string, ok = true) => {
  const el = $("status"); el.textContent = msg; el.style.color = ok ? "#30c060" : "#e05050";
};
const activeScen = () => lib.scenarios.find((s) => s.id === activeId) ?? lib.scenarios[0];

function renderScenBar() {
  const sel = $<HTMLSelectElement>("scenSel");
  sel.innerHTML = lib.scenarios.map((s) => `<option value="${s.id}">${s.id}: ${s.name}</option>`).join("");
  sel.value = String(activeId);
  const s = activeScen();
  if (s) { $<HTMLInputElement>("scenId").value = String(s.id); $<HTMLInputElement>("scenName").value = s.name; }
}

function objCard(o: VObject, idx: number): string {
  const typeOpts = TYPES.map((tp, i) => `<option value="${i}" ${tp.value === o.type && tp.sub === o.sub_type ? "selected" : ""}>${tp.label}</option>`).join("");
  const motionOpts = MOTIONS.map((m) => `<option value="${m}" ${m === o.motion ? "selected" : ""}>${m}</option>`).join("");
  return `<div class="card" data-idx="${idx}">
    <div class="cardhead"><b>目标 #${o.id}</b><button class="del" data-del="${idx}">删除</button></div>
    <div class="grid">
      <label>类型<select data-k="typeIdx">${typeOpts}</select></label>
      <label>运动<select data-k="motion">${motionOpts}</select></label>
      <label>生成x(m)<input data-k="spawn_x" type="number" step="0.5" value="${o.spawn_x}"></label>
      <label>生成y(m)<input data-k="spawn_y" type="number" step="0.5" value="${o.spawn_y}"></label>
      <label>速度模式<select data-k="speed_mode"><option value="ABSOLUTE" ${o.speed_mode === "ABSOLUTE" ? "selected" : ""}>绝对</option><option value="EGO_PLUS_DELTA" ${o.speed_mode === "EGO_PLUS_DELTA" ? "selected" : ""}>自车+Δ</option></select></label>
      <label>速度(m/s)<input data-k="speed" type="number" step="0.5" value="${o.speed}"></label>
      <label>目标y(m)<input data-k="target_y" type="number" step="0.5" value="${o.target_y}"></label>
      <label>目标x(m)<input data-k="target_x" type="number" step="0.5" value="${o.target_x}"></label>
      <label>时长(s)<input data-k="duration" type="number" step="0.5" value="${o.duration}"></label>
      <label>存活(s)<input data-k="lifetime" type="number" step="1" value="${o.lifetime}"></label>
      <label>长(m)<input data-k="length" type="number" step="0.1" value="${o.length}"></label>
      <label>宽(m)<input data-k="width" type="number" step="0.1" value="${o.width}"></label>
    </div>
  </div>`;
}

function renderObjects() {
  const s = activeScen();
  $("objects").innerHTML = s ? s.objects.map(objCard).join("") : "";
  $("pbtxt").textContent = toPbTxt(lib);
}
function renderAll() { renderScenBar(); renderObjects(); }

// 事件
$("scenSel").onchange = (e) => { activeId = Number((e.target as HTMLSelectElement).value); renderAll(); };
$("scenId").onchange = (e) => { const s = activeScen(); if (s) { s.id = Number((e.target as HTMLInputElement).value); activeId = s.id; renderAll(); } };
$("scenName").onchange = (e) => { const s = activeScen(); if (s) { s.name = (e.target as HTMLInputElement).value; renderScenBar(); $("pbtxt").textContent = toPbTxt(lib); } };
$("addScen").onclick = () => {
  const id = Math.max(0, ...lib.scenarios.map((s) => s.id)) + 1;
  lib.scenarios.push({ id, name: `scene_${id}`, category: lib.categories[0] ?? "", objects: [defaultObject(1)] });
  activeId = id; renderAll();
};
$("addObj").onclick = () => {
  const s = activeScen(); if (!s) return;
  const id = Math.max(0, ...s.objects.map((o) => o.id)) + 1;
  s.objects.push(defaultObject(id)); renderObjects();
};
$("objects").onclick = (e) => {
  const del = (e.target as HTMLElement).dataset.del;
  if (del !== undefined) { const s = activeScen(); s?.objects.splice(Number(del), 1); renderObjects(); }
};
$("objects").onchange = (e) => {
  const el = e.target as HTMLInputElement | HTMLSelectElement;
  const k = el.dataset.k; if (!k) return;
  const card = el.closest(".card") as HTMLElement;
  const idx = Number(card.dataset.idx);
  const s = activeScen(); const o = s?.objects[idx]; if (!o) return;
  if (k === "typeIdx") { const tp = TYPES[Number(el.value)]; o.type = tp.value; o.sub_type = tp.sub; o.length = tp.len; o.width = tp.wid; o.height = tp.hei; renderObjects(); return; }
  if (k === "motion") { o.motion = el.value as Motion; }
  else if (k === "speed_mode") { o.speed_mode = el.value as "ABSOLUTE" | "EGO_PLUS_DELTA"; }
  else { (o as any)[k] = Number(el.value); }
  $("pbtxt").textContent = toPbTxt(lib);
};
$("play").onclick = () => { playing = !playing; $("play").textContent = playing ? "暂停" : "播放"; };
$("time").oninput = (e) => { t = Number((e.target as HTMLInputElement).value); };
$("egoSpeed").onchange = (e) => { egoSpeed = Number((e.target as HTMLInputElement).value); };
$("reload").onclick = loadLibrary;
$("save").onclick = saveLibrary;

async function loadLibrary() {
  try {
    const r = await fetch("/api/library"); const j = await r.json();
    libraryPath = j.path; $("libpath").textContent = "库文件: " + libraryPath;
    lib = fromPbTxt(j.text || ""); activeId = lib.scenarios[0]?.id ?? 1; renderAll();
    status("已加载", true);
  } catch (e) { status("加载失败: " + e, false); }
}
async function saveLibrary() {
  try {
    const r = await fetch("/api/library", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ text: toPbTxt(lib) }) });
    const j = await r.json();
    status(j.ok ? "已保存 → 重启 ./vs.sh 生效" : "保存失败: " + j.error, j.ok);
  } catch (e) { status("保存失败: " + e, false); }
}

const cv = $<HTMLCanvasElement>("cv");
const ctx = cv.getContext("2d")!;
function loop(now: number) {
  const dt = (now - lastFrame) / 1000; lastFrame = now;
  if (playing) { t += dt; if (t > 20) t = 0; $<HTMLInputElement>("time").value = String(t); }
  drawScene(ctx, lib, activeId, t, egoSpeed, cv.width, cv.height);
  requestAnimationFrame(loop);
}
loadLibrary();
requestAnimationFrame(loop);
