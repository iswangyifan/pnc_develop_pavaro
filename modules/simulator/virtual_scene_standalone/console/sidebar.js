// 适配版左栏（sg_replay 风格）：Playback 卡 + 预览图层卡 + 坐标读数 + 自有坐标/图层预览。
// 读 /virtual-scene-library（与组件同库），独立渲染，图层开关真实生效。
(function () {
  const LAYERS = [
    ["grid", "坐标网格 / 刻度", true],
    ["lanes", "车道线", true],
    ["egopath", "ego 历史轨迹", true],
    ["predpath", "目标预测路径", true],
    ["occbox", "占用框 (OBB)", true],
    ["velarrow", "速度箭头", false],
  ];
  const state = { t: 0, playing: true, speed: 1, egoSpeed: 10, lib: null, layers: {} };
  LAYERS.forEach(([k, , d]) => (state.layers[k] = d));

  const side = document.createElement("div");
  side.id = "sg-side";
  side.innerHTML = `
    <div class="sg-card"><div class="sg-title">Playback</div>
      <div class="sg-row"><span>time</span><b id="sg-t">0.0 s</b></div>
      <input id="sg-time" type="range" min="0" max="20" step="0.1" value="0">
      <div class="sg-row"><button id="sg-play">暂停</button><button id="sg-reset">复位</button></div>
      <div class="sg-row"><span>倍速</span><select id="sg-speed"><option>0.5</option><option selected>1</option><option>2</option><option>4</option></select></div>
      <div class="sg-row"><span>自车 m/s</span><input id="sg-ego" type="number" step="0.5" value="10"></div>
    </div>
    <div class="sg-card"><div class="sg-title">预览图层</div><div id="sg-layers"></div></div>
    <div class="sg-card"><div class="sg-title">坐标读数 (自车系)</div><div id="sg-coords"></div></div>
    <div class="sg-card"><div class="sg-title">坐标 / 图层预览</div><canvas id="sg-cv" width="232" height="300"></canvas>
      <div class="sg-row"><button id="sg-reload">重载库</button></div></div>`;
  document.body.appendChild(side);
  const $ = (id) => document.getElementById(id);
  $("sg-layers").innerHTML = LAYERS.map(([k, label, d]) =>
    `<label class="sg-check"><input type="checkbox" data-l="${k}" ${d ? "checked" : ""}> ${label}</label>`).join("");
  $("sg-layers").onchange = (e) => { const k = e.target.dataset.l; if (k) state.layers[k] = e.target.checked; };
  $("sg-play").onclick = () => { state.playing = !state.playing; $("sg-play").textContent = state.playing ? "暂停" : "播放"; };
  $("sg-reset").onclick = () => { state.t = 0; };
  $("sg-time").oninput = (e) => (state.t = +e.target.value);
  $("sg-speed").onchange = (e) => (state.speed = +e.target.value);
  $("sg-ego").onchange = (e) => (state.egoSpeed = +e.target.value);
  $("sg-reload").onclick = load;

  async function load() {
    try {
      const r = await fetch("/virtual-scene-library", { cache: "no-store" });
      state.lib = parse(await r.text());
    } catch (e) { state.lib = { scenarios: [] }; }
  }
  function parse(text) {
    const scenarios = [];
    for (const blk of text.split(/^scenario\s*\{/m).slice(1)) {
      const s = { id: num(blk, /\bid:\s*(-?\d+)/) || 0, objects: [] };
      for (const ob of blk.split(/^\s*object\s*\{/m).slice(1)) {
        s.objects.push({
          id: num(ob, /\bid:\s*(-?\d+)/) || 0,
          x: num(ob, /\bx_m:\s*([-\d.eE]+)/) || 0, y: num(ob, /\by_m:\s*([-\d.eE]+)/) || 0,
          len: num(ob, /\blength:\s*([-\d.eE]+)/) || 4.5, wid: num(ob, /\bwidth:\s*([-\d.eE]+)/) || 1.8,
          v: num(ob, /\babsolute_mps:\s*([-\d.eE]+)/) ?? num(ob, /\bdelta_mps:\s*([-\d.eE]+)/) ?? 10,
          motion: (ob.match(/\btype:\s*([A-Z_]+)/) || [])[1] || "CONSTANT_VELOCITY",
          ty: num(ob, /\btarget_y_m:\s*([-\d.eE]+)/) || 0, tx: num(ob, /\btarget_x_m:\s*([-\d.eE]+)/) || 40,
          dur: num(ob, /\bduration_sec:\s*([-\d.eE]+)/) || 3,
        });
      }
      scenarios.push(s);
    }
    return { scenarios };
  }
  const num = (s, re) => { const m = s.match(re); return m ? parseFloat(m[1]) : undefined; };
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const lerp = (a, b, t) => a + (b - a) * t;
  function pose(o, t, ego) {
    const k = clamp(t / Math.max(0.1, o.dur), 0, 1);
    const rel = o.v - ego;
    let x = o.x, y = o.y;
    if (o.motion === "CUT_IN" || o.motion === "CUT_OUT") { y = lerp(o.y, o.ty, k); x = o.x + rel * t; }
    else if (o.motion === "MOVE_TO") { x = lerp(o.x, o.tx, k); y = lerp(o.y, o.ty, k); }
    else if (o.motion === "STATIC_WORLD") { x = o.x - ego * t; }
    else { x = o.x + rel * t; }
    return { x, y };
  }
  const cv = $("sg-cv"), ctx = cv.getContext("2d");
  function draw() {
    const W = cv.width, H = cv.height, sc = 3.2, ex = W / 2, ey = H - 40;
    const px = (x, y) => [ex - y * sc, ey - x * sc];
    ctx.clearRect(0, 0, W, H); ctx.fillStyle = "#f8fafc"; ctx.fillRect(0, 0, W, H);
    const s = state.lib?.scenarios?.[0];
    if (state.layers.grid) {
      ctx.strokeStyle = "#e4e7ec"; ctx.fillStyle = "#667085"; ctx.font = "8px sans-serif";
      for (let d = 0; d <= 80; d += 20) { const [, py] = px(d, 0); ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(W, py); ctx.stroke(); ctx.fillText(d + "m", 2, py - 2); }
      for (let y = -8; y <= 8; y += 4) { const [pxx] = px(0, y); ctx.beginPath(); ctx.moveTo(pxx, 0); ctx.lineTo(pxx, H); ctx.stroke(); }
    }
    if (state.layers.lanes) {
      ctx.strokeStyle = "#98a2b3";
      for (const ly of [-5.625, -1.875, 1.875, 5.625]) { const [pxx] = px(0, ly); ctx.beginPath(); ctx.moveTo(pxx, 0); ctx.lineTo(pxx, H); ctx.stroke(); }
    }
    if (state.layers.egopath) { ctx.strokeStyle = "#2563eb"; ctx.beginPath(); const [a, b] = px(0, 0); const [c, d] = px(60, 0); ctx.moveTo(a, b); ctx.lineTo(c, d); ctx.stroke(); }
    if (s) for (const o of s.objects) {
      const p = pose(o, state.t, state.egoSpeed);
      if (state.layers.predpath) {
        ctx.strokeStyle = "#e0a030"; ctx.beginPath();
        for (let tt = 0; tt <= o.dur; tt += o.dur / 12) { const q = pose(o, tt, state.egoSpeed); const [a, b] = px(q.x, q.y); tt === 0 ? ctx.moveTo(a, b) : ctx.lineTo(a, b); }
        ctx.stroke();
      }
      const [cx, cy] = px(p.x, p.y);
      if (state.layers.occbox) { ctx.strokeStyle = "#475467"; ctx.strokeRect(cx - o.wid * sc / 2, cy - o.len * sc / 2, o.wid * sc, o.len * sc); }
      ctx.fillStyle = "#e0a030"; ctx.fillRect(cx - 2, cy - 2, 4, 4);
      if (state.layers.velarrow) { ctx.strokeStyle = "#40a0e0"; ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx, cy - 8); ctx.stroke(); }
      ctx.fillStyle = "#475467"; ctx.font = "8px sans-serif"; ctx.fillText("#" + o.id, cx + 4, cy);
    }
    const [exx, eyy] = px(0, 0); ctx.fillStyle = "#2563eb"; ctx.fillRect(exx - 4, eyy - 8, 8, 16);
  }
  function coords() {
    const s = state.lib?.scenarios?.[0];
    let html = `<div class="sg-coord"><span>ego</span><b>0.0, 0.0</b></div>`;
    if (s) for (const o of s.objects) { const p = pose(o, state.t, state.egoSpeed); html += `<div class="sg-coord"><span>#${o.id}</span><b>${p.x.toFixed(1)}, ${p.y.toFixed(1)}</b></div>`; }
    $("sg-coords").innerHTML = html;
  }
  let last = performance.now();
  function loop(now) {
    const dt = (now - last) / 1000; last = now;
    if (state.playing) { state.t += dt * state.speed; if (state.t > 20) state.t = 0; $("sg-time").value = state.t; }
    $("sg-t").textContent = state.t.toFixed(1) + " s";
    draw(); coords();
    requestAnimationFrame(loop);
  }
  load(); requestAnimationFrame(loop);
})();
