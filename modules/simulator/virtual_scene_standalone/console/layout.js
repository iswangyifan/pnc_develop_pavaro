// 把 bundle 的 virtual-scene DOM 重排成 8090 三段式布局：
// 顶栏(指标) / 中段(左控制 | 中画布 | 右参数) / 底栏(遥测)。浅色。
(function () {
  function ready() {
    return document.querySelector(".virtual-scene-page") &&
      document.querySelector(".virtual-scene-preview") &&
      document.querySelector(".virtual-scene-objects") &&
      document.getElementById("sg-side");
  }
  function build() {
    const page = document.querySelector(".virtual-scene-page");
    const header = page.querySelector(".virtual-scene-header");
    const layout = page.querySelector(".virtual-scene-layout");
    const preview = page.querySelector(".virtual-scene-preview");
    const objects = page.querySelector(".virtual-scene-objects");
    const caseAside = layout ? layout.querySelector("aside") : null;
    const side = document.getElementById("sg-side");
    if (!header || !preview || !objects || !side) return false;

    // 中段三栏
    const middle = document.createElement("div"); middle.className = "sg-middle";
    const left = document.createElement("div"); left.className = "sg-left";
    const stage = document.createElement("div"); stage.className = "sg-stage";
    const right = document.createElement("div"); right.className = "sg-right";
    // 左：case 管理 + 侧栏卡片（Playback/图层/预览）
    if (caseAside) left.appendChild(caseAside);
    while (side.firstChild) left.appendChild(side.firstChild);
    side.remove();
    // 中：画布
    stage.appendChild(preview);
    // 右：参数编辑
    right.appendChild(objects);
    middle.append(left, stage, right);
    // 底栏遥测
    const bottom = document.createElement("div"); bottom.className = "sg-bottom";
    bottom.innerHTML = '<span class="sg-blabel">TELEMETRY</span><span id="sg-bt" class="sg-bmono"></span>';
    // 顶栏指标
    const metrics = document.createElement("div"); metrics.className = "sg-metrics";
    metrics.innerHTML = '<span id="sg-mt">t 0.0s</span><span id="sg-me">ego 10 m/s</span><span id="sg-mo">obj 0</span>';
    header.appendChild(metrics);
    // 重组 page
    page.textContent = "";
    page.append(header, middle, bottom);
    // 遥测刷新
    setInterval(() => {
      const t = document.getElementById("sg-t");
      const coord = document.getElementById("sg-coords");
      const bt = document.getElementById("sg-bt");
      if (bt) bt.textContent = (coord ? coord.textContent.replace(/\s+/g, " ").trim() : "");
      const mt = document.getElementById("sg-mt"); if (mt && t) mt.textContent = "t " + t.textContent;
    }, 200);
    return true;
  }
  let tries = 0;
  const timer = setInterval(() => {
    tries++;
    if (ready() && build()) clearInterval(timer);
    else if (tries > 100) clearInterval(timer);
  }, 100);
})();
