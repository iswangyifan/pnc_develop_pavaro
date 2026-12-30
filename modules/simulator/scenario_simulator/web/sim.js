'use strict';

// PNC 场景仿真控制台：/api/map 取一次静态路网，/api/state 轮询动态状态，
// /api/cmd 下发交互命令。坐标系为仿真的 local 坐标（x 前、y 左）。

// 独立运行只读监控（?run=）与 Planning 10 Hz 同频，减少代理与重绘抖动；原生直连保持 20 Hz。
const STATE_HZ = new URLSearchParams(location.search).get('run') ? 10 : 20;
const DRAG_THRESHOLD_PX = 4;
// 初始视野的纵向可视距离，跟车/切入这些工况看这么远够用
const trialGap=Number(new URLSearchParams(location.search).get('gap'));
const VISIBLE_RANGE_M = new URLSearchParams(location.search).get('trial')==='1'&&trialGap>0
  ? Math.max(120,(Math.min(200,trialGap)+22)/.68) : 120;
// 跟随自车时把镜头往前推，前方留的空间比后方多
const FORWARD_BIAS = 0.18;

// 橙色留给领航车独占，其余类型都避开橙/琥珀色系，
// 也避开自车的绿(#39d98a)和规划轨迹的蓝(#4da3ff)
const TYPE_COLOR = {
  car: '#0e7490',
  truck: '#7e22ce',
  pedestrian: '#be185d',
  bicycle: '#4338ca',
  static: '#475467',
  unknown: '#475467',
  scripted: '#b45309',
};

// 领航车不按类型着色：编队场景里唯一需要一眼找到的车
const LEAD_COLOR = '#ff9500';

const OFFSET_NAME = { 1: '贴左线', 0: '中心线', '-1': '贴右线' };

const PSM_STATE_NAME = {
  0: 'OFF', 1: 'REJECT', 2: 'READY',
  11: 'JOIN_OPERATION', 12: 'JOIN_MANOEUVRE', 13: 'PLATOONING',
  14: 'JOIN_FAILURE', 15: 'LEAVE_MANOEUVRE', 16: 'LEAVE_OPERATION',
  17: 'LEAVE_FAILURE', 18: 'FAILURE',
};

// 规划轨迹样式对齐 planning_debug_tool.cpp 的 planning marker：
// traj 是 1.5m 宽的 LINE_STRIP 按点速度取色带、alpha 0.5；
// path 是 0.35m 的 SPHERE_LIST，沿轨迹青→品红渐变、alpha 1.0。
const TRAJ_WIDTH_M = 1.5;
const TRAJ_ALPHA = 0.8;
const SPEED_MAX = 28.0;   // 色带饱和速度，同 debug_tool 的 max_v_threshold

// 车道编号标注沿中心线重复的间隔（屏幕像素）
const LANE_LABEL_SPACING_PX = 1300;

const canvas = document.getElementById('view');
const ctx = canvas.getContext('2d');

// rot：画面绕视图中心的旋转角（屏幕系，鼠标中键 / Shift+左键拖拽改变）
// offX/offY：跟随自车时用户拖出来的取景偏移（local 坐标），镜头仍跟着自车走
const view = { cx: 0, cy: 0, offX: 0, offY: 0, rot: 0, scale: 4,
               follow: true, prediction: true, laneLabel: true };
// 路网是固定几何（默认三车道环道），只在页面加载时拉一次
const world = { map: null, state: null };
const managedRun = new URLSearchParams(location.search).get('run');
function apiPath(path) { return managedRun ? `/api/case-runs/${encodeURIComponent(managedRun)}/proxy${path}` : path; }
function displayState() { return window.simInspectionState || world.state; }
// placingLead：领航车要过合法性校验，仍走「放置领航车…」按钮武装。
// 普通障碍物改成右键手势，不需要模式：placeFrom/placeTo 是右键按下点与当前
// 光标（world 坐标），两点连线的方向就是障碍物朝向。
// drawingOcc / occPoints：OCC 多边形是多次点击的有状态操作，只能用模式，
// 不像放障碍物那样一个手势能完成
const ui = { selectedId: 0, hoverId: 0, placingLead: false,
             placeFrom: null, placeTo: null,
             drawingOcc: false, occPoints: [], occCursor: null };

const OCC_COLOR = '#e6a23c';   // 琥珀：与领航车橙、障碍物各色都区分得开
const OCC_HINT_DEFAULT = '左键逐点点击，Enter/双击闭合，Backspace 撤销，Esc 取消';

// 与 agent_manager.cc 的 DefaultSize 一致，仅用于放置预览
const TYPE_SIZE = {
  car: [4.8, 2.0], truck: [12.0, 2.5], pedestrian: [0.6, 0.6],
  bicycle: [1.8, 0.7], static: [1.0, 1.0],
};
// mode: '' | 'obstacle'（拖障碍物）| 'pan' | 'rotate'
const drag = { active: false, mode: '', id: 0, moved: false,
               startX: 0, startY: 0, lastX: 0, lastY: 0 };

// ---------------- 坐标变换 ----------------
// 世界 y 向左、屏幕 y 向下，先翻 y 再绕画面中心转 view.rot

function toScreen(wx, wy) {
  const u = (wx - view.cx) * view.scale;
  const v = -(wy - view.cy) * view.scale;
  const c = Math.cos(view.rot);
  const s = Math.sin(view.rot);
  return {
    x: canvas.width / 2 + u * c - v * s,
    y: canvas.height / 2 + u * s + v * c,
  };
}

function toWorld(sx, sy) {
  const u = sx - canvas.width / 2;
  const v = sy - canvas.height / 2;
  const c = Math.cos(view.rot);
  const s = Math.sin(view.rot);
  return {
    x: (u * c + v * s) / view.scale + view.cx,
    y: -(-u * s + v * c) / view.scale + view.cy,
  };
}

// 世界朝向 → 画布朝向：翻 y 取负，再叠加画面旋转
function toScreenAngle(theta) {
  return -theta + view.rot;
}

function resize() {
  const dpr = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * dpr;
  canvas.height = canvas.clientHeight * dpr;
}

// ---------------- 通信 ----------------

let mapLoading = false;
async function fetchMap() {
  if (mapLoading) return;
  mapLoading = true;
  try {
    const resp = await fetch(apiPath('/api/map'));
    const incoming = await resp.json();
    if (!resp.ok || !Array.isArray(incoming.line)) throw new Error('map unavailable');
    world.map = incoming;
    // 按画布宽度定初始缩放，横向大致看到 VISIBLE_RANGE_M 这么远
    view.scale = Math.min(12, Math.max(2, canvas.width / VISIBLE_RANGE_M));
  } catch (err) {
    world.map = null;
  } finally { mapLoading = false; }
}

let stateLoading = false;
async function fetchState() {
  if (stateLoading) return;
  stateLoading = true;
  try {
    const resp = await fetch(apiPath('/api/state'));
    const incoming = await resp.json();
    if (!resp.ok || !incoming.ego || !Number.isFinite(incoming.elapsed_sec)) throw new Error('state unavailable');
    world.state = incoming;
    window.simReadOnlyRun = !!incoming.read_only_run;
    if (!world.map) void fetchMap();
    if (view.follow && displayState().ego) {
      const ego = displayState().ego;
      const bias = FORWARD_BIAS * canvas.width / view.scale;
      view.cx = ego.x + bias * Math.cos(ego.theta) + view.offX;
      view.cy = ego.y + bias * Math.sin(ego.theta) + view.offY;
    }
    updatePanel();
    window.dispatchEvent(new CustomEvent('sim-frame', {detail:world.state}));
  } catch (err) {
    setStatus('连接断开，仿真是否已退出？');
    window.dispatchEvent(new CustomEvent('sim-disconnected'));
  } finally { stateLoading = false; }
}

async function sendCommand(command) {
  if (window.simReadOnlyRun) return {ok:false,message:'独立运行仅供只读监控，请在完整用例面板停止任务'};
  if (window.simWorkbenchOffline) {
    setHint('仿真器未连接，请等待重新连接后再操作', true);
    return {ok:false,message:'仿真器未连接'};
  }
  if (window.simInspectionState) {
    setHint('当前为历史帧回看；请返回实时后再操作仿真', true);
    return {ok:false,message:'历史帧只读'};
  }
  try {
    const resp = await fetch(apiPath('/api/cmd'), {
      method: 'POST',
      body: JSON.stringify(command),
    });
    const result = await resp.json();
    if (!result.ok) {
      setHint(result.message || '命令失败', true);
      fadeHint('lead-hint', 4000);
    }
    return result;
  } catch (err) {
    setHint('命令发送失败', true);
    return { ok: false };
  }
}

// ---------------- 绘制 ----------------

function drawPolyline(points, color, width, dashed) {
  if (!points || points.length < 2) return;
  ctx.beginPath();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dashed ? [10, 10] : []);
  const first = toScreen(points[0].x || 0, points[0].y || 0);
  ctx.moveTo(first.x, first.y);
  for (let i = 1; i < points.length; i++) {
    const p = toScreen(points[i].x || 0, points[i].y || 0);
    ctx.lineTo(p.x, p.y);
  }
  ctx.stroke();
  ctx.setLineDash([]);
}

// 端口自 simulator/common/color_bar.h：暗红→红→黄→青→蓝→暗蓝，共 995 级。
// rate 0 = 暗红（最快），rate 1 = 暗蓝（静止），与 debug_tool 一致。
const COLOR_BAR_SIZE = 995;

function colorBar(rate) {
  const i = Math.min(COLOR_BAR_SIZE - 1,
                     Math.max(0, Math.floor(rate * COLOR_BAR_SIZE)));
  if (i < 115) return [140 + i, 0, 0];
  if (i < 370) return [255, i - 115, 0];
  if (i < 625) return [255 - (i - 370), 255, i - 370];
  if (i < 880) return [0, 255 - (i - 625), 255];
  return [0, 0, 255 - (i - 880)];
}

function speedColor(v) {
  const rate = 1 - Math.min(Math.max(v || 0, 0), SPEED_MAX) / SPEED_MAX;
  const c = colorBar(rate);
  return 'rgb(' + c[0] + ',' + c[1] + ',' + c[2] + ')';
}

// 自车规划轨迹：保持速度色标，对屏幕带宽设上限，避免近看时盖住道路信息。
function drawPlanningTrajectory(points) {
  if (!points || points.length < 2) return;
  const a = toScreen(points[0].x || 0, points[0].y || 0);
  const b = toScreen(points[points.length - 1].x || 0,
                     points[points.length - 1].y || 0);
  const axisX = b.x - a.x;
  const axisY = b.y - a.y;
  const axisLen2 = axisX * axisX + axisY * axisY;

  let paint;
  if (axisLen2 < 1) {
    // 起终点重合（车停住了），退化成单色
    paint = speedColor(points[0].v);
  } else {
    paint = ctx.createLinearGradient(a.x, a.y, b.x, b.y);
    let last = -1;
    for (let i = 0; i < points.length; i++) {
      const p = toScreen(points[i].x || 0, points[i].y || 0);
      // 投影到首尾连线上作为色标位置；色标必须单调递增
      let t = ((p.x - a.x) * axisX + (p.y - a.y) * axisY) / axisLen2;
      t = Math.min(1, Math.max(0, t));
      if (t <= last) continue;
      last = t;
      paint.addColorStop(t, speedColor(points[i].v));
    }
  }

  ctx.save();
  const width = Math.min(5 * devicePixelRatio, Math.max(2 * devicePixelRatio, TRAJ_WIDTH_M * view.scale));
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';
  ctx.beginPath();
  ctx.moveTo(a.x, a.y);
  for (let i = 1; i < points.length; i++) {
    const p = toScreen(points[i].x || 0, points[i].y || 0);
    ctx.lineTo(p.x, p.y);
  }
  ctx.strokeStyle = '#52667c';
  ctx.lineWidth = width + 2 * devicePixelRatio;
  ctx.stroke();
  ctx.globalAlpha = TRAJ_ALPHA;
  ctx.strokeStyle = paint;
  ctx.lineWidth = width;
  ctx.stroke();
  ctx.restore();

  // 轨迹点与速度共用同一色标，位置仍使用原始规划点。
  const radius = 1.3 * devicePixelRatio;
  for (let i = 0; i < points.length; i++) {
    const p = toScreen(points[i].x || 0, points[i].y || 0);
    ctx.beginPath();
    ctx.fillStyle = speedColor(points[i].v);
    ctx.arc(p.x, p.y, radius, 0, Math.PI * 2);
    ctx.fill();
  }
}

function drawBox(box, fill, stroke, label) {
  const p = toScreen(box.x, box.y);
  ctx.save();
  ctx.translate(p.x, p.y);
  ctx.rotate(toScreenAngle(box.theta));
  const w = box.length * view.scale;
  const h = box.width * view.scale;
  ctx.fillStyle = fill;
  ctx.strokeStyle = stroke;
  ctx.lineWidth = 1.5;
  ctx.fillRect(-w / 2, -h / 2, w, h);
  ctx.strokeRect(-w / 2, -h / 2, w, h);
  // 车头方向的小三角
  ctx.beginPath();
  ctx.moveTo(w / 2, 0);
  ctx.lineTo(w / 2 - Math.min(8, w * 0.25), -h * 0.3);
  ctx.lineTo(w / 2 - Math.min(8, w * 0.25), h * 0.3);
  ctx.closePath();
  ctx.fillStyle = stroke;
  ctx.fill();
  ctx.restore();

  if (label && view.scale > 1.5) {
    // 标签贴在车的左侧（车身法向），这样画面旋转后不会压在车上
    const off = box.width / 2 + 6 / view.scale;
    const anchor = toScreen(box.x - Math.sin(box.theta) * off,
                            box.y + Math.cos(box.theta) * off);
    ctx.fillStyle = '#24324a';
    ctx.font = '12px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, anchor.x, anchor.y);
    ctx.textBaseline = 'alphabetic';
  }
}

// 车道编号：沿中心线按固定屏幕间隔重复标注，任何取景位置都能读到
// 脚下车道的 id 与 lane_order（1 = 最右，向左递增）。
// 间隔按屏幕距离而不是世界距离算，缩放时标注密度才不变。
function drawLaneLabels(lines) {
  ctx.save();
  ctx.font = '12px sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  for (const line of lines) {
    if (line.kind !== 'center') continue;
    const pts = line.point || [];
    if (pts.length < 2) continue;
    const text = 'id' + (line.id || 0) + ' · ord' + (line.lane_order || 0);
    const half = ctx.measureText(text).width / 2;
    let acc = LANE_LABEL_SPACING_PX;   // 首个可见点先标一个
    let prev = null;
    for (const p of pts) {
      const s = toScreen(p.x || 0, p.y || 0);
      if (prev) acc += Math.hypot(s.x - prev.x, s.y - prev.y);
      prev = s;
      if (acc < LANE_LABEL_SPACING_PX) continue;
      // 整个标签框要在画布内才画，只判锚点的话边缘那个会被切掉半行字。
      // 不清零累计，等线走进视野后立刻补一个标注。
      if (s.x - half - 3 < 0 || s.x + half + 3 > canvas.width ||
          s.y - 8 < 0 || s.y + 8 > canvas.height) continue;
      acc = 0;
      ctx.fillStyle = '#ffffffdd';
      ctx.fillRect(s.x - half - 3, s.y - 8, half * 2 + 6, 16);
      ctx.fillStyle = '#475467';
      ctx.fillText(text, s.x, s.y);
    }
  }
  ctx.restore();
}

// 领航车可放置区：自车前方、车距 7 ~ max(220, v*12) 的圆环扇形。
// 与服务端 SpawnLeadLocked 的校验同源，画出来用户就不用试错。
function drawLeadPlacementZone(ego) {
  const outer = Math.max(220, ego.v * 12) * view.scale;
  const inner = 7 * view.scale;
  const c = toScreen(ego.x, ego.y);
  // 前方半平面 = 车头朝向 ±90°
  const a0 = toScreenAngle(ego.theta) - Math.PI / 2;
  const a1 = toScreenAngle(ego.theta) + Math.PI / 2;
  ctx.beginPath();
  ctx.arc(c.x, c.y, outer, a0, a1);
  ctx.arc(c.x, c.y, inner, a1, a0, true);
  ctx.closePath();
  ctx.fillStyle = LEAD_COLOR + '14';
  ctx.fill();
  ctx.strokeStyle = LEAD_COLOR + '99';
  ctx.lineWidth = 1.5;
  ctx.setLineDash([8, 8]);
  ctx.stroke();
  ctx.setLineDash([]);
}

// 新建障碍物面板当前这套参数下的尺寸（0 表示按类型取默认值）
function newObstacleSize() {
  const type = document.getElementById('new-type').value;
  const def = TYPE_SIZE[type] || TYPE_SIZE.car;
  const len = parseFloat(document.getElementById('new-length').value) || 0;
  const wid = parseFloat(document.getElementById('new-width').value) || 0;
  return { length: len > 0 ? len : def[0], width: wid > 0 ? wid : def[1] };
}

// 放置障碍物时按下点与光标之间的朝向；拖得太短就用自车朝向兜底
function placementTheta() {
  const a = ui.placeFrom;
  const b = ui.placeTo;
  if (a && b) {
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    // 至少拖出半个车身才算给了朝向，否则纯点击会被抖动带偏
    if (Math.hypot(dx, dy) > 1.0) return Math.atan2(dy, dx);
  }
  return world.state && world.state.ego ? world.state.ego.theta : 0;
}

// 放置预览：虚线车框 + 指向朝向的箭头，松手前就能看清放成什么样
function drawPlacementGhost() {
  const from = ui.placeFrom;
  if (!from) return;
  const size = newObstacleSize();
  const theta = placementTheta();
  const color = TYPE_COLOR[document.getElementById('new-type').value]
             || TYPE_COLOR.unknown;
  const p = toScreen(from.x, from.y);

  ctx.save();
  ctx.translate(p.x, p.y);
  ctx.rotate(toScreenAngle(theta));
  const w = size.length * view.scale;
  const h = size.width * view.scale;
  ctx.fillStyle = color + '33';
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([6, 5]);
  ctx.fillRect(-w / 2, -h / 2, w, h);
  ctx.strokeRect(-w / 2, -h / 2, w, h);
  ctx.setLineDash([]);
  // 车头三角
  ctx.beginPath();
  ctx.moveTo(w / 2, 0);
  ctx.lineTo(w / 2 - Math.min(8, w * 0.25), -h * 0.3);
  ctx.lineTo(w / 2 - Math.min(8, w * 0.25), h * 0.3);
  ctx.closePath();
  ctx.fillStyle = color;
  ctx.fill();
  ctx.restore();

  // 从按下点指向光标的朝向杆
  if (ui.placeTo) {
    const q = toScreen(ui.placeTo.x, ui.placeTo.y);
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.5;
    ctx.setLineDash([4, 4]);
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(q.x, q.y);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#24324a';
    ctx.font = '12px sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText((theta * 180 / Math.PI).toFixed(0) + '°', q.x + 8, q.y - 8);
  }
}

// OCC 多边形：半透明填充 + 实线轮廓
function drawOccPolygons(polygons) {
  for (const poly of polygons || []) {
    const pts = poly.point || [];
    if (pts.length < 3) continue;
    ctx.beginPath();
    const a = toScreen(pts[0].x || 0, pts[0].y || 0);
    ctx.moveTo(a.x, a.y);
    for (let i = 1; i < pts.length; i++) {
      const p = toScreen(pts[i].x || 0, pts[i].y || 0);
      ctx.lineTo(p.x, p.y);
    }
    ctx.closePath();
    ctx.fillStyle = OCC_COLOR + '33';
    ctx.fill();
    ctx.strokeStyle = OCC_COLOR;
    ctx.lineWidth = 1.5;
    ctx.stroke();
  }
}

// 正在画的多边形：已落点 + 到光标的橡皮筋
function drawOccDraft() {
  const pts = ui.occPoints;
  if (!pts.length) return;
  ctx.beginPath();
  const a = toScreen(pts[0].x, pts[0].y);
  ctx.moveTo(a.x, a.y);
  for (let i = 1; i < pts.length; i++) {
    const p = toScreen(pts[i].x, pts[i].y);
    ctx.lineTo(p.x, p.y);
  }
  if (ui.occCursor) {
    const c = toScreen(ui.occCursor.x, ui.occCursor.y);
    ctx.lineTo(c.x, c.y);
  }
  ctx.strokeStyle = OCC_COLOR;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([6, 5]);
  ctx.stroke();
  ctx.setLineDash([]);
  // 够 3 个点就把闭合后的样子填出来，落笔前能看清形状
  if (pts.length >= 2 && ui.occCursor) {
    ctx.closePath();
    ctx.fillStyle = OCC_COLOR + '22';
    ctx.fill();
  }
  for (const p of pts) {
    const q = toScreen(p.x, p.y);
    ctx.beginPath();
    ctx.fillStyle = OCC_COLOR;
    ctx.arc(q.x, q.y, 3.5, 0, Math.PI * 2);
    ctx.fill();
  }
}

// 射线法：判断点是否落在多边形内，右键删除用
function pointInPolygon(x, y, pts) {
  let inside = false;
  for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
    const xi = pts[i].x || 0, yi = pts[i].y || 0;
    const xj = pts[j].x || 0, yj = pts[j].y || 0;
    if ((yi > y) !== (yj > y) &&
        x < ((xj - xi) * (y - yi)) / (yj - yi + 1e-12) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

function occHitTest(x, y) {
  const list = (world.state && world.state.occ_polygon) || [];
  for (const poly of list) {
    if (pointInPolygon(x, y, poly.point || [])) return poly.id;
  }
  return 0;
}

function render() {
  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  window.sceneWorkbench?.drawGrid(ctx);

  if (world.map && world.map.line) {
    for (const line of world.map.line) {
      if (line.kind === 'center') {
        drawPolyline(line.point, '#8798ad', devicePixelRatio, true);
      } else {
        drawPolyline(line.point, '#52667c', 1.5 * devicePixelRatio, false);
      }
    }
    if (view.laneLabel) drawLaneLabels(world.map.line);
  }

  const state = displayState();
  if (!state) return;

  if (ui.placingLead && state.ego) drawLeadPlacementZone(state.ego);

  const obstacleColor = (obs) =>
      obs.is_lead ? LEAD_COLOR : (TYPE_COLOR[obs.type] || TYPE_COLOR.unknown);

  // 障碍物预测轨迹先画，压在自车规划轨迹下面
  if (view.prediction) {
    for (const obs of state.obstacle || []) {
      const emphasis = obs.id === ui.selectedId || obs.is_lead;
      drawPolyline(obs.prediction_point, obstacleColor(obs) + (emphasis ? 'cc' : '55'),
                   emphasis ? 2 : 1.5, true);
    }
  }

  drawPlanningTrajectory(state.planning_point);

  for (const obs of state.obstacle || []) {
    const color = obstacleColor(obs);
    const selected = obs.id === ui.selectedId;
    const hovered = obs.id === ui.hoverId;
    const label = (obs.is_lead ? 'LEAD  ' : 'id' + obs.id + '  ')
                + obs.v.toFixed(1) + ' m/s';
    drawBox(obs, color + (selected ? '32' : '14'),
            selected || hovered ? color : color + 'bb', label);
  }

  if (state.trailer) {
    drawBox(state.trailer, '#2c7be5aa', '#2c7be5', null);
  }
  if (state.ego) {
    drawBox(state.ego, '#2563eb18', '#1d4ed8', 'EGO ' + state.ego.v.toFixed(1) + ' m/s');
  }

  drawOccPolygons(state.occ_polygon);
  drawPlacementGhost();
  drawOccDraft();
  window.sceneWorkbench?.drawOverlay(ctx);
}

function loop() {
  render();
  requestAnimationFrame(loop);
}

// ---------------- 命中测试 ----------------

function hitTest(wx, wy) {
  const state = displayState();
  if (!state) return 0;
  for (const obs of state.obstacle || []) {
    const dx = wx - obs.x;
    const dy = wy - obs.y;
    // 转到障碍物自身坐标系
    const cos = Math.cos(-obs.theta);
    const sin = Math.sin(-obs.theta);
    const lx = dx * cos - dy * sin;
    const ly = dx * sin + dy * cos;
    // 小目标给一点点击余量
    const halfL = Math.max(obs.length / 2, 1.0);
    const halfW = Math.max(obs.width / 2, 1.0);
    if (Math.abs(lx) <= halfL && Math.abs(ly) <= halfW) {
      return obs.id;
    }
  }
  return 0;
}

function selectedObstacle() {
  if (!displayState() || !ui.selectedId) return null;
  return (displayState().obstacle || []).find((o) => o.id === ui.selectedId) || null;
}

// ---------------- 交互 ----------------

function mousePos(event) {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  return { x: (event.clientX - rect.left) * dpr, y: (event.clientY - rect.top) * dpr };
}

// 鼠标绕画面中心转过的角度差，跨 ±π 时要绕回
function rotationDelta(from, to) {
  const a0 = Math.atan2(from.y - canvas.height / 2, from.x - canvas.width / 2);
  const a1 = Math.atan2(to.y - canvas.height / 2, to.x - canvas.width / 2);
  let d = a1 - a0;
  while (d > Math.PI) d -= 2 * Math.PI;
  while (d < -Math.PI) d += 2 * Math.PI;
  return d;
}

function setViewRotation(rad) {
  view.rot = Math.atan2(Math.sin(rad), Math.cos(rad));
  const deg = Math.round(-view.rot * 180 / Math.PI);
  text('opt-rot', ((deg % 360) + 360) % 360 + '°');
}

canvas.addEventListener('mousedown', (event) => {
  // 中键：浏览器默认是自动滚动，必须挡掉
  if (event.button === 1) event.preventDefault();

  const pos = mousePos(event);
  const w = toWorld(pos.x, pos.y);
  drag.active = true;
  drag.moved = false;
  drag.startX = drag.lastX = pos.x;
  drag.startY = drag.lastY = pos.y;
  drag.id = 0;

  // OCC 绘制模式：左键加顶点，右键闭合
  if (ui.drawingOcc && (event.button === 0 || event.button === 2)) {
    drag.active = false;
    if (event.button === 0) {
      ui.occPoints.push({ x: w.x, y: w.y });
      setOccHint(OCC_HINT_DEFAULT);
    } else {
      finishOccPolygon();
    }
    return;
  }

  // 右键：按在车上是删除，按在空白处是放新障碍物。
  // 用"按下时光标下有没有车"区分而不是用拖没拖——你不会特意把新车放在
  // 已有车正上方，所以手抖多拖几像素也不会把删除变成新建。
  if (event.button === 2) {
    // 「按在已有东西上就是删除」这条规则同样适用于 OCC 多边形
    const occ_id = occHitTest(w.x, w.y);
    if (occ_id) {
      drag.active = false;
      sendCommand({ type: 'REMOVE_OCC_POLYGON', id: occ_id });
      return;
    }
    drag.id = hitTest(w.x, w.y);
    if (drag.id) {
      drag.mode = 'delete';
    } else {
      drag.mode = 'place';
      ui.placeFrom = { x: w.x, y: w.y };
      ui.placeTo = null;
    }
    return;
  }
  if (event.button !== 0 && event.button !== 1) {
    drag.active = false;
    return;
  }

  // 中键 / Shift+左键 = 旋转画面，其余按原来：命中障碍物就拖它，否则平移
  if (event.button === 1 || event.shiftKey) {
    drag.mode = 'rotate';
    return;
  }
  drag.id = hitTest(w.x, w.y);
  drag.mode = drag.id ? 'obstacle' : 'pan';
  if (drag.id) {
    ui.selectedId = drag.id;
    updatePanel();
    window.dispatchEvent(new CustomEvent('sim-select-target', {detail:drag.id}));
  }
});

canvas.addEventListener('mousemove', (event) => {
  const pos = mousePos(event);
  const w = toWorld(pos.x, pos.y);

  if (ui.drawingOcc) {
    ui.occCursor = { x: w.x, y: w.y };
    return;
  }

  if (!drag.active) {
    ui.hoverId = hitTest(w.x, w.y);
    canvas.style.cursor = ui.placingLead ? 'copy'
        : (event.shiftKey ? 'grab' : (ui.hoverId ? 'move' : 'crosshair'));
    return;
  }

  // 放置障碍物：光标每动一下都要更新预览，不能等超过拖拽阈值
  if (drag.mode === 'place') {
    ui.placeTo = { x: w.x, y: w.y };
    return;
  }

  const moved = Math.hypot(pos.x - drag.startX, pos.y - drag.startY);
  if (moved > DRAG_THRESHOLD_PX) drag.moved = true;
  if (!drag.moved) return;

  if (drag.mode === 'rotate') {
    setViewRotation(view.rot + rotationDelta(
        { x: drag.lastX, y: drag.lastY }, pos));
    canvas.style.cursor = 'grabbing';
  } else if (drag.mode === 'obstacle') {
    sendCommand({ type: 'MOVE_OBSTACLE', id: drag.id, x: w.x, y: w.y });
  } else {
    // 平移视角；画面转过之后要按当前旋转换算世界位移
    const du = pos.x - drag.lastX;
    const dv = pos.y - drag.lastY;
    const c = Math.cos(view.rot);
    const s = Math.sin(view.rot);
    const dx = -(du * c + dv * s) / view.scale;
    const dy = -(du * s - dv * c) / view.scale;
    // 跟随时拖拽只改取景偏移，镜头继续跟着自车走；
    // cx/cy 同时先动一下，否则要等下一帧 fetchState 才跟手
    if (view.follow) {
      view.offX += dx;
      view.offY += dy;
    }
    view.cx += dx;
    view.cy += dy;
  }
  drag.lastX = pos.x;
  drag.lastY = pos.y;
});

canvas.addEventListener('mouseup', (event) => {
  if (drag.active && drag.mode === 'delete') {
    sendCommand({ type: 'REMOVE_OBSTACLE', id: drag.id });
    if (ui.selectedId === drag.id) ui.selectedId = 0;
  } else if (drag.active && drag.mode === 'place' && ui.placeFrom) {
    spawnAt(ui.placeFrom.x, ui.placeFrom.y, placementTheta());
    ui.placeFrom = null;
    ui.placeTo = null;
  } else if (drag.active && !drag.moved && drag.mode === 'pan') {
    const pos = mousePos(event);
    const w = toWorld(pos.x, pos.y);
    if (ui.placingLead) {
      placeLeadAt(w.x, w.y);
    } else {
      // 没武装时点空白只是取消选中，不再误生成障碍物
      ui.selectedId = 0;
      updatePanel();
    }
  }
  drag.active = false;
  drag.mode = '';
  drag.id = 0;
  canvas.style.cursor = ui.placingLead ? 'copy' : 'crosshair';
});

// 右键手势要靠 mousedown/mouseup 完成，这里只负责挡掉浏览器菜单
canvas.addEventListener('contextmenu', (event) => event.preventDefault());

canvas.addEventListener('dblclick', (event) => {
  if (ui.drawingOcc) {
    event.preventDefault();
    finishOccPolygon();
  }
});

canvas.addEventListener('wheel', (event) => {
  event.preventDefault();
  const factor = event.deltaY < 0 ? 1.15 : 1 / 1.15;
  view.scale = Math.min(30, Math.max(0.5, view.scale * factor));
}, { passive: false });

window.addEventListener('keydown', (event) => {
  if (ui.drawingOcc) {
    if (event.key === 'Enter') { event.preventDefault(); finishOccPolygon(); return; }
    if (event.key === 'Backspace') {
      event.preventDefault();
      ui.occPoints.pop();
      return;
    }
    if (event.key === 'Escape') { setDrawingOcc(false); return; }
  }
  if (event.key === 'Escape') {
    // 取消进行中的右键放置手势（松手前反悔）与领航车武装
    if (drag.mode === 'place') {
      drag.active = false;
      drag.mode = '';
    }
    ui.placeFrom = null;
    ui.placeTo = null;
    if (ui.placingLead) setPlacingLead(false);
    return;
  }
  if (event.target.tagName === 'INPUT' || event.target.tagName === 'SELECT') return;

  if (event.key === ' ') {
    event.preventDefault();
    togglePause();
    return;
  }
  if (event.key === 'r' || event.key === 'R') {
    setViewRotation(0);
    return;
  }
  if (event.key === 'c' || event.key === 'C') {
    centerOnEgo();
    return;
  }

  const obs = selectedObstacle();
  if (!obs) return;
  const map = {
    ArrowUp:    () => sendCommand({ type: 'ACCELERATE_OBSTACLE', id: obs.id, value: 2 }),
    ArrowDown:  () => sendCommand({ type: 'ACCELERATE_OBSTACLE', id: obs.id, value: -2 }),
    // Shift+←→ 是贴线行驶，不带 Shift 才是变道
    ArrowLeft:  () => sendCommand({
        type: event.shiftKey ? 'SET_OBSTACLE_OFFSET' : 'CHANGE_OBSTACLE_LANE',
        id: obs.id, direction: 1 }),
    ArrowRight: () => sendCommand({
        type: event.shiftKey ? 'SET_OBSTACLE_OFFSET' : 'CHANGE_OBSTACLE_LANE',
        id: obs.id, direction: -1 }),
    Delete:     () => { sendCommand({ type: 'REMOVE_OBSTACLE', id: obs.id }); ui.selectedId = 0; },
  };
  const action = map[event.key];
  if (action) {
    event.preventDefault();
    action();
  }
});

function spawnAt(x, y, theta) {
  const value = (id) => parseFloat(document.getElementById(id).value) || 0;
  sendCommand({
    type: 'SPAWN_OBSTACLE',
    obstacle: {
      type: document.getElementById('new-type').value,
      path_type: document.getElementById('new-path').value,
      target_speed: value('new-speed'),
      length: value('new-length'),
      width: value('new-width'),
      use_idm: document.getElementById('new-idm').checked,
      use_pose: true,
      x: x,
      y: y,
      theta: theta,
    },
  }).then((result) => {
    if (result.ok) {
      ui.selectedId = result.id;
      setObsHint('已放置 id ' + result.id, false);
      fadeHint('obs-hint', 2000, OBS_HINT_DEFAULT);
    }
  });
}

// OCC 绘制模式：与放置领航车互斥
function setDrawingOcc(on) {
  ui.drawingOcc = on;
  if (on) setPlacingLead(false);
  ui.occPoints = [];
  ui.occCursor = null;
  const btn = document.getElementById('btn-occ-draw');
  btn.classList.toggle('armed', on);
  btn.textContent = on ? '绘制中（Esc 取消）' : '画 OCC 多边形…';
  canvas.style.cursor = on ? 'crosshair' : 'crosshair';
  setOccHint(on ? OCC_HINT_DEFAULT : '');
}

function setOccHint(message, isError) {
  const el = document.getElementById('occ-hint');
  el.textContent = message;
  el.classList.toggle('error', !!isError);
}

// 闭合并下发；不足 3 点服务端也会拒，这里先挡一道给出即时反馈
function finishOccPolygon() {
  if (ui.occPoints.length < 3) {
    setOccHint('至少需要 3 个点', true);
    return;
  }
  sendCommand({ type: 'ADD_OCC_POLYGON',
                point: ui.occPoints.map((p) => ({ x: p.x, y: p.y })) })
      .then((r) => {
        if (r.ok) {
          setOccHint('已生成 id ' + r.id + '，可继续画');
          fadeHint('occ-hint', 2000, OCC_HINT_DEFAULT);
        }
      });
  ui.occPoints = [];
  ui.occCursor = null;
}

function setObsHint(message, isError) {
  const el = document.getElementById('obs-hint');
  el.textContent = message;
  el.classList.toggle('error', !!isError);
}

function leadCruiseInput() {
  const raw = document.getElementById('lead-cruise').value;
  // 留空 = 跟随自车当前车速，服务端按 <=0 处理
  return raw === '' ? 0 : (parseFloat(raw) || 0);
}

function placeLeadAt(x, y) {
  sendCommand({ type: 'SPAWN_LEAD', x: x, y: y, value: leadCruiseInput() })
      .then((result) => {
        if (result.ok) {
          setPlacingLead(false);
          setHint('领航车已放置', false);
          fadeHint('lead-hint', 2500);
        }
        // 被拒时保持放置模式，用户可以直接换个位置再点
      });
}

// 放置模式：改光标 + 按钮高亮，并在图上画出可放置区间
function setPlacingLead(on) {
  ui.placingLead = on;
  if (on && ui.drawingOcc) setDrawingOcc(false);
  const btn = document.getElementById('btn-lead-place');
  btn.classList.toggle('armed', on);
  btn.textContent = on ? '点图放置（Esc 取消）' : '放置领航车…';
  canvas.style.cursor = on ? 'copy' : 'crosshair';
  setHint(on ? '在自车前方点击放置领航车' : '', false);
}

// ---------------- 暂停 ----------------
// 暂停只冻结世界步进，planning/control 仍在跑、topic 也照发，
// 所以恢复时不会有一帧输入超时导致的重新起步。
let paused = false;

function togglePause() {
  setPaused(!paused);
}

function setPaused(on) {
  sendCommand({ type: 'SET_PAUSED', value: on ? 1 : 0 }).then((r) => {
    if (r.ok) applyPaused(on);
  });
}

// 后端是暂停状态的唯一来源，这里只同步显示
function applyPaused(on) {
  paused = on;
  const btn = document.getElementById('btn-pause');
  btn.textContent = on ? '▶ 继续' : '⏸ 暂停';
  btn.classList.toggle('armed', on);
  document.getElementById('paused-badge').hidden = !on;
}

function setHint(message, isError) {
  const el = document.getElementById('lead-hint');
  el.textContent = message;
  el.classList.toggle('error', !!isError);
}

// 新建障碍物分区的常驻操作提示，放置反馈淡出后要还原成它
const OBS_HINT_DEFAULT = '在图上右键按下定位置、拖动定朝向';

// 提示几秒后自动还原（默认清空），免得一条反馈一直占着位置
function fadeHint(id, delay, restore) {
  const el = document.getElementById(id);
  const shown = el.textContent;
  setTimeout(() => {
    if (el.textContent === shown) {
      el.textContent = restore || '';
      el.classList.remove('error');
    }
  }, delay);
}

// ---------------- 面板 ----------------

function setStatus(message) {
  document.getElementById('tb-scenario').textContent = message;
}

function text(id, value) {
  const el = document.getElementById(id);
  if (el) el.textContent = value;
}

function updateTopbar(state) {
  // status 形如 "oval_3lane / kinematics"，拆成场景名 + 控制模式
  const parts = (state.status || '').split(' / ');
  text('tb-scenario', parts[0] || '-');
  text('tb-mode', parts[1] || '-');
  text('tb-elapsed', (state.elapsed_sec || 0).toFixed(1) + ' s');
  text('tb-count', String((state.obstacle || []).length));
  if (!!state.paused !== paused) applyPaused(!!state.paused);

  const controlEl = document.getElementById('tb-control');
  controlEl.textContent = state.control_valid ? '在线' : '无指令';
  controlEl.className = 'm-value ' + (state.control_valid ? '' : 'off');

  if (!state.ego) return;
  text('tb-speed', state.ego.v.toFixed(2));
  text('tb-speed-kmh', (state.ego.v * 3.6).toFixed(0) + ' km/h');

  const accEl = document.getElementById('tb-acc');
  const acc = state.ego.a;
  accEl.textContent = acc.toFixed(2);
  // 加速 / 减速用颜色区分，跑仿真时最关心的就是这个方向
  accEl.className = 'm-value ' + (acc > 0.05 ? 'pos' : (acc < -0.05 ? 'neg' : ''));

  const platoonEl = document.getElementById('tb-platoon');
  if (state.lead_id) {
    platoonEl.textContent = PSM_STATE_NAME[state.platoon_state] || state.platoon_state;
    platoonEl.className = 'm-value';
  } else {
    // 没有领航车是正常状态，不是告警
    platoonEl.textContent = '无';
    platoonEl.className = 'm-value dim';
  }
}

// 编队分区常驻：任何场景都能随时加/删领航车
const LEAD_ALWAYS_ENABLED = ['lead-place', 'lead-ahead', 'platoon-speed'];

function updatePlatoon(state) {
  const lead = (state.obstacle || []).find((o) => o.is_lead) || null;
  document.getElementById('lead-id').textContent =
      lead ? 'id ' + lead.id : '无';
  text('lead-speed', lead ? lead.v.toFixed(2) + ' m/s' : '-');
  if (lead && state.ego) {
    text('lead-gap', Math.hypot(lead.x - state.ego.x, lead.y - state.ego.y).toFixed(1) + ' m');
  } else {
    text('lead-gap', '-');
  }

  // 下拉框跟随后端状态，但用户正在操作时不抢焦点
  const select = document.getElementById('platoon-state');
  if (document.activeElement !== select) {
    select.value = String(state.platoon_state || 0);
  }
  const speedInput = document.getElementById('platoon-speed');
  if (document.activeElement !== speedInput && speedInput.dataset.synced !== '1') {
    speedInput.value = (state.platoon_target_speed_kph || 0).toFixed(0);
    speedInput.dataset.synced = '1';
  }

  const modeSelect = document.getElementById('lead-mode');
  if (document.activeElement !== modeSelect) {
    modeSelect.value = String(state.leader_vehicle_mode_req || 2);
  }

  // 没有领航车时，只有放置类按钮可用；调速/变道那一块直接收起
  document.getElementById('lead-controls').hidden = !lead;
  document.querySelectorAll('#platoon-section button[data-act]').forEach((btn) => {
    btn.disabled = !lead && !LEAD_ALWAYS_ENABLED.includes(btn.dataset.act);
  });
  document.querySelector('#platoon-section button[data-act="lead-remove"]').disabled = !lead;

  renderTelemetry('tm-platoon', state.platoon_info);
}

function updatePanel() {
  const state = displayState();
  if (!state) return;

  updateTopbar(state);
  updatePlatoon(state);

  const obs = selectedObstacle();
  const badge = document.getElementById('sel-id');
  // 没选中时整块控件收起来：一堆禁用按钮占着 200 多像素没有意义
  document.getElementById('sel-controls').hidden = !obs;
  document.getElementById('sel-empty').textContent = obs ? '' : '点图上的障碍物以选中';
  if (!obs) {
    badge.textContent = '无';
  } else {
    badge.textContent = 'id ' + obs.id;
    text('sel-type', obs.type + ' / ' + obs.path_type);
    text('sel-speed', obs.v.toFixed(2) + ' m/s');
    text('sel-target', obs.target_speed.toFixed(2) + ' m/s');
    text('sel-lane', obs.lane_id + (obs.target_lane_id !== obs.lane_id
        ? ' → ' + obs.target_lane_id + '（变道中）' : ''));
    text('sel-offset', OFFSET_NAME[obs.lane_offset || 0]);
  }
  // 编队分区的按钮由 updatePlatoon 管，这里只管障碍物那几个
  document.querySelectorAll('.panel section:not(#platoon-section) button[data-act]')
      .forEach((btn) => {
        const act = btn.dataset.act;
        const global = ['clear', 'reset', 'pause', 'rot-zero', 'view-center',
                        'occ-draw', 'occ-ahead', 'occ-clear',
                        'traffic-set', 'traffic-off'].includes(act);
        btn.disabled = !global && !obs;
      });

  // 镜头偏离自车时把「回到自车」点亮，否则看不出画面为什么没对着车
  const offset = Math.hypot(view.offX, view.offY);
  document.getElementById('btn-view-center')
      .classList.toggle('armed', !view.follow || offset > 1);

  text('occ-count', String((state.occ_polygon || []).length));

  // 车流：徽标显示窗口内车数，密度输入框只在用户没在编辑时才跟随后端
  text('traffic-count', String(state.traffic_count || 0));
  const densityInput = document.getElementById('traffic-density');
  if (document.activeElement !== densityInput) {
    const density = state.traffic_density || 0;
    if (density > 0) densityInput.value = String(density);
  }
  const speedInput = document.getElementById('traffic-speed');
  if (document.activeElement !== speedInput && state.traffic_speed > 0) {
    speedInput.value = String(Math.round(state.traffic_speed * 10) / 10);
  }
  text('traffic-hint', (state.traffic_density || 0) > 0 ? '' : '车流已关闭');

  renderTelemetry('tm-planning', state.planning_info);
  renderTelemetry('tm-chassis', state.chassis_info);
  renderTelemetry('tm-control', state.control_info);
  renderTelemetry('tm-safety', state.safety_info);
  renderTelemetry('tm-safety-monitor', state.safety_monitor_info);
}

const DECISION_LINE = /^(\s*id\s+)(\d+)(\s+)([A-Z_]+)(\s+.*)?$/;

function escapeHtml(text) {
  return text.replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));
}

// 把一块多行文本渲染成行；决策行做成可点的，点了在图上选中对应障碍物
function renderTelemetry(elementId, text) {
  const box = document.getElementById(elementId);
  if (!box) return;
  const raw = text || '';
  // 内容没变就不重建 DOM，否则 20Hz 刷新会打断选中态和滚动位置
  if (box.dataset.raw === raw && box.dataset.sel === String(ui.selectedId)) return;
  box.dataset.raw = raw;
  box.dataset.sel = String(ui.selectedId);

  box.innerHTML = raw.split('\n').map((line) => {
    const match = line.match(DECISION_LINE);
    if (match) {
      const id = parseInt(match[2], 10);
      const kind = match[4].toLowerCase();
      const active = id === ui.selectedId ? ' active' : '';
      return '<div class="decision d-' + kind + active + '" data-obs-id="' + id + '">'
           + escapeHtml(line) + '</div>';
    }
    // 需要注意的状态整行标黄
    if (/等待|invalid|ESTOP|YES/.test(line)) {
      return '<div class="warn">' + escapeHtml(line) + '</div>';
    }
    // "key   value" 里的 key 压暗，让数值跳出来
    const kv = line.match(/^(\s*[a-z_]+\s+)(.*)$/);
    if (kv) {
      return '<div><span class="k">' + escapeHtml(kv[1]) + '</span>'
           + escapeHtml(kv[2]) + '</div>';
    }
    return '<div>' + escapeHtml(line) + '</div>';
  }).join('');
}

document.getElementById('telemetry').addEventListener('click', (event) => {
  const row = event.target.closest('.decision[data-obs-id]');
  if (row) {
    ui.selectedId = parseInt(row.dataset.obsId, 10);
    updatePanel();
  }
});

// 分区标题点击折叠，选择记在 localStorage，刷新后保持
document.querySelectorAll('.panel section').forEach((sec) => {
  const key = 'sim.collapsed.' + sec.id;
  if (localStorage.getItem(key) === '1') sec.classList.add('collapsed');
  const head = sec.querySelector('.sec-head');
  if (head) {
    head.addEventListener('click', () => {
      const on = sec.classList.toggle('collapsed');
      localStorage.setItem(key, on ? '1' : '0');
    });
  }
});

document.getElementById('tm-toggle').addEventListener('click', () => {
  document.getElementById('telemetry').classList.toggle('collapsed');
  // 底栏高度变了，canvas 要重新取尺寸
  setTimeout(resize, 200);
});

function leadId() {
  return world.state ? (world.state.lead_id || 0) : 0;
}

// 顶栏 + 左右两栏共用一个委托，挂在 #app 上；
// canvas 上的点击 closest() 返回 null，不受影响
document.getElementById('app').addEventListener('click', (event) => {
  const btn = event.target.closest('button[data-act]');
  if (!btn) return;
  const id = ui.selectedId;
  const lead = leadId();
  switch (btn.dataset.act) {
    // 领航车就是一个普通 agent，复用同一套障碍物命令，只是换成它的 id
    case 'lead-speed':
      sendCommand({ type: 'SET_OBSTACLE_SPEED', id: lead,
                    value: parseFloat(document.getElementById('lead-set-speed').value) || 0 });
      return;
    case 'lead-acc':   sendCommand({ type: 'ACCELERATE_OBSTACLE', id: lead, value: 2 }); return;
    case 'lead-dec':   sendCommand({ type: 'ACCELERATE_OBSTACLE', id: lead, value: -2 }); return;
    case 'lead-left':  sendCommand({ type: 'CHANGE_OBSTACLE_LANE', id: lead, direction: 1 }); return;
    case 'lead-right': sendCommand({ type: 'CHANGE_OBSTACLE_LANE', id: lead, direction: -1 }); return;
    case 'lead-off-left':  sendCommand({ type: 'SET_OBSTACLE_OFFSET', id: lead, direction: 1 }); return;
    case 'lead-off-right': sendCommand({ type: 'SET_OBSTACLE_OFFSET', id: lead, direction: -1 }); return;
    case 'lead-stop':  sendCommand({ type: 'SET_OBSTACLE_SPEED', id: lead, value: 0 }); return;
    case 'lead-place': setPlacingLead(!ui.placingLead); return;
    case 'lead-remove':
      setPlacingLead(false);
      sendCommand({ type: 'REMOVE_LEAD' }).then(() => setHint('领航车已移除', false));
      return;
    case 'lead-ahead':
      sendCommand({ type: 'SPAWN_LEAD', value: leadCruiseInput() })
          .then((r) => { if (r.ok) setHint('已在自车前方生成领航车', false); });
      return;
    case 'platoon-speed':
      sendCommand({ type: 'SET_PLATOON_SPEED',
                    value: parseFloat(document.getElementById('platoon-speed').value) || 0 });
      return;
  }
  switch (btn.dataset.act) {
    case 'pause':       togglePause(); return;
    case 'rot-zero':    setViewRotation(0); return;
    case 'view-center': centerOnEgo(); return;
    case 'occ-draw':    setDrawingOcc(!ui.drawingOcc); return;
    case 'occ-ahead':
      sendCommand({ type: 'ADD_OCC_AHEAD',
                    value: parseFloat(document.getElementById('occ-ahead').value) || 60 })
          .then((r) => { if (r.ok) { setOccHint('已在前方生成 id ' + r.id);
                                     fadeHint('occ-hint', 2000); } });
      return;
    case 'occ-clear':   sendCommand({ type: 'CLEAR_OCC_POLYGONS' }); return;
    case 'traffic-set': {
      // 先定速再定密度：密度那条会立刻开始补车，新车才用得上新速度
      const speed = parseFloat(document.getElementById('traffic-speed').value);
      const density = parseFloat(
          document.getElementById('traffic-density').value) || 0;
      const setDensity = () =>
          sendCommand({ type: 'SET_TRAFFIC_DENSITY', value: density });
      if (speed > 0) {
        sendCommand({ type: 'SET_TRAFFIC_SPEED', value: speed }).then(setDensity);
      } else {
        setDensity();
      }
      return;
    }
    case 'traffic-off':
      sendCommand({ type: 'SET_TRAFFIC_DENSITY', value: 0 });
      return;
  }
  switch (btn.dataset.act) {
    case 'set-speed':
      sendCommand({ type: 'SET_OBSTACLE_SPEED', id: id,
                    value: parseFloat(document.getElementById('sel-set-speed').value) || 0 });
      break;
    case 'acc':    sendCommand({ type: 'ACCELERATE_OBSTACLE', id: id, value: 2 }); break;
    case 'dec':    sendCommand({ type: 'ACCELERATE_OBSTACLE', id: id, value: -2 }); break;
    case 'left':   sendCommand({ type: 'CHANGE_OBSTACLE_LANE', id: id, direction: 1 }); break;
    case 'right':  sendCommand({ type: 'CHANGE_OBSTACLE_LANE', id: id, direction: -1 }); break;
    case 'off-left':  sendCommand({ type: 'SET_OBSTACLE_OFFSET', id: id, direction: 1 }); break;
    case 'off-right': sendCommand({ type: 'SET_OBSTACLE_OFFSET', id: id, direction: -1 }); break;
    case 'remove': sendCommand({ type: 'REMOVE_OBSTACLE', id: id }); ui.selectedId = 0; break;
    case 'clear':  sendCommand({ type: 'CLEAR_OBSTACLES' }); ui.selectedId = 0; break;
    case 'reset':  sendCommand({ type: 'RESET_SCENARIO' }); ui.selectedId = 0; break;
  }
});

document.getElementById('platoon-state').addEventListener('change', (event) => {
  sendCommand({ type: 'SET_PLATOON_STATE', value: parseInt(event.target.value, 10) });
});

document.getElementById('lead-mode').addEventListener('change', (event) => {
  sendCommand({ type: 'SET_LEAD_MODE', value: parseInt(event.target.value, 10) });
});

// 勾选框与 view.follow 始终一致（「回到自车」会从代码里把它勾上）
function setFollow(on) {
  view.follow = on;
  document.getElementById('opt-follow').checked = on;
}

// 清掉拖出来的取景偏移并重新跟随自车
function centerOnEgo() {
  view.offX = 0;
  view.offY = 0;
  setFollow(true);
}

document.getElementById('opt-follow').addEventListener('change', (event) => {
  setFollow(event.target.checked);
});

document.getElementById('opt-prediction').addEventListener('change', (event) => {
  view.prediction = event.target.checked;
});

document.getElementById('opt-lane-label').addEventListener('change', (event) => {
  view.laneLabel = event.target.checked;
});

// ---------------- 启动 ----------------

// 轨迹色带图例：直接用 colorBar 采样铺成 CSS 渐变，和画布同一套取色
function buildSpeedLegend() {
  const stops = [];
  for (let i = 0; i <= 10; i++) {
    const t = i / 10;   // 0 = 静止, 1 = SPEED_MAX
    stops.push(speedColor(t * SPEED_MAX) + ' ' + (t * 100) + '%');
  }
  document.getElementById('speed-legend').style.background =
      'linear-gradient(to right, ' + stops.join(', ') + ')';
  text('legend-max', SPEED_MAX.toFixed(0) + ' m/s');
}

window.addEventListener('resize', resize);
resize();
buildSpeedLegend();
setViewRotation(0);
function startSimulationView() {
  fetchMap();
  fetchState();
  setInterval(fetchState, 1000 / STATE_HZ);
  loop();
}
