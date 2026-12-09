// 俯视预览：ego 在原点，x 前(上) y 左。运动语义对齐引擎（CUT_IN 在 duration 内横向插值）。
import type { VLibrary, VObject } from "./library";

const clamp = (v: number, a: number, b: number) => Math.max(a, Math.min(b, v));
const lerp = (a: number, b: number, t: number) => a + (b - a) * t;

export function objectPose(o: VObject, t: number, egoSpeed: number): { x: number; y: number; heading: number } {
  const dur = Math.max(0.1, o.duration);
  const k = clamp(t / dur, 0, 1);
  const relV = o.speed_mode === "ABSOLUTE" ? o.speed - egoSpeed : o.speed;
  let x = o.spawn_x;
  let y = o.spawn_y;
  let heading = o.heading_offset;
  switch (o.motion) {
    case "CUT_IN":
    case "CUT_OUT":
      y = lerp(o.spawn_y, o.target_y, k);
      x = o.spawn_x + relV * t;
      heading = o.heading_offset + Math.atan2(o.target_y - o.spawn_y, Math.max(1, relV * dur)) * (k < 1 ? 1 : 0);
      break;
    case "MOVE_TO":
      x = lerp(o.spawn_x, o.target_x, k);
      y = lerp(o.spawn_y, o.target_y, k);
      break;
    case "DECELERATE":
    case "BRAKE": {
      const v = Math.max(0, o.speed - 1.5 * t);
      x = o.spawn_x + (v - egoSpeed) * t;
      break;
    }
    case "ACCELERATE": {
      const v = o.speed + 1.5 * t;
      x = o.spawn_x + (v - egoSpeed) * t;
      break;
    }
    case "REAR_APPROACH":
      x = o.spawn_x + relV * t;
      break;
    case "STATIC_WORLD":
      x = o.spawn_x - egoSpeed * t;
      break;
    default: // CONSTANT_VELOCITY / CRUISE
      x = o.spawn_x + relV * t;
  }
  return { x, y, heading };
}

export function drawScene(
  ctx: CanvasRenderingContext2D,
  lib: VLibrary,
  scenarioId: number,
  t: number,
  egoSpeed: number,
  W: number,
  H: number,
) {
  ctx.clearRect(0, 0, W, H);
  const scale = 6; // px/m
  const egoX = W / 2;
  const egoY = H - 70;
  const toPx = (x: number, y: number) => [egoX - y * scale, egoY - x * scale] as const;

  // 背景
  ctx.fillStyle = "#101418";
  ctx.fillRect(0, 0, W, H);
  // 车道线（3 车道，宽 3.75）
  ctx.strokeStyle = "#2c343c";
  ctx.lineWidth = 1;
  for (const ly of [-5.625, -1.875, 1.875, 5.625]) {
    const [px] = toPx(0, ly);
    ctx.beginPath();
    ctx.moveTo(px, 0);
    ctx.lineTo(px, H);
    ctx.stroke();
  }
  // 距离刻度
  ctx.fillStyle = "#4a5560";
  ctx.font = "10px sans-serif";
  for (let d = 0; d <= 80; d += 20) {
    const [, py] = toPx(d, 0);
    ctx.fillText(`${d}m`, 4, py + 3);
    ctx.strokeStyle = "#1c232a";
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(W, py); ctx.stroke();
  }

  const scen = lib.scenarios.find((s) => s.id === scenarioId) ?? lib.scenarios[0];
  if (!scen) return;

  // 目标
  for (const o of scen.objects) {
    const p = objectPose(o, t, egoSpeed);
    const [cx, cy] = toPx(p.x, p.y);
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(-p.heading);
    const w = o.width * scale;
    const l = o.length * scale;
    ctx.fillStyle = o.motion === "CUT_IN" ? "#e0a030" : o.motion === "CUT_OUT" ? "#40a0e0" : "#708090";
    ctx.strokeStyle = "#c0c8d0";
    ctx.fillRect(-w / 2, -l / 2, w, l);
    ctx.strokeRect(-w / 2, -l / 2, w, l);
    ctx.restore();
    ctx.fillStyle = "#c0c8d0";
    ctx.font = "10px sans-serif";
    ctx.fillText(`#${o.id} ${o.motion}`, cx + 8, cy);
  }

  // ego（牵引车矩形）
  const [ex, ey] = toPx(0, 0);
  ctx.fillStyle = "#30c060";
  ctx.strokeStyle = "#a0f0c0";
  const ew = 2.5 * scale;
  const el = 6.0 * scale;
  ctx.fillRect(ex - ew / 2, ey - el / 2, ew, el);
  ctx.strokeRect(ex - ew / 2, ey - el / 2, ew, el);
  ctx.fillStyle = "#a0f0c0";
  ctx.fillText("ego", ex + 10, ey);

  // 时间
  ctx.fillStyle = "#e0e6ec";
  ctx.font = "12px sans-serif";
  ctx.fillText(`t = ${t.toFixed(1)} s   ego ${egoSpeed.toFixed(1)} m/s`, W - 180, 18);
}
