// 虚拟场景库数据模型 + pb.txt 序列化/解析（与 virtual_scene.proto 兼容，零外部依赖）

export const MOTIONS = [
  "CONSTANT_VELOCITY", "CUT_IN", "CUT_OUT", "DECELERATE",
  "REAR_APPROACH", "STATIC_WORLD", "MOVE_TO", "ACCELERATE", "BRAKE", "CRUISE",
] as const;
export type Motion = (typeof MOTIONS)[number];

export const TYPES: { value: number; label: string; sub: number; len: number; wid: number; hei: number }[] = [
  { value: 1, label: "车辆 VEHICLE", sub: 1, len: 4.5, wid: 1.8, hei: 1.5 },
  { value: 1, label: "货运挂车 FREIGHT", sub: 5, len: 12.0, wid: 2.5, hei: 3.5 },
  { value: 2, label: "两轮 BICYCLE", sub: 9, len: 2.0, wid: 0.8, hei: 1.6 },
  { value: 5, label: "行人 PEDESTRIAN", sub: 19, len: 0.6, wid: 0.6, hei: 1.7 },
  { value: 3, label: "隔离物 BARRIER", sub: 11, len: 1.0, wid: 0.5, hei: 1.0 },
  { value: 4, label: "标志牌 SIGN", sub: 17, len: 1.0, wid: 0.3, hei: 1.6 },
  { value: 12, label: "静态障碍 STATIC", sub: 11, len: 0.5, wid: 0.5, hei: 1.0 },
];

export interface VObject {
  id: number;
  type: number; sub_type: number;
  length: number; width: number; height: number;
  spawn_x: number; spawn_y: number; heading_offset: number;
  speed_mode: "ABSOLUTE" | "EGO_PLUS_DELTA";
  speed: number;
  motion: Motion;
  target_x: number; target_y: number;
  duration: number;
  lifetime: number;
}
export interface VScenario { id: number; name: string; category: string; objects: VObject[]; }
export interface VLibrary { scenarios: VScenario[]; categories: string[]; }

export function defaultObject(id: number): VObject {
  return {
    id, type: 1, sub_type: 1, length: 4.5, width: 1.8, height: 1.5,
    spawn_x: 30, spawn_y: 3.5, heading_offset: 0,
    speed_mode: "ABSOLUTE", speed: 15,
    motion: "CUT_IN", target_x: 40, target_y: 0, duration: 3, lifetime: 20,
  };
}
export function defaultLibrary(): VLibrary {
  return {
    categories: ["fmea_demo"],
    scenarios: [{ id: 1, name: "cut_in_1", category: "fmea_demo", objects: [defaultObject(1)] }],
  };
}

const f = (n: number) => (Number.isFinite(n) ? String(n) : "0");

export function toPbTxt(lib: VLibrary): string {
  const lines: string[] = [];
  for (const s of lib.scenarios) {
    lines.push("scenario {");
    lines.push(`  id: ${s.id}`);
    lines.push(`  name: "${s.name}"`);
    if (s.category) lines.push(`  category: "${s.category}"`);
    for (const o of s.objects) {
      lines.push("  object {");
      lines.push(`    id: ${o.id}`);
      lines.push(`    shape { kind: PREDICTION type: ${o.type} sub_type: ${o.sub_type} length: ${f(o.length)} width: ${f(o.width)} height: ${f(o.height)} is_debug_obstacle: 1 }`);
      lines.push(`    spawn { x_m: ${f(o.spawn_x)} y_m: ${f(o.spawn_y)} heading_offset_rad: ${f(o.heading_offset)} }`);
      if (o.speed_mode === "ABSOLUTE") lines.push(`    speed { mode: ABSOLUTE absolute_mps: ${f(o.speed)} }`);
      else lines.push(`    speed { mode: EGO_PLUS_DELTA delta_mps: ${f(o.speed)} }`);
      lines.push(`    motion { type: ${o.motion} target_x_m: ${f(o.target_x)} target_y_m: ${f(o.target_y)} duration_sec: ${f(o.duration)} }`);
      lines.push(`    lifetime_sec: ${f(o.lifetime)}`);
      lines.push("  }");
    }
    lines.push("}");
  }
  for (const c of lib.categories) lines.push(`category: "${c}"`);
  return lines.join("\n") + "\n";
}

// 宽松解析：提取 scenario/object 块与标量字段，兼容引擎产出的 pb.txt
export function fromPbTxt(text: string): VLibrary {
  const lib: VLibrary = { scenarios: [], categories: [] };
  const catRe = /^category:\s*"([^"]*)"/gm;
  let m: RegExpExecArray | null;
  while ((m = catRe.exec(text))) lib.categories.push(m[1]);
  const scenBlocks = text.split(/^scenario\s*\{/m).slice(1);
  for (const block of scenBlocks) {
    const s: VScenario = { id: 0, name: "", category: "", objects: [] };
    s.id = num(block, /\bid:\s*(-?\d+)/) ?? 0;
    s.name = str(block, /\bname:\s*"([^"]*)"/) ?? "";
    s.category = str(block, /\bcategory:\s*"([^"]*)"/) ?? "";
    const objBlocks = block.split(/^\s*object\s*\{/m).slice(1);
    for (const ob of objBlocks) {
      const o = defaultObject(0);
      o.id = num(ob, /\bid:\s*(-?\d+)/) ?? 0;
      o.type = num(ob, /\btype:\s*(\d+)/) ?? 1;
      o.sub_type = num(ob, /\bsub_type:\s*(\d+)/) ?? 1;
      o.length = num(ob, /\blength:\s*([-\d.eE]+)/) ?? o.length;
      o.width = num(ob, /\bwidth:\s*([-\d.eE]+)/) ?? o.width;
      o.height = num(ob, /\bheight:\s*([-\d.eE]+)/) ?? o.height;
      o.spawn_x = num(ob, /\bx_m:\s*([-\d.eE]+)/) ?? o.spawn_x;
      o.spawn_y = num(ob, /\by_m:\s*([-\d.eE]+)/) ?? o.spawn_y;
      o.heading_offset = num(ob, /\bheading_offset_rad:\s*([-\d.eE]+)/) ?? 0;
      o.speed_mode = /mode:\s*EGO_PLUS_DELTA/.test(ob) ? "EGO_PLUS_DELTA" : "ABSOLUTE";
      o.speed = num(ob, /\babsolute_mps:\s*([-\d.eE]+)/) ?? num(ob, /\bdelta_mps:\s*([-\d.eE]+)/) ?? o.speed;
      const mt = str(ob, /\btype:\s*([A-Z_]+)/);
      if (mt && (MOTIONS as readonly string[]).includes(mt)) o.motion = mt as Motion;
      o.target_x = num(ob, /\btarget_x_m:\s*([-\d.eE]+)/) ?? o.target_x;
      o.target_y = num(ob, /\btarget_y_m:\s*([-\d.eE]+)/) ?? o.target_y;
      o.duration = num(ob, /\bduration_sec:\s*([-\d.eE]+)/) ?? o.duration;
      o.lifetime = num(ob, /\blifetime_sec:\s*([-\d.eE]+)/) ?? o.lifetime;
      s.objects.push(o);
    }
    lib.scenarios.push(s);
  }
  if (lib.scenarios.length === 0) return defaultLibrary();
  return lib;
}
function num(s: string, re: RegExp): number | undefined {
  const m = s.match(re); return m ? parseFloat(m[1]) : undefined;
}
function str(s: string, re: RegExp): string | undefined {
  const m = s.match(re); return m ? m[1] : undefined;
}
