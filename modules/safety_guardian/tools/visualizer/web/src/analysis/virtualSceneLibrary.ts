import { DEFAULT_ROAD, roadDefaults, type VirtualSceneRoadConfig } from "./virtualSceneScenery";

export type VirtualKind = "PREDICTION" | "OCC";
export type VirtualMotion =
  | "MOVE_TO"
  | "ACCELERATE"
  | "BRAKE"
  | "CRUISE"
  | "CONSTANT_VELOCITY"
  | "CUT_IN"
  | "CUT_OUT"
  | "DECELERATE"
  | "REAR_APPROACH"
  | "STATIC_WORLD";
export const MOTION_TYPES: VirtualMotion[] = [
  "MOVE_TO",
  "ACCELERATE",
  "BRAKE",
  "CRUISE",
  "CONSTANT_VELOCITY",
  "CUT_IN",
  "CUT_OUT",
  "DECELERATE",
  "REAR_APPROACH",
  "STATIC_WORLD",
];
export type VirtualSpeedMode = "EGO_PLUS_DELTA" | "ABSOLUTE";
export type VirtualMotionFrame = "VEHICLE" | "WORLD";
export type VirtualStaticMode = "auto" | "static" | "dynamic";

export interface NamedOption {
  value: number;
  label: string;
}

export const OBJECT_TYPE_OPTIONS: NamedOption[] = [
  { value: 0, label: "UNKNOWN (0)" },
  { value: 1, label: "车辆 VEHICLE (1)" },
  { value: 2, label: "两轮 BICYCLE (2)" },
  { value: 3, label: "隔离物 BARRIER (3)" },
  { value: 4, label: "标志牌 SIGN (4)" },
  { value: 5, label: "行人 PEDESTRIAN (5)" },
  { value: 6, label: "动物 ANIMAL (6)" },
  { value: 7, label: "地面 GROUND (7)" },
  { value: 8, label: "路沿 CURB (8)" },
  { value: 9, label: "植被 VEGETATION (9)" },
  { value: 10, label: "地形 TERRAIN (10)" },
  { value: 11, label: "抬杆 GATE (11)" },
  { value: 12, label: "静态障碍 GENERAL_STATIC (12)" },
  { value: 13, label: "建筑 BUILDING (13)" },
  { value: 14, label: "坑洞 POTHOLE (14)" },
  { value: 15, label: "减速带 SPEED_BUMP (15)" },
  { value: 16, label: "杆子 POLE (16)" },
  { value: 17, label: "未知可动 UNKNOWN_MOVABLE (17)" },
  { value: 18, label: "未知静止 UNKNOWN_UNMOVABLE (18)" },
];

export const PREDICTION_TYPE_OPTIONS = OBJECT_TYPE_OPTIONS;
export const OCC_TYPE_OPTIONS = OBJECT_TYPE_OPTIONS;

export const PREDICTION_SUB_TYPE_OPTIONS: NamedOption[] = [
  { value: 0, label: "ST_UNKNOWN (0)" },
  { value: 1, label: "小汽车 ST_CAR (1)" },
  { value: 2, label: "轻卡 ST_LIGHT_TRUCK (2)" },
  { value: 3, label: "拖车 ST_TOW_TRUCK (3)" },
  { value: 4, label: "挂车头 ST_TRAILER (4)" },
  { value: 5, label: "货运挂车 ST_FREIGHT_HAULER (5)" },
  { value: 6, label: "工程车 ST_ENGINEERING_TRUCK (6)" },
  { value: 7, label: "大巴 ST_BUS (7)" },
  { value: 8, label: "消防车 ST_FIRE_ENGINE (8)" },
  { value: 9, label: "摩托 ST_MOTORCYCLE (9)" },
  { value: 10, label: "三轮 ST_TRICYCLE (10)" },
  { value: 11, label: "锥桶 ST_TRAFFIC_CONE (11)" },
  { value: 12, label: "水马 ST_WATER_BARRIER (12)" },
  { value: 13, label: "防撞桶 ST_CRASH_BARREL (13)" },
  { value: 14, label: "石墩 ST_STONE_BOLLARD (14)" },
  { value: 15, label: "变道杆 ST_LANE_DIVIDER_POST (15)" },
  { value: 16, label: "其他锥桶 ST_OTHER_CONE (16)" },
  { value: 17, label: "指示牌 ST_SIGN (17)" },
  { value: 18, label: "三角牌 ST_WARNING_TRIANGLE (18)" },
  { value: 19, label: "行人 ST_PEDESTRIAN (19)" },
  { value: 20, label: "手推车 ST_CART (20)" },
  { value: 21, label: "大型动物 ST_LARGE_ANIMAL (21)" },
  { value: 22, label: "小型动物 ST_SMALL_ANIMAL (22)" },
  { value: 23, label: "异形车 ST_NONSTANDARD_VEHICLE (23)" },
];

export const OCC_SUB_TYPE_OPTIONS: NamedOption[] = [
  { value: 0, label: "ST_UNKNOWN (0)" },
  { value: 24, label: "地面 ST_GROUND (24)" },
  { value: 25, label: "路沿 ST_CURB (25)" },
  { value: 26, label: "植被 ST_VEGETATION (26)" },
  { value: 27, label: "地形 ST_TERRAIN (27)" },
  { value: 28, label: "护栏 ST_BARRIER (28)" },
  { value: 29, label: "抬杆 ST_GATE (29)" },
  { value: 30, label: "静态通用 ST_GENERAL_STATIC (30)" },
  { value: 31, label: "建筑 ST_BUILDING (31)" },
  { value: 32, label: "坑洞 ST_POTHOLE (32)" },
  { value: 33, label: "减速带 ST_SPEED_BUMP (33)" },
  { value: 34, label: "杆子 ST_POLE (34)" },
];

export const FUSION_STATE_BITS: Array<{ bit: number; label: string }> = [
  { bit: 1, label: "fuod" },
  { bit: 2, label: "radar" },
  { bit: 4, label: "lod" },
  { bit: 8, label: "occ" },
  { bit: 16, label: "v2v" },
  { bit: 32, label: "camera" },
];

export const FUSION_STATE_MAX = 63;
export const DEFAULT_PREDICTION_FUSION_STATE = 1 | 4;
export const DEFAULT_OCC_FUSION_STATE = 8;

export function clampFusionState(value: number): number {
  if (!Number.isFinite(value)) {
    return 0;
  }
  return Math.max(0, Math.min(FUSION_STATE_MAX, Math.trunc(value)));
}

export const DEBUG_OBSTACLE_OPTIONS: NamedOption[] = [
  { value: 1, label: "1 主功能目标" },
  { value: 0, label: "0 reserve" },
  { value: 2, label: "2 被过滤目标" },
];

const DEFAULT_SUB_TYPE_BY_TYPE: Record<number, number> = {
  0: 0,
  1: 1,
  2: 9,
  3: 11,
  4: 17,
  5: 19,
  6: 21,
  7: 24,
  8: 25,
  9: 26,
  10: 27,
  11: 29,
  12: 30,
  13: 31,
  14: 32,
  15: 33,
  16: 34,
  17: 0,
  18: 0,
};

const TYPE_BY_SUB_TYPE: Record<number, number> = {
  1: 1,
  2: 1,
  3: 1,
  4: 1,
  5: 1,
  6: 1,
  7: 1,
  8: 1,
  9: 2,
  10: 2,
  11: 3,
  12: 3,
  13: 3,
  14: 3,
  15: 3,
  16: 3,
  17: 4,
  18: 4,
  19: 5,
  20: 5,
  21: 6,
  22: 6,
  23: 1,
  24: 7,
  25: 8,
  26: 9,
  27: 10,
  28: 3,
  29: 11,
  30: 12,
  31: 13,
  32: 14,
  33: 15,
  34: 16,
};

const SIZE_BY_SUB_TYPE: Record<number, { length: number; width: number; height: number }> =
  {
    1: { length: 4.5, width: 1.8, height: 1.5 },
    2: { length: 6.0, width: 2.2, height: 2.2 },
    3: { length: 8.0, width: 2.4, height: 2.4 },
    4: { length: 8.0, width: 2.5, height: 3.5 },
    5: { length: 12.0, width: 2.5, height: 3.8 },
    6: { length: 8.0, width: 2.5, height: 3.0 },
    7: { length: 12.0, width: 2.5, height: 3.2 },
    8: { length: 8.0, width: 2.5, height: 3.0 },
    9: { length: 2.0, width: 0.7, height: 1.5 },
    10: { length: 2.4, width: 1.1, height: 1.5 },
    11: { length: 0.4, width: 0.4, height: 0.8 },
    12: { length: 1.0, width: 0.5, height: 1.0 },
    13: { length: 0.6, width: 0.6, height: 1.0 },
    14: { length: 0.5, width: 0.5, height: 0.8 },
    15: { length: 0.3, width: 0.3, height: 1.0 },
    16: { length: 0.4, width: 0.4, height: 0.8 },
    17: { length: 0.3, width: 0.8, height: 1.2 },
    18: { length: 0.4, width: 0.5, height: 0.5 },
    19: { length: 0.6, width: 0.6, height: 1.7 },
    20: { length: 1.2, width: 0.7, height: 1.2 },
    21: { length: 1.6, width: 0.6, height: 1.2 },
    22: { length: 0.5, width: 0.3, height: 0.4 },
    23: { length: 5.0, width: 2.0, height: 2.0 },
    24: { length: 4.0, width: 3.0, height: 0.1 },
    25: { length: 4.0, width: 0.4, height: 0.3 },
    26: { length: 2.0, width: 1.5, height: 1.5 },
    27: { length: 3.0, width: 2.0, height: 0.4 },
    28: { length: 6.0, width: 0.3, height: 0.9 },
    29: { length: 4.0, width: 0.3, height: 1.0 },
    30: { length: 3.0, width: 1.5, height: 1.0 },
    31: { length: 6.0, width: 2.0, height: 4.0 },
    32: { length: 1.5, width: 1.0, height: 0.2 },
    33: { length: 3.5, width: 0.4, height: 0.1 },
    34: { length: 0.4, width: 0.4, height: 2.0 },
  };

export function typeOptionsForKind(_kind: VirtualKind): NamedOption[] {
  return OBJECT_TYPE_OPTIONS;
}

export function subTypeOptionsForKind(kind: VirtualKind): NamedOption[] {
  return kind === "OCC" ? OCC_SUB_TYPE_OPTIONS : PREDICTION_SUB_TYPE_OPTIONS;
}

export function withNamedOption(
  options: NamedOption[],
  value: number,
): NamedOption[] {
  if (options.some((option) => option.value === value)) {
    return options;
  }
  return [...options, { value, label: `自定义 (${value})` }];
}

export function patchForKind(
  kind: VirtualKind,
): Partial<VirtualSceneObjectConfig> {
  if (kind === "OCC") {
    return {
      kind,
      type: 12,
      sub_type: 30,
      length: 3,
      width: 1.5,
      height: 1,
      fusion_state: DEFAULT_OCC_FUSION_STATE,
      is_debug_obstacle: 1,
      speed_mode: "ABSOLUTE",
      motion: "STATIC_WORLD",
    };
  }
  return {
    kind,
    type: 1,
    sub_type: 1,
    length: 4.5,
    width: 1.8,
    height: 1.5,
    fusion_state: DEFAULT_PREDICTION_FUSION_STATE,
    is_debug_obstacle: 1,
  };
}

export function patchForPerceptionType(
  type: number,
): Partial<VirtualSceneObjectConfig> {
  const sub_type = DEFAULT_SUB_TYPE_BY_TYPE[type] ?? 0;
  return {
    type,
    sub_type,
    ...(SIZE_BY_SUB_TYPE[sub_type] ?? {}),
  };
}

export function patchForPerceptionSubType(
  sub_type: number,
): Partial<VirtualSceneObjectConfig> {
  return {
    sub_type,
    type: TYPE_BY_SUB_TYPE[sub_type] ?? 0,
    ...(SIZE_BY_SUB_TYPE[sub_type] ?? {}),
  };
}

export interface VirtualSceneActionConfig {
  name?: string; // Editor label; serialized in protobuf-compatible comment metadata.
  trigger?: VirtualSceneCircleTriggerConfig;
  has_speed: boolean;
  motion: VirtualMotion;
  frame: VirtualMotionFrame;
  speed_mode: VirtualSpeedMode;
  delta_mps: number;
  absolute_mps: number;
  target_x_m: number;
  target_y_m: number;
  duration_sec: number;
  accel_mps2: number;
  decelerate_mps2: number;
  target_speed_mps: number;
  has_target_speed: boolean;
}

export interface VirtualSceneActionLineConfig {
  name: string;
  actions: VirtualSceneActionConfig[];
}

export type VirtualTriggerSubject = "EGO" | "OBJECT" | "ANY_OBJECT";
export type VirtualTriggerWaitMode = "CRUISE" | "STATIC";

export type VirtualTriggerEffect = "START_ACTION_LINE" | "SPAWN";
export type VirtualTriggerSpawnFrame =
  | "SCENE_START_EGO"
  | "TRIGGER_EGO"
  | "RELATIVE_OBJECT";

export type RelativeCondition = {
  metric: "LONGITUDINAL_GAP" | "LATERAL_DISTANCE" | "RELATIVE_SPEED" | "TTC" | "THW";
  direction: "FRONT" | "REAR" | "LEFT" | "RIGHT";
  op: "LTE" | "GTE";
  value: number;
};

export function relativeConditionDefaults(
  metric: RelativeCondition["metric"] = "LONGITUDINAL_GAP",
): RelativeCondition {
  const values = { LONGITUDINAL_GAP: 20, LATERAL_DISTANCE: 4, RELATIVE_SPEED: 0, TTC: 3, THW: 1.5 };
  return { metric, direction: metric === "LATERAL_DISTANCE" ? "LEFT" : "FRONT", op: "LTE", value: values[metric] };
}

export interface VirtualSceneCircleTriggerConfig {
  center_x_m: number;
  center_y_m: number;
  // 0=固定圆心；-1=跟随自身；>0=跟随该 id 目标（实时位置）
  follow_object_id: number;
  radius_m: number;
  subject: VirtualTriggerSubject;
  subject_object_id: number;
  wait_mode: VirtualTriggerWaitMode;
  repeat: boolean;
  // START_ACTION_LINE=出生点待命、触发启动动作线；SPAWN=触发前不存在、触发时生成
  effect: VirtualTriggerEffect;
  // SPAWN 生成锚点：场景启动自车系(固定世界点)/触发时刻自车系/相对目标
  spawn_frame: VirtualTriggerSpawnFrame;
  spawn_object_id: number;
  // RELATIVE 只判相对条件，其余类型可附加相对条件，在同一帧组合。
  condition: "CIRCLE" | "TIME" | "AFTER" | "RELATIVE";
  relative?: RelativeCondition[];
  match_any?: boolean;
  interrupt_prev?: boolean;
  has_at_sec: boolean;
  at_sec: number;
  delay_sec: number;
  after_object_id: number; // 0=自身
  after_kind: "spawn" | "fire" | "line_done" | "rearm" | "segment_done";
  after_delay_sec: number;
  after_segment: number;
}

export function circleTriggerDefaults(
  partial: Partial<VirtualSceneCircleTriggerConfig> = {},
): VirtualSceneCircleTriggerConfig {
  return {
    center_x_m: 0,
    center_y_m: 0,
    follow_object_id: 0,
    radius_m: 30,
    subject: "EGO",
    subject_object_id: 0,
    wait_mode: "CRUISE",
    repeat: false,
    effect: "START_ACTION_LINE",
    spawn_frame: "SCENE_START_EGO",
    spawn_object_id: 0,
    condition: "CIRCLE",
    relative: [],
    match_any: false,
    interrupt_prev: false,
    has_at_sec: false,
    at_sec: 0,
    delay_sec: 0,
    after_object_id: 0,
    after_kind: "spawn",
    after_delay_sec: 0,
    after_segment: -1,
    ...partial,
  };
}

export interface VirtualSceneObjectConfig {
  id: number;
  kind: VirtualKind;
  type: number;
  sub_type: number;
  length: number;
  width: number;
  height: number;
  fusion_state: number;
  is_debug_obstacle: number;
  is_static_mode: VirtualStaticMode;
  x_m: number;
  y_m: number;
  heading_offset_rad: number;
  speed_mode: VirtualSpeedMode;
  delta_mps: number;
  absolute_mps: number;
  motion: VirtualMotion;
  target_y_m: number;
  duration_sec: number;
  decelerate_mps2: number;
  lifetime_sec: number;
  actions: VirtualSceneActionConfig[];
  action_lines: VirtualSceneActionLineConfig[];
  circle_trigger?: VirtualSceneCircleTriggerConfig;
}

export interface VirtualSceneStopConfig {
  kind: "after" | "time";
  after_object_id: number;
  after_kind: string;
  after_delay_sec: number;
  at_sec: number;
}
export function stopDefaults(partial: Partial<VirtualSceneStopConfig> = {}): VirtualSceneStopConfig {
  return { kind: "after", after_object_id: 0, after_kind: "line_done", after_delay_sec: 5, at_sec: 60, ...partial };
}
export interface VirtualSceneConfig {
  id: number;
  name: string;
  category: string;
  objects: VirtualSceneObjectConfig[];
  stop?: VirtualSceneStopConfig;
}

export interface VirtualSceneLibraryConfig {
  scenarios: VirtualSceneConfig[];
  active_scenario_id: number;
  road?: VirtualSceneRoadConfig;
  categories?: string[];
}

export const VIRTUAL_SCENE_STORAGE_KEY = "sg-virtual-scene-library";
export const VIRTUAL_OBJECT_ID_BASE = 99991;
export const DEFAULT_SCENE_CATEGORY = "uncategorized";

const KNOWN_SCENE_CATEGORIES: Record<string, string> = {
  front_slow_car: "front",
  front_static_car: "front",
  left_cut_in: "cut_in",
  rear_fast_approach: "rear",
  occ_box_on_path: "occupancy",
};

const LEGACY_CATEGORY_ALIASES: Record<string, string> = {
  前车: "front",
  切入: "cut_in",
  后车: "rear",
  占道: "occupancy",
  未分类: "uncategorized",
  侧向: "lateral",
};

export function isPbTxtToken(text: string): boolean {
  return /^[A-Za-z][A-Za-z0-9_]*$/.test(text.trim());
}

export function acceptPbTxtDraft(text: string): boolean {
  return text === "" || isPbTxtToken(text);
}

export function normalizePbTxtToken(
  text: string,
  fallback = DEFAULT_SCENE_CATEGORY,
): string {
  const trimmed = text.trim();
  const aliased = LEGACY_CATEGORY_ALIASES[trimmed] ?? trimmed;
  return isPbTxtToken(aliased) ? aliased : fallback;
}

export function sceneCategory(scene: {
  category?: string;
  name?: string;
}): string {
  const raw = scene.category?.trim();
  if (raw) {
    return normalizePbTxtToken(raw);
  }
  return KNOWN_SCENE_CATEGORIES[scene.name ?? ""] ?? DEFAULT_SCENE_CATEGORY;
}

export function libraryCategories(
  library: Pick<VirtualSceneLibraryConfig, "scenarios" | "categories">,
): string[] {
  const seen = new Set<string>();
  const names: string[] = [];
  const add = (raw?: string) => {
    const category = normalizePbTxtToken(raw ?? "", "");
    if (!category || seen.has(category)) {
      return;
    }
    seen.add(category);
    names.push(category);
  };
  for (const category of library.categories ?? []) {
    add(category);
  }
  for (const scene of library.scenarios) {
    add(sceneCategory(scene));
  }
  return names;
}

export function addLibraryCategory(
  library: VirtualSceneLibraryConfig,
  name: string,
): VirtualSceneLibraryConfig {
  const category = normalizePbTxtToken(name, "");
  const categories = libraryCategories(library);
  if (!category || categories.includes(category)) {
    return { ...library, categories };
  }
  return { ...library, categories: [...categories, category] };
}

export function removeLibraryCategory(
  library: VirtualSceneLibraryConfig,
  category: string,
): VirtualSceneLibraryConfig | null {
  const categories = libraryCategories(library);
  if (categories.length <= 1 || !categories.includes(category)) {
    return null;
  }
  const remainingScenes = library.scenarios.filter(
    (scene) => sceneCategory(scene) !== category,
  );
  if (remainingScenes.length === 0) {
    return null;
  }
  const fallback =
    remainingScenes.find((scene) => scene.id === library.active_scenario_id) ??
    remainingScenes[0];
  return {
    ...library,
    categories: categories.filter((item) => item !== category),
    scenarios: remainingScenes,
    active_scenario_id: fallback?.id ?? library.active_scenario_id,
  };
}

export function moveCaseToCategory(
  library: VirtualSceneLibraryConfig,
  scenarioId: number,
  category: string,
): VirtualSceneLibraryConfig {
  const nextCategory = normalizePbTxtToken(category, "");
  if (!nextCategory) {
    return library;
  }
  const categories = libraryCategories(library);
  return {
    ...library,
    categories: categories.includes(nextCategory)
      ? categories
      : [...categories, nextCategory],
    scenarios: library.scenarios.map((scene) =>
      scene.id === scenarioId ? { ...scene, category: nextCategory } : scene,
    ),
  };
}

export function casesInCategory(
  library: Pick<VirtualSceneLibraryConfig, "scenarios">,
  category: string,
): VirtualSceneConfig[] {
  return library.scenarios.filter(
    (scene) => sceneCategory(scene) === category,
  );
}

export function nextVirtualObjectId(
  existing: Array<{ id?: number }> = [],
): number {
  let next = VIRTUAL_OBJECT_ID_BASE;
  for (const object of existing) {
    const id = object.id ?? 0;
    if (Number.isFinite(id) && id >= next) {
      next = Math.trunc(id) + 1;
    }
  }
  return next;
}

export function nextVirtualSceneId(
  existing: Array<{ id?: number }> = [],
): number {
  let next = 1;
  for (const scene of existing) {
    const id = scene.id ?? 0;
    if (Number.isFinite(id) && id >= next) {
      next = Math.trunc(id) + 1;
    }
  }
  return next;
}

export function createVirtualScene(
  existing: Array<{ id?: number }> = [],
  options: { category: string; name: string; id?: number },
): VirtualSceneConfig {
  const requested = options.id != null ? Math.trunc(options.id) : 0;
  const taken = new Set(existing.map((scene) => scene.id ?? 0));
  const id =
    requested > 0 && !taken.has(requested)
      ? requested
      : nextVirtualSceneId(existing);
  return {
    id,
    name: normalizePbTxtToken(options.name, `case_${id}`),
    category: normalizePbTxtToken(options.category),
    objects: [],
  };
}

export function caseSceneLabel(
  scene: { id?: number; name?: string; category?: string },
): string {
  const id = scene.id ?? 0;
  const name = normalizePbTxtToken(scene.name ?? "", `case_${id}`);
  const category = sceneCategory(scene);
  return `${category}/${name}`;
}

export function duplicateCaseIdGroups(
  scenes: Array<{ id?: number; name?: string; category?: string }> = [],
): Array<{ id: number; labels: string[] }> {
  const byId = new Map<number, string[]>();
  for (const scene of scenes) {
    const id = scene.id ?? 0;
    const labels = byId.get(id) ?? [];
    labels.push(caseSceneLabel(scene));
    byId.set(id, labels);
  }
  return [...byId.entries()]
    .filter(([, labels]) => labels.length > 1)
    .sort((left, right) => left[0] - right[0])
    .map(([id, labels]) => ({ id, labels }));
}

function joinDuplicateCaseLabels(labels: string[]): string {
  if (labels.length <= 2) {
    return labels.join(" 与 ");
  }
  return `${labels.slice(0, -1).join("、")} 与 ${labels[labels.length - 1]}`;
}

export function formatDuplicateCaseIdMessage(
  groups: Array<{ id: number; labels: string[] }>,
): string {
  if (groups.length === 0) {
    return "";
  }
  return groups
    .map(
      (group) =>
        `case id ${group.id} 重复：${joinDuplicateCaseLabels(group.labels)}`,
    )
    .join("；");
}

export function withAssignedObjectIds<T extends { id: number }>(
  objects: T[],
): T[] {
  const used = new Set<number>();
  for (const object of objects) {
    if (object.id > 0) {
      used.add(object.id);
    }
  }
  let next = VIRTUAL_OBJECT_ID_BASE;
  const takeNext = (): number => {
    while (used.has(next)) {
      next += 1;
    }
    const id = next;
    next += 1;
    used.add(id);
    return id;
  };
  return objects.map((object) =>
    object.id > 0 ? object : { ...object, id: takeNext() },
  );
}

export const MOTION_OPTIONS: Array<{ value: VirtualMotion; label: string }> = [
  { value: "MOVE_TO", label: "移动到" },
  { value: "STATIC_WORLD", label: "世界坐标系静止" },
  { value: "CRUISE", label: "巡航（保持设定速）" },
  { value: "CONSTANT_VELOCITY", label: "匀速" },
  { value: "CUT_IN", label: "切入（横移目标车道）" },
  { value: "CUT_OUT", label: "切出" },
  { value: "ACCELERATE", label: "加速" },
  { value: "BRAKE", label: "制动" },
  { value: "DECELERATE", label: "减速" },
  { value: "REAR_APPROACH", label: "后方接近" },
];

export const FRAME_OPTIONS: Array<{ value: VirtualMotionFrame; label: string }> = [
  { value: "VEHICLE", label: "自车系相对" },
  { value: "WORLD", label: "世界系绝对" },
];

function canonicalizeMotion(motion?: VirtualMotion): VirtualMotion {
  return motion && (MOTION_TYPES as string[]).includes(motion)
    ? motion
    : "MOVE_TO";
}

function canonicalizeFrame(frame?: VirtualMotionFrame): VirtualMotionFrame {
  return frame === "WORLD" ? "WORLD" : "VEHICLE";
}

export function actionDefaults(
  partial: Partial<VirtualSceneActionConfig> = {},
): VirtualSceneActionConfig {
  const motion = canonicalizeMotion(partial.motion);
  const frame = canonicalizeFrame(partial.frame);
  const { motion: _ignoredMotion, frame: _ignoredFrame, ...rest } = partial;
  return {
    has_speed: false,
    speed_mode: "EGO_PLUS_DELTA",
    delta_mps: 0,
    absolute_mps: 0,
    target_x_m: 40,
    target_y_m: 0,
    duration_sec: 3,
    accel_mps2: 1.5,
    decelerate_mps2: 1.5,
    target_speed_mps: 0,
    has_target_speed: false,
    ...rest,
    motion,
    frame,
  };
}

export function createNextAction(
  previous?: VirtualSceneActionConfig,
  spawn?: { x_m: number; y_m: number },
): VirtualSceneActionConfig {
  return actionDefaults({
    motion: "MOVE_TO",
    frame: previous?.frame,
    speed_mode: previous?.speed_mode,
    delta_mps: previous?.delta_mps,
    absolute_mps: previous?.absolute_mps,
    target_x_m: previous?.target_x_m ?? spawn?.x_m ?? 40,
    target_y_m: previous?.target_y_m ?? spawn?.y_m ?? 0,
    duration_sec: 3,
    has_target_speed: false,
  });
}

function actionFromLegacy(
  object: Partial<VirtualSceneObjectConfig>,
): VirtualSceneActionConfig {
  const motion = canonicalizeMotion(object.motion);
  return actionDefaults({
    motion,
    target_x_m: object.x_m ?? 40,
    target_y_m: object.target_y_m ?? object.y_m ?? 0,
    duration_sec: object.duration_sec,
  });
}

export function objectActions(
  object: VirtualSceneObjectConfig,
): VirtualSceneActionConfig[] {
  if (object.actions && object.actions.length > 0) {
    return object.actions.map((action) => actionDefaults(action));
  }
  if (object.action_lines && object.action_lines.length > 0) {
    return object.action_lines.flatMap((line) =>
      (line.actions ?? []).map((action) => actionDefaults(action)),
    );
  }
  return [actionFromLegacy(object)];
}

export function usesSpeedOverride(motion: VirtualMotion): boolean {
  return (
    motion !== "MOVE_TO" &&
    motion !== "ACCELERATE" &&
    motion !== "BRAKE" &&
    motion !== "STATIC_WORLD"
  );
}

function syncLegacyFromActions(
  object: VirtualSceneObjectConfig,
): VirtualSceneObjectConfig {
  const first = objectActions(object)[0] ?? actionFromLegacy(object);
  return {
    ...object,
    motion: first.motion,
    speed_mode: first.speed_mode,
    delta_mps: first.delta_mps,
    absolute_mps: first.absolute_mps,
    target_y_m: first.target_y_m,
    duration_sec: first.duration_sec,
    decelerate_mps2: first.decelerate_mps2,
  };
}

export function withActions(
  object: VirtualSceneObjectConfig,
  actions: VirtualSceneActionConfig[],
): VirtualSceneObjectConfig {
  const next_actions =
    actions.length > 0
      ? actions.map((action) => actionDefaults(action))
      : [actionFromLegacy(object)];
  return syncLegacyFromActions({
    ...object,
    actions: next_actions,
    action_lines: [],
  });
}

export function objectDefaults(
  partial: Partial<VirtualSceneObjectConfig>,
): VirtualSceneObjectConfig {
  const kind = partial.kind ?? "PREDICTION";
  const next: VirtualSceneObjectConfig = {
    id: 0,
    kind: "PREDICTION",
    type: kind === "OCC" ? 12 : 1,
    sub_type: kind === "OCC" ? 30 : 1,
    length: kind === "OCC" ? 3 : 4.5,
    width: kind === "OCC" ? 1.5 : 1.8,
    height: kind === "OCC" ? 1 : 1.5,
    fusion_state: kind === "OCC" ? DEFAULT_OCC_FUSION_STATE : DEFAULT_PREDICTION_FUSION_STATE,
    is_debug_obstacle: 1,
    is_static_mode: "auto",
    x_m: 40,
    y_m: 0,
    heading_offset_rad: 0,
    speed_mode: "EGO_PLUS_DELTA",
    delta_mps: 0,
    absolute_mps: 0,
    motion: "MOVE_TO",
    target_y_m: 0,
    duration_sec: 3,
    decelerate_mps2: 1.5,
    lifetime_sec: 12,
    actions: [],
    action_lines: [],
    ...partial,
  };
  next.fusion_state = clampFusionState(next.fusion_state);
  return withActions(next, objectActions(next));
}

export function defaultVirtualSceneLibrary(): VirtualSceneLibraryConfig {
  return {
    active_scenario_id: 1,
    road: { ...DEFAULT_ROAD },
    categories: ["front", "cut_in", "rear", "occupancy"],
    scenarios: [
      {
        id: 1,
        name: "front_slow_car",
        category: "front",
        objects: withAssignedObjectIds([
          objectDefaults({
            id: 99991,
            x_m: 40,
            lifetime_sec: 15,
            actions: [
              actionDefaults({
                motion: "MOVE_TO",
                target_x_m: 70,
                target_y_m: 0,
                duration_sec: 10,
              }),
            ],
          }),
        ]),
      },
      {
        id: 2,
        name: "left_cut_in",
        category: "cut_in",
        objects: withAssignedObjectIds([
          objectDefaults({
            x_m: 35,
            y_m: 3.75,
            actions: [
              actionDefaults({
                motion: "MOVE_TO",
                target_x_m: 65,
                target_y_m: 0,
                duration_sec: 3,
              }),
            ],
          }),
        ]),
      },
      {
        id: 3,
        name: "rear_fast_approach",
        category: "rear",
        objects: withAssignedObjectIds([
          objectDefaults({
            x_m: -25,
            actions: [
              actionDefaults({
                motion: "MOVE_TO",
                target_x_m: 20,
                target_y_m: 0,
                duration_sec: 3,
              }),
            ],
          }),
        ]),
      },
      {
        id: 4,
        name: "front_static_car",
        category: "front",
        objects: withAssignedObjectIds([
          objectDefaults({
            x_m: 30,
            lifetime_sec: 10,
            motion: "STATIC_WORLD",
            actions: [
              actionDefaults({
                motion: "STATIC_WORLD",
                duration_sec: 10,
              }),
            ],
          }),
        ]),
      },
      {
        id: 5,
        name: "occ_box_on_path",
        category: "occupancy",
        objects: withAssignedObjectIds([
          objectDefaults({
            x_m: 25,
            speed_mode: "ABSOLUTE",
            motion: "STATIC_WORLD",
            lifetime_sec: 20,
          }),
        ]),
      },
    ],
  };
}

export function loadVirtualSceneLibrary(): VirtualSceneLibraryConfig {
  const fallback = defaultVirtualSceneLibrary();
  if (typeof window === "undefined") {
    return fallback;
  }
  try {
    const raw = window.localStorage.getItem(VIRTUAL_SCENE_STORAGE_KEY);
    if (!raw) {
      return fallback;
    }
    const parsed = JSON.parse(raw) as VirtualSceneLibraryConfig;
    if (!Array.isArray(parsed.scenarios) || parsed.scenarios.length === 0) {
      return fallback;
    }
    return {
      active_scenario_id:
        parsed.active_scenario_id ?? fallback.active_scenario_id,
      road: roadDefaults(parsed.road),
      categories: libraryCategories({
        categories: parsed.categories,
        scenarios: parsed.scenarios,
      }),
      scenarios: parsed.scenarios.map((scene) => ({
        ...scene,
        category: sceneCategory(scene),
        name: normalizePbTxtToken(
          scene.name ?? "",
          `case_${scene.id ?? 0}`,
        ),
        objects: withAssignedObjectIds(
          (scene.objects ?? [])
            .filter((object) => object.kind !== "OCC")
            .map((object) => objectDefaults(object)),
        ),
      })),
    };
  } catch {
    return fallback;
  }
}

export function saveVirtualSceneLibrary(library: VirtualSceneLibraryConfig): void {
  if (typeof window === "undefined") {
    return;
  }
  try {
    window.localStorage.setItem(VIRTUAL_SCENE_STORAGE_KEY, JSON.stringify(library));
  } catch {
    // 隐私模式或受限沙箱下跳过持久化
  }
}

function kindToken(kind: VirtualKind): string {
  return kind;
}

function motionToken(motion: VirtualMotion): string {
  return motion;
}

function speedModeToken(mode: VirtualSpeedMode): string {
  return mode;
}

function pbQuote(text: string): string {
  return `"${String(text).replace(/\\/g, "\\\\").replace(/"/g, '\\"')}"`;
}

function speedPb(mode: VirtualSpeedMode, delta: number, absolute: number): string {
  return `speed { mode: ${speedModeToken(mode)} delta_mps: ${delta} absolute_mps: ${absolute} }`;
}

function actionPb(action: VirtualSceneActionConfig): string {
  const parts = [
    `type: ${motionToken(action.motion)}`,
    `duration_sec: ${action.duration_sec}`,
  ];
  if (action.motion === "MOVE_TO") {
    parts.push(`target_x_m: ${action.target_x_m}`);
    parts.push(`target_y_m: ${action.target_y_m}`);
  }
  if (action.motion === "CUT_IN" || action.motion === "CUT_OUT") {
    parts.push(`target_y_m: ${action.target_y_m}`);
  }
  if (action.motion === "ACCELERATE") {
    parts.push(`accel_mps2: ${action.accel_mps2}`);
    if (action.has_target_speed) {
      parts.push(`target_speed_mps: ${action.target_speed_mps}`);
    }
  }
  if (action.motion === "BRAKE" || action.motion === "DECELERATE") {
    parts.push(`decelerate_mps2: ${action.decelerate_mps2}`);
    if (action.has_target_speed) {
      parts.push(`target_speed_mps: ${action.target_speed_mps}`);
    }
  }
  if (usesSpeedOverride(action.motion) && action.has_speed) {
    parts.push(speedPb(action.speed_mode, action.delta_mps, action.absolute_mps));
  }
  if (action.frame === "WORLD") {
    parts.push("frame: WORLD");
  }
  if (action.trigger) {
    parts.push(circleTriggerPb(action.trigger).replace("    circle_trigger { ", "trigger { "));
  }
  return `    action { ${parts.join(" ")} }`;
}

function extendedTrigger(tr?: VirtualSceneCircleTriggerConfig): boolean {
  return Boolean(tr && (tr.condition === "RELATIVE" || tr.relative?.length || tr.interrupt_prev));
}

// 输入框允许暂时不完整，导入、保存和试运行时再拒绝无效组合。
export function validateRelativeTriggers(scene: VirtualSceneConfig): void {
  const exists = (id: number) => id > 0 && scene.objects.some((object) => object.id === id);
  const validTime = (t: number) => Number.isFinite(t) && t >= 0;
  for (const object of scene.objects) {
    const check = (tr: VirtualSceneCircleTriggerConfig | undefined, index: number) => {
      if (!tr || !extendedTrigger(tr)) return;
      const tag = `目标 #${object.id}${index < 0 ? "" : ` 第 ${index + 1} 段`}`;
      if (index === 0) throw new Error(`${tag} 请使用目标启动条件，首段不能打断`);
      if (object.kind === "OCC") throw new Error(`${tag} 不支持相对条件或提前打断`);
      if (index < 0 && tr.interrupt_prev) throw new Error(`${tag} 只有后续动作段可打断上一段`);
      if (tr.effect === "SPAWN") throw new Error(`${tag} 生成前没有目标状态，不能使用相对条件或提前打断`);
      if ((index >= 0 || tr.condition === "TIME") && tr.repeat) {
        throw new Error(`${tag} 动作段或时间触发不支持重复`);
      }
      if (tr.condition === "TIME" && (!validTime(tr.delay_sec) || (tr.has_at_sec && !validTime(tr.at_sec)))) {
        throw new Error(`${tag} 时间触发的时刻及延时须为非负有限值`);
      }
      if (tr.condition === "AFTER") {
        if (!validTime(tr.after_delay_sec)) throw new Error(`${tag} 事件延时须为非负有限值`);
        if (tr.after_object_id !== 0 && !exists(tr.after_object_id)) throw new Error(`${tag} 引用的事件目标不存在`);
      }
      if (tr.condition === "CIRCLE" || !tr.relative?.length) {
        if (![tr.center_x_m, tr.center_y_m, tr.radius_m].every(Number.isFinite) || tr.radius_m <= 0) {
          throw new Error(`${tag} 圆心和半径须为有限值，且半径须为正`);
        }
        if (![0, -1].includes(tr.follow_object_id) && !exists(tr.follow_object_id)) throw new Error(`${tag} 圆心跟随目标不存在`);
        if (tr.subject === "OBJECT" && (tr.subject_object_id === object.id || !exists(tr.subject_object_id))) {
          throw new Error(`${tag} 圆形触发主体须为其他有效目标`);
        }
      }
      if (tr.condition === "RELATIVE" && !tr.relative?.length) throw new Error(`${tag} 至少需要一条相对条件`);
      for (const row of tr.relative ?? []) {
        if (!["LONGITUDINAL_GAP", "LATERAL_DISTANCE", "RELATIVE_SPEED", "TTC", "THW"].includes(row.metric) ||
            !["LTE", "GTE"].includes(row.op) || !["FRONT", "REAR", "LEFT", "RIGHT"].includes(row.direction)) {
          throw new Error(`${tag} 相对条件的指标、方向或比较符无效`);
        }
        if (!Number.isFinite(row.value) || (row.metric !== "RELATIVE_SPEED" && row.value < 0)) {
          throw new Error(`${tag} 阈值须为有限数，只有相对速度允许负值`);
        }
        if (row.metric !== "RELATIVE_SPEED" &&
            (row.metric === "LATERAL_DISTANCE") !== (row.direction === "LEFT" || row.direction === "RIGHT")) {
          throw new Error(`${tag} 横距使用左/右，纵距、TTC、THW 使用前/后`);
        }
      }
    };
    check(object.circle_trigger, -1);
    objectActions(object).forEach((action, index) => check(action.trigger, index));
  }
}

function circleTriggerPb(trigger: VirtualSceneCircleTriggerConfig): string {
  const t = circleTriggerDefaults(trigger);
  const parts = [
    `center_x_m: ${t.center_x_m}`,
    `center_y_m: ${t.center_y_m}`,
    `follow_object_id: ${t.follow_object_id}`,
    `radius_m: ${t.radius_m}`,
    `subject: ${t.subject}`,
    `subject_object_id: ${t.subject_object_id}`,
    `wait_mode: ${t.wait_mode}`,
    `repeat: ${t.repeat}`,
    `effect: ${t.effect}`,
    `spawn_frame: ${t.spawn_frame}`,
    `spawn_object_id: ${t.spawn_object_id}`,
    `condition: ${t.condition}`,
    ...(t.has_at_sec ? [`at_sec: ${t.at_sec}`] : []),
    `delay_sec: ${t.delay_sec}`,
    `after_object_id: ${t.after_object_id}`,
    `after_kind: "${t.after_kind}"`,
    `after_delay_sec: ${t.after_delay_sec}`,
    `after_segment: ${t.after_segment}`,
    ...(t.relative ?? []).map((r) =>
      `relative { metric: ${r.metric} direction: ${r.direction} op: ${r.op} value: ${r.value} }`,
    ),
    ...(t.match_any ? ["match_any: true"] : []),
    ...(t.interrupt_prev ? ["interrupt_prev: true"] : []),
  ];
  return `    circle_trigger { ${parts.join(" ")} }`;
}

export function virtualSceneToPbTxt(scene: VirtualSceneConfig): string {
  const objects = scene.objects
    .filter((object) => object.kind !== "OCC")
    .map((object) => {
      const actions = objectActions(object);
      const first = actions[0];
      return `  object {
    id: ${object.id}
    shape { kind: ${kindToken(object.kind)} type: ${object.type} sub_type: ${object.sub_type} length: ${object.length} width: ${object.width} height: ${object.height} fusion_state: ${clampFusionState(object.fusion_state)} is_debug_obstacle: ${object.is_debug_obstacle} }
    spawn { x_m: ${object.x_m} y_m: ${object.y_m} heading_offset_rad: ${object.heading_offset_rad} }
    ${speedPb(first.speed_mode, first.delta_mps, first.absolute_mps)}
    # console_event_names ${scene.id} ${object.id}: ${JSON.stringify(actions.map(a=>a.name??""))}
${actions.map(actionPb).join("\n")}
${object.circle_trigger ? circleTriggerPb(object.circle_trigger) : ""}
    lifetime_sec: ${object.lifetime_sec}${
        object.is_static_mode === "auto"
          ? ""
          : `
    is_static: ${object.is_static_mode === "static"}`
      }
  }`;
    })
    .join("\n");
  const stopPb = scene.stop
    ? `\n  stop { kind: ${scene.stop.kind === "time" ? "TIME" : "AFTER"} after_object_id: ${scene.stop.after_object_id} after_kind: "${scene.stop.after_kind}" after_delay_sec: ${scene.stop.after_delay_sec} at_sec: ${scene.stop.at_sec} }`
    : "";
  return `scenario {
  id: ${scene.id}
  name: ${pbQuote(normalizePbTxtToken(scene.name, `case_${scene.id}`))}
  category: ${pbQuote(sceneCategory(scene))}${stopPb}
${objects}
}`;
}

export function virtualSceneLibraryToPbTxt(
  library: VirtualSceneLibraryConfig,
): string {
  const categories = libraryCategories(library)
    .map((category) => `category: ${pbQuote(category)}`)
    .join("\n");
  return `# Safety Guardian virtual scene library.
# Set virtual_scene.active_scenario_id and virtual_scene.trigger in
# safety_guardian.conf. Suggested active_scenario_id: ${library.active_scenario_id}
#
# action.frame defaults to VEHICLE (relative, spawn-time vehicle frame).
# Use WORLD frame for absolute world-frame motion after trigger.

${categories}

${library.scenarios.map(virtualSceneToPbTxt).join("\n\n")}
`;
}

export const VIRTUAL_SCENE_LIBRARY_PB_FILENAME = "virtual_scene_library.pb.txt";
export const VIRTUAL_SCENE_LIBRARY_RELATIVE_PATH =
  "modules/configs/safety_guardian/virtual_scene_library.pb.txt";

function absoluteLibraryPath(value: string | null | undefined): string | null {
  const path = value?.trim() ?? "";
  return path.startsWith("/") ? path : null;
}

export async function fetchVirtualSceneLibraryPath(): Promise<string> {
  try {
    const response = await fetch("/virtual-scene-library-path", {
      cache: "no-store",
    });
    const path = absoluteLibraryPath(await response.text());
    if (path) {
      return path;
    }
  } catch {
    // continue to header fallback
  }
  try {
    const response = await fetch("/virtual-scene-library", { cache: "no-store" });
    const path = absoluteLibraryPath(
      response.headers.get("X-SG-Library-Path"),
    );
    if (path) {
      return path;
    }
  } catch {
    // fall through to the known source-tree relative path
  }
  return VIRTUAL_SCENE_LIBRARY_RELATIVE_PATH;
}

export async function fetchVirtualSceneLibraryText(): Promise<string> {
  const response = await fetch("/virtual-scene-library", { cache: "no-store" });
  if (!response.ok) {
    throw new Error(`读取 pb.txt 失败 (${response.status})`);
  }
  return response.text();
}

type PbScalar = string | number | boolean;
type PbNode = PbScalar | PbMessage | PbNode[];
type PbMessage = { [key: string]: PbNode };

type PbToken =
  | { kind: "ident"; value: string }
  | { kind: "number"; value: number }
  | { kind: "string"; value: string }
  | { kind: "bool"; value: boolean }
  | { kind: "punct"; value: "{" | "}" | ":" };

function tokenizeProtoText(text: string): PbToken[] {
  const tokens: PbToken[] = [];
  let i = 0;
  const n = text.length;
  while (i < n) {
    const ch = text[i];
    if (ch === "#") {
      while (i < n && text[i] !== "\n") {
        i += 1;
      }
      continue;
    }
    if (/\s/.test(ch)) {
      i += 1;
      continue;
    }
    if (ch === "{" || ch === "}" || ch === ":") {
      tokens.push({ kind: "punct", value: ch });
      i += 1;
      continue;
    }
    if (ch === '"') {
      i += 1;
      let value = "";
      while (i < n && text[i] !== '"') {
        if (text[i] === "\\" && i + 1 < n) {
          i += 1;
          value += text[i];
        } else {
          value += text[i];
        }
        i += 1;
      }
      if (i < n && text[i] === '"') {
        i += 1;
      }
      tokens.push({ kind: "string", value });
      continue;
    }
    if (/[A-Za-z_]/.test(ch)) {
      const start = i;
      i += 1;
      while (i < n && /[A-Za-z0-9_]/.test(text[i])) {
        i += 1;
      }
      const ident = text.slice(start, i);
      if (ident === "true" || ident === "false") {
        tokens.push({ kind: "bool", value: ident === "true" });
      } else {
        tokens.push({ kind: "ident", value: ident });
      }
      continue;
    }
    if (
      ch === "+" ||
      ch === "-" ||
      /\d/.test(ch) ||
      (ch === "." && i + 1 < n && /\d/.test(text[i + 1]))
    ) {
      const start = i;
      if (ch === "+" || ch === "-") {
        i += 1;
      }
      while (i < n && /\d/.test(text[i])) {
        i += 1;
      }
      if (text[i] === ".") {
        i += 1;
        while (i < n && /\d/.test(text[i])) {
          i += 1;
        }
      }
      if (text[i] === "e" || text[i] === "E") {
        i += 1;
        if (text[i] === "+" || text[i] === "-") {
          i += 1;
        }
        while (i < n && /\d/.test(text[i])) {
          i += 1;
        }
      }
      const raw = text.slice(start, i);
      const value = Number(raw);
      // 保留非有限值，交给各字段的 pbNumber 处理，避免非法触发阈值被当成 0。
      tokens.push({ kind: "number", value });
      continue;
    }
    i += 1;
  }
  return tokens;
}

function appendPbField(message: PbMessage, name: string, value: PbNode): void {
  if (!Object.prototype.hasOwnProperty.call(message, name)) {
    message[name] = value;
    return;
  }
  const current = message[name];
  if (Array.isArray(current)) {
    current.push(value);
    return;
  }
  message[name] = [current, value];
}

function parsePbMessage(
  tokens: PbToken[],
  start: number,
  stopAtBrace: boolean,
): {
  value: PbMessage;
  next: number;
} {
  const message: PbMessage = {};
  let i = start;
  while (i < tokens.length) {
    const token = tokens[i];
    if (token.kind === "punct" && token.value === "}") {
      if (!stopAtBrace) {
        i += 1;
        continue;
      }
      return { value: message, next: i };
    }
    if (token.kind !== "ident") {
      i += 1;
      continue;
    }
    const name = token.value;
    i += 1;
    if (
      i < tokens.length &&
      tokens[i].kind === "punct" &&
      tokens[i].value === ":"
    ) {
      i += 1;
    }
    if (i >= tokens.length) {
      break;
    }
    const next = tokens[i];
    if (next.kind === "punct" && next.value === "{") {
      const nested = parsePbMessage(tokens, i + 1, true);
      appendPbField(message, name, nested.value);
      i = nested.next;
      if (
        i < tokens.length &&
        tokens[i].kind === "punct" &&
        tokens[i].value === "}"
      ) {
        i += 1;
      }
      continue;
    }
    if (next.kind === "string" || next.kind === "number" || next.kind === "bool") {
      appendPbField(message, name, next.value);
      i += 1;
      continue;
    }
    if (next.kind === "ident") {
      appendPbField(message, name, next.value);
      i += 1;
      continue;
    }
    i += 1;
  }
  return { value: message, next: i };
}

function pbValues(value: PbNode | undefined): PbNode[] {
  if (value == null) {
    return [];
  }
  return Array.isArray(value) ? value : [value];
}

function pbMessages(value: PbNode | undefined): PbMessage[] {
  return pbValues(value).filter(
    (item): item is PbMessage =>
      item != null && typeof item === "object" && !Array.isArray(item),
  );
}

function pbNumber(value: PbNode | undefined, fallback: number): number {
  if (typeof value === "number" && Number.isFinite(value)) {
    return value;
  }
  if (typeof value === "string" && value.trim() !== "") {
    const parsed = Number(value);
    if (Number.isFinite(parsed)) {
      return parsed;
    }
  }
  return fallback;
}

function pbString(value: PbNode | undefined, fallback = ""): string {
  if (typeof value === "string") {
    return value;
  }
  if (typeof value === "number" && Number.isFinite(value)) {
    return String(value);
  }
  return fallback;
}

function pbBool(value: PbNode | undefined): boolean | undefined {
  if (typeof value === "boolean") {
    return value;
  }
  if (value === "true") {
    return true;
  }
  if (value === "false") {
    return false;
  }
  return undefined;
}

function parseSuggestedScenarioId(text: string): number | undefined {
  const match = text.match(/Suggested active_scenario_id:\s*(-?\d+)/);
  if (match == null) {
    return undefined;
  }
  const id = Number(match[1]);
  return Number.isFinite(id) ? id : undefined;
}

function speedFromPb(raw: PbMessage | undefined): Pick<
  VirtualSceneActionConfig,
  "speed_mode" | "delta_mps" | "absolute_mps"
> {
  return {
    speed_mode:
      pbString(raw?.mode) === "ABSOLUTE" ? "ABSOLUTE" : "EGO_PLUS_DELTA",
    delta_mps: pbNumber(raw?.delta_mps, 0),
    absolute_mps: pbNumber(raw?.absolute_mps, 0),
  };
}

function triggerFromPb(raw: PbMessage | undefined): VirtualSceneCircleTriggerConfig | undefined {
  if (!raw) return undefined;
  const relative = pbMessages(raw.relative);
  if (relative.length !== pbValues(raw.relative).length) throw new Error("相对条件必须是 relative { ... }");
  for (const key of ["match_any", "interrupt_prev"]) {
    if (raw[key] != null && pbBool(raw[key]) == null) throw new Error(`${key} 必须为 true 或 false`);
  }
  return circleTriggerDefaults({
    center_x_m: pbNumber(raw.center_x_m, 0),
    center_y_m: pbNumber(raw.center_y_m, 0),
    follow_object_id: Math.trunc(pbNumber(raw.follow_object_id, 0)),
    radius_m: pbNumber(raw.radius_m, 30),
    subject: (["EGO", "OBJECT", "ANY_OBJECT"] as string[]).includes(pbString(raw.subject))
      ? (pbString(raw.subject) as VirtualTriggerSubject) : "EGO",
    subject_object_id: Math.trunc(pbNumber(raw.subject_object_id, 0)),
    wait_mode: pbString(raw.wait_mode) === "STATIC" ? "STATIC" : "CRUISE",
    repeat: pbBool(raw.repeat) ?? false,
    effect: pbString(raw.effect) === "SPAWN" ? "SPAWN" : "START_ACTION_LINE",
    spawn_frame: (["SCENE_START_EGO", "TRIGGER_EGO", "RELATIVE_OBJECT"] as string[]).includes(pbString(raw.spawn_frame))
      ? (pbString(raw.spawn_frame) as VirtualTriggerSpawnFrame) : "SCENE_START_EGO",
    spawn_object_id: Math.trunc(pbNumber(raw.spawn_object_id, 0)),
    condition: (["CIRCLE", "TIME", "AFTER", "RELATIVE"] as string[]).includes(pbString(raw.condition))
      ? (pbString(raw.condition) as VirtualSceneCircleTriggerConfig["condition"]) : "CIRCLE",
    relative: relative.map((row) => ({
      metric: pbString(row.metric ?? "LONGITUDINAL_GAP") as RelativeCondition["metric"],
      direction: pbString(row.direction ?? "FRONT") as RelativeCondition["direction"],
      op: pbString(row.op ?? "LTE") as RelativeCondition["op"],
      value: pbNumber(row.value, NaN),
    })),
    match_any: pbBool(raw.match_any) ?? false,
    interrupt_prev: pbBool(raw.interrupt_prev) ?? false,
    has_at_sec: raw.at_sec != null,
    at_sec: pbNumber(raw.at_sec, 0),
    delay_sec: pbNumber(raw.delay_sec, 0),
    after_object_id: Math.trunc(pbNumber(raw.after_object_id, 0)),
    after_kind: (["spawn", "fire", "line_done", "rearm", "segment_done"] as string[]).includes(pbString(raw.after_kind))
      ? (pbString(raw.after_kind) as VirtualSceneCircleTriggerConfig["after_kind"]) : "spawn",
    after_delay_sec: pbNumber(raw.after_delay_sec, 0),
    after_segment: Math.trunc(pbNumber(raw.after_segment, -1)),
  });
}

function actionFromPb(
  raw: PbMessage,
  fallbackSpeed?: Pick<
    VirtualSceneActionConfig,
    "speed_mode" | "delta_mps" | "absolute_mps"
  >,
): VirtualSceneActionConfig {
  const speed = pbMessages(raw.speed)[0];
  const rawType = pbString(raw.type);
  const hasSpeed = speed != null;
  return actionDefaults({
    trigger: triggerFromPb(pbMessages(raw.trigger)[0]),
    has_speed: hasSpeed,
    motion: (MOTION_TYPES as string[]).includes(rawType)
      ? (rawType as VirtualMotion)
      : "MOVE_TO",
    frame: pbString(raw.frame) === "WORLD" ? "WORLD" : "VEHICLE",
    ...(fallbackSpeed ?? {}),
    ...(speed ? speedFromPb(speed) : {}),
    target_x_m: pbNumber(raw.target_x_m, 40),
    target_y_m: pbNumber(raw.target_y_m, 0),
    duration_sec: pbNumber(raw.duration_sec, 3),
    accel_mps2: pbNumber(raw.accel_mps2, 1.5),
    decelerate_mps2: pbNumber(raw.decelerate_mps2, 1.5),
    target_speed_mps: pbNumber(raw.target_speed_mps, 0),
    has_target_speed: raw.target_speed_mps != null,
  });
}

function objectFromPb(raw: PbMessage): VirtualSceneObjectConfig | null {
  const shape = pbMessages(raw.shape)[0] ?? {};
  const spawn = pbMessages(raw.spawn)[0] ?? {};
  const speed = speedFromPb(pbMessages(raw.speed)[0]);
  const actions = [
    ...pbMessages(raw.action),
    ...pbMessages(raw.action_line).flatMap((line) => pbMessages(line.action)),
    ...pbMessages(raw.motion),
  ].map((action) => actionFromPb(action, speed));
  const isStatic = pbBool(raw.is_static);
  const circle_trigger = triggerFromPb(pbMessages(raw.circle_trigger)[0]);
  if (pbString(shape.kind) === "OCC") {
    if (extendedTrigger(circle_trigger) || actions.some((act) => extendedTrigger(act.trigger))) {
      throw new Error(`OCC 目标 #${pbNumber(raw.id, 0)} 不支持相对条件或提前打断`);
    }
    return null;
  }
  return objectDefaults({
    id: pbNumber(raw.id, 0),
    kind: "PREDICTION",
    type: pbNumber(shape.type, 1),
    sub_type: pbNumber(shape.sub_type, 1),
    length: pbNumber(shape.length, 4.5),
    width: pbNumber(shape.width, 1.8),
    height: pbNumber(shape.height, 1.5),
    fusion_state: pbNumber(shape.fusion_state, DEFAULT_PREDICTION_FUSION_STATE),
    is_debug_obstacle: pbNumber(shape.is_debug_obstacle, 1),
    is_static_mode:
      isStatic == null ? "auto" : isStatic ? "static" : "dynamic",
    x_m: pbNumber(spawn.x_m, 40),
    y_m: pbNumber(spawn.y_m, 0),
    heading_offset_rad: pbNumber(spawn.heading_offset_rad, 0),
    ...speed,
    lifetime_sec: pbNumber(raw.lifetime_sec, 12),
    actions,
    ...(circle_trigger ? { circle_trigger } : {}),
  });
}

function sceneFromPb(raw: PbMessage): VirtualSceneConfig {
  const id = Math.trunc(pbNumber(raw.id, 0));
  const objects = pbMessages(raw.object)
    .map(objectFromPb)
    .filter((object): object is VirtualSceneObjectConfig => object != null);
  const stopRaw = pbMessages(raw.stop)[0];
  const stop = stopRaw
    ? stopDefaults({
        kind: pbString(stopRaw.kind) === "TIME" ? "time" : "after",
        after_object_id: Math.trunc(pbNumber(stopRaw.after_object_id, 0)),
        after_kind: pbString(stopRaw.after_kind, "line_done"),
        after_delay_sec: pbNumber(stopRaw.after_delay_sec, 0),
        at_sec: pbNumber(stopRaw.at_sec, 60),
      })
    : undefined;
  return {
    id,
    name: normalizePbTxtToken(pbString(raw.name), `case_${id}`),
    category: normalizePbTxtToken(pbString(raw.category)),
    objects: withAssignedObjectIds(objects),
    ...(stop ? { stop } : {}),
  };
}

export function parseVirtualSceneLibraryPbTxt(
  text: string,
): VirtualSceneLibraryConfig {
  const tokens = tokenizeProtoText(text);
  const root = parsePbMessage(tokens, 0, false).value;
  const scenarios = pbMessages(root.scenario).map(sceneFromPb);
  if (scenarios.length === 0) {
    throw new Error("pb.txt 里没有 scenario");
  }
  scenarios.forEach(validateRelativeTriggers);
  // Labels are editor metadata, not a native motion/ABI extension.
  for(const match of text.matchAll(/^\s*# console_event_names (\d+) (\d+): ([^\r\n]+)$/gm)){
    try{const labels=JSON.parse(match[3]);const object=scenarios.find(sc=>sc.id===Number(match[1]))?.objects.find(o=>o.id===Number(match[2]));
      if(object&&Array.isArray(labels)&&labels.every(n=>typeof n==='string'&&n.length<=80)){
        const updated=withActions(object,objectActions(object).map((a,i)=>({...a,name:labels[i]??''})));Object.assign(object,updated);
      }
    }catch{/* Ignore malformed optional editor metadata, never executable content. */}
  }
  const categories = pbValues(root.category).map((item) =>
    normalizePbTxtToken(pbString(item), ""),
  );
  const suggested = parseSuggestedScenarioId(text);
  const active =
    suggested != null && scenarios.some((scene) => scene.id === suggested)
      ? suggested
      : scenarios[0]?.id ?? 1;
  return {
    active_scenario_id: active,
    road: { ...DEFAULT_ROAD },
    categories: libraryCategories({ categories, scenarios }),
    scenarios,
  };
}

export function createVirtualSceneObject(
  _kind: VirtualKind = "PREDICTION",
  existing: VirtualSceneObjectConfig[] = [],
): VirtualSceneObjectConfig {
  const sameKind = existing.filter((item) => item.kind === "PREDICTION").length;
  const lane = sameKind === 0 ? 0 : sameKind % 2 === 0 ? 3.75 : -3.75;
  return objectDefaults({
    id: nextVirtualObjectId(existing),
    x_m: 40 + 8 * sameKind,
    y_m: lane,
    actions: [
      actionDefaults({
        motion: "MOVE_TO",
        target_x_m: 70 + 8 * sameKind,
        target_y_m: lane,
        duration_sec: 3,
      }),
    ],
  });
}

function clamp01(value: number): number {
  return Math.max(0, Math.min(1, value));
}

function smoothstep(ratio: number): number {
  const x = clamp01(ratio);
  return x * x * (3 - 2 * x);
}

export function resolveVirtualSpeed(
  config: Pick<
    VirtualSceneActionConfig,
    "speed_mode" | "delta_mps" | "absolute_mps"
  >,
  egoSpeedMps: number,
): number {
  if (config.speed_mode === "ABSOLUTE") {
    return Math.max(0, config.absolute_mps);
  }
  return Math.max(0, egoSpeedMps + config.delta_mps);
}

export interface VirtualSimPose {
  id: number;
  kind: VirtualKind;
  x: number;
  y: number;
  heading: number;
  speed: number;
  length: number;
  width: number;
  alive: boolean;
  // 圆形触发器状态（无触发器时缺省）
  trigger_state?: "waiting" | "running";
}

type SpawnPose = { x: number; y: number; heading: number; speed: number };

function translateAlongHeading(pose: SpawnPose, distance: number): SpawnPose {
  return {
    ...pose,
    x: pose.x + distance * Math.cos(pose.heading),
    y: pose.y + distance * Math.sin(pose.heading),
  };
}

function advanceLonSpeed(
  start: SpawnPose,
  accel: number,
  vEnd: number,
  dt: number,
  refSpeed = 0,
): SpawnPose {
  if (Math.abs(accel) < 1e-6 || dt <= 0) {
    return translateAlongHeading(start, (start.speed - refSpeed) * dt);
  }
  const tHit = (vEnd - start.speed) / accel;
  if (tHit < 0 || tHit > dt) {
    return {
      ...translateAlongHeading(
        start,
        (start.speed - refSpeed) * dt + 0.5 * accel * dt * dt,
      ),
      speed: Math.max(0, start.speed + accel * dt),
    };
  }
  const distAccel = start.speed * tHit + 0.5 * accel * tHit * tHit;
  const distHold = vEnd * (dt - tHit);
  return {
    ...translateAlongHeading(start, distAccel + distHold - refSpeed * dt),
    speed: Math.max(0, vEnd),
  };
}

function usesLiveVehicleFrame(object: VirtualSceneObjectConfig): boolean {
  const actions = objectActions(object);
  return (
    actions.length > 0 &&
    actions.every(
      (action) =>
        action.frame !== "WORLD" &&
        (action.motion === "MOVE_TO" || action.motion === "STATIC_WORLD"),
    )
  );
}

function actionAtAge(
  object: VirtualSceneObjectConfig,
  ageSec: number,
): VirtualSceneActionConfig | undefined {
  let t = Math.max(0, ageSec);
  const actions = objectActions(object);
  for (let i = 0; i < actions.length; ++i) {
    const duration = Math.max(1e-3, actions[i].duration_sec);
    if (t <= duration || i + 1 === actions.length) {
      return actions[i];
    }
    t -= duration;
  }
  return actions[0];
}

function vehicleXFromSpawnPose(
  object: VirtualSceneObjectConfig,
  poseX: number,
  egoSpeedMps: number,
  ageSec: number,
): number {
  const action = actionAtAge(object, ageSec);
  if (action?.motion === "STATIC_WORLD") {
    return poseX;
  }
  if (action?.frame === "WORLD") {
    return poseX - Math.max(0, egoSpeedMps) * Math.max(0, ageSec);
  }
  return poseX;
}

function advanceAction(
  start: SpawnPose,
  action: VirtualSceneActionConfig,
  duration: number,
  dt: number,
  egoSpeedMps: number,
): SpawnPose {
  if (action.motion === "STATIC_WORLD") {
    return {
      x: start.x - Math.max(0, egoSpeedMps) * dt,
      y: start.y,
      heading: start.heading,
      speed: 0,
    };
  }
  if (action.motion === "MOVE_TO") {
    const dx = action.target_x_m - start.x;
    const dy = action.target_y_m - start.y;
    const dist = Math.hypot(dx, dy);
    const heading = dist > 1e-6 ? Math.atan2(dy, dx) : start.heading;
    const speed = dist / duration;
    const clamped = Math.min(dt, duration);
    const ratio = clamped / duration;
    const pose: SpawnPose = {
      x: start.x + ratio * dx,
      y: start.y + ratio * dy,
      heading,
      speed,
    };
    if (dt > duration) {
      return translateAlongHeading(pose, speed * (dt - duration));
    }
    return pose;
  }
  if (action.motion === "ACCELERATE") {
    const target = action.has_target_speed ? Math.max(0, action.target_speed_mps) : 50;
    return advanceLonSpeed(
      start,
      Math.max(0, action.accel_mps2),
      Math.max(start.speed, target),
      dt,
      egoSpeedMps,
    );
  }
  if (action.motion === "BRAKE" || action.motion === "DECELERATE") {
    const target = action.has_target_speed ? Math.max(0, action.target_speed_mps) : 0;
    return advanceLonSpeed(
      start,
      -Math.max(0, action.decelerate_mps2),
      Math.min(start.speed, target),
      dt,
      egoSpeedMps,
    );
  }
  if (action.motion === "CUT_IN" || action.motion === "CUT_OUT") {
    const ratio = smoothstep(dt / duration);
    const x = clamp01(dt / duration);
    const vy =
      duration > 1e-6
        ? ((6 * x * (1 - x)) / duration) * (action.target_y_m - start.y)
        : 0;
    return {
      x: start.x + (start.speed - egoSpeedMps) * dt,
      y: start.y + ratio * (action.target_y_m - start.y),
      // 与 C++ 引擎一致：航向跟随瞬时速度方向，横移期间带转向偏航。
      heading: start.heading + Math.atan2(vy, Math.max(0.1, start.speed)),
      speed: start.speed,
    };
  }
  return translateAlongHeading(start, (start.speed - egoSpeedMps) * dt);
}

function spawnFramePose(
  object: VirtualSceneObjectConfig,
  egoSpeedMps: number,
  ageSec: number,
): SpawnPose {
  const actions = objectActions(object);
  let pose: SpawnPose = {
    x: object.x_m,
    y: object.y_m,
    heading: object.heading_offset_rad,
    speed: resolveVirtualSpeed(actions[0] ?? object, egoSpeedMps),
  };
  let t = Math.max(0, ageSec);
  for (let i = 0; i < actions.length; ++i) {
    const action = actions[i];
    if (usesSpeedOverride(action.motion) && action.has_speed) {
      pose = { ...pose, speed: resolveVirtualSpeed(action, egoSpeedMps) };
    }
    const duration = Math.max(1e-3, action.duration_sec);
    const slice = Math.min(t, duration);
    // WORLD 的自车位移由 vehicleXFromSpawnPose 扣除，避免重复计算。
    const ref = action.frame === "WORLD" && action.motion !== "STATIC_WORLD" ? 0 : egoSpeedMps;
    pose = advanceAction(pose, action, duration, slice, ref);
    if (t <= duration) {
      break;
    }
    t -= duration;
  }
  return pose;
}

export function objectActionEndSec(object: VirtualSceneObjectConfig): number {
  return objectActions(object).reduce(
    (sum, action) => sum + Math.max(0, action.duration_sec),
    0,
  );
}

export function virtualObjectPoseInVehicle(
  object: VirtualSceneObjectConfig,
  egoSpeedMps: number,
  ageSec: number,
): VirtualSimPose {
  const pose = spawnFramePose(object, egoSpeedMps, ageSec);
  return {
    id: object.id,
    kind: object.kind,
    x: vehicleXFromSpawnPose(object, pose.x, egoSpeedMps, ageSec),
    y: pose.y,
    heading: pose.heading,
    speed: pose.speed,
    length: object.length,
    width: object.width,
    alive: ageSec <= objectActionEndSec(object),
  };
}

// ---- 圆形触发器预览状态机（与 C++ TriggerSceneEngine 同语义）----
// 预览自车匀速、航向 0；世界系 = 场景启动自车系。联合前向仿真求出每个目标的
// 触发/再武装分段，任意时刻位姿按分段查表，保证跟随圆心/主体引用跨目标一致。

export interface VirtualTriggerView {
  id: number;
  center_x: number;
  center_y: number;
  radius_m: number;
  state: "waiting" | "running" | "done";
}

interface TriggerSegment {
  interrupted?: boolean;
  kind: "wait" | "run" | "absent" | "coast";
  start: number;
  end: number;
  anchorT: number;
  spawnX: number;
  spawnY: number;
  waitX: number;
  waitY: number;
  segIndex: number;
  segStartT: number;
  poseX: number;
  poseY: number;
  poseH: number;
  poseSpeed: number;
  holdX: number;
  holdY: number;
  holdH: number;
  holdVX: number;
  holdVY: number;
}

interface TriggerSchedule {
  segments: TriggerSegment[];
  firstCycleEnd: number;
}

const TRIGGER_SIM_DT = 0.05;
let triggerScheduleCache = new WeakMap<
  VirtualSceneConfig,
  Map<number, Map<number, TriggerSchedule>>
>();

// 与引擎默认牵引车尺寸相同，控制台加载车辆配置后按实际参数覆盖。
let previewEgoLength = 7.975;
let previewEgoBackOverhang = 1.454;
export function setPreviewEgoGeometry(length: number, backOverhang: number): void {
  if (!Number.isFinite(length) || !Number.isFinite(backOverhang) ||
      length <= 0 || backOverhang < 0 || backOverhang >= length) return;
  if (length === previewEgoLength && backOverhang === previewEgoBackOverhang) return;
  previewEgoLength = length;
  previewEgoBackOverhang = backOverhang;
  triggerScheduleCache = new WeakMap();
}

interface TriggerWorldPose {
  x: number;
  y: number;
  heading: number;
  vx: number;
  vy: number;
}

// 输入纵距从自车后轴量至目标中心。画布读数和触发判断共用同一投影。
export function previewLongitudinalGap(x: number, heading: number, length: number, width: number) {
  const dx = x - (previewEgoLength / 2 - previewEgoBackOverhang);
  const projectedLength = Math.abs(Math.cos(heading)) * (length > 0 ? length : 4.5) +
    Math.abs(Math.sin(heading)) * (width > 0 ? width : 1.8);
  return { front: dx >= 0, gap: Math.max(0, Math.abs(dx) - (previewEgoLength + projectedLength) / 2) };
}

// 预览自车沿世界 x 轴匀速运动。
function relativeMatches(
  row: RelativeCondition,
  object: VirtualSceneObjectConfig,
  pose: TriggerWorldPose,
  egoX: number,
  egoSpeed: number,
): boolean {
  const deltaV = pose.vx - egoSpeed;
  let value: number;
  if (row.metric === "RELATIVE_SPEED") {
    value = deltaV;
  } else if (row.metric === "LATERAL_DISTANCE") {
    if (row.direction !== (pose.y >= 0 ? "LEFT" : "RIGHT")) return false;
    value = Math.abs(pose.y);
  } else {
    const { front, gap } = previewLongitudinalGap(pose.x - egoX, pose.heading, object.length, object.width);
    if (row.direction !== (front ? "FRONT" : "REAR")) return false;
    value = gap;
    if (row.metric === "TTC" || row.metric === "THW") {
      const denominator = row.metric === "TTC"
        ? (front ? -deltaV : deltaV)
        : (front ? egoSpeed : pose.vx);
      if (denominator <= 1e-6) return false;
      value /= denominator;
    }
  }
  return row.op === "LTE" ? value <= row.value + 1e-9 : value + 1e-9 >= row.value;
}

function sceneHasTriggers(scene: VirtualSceneConfig): boolean {
  return scene.objects.some(
    (object) =>
      object.circle_trigger != null ||
      objectActions(object).some((a) => a.trigger != null),
  );
}

function usesSegmentSchedule(object: VirtualSceneObjectConfig): boolean {
  return Boolean(object.circle_trigger?.relative?.length) || objectActions(object).some((a) => a.trigger != null);
}

function buildTriggerSchedules(
  scene: VirtualSceneConfig,
  egoSpeedMps: number,
): Map<number, TriggerSchedule> {
  const v = Math.max(0, egoSpeedMps);
  const base = Math.max(0, ...scene.objects.map(objectActionEndSec));
  const horizon = Math.max(60, base + 120);
  interface St {
    o: VirtualSceneObjectConfig;
    actions: VirtualSceneActionConfig[];
    segmented: boolean;
    waiting: boolean;
    absent: boolean;
    anchorT: number;
    spawnX: number;
    spawnY: number;
    waitX: number;
    waitY: number;
    insidePrev: boolean;
    afterConsumed: number;
    segIndex: number;
    emittedSegCount: number;
    segStartT: number;
    segWaiting: boolean;
    segArmT: number;
    holdX: number;
    holdY: number;
    holdH: number;
    holdVX: number;
    holdVY: number;
    segPose: { x: number; y: number; heading: number; speed: number };
    removed: boolean;
    segments: TriggerSegment[];
    segStart: number;
    firstCycleEnd: number;
    cycles: number;
  }
  const states: St[] = scene.objects.map((o) => ({
    o,
    actions: objectActions(o),
    segmented: usesSegmentSchedule(o),
    waiting: o.circle_trigger != null,
    absent: o.circle_trigger?.effect === "SPAWN",
    anchorT: 0,
    spawnX: o.x_m,
    spawnY: o.y_m,
    waitX: o.x_m,
    waitY: o.y_m,
    insidePrev: false,
    afterConsumed: -1,
    segIndex: 0,
    emittedSegCount: 0,
    segStartT: 0,
    segWaiting: false,
    segArmT: 0,
    holdX: 0,
    holdY: 0,
    holdH: 0,
    holdVX: 0,
    holdVY: 0,
    segPose: { x: o.x_m, y: o.y_m, heading: o.heading_offset_rad, speed: 0 },
    removed: false,
    segments: [],
    segStart: 0,
    firstCycleEnd: objectActionEndSec(o),
    cycles: 0,
  }));
  const cruiseWorld = (s: St, t: number): TriggerWorldPose => {
    const heading = s.segPose.heading;
    if (s.o.circle_trigger!.wait_mode === "STATIC") {
      return { x: s.waitX, y: s.waitY, heading, vx: 0, vy: 0 };
    }
    const first = s.actions[0];
    const speed = usesSpeedOverride(first.motion) && first.has_speed
      ? resolveVirtualSpeed(first, v)
      : resolveVirtualSpeed(s.o, v);
    const ref = first.frame === "WORLD" ? 0 : v;
    const vx = ref + (speed - ref) * Math.cos(heading);
    const vy = (speed - ref) * Math.sin(heading);
    const age = Math.max(0, t - s.anchorT);
    return { x: s.waitX + vx * age, y: s.waitY + vy * age, heading, vx, vy };
  };
  const segmentedWorld = (s: St, t: number, useVelocityHeading = true): TriggerWorldPose => {
    if (s.segWaiting) {
      const dt = t - s.segArmT;
      return {
        x: s.holdX + s.holdVX * dt, y: s.holdY + s.holdVY * dt,
        heading: s.holdH, vx: s.holdVX, vy: s.holdVY,
      };
    }
    const a = s.actions[s.segIndex];
    const dur = Math.max(1e-3, a.duration_sec);
    const age = t - s.segStartT;
    const ref = a.frame === "WORLD" ? 0 : v;
    const pose = advanceAction(s.segPose, a, dur, age, ref);
    const x = pose.x + v * (a.frame === "WORLD" ? s.anchorT : t);
    let vx = ref + (pose.speed - ref) * Math.cos(pose.heading);
    let vy = (pose.speed - ref) * Math.sin(pose.heading);
    if (a.motion === "STATIC_WORLD") {
      vx = vy = 0;
    } else if (a.motion === "MOVE_TO") {
      vx = ref + (a.target_x_m - s.segPose.x) / dur;
      vy = (a.target_y_m - s.segPose.y) / dur;
    } else if (a.motion === "CUT_IN" || a.motion === "CUT_OUT") {
      const ratio = clamp01(age / dur);
      vx = pose.speed;
      vy = 6 * ratio * (1 - ratio) * (a.target_y_m - s.segPose.y) / dur;
    }
    const heading = useVelocityHeading && Math.hypot(vx, vy) > 1e-6
      ? Math.atan2(vy, vx) : pose.heading;
    return { x, y: pose.y, heading, vx, vy };
  };
  const worldPose = (s: St, t: number): { x: number; y: number; heading?: number } => {
    if (s.waiting) return cruiseWorld(s, t);
    if (s.segmented) return segmentedWorld(s, t);
    const shifted = { ...s.o, x_m: s.spawnX, y_m: s.spawnY };
    const pose = virtualObjectPoseInVehicle(shifted, v, t - s.anchorT);
    return { x: pose.x + v * t, y: pose.y, heading: pose.heading };
  };
  const inside = (
    s: St,
    t: number,
    poses: Map<number, { x: number; y: number }>,
    trigOverride?: VirtualSceneCircleTriggerConfig,
  ): boolean => {
    const trig = trigOverride ?? s.o.circle_trigger!;
    let cx = trig.center_x_m;
    let cy = trig.center_y_m;
    if (trig.follow_object_id !== 0) {
      const targetId =
        trig.follow_object_id === -1 ? s.o.id : trig.follow_object_id;
      const p = poses.get(targetId);
      if (!p) return false;
      cx = p.x;
      cy = p.y;
    }
    const r = trig.radius_m;
    if (trig.subject === "ANY_OBJECT") {
      for (const other of states) {
        if (other.o.id === s.o.id || other.removed) continue;
        const p = poses.get(other.o.id);
        if (p && Math.hypot(p.x - cx, p.y - cy) <= r + 1e-9) return true;
      }
      return false;
    }
    const p =
      trig.subject === "EGO"
        ? { x: v * t, y: 0 }
        : poses.get(trig.subject_object_id);
    if (!p) return false;
    return Math.hypot(p.x - cx, p.y - cy) <= r + 1e-9;
  };
  const simEvents: { id: number; kind: string; t: number; seg?: number }[] = [];
  const conditionReady = (
    s: St,
    t: number,
    poses: Map<number, { x: number; y: number }>,
    trig = s.o.circle_trigger!,
    armT = 0,
    consumed = s.afterConsumed,
  ): { ready: boolean; eventT: number } => {
    let base = false;
    let eventT = -1;
    if (trig.condition === "TIME") {
      base = t + 1e-9 >= (trig.has_at_sec ? trig.at_sec : armT + trig.delay_sec);
    } else if (trig.condition === "AFTER") {
      const obj = trig.after_object_id === 0 ? s.o.id : trig.after_object_id;
      for (let i = simEvents.length - 1; i >= 0; i -= 1) {
        const e = simEvents[i];
        if (e.id === obj && e.kind === trig.after_kind &&
            (trig.after_segment < 0 || e.seg === trig.after_segment) && e.t > consumed + 1e-9) {
          base = t + 1e-9 >= e.t + trig.after_delay_sec;
          // OR 的另一条件可能先满足，此时尚未到期的 AFTER 事件不能被消费。
          if (base) eventT = e.t;
          break;
        }
      }
    } else if (trig.condition === "CIRCLE") {
      base = inside(s, t, poses, trig);
    }
    if (!trig.relative?.length) return { ready: base, eventT };
    const pose = s.waiting ? cruiseWorld(s, t) : segmentedWorld(s, t);
    const matches = (row: RelativeCondition) => relativeMatches(row, s.o, pose, v * t, v);
    const ready = trig.match_any
      ? base || trig.relative.some(matches)
      : (trig.condition === "RELATIVE" || base) && trig.relative.every(matches);
    return { ready, eventT };
  };
  const closeSegment = (s: St, end: number, kind: TriggerSegment["kind"], interrupted = false) => {
    s.segments.push({
      kind,
      interrupted,
      start: s.segStart,
      end,
      anchorT: s.anchorT,
      spawnX: s.spawnX,
      spawnY: s.spawnY,
      waitX: s.waitX,
      waitY: s.waitY,
      segIndex: s.segIndex,
      segStartT: s.segStartT,
      poseX: s.segPose.x,
      poseY: s.segPose.y,
      poseH: s.segPose.heading,
      poseSpeed: s.segPose.speed,
      holdX: s.holdX,
      holdY: s.holdY,
      holdH: s.holdH,
      holdVX: s.holdVX,
      holdVY: s.holdVY,
    });
    s.segStart = end;
  };
  const reanchor = (s: St, t: number, w: { x: number; y: number; heading?: number }) => {
    s.anchorT = t;
    s.spawnX = w.x - v * t;
    s.spawnY = w.y;
    s.waitX = w.x;
    s.waitY = w.y;
    s.segIndex = 0;
    s.emittedSegCount = 0;
    s.segStartT = t;
    s.segWaiting = false;
    const first = s.actions[0];
    const sp0 = usesSpeedOverride(first.motion) && first.has_speed
      ? resolveVirtualSpeed(first, v)
      : resolveVirtualSpeed(s.o, v);
    s.segPose = { x: s.spawnX, y: s.spawnY, heading: w.heading ?? s.o.heading_offset_rad, speed: sp0 };
  };
  for (const s of states) {
    const first = s.actions[0];
    s.segPose.speed = usesSpeedOverride(first.motion) && first.has_speed
      ? resolveVirtualSpeed(first, v)
      : resolveVirtualSpeed(s.o, v);
  }
  // 新条件切段时以即将启动的动作坐标系重投影，旧触发器沿用旧坐标约定。
  const startSegment = (s: St, t: number, w: TriggerWorldPose) => {
    const a = s.actions[s.segIndex];
    const useNextFrame = extendedTrigger(a.trigger);
    const world = (useNextFrame ? a : s.actions[s.segIndex - 1]).frame === "WORLD";
    const speed = usesSpeedOverride(a.motion) && a.has_speed
      ? resolveVirtualSpeed(a, v)
      : Math.max(0, w.vx * Math.cos(w.heading) + w.vy * Math.sin(w.heading));
    s.segPose = { x: w.x - v * (world ? s.anchorT : t), y: w.y, heading: w.heading, speed };
    s.segStartT = t;
    s.segWaiting = false;
  };
  for (let step = 0; step * TRIGGER_SIM_DT <= horizon + 1e-9; step += 1) {
    const t = step * TRIGGER_SIM_DT;
    const poses = new Map<number, { x: number; y: number }>();
    for (const s of states) {
      if (!s.removed && !s.absent) poses.set(s.o.id, worldPose(s, t));
    }
    // 动作线结束：once/无触发器回收；repeat 原地再武装
    for (const s of states) {
      if (s.removed || s.waiting) continue;
      if (s.segmented) {
        if (s.segWaiting) continue;
        const acts = s.actions;
        const a = acts[s.segIndex];
        const dur = Math.max(1e-3, a.duration_sec);
        const end = s.segStartT + dur;
        const extended = extendedTrigger(acts[s.segIndex + 1]?.trigger);
        // 恰好到期先自然结束，允许新触发器在同一帧判断。旧段沿用原边界。
        if (extended ? t + 1e-9 < end : t <= end + 1e-9) continue;
        const boundary = segmentedWorld(s, end, extended);
        s.holdX = boundary.x;
        s.holdY = boundary.y;
        s.holdH = boundary.heading;
        s.holdVX = boundary.vx;
        s.holdVY = boundary.vy;
        simEvents.push({ id: s.o.id, kind: "segment_done", t: end, seg: s.segIndex });
        closeSegment(s, end, "run");
        const last = s.segIndex + 1 >= acts.length;
        if (!last) {
          s.segIndex += 1;
          s.segArmT = end;
          const next = acts[s.segIndex];
          if (next.trigger) {
            s.segWaiting = true;
          } else {
            startSegment(s, end, boundary);
          }
          continue;
        }
        simEvents.push({ id: s.o.id, kind: "line_done", t: end });
        const canRepeat = s.o.circle_trigger?.repeat && s.o.circle_trigger.condition !== "TIME";
        if (canRepeat) {
          if (s.o.circle_trigger!.effect === "SPAWN") s.absent = true;
          else reanchor(s, end, boundary);
          s.waiting = true;
          const trigger = s.o.circle_trigger!;
          s.insidePrev = trigger.condition === "CIRCLE" || trigger.relative?.length
            ? conditionReady(s, t, poses).ready : false;
          simEvents.push({ id: s.o.id, kind: "rearm", t: end });
          s.cycles += 1;
          if (s.cycles === 1) s.firstCycleEnd = end;
        } else {
          s.removed = true;
          s.firstCycleEnd = end;
        }
        continue;
      }
      const acts = s.actions;
      let cum = 0;
      for (let k = 0; k < acts.length; k += 1) {
        cum += Math.max(0, acts[k].duration_sec);
        if (k < s.emittedSegCount) continue;
        const segEnd = s.anchorT + cum;
        if (t > segEnd + 1e-9) {
          simEvents.push({ id: s.o.id, kind: "segment_done", t: segEnd, seg: k });
          s.emittedSegCount = k + 1;
        } else {
          break;
        }
      }
      const end = s.anchorT + objectActionEndSec(s.o);
      if (t <= end + 1e-9) continue;
      const w = worldPose(s, end);
      closeSegment(s, end, "run");
      simEvents.push({ id: s.o.id, kind: "line_done", t: end });
      const canRepeat =
        s.o.circle_trigger?.repeat && s.o.circle_trigger.condition !== "TIME";
      if (canRepeat) {
        if (s.o.circle_trigger!.effect === "SPAWN") {
          s.absent = true;
        } else {
          reanchor(s, end, w);
        }
        s.waiting = true;
        s.insidePrev =
          s.o.circle_trigger!.condition === "CIRCLE" ? inside(s, end, poses) : false;
        simEvents.push({ id: s.o.id, kind: "rearm", t: end });
        s.cycles += 1;
        if (s.cycles === 1) s.firstCycleEnd = end;
      } else {
        s.removed = true;
        s.firstCycleEnd = end;
      }
    }
    // 自然结束后按末速度滑行。允许提前打断时，延时仍从上一段启动算起。
    for (const s of states) {
      if (s.removed || !s.segWaiting) continue;
      const tr = s.actions[s.segIndex].trigger!;
      const armT = tr.interrupt_prev ? s.segStartT : s.segArmT;
      if (conditionReady(s, t, poses, tr, armT, -1).ready) {
        closeSegment(s, t, "coast");
        startSegment(s, t, segmentedWorld(s, t));
      }
    }
    for (const s of states) {
      if (s.removed || !s.waiting || !s.o.circle_trigger) continue;
      const trig = s.o.circle_trigger!;
      const { ready, eventT } = conditionReady(s, t, poses);
      const needsEdge = trig.condition === "CIRCLE" || Boolean(trig.relative?.length);
      const edge = ready && !(needsEdge && s.insidePrev);
      if (edge) {
        let w = worldPose(s, t);
        let blocked = false;
        if (trig.effect === "SPAWN") {
          if (trig.spawn_frame === "TRIGGER_EGO") {
            w = { x: v * t + s.o.x_m, y: s.o.y_m };
          } else if (trig.spawn_frame === "RELATIVE_OBJECT") {
            const ref = states.find((o2) => o2.o.id === trig.spawn_object_id);
            const rp =
              ref && !ref.absent && !ref.removed
                ? poses.get(ref.o.id)
                : undefined;
            if (!rp) {
              blocked = true;
            } else {
              const h = ref!.o.heading_offset_rad;
              w = {
                x: rp.x + s.o.x_m * Math.cos(h) - s.o.y_m * Math.sin(h),
                y: rp.y + s.o.x_m * Math.sin(h) + s.o.y_m * Math.cos(h),
              };
            }
          } else {
            w = { x: s.waitX, y: s.waitY };
          }
        }
        if (!blocked) {
          closeSegment(s, t, s.absent ? "absent" : "wait");
          reanchor(s, t, w);
          s.waiting = false;
          s.absent = false;
          if (trig.condition === "AFTER" && eventT >= 0) s.afterConsumed = eventT;
          simEvents.push({
            id: s.o.id,
            kind: trig.effect === "SPAWN" ? "spawn" : "fire",
            t,
          });
        }
      }
      if (needsEdge) s.insidePrev = ready;
    }
    // 含目标启动当帧。每帧每个目标最多打断一次，不发 segment_done。
    for (const s of states) {
      if (!s.segmented || s.removed || s.waiting || s.segWaiting) continue;
      const next = s.actions[s.segIndex + 1]?.trigger;
      if (!next?.interrupt_prev) continue;
      const dur = Math.max(1e-3, s.actions[s.segIndex].duration_sec);
      if (t - s.segStartT + 1e-9 >= dur) continue;
      if (!conditionReady(s, t, poses, next, s.segStartT, -1).ready) continue;
      const w = segmentedWorld(s, t);
      closeSegment(s, t, "run", true);
      s.segIndex += 1;
      startSegment(s, t, w);
    }
  }
  const result = new Map<number, TriggerSchedule>();
  for (const s of states) {
    if (!s.removed && s.segStart < horizon)
      closeSegment(s, horizon, s.waiting ? (s.absent ? "absent" : "wait") : (s.segWaiting ? "coast" : "run"));
    if (s.cycles === 0 && (s.waiting || s.segWaiting)) s.firstCycleEnd = horizon;
    result.set(s.o.id, { segments: s.segments, firstCycleEnd: s.firstCycleEnd });
  }
  return result;
}

function schedulesFor(
  scene: VirtualSceneConfig,
  egoSpeedMps: number,
): Map<number, TriggerSchedule> {
  let bySpeed = triggerScheduleCache.get(scene);
  if (!bySpeed) {
    bySpeed = new Map();
    triggerScheduleCache.set(scene, bySpeed);
  }
  let sched = bySpeed.get(egoSpeedMps);
  if (!sched) {
    sched = buildTriggerSchedules(scene, egoSpeedMps);
    bySpeed.set(egoSpeedMps, sched);
  }
  return sched;
}

function schedulePose(
  object: VirtualSceneObjectConfig,
  sched: TriggerSchedule,
  egoSpeedMps: number,
  t: number,
): VirtualSimPose {
  const v = Math.max(0, egoSpeedMps);
  const segs = sched.segments;
  const last = segs[segs.length - 1];
  let seg = last;
  for (const candidate of segs) {
    if (t >= candidate.start && t < candidate.end) {
      seg = candidate;
      break;
    }
  }
  const beyond = t >= last.end;
  if (usesSegmentSchedule(object)) {
    if (seg.kind === "coast") {
      const tt = beyond ? last.end : t;
      const dt = tt - seg.start;
      return {
        id: object.id,
        kind: object.kind,
        x: seg.holdX + seg.holdVX * dt - v * tt,
        y: seg.holdY + seg.holdVY * dt,
        heading: seg.holdH,
        speed: Math.hypot(seg.holdVX, seg.holdVY),
        length: object.length,
        width: object.width,
        alive: true,
        trigger_state: "waiting",
      };
    }
    if (seg.kind === "run") {
      const acts = objectActions(object);
      const a = acts[seg.segIndex];
      const dur = Math.max(1e-3, a.duration_sec);
      const age = beyond ? dur : Math.min(Math.max(0, t - seg.segStartT), dur);
      const pose = advanceAction(
        { x: seg.poseX, y: seg.poseY, heading: seg.poseH, speed: seg.poseSpeed },
        a, dur, age, a.frame === "WORLD" ? 0 : v,
      );
      const ageTotal = (beyond ? seg.end : t) - seg.anchorT;
      const x = a.frame === "WORLD" ? pose.x - v * ageTotal : pose.x;
      return {
        id: object.id,
        kind: object.kind,
        x,
        y: pose.y,
        heading: pose.heading,
        speed: pose.speed,
        length: object.length,
        width: object.width,
        alive: !beyond,
        trigger_state: "running",
      };
    }
  }
  if (seg.kind === "run") {
    const age = beyond ? last.end - seg.start : t - seg.start;
    const shifted = { ...object, x_m: seg.spawnX, y_m: seg.spawnY };
    const pose = virtualObjectPoseInVehicle(shifted, v, age);
    return { ...pose, trigger_state: "running", alive: beyond ? false : pose.alive };
  }
  if (seg.kind === "absent") {
    const trig = circleTriggerDefaults(object.circle_trigger);
    const tt = beyond ? last.end : t;
    let gx = object.x_m - v * tt;
    let gy = object.y_m;
    if (trig.spawn_frame === "TRIGGER_EGO") {
      gx = object.x_m;
      gy = object.y_m;
    }
    // RELATIVE_OBJECT 的幽灵位置在 simulateVirtualScene 里按引用目标补
    return {
      id: object.id,
      kind: object.kind,
      x: gx,
      y: gy,
      heading: object.heading_offset_rad,
      speed: 0,
      length: object.length,
      width: object.width,
      alive: false,
      trigger_state: "waiting",
    };
  }
  // 待命段（含越过 horizon 仍在待命）
  const trig = circleTriggerDefaults(object.circle_trigger);
  const age = Math.max(0, (beyond ? last.end : t) - seg.start);
  const tt = beyond ? last.end : t;
  let wx = seg.waitX;
  let wy = seg.waitY;
  let speed = 0;
  if (trig.wait_mode === "CRUISE") {
    const first = objectActions(object)[0];
    const vWait = usesSpeedOverride(first.motion) && first.has_speed
      ? resolveVirtualSpeed(first, v)
      : resolveVirtualSpeed(object, v);
    const worldFirst = first.frame === "WORLD";
    const ref = worldFirst ? 0 : v;
    const frameX = worldFirst ? v * seg.anchorT : v * tt;
    const h = seg.poseH;
    wx = frameX + seg.spawnX + (vWait - ref) * age * Math.cos(h);
    wy = seg.spawnY + (vWait - ref) * age * Math.sin(h);
    speed = vWait;
  }
  return {
    id: object.id,
    kind: object.kind,
    x: wx - v * tt,
    y: wy,
    heading: seg.poseH,
    speed,
    length: object.length,
    width: object.width,
    alive: true,
    trigger_state: "waiting",
  };
}

// 场景感知的动作轨迹（触发器目标按分段采样），画布轨迹层用。
export function objectPathInScene(
  scene: VirtualSceneConfig,
  object: VirtualSceneObjectConfig,
  egoSpeedMps: number,
  samples = 24,
): Array<{ x: number; y: number }> {
  if (!object.circle_trigger && !usesSegmentSchedule(object)) {
    return virtualObjectPathInVehicle(object, egoSpeedMps, samples);
  }
  const sched = schedulesFor(scene, egoSpeedMps).get(object.id);
  if (!sched) return virtualObjectPathInVehicle(object, egoSpeedMps, samples);
  const end = Math.max(1e-3, sched.firstCycleEnd);
  const points: Array<{ x: number; y: number }> = [];
  for (let i = 0; i <= samples; ++i) {
    const pose = schedulePose(object, sched, egoSpeedMps, (i / samples) * end);
    if (pose.alive) points.push({ x: pose.x, y: pose.y });
  }
  return points;
}

export function simulateVirtualScene(
  scene: VirtualSceneConfig,
  egoSpeedMps: number,
  timeSec: number,
): {
  egoSpeedMps: number;
  timeSec: number;
  objects: VirtualSimPose[];
  triggers: VirtualTriggerView[];
} {
  const age = Math.max(0, timeSec);
  const v = Math.max(0, egoSpeedMps);
  if (!sceneHasTriggers(scene)) {
    return {
      egoSpeedMps: v,
      timeSec: age,
      objects: scene.objects.map((object) =>
        virtualObjectPoseInVehicle(object, egoSpeedMps, age),
      ),
      triggers: [],
    };
  }
  const schedules = schedulesFor(scene, egoSpeedMps);
  const objects = scene.objects.map((object) => {
    const sched = schedules.get(object.id);
    return sched
      ? schedulePose(object, sched, egoSpeedMps, age)
      : virtualObjectPoseInVehicle(object, egoSpeedMps, age);
  });
  const byId = new Map(objects.map((pose) => [pose.id, pose]));
  for (const object of scene.objects) {
    const trig = object.circle_trigger;
    if (!trig || trig.effect !== "SPAWN" || trig.spawn_frame !== "RELATIVE_OBJECT") continue;
    const pose = byId.get(object.id);
    const ref = byId.get(trig.spawn_object_id);
    if (pose && !pose.alive && ref && ref.alive) {
      const refCfg = scene.objects.find((o) => o.id === trig.spawn_object_id);
      const h = refCfg?.heading_offset_rad ?? 0;
      pose.x = ref.x + object.x_m * Math.cos(h) - object.y_m * Math.sin(h);
      pose.y = ref.y + object.x_m * Math.sin(h) + object.y_m * Math.cos(h);
    }
  }
  const triggers: VirtualTriggerView[] = [];
  for (const object of scene.objects) {
    const trig = object.circle_trigger;
    if (!trig || trig.condition !== "CIRCLE") continue;
    const pose = byId.get(object.id);
    let cx = trig.center_x_m - v * age;
    let cy = trig.center_y_m;
    if (trig.follow_object_id !== 0) {
      const targetId =
        trig.follow_object_id === -1 ? object.id : trig.follow_object_id;
      const target = byId.get(targetId);
      if (!target || !target.alive) continue;
      cx = target.x;
      cy = target.y;
    }
    triggers.push({
      id: object.id,
      center_x: cx,
      center_y: cy,
      radius_m: trig.radius_m,
      state:
        pose?.trigger_state === "waiting"
          ? "waiting"
          : !pose?.alive
            ? "done"
            : "running",
    });
  }
  return { egoSpeedMps: v, timeSec: age, objects, triggers };
}

export function virtualObjectPathInVehicle(
  object: VirtualSceneObjectConfig,
  egoSpeedMps: number,
  samples = 24,
): Array<{ x: number; y: number }> {
  const endSec = Math.max(1e-3, objectActionEndSec(object));
  const points: Array<{ x: number; y: number }> = [];
  for (let i = 0; i <= samples; ++i) {
    const pose = virtualObjectPoseInVehicle(
      object,
      egoSpeedMps,
      (i / samples) * endSec,
    );
    points.push({ x: pose.x, y: pose.y });
  }
  return points;
}

export function previewObjectPath(
  object: VirtualSceneObjectConfig,
  egoSpeedMps = 10,
  samples = 12,
): Array<{ x: number; y: number }> {
  return virtualObjectPathInVehicle(object, egoSpeedMps, samples);
}

// ---- P2b 故事板数据（泳道 UI 驱动源，来自预览状态机分段）----

export interface StoryboardClip {
  interrupted?: boolean;
  kind: "run" | "coast" | "wait" | "absent";
  index: number; // run=动作段索引；其余 -1
  start: number;
  end: number;
  trigger?: VirtualSceneCircleTriggerConfig;
  motion?: VirtualMotion;
}
export interface StoryboardRow {
  objectId: number;
  clips: StoryboardClip[];
  spawnT: number | null;
}
export interface StoryboardDep {
  fromObject: number; // 0=自车
  fromKind: "spawn" | "fire" | "segment_done" | "line_done" | "rearm" | "enter";
  fromSeg: number;
  toObject: number;
  toSeg: number;
  at: number;
  label: string;
}
export interface Storyboard {
  rows: StoryboardRow[];
  deps: StoryboardDep[];
  duration: number;
  stop: { t: number; label: string } | null;
}

function expandMergedRunSegment(
  seg: { segIndex: number; start: number; end: number },
  acts: VirtualSceneActionConfig[],
): Array<{ index: number; start: number; end: number }> {
  const merged = seg.segIndex === 0 && acts.length > 1 && acts.every((a) => !a.trigger);
  if (!merged) {
    return [{ index: seg.segIndex, start: seg.start, end: seg.end }];
  }
  const slices: Array<{ index: number; start: number; end: number }> = [];
  let at = seg.start;
  for (let i = 0; i < acts.length; i += 1) {
    if (at >= seg.end - 1e-9) break;
    const end = Math.min(seg.end, at + Math.max(0, acts[i].duration_sec));
    slices.push({ index: i, start: at, end });
    at = end;
  }
  return slices;
}

export function buildStoryboard(
  scene: VirtualSceneConfig,
  egoSpeedMps: number,
): Storyboard {
  const schedules = schedulesFor(scene, egoSpeedMps);
  const rows: StoryboardRow[] = [];
  const deps: StoryboardDep[] = [];
  let duration = 0;
  for (const object of scene.objects) {
    const sched = schedules.get(object.id);
    const acts = objectActions(object);
    const clips: StoryboardClip[] = [];
    let spawnT: number | null = null;
    if (sched) {
      for (const seg of sched.segments) {
        if (seg.end <= seg.start + 1e-9 && seg.kind !== "run") continue;
        const isRun = seg.kind === "run";
        if (!isRun) {
          clips.push({
            kind: seg.kind,
            index: -1,
            start: seg.start,
            end: seg.end,
            trigger: seg.kind === "coast" ? acts[seg.segIndex]?.trigger : object.circle_trigger,
            motion: undefined,
          });
          duration = Math.max(duration, seg.end);
          continue;
        }
        // 显示层展开：无段级触发器时调度器把整条动作线合并为单个 run 区间
        // （中途无状态跳变），但故事板需按动作给条、给事件卡提供起始时刻。
        // 展开严格截断在 seg.end 内，防止晚触发或 repeat 越过视界撑大总时长。
        const slices = expandMergedRunSegment(seg, acts);
        for (const slice of slices) {
          const trigger = slice.index === 0 ? object.circle_trigger : acts[slice.index]?.trigger;
          clips.push({
            kind: "run",
            index: slice.index,
            start: slice.start,
            end: slice.end,
            trigger,
            motion: acts[slice.index]?.motion,
            ...(seg.interrupted ? { interrupted: true } : {}),
          });
          duration = Math.max(duration, slice.end);
          if (slice.index === 0 && object.circle_trigger?.effect === "SPAWN") {
            spawnT = slice.start;
          }
          if (trigger) {
            if (trigger.condition === "AFTER") {
              deps.push({
                fromObject: trigger.after_object_id === 0 ? object.id : trigger.after_object_id,
                fromKind: trigger.after_kind,
                fromSeg: trigger.after_segment,
                toObject: object.id,
                toSeg: slice.index,
                at: slice.start,
                label: `${trigger.after_kind}+${trigger.after_delay_sec}s`,
              });
            } else if (trigger.condition === "CIRCLE") {
              deps.push({
                fromObject: trigger.subject === "EGO" ? 0 : trigger.subject_object_id,
                fromKind: "enter",
                fromSeg: -1,
                toObject: object.id,
                toSeg: slice.index,
                at: slice.start,
                label: `⊙R${trigger.radius_m}`,
              });
            }
          }
        }
      }
    } else {
      let begin = 0;
      acts.forEach((action, index) => {
        const start = begin;
        begin += Math.max(0, action.duration_sec);
        clips.push({ kind: "run", index, start, end: begin, motion: action.motion, trigger: index === 0 ? object.circle_trigger : action.trigger });
        duration = Math.max(duration, begin);
      });
    }
    rows.push({ objectId: object.id, clips, spawnT });
    for (let ci = 0; ci < clips.length; ci++) {
      const c = clips[ci];
      if (c.kind !== "coast") continue;
      const next = clips.slice(ci + 1).find((x) => x.kind === "run");
      const prev = clips.slice(0, ci).reverse().find((x) => x.kind === "run");
      if (next && prev) {
        deps.push({ fromObject: object.id, fromKind: "segment_done", fromSeg: prev.index, toObject: object.id, toSeg: next.index, at: next.start, label: "" });
      }
    }
  }
  const stopT = stopTimeSec(scene, egoSpeedMps);
  const stop = stopT != null && scene.stop
    ? { t: stopT, label: scene.stop.kind === "time" ? `t ≥ ${scene.stop.at_sec}s` : `after(#${scene.stop.after_object_id || scene.objects[0]?.id} ${scene.stop.after_kind}, ${scene.stop.after_delay_sec}s)` }
    : null;
  return { rows, deps, duration, stop };
}

export const SCENE_PLAYBACK_TAIL_SEC = 2;

export function stopTimeSec(scene: VirtualSceneConfig, egoSpeedMps: number): number | null {
  if (!scene.stop) return null;
  if (scene.stop.kind === "time") return Math.max(0, scene.stop.at_sec);
  const schedules = schedulesFor(scene, egoSpeedMps);
  const src = scene.stop.after_object_id === 0 ? scene.objects[0]?.id : scene.stop.after_object_id;
  const srcObj = src != null ? scene.objects.find((o) => o.id === src) : undefined;
  const sched = src != null ? schedules.get(src) : undefined;
  const acts = srcObj ? objectActions(srcObj) : [];
  const runs = (sched?.segments ?? [])
    .filter((x) => x.kind === "run" && !(x.interrupted && scene.stop?.after_kind === "segment_done"))
    .flatMap((seg) => expandMergedRunSegment(seg, acts));
  if (!runs.length) return null;
  // 下一段若一直未触发，上一段的结束时刻不能算作整条动作线完成。
  if (scene.stop.after_kind === "line_done" && runs[runs.length - 1].index !== acts.length - 1) return null;
  const base = scene.stop.after_kind === "line_done"
    ? runs[runs.length - 1].end
    : scene.stop.after_kind === "spawn"
      ? runs[0].start
      : runs[0].end;
  return base + Math.max(0, scene.stop.after_delay_sec);
}

export function sceneDurationSec(
  scene: VirtualSceneConfig | undefined,
  egoSpeedMps = 10,
): number {
  if (scene == null || scene.objects.length === 0) {
    return SCENE_PLAYBACK_TAIL_SEC;
  }
  if (sceneHasTriggers(scene)) {
    const schedules = schedulesFor(scene, egoSpeedMps);
    const latest = Math.max(
      0,
      ...scene.objects.map(
        (object) => schedules.get(object.id)?.firstCycleEnd ?? objectActionEndSec(object),
      ),
    );
    const stop = stopTimeSec(scene, egoSpeedMps);
    return (stop != null ? Math.min(latest, stop) : latest) + SCENE_PLAYBACK_TAIL_SEC;
  }
  const latestActionEnd = Math.max(
    0,
    ...scene.objects.map((object) => objectActionEndSec(object)),
  );
  return latestActionEnd + SCENE_PLAYBACK_TAIL_SEC;
}

/** Reindex all explicit segment dependencies when a role's events move or disappear. */
export function remapSceneEvents(scene:VirtualSceneConfig,objectId:number,order:number[]):VirtualSceneConfig{
 const source=scene.objects.find(o=>o.id===objectId);if(!source)throw new Error('目标不存在');
 const actions=objectActions(source);if(!order.length||new Set(order).size!==order.length||order.some(i=>!Number.isInteger(i)||i<0||i>=actions.length))throw new Error('事件顺序无效');
 if(extendedTrigger(actions[order[0]].trigger))throw new Error('首段不能使用段级相对条件或提前打断，请先将条件移至目标启动条件或移除后再调整顺序。');
 const mapping=new Map(order.map((old,i)=>[old,i]));
 const trigger=(t:VirtualSceneCircleTriggerConfig|undefined,owner:number,index?:number)=>{
   if(!t||t.condition!=='AFTER'||t.after_kind!=='segment_done'||(t.after_object_id||owner)!==objectId)return t;
   const next=mapping.get(t.after_segment);if(next==null)throw new Error('该事件仍被依赖，请先修改后续事件的启动条件。');
   if(owner===objectId&&index!=null&&next>=index)throw new Error('重排会让事件等待自身或后续事件，请先修改启动条件。');
   return {...t,after_segment:next};
 };
 return {...scene,objects:scene.objects.map(o=>{
   const list=o.id===objectId?order.map(i=>actions[i]):objectActions(o);
   return {...withActions(o,list.map((a,i)=>({...a,trigger:trigger(a.trigger,o.id,i)}))),circle_trigger:trigger(o.circle_trigger,o.id)};
 })};
}
export function deriveNeighborControl(scene:VirtualSceneConfig,id:number):VirtualSceneConfig{
 const count=scene.objects.flatMap(objectActions).filter(a=>a.motion==='CUT_IN').length;
 if(count!==1)throw new Error('当前仅支持含一个切入事件的对照派生；请先确认切入对象。');
 if(scene.objects.flatMap(objectActions).some(a=>a.motion==='CUT_OUT'||a.motion==='MOVE_TO'))throw new Error('含其他横向移动，不能自动保证对照一致性。');
 const copy=JSON.parse(JSON.stringify(scene)) as VirtualSceneConfig;
 return {...copy,id,name:scene.name+'_neighbor_control',objects:copy.objects.map(o=>withActions(o,objectActions(o).map(a=>a.motion==='CUT_IN'?{...a,name:(a.name||'切入')+'（邻道保持对照）',motion:'CONSTANT_VELOCITY' as VirtualMotion}:a)))};
}
