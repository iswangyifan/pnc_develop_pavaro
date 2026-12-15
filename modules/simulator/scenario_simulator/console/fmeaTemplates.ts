import {
  actionDefaults,
  circleTriggerDefaults,
  nextVirtualSceneId,
  objectDefaults,
  parseVirtualSceneLibraryPbTxt,
  virtualSceneToPbTxt,
  type VirtualSceneActionConfig,
  type VirtualSceneConfig,
  type VirtualSceneObjectConfig,
} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import type { Environment } from './CaseExecution';

export type FmeaTemplateId =
  | 'platoon_follow'
  | 'adjacent_cut_in'
  | 'lead_hard_brake'
  | 'workzone_borrow'
  | 'workzone_narrow_corridor'
  | 'trailer_side_interaction'
  | 'lead_cut_out'
  | 'static_obstacle'
  | 'pedestrian_crossing'
  | 'ramp_merge'
  | 'multi_vehicle_interaction'
  | 'platoon_lead_lane_change'
  | 'platoon_lane_change_merge';

export type TemplateParamValue = number | boolean | string;
export type TemplateParams = Record<string, TemplateParamValue>;

export interface TemplateParameterDefinition {
  key: string;
  label: string;
  kind: 'number' | 'boolean' | 'select';
  defaultValue: TemplateParamValue;
  unit?: 'km/h' | 'm' | 's' | 'm/s' | 'm/s²' | '°' | '个';
  min?: number;
  max?: number;
  step?: number;
  options?: { value: string; label: string }[];
  advanced?: boolean;
}

export interface FmeaTemplateDefinition {
  id: FmeaTemplateId;
  name: string;
  category: string;
  fmeaTag: string;
  description: string;
  parameters: TemplateParameterDefinition[];
}

export interface BuildTemplateOptions {
  existingScenes?: Array<{ id?: number }>;
  reservedSceneIds?: number[];
  sceneId?: number;
  replaceSceneId?: number;
  name?: string;
}

export interface TemplateBuildResult {
  scene: VirtualSceneConfig;
  environmentPatch: Partial<Environment>;
  summary: string;
}

const numberParam = (
  key: string,
  label: string,
  defaultValue: number,
  min: number,
  max: number,
  unit?: TemplateParameterDefinition['unit'],
  step = 0.1,
  advanced = false,
): TemplateParameterDefinition => ({ key, label, kind: 'number', defaultValue, min, max, unit, step, advanced });
const boolParam = (key: string, label: string, defaultValue: boolean, advanced = false): TemplateParameterDefinition =>
  ({ key, label, kind: 'boolean', defaultValue, advanced });
const selectParam = (key: string, label: string, defaultValue: string, options: { value: string; label: string }[], advanced = false): TemplateParameterDefinition =>
  ({ key, label, kind: 'select', defaultValue, options, advanced });

const egoSpeed = (defaultValue = 60) => numberParam('ego_speed_kph', '自车初始速度', defaultValue, 0, 100, 'km/h', 1);
const duration = (defaultValue = 20) => numberParam('duration_sec', '运行时长', defaultValue, 5, 600, 's', 1, true);
const laneCount = numberParam('lane_count', '同向车道数', 3, 1, 6, undefined, 1, true);
const laneWidth = numberParam('lane_width_m', '车道宽度', 3.75, 2.5, 5, 'm', 0.05, true);
const egoLane = numberParam('ego_lane', '自车起始车道（右起）', 2, 1, 6, undefined, 1, true);
const direction = selectParam('direction', '变道方向', 'left', [
  { value: 'left', label: '左侧邻车道' },
  { value: 'right', label: '右侧邻车道' },
]);
const leadEnabled = boolParam('lead_enabled', '启用编队领航车', true);
const leadGap = (defaultValue = 100) => numberParam('lead_gap_m', '领航车初始距离', defaultValue, 8, 200, 'm', 1);
const leadSpeed = (defaultValue = 60) => numberParam('lead_speed_kph', '领航车速度', defaultValue, 0, 100, 'km/h', 1);
const platoonSpeed = (defaultValue = 60) => numberParam('platoon_speed_kph', '编队目标速度', defaultValue, 0, 100, 'km/h', 1, true);

const FMEA_TEMPLATE_DEFINITIONS: FmeaTemplateDefinition[] = [
  {
    id: 'platoon_follow', name: '编队跟车', category: 'fmea_platoon',
    fmeaTag: 'S01/S02',
    description: '直道自车与领航车，支持定时降速和恢复。',
    parameters: [
      egoSpeed(), leadGap(), leadSpeed(), { ...platoonSpeed(), advanced: false },
      boolParam('lead_speed_change_enabled', '启用领航定时调速', false),
      numberParam('lead_slow_at_sec', '领航降速时刻', 5, 0.5, 590, 's', 0.5),
      numberParam('lead_slow_speed_kph', '领航降速目标', 30, 0, 100, 'km/h', 1),
      boolParam('lead_recovery_enabled', '定时恢复领航速度', true),
      numberParam('lead_recovery_at_sec', '领航恢复时刻', 10, 1, 595, 's', 0.5),
      laneCount, laneWidth, egoLane, duration(),
    ],
  },
  {
    id: 'adjacent_cut_in', name: '邻车切入', category: 'fmea_cut_in',
    fmeaTag: 'S03',
    description: '邻道车切入、保持或向外驶离，可叠加编队领航。',
    parameters: [
      selectParam('behavior_mode', '动作模式', 'cut_in', [
        { value: 'cut_in', label: '切入自车道' },
        { value: 'keep_lane', label: '邻道保持对照' },
        { value: 'drift_away', label: '邻道向外驶离' },
      ]),
      egoSpeed(), leadEnabled, leadGap(), leadSpeed(),
      numberParam('target_distance_m', '目标车初始距离', 45, 10, 300, 'm', 1),
      numberParam('target_speed_kph', '目标车速度', 50, 0, 100, 'km/h', 1),
      numberParam('cut_in_start_sec', '切入开始时间', 5, 0.5, 590, 's', 0.1),
      numberParam('cut_in_duration_sec', '切入持续时间', 3.4, 0.2, 30, 's', 0.1),
      numberParam('post_cut_in_speed_kph', '切入后目标速度', 60, 0, 100, 'km/h', 1),
      direction, platoonSpeed(),
      numberParam('initial_lateral_offset_m', '目标横向偏移绝对值（0=邻道中心）', 0, 0, 7.5, 'm', 0.05, true),
      laneCount, laneWidth, egoLane, duration(),
    ],
  },
  {
    id: 'lead_hard_brake', name: '前车急减速', category: 'fmea_brake',
    fmeaTag: 'S02',
    description: '同车道前车按指定减速度制动至目标速度。',
    parameters: [
      egoSpeed(), boolParam('lead_enabled', '叠加编队领航车', false), leadGap(150), leadSpeed(),
      numberParam('target_distance_m', '前车初始距离', 60, 10, 300, 'm', 1),
      numberParam('target_speed_kph', '前车初始速度', 60, 0, 100, 'km/h', 1),
      numberParam('brake_start_sec', '制动开始时间', 5, 0.5, 590, 's', 0.1),
      numberParam('brake_duration_sec', '制动阶段时长', 5, 0.2, 60, 's', 0.1),
      numberParam('deceleration_mps2', '制动减速度', 4, 0.1, 12, 'm/s²', 0.1),
      numberParam('brake_target_speed_kph', '制动目标速度', 0, 0, 100, 'km/h', 1),
      platoonSpeed(), laneCount, laneWidth, egoLane, duration(),
    ],
  },
  {
    id: 'workzone_borrow', name: '施工占道借道', category: 'fmea_workzone_borrow',
    fmeaTag: 'S06/S08',
    description: '直道锥桶占道，支持左/右借道、双侧封堵与邻道车。',
    parameters: [
      numberParam('ego_speed_kph', '自车初始速度', 40, 10, 80, 'km/h', 1),
      selectParam('passable_side', '可通行侧别', 'left_open', [
        { value: 'left_open', label: '左侧可借道绕行' },
        { value: 'right_open', label: '右侧可借道绕行' },
        { value: 'both_blocked', label: '两侧均封堵停车' },
      ]),
      numberParam('workzone_distance_m', '占道起始距离', 60, 20, 250, 'm', 1),
      numberParam('cone_count', '每排锥桶数量', 3, 3, 8, '个', 1),
      numberParam('cone_spacing_m', '锥桶纵向间距', 6, 2, 20, 'm', 0.5),
      selectParam('neighbor_vehicle_count', '邻道同向车数量', '1', [
        { value: '0', label: '0 辆' }, { value: '1', label: '1 辆（40 m）' }, { value: '2', label: '2 辆（40 / 80 m）' },
      ]),
      numberParam('neighbor_speed_kph', '邻道车速度', 40, 0, 100, 'km/h', 1),
      leadEnabled, leadGap(), leadSpeed(40),
      platoonSpeed(40), laneCount, laneWidth, egoLane, duration(25),
    ],
  },
  {
    id: 'workzone_narrow_corridor', name: '施工收窄通道', category: 'fmea_workzone_corridor',
    fmeaTag: 'S07',
    description: '左右锥桶围挡逐渐收窄，支持 3.4 / 3.0 / 2.8 m 净宽。',
    parameters: [
      numberParam('ego_speed_kph', '自车初始速度', 20, 5, 60, 'km/h', 1),
      numberParam('corridor_start_m', '通道起始距离', 50, 20, 250, 'm', 1),
      numberParam('min_clear_width_m', '最小通行净宽', 3.0, 2.2, 4.0, 'm', 0.1),
      numberParam('cones_per_side', '每侧锥桶数量', 4, 3, 6, '个', 1),
      numberParam('cone_spacing_m', '锥桶纵向间距', 8, 3, 20, 'm', 0.5),
      boolParam('front_vehicle_enabled', '启用通道出口前车', true),
      numberParam('front_vehicle_speed_kph', '出口前车速度', 25, 0, 100, 'km/h', 1),
      boolParam('lead_enabled', '启用编队领航车', false),
      laneCount, laneWidth, egoLane, duration(25),
    ],
  },
  {
    id: 'trailer_side_interaction', name: '邻车侧向贴近/驶离', category: 'fmea_side_interaction',
    fmeaTag: 'S10',
    description: '满载带挂自车与邻道车辆贴近并行或小角度驶离。',
    parameters: [
      numberParam('ego_speed_kph', '自车初始速度', 60, 10, 100, 'km/h', 1),
      selectParam('interaction_mode', '侧向交互模式', 'slow_drift_away', [
        { value: 'slow_drift_away', label: '侧后方缓慢向外驶离' },
        { value: 'close_parallel', label: '邻道贴近并行' },
      ]),
      direction,
      numberParam('target_longitudinal_m', '目标初始纵向位置', -4, -25, 30, 'm', 0.5),
      numberParam('target_lateral_m', '目标横向距离绝对值', 3.6, 2.8, 6.0, 'm', 0.05),
      numberParam('target_speed_kph', '目标车速度', 55, 0, 100, 'km/h', 1),
      numberParam('drift_angle_deg', '向外驶离偏角', 4, 1, 10, '°', 0.5),
      selectParam('target_vehicle_type', '目标车辆类型', 'truck', [
        { value: 'truck', label: '大型货运挂车' }, { value: 'car', label: '小汽车' },
      ]),
      leadEnabled, leadGap(), leadSpeed(),
      platoonSpeed(), laneCount, laneWidth, egoLane, duration(),
    ],
  },
  {
    id: 'lead_cut_out', name: '前车切出', category: 'fmea_cut_out',
    fmeaTag: '扩展',
    description: '同车道前车变道切出，可在切出后生成静止车。',
    parameters: [
      egoSpeed(),
      numberParam('target_distance_m', '前车初始距离', 60, 10, 300, 'm', 1),
      numberParam('target_speed_kph', '前车速度', 60, 0, 100, 'km/h', 1),
      numberParam('cut_out_start_sec', '切出开始时间', 5, 0.5, 590, 's', 0.1),
      numberParam('cut_out_duration_sec', '切出持续时间', 3, 0.2, 30, 's', 0.1),
      direction,
      boolParam('reveal_static_enabled', '切出后露出前方静止车', false),
      numberParam('static_distance_m', '静止车初始距离', 140, 20, 500, 'm', 1),
      laneCount, laneWidth, egoLane, duration(),
    ],
  },
  {
    id: 'static_obstacle', name: '静止障碍物', category: 'fmea_static',
    fmeaTag: '通用',
    description: '同车道或局部侵占车道的静止车辆/障碍物。',
    parameters: [
      egoSpeed(), numberParam('obstacle_distance_m', '障碍物初始距离', 80, 10, 500, 'm', 1),
      numberParam('lateral_offset_m', '横向偏移', 0, -2, 2, 'm', 0.05),
      selectParam('obstacle_type', '障碍物类型', 'vehicle', [
        { value: 'vehicle', label: '静止车辆' },
        { value: 'barrier', label: '水马/隔离物' },
        { value: 'general_static', label: '通用静态障碍' },
      ]),
      numberParam('obstacle_length_m', '障碍物长度', 4.5, 0.2, 20, 'm', 0.1, true),
      numberParam('obstacle_width_m', '障碍物宽度', 1.8, 0.2, 4, 'm', 0.1, true),
      numberParam('obstacle_height_m', '障碍物高度', 1.5, 0.1, 5, 'm', 0.1, true),
      laneCount, laneWidth, egoLane, duration(),
    ],
  },
  {
    id: 'pedestrian_crossing', name: '行人横穿', category: 'fmea_pedestrian',
    fmeaTag: '扩展',
    description: '行人实体从路侧定时横穿自车车道。',
    parameters: [
      egoSpeed(40), numberParam('pedestrian_distance_m', '行人初始纵向距离', 80, 10, 300, 'm', 1),
      selectParam('start_side', '横穿起始侧', 'left', [
        { value: 'left', label: '从左侧进入' },
        { value: 'right', label: '从右侧进入' },
      ]),
      numberParam('crossing_start_sec', '横穿触发时间', 5, 0.5, 590, 's', 0.1),
      numberParam('crossing_duration_sec', '横穿持续时间', 2.5, 0.2, 30, 's', 0.1),
      laneCount, laneWidth, egoLane, duration(),
    ],
  },
  {
    id: 'ramp_merge', name: '匝道汇入', category: 'fmea_ramp',
    fmeaTag: 'S17',
    description: '固定 OSM 匝道，汇入车从匝道等待点进入主路。',
    parameters: [
      egoSpeed(30),
      numberParam('merge_initial_distance_m', '汇入车初始纵向距离', 450, 0, 600, 'm', 1),
      numberParam('merge_initial_speed_kph', '汇入车初始速度', 0, 0, 100, 'km/h', 1),
      numberParam('merge_start_sec', '汇入开始时间', 54, 0.5, 590, 's', 0.5),
      numberParam('merge_duration_sec', '汇入持续时间', 18, 0.5, 60, 's', 0.5),
      numberParam('merge_speed_kph', '汇入阶段速度', 30, 0, 100, 'km/h', 1),
      duration(90),
    ],
  },
  {
    id: 'multi_vehicle_interaction', name: '多车交互', category: 'fmea_multi',
    fmeaTag: '扩展',
    description: '同车道慢车与邻道切入车组合刺激。',
    parameters: [
      egoSpeed(),
      numberParam('front_distance_m', '前方慢车距离', 90, 10, 300, 'm', 1),
      numberParam('front_speed_kph', '前方慢车速度', 40, 0, 100, 'km/h', 1),
      numberParam('neighbor_distance_m', '邻车初始距离', 45, 10, 300, 'm', 1),
      numberParam('neighbor_speed_kph', '邻车初始速度', 50, 0, 100, 'km/h', 1),
      numberParam('cut_in_start_sec', '邻车切入开始时间', 5, 0.5, 590, 's', 0.1),
      numberParam('cut_in_duration_sec', '邻车切入持续时间', 3.4, 0.2, 30, 's', 0.1),
      numberParam('post_cut_in_speed_kph', '邻车切入后速度', 60, 0, 100, 'km/h', 1),
      direction, laneCount, laneWidth, egoLane, duration(),
    ],
  },
  {
    id: 'platoon_lead_lane_change', name: '编队领航换道与间隙变化', category: 'fmea_platoon_lane_change',
    fmeaTag: 'S04',
    description: '覆盖 PLNTC-08-013-01/013-02/014-01/015-01：领航换道、间隙开合与中途折返。',
    parameters: [
      egoSpeed(70),
      selectParam('gap_scenario', '目标车道间隙模式', 'sufficient', [
        { value: 'sufficient', label: '空间充足 · 45 / −35 m' },
        { value: 'insufficient_then_open', label: '不足后恢复 · 30 / −12 m' },
        { value: 'rear_closing', label: '后车接近 · +6 m/s' },
        { value: 'cancel_and_recover', label: '变道取消折返后恢复' },
      ]),
      direction, leadGap(100), leadSpeed(70),
      numberParam('lane_change_at_sec', '领航换道时刻', 5, 0.5, 590, 's', 0.1),
      platoonSpeed(70), laneCount, laneWidth, egoLane, duration(25),
    ],
  },
  {
    id: 'platoon_lane_change_merge', name: '领航换道叠加侧后车汇入', category: 'fmea_platoon_lane_merge',
    fmeaTag: 'S05',
    description: '覆盖 PLNTC-08-009-01：领航换道同时，侧后方车辆加速汇入自车车道。',
    parameters: [
      egoSpeed(70), leadGap(100), leadSpeed(70), direction,
      numberParam('lane_change_at_sec', '领航换道时刻', 4, 0.5, 590, 's', 0.1),
      numberParam('merge_initial_longitudinal_m', '汇入车初始纵向位置', -18, -50, 20, 'm', 0.5),
      numberParam('merge_initial_lateral_m', '汇入车初始横向偏移绝对值', 3.5, 0, 7.5, 'm', 0.05),
      numberParam('merge_relative_speed_mps', '汇入车相对自车速度', 4, -10, 15, 'm/s', 0.5),
      numberParam('merge_start_sec', '侧后车汇入开始时间', 4, 0.5, 590, 's', 0.1),
      platoonSpeed(70), laneCount, laneWidth, egoLane, duration(22),
    ],
  },
];

const FMEA_TEMPLATE_PRIORITY: FmeaTemplateId[] = [
  'platoon_lead_lane_change', 'platoon_lane_change_merge', 'adjacent_cut_in', 'lead_hard_brake',
  'workzone_borrow', 'workzone_narrow_corridor', 'trailer_side_interaction', 'platoon_follow',
  'ramp_merge', 'lead_cut_out', 'static_obstacle', 'pedestrian_crossing', 'multi_vehicle_interaction',
];

export const FMEA_TEMPLATES: FmeaTemplateDefinition[] = [...FMEA_TEMPLATE_DEFINITIONS]
  .sort((a, b) => FMEA_TEMPLATE_PRIORITY.indexOf(a.id) - FMEA_TEMPLATE_PRIORITY.indexOf(b.id));

export function getFmeaTemplate(templateId: string): FmeaTemplateDefinition {
  const template = FMEA_TEMPLATES.find(item => item.id === templateId);
  if (!template) throw new Error(`未知 FMEA 模板：${templateId}`);
  return template;
}

export function defaultTemplateParams(templateId: FmeaTemplateId): TemplateParams {
  return Object.fromEntries(getFmeaTemplate(templateId).parameters.map(param => [param.key, param.defaultValue]));
}

function normalizedParams(template: FmeaTemplateDefinition, params: Partial<TemplateParams>): TemplateParams {
  const merged = { ...defaultTemplateParams(template.id), ...params };
  const known = new Set(template.parameters.map(param => param.key));
  for (const key of Object.keys(params)) {
    if (!known.has(key)) throw new Error(`模板 ${template.name} 不支持参数 ${key}`);
  }
  return merged;
}

const n = (params: TemplateParams, key: string) => Number(params[key]);
const b = (params: TemplateParams, key: string) => Boolean(params[key]);
const s = (params: TemplateParams, key: string) => String(params[key]);
const kph = (value: number) => value / 3.6;

export function validateTemplateParams(templateId: FmeaTemplateId, input: Partial<TemplateParams> = {}): string[] {
  let params: TemplateParams;
  let template: FmeaTemplateDefinition;
  try {
    template = getFmeaTemplate(templateId);
    params = normalizedParams(template, input);
  } catch (error) {
    return [error instanceof Error ? error.message : '模板参数无效'];
  }
  const errors: string[] = [];
  for (const param of template.parameters) {
    const value = params[param.key];
    if (param.kind === 'number') {
      if (typeof value !== 'number' || !Number.isFinite(value)) errors.push(`${param.label}必须是有限数值`);
      else if (value < param.min! || value > param.max!) errors.push(`${param.label}应在 ${param.min}–${param.max} ${param.unit ?? ''}`.trim());
    } else if (param.kind === 'boolean' && typeof value !== 'boolean') {
      errors.push(`${param.label}必须是开关值`);
    } else if (param.kind === 'select' && !param.options!.some(option => option.value === value)) {
      errors.push(`${param.label}不是支持的选项`);
    }
  }
  if (errors.length) return errors;
  const end = (start: string, span: string) => n(params, start) + n(params, span);
  if (templateId !== 'ramp_merge') {
    if (!Number.isInteger(n(params, 'lane_count')) || !Number.isInteger(n(params, 'ego_lane'))) errors.push('车道数和自车起始车道必须是整数');
    if (n(params, 'ego_lane') > n(params, 'lane_count')) errors.push('自车起始车道超出道路范围');
    if (s(params, 'direction') === 'left' && n(params, 'ego_lane') >= n(params, 'lane_count')) errors.push('自车左侧没有可用邻车道');
    if (s(params, 'direction') === 'right' && n(params, 'ego_lane') <= 1) errors.push('自车右侧没有可用邻车道');
  }
  switch (templateId) {
    case 'platoon_follow':
      if (b(params, 'lead_speed_change_enabled') && n(params, 'lead_slow_at_sec') >= n(params, 'duration_sec') - 0.5) errors.push('领航降速时刻必须早于运行结束前 0.5 s');
      if (b(params, 'lead_speed_change_enabled') && b(params, 'lead_recovery_enabled') && n(params, 'lead_recovery_at_sec') < n(params, 'lead_slow_at_sec') + 0.5) errors.push('领航恢复必须比降速晚至少 0.5 s');
      if (b(params, 'lead_speed_change_enabled') && b(params, 'lead_recovery_enabled') && n(params, 'lead_recovery_at_sec') >= n(params, 'duration_sec') - 0.5) errors.push('领航恢复时刻必须早于运行结束前 0.5 s');
      break;
    case 'adjacent_cut_in':
    case 'multi_vehicle_interaction': {
      const start = templateId === 'adjacent_cut_in' ? 'cut_in_start_sec' : 'cut_in_start_sec';
      if (end(start, 'cut_in_duration_sec') > n(params, 'duration_sec') - 0.5) errors.push('切入事件必须给运行结束预留至少 0.5 s');
      if (templateId === 'adjacent_cut_in') {
        const configured = n(params, 'initial_lateral_offset_m');
        const offset = configured === 0 ? n(params, 'lane_width_m') : configured;
        if (offset < n(params, 'lane_width_m') * 0.5 || offset > n(params, 'lane_width_m') * 1.5) errors.push('目标初始横向偏移必须位于所选邻车道内；填 0 自动使用邻道中心');
      }
      break;
    }
    case 'lead_hard_brake':
      if (end('brake_start_sec', 'brake_duration_sec') > n(params, 'duration_sec') - 0.5) errors.push('制动事件必须给运行结束预留至少 0.5 s');
      if (n(params, 'brake_target_speed_kph') > n(params, 'target_speed_kph')) errors.push('制动目标速度不能高于前车初速');
      if (b(params, 'lead_enabled') && Math.abs(n(params, 'lead_gap_m') - n(params, 'target_distance_m')) < 12) errors.push('领航车与前车初始距离过近，请至少间隔 12 m');
      break;
    case 'workzone_borrow': {
      if (!Number.isInteger(n(params, 'cone_count'))) errors.push('每排锥桶数量必须是整数');
      const side = s(params, 'passable_side');
      const neighborCount = Number(s(params, 'neighbor_vehicle_count'));
      if (side === 'both_blocked' && (n(params, 'ego_lane') <= 1 || n(params, 'ego_lane') >= n(params, 'lane_count'))) {
        errors.push('两侧封堵需要自车左右均有邻车道');
      }
      const neighborSide = side === 'right_open' ? 'right' : 'left';
      if (neighborCount > 0 && neighborSide === 'left' && n(params, 'ego_lane') >= n(params, 'lane_count')) errors.push('自车左侧没有可放置邻道车的车道');
      if (neighborCount > 0 && neighborSide === 'right' && n(params, 'ego_lane') <= 1) errors.push('自车右侧没有可放置邻道车的车道');
      break;
    }
    case 'workzone_narrow_corridor': {
      if (!Number.isInteger(n(params, 'cones_per_side'))) errors.push('每侧锥桶数量必须是整数');
      const symmetricRoadHalfWidth = (Math.min(n(params, 'ego_lane'), n(params, 'lane_count') - n(params, 'ego_lane') + 1) - 0.5) * n(params, 'lane_width_m');
      if (n(params, 'min_clear_width_m') / 2 + 0.3 > symmetricRoadHalfWidth) errors.push('最小净宽所需锥桶中心超出道路范围，请调整车道或净宽');
      break;
    }
    case 'trailer_side_interaction': {
      const side = s(params, 'direction') === 'left' ? 1 : -1;
      const targetLane = n(params, 'ego_lane') + side * n(params, 'target_lateral_m') / n(params, 'lane_width_m');
      if (targetLane < 0.5 || targetLane > n(params, 'lane_count') + 0.5) errors.push('目标车初始中心超出道路范围，请减小横向距离或调整车道');
      break;
    }
    case 'lead_cut_out':
      if (end('cut_out_start_sec', 'cut_out_duration_sec') >= n(params, 'duration_sec')) errors.push('切出结束及静止车生成必须早于运行结束');
      if (b(params, 'reveal_static_enabled') && n(params, 'static_distance_m') < n(params, 'target_distance_m') + 15) errors.push('静止车必须位于切出前车前方至少 15 m');
      break;
    case 'static_obstacle':
      if (Math.abs(n(params, 'lateral_offset_m')) + n(params, 'obstacle_width_m') / 2 > n(params, 'lane_width_m') / 2) errors.push('障碍物包围框超出自车车道，请减小横向偏移或宽度');
      break;
    case 'pedestrian_crossing':
      if (end('crossing_start_sec', 'crossing_duration_sec') > n(params, 'duration_sec')) errors.push('行人横穿动作超出运行时长');
      break;
    case 'platoon_lead_lane_change':
      if (n(params, 'lane_change_at_sec') > n(params, 'duration_sec') - 0.5) errors.push('领航换道时刻必须早于运行结束前 0.5 s');
      if (s(params, 'gap_scenario') === 'cancel_and_recover' && n(params, 'lane_change_at_sec') + 6 > n(params, 'duration_sec') - 0.5) errors.push('取消折返并恢复需要至少 6.5 s 的后续运行窗口');
      if (s(params, 'gap_scenario') === 'insufficient_then_open' && n(params, 'lane_change_at_sec') + 3 > n(params, 'duration_sec') - 0.5) errors.push('间隙恢复需要至少 3.5 s 的后续运行窗口');
      break;
    case 'platoon_lane_change_merge': {
      if (n(params, 'lane_change_at_sec') > n(params, 'duration_sec') - 0.5) errors.push('领航换道时刻必须早于运行结束前 0.5 s');
      if (n(params, 'merge_start_sec') + 3.5 > n(params, 'duration_sec') - 0.5) errors.push('侧后车汇入必须给运行结束预留至少 0.5 s');
      if (kph(n(params, 'ego_speed_kph')) + n(params, 'merge_relative_speed_mps') < 0) errors.push('汇入车绝对速度不能为负');
      const lane = n(params, 'ego_lane') + (s(params, 'direction') === 'left' ? 1 : -1) * n(params, 'merge_initial_lateral_m') / n(params, 'lane_width_m');
      if (lane < 0.5 || lane > n(params, 'lane_count') + 0.5) errors.push('汇入车初始中心超出道路范围');
      break;
    }
    case 'ramp_merge': {
      if (end('merge_start_sec', 'merge_duration_sec') > n(params, 'duration_sec') - 0.5) errors.push('汇入事件必须给运行结束预留至少 0.5 s');
      const mergeStartWorldX = 50 + n(params, 'merge_initial_distance_m') + kph(n(params, 'merge_initial_speed_kph')) * n(params, 'merge_start_sec');
      const mergeEndWorldX = mergeStartWorldX + kph(n(params, 'merge_speed_kph')) * n(params, 'merge_duration_sec');
      if (mergeStartWorldX < 480 || mergeStartWorldX > 500) errors.push('汇入开始时目标须位于 OSM 匝道 x=480–500 m 的直线路段，请联调初始距离、初速和开始时间');
      if (mergeEndWorldX < 630 || mergeEndWorldX > 670) errors.push('汇入结束点须位于 OSM 主路 x=630–670 m，请联调汇入速度与持续时间');
      break;
    }
  }
  return errors;
}

function cruise(name: string, speedKph: number, durationSec: number, frame: 'VEHICLE' | 'WORLD' = 'VEHICLE'): VirtualSceneActionConfig {
  return actionDefaults({ name, motion: 'CRUISE', frame, duration_sec: durationSec, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: kph(speedKph) });
}

function staticAction(name: string, durationSec: number): VirtualSceneActionConfig {
  return actionDefaults({ name, motion: 'STATIC_WORLD', frame: 'WORLD', duration_sec: durationSec });
}

function accelerate(name: string, targetKph: number, durationSec: number, afterObjectId: number, afterSegment: number): VirtualSceneActionConfig {
  return actionDefaults({
    name, motion: 'ACCELERATE', frame: 'VEHICLE', duration_sec: durationSec,
    accel_mps2: 1, has_target_speed: true, target_speed_mps: kph(targetKph),
    trigger: circleTriggerDefaults({ condition: 'AFTER', after_object_id: afterObjectId, after_kind: 'segment_done', after_segment: afterSegment }),
  });
}

function speedAfterCutIn(targetKph: number, initialKph: number, durationSec: number, afterObjectId: number): VirtualSceneActionConfig {
  if (targetKph >= initialKph) return accelerate('加速稳定', targetKph, durationSec, afterObjectId, 1);
  return actionDefaults({
    name: '减速稳定', motion: 'BRAKE', frame: 'VEHICLE', duration_sec: durationSec,
    decelerate_mps2: 1, has_target_speed: true, target_speed_mps: kph(targetKph),
    trigger: circleTriggerDefaults({ condition: 'AFTER', after_object_id: afterObjectId, after_kind: 'segment_done', after_segment: 1 }),
  });
}

function vehicle(id: number, x: number, y: number, actions: VirtualSceneActionConfig[], lifetimeSec: number, shape: Partial<VirtualSceneObjectConfig> = {}): VirtualSceneObjectConfig {
  return objectDefaults({
    id, kind: 'PREDICTION', type: 1, sub_type: 1, length: 4.5, width: 1.8, height: 1.5,
    fusion_state: 5, is_debug_obstacle: 1, x_m: x, y_m: y, actions, lifetime_sec: lifetimeSec, ...shape,
  });
}

function trafficCone(id: number, x: number, y: number, durationSec: number): VirtualSceneObjectConfig {
  return vehicle(id, x, y, [staticAction('世界系静止锥桶', durationSec)], durationSec + 2, {
    type: 3, sub_type: 11, length: 0.6, width: 0.6, height: 0.8,
  });
}

function lateralOffset(params: TemplateParams): number {
  const configured = n(params, 'initial_lateral_offset_m');
  return (s(params, 'direction') === 'left' ? 1 : -1) * (configured === 0 ? n(params, 'lane_width_m') : configured);
}

function baseEnvironment(params: TemplateParams): Partial<Environment> {
  return {
    road: 'straight', road_length_m: 3000, lane_count: params.lane_count == null ? 3 : n(params, 'lane_count'),
    lane_width_m: params.lane_width_m == null ? 3.75 : n(params, 'lane_width_m'), ego_lane: params.ego_lane == null ? 2 : n(params, 'ego_lane'), ego_s_m: 50,
    ego_speed_mps: kph(n(params, 'ego_speed_kph')), duration_sec: n(params, 'duration_sec'),
    lead_enabled: false, lead_actions: [], lead_gap_m: 100, lead_speed_mps: kph(60), platoon_speed_kph: 60,
  };
}

function makeScene(id: number, name: string, category: string, objects: VirtualSceneObjectConfig[], durationSec: number): VirtualSceneConfig {
  const scene: VirtualSceneConfig = {
    id, name, category, objects,
    stop: { kind: 'time', after_object_id: 0, after_kind: 'line_done', after_delay_sec: 0, at_sec: durationSec },
  };
  // 先按引擎持久化格式规范化一次，保证生成稿与保存后重载的字段语义完全一致。
  return parseVirtualSceneLibraryPbTxt(virtualSceneToPbTxt(scene)).scenarios[0];
}

export function buildSceneFromTemplate(templateId: FmeaTemplateId, input: Partial<TemplateParams> = {}, options: BuildTemplateOptions = {}): TemplateBuildResult {
  const errors = validateTemplateParams(templateId, input);
  if (errors.length) throw new Error(errors.join('；'));
  const template = getFmeaTemplate(templateId);
  const params = normalizedParams(template, input);
  const reserved = new Set(options.reservedSceneIds ?? []);
  const existing = options.existingScenes ?? [];
  let id: number;
  if (options.replaceSceneId != null) {
    id = Math.trunc(options.replaceSceneId);
    if (id <= 0) throw new Error('待更新的场景 ID 无效');
  } else {
    const taken = new Set([...existing.map(scene => scene.id ?? 0), ...reserved]);
    id = options.sceneId == null ? nextVirtualSceneId([...existing, ...[...reserved].map(value => ({ id: value }))]) : Math.trunc(options.sceneId);
    if (id <= 0 || taken.has(id)) throw new Error(`场景 ID #${id} 已存在或无效`);
  }
  const name = options.name?.trim() || `${templateId}_${id}`;
  if (!/^[A-Za-z][A-Za-z0-9_]*$/.test(name)) throw new Error('场景名称必须是 pb.txt 标识符');
  const durationSec = n(params, 'duration_sec');
  const env = baseEnvironment(params);
  let objects: VirtualSceneObjectConfig[] = [];
  let summary = '';

  switch (templateId) {
    case 'platoon_follow': {
      const actions: { at: number; speed_kph: number }[] = [];
      if (b(params, 'lead_speed_change_enabled')) actions.push({ at: n(params, 'lead_slow_at_sec'), speed_kph: n(params, 'lead_slow_speed_kph') });
      if (b(params, 'lead_speed_change_enabled') && b(params, 'lead_recovery_enabled')) actions.push({ at: n(params, 'lead_recovery_at_sec'), speed_kph: n(params, 'lead_speed_kph') });
      Object.assign(env, {
        lead_enabled: true, lead_gap_m: n(params, 'lead_gap_m'), lead_speed_mps: kph(n(params, 'lead_speed_kph')),
        platoon_speed_kph: n(params, 'platoon_speed_kph'), lead_actions: actions,
      });
      summary = `领航 ${n(params, 'lead_gap_m')} m / ${n(params, 'lead_speed_kph')} km/h，编队目标 ${n(params, 'platoon_speed_kph')} km/h${actions.length ? `，${actions.length} 次定时调速` : ''}`;
      break;
    }
    case 'adjacent_cut_in': {
      const start = n(params, 'cut_in_start_sec'), span = n(params, 'cut_in_duration_sec');
      const y = lateralOffset(params);
      const behavior = s(params, 'behavior_mode');
      if (behavior === 'keep_lane') {
        objects = [vehicle(1, n(params, 'target_distance_m'), y, [
          cruise('邻道保持', n(params, 'target_speed_kph'), durationSec),
        ], durationSec + 2)];
      } else if (behavior === 'drift_away') {
        const side = s(params, 'direction') === 'left' ? 1 : -1;
        objects = [vehicle(1, n(params, 'target_distance_m'), y, [
          cruise('稳态行驶', n(params, 'target_speed_kph'), start),
          actionDefaults({ name: '向外驶离', motion: 'CUT_OUT', duration_sec: span, target_y_m: y + side * n(params, 'lane_width_m') * 1.5, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: kph(n(params, 'target_speed_kph')) }),
          cruise('邻道保持', n(params, 'target_speed_kph'), durationSec - start - span),
        ], durationSec + 2)];
      } else {
        objects = [vehicle(1, n(params, 'target_distance_m'), y, [
          cruise('稳态行驶', n(params, 'target_speed_kph'), start),
          actionDefaults({ name: '切入自车道', motion: 'CUT_IN', duration_sec: span, target_y_m: 0, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: kph(n(params, 'target_speed_kph')) }),
          speedAfterCutIn(n(params, 'post_cut_in_speed_kph'), n(params, 'target_speed_kph'), durationSec - start - span, 1),
        ], durationSec + 2)];
      }
      Object.assign(env, {
        lead_enabled: b(params, 'lead_enabled'), lead_gap_m: n(params, 'lead_gap_m'), lead_speed_mps: kph(n(params, 'lead_speed_kph')),
        platoon_speed_kph: n(params, 'platoon_speed_kph'), with_trailer: true, mass_ton: 40, control_mode: 't',
      });
      summary = behavior === 'keep_lane'
        ? `${s(params, 'direction') === 'left' ? '左' : '右'}侧邻车 ${n(params, 'target_distance_m')} m，全程保持邻道，不侵入自车道`
        : behavior === 'drift_away'
          ? `${s(params, 'direction') === 'left' ? '左' : '右'}侧邻车 ${n(params, 'target_distance_m')} m，${start} s 起 ${span} s 向外驶离 1.5 个车道宽`
          : `${s(params, 'direction') === 'left' ? '左' : '右'}侧邻车 ${n(params, 'target_distance_m')} m，${start} s 起 ${span} s 切入，随后加速至 ${n(params, 'post_cut_in_speed_kph')} km/h`;
      break;
    }
    case 'lead_hard_brake': {
      const start = n(params, 'brake_start_sec'), span = n(params, 'brake_duration_sec');
      objects = [vehicle(1, n(params, 'target_distance_m'), 0, [
        cruise('制动前巡航', n(params, 'target_speed_kph'), start),
        actionDefaults({ name: '紧急制动', motion: 'BRAKE', duration_sec: span, decelerate_mps2: n(params, 'deceleration_mps2'), has_target_speed: true, target_speed_mps: kph(n(params, 'brake_target_speed_kph')) }),
        cruise('制动后保持', n(params, 'brake_target_speed_kph'), durationSec - start - span),
      ], durationSec + 2)];
      Object.assign(env, { lead_enabled: b(params, 'lead_enabled'), lead_gap_m: n(params, 'lead_gap_m'), lead_speed_mps: kph(n(params, 'lead_speed_kph')), platoon_speed_kph: n(params, 'platoon_speed_kph') });
      summary = `前车 ${n(params, 'target_distance_m')} m，${start} s 起以 ${n(params, 'deceleration_mps2')} m/s² 制动至 ${n(params, 'brake_target_speed_kph')} km/h`;
      break;
    }
    case 'workzone_borrow': {
      const start = n(params, 'workzone_distance_m');
      const count = n(params, 'cone_count');
      const spacing = n(params, 'cone_spacing_m');
      const side = s(params, 'passable_side');
      const neighborCount = Number(s(params, 'neighbor_vehicle_count'));
      let objectId = 1;
      for (let i = 0; i < count; ++i) objects.push(trafficCone(objectId++, start + i * spacing, 0, durationSec));
      if (side === 'both_blocked') {
        const lastNeighborX = neighborCount === 2 ? 80 : neighborCount === 1 ? 40 : 0;
        const sideStart = neighborCount > 0 ? Math.max(start, lastNeighborX + 5) : start;
        for (let i = 0; i < count; ++i) {
          objects.push(trafficCone(objectId++, sideStart + i * spacing, n(params, 'lane_width_m'), durationSec));
          objects.push(trafficCone(objectId++, sideStart + i * spacing, -n(params, 'lane_width_m'), durationSec));
        }
      }
      const neighborY = (side === 'right_open' ? -1 : 1) * n(params, 'lane_width_m');
      for (const x of [40, 80].slice(0, neighborCount)) {
        objects.push(vehicle(objectId++, x, neighborY, [cruise('邻道同向巡航', n(params, 'neighbor_speed_kph'), durationSec)], durationSec + 2));
      }
      Object.assign(env, {
        lead_enabled: b(params, 'lead_enabled'), lead_gap_m: n(params, 'lead_gap_m'), lead_speed_mps: kph(n(params, 'lead_speed_kph')),
        platoon_speed_kph: n(params, 'platoon_speed_kph'),
      });
      const sideLabel = side === 'left_open' ? '左侧可借道' : side === 'right_open' ? '右侧可借道' : '两侧封堵停车';
      summary = `${sideLabel}，本车道 ${count} 个锥桶自 ${start} m 起布置，邻道车 ${neighborCount} 辆`;
      break;
    }
    case 'workzone_narrow_corridor': {
      const start = n(params, 'corridor_start_m');
      const count = n(params, 'cones_per_side');
      const spacing = n(params, 'cone_spacing_m');
      const minWidth = n(params, 'min_clear_width_m');
      const roadCenterLimit = (Math.min(n(params, 'ego_lane'), n(params, 'lane_count') - n(params, 'ego_lane') + 1) - 0.5) * n(params, 'lane_width_m');
      const entryCenter = Math.min(minWidth / 2 + 0.3 + 0.4, roadCenterLimit);
      const finalCenter = minWidth / 2 + 0.3;
      let objectId = 1;
      for (let i = 0; i < count; ++i) {
        const ratio = i / (count - 1);
        const center = entryCenter + (finalCenter - entryCenter) * ratio;
        const x = start + i * spacing;
        objects.push(trafficCone(objectId++, x, center, durationSec));
        objects.push(trafficCone(objectId++, x, -center, durationSec));
      }
      if (b(params, 'front_vehicle_enabled')) {
        const exitX = start + (count - 1) * spacing;
        objects.push(vehicle(objectId++, exitX + 15, 0, [cruise('驶离收窄通道', n(params, 'front_vehicle_speed_kph'), durationSec, 'WORLD')], durationSec + 2));
      }
      Object.assign(env, { lead_enabled: b(params, 'lead_enabled') });
      summary = `收窄通道 ${start} m 起，入口净宽 ${(2 * entryCenter - 0.6).toFixed(1)} m，末端净宽 ${minWidth.toFixed(1)} m${b(params, 'front_vehicle_enabled') ? '，出口前车匀速驶离' : ''}`;
      break;
    }
    case 'trailer_side_interaction': {
      const side = s(params, 'direction') === 'left' ? 1 : -1;
      const x = n(params, 'target_longitudinal_m');
      const y = side * n(params, 'target_lateral_m');
      const speedKph = n(params, 'target_speed_kph');
      const drift = s(params, 'interaction_mode') === 'slow_drift_away';
      const heading = drift ? side * n(params, 'drift_angle_deg') * Math.PI / 180 : 0;
      const travelM = kph(speedKph) * durationSec;
      const actions = drift
        ? [actionDefaults({
            name: '小角度向外驶离', motion: 'MOVE_TO', frame: 'WORLD', duration_sec: durationSec,
            target_x_m: x + travelM * Math.cos(heading), target_y_m: y + travelM * Math.sin(heading),
            has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: kph(speedKph),
          })]
        : [cruise('邻道贴近并行', speedKph, durationSec, 'WORLD')];
      const truck = s(params, 'target_vehicle_type') === 'truck';
      objects = [vehicle(1, x, y, actions, durationSec + 2, {
        sub_type: truck ? 5 : 1,
        length: truck ? 12 : 4.5, width: truck ? 2.55 : 1.8, height: truck ? 3.8 : 1.5,
        heading_offset_rad: heading,
      })];
      Object.assign(env, {
        lead_enabled: b(params, 'lead_enabled'), lead_gap_m: n(params, 'lead_gap_m'), lead_speed_mps: kph(n(params, 'lead_speed_kph')),
        platoon_speed_kph: n(params, 'platoon_speed_kph'), with_trailer: true, mass_ton: 49, control_mode: 't',
      });
      summary = `${s(params, 'direction') === 'left' ? '左' : '右'}侧${truck ? '货运挂车' : '小汽车'}，横向距离 ${Math.abs(y).toFixed(2)} m，${drift ? `以 ${n(params, 'drift_angle_deg')}° 向外驶离` : '贴近并行'}；自车 49 t 带挂`;
      break;
    }
    case 'lead_cut_out': {
      const start = n(params, 'cut_out_start_sec'), span = n(params, 'cut_out_duration_sec');
      const targetY = (s(params, 'direction') === 'left' ? 1 : -1) * n(params, 'lane_width_m');
      objects.push(vehicle(1, n(params, 'target_distance_m'), 0, [
        cruise('切出前巡航', n(params, 'target_speed_kph'), start),
        actionDefaults({ name: '变道切出', motion: 'CUT_OUT', duration_sec: span, target_y_m: targetY, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: kph(n(params, 'target_speed_kph')) }),
        cruise('邻道保持', n(params, 'target_speed_kph'), durationSec - start - span),
      ], durationSec + 2));
      if (b(params, 'reveal_static_enabled')) {
        const revealAt = start + span;
        objects.push(vehicle(2, n(params, 'static_distance_m'), 0, [staticAction('前方静止车', durationSec - revealAt)], durationSec + 2));
        objects[1].circle_trigger = circleTriggerDefaults({ condition: 'TIME', has_at_sec: true, at_sec: revealAt, effect: 'SPAWN', wait_mode: 'STATIC', spawn_frame: 'SCENE_START_EGO' });
      }
      summary = `前车 ${n(params, 'target_distance_m')} m，${start} s 起向${s(params, 'direction') === 'left' ? '左' : '右'}切出${b(params, 'reveal_static_enabled') ? `，随后露出 ${n(params, 'static_distance_m')} m 静止车` : ''}`;
      break;
    }
    case 'static_obstacle': {
      const type = s(params, 'obstacle_type');
      const shape = type === 'vehicle' ? { type: 1, sub_type: 1 } : type === 'barrier' ? { type: 3, sub_type: 12 } : { type: 12, sub_type: 30 };
      objects = [vehicle(1, n(params, 'obstacle_distance_m'), n(params, 'lateral_offset_m'), [staticAction('世界系静止', durationSec)], durationSec + 2, {
        ...shape, length: n(params, 'obstacle_length_m'), width: n(params, 'obstacle_width_m'), height: n(params, 'obstacle_height_m'),
      })];
      summary = `${type === 'vehicle' ? '静止车辆' : type === 'barrier' ? '水马/隔离物' : '通用静态障碍'}位于前方 ${n(params, 'obstacle_distance_m')} m，横向偏移 ${n(params, 'lateral_offset_m')} m`;
      break;
    }
    case 'pedestrian_crossing': {
      const start = n(params, 'crossing_start_sec'), span = n(params, 'crossing_duration_sec');
      const side = s(params, 'start_side') === 'left' ? 1 : -1;
      const y = side * n(params, 'lane_width_m') / 2;
      const pedestrian = vehicle(1, n(params, 'pedestrian_distance_m'), y, [
        actionDefaults({ name: '横穿自车道', motion: 'CUT_IN', frame: 'WORLD', duration_sec: span, target_y_m: -y, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: 0 }),
      ], start + span + 2, { type: 5, sub_type: 19, length: 0.6, width: 0.6, height: 1.7 });
      pedestrian.circle_trigger = circleTriggerDefaults({ condition: 'TIME', has_at_sec: true, at_sec: start, wait_mode: 'STATIC', effect: 'START_ACTION_LINE', spawn_frame: 'SCENE_START_EGO' });
      objects = [pedestrian];
      summary = `行人从${side > 0 ? '左' : '右'}侧于 ${start} s 开始横穿，持续 ${span} s，平均横向速度 ${(Math.abs(y * 2) / span).toFixed(2)} m/s`;
      break;
    }
    case 'ramp_merge': {
      const start = n(params, 'merge_start_sec'), span = n(params, 'merge_duration_sec');
      objects = [vehicle(1, n(params, 'merge_initial_distance_m'), -10.3923045, [
        cruise('匝道等待/接近', n(params, 'merge_initial_speed_kph'), start, 'WORLD'),
        actionDefaults({ name: '匝道汇入主路', motion: 'CUT_IN', frame: 'WORLD', duration_sec: span, target_y_m: 0, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: kph(n(params, 'merge_speed_kph')) }),
        cruise('汇入后主路巡航', n(params, 'merge_speed_kph'), durationSec - start - span, 'WORLD'),
      ], durationSec + 2)];
      Object.assign(env, { road: 'ramp', ego_s_m: 50, lead_enabled: false, lead_actions: [] });
      summary = `OSM 匝道汇入：${start} s 起 ${span} s 汇入，汇入速度 ${n(params, 'merge_speed_kph')} km/h`;
      break;
    }
    case 'platoon_lead_lane_change': {
      const mode = s(params, 'gap_scenario');
      const start = n(params, 'lane_change_at_sec');
      const side = s(params, 'direction') === 'left' ? 1 : -1;
      const y = side * n(params, 'lane_width_m');
      const egoKph = n(params, 'ego_speed_kph');
      const frontX = mode === 'insufficient_then_open' ? 30 : 45;
      const rearX = mode === 'insufficient_then_open' ? -12 : mode === 'rear_closing' ? -25 : -35;
      const rearKph = mode === 'rear_closing' ? egoKph + 6 * 3.6 : egoKph;
      const rearActions = mode === 'insufficient_then_open'
        ? [
            cruise('间隙不足时保持', egoKph, start),
            actionDefaults({ name: '后车减速开放间隙', motion: 'BRAKE', duration_sec: 3, decelerate_mps2: 2, has_target_speed: true, target_speed_mps: kph(Math.max(0, egoKph - 36)) }),
            cruise('间隙恢复后保持', Math.max(0, egoKph - 36), durationSec - start - 3),
          ]
        : [cruise(mode === 'rear_closing' ? '后车快速接近' : '目标车道后车保持', rearKph, durationSec)];
      objects = [
        vehicle(1, frontX, y, [cruise('目标车道前车保持', egoKph, durationSec)], durationSec + 2),
        vehicle(2, rearX, y, rearActions, durationSec + 2),
      ];
      const laneAction = (at: number, laneDirection: 'left' | 'right') => ({ at, type: 'lane_change' as const, trigger: 'time' as const, direction: laneDirection });
      const opposite = s(params, 'direction') === 'left' ? 'right' as const : 'left' as const;
      const leadActions = mode === 'cancel_and_recover'
        ? [laneAction(start, s(params, 'direction') as 'left' | 'right'), laneAction(start + 1.8, opposite), laneAction(start + 6, s(params, 'direction') as 'left' | 'right')]
        : [laneAction(start, s(params, 'direction') as 'left' | 'right')];
      Object.assign(env, {
        lead_enabled: true, lead_gap_m: n(params, 'lead_gap_m'), lead_speed_mps: kph(n(params, 'lead_speed_kph')),
        platoon_speed_kph: n(params, 'platoon_speed_kph'), lead_actions: leadActions,
      });
      const modeLabel = { sufficient: '空间充足', insufficient_then_open: '空间不足后恢复', rear_closing: '后车 +6 m/s 接近', cancel_and_recover: '变道取消折返后恢复' }[mode];
      summary = `S04 ${modeLabel}，领航 ${start} s 向${s(params, 'direction') === 'left' ? '左' : '右'}换道，邻道前/后车 ${frontX} / ${rearX} m`;
      break;
    }
    case 'platoon_lane_change_merge': {
      const start = n(params, 'merge_start_sec'), span = 3.5;
      const side = s(params, 'direction') === 'left' ? 1 : -1;
      const y = side * n(params, 'merge_initial_lateral_m');
      const mergeKph = (kph(n(params, 'ego_speed_kph')) + n(params, 'merge_relative_speed_mps')) * 3.6;
      objects = [vehicle(1, n(params, 'merge_initial_longitudinal_m'), y, [
        cruise('侧后方接近', mergeKph, start),
        actionDefaults({ name: '汇入自车车道', motion: 'CUT_IN', duration_sec: span, target_y_m: 0, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: kph(mergeKph) }),
        cruise('汇入后保持', mergeKph, durationSec - start - span),
      ], durationSec + 2)];
      Object.assign(env, {
        lead_enabled: true, lead_gap_m: n(params, 'lead_gap_m'), lead_speed_mps: kph(n(params, 'lead_speed_kph')),
        platoon_speed_kph: n(params, 'platoon_speed_kph'),
        lead_actions: [{ at: n(params, 'lane_change_at_sec'), type: 'lane_change' as const, trigger: 'time' as const, direction: s(params, 'direction') }],
      });
      summary = `S05 领航 ${n(params, 'lane_change_at_sec')} s 换道，侧后车 ${n(params, 'merge_initial_longitudinal_m')} m / ${Math.abs(y).toFixed(2)} m，相对速度 ${n(params, 'merge_relative_speed_mps')} m/s，${start} s 汇入`;
      break;
    }
    case 'multi_vehicle_interaction': {
      const start = n(params, 'cut_in_start_sec'), span = n(params, 'cut_in_duration_sec');
      const y = (s(params, 'direction') === 'left' ? 1 : -1) * n(params, 'lane_width_m');
      objects = [
        vehicle(1, n(params, 'front_distance_m'), 0, [cruise('前方慢车保持', n(params, 'front_speed_kph'), durationSec)], durationSec + 2),
        vehicle(2, n(params, 'neighbor_distance_m'), y, [
          cruise('邻车稳态行驶', n(params, 'neighbor_speed_kph'), start),
          actionDefaults({ name: '邻车切入', motion: 'CUT_IN', duration_sec: span, target_y_m: 0, has_speed: true, speed_mode: 'ABSOLUTE', absolute_mps: kph(n(params, 'neighbor_speed_kph')) }),
          speedAfterCutIn(n(params, 'post_cut_in_speed_kph'), n(params, 'neighbor_speed_kph'), durationSec - start - span, 2),
        ], durationSec + 2),
      ];
      summary = `前方慢车 ${n(params, 'front_speed_kph')} km/h + 邻车 ${start} s 起切入，双目标独立事件链`;
      break;
    }
  }
  return { scene: makeScene(id, name, template.category, objects, durationSec), environmentPatch: env, summary };
}
