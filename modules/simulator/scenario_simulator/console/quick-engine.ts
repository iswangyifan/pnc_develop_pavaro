// 快速搭建与专业编排复用同一套场景序列化和预览逻辑。
export { FMEA_TEMPLATES, defaultTemplateParams, buildSceneFromTemplate } from './fmeaTemplates';
export { buildStoryboard, simulateVirtualScene, objectActions } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
export { buildLeadPreview, sampleLeadPreview, storyboardEventTimes } from './lead-actions.mjs';

import type { TemplateBuildResult } from './fmeaTemplates';
import { virtualSceneLibraryToPbTxt } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';

type Defaults = {
  scenario: { ego: { with_trailer?: boolean; control_mode?: string } };
  truck: { default_mass: number };
};

// 单场景快照只参与本次运行，不覆盖专业编辑器或磁盘场景库。
export function quickSnapshot({scene, environmentPatch}: TemplateBuildResult, defaults: Defaults, record: boolean, title: string) {
  const ego = defaults.scenario.ego;
  return {
    schema_version: 1, id: scene.id, name: scene.name, source_case_id: '',
    parameters_confirmed: true, notes: '快速搭建 · ' + title, revision: 0,
    environment: {
      with_trailer: ego.with_trailer ?? false, mass_ton: defaults.truck.default_mass,
      control_mode: ego.control_mode ?? 'k', ...environmentPatch,
      initialization: 'cold_start', algorithm_profile: 'current_frozen',
      control: true, safety: true, safety_monitor: true, record_ebag: record,
    },
    library_pbtxt: virtualSceneLibraryToPbTxt({active_scenario_id: scene.id, scenarios: [scene]}),
  };
}
