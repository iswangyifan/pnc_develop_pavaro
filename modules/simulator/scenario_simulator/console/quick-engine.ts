// 仅供交互预览，复用编排器的模板、动作和领航车预览。
export { FMEA_TEMPLATES, defaultTemplateParams, buildSceneFromTemplate } from './fmeaTemplates';
export { buildStoryboard, simulateVirtualScene, objectActions } from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
export { buildLeadPreview, sampleLeadPreview, storyboardEventTimes } from './lead-actions.mjs';
