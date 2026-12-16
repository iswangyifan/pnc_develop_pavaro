import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {validateCase} from './case-manager.mjs';
import {parseCaseScene} from './scene-event-times.mjs';

// 测试浏览器实际发布的模板引擎，避免只更新源码而遗漏静态资源。
const file = new URL('../web/design/quick-start/engine.js', import.meta.url);
const engine = vm.runInNewContext(readFileSync(file, 'utf8') + '\nEngine', {structuredClone});
const utils = vm.runInNewContext(readFileSync(new URL('../web/design/quick-start/utils.js', import.meta.url), 'utf8') + '\nQuickStartUtils', {});
const defaults = {scenario:{ego:{control_mode:'k'}},truck:{default_mass:18}};
for (const template of engine.FMEA_TEMPLATES) {
  const draft = engine.buildSceneFromTemplate(template.id, engine.defaultTemplateParams(template.id));
  const board = engine.buildStoryboard(draft.scene, draft.environmentPatch.ego_speed_mps);
  draft.scene.objects.forEach((object, idx) => {
    const acts = engine.objectActions(object);
    if (acts.length > 1 && acts.every(action => !action.trigger)) {
      const runs = board.rows[idx].clips.filter(clip => clip.kind === 'run');
      assert.equal(runs.length, acts.length, `${template.id} #${object.id}: 无触发多动作应按动作拆条`);
    }
  });
  const lead = draft.environmentPatch.lead_enabled ? engine.buildLeadPreview(draft.environmentPatch, draft.environmentPatch.lead_actions, engine.storyboardEventTimes(board, draft.scene), {allowUnresolved:true}) : null;
  const times = [...utils.keyActionTimes(board, lead, draft.environmentPatch.duration_sec)];
  assert(times.every((at, index) => at > 0 && at < draft.environmentPatch.duration_sec && (!index || at > times[index - 1])), template.id + ': ordered key action times');
  if (times.length) {
    assert.equal(utils.nextKeyTime(times, 0), times[0]);
    assert.equal(utils.nextKeyTime(times, times.at(-1)), times[0], template.id + ': cyclic jump');
  }
  if (template.id === 'adjacent_cut_in') assert(times.includes(5), '默认切入动作应成为关键时刻');
  if (template.id === 'static_obstacle') assert.deepEqual(times, [], '全程静止场景没有 t > 0 关键动作');
  for (const record of [true,false]) {
    const payload = validateCase(engine.quickSnapshot(draft, defaults, record, template.name));
    assert.equal(payload.environment.record_ebag, record);
    assert.equal(payload.environment.mass_ton, draft.environmentPatch.mass_ton ?? defaults.truck.default_mass);
    assert.equal(payload.environment.duration_sec, draft.environmentPatch.duration_sec);
    const scene = parseCaseScene(payload.library_pbtxt, payload.id);
    assert.equal(scene.name, draft.scene.name);
    assert.deepEqual(scene.objects, structuredClone(draft.scene.objects));
  }
}
const keepLane = engine.buildSceneFromTemplate('adjacent_cut_in', {behavior_mode:'keep_lane'});
const keepBoard = engine.buildStoryboard(keepLane.scene, keepLane.environmentPatch.ego_speed_mps);
assert.deepEqual([...utils.keyActionTimes(keepBoard, null, keepLane.environmentPatch.duration_sec)], [], '邻道保持不应把初始巡航当作关键动作');
const platoon = engine.buildSceneFromTemplate('platoon_follow', {lead_speed_change_enabled:true});
const platoonBoard = engine.buildStoryboard(platoon.scene, platoon.environmentPatch.ego_speed_mps);
const platoonLead = engine.buildLeadPreview(platoon.environmentPatch, platoon.environmentPatch.lead_actions, engine.storyboardEventTimes(platoonBoard, platoon.scene), {allowUnresolved:true});
assert.deepEqual([...utils.keyActionTimes(platoonBoard, platoonLead, platoon.environmentPatch.duration_sec)], [5, 10], '领航调速与恢复时刻');
const app = readFileSync(new URL('../web/design/quick-start/app.js', import.meta.url), 'utf8');
const remembered = app.indexOf('latestId=run.id');
assert(remembered > 0 && app.indexOf("sessionStorage.setItem('quick-last-run'", remembered) > remembered && app.indexOf("$('latest').hidden=false", remembered) > remembered);
assert(app.indexOf('if(token===view&&dialog.open)showTask(run)', remembered) > app.indexOf("$('latest').hidden=false", remembered), '关闭弹窗也不能阻断最近任务记录');
console.log(engine.FMEA_TEMPLATES.length + ' templates: formal/trial snapshots and key action times verified');
