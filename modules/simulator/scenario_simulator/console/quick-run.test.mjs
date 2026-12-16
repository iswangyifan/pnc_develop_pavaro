import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {validateCase} from './case-manager.mjs';
import {parseCaseScene} from './scene-event-times.mjs';

// 测试浏览器实际发布的模板引擎，避免只更新源码而遗漏静态资源。
const file = new URL('../web/design/quick-start/engine.js', import.meta.url);
const engine = vm.runInNewContext(readFileSync(file, 'utf8') + '\nEngine', {structuredClone});
const defaults = {scenario:{ego:{control_mode:'k'}},truck:{default_mass:18}};
for (const template of engine.FMEA_TEMPLATES) {
  const draft = engine.buildSceneFromTemplate(template.id, engine.defaultTemplateParams(template.id));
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
console.log(engine.FMEA_TEMPLATES.length + ' templates: formal and trial snapshots verified');
