// 独立运行网关在 Node 中复用前端同一份场景解析与故事板状态机。
// esbuild 仅做内存打包，不写构建产物，也不复制/改写安全前端源码。
import { fileURLToPath } from 'node:url';
import { build } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import { storyboardEventTimes } from './lead-actions.mjs';

const entry = fileURLToPath(new URL('../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts', import.meta.url));
let libraryPromise;
async function library() {
  libraryPromise ??= (async () => {
    const result = await build({ entryPoints: [entry], bundle: true, format: 'esm', platform: 'node', write: false, logLevel: 'silent' });
    const source = result.outputFiles[0].text;
    return import('data:text/javascript;base64,' + Buffer.from(source).toString('base64'));
  })().catch(error => { libraryPromise = null; throw error; });
  return libraryPromise;
}

export async function resolveSceneEventTimes(libraryPbtxt, sceneId, egoSpeedMps) {
  const lib = await library();
  const parsed = lib.parseVirtualSceneLibraryPbTxt(libraryPbtxt);
  const scene = parsed.scenarios.find(item => item.id === sceneId);
  if (!scene) throw new Error('完整用例快照中找不到当前场景 #' + sceneId);
  return storyboardEventTimes(lib.buildStoryboard(scene, egoSpeedMps), scene);
}
