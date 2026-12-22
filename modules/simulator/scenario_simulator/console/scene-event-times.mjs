// 独立运行网关在 Node 中复用前端同一份场景解析与故事板状态机。
// esbuild 仅做内存打包，不写构建产物，也不复制/改写安全前端源码。
import { fileURLToPath } from 'node:url';
import { createRequire } from 'node:module';
import { build, buildSync } from '../../../safety_guardian/tools/visualizer/web/node_modules/esbuild/lib/main.js';
import { storyboardEventTimes } from './lead-actions.mjs';

const entry = fileURLToPath(new URL('../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts', import.meta.url));
const require = createRequire(import.meta.url);
let libraryPromise;
let libraryValue;
async function library() {
  if (libraryValue) return libraryValue;
  libraryPromise ??= (async () => {
    const result = await build({ entryPoints: [entry], bundle: true, format: 'esm', platform: 'node', write: false, logLevel: 'silent' });
    const source = result.outputFiles[0].text;
    libraryValue = await import('data:text/javascript;base64,' + Buffer.from(source).toString('base64'));
    return libraryValue;
  })().catch(error => { libraryPromise = null; throw error; });
  return libraryPromise;
}

function librarySync() {
  if (libraryValue) return libraryValue;
  const result = buildSync({ entryPoints: [entry], bundle: true, format: 'cjs', platform: 'node', write: false, logLevel: 'silent' });
  const module = { exports: {} };
  // validateCase 是同步 API；用同一份 TS 场景的 CJS 内存打包做同步依赖校验。
  new Function('module', 'exports', 'require', result.outputFiles[0].text)(module, module.exports, require);
  libraryValue = module.exports;
  return libraryValue;
}

export function parseLibraryPbTxt(libraryPbtxt) {
  return librarySync().parseVirtualSceneLibraryPbTxt(libraryPbtxt);
}

export function serializeLibraryPbTxt(libraryConfig) {
  return librarySync().virtualSceneLibraryToPbTxt(libraryConfig);
}

export function parseCaseScene(libraryPbtxt, sceneId) {
  const scene = parseLibraryPbTxt(libraryPbtxt).scenarios.find(item => item.id === sceneId);
  if (!scene) throw new Error('完整用例快照中找不到当前场景 #' + sceneId);
  return scene;
}

export async function resolveSceneEventTimes(libraryPbtxt, sceneId, egoSpeedMps) {
  const lib = await library();
  const scene = parseCaseScene(libraryPbtxt, sceneId);
  return storyboardEventTimes(lib.buildStoryboard(scene, egoSpeedMps), scene);
}
