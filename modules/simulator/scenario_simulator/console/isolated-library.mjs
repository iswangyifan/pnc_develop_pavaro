// 隔离控制台独立场景库：读写结果目录内的 virtual_scene_library.pb.txt，绝不回写上游 18090 / 原工作区。
import crypto from 'node:crypto';
import fs from 'node:fs';
import path from 'node:path';
import { parseLibraryPbTxt, serializeLibraryPbTxt } from './scene-event-times.mjs';

const MAX_LIBRARY_BYTES = 2 * 1024 * 1024;

function httpError(message, status) {
  const error = new Error(message);
  error.status = status;
  return error;
}

function writeAtomic(file, text) {
  fs.mkdirSync(path.dirname(file), { recursive: true });
  const tmp = `${file}.${crypto.randomUUID()}.tmp`;
  fs.writeFileSync(tmp, text, 'utf8');
  fs.renameSync(tmp, file);
}

function hasBalancedBraces(text) {
  let depth = 0;
  let inString = false;
  let escaped = false;
  let inComment = false;
  for (let i = 0; i < text.length; ++i) {
    const ch = text[i];
    if (inComment) {
      if (ch === '\n') inComment = false;
      continue;
    }
    if (inString) {
      if (escaped) {
        escaped = false;
      } else if (ch === '\\') {
        escaped = true;
      } else if (ch === '"') {
        inString = false;
      }
      continue;
    }
    if (ch === '#') {
      inComment = true;
    } else if (ch === '"') {
      inString = true;
    } else if (ch === '{') {
      depth += 1;
    } else if (ch === '}') {
      depth -= 1;
      if (depth < 0) return false;
    }
  }
  return !inString && depth === 0;
}

export function validateLibraryPbTxt(pbTxt) {
  if (typeof pbTxt !== 'string' || !pbTxt.trim()) {
    throw httpError('场景库内容不能为空', 400);
  }
  if (Buffer.byteLength(pbTxt, 'utf8') > MAX_LIBRARY_BYTES) {
    throw httpError('场景库超过 2 MiB 上限', 413);
  }
  if (!hasBalancedBraces(pbTxt)) {
    throw httpError('场景库文本不完整（花括号或引号未闭合）', 400);
  }
  let parsed;
  try {
    parsed = parseLibraryPbTxt(pbTxt);
  } catch (error) {
    throw httpError(`场景库解析失败：${error instanceof Error ? error.message : String(error)}`, 400);
  }
  if (!Array.isArray(parsed?.scenarios) || parsed.scenarios.length === 0) {
    throw httpError('场景库至少需要包含 1 个有效场景', 400);
  }
  const seen = new Set();
  for (const scene of parsed.scenarios) {
    if (!Number.isInteger(scene?.id) || scene.id <= 0) {
      throw httpError(`场景 ID 无效：${scene?.id}`, 400);
    }
    if (seen.has(scene.id)) {
      throw httpError(`存在重复场景 ID：#${scene.id}`, 400);
    }
    seen.add(scene.id);
  }
  return parsed;
}

function readSavedPackageScenes(resultsRoot) {
  const savedDir = path.join(resultsRoot, 'saved');
  if (!fs.existsSync(savedDir)) return [];
  const files = fs.readdirSync(savedDir).filter(f => /^\d+\.json$/.test(f)).sort((a, b) => Number(a.slice(0, -5)) - Number(b.slice(0, -5)));
  const extracted = [];
  for (const file of files) {
    try {
      const pkg = JSON.parse(fs.readFileSync(path.join(savedDir, file), 'utf8'));
      if (!Number.isInteger(pkg?.id) || typeof pkg?.library_pbtxt !== 'string') continue;
      const parsed = parseLibraryPbTxt(pkg.library_pbtxt);
      const scene = parsed.scenarios.find(s => s.id === pkg.id);
      if (scene) extracted.push(scene);
    } catch {
      // 单个损坏或非标准快照不阻断其余场景加载
    }
  }
  return extracted;
}

export function createIsolatedLibrary({ resultsRoot, fetchUpstreamText }) {
  const libraryFile = path.resolve(resultsRoot, 'virtual_scene_library.pb.txt');
  let initPromise = null;

  async function ensureInitialized() {
    if (fs.existsSync(libraryFile)) return libraryFile;
    if (!initPromise) {
      initPromise = (async () => {
        if (fs.existsSync(libraryFile)) return libraryFile;
        const upstreamText = await fetchUpstreamText();
        const baseLib = validateLibraryPbTxt(upstreamText);
        const existingIds = new Set(baseLib.scenarios.map(s => s.id));
        const extraScenes = readSavedPackageScenes(resultsRoot).filter(s => !existingIds.has(s.id));
        if (extraScenes.length === 0) {
          writeAtomic(libraryFile, upstreamText);
        } else {
          const categories = [...new Set([
            ...(baseLib.categories ?? []),
            ...extraScenes.map(s => s.category).filter(Boolean),
          ])];
          const merged = {
            ...baseLib,
            categories,
            scenarios: [...baseLib.scenarios, ...extraScenes],
          };
          writeAtomic(libraryFile, serializeLibraryPbTxt(merged));
        }
        return libraryFile;
      })().finally(() => {
        initPromise = null;
      });
    }
    return initPromise;
  }

  async function readLibrary() {
    await ensureInitialized();
    return fs.readFileSync(libraryFile, 'utf8');
  }

  async function writeLibrary(pbTxt) {
    validateLibraryPbTxt(pbTxt);
    writeAtomic(libraryFile, pbTxt);
    return { ok: true, path: libraryFile };
  }

  async function upsertSceneFromPackage(pkg) {
    if (!Number.isInteger(pkg?.id) || typeof pkg?.library_pbtxt !== 'string') return;
    const pkgLib = parseLibraryPbTxt(pkg.library_pbtxt);
    const scene = pkgLib.scenarios.find(s => s.id === pkg.id);
    if (!scene) return;

    let currentLib;
    if (fs.existsSync(libraryFile)) {
      currentLib = parseLibraryPbTxt(fs.readFileSync(libraryFile, 'utf8'));
    } else {
      try {
        await ensureInitialized();
        currentLib = parseLibraryPbTxt(fs.readFileSync(libraryFile, 'utf8'));
      } catch {
        currentLib = pkgLib;
      }
    }

    const exists = currentLib.scenarios.some(s => s.id === scene.id);
    const scenarios = exists
      ? currentLib.scenarios.map(s => (s.id === scene.id ? scene : s))
      : [...currentLib.scenarios, scene];
    const categories = [...new Set([
      ...(currentLib.categories ?? []),
      ...(scene.category ? [scene.category] : []),
    ])];
    writeAtomic(libraryFile, serializeLibraryPbTxt({ ...currentLib, categories, scenarios }));
  }

  return {
    libraryFile,
    ensureInitialized,
    readLibrary,
    writeLibrary,
    upsertSceneFromPackage,
  };
}
