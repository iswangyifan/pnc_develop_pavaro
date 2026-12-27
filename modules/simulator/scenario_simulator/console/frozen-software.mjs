import fs from 'node:fs';
import path from 'node:path';
import crypto from 'node:crypto';

const cacheLocks = new Map();

function withCacheLock(root, fn) {
  const key = path.resolve(root);
  const prev = cacheLocks.get(key) ?? Promise.resolve();
  const next = prev.catch(() => {}).then(fn);
  const cleanup = next.catch(() => {}).finally(() => {
    if (cacheLocks.get(key) === cleanup) cacheLocks.delete(key);
  });
  cacheLocks.set(key, cleanup);
  return next;
}

function sha256FileAsync(filePath) {
  return new Promise((resolve, reject) => {
    const hash = crypto.createHash('sha256');
    const stream = fs.createReadStream(filePath);
    stream.on('data', chunk => hash.update(chunk));
    stream.on('error', reject);
    stream.on('end', () => resolve(hash.digest('hex')));
  });
}

// 场景工具和组件使用同一次构建的协议。安装目录里的旧描述符不认识新触发字段。
function nativeLibraries(build) {
  const libraries = [];
  const add = (dir, pattern) => {
    if (!fs.existsSync(dir)) return;
    for (const name of fs.readdirSync(dir).filter(name => pattern.test(name))) {
      libraries.push({ name, source: path.join(dir, name) });
    }
  };
  add(build, /^libscenario_simulator_component\.so(?:\.|$)/);
  add(path.resolve(build, '../../common/proto'), /^libpnc_proto\.so(?:\.|$)/);
  return libraries;
}

function collectSoftwareEntries(base, runtime, build) {
  const entries = [];
  function walk(source, destination, relative, parents = new Set()) {
    const real = fs.realpathSync(source);
    const stat = fs.statSync(real);
    if (stat.isDirectory()) {
      if (parents.has(real)) throw new Error('软件目录存在循环链接：' + source);
      const next = new Set(parents);
      next.add(real);
      for (const name of fs.readdirSync(real)) {
        walk(path.join(real, name), destination ? path.join(destination, name) : null, relative + '/' + name, next);
      }
    } else if (stat.isFile()) {
      entries.push({ real, destination, relative });
    } else {
      throw new Error('不支持的软件文件类型：' + source);
    }
  }
  for (const folder of ['bin', 'proto', 'lib']) {
    if (fs.existsSync(path.join(base, folder))) {
      walk(path.join(base, folder), runtime ? path.join(runtime, folder) : null, folder);
    }
  }
  if (fs.existsSync(build)) {
    for (const { name, source } of nativeLibraries(build)) {
      entries.push({
        real: fs.realpathSync(source),
        destination: runtime ? path.join(runtime, 'lib', name) : null,
        relative: 'lib/' + name,
      });
    }
    const setupBin = path.join(build, 'scene_case_setup');
    if (fs.existsSync(setupBin)) {
      entries.push({
        real: fs.realpathSync(setupBin),
        destination: runtime ? path.join(runtime, 'bin/scene_case_setup') : null,
        relative: 'bin/scene_case_setup',
      });
    }
  }
  return entries;
}

// 内容寻址只读软件快照；每轮硬链接到缓存，不复制整套依赖，也不链接可变安装目录。
export function freezeSoftware(root, base, runtime, build, toContainerPath) {
  const cache = path.join(root, '_software');
  fs.mkdirSync(cache, { recursive: true });
  const indexFile = path.join(cache, 'index.json');
  const index = fs.existsSync(indexFile) ? JSON.parse(fs.readFileSync(indexFile)) : {};
  const manifest = {};
  const captured = new Map();
  function freezeFile(source, destination, relative) {
    const real = fs.realpathSync(source), before = fs.statSync(real);
    const signature = [before.dev, before.ino, before.size, before.mtimeMs, before.ctimeMs].join(':');
    captured.set(real, signature);
    let entry = index[real];
    if (entry && (!/^[a-f0-9]{64}$/.test(entry.sha256) || entry.cache !== path.join(cache, entry.sha256))) throw new Error('软件缓存索引异常，未修改：' + real);
    if (entry?.signature === signature && fs.existsSync(entry.cache)) {
      const stat = fs.statSync(entry.cache);
      if (stat.size !== entry.size || stat.mtimeMs !== entry.cache_mtime) throw new Error('软件缓存被改动，未覆盖：' + entry.cache);
    } else {
      const temporary = path.join(cache, crypto.randomUUID() + '.tmp');
      fs.copyFileSync(real, temporary, fs.constants.COPYFILE_FICLONE);
      const after = fs.statSync(real);
      if (signature !== [after.dev, after.ino, after.size, after.mtimeMs, after.ctimeMs].join(':')) { fs.unlinkSync(temporary); throw new Error('软件正在变化，请等待编译/安装结束后重试'); }
      const sha = crypto.createHash('sha256').update(fs.readFileSync(temporary)).digest('hex'), file = path.join(cache, sha);
      if (fs.existsSync(file)) {
        if (crypto.createHash('sha256').update(fs.readFileSync(file)).digest('hex') !== sha) { fs.unlinkSync(temporary); throw new Error('软件缓存哈希不匹配，未覆盖：' + file); }
        fs.unlinkSync(temporary);
      } else { fs.chmodSync(temporary, before.mode & 0o111 ? 0o555 : 0o444); fs.renameSync(temporary, file); }
      entry = { signature, cache: file, size: before.size, sha256: sha, cache_mtime: fs.statSync(file).mtimeMs };
      index[real] = entry;
    }
    fs.mkdirSync(path.dirname(destination), { recursive: true });
    if (fs.existsSync(destination)) fs.unlinkSync(destination);
    fs.linkSync(entry.cache, destination);
    manifest[relative] = { sha256: entry.sha256, size: entry.size };
  }
  function tree(source, destination, relative, parents = new Set()) {
    const real = fs.realpathSync(source), stat = fs.statSync(real);
    if (stat.isDirectory()) {
      if (parents.has(real)) throw new Error('软件目录存在循环链接：' + source);
      const next = new Set(parents); next.add(real); fs.mkdirSync(destination, { recursive: true });
      for (const name of fs.readdirSync(real)) tree(path.join(real, name), path.join(destination, name), relative + '/' + name, next);
    } else if (stat.isFile()) freezeFile(real, destination, relative);
    else throw new Error('不支持的软件文件类型：' + source);
  }
  for (const folder of ['bin', 'proto', 'lib']) if (fs.existsSync(path.join(base, folder))) tree(path.join(base, folder), path.join(runtime, folder), folder);
  for (const { name, source } of nativeLibraries(build)) freezeFile(source, path.join(runtime, 'lib', name), 'lib/' + name);
  freezeFile(path.join(build, 'scene_case_setup'), path.join(runtime, 'bin/scene_case_setup'), 'bin/scene_case_setup');
  for (const [file, signature] of captured) { const stat = fs.statSync(file); if (signature !== [stat.dev, stat.ino, stat.size, stat.mtimeMs, stat.ctimeMs].join(':')) throw new Error('软件快照期间检测到安装/编译变化，请稍后重试'); }
  const temporary = indexFile + '.' + crypto.randomUUID() + '.tmp';
  fs.writeFileSync(temporary, JSON.stringify(index));
  fs.renameSync(temporary, indexFile);
  return manifest;
}

// 异步非阻塞软件快照：流式哈希 + 异步拷贝/硬链接，不阻塞 Node 事件循环，安全语义与同步版完全一致。
export async function freezeSoftwareAsync(root, base, runtime, build, options = {}) {
  const shouldStop = typeof options?.shouldStop === 'function' ? options.shouldStop : null;
  return withCacheLock(root, async () => {
    if (shouldStop?.()) return {};
    const cache = path.join(root, '_software');
    await fs.promises.mkdir(cache, { recursive: true });
    const indexFile = path.join(cache, 'index.json');
    const index = fs.existsSync(indexFile) ? JSON.parse(await fs.promises.readFile(indexFile, 'utf8')) : {};
    const manifest = {};
    const captured = new Map();
    let indexDirty = false;
    const entries = collectSoftwareEntries(base, runtime, build);
    const createdDirs = new Set();

    async function ensureDir(dirPath) {
      if (createdDirs.has(dirPath)) return;
      await fs.promises.mkdir(dirPath, { recursive: true });
      createdDirs.add(dirPath);
    }

    for (const { real, destination, relative } of entries) {
      if (shouldStop?.()) break;
      const before = await fs.promises.stat(real);
      const signature = [before.dev, before.ino, before.size, before.mtimeMs, before.ctimeMs].join(':');
      captured.set(real, signature);
      let entry = index[real];
      if (entry && (!/^[a-f0-9]{64}$/.test(entry.sha256) || entry.cache !== path.join(cache, entry.sha256))) {
        throw new Error('软件缓存索引异常，未修改：' + real);
      }
      if (entry?.signature === signature && fs.existsSync(entry.cache)) {
        const stat = await fs.promises.stat(entry.cache);
        if (stat.size !== entry.size || stat.mtimeMs !== entry.cache_mtime) {
          throw new Error('软件缓存被改动，未覆盖：' + entry.cache);
        }
      } else {
        const temporary = path.join(cache, crypto.randomUUID() + '.tmp');
        await fs.promises.copyFile(real, temporary, fs.constants.COPYFILE_FICLONE);
        const after = await fs.promises.stat(real);
        if (signature !== [after.dev, after.ino, after.size, after.mtimeMs, after.ctimeMs].join(':')) {
          await fs.promises.unlink(temporary).catch(() => {});
          throw new Error('软件正在变化，请等待编译/安装结束后重试');
        }
        const sha = await sha256FileAsync(temporary);
        const file = path.join(cache, sha);
        if (fs.existsSync(file)) {
          if (await sha256FileAsync(file) !== sha) {
            await fs.promises.unlink(temporary).catch(() => {});
            throw new Error('软件缓存哈希不匹配，未覆盖：' + file);
          }
          await fs.promises.unlink(temporary);
        } else {
          await fs.promises.chmod(temporary, before.mode & 0o111 ? 0o555 : 0o444);
          await fs.promises.rename(temporary, file);
        }
        const finalStat = await fs.promises.stat(file);
        entry = { signature, cache: file, size: before.size, sha256: sha, cache_mtime: finalStat.mtimeMs };
        index[real] = entry;
        indexDirty = true;
      }
      if (destination) {
        await ensureDir(path.dirname(destination));
        if (fs.existsSync(destination)) await fs.promises.unlink(destination);
        await fs.promises.link(entry.cache, destination);
        manifest[relative] = { sha256: entry.sha256, size: entry.size };
      }
    }

    if (!shouldStop?.()) {
      for (const [file, signature] of captured) {
        const stat = await fs.promises.stat(file);
        if (signature !== [stat.dev, stat.ino, stat.size, stat.mtimeMs, stat.ctimeMs].join(':')) {
          throw new Error('软件快照期间检测到安装/编译变化，请稍后重试');
        }
      }
    }
    if ((indexDirty || !fs.existsSync(indexFile)) && fs.existsSync(cache)) {
      const temporary = indexFile + '.' + crypto.randomUUID() + '.tmp';
      await fs.promises.writeFile(temporary, JSON.stringify(index));
      await fs.promises.rename(temporary, indexFile);
    }
    return manifest;
  });
}

// 控制台启动后后台预热只读软件缓存（不创建任何 runtime 目录），消除首次试运行的长时等待。
export async function prewarmSoftwareCache(root, base, build, options = {}) {
  if (!fs.existsSync(base) || !fs.existsSync(build)) return { skipped: true };
  await freezeSoftwareAsync(root, base, null, build, options);
  return { skipped: false };
}
