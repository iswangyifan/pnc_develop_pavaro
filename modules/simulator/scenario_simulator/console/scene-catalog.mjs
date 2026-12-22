// 三级场景库伴生目录模型（大类 / 小类·FMEA / 场景显示名），与 pb.txt 单层英文 category 双向兼容，零改动 C++。

export const DEFAULT_SUBGROUP_TITLE = '常规场景';

export const DEFAULT_TOP_GROUP_LABELS = Object.freeze({
  cut_in: '变道与切入',
  front: '前方目标',
  rear: '后方来车',
  occupancy: '占用区域',
  uncategorized: '未分类',
  fmea_demo: 'FMEA 示例',
  fmea_platoon: '编队场景',
  fmea_platoon_lane_change: '编队换道',
  fmea_platoon_lane_merge: '编队换道汇入',
  fmea_cut_in: '变道与切入',
  fmea_brake: '紧急制动',
  fmea_workzone_borrow: '施工占道',
  fmea_workzone_corridor: '施工收窄',
  fmea_side_interaction: '侧向交互',
  fmea_cut_out: '前车切出',
  fmea_static: '静止障碍',
  fmea_pedestrian: '弱势交通参与者',
  fmea_ramp: '匝道汇入',
  fmea_multi: '多车交互',
  VRU: '弱势交通参与者',
  AEB: '紧急制动',
  LTCP: 'LTCP',
  ADT_503: 'ADT 503',
});

export const DEFAULT_SCENE_TITLES = Object.freeze({
  plntc_09_011_02_event_cut: '左侧邻车切入',
  plntc_09_011_02_event_cut_neighbor_control: '邻道保持对照',
  left_cut_in: '左侧切入',
  front_slow_car: '前方慢车',
  front_static_car: '前方静止车',
  rear_fast_approach: '后车快速接近',
  cut_in_demo: '切入示例',
  vru_hengchuan: '行人横穿',
  vru_hengchuan_world: '行人横穿 · 世界系',
  mergency_brake: '紧急制动',
  occ_box_on_path: '路径占用',
  left_near_always: '左侧贴近',
  adt_503_005_tricycle_merge_p0: '三轮车汇入 · P0',
  adt_503_005_p1_event_chain: '三轮车汇入 · 事件链',
  adt_503_005_p2a_segment_chain: '三轮车汇入 · 分段',
});

export function defaultSubGroupKey(topKey) {
  return `${topKey}::default`;
}

export function slugifyPbCategory(input, existing = []) {
  const used = new Set(existing);
  const ascii = String(input ?? '')
    .trim()
    .replace(/[^A-Za-z0-9_]+/g, '_')
    .replace(/^_+|_+$/g, '');
  let base = /^[A-Za-z][A-Za-z0-9_]*$/.test(ascii) ? ascii.slice(0, 32) : '';
  if (!base) base = 'cat';
  let candidate = base;
  let seq = 1;
  while (used.has(candidate)) {
    candidate = `${base}_${seq++}`;
  }
  return candidate;
}

function makeUniqueKey(prefix, used) {
  let seq = 1;
  while (used.has(`${prefix}_${seq}`)) seq++;
  return `${prefix}_${seq}`;
}

export function createEmptyCatalog() {
  return {
    version: 1,
    topGroups: [],
    subGroups: [],
    sceneSubGroup: {},
    sceneTitles: {},
  };
}

export function normalizeCatalogPayload(raw) {
  if (!raw || typeof raw !== 'object') return createEmptyCatalog();
  const topGroups = [];
  const seenTop = new Set();
  for (const item of Array.isArray(raw.topGroups) ? raw.topGroups : []) {
    if (!item || typeof item !== 'object') continue;
    const key = String(item.key ?? '').trim();
    const title = String(item.title ?? '').trim();
    if (!key || !title || seenTop.has(key)) continue;
    seenTop.add(key);
    const pbCategory = String(item.pbCategory ?? key).trim() || 'uncategorized';
    topGroups.push({ key, title: title.slice(0, 48), pbCategory });
  }
  const subGroups = [];
  const seenSub = new Set();
  for (const item of Array.isArray(raw.subGroups) ? raw.subGroups : []) {
    if (!item || typeof item !== 'object') continue;
    const key = String(item.key ?? '').trim();
    const parent = String(item.parent ?? '').trim();
    const title = String(item.title ?? '').trim();
    if (!key || !parent || !title || !seenTop.has(parent) || seenSub.has(key)) continue;
    seenSub.add(key);
    subGroups.push({
      key,
      parent,
      title: title.slice(0, 48),
      isDefault: Boolean(item.isDefault || key === defaultSubGroupKey(parent)),
    });
  }
  const sceneSubGroup = {};
  if (raw.sceneSubGroup && typeof raw.sceneSubGroup === 'object') {
    for (const [id, subKey] of Object.entries(raw.sceneSubGroup)) {
      if (typeof subKey === 'string' && seenSub.has(subKey)) {
        sceneSubGroup[String(id)] = subKey;
      }
    }
  }
  const sceneTitles = {};
  if (raw.sceneTitles && typeof raw.sceneTitles === 'object') {
    for (const [id, title] of Object.entries(raw.sceneTitles)) {
      const trimmed = String(title ?? '').trim();
      if (trimmed) sceneTitles[String(id)] = trimmed.slice(0, 48);
    }
  }
  return { version: 1, topGroups, subGroups, sceneSubGroup, sceneTitles };
}

function inferSourceSubGroup(scene, savedPackagesById) {
  const pkg = savedPackagesById.get(scene.id);
  const src = String(pkg?.source_case_id ?? '').trim();
  if (src && !/^\d+$/.test(src)) return src;
  const name = String(scene.name ?? '');
  const plntc = name.match(/plntc[_-](\d+)[_-](\d+)[_-](\d+)/i);
  if (plntc) return `PLNTC-${plntc[1]}-${plntc[2]}-${plntc[3]}`;
  const adt = name.match(/adt[_-](\d+)[_-](\d+)/i);
  if (adt) return `ADT-${adt[1]}-${adt[2]}`;
  return '';
}

function inferDefaultSceneTitle(scene, savedPackagesById) {
  if (DEFAULT_SCENE_TITLES[scene.name]) return DEFAULT_SCENE_TITLES[scene.name];
  const pkgName = String(savedPackagesById.get(scene.id)?.name ?? '').trim();
  if (pkgName && pkgName !== scene.name) {
    // Strip leading FMEA prefix like "PLNTC-09-011-02 " so leaf titles stay concise under the FMEA subgroup.
    const cleaned = pkgName.replace(/^[A-Z]{2,8}-\d+(?:-\d+)*\s+/, '').trim();
    if (cleaned) return cleaned.slice(0, 48);
  }
  return '';
}

/**
 * Reconciles a persisted (or empty) SceneCatalog against the live pb.txt library and optional saved case packages.
 * Guarantees every pb.txt category has a TopGroup + default SubGroup, and every scenario maps to a valid SubGroup.
 */
export function reconcileSceneCatalog(rawCatalog, library, savedPackages = []) {
  const catalog = normalizeCatalogPayload(rawCatalog);
  const topGroups = catalog.topGroups.map(g => ({ ...g }));
  const subGroups = catalog.subGroups.map(g => ({ ...g }));
  const sceneSubGroup = { ...catalog.sceneSubGroup };
  const sceneTitles = { ...catalog.sceneTitles };

  const savedById = new Map();
  for (const pkg of Array.isArray(savedPackages) ? savedPackages : []) {
    if (pkg && Number.isFinite(Number(pkg.id))) savedById.set(Number(pkg.id), pkg);
  }

  const topByKey = new Map(topGroups.map(g => [g.key, g]));
  const topByPbCat = new Map(topGroups.map(g => [g.pbCategory, g]));
  const subByKey = new Map(subGroups.map(g => [g.key, g]));

  const ensureTopGroup = (pbCategory) => {
    const rawCat = String(pbCategory ?? '').trim() || 'uncategorized';
    let top = topByPbCat.get(rawCat) ?? topByKey.get(rawCat);
    if (!top) {
      const title = DEFAULT_TOP_GROUP_LABELS[rawCat] ?? rawCat;
      // If another TopGroup already shares this Chinese title (e.g. fmea_cut_in -> 变道与切入), reuse it only if pbCategory matches; otherwise keep distinct key.
      const key = topByKey.has(rawCat) ? makeUniqueKey('tg', new Set(topByKey.keys())) : rawCat;
      top = { key, title, pbCategory: rawCat };
      topGroups.push(top);
      topByKey.set(top.key, top);
      topByPbCat.set(top.pbCategory, top);
    }
    const defKey = defaultSubGroupKey(top.key);
    if (!subByKey.has(defKey)) {
      const defSub = { key: defKey, parent: top.key, title: DEFAULT_SUBGROUP_TITLE, isDefault: true };
      subGroups.push(defSub);
      subByKey.set(defKey, defSub);
    }
    return top;
  };

  // Ensure every existing topGroup has its default subgroup
  for (const top of [...topGroups]) {
    const defKey = defaultSubGroupKey(top.key);
    if (!subByKey.has(defKey)) {
      const defSub = { key: defKey, parent: top.key, title: DEFAULT_SUBGROUP_TITLE, isDefault: true };
      subGroups.push(defSub);
      subByKey.set(defKey, defSub);
    }
  }

  // Ensure all library categories exist
  const libCategories = Array.isArray(library?.categories) ? library.categories : [];
  for (const cat of libCategories) ensureTopGroup(cat);

  const scenarios = Array.isArray(library?.scenarios) ? library.scenarios : [];
  for (const scene of scenarios) {
    const sceneCat = String(scene.category ?? '').trim() || 'uncategorized';
    const top = ensureTopGroup(sceneCat);
    const idKey = String(scene.id);
    const existingSubKey = sceneSubGroup[idKey];
    if (!existingSubKey || !subByKey.has(existingSubKey)) {
      const inferredSubTitle = inferSourceSubGroup(scene, savedById);
      if (inferredSubTitle) {
        let sub = subGroups.find(g => g.parent === top.key && g.title === inferredSubTitle);
        if (!sub) {
          const key = `${top.key}::${inferredSubTitle}`;
          const finalKey = subByKey.has(key) ? makeUniqueKey(`${top.key}::sg`, new Set(subByKey.keys())) : key;
          sub = { key: finalKey, parent: top.key, title: inferredSubTitle, isDefault: false };
          // Insert FMEA subgroups before the default bucket of this parent
          const defIdx = subGroups.findIndex(g => g.key === defaultSubGroupKey(top.key));
          if (defIdx >= 0) subGroups.splice(defIdx, 0, sub);
          else subGroups.push(sub);
          subByKey.set(sub.key, sub);
        }
        sceneSubGroup[idKey] = sub.key;
      } else {
        sceneSubGroup[idKey] = defaultSubGroupKey(top.key);
      }
    }
    if (!sceneTitles[idKey]) {
      const inferredTitle = inferDefaultSceneTitle(scene, savedById);
      if (inferredTitle) sceneTitles[idKey] = inferredTitle;
    }
  }

  // Ensure at least one TopGroup exists even on empty library
  if (topGroups.length === 0) ensureTopGroup('uncategorized');

  return { version: 1, topGroups, subGroups, sceneSubGroup, sceneTitles };
}

export function getSceneDisplayTitle(catalog, scene) {
  if (!scene) return '';
  return catalog?.sceneTitles?.[String(scene.id)] || DEFAULT_SCENE_TITLES[scene.name] || scene.name;
}

export function getSceneLocation(catalog, scene) {
  if (!catalog || !scene) return { topGroup: null, subGroup: null };
  const subKey = catalog.sceneSubGroup[String(scene.id)];
  let subGroup = catalog.subGroups.find(g => g.key === subKey) ?? null;
  if (!subGroup) {
    const cat = String(scene.category ?? '').trim() || 'uncategorized';
    const top = catalog.topGroups.find(g => g.pbCategory === cat || g.key === cat) ?? catalog.topGroups[0] ?? null;
    if (top) subGroup = catalog.subGroups.find(g => g.key === defaultSubGroupKey(top.key)) ?? null;
  }
  const topGroup = subGroup ? (catalog.topGroups.find(g => g.key === subGroup.parent) ?? null) : null;
  return { topGroup, subGroup };
}

export function createTopGroup(catalog, rawTitle, existingPbCategories = []) {
  const title = String(rawTitle ?? '').trim().slice(0, 48);
  if (!title) throw new Error('请输入大类名称');
  if (catalog.topGroups.some(g => g.title === title)) throw new Error(`大类「${title}」已存在`);
  const usedKeys = new Set(catalog.topGroups.map(g => g.key));
  const pbCategory = slugifyPbCategory(title, [
    ...existingPbCategories,
    ...catalog.topGroups.map(g => g.pbCategory),
  ]);
  const key = usedKeys.has(pbCategory) ? makeUniqueKey('tg', usedKeys) : pbCategory;
  const topGroup = { key, title, pbCategory };
  const defSub = { key: defaultSubGroupKey(key), parent: key, title: DEFAULT_SUBGROUP_TITLE, isDefault: true };
  return {
    catalog: {
      ...catalog,
      topGroups: [...catalog.topGroups, topGroup],
      subGroups: [...catalog.subGroups, defSub],
    },
    topGroup,
    defaultSubGroup: defSub,
  };
}

export function renameTopGroup(catalog, topKey, rawTitle) {
  const title = String(rawTitle ?? '').trim().slice(0, 48);
  if (!title) throw new Error('请输入大类名称');
  if (catalog.topGroups.some(g => g.key !== topKey && g.title === title)) {
    throw new Error(`大类「${title}」已存在`);
  }
  return {
    ...catalog,
    topGroups: catalog.topGroups.map(g => (g.key === topKey ? { ...g, title } : g)),
  };
}

export function canDeleteTopGroup(catalog, topKey, scenarios) {
  if (catalog.topGroups.length <= 1) return { ok: false, reason: '至少保留一个大类' };
  const childSubs = catalog.subGroups.filter(g => g.parent === topKey);
  const subKeys = new Set(childSubs.map(g => g.key));
  const customSubs = childSubs.filter(g => !g.isDefault);
  if (customSubs.length > 0) return { ok: false, reason: '请先移除或删除该大类下的小类' };
  const hasScenes = (scenarios ?? []).some(s => subKeys.has(catalog.sceneSubGroup[String(s.id)]));
  if (hasScenes) return { ok: false, reason: '仅空目录可删除，请先移走或删除里面的场景' };
  return { ok: true, reason: '' };
}

export function deleteTopGroup(catalog, topKey, scenarios) {
  const check = canDeleteTopGroup(catalog, topKey, scenarios);
  if (!check.ok) throw new Error(check.reason);
  const removedSubKeys = new Set(catalog.subGroups.filter(g => g.parent === topKey).map(g => g.key));
  const nextSceneSub = { ...catalog.sceneSubGroup };
  for (const [id, sk] of Object.entries(nextSceneSub)) {
    if (removedSubKeys.has(sk)) delete nextSceneSub[id];
  }
  return {
    ...catalog,
    topGroups: catalog.topGroups.filter(g => g.key !== topKey),
    subGroups: catalog.subGroups.filter(g => g.parent !== topKey),
    sceneSubGroup: nextSceneSub,
  };
}

export function createSubGroup(catalog, parentKey, rawTitle) {
  const title = String(rawTitle ?? '').trim().slice(0, 48);
  if (!title) throw new Error('请输入小类名称');
  if (!catalog.topGroups.some(g => g.key === parentKey)) throw new Error('所属大类不存在');
  if (catalog.subGroups.some(g => g.parent === parentKey && g.title === title)) {
    throw new Error(`该大类下已存在小类「${title}」`);
  }
  const usedKeys = new Set(catalog.subGroups.map(g => g.key));
  const key = makeUniqueKey(`${parentKey}::sg`, usedKeys);
  const subGroup = { key, parent: parentKey, title, isDefault: false };
  const subGroups = [...catalog.subGroups];
  const defIdx = subGroups.findIndex(g => g.key === defaultSubGroupKey(parentKey));
  if (defIdx >= 0) subGroups.splice(defIdx, 0, subGroup);
  else subGroups.push(subGroup);
  return {
    catalog: { ...catalog, subGroups },
    subGroup,
  };
}

export function renameSubGroup(catalog, subKey, rawTitle) {
  const target = catalog.subGroups.find(g => g.key === subKey);
  if (!target) throw new Error('小类不存在');
  if (target.isDefault) throw new Error('默认收纳小类不可重命名');
  const title = String(rawTitle ?? '').trim().slice(0, 48);
  if (!title) throw new Error('请输入小类名称');
  if (catalog.subGroups.some(g => g.parent === target.parent && g.key !== subKey && g.title === title)) {
    throw new Error(`该大类下已存在小类「${title}」`);
  }
  return {
    ...catalog,
    subGroups: catalog.subGroups.map(g => (g.key === subKey ? { ...g, title } : g)),
  };
}

export function moveSubGroup(catalog, subKey, targetParentKey) {
  const target = catalog.subGroups.find(g => g.key === subKey);
  if (!target) throw new Error('小类不存在');
  if (target.isDefault) throw new Error('默认收纳小类不可移动');
  const destTop = catalog.topGroups.find(g => g.key === targetParentKey);
  if (!destTop) throw new Error('目标大类不存在');
  if (target.parent === targetParentKey) return { catalog, targetPbCategory: destTop.pbCategory };
  if (catalog.subGroups.some(g => g.parent === targetParentKey && g.title === target.title)) {
    throw new Error(`目标大类下已存在同名小类「${target.title}」`);
  }
  const updated = { ...target, parent: targetParentKey };
  const rest = catalog.subGroups.filter(g => g.key !== subKey);
  const defIdx = rest.findIndex(g => g.key === defaultSubGroupKey(targetParentKey));
  if (defIdx >= 0) rest.splice(defIdx, 0, updated);
  else rest.push(updated);
  return {
    catalog: { ...catalog, subGroups: rest },
    targetPbCategory: destTop.pbCategory,
  };
}

export function canDeleteSubGroup(catalog, subKey, scenarios) {
  const target = catalog.subGroups.find(g => g.key === subKey);
  if (!target) return { ok: false, reason: '小类不存在' };
  if (target.isDefault) return { ok: false, reason: '保留默认收纳小类，不可删除' };
  const hasScenes = (scenarios ?? []).some(s => catalog.sceneSubGroup[String(s.id)] === subKey);
  if (hasScenes) return { ok: false, reason: '仅空目录可删除，请先移走或删除里面的场景' };
  return { ok: true, reason: '' };
}

export function deleteSubGroup(catalog, subKey, scenarios) {
  const check = canDeleteSubGroup(catalog, subKey, scenarios);
  if (!check.ok) throw new Error(check.reason);
  const nextSceneSub = { ...catalog.sceneSubGroup };
  for (const [id, sk] of Object.entries(nextSceneSub)) {
    if (sk === subKey) delete nextSceneSub[id];
  }
  return {
    ...catalog,
    subGroups: catalog.subGroups.filter(g => g.key !== subKey),
    sceneSubGroup: nextSceneSub,
  };
}

export function moveSceneToSubGroup(catalog, sceneId, targetSubKey) {
  const sub = catalog.subGroups.find(g => g.key === targetSubKey);
  if (!sub) throw new Error('目标小类不存在');
  const top = catalog.topGroups.find(g => g.key === sub.parent);
  if (!top) throw new Error('目标大类不存在');
  return {
    catalog: {
      ...catalog,
      sceneSubGroup: {
        ...catalog.sceneSubGroup,
        [String(sceneId)]: sub.key,
      },
    },
    targetPbCategory: top.pbCategory,
    topGroup: top,
    subGroup: sub,
  };
}

export function setSceneDisplayTitle(catalog, sceneId, rawTitle) {
  const idKey = String(sceneId);
  const trimmed = String(rawTitle ?? '').trim().slice(0, 48);
  const nextTitles = { ...catalog.sceneTitles };
  if (trimmed) nextTitles[idKey] = trimmed;
  else delete nextTitles[idKey];
  return { ...catalog, sceneTitles: nextTitles };
}

export function remapSceneIdInCatalog(catalog, oldId, newId) {
  if (oldId === newId) return catalog;
  const oldKey = String(oldId);
  const newKey = String(newId);
  const sceneSubGroup = { ...catalog.sceneSubGroup };
  const sceneTitles = { ...catalog.sceneTitles };
  if (oldKey in sceneSubGroup) {
    sceneSubGroup[newKey] = sceneSubGroup[oldKey];
    delete sceneSubGroup[oldKey];
  }
  if (oldKey in sceneTitles) {
    sceneTitles[newKey] = sceneTitles[oldKey];
    delete sceneTitles[oldKey];
  }
  return { ...catalog, sceneSubGroup, sceneTitles };
}

export function removeSceneFromCatalog(catalog, sceneId) {
  const idKey = String(sceneId);
  const sceneSubGroup = { ...catalog.sceneSubGroup };
  const sceneTitles = { ...catalog.sceneTitles };
  delete sceneSubGroup[idKey];
  delete sceneTitles[idKey];
  return { ...catalog, sceneSubGroup, sceneTitles };
}
