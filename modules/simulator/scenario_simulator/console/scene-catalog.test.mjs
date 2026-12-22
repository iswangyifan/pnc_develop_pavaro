import assert from 'node:assert/strict';
import {
  DEFAULT_SUBGROUP_TITLE,
  canDeleteSubGroup,
  canDeleteTopGroup,
  createEmptyCatalog,
  createSubGroup,
  createTopGroup,
  defaultSubGroupKey,
  deleteSubGroup,
  deleteTopGroup,
  getSceneDisplayTitle,
  getSceneLocation,
  moveSceneToSubGroup,
  moveSubGroup,
  normalizeCatalogPayload,
  reconcileSceneCatalog,
  remapSceneIdInCatalog,
  removeSceneFromCatalog,
  renameSubGroup,
  renameTopGroup,
  setSceneDisplayTitle,
} from './scene-catalog.mjs';

const sampleLibrary = {
  active_scenario_id: 913,
  categories: ['cut_in', 'front', 'uncategorized'],
  scenarios: [
    { id: 913, name: 'plntc_09_011_02_event_cut', category: 'cut_in', objects: [] },
    { id: 914, name: 'plntc_09_011_02_event_cut_neighbor_control', category: 'cut_in', objects: [] },
    { id: 901, name: 'case_901', category: 'cut_in', objects: [] },
    { id: 101, name: 'front_slow_car', category: 'front', objects: [] },
    { id: 930, name: 'case_930', category: 'uncategorized', objects: [] },
  ],
};

const samplePackages = [
  { id: 901, name: 'PLNTC-09-011-02 切入组(试拟)', source_case_id: 'PLNTC-09-011-02' },
  { id: 913, name: 'plntc_09_011_02_event_cut', source_case_id: 'PLNTC-09-011-02' },
  { id: 914, name: 'plntc_09_011_02_event_cut_neighbor_control', source_case_id: 'PLNTC-09-011-02' },
];

// 1. Reconcile from empty catalog infers Chinese labels + FMEA subgroups + default buckets
let cat = reconcileSceneCatalog(null, sampleLibrary, samplePackages);
assert.equal(cat.topGroups.find(g => g.key === 'cut_in')?.title, '变道与切入');
assert.equal(cat.topGroups.find(g => g.key === 'front')?.title, '前方目标');
assert.equal(cat.topGroups.find(g => g.key === 'uncategorized')?.title, '未分类');
for (const top of cat.topGroups) {
  assert.ok(cat.subGroups.some(s => s.key === defaultSubGroupKey(top.key) && s.isDefault && s.title === DEFAULT_SUBGROUP_TITLE));
}
const loc913 = getSceneLocation(cat, sampleLibrary.scenarios[0]);
assert.equal(loc913.topGroup?.title, '变道与切入');
assert.equal(loc913.subGroup?.title, 'PLNTC-09-011-02');
assert.equal(getSceneDisplayTitle(cat, sampleLibrary.scenarios[0]), '左侧邻车切入');
assert.equal(getSceneDisplayTitle(cat, sampleLibrary.scenarios[2]), '切入组(试拟)');
assert.equal(getSceneDisplayTitle(cat, sampleLibrary.scenarios[3]), '前方慢车');

// 2. TopGroup CRUD + non-empty protection
const addedTop = createTopGroup(cat, '高速匝道', sampleLibrary.categories);
cat = addedTop.catalog;
assert.equal(addedTop.topGroup.title, '高速匝道');
assert.match(addedTop.topGroup.pbCategory, /^[A-Za-z][A-Za-z0-9_]*$/);
assert.throws(() => createTopGroup(cat, '高速匝道'), /已存在/);

cat = renameTopGroup(cat, addedTop.topGroup.key, '高速互通匝道');
assert.equal(cat.topGroups.find(g => g.key === addedTop.topGroup.key)?.title, '高速互通匝道');

// Cannot delete non-empty topGroup
assert.equal(canDeleteTopGroup(cat, 'cut_in', sampleLibrary.scenarios).ok, false);
assert.throws(() => deleteTopGroup(cat, 'cut_in', sampleLibrary.scenarios));

// 3. SubGroup CRUD + move + default protection
const addedSub = createSubGroup(cat, addedTop.topGroup.key, 'S17-匝道汇入');
cat = addedSub.catalog;
assert.equal(addedSub.subGroup.parent, addedTop.topGroup.key);
assert.equal(canDeleteSubGroup(cat, defaultSubGroupKey(addedTop.topGroup.key), sampleLibrary.scenarios).ok, false);
assert.throws(() => renameSubGroup(cat, defaultSubGroupKey(addedTop.topGroup.key), '改名'));

cat = renameSubGroup(cat, addedSub.subGroup.key, 'S17-主路汇入');
assert.equal(cat.subGroups.find(g => g.key === addedSub.subGroup.key)?.title, 'S17-主路汇入');

// Move scene into new subgroup -> cannot delete subgroup while occupied
const movedScene = moveSceneToSubGroup(cat, 930, addedSub.subGroup.key);
cat = movedScene.catalog;
assert.equal(movedScene.targetPbCategory, addedTop.topGroup.pbCategory);
assert.equal(canDeleteSubGroup(cat, addedSub.subGroup.key, sampleLibrary.scenarios).ok, false);

// Move subgroup to another topGroup
const movedSub = moveSubGroup(cat, addedSub.subGroup.key, 'front');
cat = movedSub.catalog;
assert.equal(movedSub.targetPbCategory, 'front');
assert.equal(cat.subGroups.find(g => g.key === addedSub.subGroup.key)?.parent, 'front');

// Now original topGroup is empty & has no custom subgroups -> can delete
assert.equal(canDeleteTopGroup(cat, addedTop.topGroup.key, sampleLibrary.scenarios).ok, true);
cat = deleteTopGroup(cat, addedTop.topGroup.key, sampleLibrary.scenarios);
assert.equal(cat.topGroups.some(g => g.key === addedTop.topGroup.key), false);

// Move scene out, then delete subgroup
cat = moveSceneToSubGroup(cat, 930, defaultSubGroupKey('uncategorized')).catalog;
assert.equal(canDeleteSubGroup(cat, addedSub.subGroup.key, sampleLibrary.scenarios).ok, true);
cat = deleteSubGroup(cat, addedSub.subGroup.key, sampleLibrary.scenarios);
assert.equal(cat.subGroups.some(g => g.key === addedSub.subGroup.key), false);

// 4. Display title, ID remap, delete cleanup, and JSON round-trip
cat = setSceneDisplayTitle(cat, 930, '自定义测试场景');
assert.equal(getSceneDisplayTitle(cat, { id: 930, name: 'case_930' }), '自定义测试场景');
cat = remapSceneIdInCatalog(cat, 930, 999);
assert.equal(cat.sceneTitles['930'], undefined);
assert.equal(cat.sceneTitles['999'], '自定义测试场景');
assert.equal(cat.sceneSubGroup['999'], defaultSubGroupKey('uncategorized'));

const roundTrip = normalizeCatalogPayload(JSON.parse(JSON.stringify(cat)));
assert.deepEqual(roundTrip, cat);

cat = removeSceneFromCatalog(cat, 999);
assert.equal(cat.sceneTitles['999'], undefined);
assert.equal(cat.sceneSubGroup['999'], undefined);
assert.deepEqual(createEmptyCatalog().topGroups, []);

console.log('PASS scene-catalog: reconcile, 3-level CRUD, empty-delete guard, ID remap, JSON round-trip');
