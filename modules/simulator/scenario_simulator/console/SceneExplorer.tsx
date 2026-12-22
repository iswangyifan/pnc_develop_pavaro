import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import {
  acceptPbTxtDraft,
  addLibraryCategory,
  createVirtualScene,
  nextVirtualSceneId,
  sceneCategory,
  type VirtualSceneConfig,
  type VirtualSceneLibraryConfig,
} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import type { VirtualSceneSidebarProps } from '../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow';
import {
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
  reconcileSceneCatalog,
  remapSceneIdInCatalog,
  removeSceneFromCatalog,
  renameSubGroup,
  renameTopGroup,
  setSceneDisplayTitle,
} from './scene-catalog.mjs';
import './scene-explorer.css';

interface TopGroup {
  key: string;
  title: string;
  pbCategory: string;
}

interface SubGroup {
  key: string;
  parent: string;
  title: string;
  isDefault?: boolean;
}

interface SceneCatalog {
  version: 1;
  topGroups: TopGroup[];
  subGroups: SubGroup[];
  sceneSubGroup: Record<string, string>;
  sceneTitles: Record<string, string>;
}

interface SavedPackageBrief {
  id: number;
  name?: string;
  source_case_id?: string;
}

const PREFS_KEY = 'pnc-scene-explorer-prefs-v1';
const CATALOG_BACKUP_KEY = 'pnc-scene-catalog-backup-v1';

function loadPrefs(): { favorites: number[]; recents: number[] } {
  try {
    const raw = JSON.parse(localStorage.getItem(PREFS_KEY) || '{}');
    return {
      favorites: Array.isArray(raw.favorites) ? raw.favorites.map(Number).filter(Number.isFinite) : [],
      recents: Array.isArray(raw.recents) ? raw.recents.map(Number).filter(Number.isFinite) : [],
    };
  } catch {
    return { favorites: [], recents: [] };
  }
}

function savePrefs(favorites: number[], recents: number[]) {
  try {
    localStorage.setItem(PREFS_KEY, JSON.stringify({ favorites, recents: recents.slice(0, 30) }));
  } catch {}
}

type IconName = 'folder' | 'open' | 'star' | 'plus' | 'more' | 'arrow' | 'file' | 'fold' | 'layers';

const ICON_PATHS: Record<IconName, string> = {
  folder: 'M3 6h7l2 2h9v12H3zM4 11h16',
  open: 'M2 19V5h7l3 3h9v3M2 19l4-8h16l-4 8z',
  star: 'M12 3l3 6 6 1-4.5 4.5 1 6L12 18l-5.5 2.5 1-6L3 10l6-1z',
  plus: 'M4 12h16M12 4v16',
  more: 'M5 12h.1m6.9 0h.1m6.9 0h.1',
  arrow: 'M9 5l7 7-7 7',
  file: 'M5 3h10l4 4v14H5zM9 10h6M9 14h6',
  fold: 'M5 9l7-6 7 6M5 15l7 6 7-6',
  layers: 'M2 7l10-4 10 4-10 5zM2 12l10 5 10-5M2 17l10 5 10-5',
};

function Icon({ name }: { name: IconName }) {
  return (
    <svg
      width="15"
      height="15"
      viewBox="0 0 24 24"
      fill="none"
      stroke="currentColor"
      strokeWidth={name === 'more' ? 3 : 1.7}
      strokeLinecap="round"
      strokeLinejoin="round"
      aria-hidden="true"
    >
      <path d={ICON_PATHS[name]} />
    </svg>
  );
}

type MenuState =
  | { x: number; y: number; kind: 'root' }
  | { x: number; y: number; kind: 'top'; group: TopGroup }
  | { x: number; y: number; kind: 'sub'; group: SubGroup }
  | { x: number; y: number; kind: 'scene'; scene: VirtualSceneConfig };

type DialogState =
  | { op: 'create-top'; name: string; err: string }
  | { op: 'rename-top'; group: TopGroup; name: string; err: string }
  | { op: 'delete-top'; group: TopGroup; err: string }
  | { op: 'create-sub'; parent: TopGroup; name: string; err: string }
  | { op: 'rename-sub'; group: SubGroup; name: string; err: string }
  | { op: 'move-sub'; group: SubGroup; to: string; err: string }
  | { op: 'delete-sub'; group: SubGroup; err: string }
  | { op: 'create-scene'; sub: SubGroup; name: string; err: string }
  | { op: 'duplicate-scene'; scene: VirtualSceneConfig; sub: SubGroup; name: string; err: string }
  | { op: 'move-scene'; scene: VirtualSceneConfig; to: string; err: string }
  | { op: 'edit-scene'; scene: VirtualSceneConfig; displayName: string; pbName: string; id: number; to: string; err: string }
  | { op: 'delete-scene'; scene: VirtualSceneConfig; err: string };

export interface SceneExplorerProps extends VirtualSceneSidebarProps {
  reservedSceneIds?: number[];
  onSceneCreated?: (sceneId: number, mode: 'blank' | 'duplicate') => void;
}

export function SceneExplorer(props: SceneExplorerProps) {
  const {
    library,
    scene,
    loaded,
    caseIdError,
    duplicateIdMessage,
    sceneStatusText,
    metaSlot,
    reservedSceneIds,
    onSelectScene,
    onCommitLibrary,
    onCommitScene,
    onChangeSceneId,
    onRemoveSceneById,
    onSceneCreated,
  } = props;

  const [tab, setTab] = useState<0 | 1 | 2>(0);
  const [query, setQuery] = useState('');
  const [expanded, setExpanded] = useState<string[]>([]);
  const [prefs, setPrefs] = useState(loadPrefs);
  const [savedPackages, setSavedPackages] = useState<SavedPackageBrief[]>([]);
  const [rawCatalog, setRawCatalog] = useState<SceneCatalog | null>(() => {
    try {
      const cached = localStorage.getItem(CATALOG_BACKUP_KEY);
      return cached ? JSON.parse(cached) : null;
    } catch {
      return null;
    }
  });
  const [catalogLoaded, setCatalogLoaded] = useState(false);
  const [menu, setMenu] = useState<MenuState | null>(null);
  const [dialog, setDialog] = useState<DialogState | null>(null);
  const [metaOpen, setMetaOpen] = useState(false);
  const [dropTarget, setDropTarget] = useState<string | null>(null);

  const metaRef = useRef<HTMLDivElement>(null);
  const saveTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const previousSceneIdRef = useRef<number | undefined>(undefined);

  // Load persisted companion catalog + saved case packages on mount
  useEffect(() => {
    let cancelled = false;
    void (async () => {
      try {
        const [catRes, casesRes] = await Promise.all([
          fetch('/api/scene-catalog', { cache: 'no-store' }).catch(() => null),
          fetch('/api/case-packages', { cache: 'no-store' }).catch(() => null),
        ]);
        if (cancelled) return;
        if (casesRes && casesRes.ok) {
          const data = await casesRes.json().catch(() => null);
          const list = Array.isArray(data) ? data : Array.isArray(data?.cases) ? data.cases : [];
          if (!cancelled) setSavedPackages(list);
        }
        if (catRes && catRes.ok) {
          const data = await catRes.json().catch(() => null);
          if (!cancelled && data?.ok && data.exists && data.catalog) {
            setRawCatalog(data.catalog);
          }
        }
      } finally {
        if (!cancelled) setCatalogLoaded(true);
      }
    })();
    return () => {
      cancelled = true;
    };
  }, []);

  const catalog: SceneCatalog = useMemo(
    () => reconcileSceneCatalog(rawCatalog ?? createEmptyCatalog(), library, savedPackages),
    [rawCatalog, library, savedPackages],
  );

  const persistCatalog = useCallback((next: SceneCatalog, immediate = false) => {
    setRawCatalog(next);
    try {
      localStorage.setItem(CATALOG_BACKUP_KEY, JSON.stringify(next));
    } catch {}
    if (saveTimerRef.current) {
      clearTimeout(saveTimerRef.current);
      saveTimerRef.current = null;
    }
    const flush = () => {
      void fetch('/api/scene-catalog', {
        method: 'PUT',
        headers: { 'Content-Type': 'application/json; charset=utf-8' },
        body: JSON.stringify({ catalog: next }),
      }).catch(() => {});
    };
    if (immediate) flush();
    else saveTimerRef.current = setTimeout(flush, 240);
  }, []);

  // Persist initial reconciled catalog once when backend has no catalog file yet and library is loaded
  const initializedRef = useRef(false);
  useEffect(() => {
    if (!loaded || !catalogLoaded || initializedRef.current) return;
    initializedRef.current = true;
    if (rawCatalog == null && catalog.topGroups.length > 0) {
      persistCatalog(catalog, true);
    }
  }, [loaded, catalogLoaded, rawCatalog, catalog, persistCatalog]);

  const activeLocation = useMemo(() => getSceneLocation(catalog, scene), [catalog, scene]);

  // Auto-expand active scene's folder chain and record in recents
  useEffect(() => {
    if (!loaded || !scene) return;
    const topKey = activeLocation.topGroup?.key;
    const subKey = activeLocation.subGroup?.key;
    if (topKey || subKey) {
      setExpanded(prev => {
        const next = new Set(prev);
        if (topKey) next.add(topKey);
        if (subKey) next.add(subKey);
        return next.size === prev.length ? prev : [...next];
      });
    }
    if (previousSceneIdRef.current !== scene.id) {
      previousSceneIdRef.current = scene.id;
      setPrefs(prev => {
        const recents = [scene.id, ...prev.recents.filter(id => id !== scene.id)].slice(0, 30);
        savePrefs(prev.favorites, recents);
        return { ...prev, recents };
      });
      requestAnimationFrame(() => {
        document.querySelector('.xp-list .xp-leaf.on')?.scrollIntoView({ block: 'nearest' });
      });
    }
  }, [loaded, scene?.id, activeLocation.topGroup?.key, activeLocation.subGroup?.key]);

  // Dismiss menus and topbar popover on outside click / Escape
  useEffect(() => {
    if (!menu && !metaOpen) return;
    const onPointerDown = (event: MouseEvent) => {
      const target = event.target as HTMLElement | null;
      if (menu && !target?.closest('.xp-menu')) setMenu(null);
      if (metaOpen && metaRef.current && target && !metaRef.current.contains(target)) setMetaOpen(false);
    };
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.key === 'Escape') {
        setMenu(null);
        setMetaOpen(false);
      }
    };
    document.addEventListener('pointerdown', onPointerDown, true);
    document.addEventListener('keydown', onKeyDown, true);
    return () => {
      document.removeEventListener('pointerdown', onPointerDown, true);
      document.removeEventListener('keydown', onKeyDown, true);
    };
  }, [menu, metaOpen]);

  const openMenuAt = (event: React.MouseEvent, payload: Omit<MenuState, 'x' | 'y'>) => {
    event.preventDefault();
    event.stopPropagation();
    const x = Math.max(8, Math.min(window.innerWidth - 208, event.clientX));
    const y = Math.max(8, Math.min(window.innerHeight - 256, event.clientY));
    setMenu({ ...payload, x, y } as MenuState);
  };

  const toggleExpand = (key: string) => {
    setExpanded(prev => (prev.includes(key) ? prev.filter(k => k !== key) : [...prev, key]));
  };

  const toggleExpandAll = () => {
    setTab(0);
    setQuery('');
    const allKeys = [...catalog.topGroups.map(g => g.key), ...catalog.subGroups.map(g => g.key)];
    setExpanded(prev => (prev.length >= catalog.topGroups.length ? [] : allKeys));
  };

  const toggleFavorite = (sceneId: number) => {
    setPrefs(prev => {
      const favorites = prev.favorites.includes(sceneId)
        ? prev.favorites.filter(id => id !== sceneId)
        : [...prev.favorites, sceneId];
      savePrefs(favorites, prev.recents);
      return { ...prev, favorites };
    });
  };

  const scenesBySubGroup = useMemo(() => {
    const map = new Map<string, VirtualSceneConfig[]>();
    for (const s of library.scenarios) {
      const loc = getSceneLocation(catalog, s);
      const key = loc.subGroup?.key ?? defaultSubGroupKey(catalog.topGroups[0]?.key ?? 'uncategorized');
      const list = map.get(key) ?? [];
      list.push(s);
      map.set(key, list);
    }
    return map;
  }, [catalog, library.scenarios]);

  const countTopGroupScenes = useCallback(
    (topKey: string) => {
      let total = 0;
      for (const sub of catalog.subGroups) {
        if (sub.parent === topKey) total += (scenesBySubGroup.get(sub.key) ?? []).length;
      }
      return total;
    },
    [catalog.subGroups, scenesBySubGroup],
  );

  const normalizedQuery = query.trim().toLowerCase();

  const flatMatches = useMemo(() => {
    let base: VirtualSceneConfig[];
    if (tab === 1) {
      const byId = new Map(library.scenarios.map(s => [s.id, s]));
      base = prefs.recents.map(id => byId.get(id)).filter((s): s is VirtualSceneConfig => Boolean(s));
    } else if (tab === 2) {
      const favSet = new Set(prefs.favorites);
      base = library.scenarios.filter(s => favSet.has(s.id));
    } else {
      base = library.scenarios;
    }
    if (!normalizedQuery) return base;
    return base.filter(item => {
      const display = getSceneDisplayTitle(catalog, item);
      const loc = getSceneLocation(catalog, item);
      return [
        display,
        item.name,
        `#${item.id}`,
        String(item.id),
        loc.topGroup?.title ?? '',
        loc.subGroup?.title ?? '',
        sceneCategory(item),
      ].some(field => field.toLowerCase().includes(normalizedQuery));
    });
  }, [tab, library.scenarios, prefs.recents, prefs.favorites, normalizedQuery, catalog]);

  const applyMoveScene = (targetScene: VirtualSceneConfig, targetSubKey: string) => {
    const res = moveSceneToSubGroup(catalog, targetScene.id, targetSubKey);
    persistCatalog(res.catalog, true);
    setExpanded(prev => [...new Set([...prev, res.topGroup.key, res.subGroup.key])]);
    if (sceneCategory(targetScene) !== res.targetPbCategory) {
      const withCat = addLibraryCategory(library, res.targetPbCategory);
      onCommitLibrary({
        ...withCat,
        scenarios: withCat.scenarios.map(item =>
          item.id === targetScene.id ? { ...item, category: res.targetPbCategory } : item,
        ),
      });
    }
  };

  const handleChangeSceneIdWithCatalog = (oldId: number, nextId: number) => {
    const id = Math.trunc(nextId);
    if (!Number.isFinite(id) || id <= 0 || id === oldId) {
      onChangeSceneId(nextId);
      return;
    }
    const taken = library.scenarios.some(item => item.id === id);
    if (taken) {
      onChangeSceneId(nextId);
      return;
    }
    const remapped = remapSceneIdInCatalog(catalog, oldId, id);
    persistCatalog(remapped, true);
    setPrefs(prev => {
      const favorites = prev.favorites.map(f => (f === oldId ? id : f));
      const recents = prev.recents.map(r => (r === oldId ? id : r));
      savePrefs(favorites, recents);
      return { favorites, recents };
    });
    onChangeSceneId(id);
  };

  const createSceneInSubGroup = (sub: SubGroup, displayName: string, sourceScene?: VirtualSceneConfig) => {
    const top = catalog.topGroups.find(g => g.key === sub.parent) ?? catalog.topGroups[0];
    const pbCat = top?.pbCategory ?? 'uncategorized';
    const existing = [...library.scenarios, ...(reservedSceneIds ?? []).map(id => ({ id }))];
    const id = nextVirtualSceneId(existing);
    let nextScene: VirtualSceneConfig;
    if (sourceScene) {
      nextScene = structuredClone(sourceScene);
      nextScene.id = id;
      nextScene.name = `${sourceScene.name}_copy_${id}`;
      nextScene.category = pbCat;
    } else {
      nextScene = createVirtualScene(existing, { id, name: `case_${id}`, category: pbCat });
    }
    const withCat = addLibraryCategory(library, pbCat);
    onCommitLibrary({
      ...withCat,
      scenarios: [...withCat.scenarios, nextScene],
      active_scenario_id: nextScene.id,
    });
    let nextCatalog = moveSceneToSubGroup(catalog, nextScene.id, sub.key).catalog;
    const trimmed = displayName.trim();
    if (trimmed) {
      nextCatalog = setSceneDisplayTitle(nextCatalog, nextScene.id, trimmed);
    } else if (sourceScene) {
      const srcTitle = getSceneDisplayTitle(catalog, sourceScene);
      if (srcTitle && srcTitle !== sourceScene.name) {
        nextCatalog = setSceneDisplayTitle(nextCatalog, nextScene.id, `${srcTitle} · 副本`);
      }
    }
    persistCatalog(nextCatalog, true);
    setExpanded(prev => [...new Set([...prev, top?.key ?? '', sub.key].filter(Boolean))]);
    setTab(0);
    setQuery('');
    onSceneCreated?.(nextScene.id, sourceScene ? 'duplicate' : 'blank');
  };

  const handleDialogSubmit = (event: React.FormEvent) => {
    event.preventDefault();
    if (!dialog) return;
    try {
      if (dialog.op === 'create-top') {
        const res = createTopGroup(catalog, dialog.name, library.categories ?? []);
        persistCatalog(res.catalog, true);
        onCommitLibrary(addLibraryCategory(library, res.topGroup.pbCategory));
        setExpanded(prev => [...new Set([...prev, res.topGroup.key, res.defaultSubGroup.key])]);
        setTab(0);
        setQuery('');
      } else if (dialog.op === 'rename-top') {
        const next = renameTopGroup(catalog, dialog.group.key, dialog.name);
        persistCatalog(next, true);
      } else if (dialog.op === 'delete-top') {
        const next = deleteTopGroup(catalog, dialog.group.key, library.scenarios);
        persistCatalog(next, true);
      } else if (dialog.op === 'create-sub') {
        const res = createSubGroup(catalog, dialog.parent.key, dialog.name);
        persistCatalog(res.catalog, true);
        setExpanded(prev => [...new Set([...prev, dialog.parent.key, res.subGroup.key])]);
        setTab(0);
        setQuery('');
      } else if (dialog.op === 'rename-sub') {
        const next = renameSubGroup(catalog, dialog.group.key, dialog.name);
        persistCatalog(next, true);
      } else if (dialog.op === 'move-sub') {
        const res = moveSubGroup(catalog, dialog.group.key, dialog.to);
        persistCatalog(res.catalog, true);
        const affected = new Set(
          Object.entries(res.catalog.sceneSubGroup)
            .filter(([, sk]) => sk === dialog.group.key)
            .map(([id]) => Number(id)),
        );
        if (affected.size > 0) {
          const withCat = addLibraryCategory(library, res.targetPbCategory);
          onCommitLibrary({
            ...withCat,
            scenarios: withCat.scenarios.map(item =>
              affected.has(item.id) ? { ...item, category: res.targetPbCategory } : item,
            ),
          });
        }
        setExpanded(prev => [...new Set([...prev, dialog.to, dialog.group.key])]);
      } else if (dialog.op === 'delete-sub') {
        const next = deleteSubGroup(catalog, dialog.group.key, library.scenarios);
        persistCatalog(next, true);
      } else if (dialog.op === 'create-scene') {
        createSceneInSubGroup(dialog.sub, dialog.name);
      } else if (dialog.op === 'duplicate-scene') {
        createSceneInSubGroup(dialog.sub, dialog.name, dialog.scene);
      } else if (dialog.op === 'move-scene') {
        applyMoveScene(dialog.scene, dialog.to);
      } else if (dialog.op === 'edit-scene') {
        const targetScene = library.scenarios.find(s => s.id === dialog.scene.id);
        if (!targetScene) {
          setDialog(null);
          return;
        }
        const nextId = Math.trunc(dialog.id);
        if (!Number.isFinite(nextId) || nextId <= 0) {
          throw new Error('case id 必须是正整数');
        }
        if (nextId !== targetScene.id && library.scenarios.some(s => s.id === nextId)) {
          throw new Error(`case id ${nextId} 已存在，请换一个编号`);
        }
        if (!acceptPbTxtDraft(dialog.pbName) || !dialog.pbName.trim()) {
          throw new Error('pb.txt 名称须以英文字母开头，仅含字母、数字和下划线');
        }
        const moved = moveSceneToSubGroup(catalog, targetScene.id, dialog.to);
        let nextCat = setSceneDisplayTitle(moved.catalog, targetScene.id, dialog.displayName);
        if (nextId !== targetScene.id) {
          nextCat = remapSceneIdInCatalog(nextCat, targetScene.id, nextId);
          setPrefs(prev => {
            const favorites = prev.favorites.map(f => (f === targetScene.id ? nextId : f));
            const recents = prev.recents.map(r => (r === targetScene.id ? nextId : r));
            savePrefs(favorites, recents);
            return { favorites, recents };
          });
        }
        persistCatalog(nextCat, true);
        const withCat = addLibraryCategory(library, moved.targetPbCategory);
        onCommitLibrary({
          ...withCat,
          active_scenario_id: library.active_scenario_id === targetScene.id ? nextId : library.active_scenario_id,
          scenarios: withCat.scenarios.map(item =>
            item.id === targetScene.id
              ? { ...item, id: nextId, name: dialog.pbName.trim(), category: moved.targetPbCategory }
              : item,
          ),
        });
        setExpanded(prev => [...new Set([...prev, moved.topGroup.key, moved.subGroup.key])]);
      } else if (dialog.op === 'delete-scene') {
        if (library.scenarios.length <= 1) throw new Error('场景库至少保留 1 个场景');
        const next = removeSceneFromCatalog(catalog, dialog.scene.id);
        persistCatalog(next, true);
        setPrefs(prev => {
          const favorites = prev.favorites.filter(id => id !== dialog.scene.id);
          const recents = prev.recents.filter(id => id !== dialog.scene.id);
          savePrefs(favorites, recents);
          return { favorites, recents };
        });
        onRemoveSceneById(dialog.scene.id);
      }
      setDialog(null);
    } catch (error) {
      setDialog(prev => (prev ? { ...prev, err: error instanceof Error ? error.message : '操作失败' } : null));
    }
  };

  const renderSceneLeaf = (item: VirtualSceneConfig, showPath = false) => {
    const isActive = scene?.id === item.id;
    const isFav = prefs.favorites.includes(item.id);
    const display = getSceneDisplayTitle(catalog, item);
    const loc = showPath ? getSceneLocation(catalog, item) : null;
    return (
      <div
        key={item.id}
        className={`xp-leaf${isActive ? ' on' : ''}`}
        draggable
        onDragStart={event => {
          event.dataTransfer.setData('text/x-pnc-scene-id', String(item.id));
          event.dataTransfer.effectAllowed = 'move';
        }}
        onContextMenu={event => openMenuAt(event, { kind: 'scene', scene: item })}
      >
        <button
          type="button"
          className="xp-main"
          aria-pressed={isActive}
          title={`${display} (${item.name} · #${item.id})`}
          onClick={() => onSelectScene(item.id, sceneCategory(item))}
        >
          <Icon name="file" />
          <span>
            <b>{display}</b>
            <small>
              #{item.id} · {item.objects.length} 个目标
              {showPath && loc?.topGroup && loc?.subGroup ? ` · ${loc.topGroup.title} / ${loc.subGroup.title}` : ''}
            </small>
          </span>
        </button>
        <button
          type="button"
          className={`xp-tool${isFav ? ' gold' : ''}`}
          title={isFav ? '取消收藏' : '收藏'}
          aria-label={isFav ? '取消收藏' : '收藏'}
          onClick={event => {
            event.stopPropagation();
            toggleFavorite(item.id);
          }}
        >
          <Icon name="star" />
        </button>
        <button
          type="button"
          className="xp-tool xp-more-leaf"
          title="更多操作"
          aria-label={`更多操作 · ${display}`}
          onClick={event => openMenuAt(event, { kind: 'scene', scene: item })}
        >
          <Icon name="more" />
        </button>
      </div>
    );
  };

  const openTemplateModal = () => {
    setMenu(null);
    document.querySelector<HTMLButtonElement>('.template-modal-trigger')?.click();
  };

  const renderContextMenu = () => {
    if (!menu) return null;
    const currentTop = activeLocation.topGroup ?? catalog.topGroups[0];
    const currentSub = activeLocation.subGroup ?? catalog.subGroups.find(s => s.parent === currentTop?.key) ?? catalog.subGroups[0];

    return createPortal(
      <div className="xp-menu" role="menu" style={{ left: menu.x, top: menu.y }}>
        {menu.kind === 'root' && (
          <>
            <b>新建与管理</b>
            <button type="button" onClick={() => { setMenu(null); setDialog({ op: 'create-top', name: '', err: '' }); }}>
              新建大类
            </button>
            {currentTop && (
              <button type="button" onClick={() => { setMenu(null); setDialog({ op: 'create-sub', parent: currentTop, name: '', err: '' }); }}>
                新建小类 · {currentTop.title}
              </button>
            )}
            {currentSub && (
              <button type="button" onClick={() => { setMenu(null); setDialog({ op: 'create-scene', sub: currentSub, name: '', err: '' }); }}>
                新建空白场景 · {currentSub.title}
              </button>
            )}
            <button type="button" onClick={openTemplateModal}>
              从模板库创建（13 套 FMEA）
            </button>
          </>
        )}
        {menu.kind === 'top' && (() => {
          const delCheck = canDeleteTopGroup(catalog, menu.group.key, library.scenarios);
          return (
            <>
              <b>{menu.group.title}</b>
              <button type="button" onClick={() => { setMenu(null); setDialog({ op: 'create-sub', parent: menu.group, name: '', err: '' }); }}>
                新建小类
              </button>
              <button type="button" onClick={() => { setMenu(null); setDialog({ op: 'rename-top', group: menu.group, name: menu.group.title, err: '' }); }}>
                重命名大类
              </button>
              <button
                type="button"
                disabled={!delCheck.ok}
                onClick={() => { setMenu(null); setDialog({ op: 'delete-top', group: menu.group, err: '' }); }}
              >
                删除大类
              </button>
              {!delCheck.ok && <small>{delCheck.reason}</small>}
            </>
          );
        })()}
        {menu.kind === 'sub' && (() => {
          const delCheck = canDeleteSubGroup(catalog, menu.group.key, library.scenarios);
          return (
            <>
              <b>{menu.group.title}</b>
              <button type="button" onClick={() => { setMenu(null); setDialog({ op: 'create-scene', sub: menu.group, name: '', err: '' }); }}>
                新建场景
              </button>
              <button
                type="button"
                disabled={Boolean(menu.group.isDefault)}
                onClick={() => { setMenu(null); setDialog({ op: 'rename-sub', group: menu.group, name: menu.group.title, err: '' }); }}
              >
                重命名小类
              </button>
              <button
                type="button"
                disabled={Boolean(menu.group.isDefault) || catalog.topGroups.length <= 1}
                onClick={() => {
                  const other = catalog.topGroups.find(g => g.key !== menu.group.parent) ?? catalog.topGroups[0];
                  setMenu(null);
                  setDialog({ op: 'move-sub', group: menu.group, to: other.key, err: '' });
                }}
              >
                移动小类
              </button>
              <button
                type="button"
                disabled={!delCheck.ok}
                onClick={() => { setMenu(null); setDialog({ op: 'delete-sub', group: menu.group, err: '' }); }}
              >
                删除小类
              </button>
              {!delCheck.ok && <small>{delCheck.reason}</small>}
            </>
          );
        })()}
        {menu.kind === 'scene' && (() => {
          const item = menu.scene;
          const loc = getSceneLocation(catalog, item);
          const sub = loc.subGroup ?? catalog.subGroups[0];
          const isFav = prefs.favorites.includes(item.id);
          return (
            <>
              <b>{getSceneDisplayTitle(catalog, item)}</b>
              <button
                type="button"
                onClick={() => {
                  setMenu(null);
                  setDialog({
                    op: 'edit-scene',
                    scene: item,
                    displayName: catalog.sceneTitles[String(item.id)] ?? getSceneDisplayTitle(catalog, item),
                    pbName: item.name,
                    id: item.id,
                    to: sub.key,
                    err: '',
                  });
                }}
              >
                编辑场景
              </button>
              <button
                type="button"
                onClick={() => {
                  setMenu(null);
                  setDialog({ op: 'move-scene', scene: item, to: sub.key, err: '' });
                }}
              >
                移动场景
              </button>
              <button
                type="button"
                onClick={() => {
                  setMenu(null);
                  setDialog({ op: 'duplicate-scene', scene: item, sub, name: '', err: '' });
                }}
              >
                复制场景
              </button>
              <button
                type="button"
                onClick={() => {
                  setMenu(null);
                  toggleFavorite(item.id);
                }}
              >
                {isFav ? '取消收藏' : '收藏场景'}
              </button>
              <button
                type="button"
                disabled={library.scenarios.length <= 1}
                onClick={() => {
                  setMenu(null);
                  setDialog({ op: 'delete-scene', scene: item, err: '' });
                }}
              >
                删除场景
              </button>
            </>
          );
        })()}
      </div>,
      document.body,
    );
  };

  const renderDialog = () => {
    if (!dialog) return null;
    const titles: Record<DialogState['op'], string> = {
      'create-top': '新建大类',
      'rename-top': '重命名大类',
      'delete-top': '删除大类',
      'create-sub': '新建小类',
      'rename-sub': '重命名小类',
      'move-sub': '移动小类',
      'delete-sub': '删除小类',
      'create-scene': '新建空白场景',
      'duplicate-scene': '复制场景',
      'move-scene': '移动场景',
      'edit-scene': '编辑场景信息',
      'delete-scene': '删除场景',
    };
    const subtitle =
      'group' in dialog
        ? dialog.group.title
        : 'parent' in dialog
          ? `所属大类：${dialog.parent.title}`
          : 'sub' in dialog
            ? `所属目录：${catalog.topGroups.find(t => t.key === dialog.sub.parent)?.title ?? ''} / ${dialog.sub.title}`
            : 'scene' in dialog
              ? `${getSceneDisplayTitle(catalog, dialog.scene)} · #${dialog.scene.id}`
              : '场景库三级目录（自动保存至伴生目录配置）';

    return createPortal(
      <div
        className="shade22"
        onMouseDown={event => {
          if (event.target === event.currentTarget) setDialog(null);
        }}
      >
        <form
          className="form22"
          role="dialog"
          aria-modal="true"
          onSubmit={handleDialogSubmit}
          onKeyDown={event => {
            if (event.key === 'Escape') setDialog(null);
          }}
        >
          <strong>{titles[dialog.op]}</strong>
          <p>{subtitle}</p>

          {(dialog.op === 'create-top' ||
            dialog.op === 'rename-top' ||
            dialog.op === 'create-sub' ||
            dialog.op === 'rename-sub' ||
            dialog.op === 'create-scene' ||
            dialog.op === 'duplicate-scene') && (
            <label>
              <span>{dialog.op.includes('scene') ? '场景显示名称（可留空使用默认）' : '目录名称（支持中文或 FMEA 编号）'}</span>
              <input
                autoFocus
                required={!dialog.op.includes('scene')}
                maxLength={48}
                placeholder={
                  dialog.op === 'create-sub'
                    ? '例如 PLNTC-09-011-02 或 S04 编队换道'
                    : dialog.op === 'duplicate-scene'
                      ? `${getSceneDisplayTitle(catalog, dialog.scene)} · 副本`
                      : '请输入名称'
                }
                value={dialog.name}
                onChange={event => setDialog({ ...dialog, name: event.target.value, err: '' })}
              />
            </label>
          )}

          {dialog.op === 'move-sub' && (
            <label>
              <span>目标大类</span>
              <select
                autoFocus
                value={dialog.to}
                onChange={event => setDialog({ ...dialog, to: event.target.value, err: '' })}
              >
                {catalog.topGroups.map(top => (
                  <option key={top.key} value={top.key}>
                    {top.title}
                  </option>
                ))}
              </select>
            </label>
          )}

          {dialog.op === 'move-scene' && (
            <label>
              <span>目标大类 / 小类</span>
              <select
                autoFocus
                value={dialog.to}
                onChange={event => setDialog({ ...dialog, to: event.target.value, err: '' })}
              >
                {catalog.topGroups.map(top => (
                  <optgroup key={top.key} label={top.title}>
                    {catalog.subGroups
                      .filter(sub => sub.parent === top.key)
                      .map(sub => (
                        <option key={sub.key} value={sub.key}>
                          {top.title} / {sub.title}
                        </option>
                      ))}
                  </optgroup>
                ))}
              </select>
            </label>
          )}

          {dialog.op === 'edit-scene' && (
            <div className="form22-fields">
              <label>
                <span>显示名称（中文 / 备注）</span>
                <input
                  autoFocus
                  maxLength={48}
                  placeholder="留空则显示底层英文名"
                  value={dialog.displayName}
                  onChange={event => setDialog({ ...dialog, displayName: event.target.value, err: '' })}
                />
              </label>
              <label>
                <span>case 名称（pb.txt 英文标识）</span>
                <input
                  value={dialog.pbName}
                  onChange={event => {
                    if (acceptPbTxtDraft(event.target.value)) {
                      setDialog({ ...dialog, pbName: event.target.value, err: '' });
                    }
                  }}
                />
              </label>
              <label>
                <span>case id</span>
                <input
                  type="number"
                  min={1}
                  step={1}
                  value={dialog.id}
                  onChange={event => setDialog({ ...dialog, id: Number(event.target.value), err: '' })}
                />
              </label>
              <label>
                <span>大类 / 小类</span>
                <select
                  value={dialog.to}
                  onChange={event => setDialog({ ...dialog, to: event.target.value, err: '' })}
                >
                  {catalog.topGroups.map(top => (
                    <optgroup key={top.key} label={top.title}>
                      {catalog.subGroups
                        .filter(sub => sub.parent === top.key)
                        .map(sub => (
                          <option key={sub.key} value={sub.key}>
                            {top.title} / {sub.title}
                          </option>
                        ))}
                    </optgroup>
                  ))}
                </select>
              </label>
            </div>
          )}

          {(dialog.op === 'delete-top' || dialog.op === 'delete-sub' || dialog.op === 'delete-scene') && (
            <p className="form22-warn">
              确定删除「
              {dialog.op === 'delete-scene' ? getSceneDisplayTitle(catalog, dialog.scene) : dialog.group.title}
              」吗？
              {dialog.op === 'delete-scene' ? '删除场景后需点「保存 pb.txt」才会写入磁盘场景库。' : '目录变更会立即保存到伴生目录配置。'}
            </p>
          )}

          {dialog.err && <p role="alert">{dialog.err}</p>}
          <footer>
            <button type="button" onClick={() => setDialog(null)}>
              取消
            </button>
            <button type="submit">确定</button>
          </footer>
        </form>
      </div>,
      document.body,
    );
  };

  // Topbar unified scene card portal
  const topbarPortal =
    metaSlot != null && scene != null
      ? createPortal(
          <div className="scene-meta-editor" ref={metaRef}>
            <button
              type="button"
              className={`scene-meta-trigger${metaOpen ? ' is-open' : ''}`}
              aria-expanded={metaOpen}
              aria-label="编辑当前场景名称、编号与所属目录"
              onClick={() => {
                setMetaOpen(open => !open);
                setMenu(null);
              }}
            >
              <span className="scene-meta-text">
                <strong>{`${getSceneDisplayTitle(catalog, scene)} · #${scene.id}`}</strong>
                <small role="status">
                  {`${activeLocation.topGroup?.title ?? sceneCategory(scene)} / ${activeLocation.subGroup?.title ?? '常规场景'}${sceneStatusText ? ` · ${sceneStatusText}` : ''}`}
                </small>
              </span>
              <span className="scene-meta-edit-pill">✎ 编辑信息</span>
            </button>
            {metaOpen && (
              <div className="scene-meta-popover" role="dialog" aria-label="编辑当前场景信息">
                <div className="scene-meta-popover-head">
                  <span>编辑当前场景信息</span>
                  <button
                    type="button"
                    className="scene-meta-popover-close"
                    aria-label="关闭"
                    onClick={() => setMetaOpen(false)}
                  >
                    ×
                  </button>
                </div>
                <label className="virtual-scene-field">
                  <span>显示名称（中文 / 备注）</span>
                  <input
                    maxLength={48}
                    placeholder={scene.name}
                    value={catalog.sceneTitles[String(scene.id)] ?? ''}
                    onChange={event => {
                      const next = setSceneDisplayTitle(catalog, scene.id, event.target.value);
                      persistCatalog(next, false);
                    }}
                  />
                </label>
                <label className="virtual-scene-field">
                  <span>case 名称（pb.txt 英文标识）</span>
                  <input
                    value={scene.name}
                    onChange={event => {
                      if (acceptPbTxtDraft(event.target.value)) {
                        onCommitScene({ ...scene, name: event.target.value });
                      }
                    }}
                  />
                </label>
                <label className="virtual-scene-field">
                  <span>case id</span>
                  <input
                    type="number"
                    min={1}
                    step={1}
                    value={scene.id}
                    onChange={event => {
                      const parsed = Number(event.target.value);
                      if (Number.isFinite(parsed)) handleChangeSceneIdWithCatalog(scene.id, parsed);
                    }}
                  />
                </label>
                {(caseIdError !== '' || duplicateIdMessage !== '') && (
                  <p className="virtual-scene-id-error">{caseIdError !== '' ? caseIdError : duplicateIdMessage}</p>
                )}
                <label className="virtual-scene-field">
                  <span>大类 / 小类</span>
                  <select
                    value={activeLocation.subGroup?.key ?? ''}
                    onChange={event => applyMoveScene(scene, event.target.value)}
                  >
                    {catalog.topGroups.map(top => (
                      <optgroup key={top.key} label={top.title}>
                        {catalog.subGroups
                          .filter(sub => sub.parent === top.key)
                          .map(sub => (
                            <option key={sub.key} value={sub.key}>
                              {top.title} / {sub.title}
                            </option>
                          ))}
                      </optgroup>
                    ))}
                  </select>
                </label>
                <p className="scene-meta-popover-hint">
                  目录与中文显示名自动保存；场景参数与动作需点「保存 pb.txt」写入磁盘。
                </p>
              </div>
            )}
          </div>,
          metaSlot,
        )
      : null;

  return (
    <>
      {topbarPortal}
      <div className="xp-head">
        <Icon name="layers" />
        <span>场景库</span>
        <small>{library.scenarios.length}</small>
        <button type="button" title="展开或折叠全部分类" aria-label="展开或折叠全部分类" onClick={toggleExpandAll}>
          <Icon name="fold" />
        </button>
        <button
          type="button"
          title="新建与管理"
          aria-label="新建与管理"
          onClick={event => openMenuAt(event, { kind: 'root' })}
        >
          <Icon name="plus" />
        </button>
      </div>

      <div className="scene-finder">
        <label>
          <svg aria-hidden="true" width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="2">
            <circle cx="10" cy="10" r="6.5" />
            <path d="m15 15 6 6" />
          </svg>
          <input
            type="search"
            aria-label="搜索全部场景"
            placeholder="搜索名称、编号、分类或 FMEA"
            value={query}
            onChange={event => setQuery(event.target.value)}
            onKeyDown={event => {
              if (event.key === 'Escape') setQuery('');
            }}
          />
        </label>
      </div>

      <div className="xp-tabs" role="tablist" aria-label="场景视图切换">
        {(['全部', '最近', '收藏'] as const).map((label, idx) => (
          <button
            type="button"
            key={label}
            role="tab"
            aria-selected={tab === idx}
            className={tab === idx ? 'chosen' : ''}
            onClick={() => setTab(idx as 0 | 1 | 2)}
          >
            {label}
            {idx === 2 && prefs.favorites.length > 0 ? ` ${prefs.favorites.length}` : ''}
          </button>
        ))}
      </div>

      <div className="legend22">大类　/　小类 · FMEA　/　场景</div>

      <div className="xp-list" aria-label="场景列表">
        {tab !== 0 || normalizedQuery !== '' ? (
          flatMatches.length > 0 ? (
            flatMatches.map(item => renderSceneLeaf(item, true))
          ) : (
            <p className="xp-empty-note">
              {tab === 2 && !normalizedQuery ? '点击场景旁的星标即可收藏' : '暂无匹配场景'}
            </p>
          )
        ) : (
          catalog.topGroups.map(top => {
            const isTopOpen = expanded.includes(top.key);
            const isCurrentTop = activeLocation.topGroup?.key === top.key;
            const total = countTopGroupScenes(top.key);
            const subs = catalog.subGroups.filter(s => s.parent === top.key);
            return (
              <div key={top.key} className="topgroup">
                <div
                  className={`folderline${isCurrentTop ? ' current' : ''}${dropTarget === top.key ? ' drop' : ''}`}
                  onContextMenu={event => openMenuAt(event, { kind: 'top', group: top })}
                  onDragOver={event => {
                    event.preventDefault();
                    setDropTarget(top.key);
                  }}
                  onDragLeave={() => setDropTarget(cur => (cur === top.key ? null : cur))}
                  onDrop={event => {
                    event.preventDefault();
                    setDropTarget(null);
                    const draggedId = Number(event.dataTransfer.getData('text/x-pnc-scene-id'));
                    const dragged = library.scenarios.find(s => s.id === draggedId);
                    if (dragged) applyMoveScene(dragged, defaultSubGroupKey(top.key));
                  }}
                >
                  <button
                    type="button"
                    className="xp-cat"
                    aria-expanded={isTopOpen}
                    title={top.title}
                    onClick={() => toggleExpand(top.key)}
                  >
                    <Icon name="arrow" />
                    <Icon name={isTopOpen ? 'open' : 'folder'} />
                    <b>{top.title}</b>
                    <small>{total}</small>
                  </button>
                  <button
                    type="button"
                    className="more22"
                    title={`管理大类 · ${top.title}`}
                    aria-label={`管理大类 · ${top.title}`}
                    onClick={event => openMenuAt(event, { kind: 'top', group: top })}
                  >
                    <Icon name="more" />
                  </button>
                </div>

                {isTopOpen && (
                  <div className="nest">
                    {subs.map(sub => {
                      const isSubOpen = expanded.includes(sub.key);
                      const isCurrentSub = activeLocation.subGroup?.key === sub.key;
                      const list = scenesBySubGroup.get(sub.key) ?? [];
                      return (
                        <div key={sub.key} className="subgroup">
                          <div
                            className={`folderline${isCurrentSub ? ' current' : ''}${dropTarget === sub.key ? ' drop' : ''}`}
                            onContextMenu={event => openMenuAt(event, { kind: 'sub', group: sub })}
                            onDragOver={event => {
                              event.preventDefault();
                              setDropTarget(sub.key);
                            }}
                            onDragLeave={() => setDropTarget(cur => (cur === sub.key ? null : cur))}
                            onDrop={event => {
                              event.preventDefault();
                              setDropTarget(null);
                              const draggedId = Number(event.dataTransfer.getData('text/x-pnc-scene-id'));
                              const dragged = library.scenarios.find(s => s.id === draggedId);
                              if (dragged) applyMoveScene(dragged, sub.key);
                            }}
                          >
                            <button
                              type="button"
                              className="xp-cat"
                              aria-expanded={isSubOpen}
                              title={sub.title}
                              onClick={() => toggleExpand(sub.key)}
                            >
                              <Icon name="arrow" />
                              <Icon name={isSubOpen ? 'open' : 'folder'} />
                              <b>{sub.title}</b>
                              <small>{list.length}</small>
                            </button>
                            <button
                              type="button"
                              className="more22"
                              title={`管理小类 · ${sub.title}`}
                              aria-label={`管理小类 · ${sub.title}`}
                              onClick={event => openMenuAt(event, { kind: 'sub', group: sub })}
                            >
                              <Icon name="more" />
                            </button>
                          </div>

                          {isSubOpen && (
                            <div className="nest">
                              {list.length > 0 ? (
                                list.map(item => renderSceneLeaf(item, false))
                              ) : (
                                <button
                                  type="button"
                                  className="empty22"
                                  onClick={() => setDialog({ op: 'create-scene', sub, name: '', err: '' })}
                                >
                                  ＋ 在此新建场景
                                </button>
                              )}
                            </div>
                          )}
                        </div>
                      );
                    })}
                  </div>
                )}
              </div>
            );
          })
        )}
      </div>

      <div id="scene-object-slot" />
      {renderContextMenu()}
      {renderDialog()}
    </>
  );
}
