import React, { createContext, useCallback, useContext, useEffect, useRef, useState } from 'react';
import {
  parseVirtualSceneLibraryPbTxt,
  virtualSceneToPbTxt,
  type VirtualSceneConfig,
} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import type { SceneSetup } from './SceneSetup';

export interface TrialSegmentCheck {
  index: number;
  name: string;
  motion?: string;
  status: 'done' | 'interrupted' | 'untriggered';
  real_t: number | null;
  end_t: number | null;
  trig_gap: number | null;
  trig_y: number;
  trig_dv: number | null;
  diag?: string;
  note: string;
}

export interface PlanningTimingStats {
  frames: number;
  latency_ms: { mean: number; p95: number; max: number; over_100ms: number } | null;
  publish_gap_ms: { mean: number; p95: number; max: number; over_150ms: number; monotonic_ok: boolean } | null;
  fallback_frames: number;
  estop_frames: number;
}

export interface TrialOverlayRecord {
  environment?: SceneSetup["environment"];
  object_checks?: Array<
    Pick<TrialOverlayRecord, 'segments' | 'diag' | 'untriggered' | 'valid' | 'min_gap' | 'trigger_t' | 'samples'> & {
      object_id: number;
      observed: boolean;
    }
  >;
  failures?: string[];
  total_segments?: number;
  lead_checks?: {index:number;reason:string;valid:boolean}[];
  planning_stats?: PlanningTimingStats | null;
  run_id: string;
  full_run_id: string;
  scene_id: number;
  status: string;
  trial: boolean;
  created_at: string | null;
  source_label: string;
  duration_sec: number;
  ego_v0_mps: number;
  valid: boolean;
  untriggered: number;
  trigger_t: number | null;
  min_gap: { gap: number; t: number; ego_kph: number };
  min_ego_kph: { v: number; t: number };
  dv_range: [number, number] | null;
  brake_window: [number, number] | null;
  diag: { objectId?: number; eventIndex: number; ruleIndex: number; summary: string; suggestion: string } | null;
  segments: TrialSegmentCheck[];
  samples: Array<[number, number, number, number | null, number | null, number | null, number | null]>;
  library_pbtxt?: string;
}

export interface ActiveTrialJob {
  id: string;
  sceneId: number;
  sceneName: string;
  status: string;
  elapsedSec: number;
  durationSec: number;
  paused: boolean;
  stopRequested: boolean;
  waitSec: number;
  error: string;
  offline: boolean;
  leadGapM: number;
  hasView: boolean;
}

export interface WorkbenchTrialContextValue {
  rightTab: 'events' | 'props' | 'verify';
  setRightTab: (tab: 'events' | 'props' | 'verify') => void;
  expandedEventIndex: number | null;
  setExpandedEventIndex: (idx: number | null) => void;
  highlightTarget: { objectId?: number; eventIndex: number; ruleIndex: number; token: number } | null;
  jumpToRule: (eventIndex: number, ruleIndex: number, objectId?: number) => void;
  selectObjectRef: React.MutableRefObject<((id: number) => void) | null>;
  showRealOverlay: boolean;
  setShowRealOverlay: React.Dispatch<React.SetStateAction<boolean>>;
  showTriggerZone: boolean;
  setShowTriggerZone: React.Dispatch<React.SetStateAction<boolean>>;
  showRealCharts: boolean;
  setShowRealCharts: React.Dispatch<React.SetStateAction<boolean>>;
  activeOverlay: (sceneId?: number) => TrialOverlayRecord | null;
  isOverlayStale: (scene?: VirtualSceneConfig, environment?: SceneSetup["environment"]) => boolean;
  refreshSceneOverlay: (sceneId: number) => void;
  runningTrial: ActiveTrialJob | null;
  trialError: string;
  clearTrialError: () => void;
  trialBusy: boolean;
  startTrial: (setup: SceneSetup) => Promise<void>;
  controlTrial: (action: 'pause' | 'resume' | 'stop') => Promise<void>;
  replayModal: { runId: string; sceneId: number; leadGapM: number; title: string } | null;
  openReplayModal: (info: { runId: string; sceneId: number; leadGapM: number; title: string } | null) => void;
  seekRef: React.MutableRefObject<((t: number) => void) | null>;
  seekToTime: (t: number) => void;
}

const WorkbenchTrialContext = createContext<WorkbenchTrialContextValue | null>(null);

export function useWorkbenchTrial(): WorkbenchTrialContextValue {
  const ctx = useContext(WorkbenchTrialContext);
  if (!ctx) throw new Error('useWorkbenchTrial must be used inside WorkbenchTrialProvider');
  return ctx;
}

async function apiJson(url: string, options?: RequestInit) {
  const res = await fetch(url, { cache: 'no-store', ...options });
  const data = await res.json();
  if (!res.ok || data?.ok === false) {
    throw new Error(data?.message || `请求失败 (${res.status})`);
  }
  return data;
}

function canonicalScenePbTxt(libraryPbTxt: string | undefined, sceneId: number): string | null {
  if (!libraryPbTxt) return null;
  try {
    const lib = parseVirtualSceneLibraryPbTxt(libraryPbTxt);
    const sc = lib.scenarios.find((s) => s.id === sceneId);
    return sc ? virtualSceneToPbTxt(sc) : null;
  } catch {
    return null;
  }
}

export function WorkbenchTrialProvider({ children }: { children: React.ReactNode }) {
  const [rightTab, setRightTab] = useState<'events' | 'props' | 'verify'>('events');
  const [expandedEventIndex, setExpandedEventIndex] = useState<number | null>(null);
  const [highlightTarget, setHighlightTarget] = useState<{ objectId?: number; eventIndex: number; ruleIndex: number; token: number } | null>(null);
  const selectObjectRef = useRef<((id: number) => void) | null>(null);
  const [showRealOverlay, setShowRealOverlay] = useState(true);
  const [showTriggerZone, setShowTriggerZone] = useState(true);
  const [showRealCharts, setShowRealCharts] = useState(false);

  const [overlaysByScene, setOverlaysByScene] = useState<Record<number, TrialOverlayRecord>>({});
  const overlayCanonRef = useRef<Record<number, string>>({});
  const [runningTrial, setRunningTrial] = useState<ActiveTrialJob | null>(null);
  const [trialBusy, setTrialBusy] = useState(false);
  const [trialError, setTrialError] = useState('');
  const [replayModal, setReplayModal] = useState<{ runId: string; sceneId: number; leadGapM: number; title: string } | null>(null);
  const seekRef = useRef<((t: number) => void) | null>(null);

  const fetchOverlayByRunId = useCallback(async (runId: string, sceneId: number) => {
    try {
      const ov = (await apiJson(`/api/case-runs/${encodeURIComponent(runId)}/overlay`)) as TrialOverlayRecord;
      const canon = canonicalScenePbTxt(ov.library_pbtxt, sceneId);
      if (canon) overlayCanonRef.current[sceneId] = canon;
      setOverlaysByScene((prev) => ({ ...prev, [sceneId]: ov }));
    } catch {
      // 历史目录尚未落盘 overlay 或无连接时静默忽略
    }
  }, []);

  const refreshSceneOverlay = useCallback(
    (sceneId: number) => {
      if (!Number.isFinite(sceneId) || sceneId <= 0) return;
      void fetch('/api/case-runs', { cache: 'no-store' })
        .then(async (res) => {
          if (!res.ok) return;
          const runs = (await res.json()) as Array<{
            id: string;
            scene_id: number;
            status: string;
            files?: string[];
          }>;
          if (!Array.isArray(runs)) return;
          const latest = runs.find(
            (r) =>
              Number(r.scene_id) === sceneId &&
              ['completed', 'stopped', 'incomplete'].includes(r.status) &&
              (!r.files || r.files.includes('truth.jsonl')),
          );
          if (latest) {
            await fetchOverlayByRunId(latest.id, sceneId);
          }
        })
        .catch(() => {});
    },
    [fetchOverlayByRunId],
  );

  // Poll active non-modal trial until completion
  const activeRunId = runningTrial?.id ?? null;
  const activeRunStatus = runningTrial?.status ?? '';
  const isRunLive = !!activeRunId && ['preparing', 'running', 'finalizing'].includes(activeRunStatus);

  useEffect(() => {
    if (!runningTrial || runningTrial.status !== 'preparing') return;
    const started = Date.now();
    const timer = window.setInterval(() => {
      setRunningTrial((cur) => (cur && cur.status === 'preparing' ? { ...cur, waitSec: (Date.now() - started) / 1000 } : cur));
    }, 200);
    return () => window.clearInterval(timer);
  }, [runningTrial?.id, runningTrial?.status]);

  useEffect(() => {
    if (!isRunLive || !activeRunId) return;
    const controller = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    const poll = async () => {
      try {
        const state = await apiJson(`/api/case-runs/${encodeURIComponent(activeRunId)}`, { signal: controller.signal });
        if (controller.signal.aborted) return;
        const done = !['preparing', 'running', 'finalizing'].includes(state.status);
        const hasView = state.status === 'running' || (Array.isArray(state.files) && state.files.includes('truth.jsonl'));
        if (done) {
          const err = state.cleanup_error || state.error || state.data_error || '';
          if (err && state.status !== 'completed' && state.status !== 'stopped') {
            setTrialError(err);
          }
          setRunningTrial(null);
          await fetchOverlayByRunId(state.id, Number(state.scene_id));
          return;
        }
        setRunningTrial((cur) =>
          cur && cur.id === state.id
            ? {
                ...cur,
                status: state.status,
                elapsedSec: Number(state.elapsed_sec ?? 0),
                paused: !!state.paused,
                stopRequested: !!state.stop_requested,
                error: state.error || '',
                offline: false,
                hasView,
              }
            : cur,
        );
      } catch {
        if (!controller.signal.aborted) {
          setRunningTrial((cur) => (cur ? { ...cur, offline: true } : cur));
        }
      }
      if (!controller.signal.aborted) timer = setTimeout(poll, 450);
    };
    void poll();
    return () => {
      controller.abort();
      clearTimeout(timer);
    };
  }, [isRunLive, activeRunId, fetchOverlayByRunId]);

  const startTrial = useCallback(async (setup: SceneSetup) => {
    if (trialBusy || isRunLive) return;
    setTrialError('');
    let current: ReturnType<SceneSetup['buildCase']>;
    try {
      current = setup.buildCase();
    } catch (err) {
      setTrialError(err instanceof Error ? err.message : '触发条件需要调整');
      return;
    }
    const payload = { ...current, environment: { ...current.environment, record_ebag: false } };
    setTrialBusy(true);
    try {
      const data = await apiJson('/api/case-trials', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      if (!data.run?.id) throw new Error('未获得独立试运行编号，请检查运行服务');
      setRunningTrial({
        id: data.run.id,
        sceneId: current.id,
        sceneName: current.name,
        status: data.run.status || 'preparing',
        elapsedSec: Number(data.run.elapsed_sec ?? 0),
        durationSec: current.environment.duration_sec,
        paused: false,
        stopRequested: false,
        waitSec: 0,
        error: '',
        offline: false,
        leadGapM: current.environment.lead_enabled ? current.environment.lead_gap_m : 0,
        hasView: false,
      });
    } catch (err) {
      setTrialError(err instanceof Error ? err.message : '启动独立试运行失败');
    } finally {
      setTrialBusy(false);
    }
  }, [trialBusy, isRunLive]);

  const controlTrial = useCallback(
    async (action: 'pause' | 'resume' | 'stop') => {
      if (!activeRunId || trialBusy) return;
      setTrialBusy(true);
      setTrialError('');
      try {
        await apiJson(`/api/case-runs/${encodeURIComponent(activeRunId)}/${action}`, { method: 'POST' });
        if (action === 'stop') {
          setRunningTrial((cur) => (cur ? { ...cur, stopRequested: true } : cur));
        }
      } catch (err) {
        setTrialError(err instanceof Error ? err.message : '控制请求失败');
      } finally {
        setTrialBusy(false);
      }
    },
    [activeRunId, trialBusy],
  );

  const activeOverlay = useCallback(
    (sceneId?: number): TrialOverlayRecord | null => {
      if (sceneId == null) return null;
      return overlaysByScene[sceneId] ?? null;
    },
    [overlaysByScene],
  );

  const isOverlayStale = useCallback(
    (scene?: VirtualSceneConfig, environment?: SceneSetup["environment"]): boolean => {
      if (!scene) return false;
      const previous=overlaysByScene[scene.id]?.environment;
      if (environment && previous) {
        const keys = new Set([...Object.keys(previous), ...Object.keys(environment)]);
        keys.delete('record_ebag');
        for (const key of keys) {
          const k=key as keyof typeof previous;
          if (JSON.stringify(previous[k]) !== JSON.stringify(environment[k])) return true;
        }
      }
      const snap = overlayCanonRef.current[scene.id];
      if (!snap) return false;
      return virtualSceneToPbTxt(scene) !== snap;
    },
    [overlaysByScene],
  );

  const jumpToRule = useCallback((eventIndex: number, ruleIndex: number, objectId?: number) => {
    if (objectId != null) {
      selectObjectRef.current?.(objectId);
    }
    setRightTab('events');
    setExpandedEventIndex(eventIndex);
    setHighlightTarget({ objectId, eventIndex, ruleIndex, token: Date.now() });
  }, []);

  const seekToTime = useCallback((t: number) => {
    seekRef.current?.(t);
  }, []);

  return (
    <WorkbenchTrialContext.Provider
      value={{
        rightTab,
        setRightTab,
        expandedEventIndex,
        setExpandedEventIndex,
        highlightTarget,
        jumpToRule,
        selectObjectRef,
        showRealOverlay,
        setShowRealOverlay,
        showTriggerZone,
        setShowTriggerZone,
        showRealCharts,
        setShowRealCharts,
        activeOverlay,
        isOverlayStale,
        refreshSceneOverlay,
        runningTrial,
        trialError,
        clearTrialError: () => setTrialError(''),
        trialBusy,
        startTrial,
        controlTrial,
        replayModal,
        openReplayModal: setReplayModal,
        seekRef,
        seekToTime,
      }}
    >
      {children}
    </WorkbenchTrialContext.Provider>
  );
}
