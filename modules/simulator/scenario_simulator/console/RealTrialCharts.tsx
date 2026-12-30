import React, { useMemo } from 'react';
import {
  previewLongitudinalGap,
  simulateVirtualScene,
  type VirtualSceneConfig,
} from '../../../safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary';
import type { TrialOverlayRecord } from './WorkbenchTrialContext';

interface RealTrialChartsProps {
  scene: VirtualSceneConfig;
  egoSpeedMps: number;
  trial: TrialOverlayRecord;
  selectedObjectId?: number | null;
  stale: boolean;
  timeSec: number;
  gapThresholdM: number | null;
  onTime: (t: number) => void;
  onClose: () => void;
}

export function RealTrialCharts({
  scene,
  egoSpeedMps,
  trial,
  selectedObjectId,
  stale,
  timeSec,
  gapThresholdM,
  onTime,
  onClose,
}: RealTrialChartsProps) {
  const targetObj = scene.objects.find((o) => o.id === selectedObjectId) ?? scene.objects[0] ?? null;
  const objCheck = targetObj ? trial.object_checks?.find((c) => c.object_id === targetObj.id) : null;
  const activeSamples = objCheck?.samples?.length ? objCheck.samples : trial.samples;
  const activeTriggerT = objCheck ? objCheck.trigger_t : trial.trigger_t;
  const activeMinGap = objCheck?.min_gap ?? trial.min_gap;

  const maxT = Math.max(8, trial.duration_sec || 12);
  const W = 320;
  const H = 82;
  const padL = 32;
  const padR = 8;
  const padT = 8;
  const padB = 15;
  const innerW = W - padL - padR;
  const innerH = H - padT - padB;

  const xOf = (t: number) => padL + (Math.max(0, Math.min(maxT, t)) / maxT) * innerW;

  const estGapPts = useMemo(() => {
    const obj = targetObj;
    if (!obj) return [];
    const pts: Array<{ t: number; gap: number }> = [];
    for (let i = 0; i <= 60; i++) {
      const t = (i / 60) * maxT;
      const sim = simulateVirtualScene(scene, egoSpeedMps, t);
      const p = sim.objects.find((o) => o.id === obj.id);
      if (p && p.alive) {
        const g = previewLongitudinalGap(p.x, p.heading, p.length, p.width);
        pts.push({ t, gap: g.front ? g.gap : -g.gap });
      }
    }
    return pts;
  }, [scene, targetObj, egoSpeedMps, maxT]);

  const estVKph = egoSpeedMps * 3.6;
  const realVs = activeSamples.map((s) => s[2] * 3.6);
  const vMin = Math.max(0, Math.floor((Math.min(estVKph, ...realVs, 45) - 6) / 5) * 5);
  const vMax = Math.max(vMin + 20, Math.ceil((Math.max(estVKph, ...realVs, 68) + 6) / 5) * 5);
  const yOfV = (kph: number) => padT + innerH - ((Math.max(vMin, Math.min(vMax, kph)) - vMin) / (vMax - vMin)) * innerH;

  const realGs = activeSamples.filter((s) => s[6] != null).map((s) => s[6]!);
  const allGs = [...realGs, ...estGapPts.map((p) => p.gap), ...(gapThresholdM != null ? [gapThresholdM] : [])];
  const gMin = Math.min(-5, Math.floor((Math.min(0, ...allGs) - 4) / 5) * 5);
  const gMax = Math.max(45, Math.ceil((Math.max(35, ...allGs) + 5) / 5) * 5);
  const yOfG = (m: number) => padT + innerH - ((Math.max(gMin, Math.min(gMax, m)) - gMin) / (gMax - gMin)) * innerH;

  const realVPath = activeSamples
    .map((s, i) => `${i === 0 ? 'M' : 'L'}${xOf(s[0]).toFixed(1)} ${yOfV(s[2] * 3.6).toFixed(1)}`)
    .join(' ');
  const realGPath = activeSamples
    .filter((s) => s[6] != null)
    .map((s, i) => `${i === 0 ? 'M' : 'L'}${xOf(s[0]).toFixed(1)} ${yOfG(s[6]!).toFixed(1)}`)
    .join(' ');
  const estGPath = estGapPts
    .map((p, i) => `${i === 0 ? 'M' : 'L'}${xOf(p.t).toFixed(1)} ${yOfG(p.gap).toFixed(1)}`)
    .join(' ');

  const handleSvgClick = (e: React.MouseEvent<SVGSVGElement>) => {
    const rect = e.currentTarget.getBoundingClientRect();
    const rx = ((e.clientX - rect.left) / rect.width) * W;
    const t = Math.max(0, Math.min(maxT, ((rx - padL) / innerW) * maxT));
    onTime(Number(t.toFixed(2)));
  };

  const curSample = useMemo(() => {
    if (!activeSamples.length) return null;
    let best = activeSamples[0];
    for (const s of activeSamples) {
      if (Math.abs(s[0] - timeSec) < Math.abs(best[0] - timeSec)) best = s;
    }
    return best;
  }, [activeSamples, timeSec]);

  const vTicks = [vMin, Math.round((vMin + vMax) / 2), vMax];
  const gTicks = [0, Math.round(gMax / 2), gMax];
  const tStep = maxT > 25 ? 10 : 5;
  const tTicks: number[] = [];
  for (let t = 0; t <= maxT + 0.01; t += tStep) tTicks.push(t);

  return (
    <div className={`cmb-real-charts ${stale ? 'is-stale' : ''}`} aria-label="实跑与预估对比曲线">
      <div className="cmb-rc-head">
        <div className="cmb-rc-title">
          <strong>实跑 vs 预估曲线</strong>
          <span className="cmb-rc-legend">
            <i className="lg-real" /> 真实 PNC (run {trial.run_id})
            <i className="lg-est" /> 运动学预估
            {gapThresholdM != null && (
              <>
                <i className="lg-thr" /> 当前净距阈值 {gapThresholdM} m
              </>
            )}
          </span>
          {stale && <em className="cmb-tab-pill warn">参数已改·参考过期</em>}
        </div>
        <button type="button" className="cmb-rc-close" onClick={onClose}>
          收起曲线 ×
        </button>
      </div>
      <div className="cmb-rc-grid">
        <div className="cmb-rc-card">
          <header>
            <b>自车车速 v(t)</b>
            <span>
              t={timeSec.toFixed(1)}s · 实跑 {curSample ? (curSample[2] * 3.6).toFixed(1) : '—'} km/h · 最低{' '}
              {trial.min_ego_kph.v.toFixed(1)} km/h
            </span>
          </header>
          <svg viewBox={`0 0 ${W} ${H}`} onClick={handleSvgClick} role="img" aria-label="自车车速对比曲线">
            {vTicks.map((tick) => (
              <g key={tick}>
                <line x1={padL} x2={W - padR} y1={yOfV(tick)} y2={yOfV(tick)} stroke="#e7edf5" strokeWidth="1" />
                <text x={padL - 4} y={yOfV(tick) + 3} textAnchor="end" fontSize="8.5" fill="#71839c">
                  {tick}
                </text>
              </g>
            ))}
            <line
              x1={padL}
              x2={W - padR}
              y1={yOfV(estVKph)}
              y2={yOfV(estVKph)}
              stroke="#3b82f6"
              strokeWidth="1.4"
              strokeDasharray="4 3"
              opacity="0.85"
            />
            {activeTriggerT != null && (
              <line
                x1={xOf(activeTriggerT)}
                x2={xOf(activeTriggerT)}
                y1={padT}
                y2={H - padB}
                stroke="#0d9488"
                strokeWidth="1"
                strokeDasharray="2 2"
              />
            )}
            <path d={realVPath} fill="none" stroke="#0d9488" strokeWidth="2" />
            <line x1={xOf(timeSec)} x2={xOf(timeSec)} y1={padT} y2={H - padB} stroke="#e11d48" strokeWidth="1.3" />
            {tTicks.map((t) => (
              <text key={t} x={xOf(t)} y={H - 3} textAnchor="middle" fontSize="8.5" fill="#71839c">
                {t}s
              </text>
            ))}
          </svg>
        </div>

        <div className="cmb-rc-card">
          <header>
            <b>{targetObj ? `目标 #${targetObj.id} 纵向净距 Δs(t)` : '纵向净距 Δs(t)'}</b>
            <span>
              t={timeSec.toFixed(1)}s · 实跑 {curSample?.[6] != null ? `${curSample[6].toFixed(1)} m` : '—'} · 最小{' '}
              {activeMinGap.gap.toFixed(1)} m
            </span>
          </header>
          <svg viewBox={`0 0 ${W} ${H}`} onClick={handleSvgClick} role="img" aria-label="纵向净距对比曲线">
            {gTicks.map((tick) => (
              <g key={tick}>
                <line x1={padL} x2={W - padR} y1={yOfG(tick)} y2={yOfG(tick)} stroke="#e7edf5" strokeWidth="1" />
                <text x={padL - 4} y={yOfG(tick) + 3} textAnchor="end" fontSize="8.5" fill="#71839c">
                  {tick}m
                </text>
              </g>
            ))}
            {gapThresholdM != null && (
              <line
                x1={padL}
                x2={W - padR}
                y1={yOfG(gapThresholdM)}
                y2={yOfG(gapThresholdM)}
                stroke="#d97706"
                strokeWidth="1.3"
                strokeDasharray="5 3"
              />
            )}
            {activeTriggerT != null && (
              <line
                x1={xOf(activeTriggerT)}
                x2={xOf(activeTriggerT)}
                y1={padT}
                y2={H - padB}
                stroke="#0d9488"
                strokeWidth="1"
                strokeDasharray="2 2"
              />
            )}
            <path d={estGPath} fill="none" stroke="#3b82f6" strokeWidth="1.4" strokeDasharray="4 3" opacity="0.85" />
            <path d={realGPath} fill="none" stroke="#0d9488" strokeWidth="2" />
            <line x1={xOf(timeSec)} x2={xOf(timeSec)} y1={padT} y2={H - padB} stroke="#e11d48" strokeWidth="1.3" />
            {tTicks.map((t) => (
              <text key={t} x={xOf(t)} y={H - 3} textAnchor="middle" fontSize="8.5" fill="#71839c">
                {t}s
              </text>
            ))}
          </svg>
        </div>
      </div>
    </div>
  );
}
