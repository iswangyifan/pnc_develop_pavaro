import { useState } from 'react';
import type { SceneSetup } from './SceneSetup';

const PRESETS = [
  { label: '单车道 · 3.5m', lanes: 1, width: 3.5, egoLane: 1 },
  { label: '双车道 · 3.75m', lanes: 2, width: 3.75, egoLane: 1 },
  { label: '三车道 · 3.75m', lanes: 3, width: 3.75, egoLane: 2 },
  { label: '四车道 · 3.75m', lanes: 4, width: 3.75, egoLane: 2 },
  { label: '窄路双车道 · 3m', lanes: 2, width: 3.0, egoLane: 1 },
];

export function effectiveRoadSpeedLimitKph(road: string, configured?: number): number {
  if (typeof configured === 'number' && Number.isFinite(configured)) return Number(configured.toFixed(1));
  return road === 'ramp' ? 30.2 : 80;
}

export function roadSummaryText(e: SceneSetup['environment']): string {
  const limit = effectiveRoadSpeedLimitKph(e.road, e.max_speed_limit_kph);
  if (e.road === 'ramp') return `匝道 OSM · 限速 ${limit}`;
  if (e.road === 'oval') return `环道 ${e.lane_count}道 · 限速 ${limit}`;
  return `${e.lane_count}道 ${e.lane_width_m}m · 限速 ${limit}`;
}

export function RoadInspector({ setup }: { setup: SceneSetup }) {
  const { environment: e, change } = setup;
  const [typeOpen, setTypeOpen] = useState(true);
  const [geomOpen, setGeomOpen] = useState(true);
  const isRamp = e.road === 'ramp';
  const isStraight = e.road === 'straight';
  const limitKph = effectiveRoadSpeedLimitKph(e.road, e.max_speed_limit_kph);
  const defaultLimitKph = isRamp ? 30.2 : 80;

  const setLaneCount = (lanes: number) => {
    const clamped = Math.max(1, Math.min(6, Math.round(lanes)));
    change({ lane_count: clamped, ego_lane: Math.min(e.ego_lane, clamped) });
  };
  const setLimitKph = (raw: number) => {
    if (!Number.isFinite(raw)) return;
    const clamped = Math.max(5, Math.min(130, Number(raw.toFixed(1))));
    change({ max_speed_limit_kph: clamped });
  };

  return (
    <div className="virtual-scene-object road-inspector" data-inspector="road">
      <div className="virtual-scene-object-head ego-inspector-head">
        <div>
          <span className="road-role-badge">舞台 · 运行道路</span>
          <h3>道路设置与几何参数</h3>
        </div>
      </div>
      <p className="ego-inspector-note">
        所有道路参数均实时驱动画布并真实下发至仿真器运行（同向车道数、车宽、直道长度与限速均真实生效）。
      </p>

      <details className="sb-accordion" open={typeOpen} onToggle={(ev) => setTypeOpen(ev.currentTarget.open)}>
        <summary>
          <span>道路类型与预设</span>
          <small>{isRamp ? '匝道汇入 · OSM' : isStraight ? `直道 · ${e.lane_count} 车道` : `标准环道 · ${e.lane_count} 车道`}</small>
        </summary>
        <div className="sb-accordion-body">
          <div className="ego-field">
            <label><span>道路类型</span></label>
            <div className="ego-seg-grid" style={{ gridTemplateColumns: 'repeat(3, minmax(0, 1fr))' }}>
              <button type="button" className={isStraight ? 'is-active' : undefined} aria-pressed={isStraight} onClick={() => change({ road: 'straight' })}>同向直道</button>
              <button type="button" className={e.road === 'oval' ? 'is-active' : undefined} aria-pressed={e.road === 'oval'} onClick={() => change({ road: 'oval' })}>标准环道</button>
              <button type="button" className={isRamp ? 'is-active' : undefined} aria-pressed={isRamp} onClick={() => change({ road: 'ramp' })}>匝道 OSM</button>
            </div>
          </div>

          {isStraight && (
            <div className="ego-field">
              <label><span>常用直道预设</span></label>
              <div className="road-preset-grid">
                {PRESETS.map((p) => {
                  const active = e.lane_count === p.lanes && Math.abs(e.lane_width_m - p.width) < 1e-6;
                  return (
                    <button
                      key={p.label}
                      type="button"
                      className={active ? 'is-active' : undefined}
                      aria-pressed={active}
                      onClick={() => change({ road: 'straight', lane_count: p.lanes, lane_width_m: p.width, ego_lane: p.egoLane })}
                    >
                      {p.label}
                    </button>
                  );
                })}
              </div>
            </div>
          )}
        </div>
      </details>

      <details className="sb-accordion" open={geomOpen} onToggle={(ev) => setGeomOpen(ev.currentTarget.open)}>
        <summary>
          <span>精细几何与限速</span>
          <small>{isRamp ? `OSM · 限速 ${limitKph} km/h` : `${e.lane_count}道 ${e.lane_width_m}m · ${limitKph} km/h`}</small>
        </summary>
        <div className="sb-accordion-body">
          {isRamp ? (
            <p className="ego-ramp-hint">匝道使用固定 OSM 地图（synthetic_ramp.osm），车道几何固定，下方可自定义道路限速。</p>
          ) : (
            <>
              <div className="ego-field">
                <label><span>同向车道数量（1–6）</span></label>
                <div className="ego-seg-grid" style={{ gridTemplateColumns: 'repeat(6, minmax(0, 1fr))' }}>
                  {[1, 2, 3, 4, 5, 6].map((n) => (
                    <button
                      key={n}
                      type="button"
                      className={e.lane_count === n ? 'is-active' : undefined}
                      aria-pressed={e.lane_count === n}
                      onClick={() => setLaneCount(n)}
                    >
                      {n}
                    </button>
                  ))}
                </div>
              </div>
              <div className="ego-field-row">
                <div className="ego-field">
                  <label><span>车道宽度 (m)</span></label>
                  <input
                    aria-label="道路车道宽度 (m)"
                    type="number"
                    min={2.5}
                    max={5}
                    step={0.05}
                    value={Number(e.lane_width_m.toFixed(2))}
                    onChange={(ev) => {
                      const v = Number(ev.target.value);
                      if (Number.isFinite(v)) change({ lane_width_m: Math.max(2.5, Math.min(5, v)) });
                    }}
                  />
                </div>
                {isStraight ? (
                  <div className="ego-field">
                    <label><span>直道长度 (m)</span></label>
                    <input
                      aria-label="直道长度 (m)"
                      type="number"
                      min={200}
                      max={10000}
                      step={100}
                      value={Math.round(e.road_length_m)}
                      onChange={(ev) => {
                        const v = Number(ev.target.value);
                        if (Number.isFinite(v)) change({ road_length_m: Math.max(200, Math.min(10000, v)) });
                      }}
                    />
                  </div>
                ) : (
                  <div className="ego-field">
                    <label><span>环道几何</span></label>
                    <input readOnly value="直道1000m + R500m" />
                  </div>
                )}
              </div>
            </>
          )}

          <div className="ego-field">
            <label>
              <span>道路限速 (km/h)</span>
              {typeof e.max_speed_limit_kph === 'number' ? (
                <button
                  type="button"
                  className="road-reset-limit"
                  onClick={() => change({ max_speed_limit_kph: undefined })}
                >
                  恢复默认 ({defaultLimitKph})
                </button>
              ) : (
                <span className="ego-sync-tag">默认 {defaultLimitKph} km/h</span>
              )}
            </label>
            <div className="ego-speed-combo">
              <input
                aria-label="道路限速滑块"
                type="range"
                min={10}
                max={120}
                step={5}
                value={Math.round(limitKph)}
                onChange={(ev) => setLimitKph(Number(ev.target.value))}
              />
              <input
                aria-label="道路限速 (km/h)"
                type="number"
                min={5}
                max={130}
                step={1}
                value={limitKph}
                onChange={(ev) => setLimitKph(Number(ev.target.value))}
              />
            </div>
          </div>
        </div>
      </details>
    </div>
  );
}
