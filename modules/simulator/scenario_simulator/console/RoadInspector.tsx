import {transitionError} from './lane-transition.mjs';
import { useEffect, useState } from 'react';
import type { SceneSetup } from './SceneSetup';
import {
  OSM_MAP_CATALOG,
  defaultRoadSpeedLimitKph,
  isOsmRoad,
  normalizeCurveParams,
  resolveOsmRoadConfig,
  totalProceduralLength,
} from './road-models.mjs';

const PRESETS = [
  { label: '单车道 · 3.5m', lanes: 1, width: 3.5, egoLane: 1 },
  { label: '双车道 · 3.75m', lanes: 2, width: 3.75, egoLane: 1 },
  { label: '三车道 · 3.75m', lanes: 3, width: 3.75, egoLane: 2 },
  { label: '四车道 · 3.75m', lanes: 4, width: 3.75, egoLane: 2 },
  { label: '窄路双车道 · 3m', lanes: 2, width: 3.0, egoLane: 1 },
];

const CURVE_RADIUS_PRESETS = [25, 50, 100, 250, 500];

type OsmMapInfo = (typeof OSM_MAP_CATALOG)[number];

export function effectiveRoadSpeedLimitKph(road: string, configured?: number, env?: Partial<SceneSetup['environment']>): number {
  if (typeof configured === 'number' && Number.isFinite(configured)) return Number(configured.toFixed(1));
  return defaultRoadSpeedLimitKph({ ...env, road });
}

export function roadSummaryText(e: SceneSetup['environment']): string {
  if (e.lane_transition) {
    const t=e.lane_transition;
    return `${e.lane_count}道 · ${t.side==='left'?'左':'右'}侧${t.end_width_m===0?'车道消失':'收窄至 '+t.end_width_m+' m'} · 前方 ${t.start_m} m`;
  }
  const limit = effectiveRoadSpeedLimitKph(e.road, e.max_speed_limit_kph, e);
  if (isOsmRoad(e.road)) {
    const osm = resolveOsmRoadConfig(e);
    const shortName = osm.file === 'synthetic_ramp.osm' ? '匝道 OSM' : `${osm.file.replace(/\.osm$/, '')} · OSM`;
    return `${shortName} · 限速 ${limit}`;
  }
  if (e.road === 'curve') {
    const c = normalizeCurveParams(e);
    return `单弯 R${Math.round(c.curve_radius_m)} ${c.curve_direction === 'right' ? '右' : '左'}${Math.round(c.curve_angle_deg)}° · ${e.lane_count}道 · 限速 ${limit}`;
  }
  if (e.road === 's_curve') {
    const c = normalizeCurveParams(e);
    return `S弯 R${Math.round(c.curve_radius_m)} · ${e.lane_count}道 · 限速 ${limit}`;
  }
  if (e.road === 'oval') return `环道 ${e.lane_count}道 · 限速 ${limit}`;
  return `${e.lane_count}道 ${e.lane_width_m}m · 限速 ${limit}`;
}

export function RoadInspector({ setup }: { setup: SceneSetup }) {
  const { environment: e, change } = setup;
  const [typeOpen, setTypeOpen] = useState(true);
  const [geomOpen, setGeomOpen] = useState(true);
  const [osmMaps, setOsmMaps] = useState<OsmMapInfo[]>(OSM_MAP_CATALOG);
  const [customPoseOpen, setCustomPoseOpen] = useState(false);

  useEffect(() => {
    let cancelled = false;
    void fetch('/api/road-maps', { cache: 'no-store' })
      .then(r => (r.ok ? r.json() : null))
      .then(data => {
        if (!cancelled && data?.ok && Array.isArray(data.maps) && data.maps.length > 0) {
          setOsmMaps(data.maps);
        }
      })
      .catch(() => {});
    return () => { cancelled = true; };
  }, []);

  const isOsm = isOsmRoad(e.road);
  const taper=e.lane_transition;
  const isStraight = e.road === 'straight';
  const isCurve = e.road === 'curve';
  const isSCurve = e.road === 's_curve';
  const isOval = e.road === 'oval';
  const isCurveLike = isCurve || isSCurve;

  const osmCfg = isOsm ? resolveOsmRoadConfig(e) : null;
  const activeOsmInfo = osmMaps.find(item => item.file === osmCfg?.file) ?? osmCfg?.entry ?? osmMaps[0];
  const curve = normalizeCurveParams(e);
  const defaultLimitKph = defaultRoadSpeedLimitKph(e);
  const limitKph = effectiveRoadSpeedLimitKph(e.road, e.max_speed_limit_kph, e);

  const setLaneCount = (lanes: number) => {
    const clamped = Math.max(1, Math.min(6, Math.round(lanes)));
    change({ lane_count: clamped, ego_lane: Math.min(e.ego_lane, clamped) });
  };
  const setLimitKph = (raw: number) => {
    if (!Number.isFinite(raw)) return;
    const clamped = Math.max(5, Math.min(130, Number(raw.toFixed(1))));
    change({ max_speed_limit_kph: clamped });
  };

  const selectOsmMap = (file: string) => {
    const info = osmMaps.find(item => item.file === file) ?? OSM_MAP_CATALOG[0];
    const spawn = info.spawns[0];
    change({
      road: file === 'synthetic_ramp.osm' ? 'ramp' : 'osm',
      osm_map: info.file,
      ego_init_x: spawn.x,
      ego_init_y: spawn.y,
      ego_init_heading: spawn.heading,
      max_speed_limit_kph: undefined,
    });
  };

  const selectCurveMode = (mode: 'curve' | 's_curve') => {
    const base = normalizeCurveParams({ ...e, road: mode });
    change({
      road: mode,
      curve_entry_m: base.curve_entry_m,
      curve_radius_m: base.curve_radius_m,
      curve_angle_deg: mode === 's_curve' && e.road !== 's_curve' ? 60 : base.curve_angle_deg,
      curve_direction: base.curve_direction,
      curve_mid_m: base.curve_mid_m,
      curve_exit_m: base.curve_exit_m,
    });
  };

  const matchedSpawnId = osmCfg
    ? activeOsmInfo.spawns.find(s =>
        Math.abs(s.x - osmCfg.init_x) < 0.05 &&
        Math.abs(s.y - osmCfg.init_y) < 0.05 &&
        Math.abs(s.heading - osmCfg.init_heading) < 0.02
      )?.id ?? 'custom'
    : '';

  return (
    <div className="virtual-scene-object road-inspector" data-inspector="road">
      <div className="virtual-scene-object-head ego-inspector-head">
        <div>
          <span className="road-role-badge">舞台 · 运行道路</span>
          <h3>道路设置与几何参数</h3>
        </div>
      </div>
      <p className="ego-inspector-note">
        支持「程序化道路（精准扫参直道/弯道/S弯/环道）」与「OSM 拓扑地图（匝道/高速互通/环岛/路口）」，画布与仿真器实时同步。
      </p>

      <details className="sb-accordion" open={typeOpen} onToggle={(ev) => setTypeOpen(ev.currentTarget.open)}>
        <summary>
          <span>道路模式与路网</span>
          <small>{isOsm ? `OSM · ${activeOsmInfo.file.replace(/\.osm$/, '')}` : isStraight ? `程序化直道 · ${e.lane_count}道` : isCurve ? `单弯道 · R${Math.round(curve.curve_radius_m)}` : isSCurve ? `连续 S 弯 · R${Math.round(curve.curve_radius_m)}` : `标准环道 · ${e.lane_count}道`}</small>
        </summary>
        <div className="sb-accordion-body">
          <div className="ego-field">
            <label><span>路网来源</span></label>
            <div className="ego-seg-grid" style={{ gridTemplateColumns: 'repeat(2, minmax(0, 1fr))' }}>
              <button type="button" className={!isOsm ? 'is-active' : undefined} aria-pressed={!isOsm} onClick={() => { if (isOsm) change({ road: 'straight' }); }}>程序化生成道路</button>
              <button type="button" className={isOsm ? 'is-active' : undefined} aria-pressed={isOsm} onClick={() => { if (!isOsm) selectOsmMap(e.osm_map || 'synthetic_ramp.osm'); }}>OSM 拓扑地图</button>
            </div>
          </div>

          {!isOsm ? (
            <>
              <div className="ego-field">
                <label><span>程序化路型</span></label>
                <div className="ego-seg-grid" style={{ gridTemplateColumns: 'repeat(4, minmax(0, 1fr))' }}>
                  <button type="button" className={isStraight ? 'is-active' : undefined} aria-pressed={isStraight} onClick={() => change({ road: 'straight' })}>同向直道</button>
                  <button type="button" className={isCurve ? 'is-active' : undefined} aria-pressed={isCurve} onClick={() => selectCurveMode('curve')}>单弯道</button>
                  <button type="button" className={isSCurve ? 'is-active' : undefined} aria-pressed={isSCurve} onClick={() => selectCurveMode('s_curve')}>连续 S 弯</button>
                  <button type="button" className={isOval ? 'is-active' : undefined} aria-pressed={isOval} onClick={() => change({ road: 'oval' })}>标准环道</button>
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
            </>
          ) : (
            <>
              <div className="ego-field">
                <label><span>选择内置 OSM 地图（{osmMaps.length} 张）</span></label>
                <select aria-label="选择 OSM 地图" value={activeOsmInfo.file} onChange={(ev) => selectOsmMap(ev.target.value)}>
                  {osmMaps.map(item => (
                    <option key={item.file} value={item.file}>{item.label}</option>
                  ))}
                </select>
                <p className="ego-ramp-hint">{activeOsmInfo.summary}</p>
              </div>
              <div className="ego-field">
                <label><span>自车出生点预设</span></label>
                <select
                  aria-label="OSM 出生点预设"
                  value={matchedSpawnId}
                  onChange={(ev) => {
                    const sp = activeOsmInfo.spawns.find(s => s.id === ev.target.value);
                    if (sp) change({ ego_init_x: sp.x, ego_init_y: sp.y, ego_init_heading: sp.heading });
                  }}
                >
                  {activeOsmInfo.spawns.map(sp => (
                    <option key={sp.id} value={sp.id}>{sp.label}</option>
                  ))}
                  {matchedSpawnId === 'custom' && <option value="custom">自定义位姿</option>}
                </select>
              </div>
              <details className="sb-accordion" open={customPoseOpen} onToggle={(ev) => setCustomPoseOpen(ev.currentTarget.open)}>
                <summary>
                  <span>高级 · 自定义地图出生位姿</span>
                  <small>({osmCfg!.init_x.toFixed(1)}, {osmCfg!.init_y.toFixed(1)})</small>
                </summary>
                <div className="sb-accordion-body">
                  <div className="ego-field-row">
                    <div className="ego-field">
                      <label><span>init_x (m)</span></label>
                      <input type="number" step={0.5} value={Number(osmCfg!.init_x.toFixed(2))} onChange={(ev) => { const v = Number(ev.target.value); if (Number.isFinite(v)) change({ ego_init_x: v }); }} />
                    </div>
                    <div className="ego-field">
                      <label><span>init_y (m)</span></label>
                      <input type="number" step={0.5} value={Number(osmCfg!.init_y.toFixed(2))} onChange={(ev) => { const v = Number(ev.target.value); if (Number.isFinite(v)) change({ ego_init_y: v }); }} />
                    </div>
                    <div className="ego-field">
                      <label><span>heading (rad)</span></label>
                      <input type="number" step={0.05} value={Number(osmCfg!.init_heading.toFixed(4))} onChange={(ev) => { const v = Number(ev.target.value); if (Number.isFinite(v)) change({ ego_init_heading: v }); }} />
                    </div>
                  </div>
                </div>
              </details>
            </>
          )}
        </div>
      </details>

      <details className="sb-accordion" open={geomOpen} onToggle={(ev) => setGeomOpen(ev.currentTarget.open)}>
        <summary>
          <span>精细几何与限速</span>
          <small>{isOsm ? `OSM · 限速 ${limitKph} km/h` : `${e.lane_count}道 ${e.lane_width_m}m · ${limitKph} km/h`}</small>
        </summary>
        <div className="sb-accordion-body">
          {!isOsm && (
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
                ) : isOval ? (
                  <div className="ego-field">
                    <label><span>环道几何</span></label>
                    <input readOnly value="直道1000m + R500m" />
                  </div>
                ) : (
                  <div className="ego-field">
                    <label><span>道路总长</span></label>
                    <input readOnly value={`${Math.round(totalProceduralLength(e))} m`} />
                  </div>
                )}
              </div>

              {isStraight && <div className="ego-field">
                <label>外侧车道变化 · 自车初始位置起算</label>
                <div className="ego-seg-grid" style={{gridAutoFlow:"column"}}>
                  {['保持','收窄','消失'].map((label,i)=><button key={label} type="button"
                    aria-pressed={(taper?taper.end_width_m===0?2:1:0)===i}
                    className={(taper?taper.end_width_m===0?2:1:0)===i?'is-active':''}
                    disabled={i===2&&e.lane_count<2}
                    onClick={()=>change({lane_transition:i===0?undefined:{
                      side:taper?.side??'right',start_m:taper?.start_m??60,length_m:taper?.length_m??50,
                      end_width_m:i===2?0:taper?.end_width_m||Math.min(3,e.lane_width_m-0.25)}})}>{label}</button>)}
                </div>
                {taper && <>
                  <div className="ego-seg-grid" style={{gridAutoFlow:"column"}}>{(['left','right'] as const).map(side=>
                    <button type="button" key={side} className={taper.side===side?'is-active':''} aria-pressed={taper.side===side}
                      onClick={()=>change({lane_transition:{...taper,side}})}>{side==='left'?'最左车道':'最右车道'}</button>)}</div>
                  {(['start_m','length_m','end_width_m'] as const).map((key,i)=>key==='end_width_m'&&!taper.end_width_m?null:
                    <label key={key}><span>{['起点距离 (m)','渐变长度 (m)','末端宽度 (m)'][i]}</span>
                      <input type="number" step={i===2?0.05:1} min={[5,10,2][i]} value={taper[key]}
                        onChange={ev=>change({lane_transition:{...taper,[key]:i===2?Math.max(2,Number(ev.target.value)):Number(ev.target.value)}})}/>
                    </label>)}
                  <small role="status">{transitionError(e)||`前方 ${taper.start_m}–${taper.start_m+taper.length_m} m 渐变 · ${e.lane_count} → ${e.lane_count-(taper.end_width_m===0?1:0)} 车道`}</small>
                </>}
              </div>}
              {isCurveLike && (
                <>
                  <div className="ego-field">
                    <label><span>弯道半径 R (m) · 常用曲率预设</span></label>
                    <div className="ego-seg-grid" style={{ gridTemplateColumns: 'repeat(5, minmax(0, 1fr))' }}>
                      {CURVE_RADIUS_PRESETS.map(r => (
                        <button
                          key={r}
                          type="button"
                          className={Math.round(curve.curve_radius_m) === r ? 'is-active' : undefined}
                          aria-pressed={Math.round(curve.curve_radius_m) === r}
                          onClick={() => change({ curve_radius_m: r })}
                        >
                          R{r}
                        </button>
                      ))}
                    </div>
                  </div>
                  <div className="ego-field-row">
                    <div className="ego-field">
                      <label><span>弯道半径 (m)</span></label>
                      <input type="number" min={15} max={1500} step={5} value={Math.round(curve.curve_radius_m)} onChange={(ev) => { const v = Number(ev.target.value); if (Number.isFinite(v)) change({ curve_radius_m: Math.max(15, Math.min(1500, v)) }); }} />
                    </div>
                    <div className="ego-field">
                      <label><span>单弯转角 (°)</span></label>
                      <input type="number" min={15} max={270} step={5} value={Math.round(curve.curve_angle_deg)} onChange={(ev) => { const v = Number(ev.target.value); if (Number.isFinite(v)) change({ curve_angle_deg: Math.max(15, Math.min(270, v)) }); }} />
                    </div>
                    <div className="ego-field">
                      <label><span>{isSCurve ? '首弯方向' : '转向'}</span></label>
                      <select aria-label="弯道方向" value={curve.curve_direction} onChange={(ev) => change({ curve_direction: ev.target.value === 'right' ? 'right' : 'left' })}>
                        <option value="left">向左弯</option>
                        <option value="right">向右弯</option>
                      </select>
                    </div>
                  </div>
                  <div className="ego-field-row">
                    <div className="ego-field">
                      <label><span>入弯直道 (m)</span></label>
                      <input type="number" min={20} max={2000} step={10} value={Math.round(curve.curve_entry_m)} onChange={(ev) => { const v = Number(ev.target.value); if (Number.isFinite(v)) change({ curve_entry_m: Math.max(20, Math.min(2000, v)) }); }} />
                    </div>
                    {isSCurve && (
                      <div className="ego-field">
                        <label><span>弯间直道 (m)</span></label>
                        <input type="number" min={0} max={1000} step={10} value={Math.round(curve.curve_mid_m)} onChange={(ev) => { const v = Number(ev.target.value); if (Number.isFinite(v)) change({ curve_mid_m: Math.max(0, Math.min(1000, v)) }); }} />
                      </div>
                    )}
                    <div className="ego-field">
                      <label><span>出弯直道 (m)</span></label>
                      <input type="number" min={50} max={5000} step={20} value={Math.round(curve.curve_exit_m)} onChange={(ev) => { const v = Number(ev.target.value); if (Number.isFinite(v)) change({ curve_exit_m: Math.max(50, Math.min(5000, v)) }); }} />
                    </div>
                  </div>
                </>
              )}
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
