import { useState } from 'react';
import type { SceneSetup } from './SceneSetup';
import { isOsmRoad } from './road-models.mjs';

export function formatKph(mps: number): number {
  if (!Number.isFinite(mps)) return 0;
  return Number((mps * 3.6).toFixed(2));
}

export function EgoInspector({ setup }: { setup: SceneSetup }) {
  const { environment: e, change } = setup;
  const [initOpen, setInitOpen] = useState(true);
  const [vehicleOpen, setVehicleOpen] = useState(true);
  const kph = formatKph(e.ego_speed_mps);
  const isRamp = isOsmRoad(e.road);
  const laneCount = Math.max(1, Math.min(6, Math.round(e.lane_count || 3)));
  const setSpeedKph = (raw: number) => {
    if (!Number.isFinite(raw)) return;
    const clamped = Math.max(0, Math.min(100, raw));
    change({ ego_speed_mps: clamped / 3.6 });
  };
  return (
    <div className="virtual-scene-object ego-inspector" data-inspector="ego">
      <div className="virtual-scene-object-head ego-inspector-head">
        <div>
          <span className="ego-role-badge">自车 · 受测主角</span>
          <h3>自车属性与初态</h3>
        </div>
      </div>
      <p className="ego-inspector-note">
        自车只配置初态与车体物理属性，启动后由真实 PNC 规划控制闭环接管，无需编排动作脚本。修改初速会即时同步画布与时间轴预览。
      </p>

      <details
        className="sb-accordion"
        open={initOpen}
        onToggle={(event) => setInitOpen(event.currentTarget.open)}
      >
        <summary>
          <span>初态与车道</span>
          <small>{isRamp ? `${kph} km/h · OSM 起点` : `${kph} km/h · 车道 ${e.ego_lane}`}</small>
        </summary>
        <div className="sb-accordion-body">
          <div className="ego-field">
            <label>
              <span>自车初速 (km/h)</span>
              <span className="ego-sync-tag">同步预览与运行</span>
            </label>
            <div className="ego-speed-combo">
              <input
                aria-label="自车初速滑块"
                type="range"
                min={0}
                max={100}
                step={1}
                value={Math.round(kph)}
                onChange={(event) => setSpeedKph(Number(event.target.value))}
              />
              <input
                aria-label="自车初速 (km/h)"
                type="number"
                min={0}
                max={100}
                step={1}
                value={kph}
                onChange={(event) => setSpeedKph(Number(event.target.value))}
              />
            </div>
          </div>

          {isRamp ? (
            <p className="ego-ramp-hint">匝道 OSM 地图固定自车起点 (50, 0)，不适用直道车道号与里程。</p>
          ) : (
            <>
              <div className="ego-field">
                <label><span>起始车道（右起 1）</span></label>
                <div
                  className="ego-seg-grid"
                  style={{ gridTemplateColumns: `repeat(${Math.min(laneCount, 4)}, minmax(0, 1fr))` }}
                >
                  {Array.from({ length: laneCount }, (_, idx) => idx + 1).map((lane) => (
                    <button
                      key={lane}
                      type="button"
                      className={e.ego_lane === lane ? 'is-active' : undefined}
                      aria-pressed={e.ego_lane === lane}
                      onClick={() => change({ ego_lane: lane })}
                    >
                      车道 {lane}
                    </button>
                  ))}
                </div>
              </div>
              <div className="ego-field">
                <label><span>初始里程 s (m)</span></label>
                <input
                  aria-label="自车初始里程 (m)"
                  type="number"
                  min={0}
                  max={5000}
                  step={5}
                  value={Number(e.ego_s_m.toFixed(2))}
                  onChange={(event) => {
                    const value = Number(event.target.value);
                    if (Number.isFinite(value)) change({ ego_s_m: Math.max(0, Math.min(5000, value)) });
                  }}
                />
              </div>
            </>
          )}
        </div>
      </details>

      <details
        className="sb-accordion"
        open={vehicleOpen}
        onToggle={(event) => setVehicleOpen(event.currentTarget.open)}
      >
        <summary>
          <span>车型与动力学</span>
          <small>{`${e.with_trailer ? '带挂' : '不带挂'} · ${Number(e.mass_ton.toFixed(1))} t · ${e.control_mode}`}</small>
        </summary>
        <div className="sb-accordion-body">
          <div className="ego-field">
            <label><span>挂接配置</span></label>
            <div className="ego-seg-grid">
              <button
                type="button"
                className={e.with_trailer ? 'is-active' : undefined}
                aria-pressed={e.with_trailer}
                onClick={() => change({ with_trailer: true })}
              >
                带挂
              </button>
              <button
                type="button"
                className={!e.with_trailer ? 'is-active' : undefined}
                aria-pressed={!e.with_trailer}
                onClick={() => change({ with_trailer: false })}
              >
                不带挂
              </button>
            </div>
          </div>
          <div className="ego-field-row">
            <div className="ego-field">
              <label><span>真实整车质量 (t)</span></label>
              <input
                aria-label="真实整车质量 (t)"
                type="number"
                min={1}
                max={100}
                step={0.5}
                value={Number(e.mass_ton.toFixed(2))}
                onChange={(event) => {
                  const value = Number(event.target.value);
                  if (Number.isFinite(value)) change({ mass_ton: Math.max(1, Math.min(100, value)) });
                }}
              />
            </div>
            <div className="ego-field">
              <label><span>控制模型</span></label>
              <select
                aria-label="自车控制模型"
                value={e.control_mode}
                onChange={(event) => change({ control_mode: event.target.value })}
              >
                <option value="t">轮扭矩动力学 t</option>
                <option value="k">运动学 k</option>
                <option value="p">理想轨迹跟随 p</option>
              </select>
            </div>
          </div>
        </div>
      </details>
    </div>
  );
}
