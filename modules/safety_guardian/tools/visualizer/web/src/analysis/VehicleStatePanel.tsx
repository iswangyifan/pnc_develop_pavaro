import { useEffect, useState } from "react";
import { ChevronDown, ChevronRight } from "lucide-react";

import { SafetyGuardianDebugFrame } from "../data/debugFrame";

interface VehicleStatePanelProps {
  frame: SafetyGuardianDebugFrame | null;
}

const PANEL_COLLAPSED_KEY = "sg-visualizer.vehicle-state-collapsed";

function readStoredBool(key: string, fallback: boolean): boolean {
  try {
    const raw = window.localStorage.getItem(key);
    if (raw === "1" || raw === "true") {
      return true;
    }
    if (raw === "0" || raw === "false") {
      return false;
    }
  } catch {
    // ignore storage failures
  }
  return fallback;
}

function writeStoredBool(key: string, value: boolean): void {
  try {
    window.localStorage.setItem(key, value ? "1" : "0");
  } catch {
    // ignore storage failures
  }
}

function formatNumber(value: number | null | undefined, digits = 2): string {
  if (value == null || !Number.isFinite(value)) {
    return "-";
  }
  return value.toFixed(digits);
}

function formatText(value: string | null | undefined): string {
  if (value == null || value.trim() === "") {
    return "-";
  }
  return value;
}

function formatCodeName(
  code: number | null | undefined,
  name: string | null | undefined,
): string {
  if (code == null || !Number.isFinite(code)) {
    return "-";
  }
  const label = formatText(name);
  return label === "-" ? String(code) : `${code}-${label}`;
}

export function VehicleStatePanel({
  frame,
}: VehicleStatePanelProps): JSX.Element {
  const [collapsed, setCollapsed] = useState(() =>
    readStoredBool(PANEL_COLLAPSED_KEY, false),
  );

  useEffect(() => {
    writeStoredBool(PANEL_COLLAPSED_KEY, collapsed);
  }, [collapsed]);

  const speedMps = frame?.ego?.speed_mps;
  const steeringDeg =
    frame?.control_status?.steering_actual_deg ??
    (frame?.action?.steering_isvalid ? frame.action.steering : null);
  const accelerationMps2 =
    frame?.control_status?.acceleration_actual_mps2 ?? null;
  const globalState = frame?.ego?.global_state;
  const globalOk = globalState === 10;
  const hnpText = formatCodeName(
    frame?.ego?.hnp_work_status,
    frame?.ego?.hnp_status_name,
  );
  const iptsText = formatCodeName(
    frame?.ego?.ipts_function_mode_req,
    frame?.ego?.ipts_function_mode_req_name,
  );
  const hazard = frame?.ego?.emergency_light_signal;
  const hazardText =
    hazard == null ? "-" : hazard ? "开" : "关";
  const safeStopReq = frame?.ego?.leader_veh_safe_stop_req;
  const safeStopReqText =
    safeStopReq == null ? "-" : safeStopReq ? "开" : "关";
  const leftTurn = frame?.ego?.left_turn_signal;
  const rightTurn = frame?.ego?.right_turn_signal;
  const turnSignalMissing = leftTurn == null && rightTurn == null;
  const turnSignalText = turnSignalMissing
    ? "-"
    : leftTurn === true && rightTurn === true
      ? "左右"
      : leftTurn === true
        ? "左"
        : rightTurn === true
          ? "右"
          : "无";
  const turnSignalActive = leftTurn === true || rightTurn === true;
  const speedKph =
    speedMps == null || !Number.isFinite(speedMps)
      ? "-"
      : `${formatNumber(speedMps * 3.6, 1)} km/h`;
  const summary = [
    speedMps != null && Number.isFinite(speedMps)
      ? `${formatNumber(speedMps, 1)}m/s`
      : null,
    steeringDeg != null && Number.isFinite(steeringDeg)
      ? `${formatNumber(steeringDeg, 0)}°`
      : null,
    accelerationMps2 != null && Number.isFinite(accelerationMps2)
      ? `${formatNumber(accelerationMps2, 2)}m/s²`
      : null,
    hazard === true ? "双闪" : null,
    safeStopReq === true ? "按键" : null,
    turnSignalActive ? `转向${turnSignalText}` : null,
  ]
    .filter(Boolean)
    .join(" · ");

  return (
    <div
      className={`vehicle-state-panel${collapsed ? " is-collapsed" : ""}`}
      aria-label="vehicle state"
    >
      <button
        className="vehicle-state-toggle"
        onClick={() => setCollapsed((value) => !value)}
        type="button"
        title={collapsed ? "展开车辆状态" : "折叠车辆状态"}
      >
        <span className="vehicle-state-toggle-label">车辆状态</span>
        {collapsed ? (
          <span className="vehicle-state-summary">{summary || "-"}</span>
        ) : null}
        {collapsed ? <ChevronRight size={12} /> : <ChevronDown size={12} />}
      </button>
      {collapsed ? null : (
        <div className="vehicle-state-rows">
          <div className="vehicle-state-row">
            <span>车速</span>
            <strong>
              {formatNumber(speedMps)} m/s
              <small>{speedKph}</small>
            </strong>
          </div>
          <div className="vehicle-state-row">
            <span>转角</span>
            <strong>
              {formatNumber(steeringDeg)} deg
              <small>
                cmd {formatNumber(frame?.control_status?.steering_cmd_deg)}
              </small>
            </strong>
          </div>
          <div className="vehicle-state-row">
            <span>加速度</span>
            <strong>
              {formatNumber(accelerationMps2)} m/s²
              <small>
                cmd{" "}
                {formatNumber(frame?.control_status?.acceleration_cmd_mps2)}
              </small>
            </strong>
          </div>
          <div
            className={`vehicle-state-row ${
              globalState == null ? "" : globalOk ? "status-ok" : "status-bad"
            }`}
          >
            <span>定位</span>
            <strong>
              {formatCodeName(globalState, frame?.ego?.global_state_name)}
            </strong>
          </div>
          <div className="vehicle-state-row">
            <span>HNP</span>
            <strong>{hnpText}</strong>
          </div>
          <div className="vehicle-state-row">
            <span>Ipts</span>
            <strong>{iptsText}</strong>
          </div>
          <div className="vehicle-state-row vehicle-state-row-pair">
            <span className="vehicle-state-pair">
              <span>双闪</span>
              <strong
                className={
                  hazard == null ? "" : hazard ? "status-warn" : "status-ok"
                }
              >
                {hazardText}
              </strong>
            </span>
            <span className="vehicle-state-pair">
              <span>按键</span>
              <strong
                className={
                  safeStopReq == null
                    ? ""
                    : safeStopReq
                      ? "status-warn"
                      : "status-ok"
                }
              >
                {safeStopReqText}
              </strong>
            </span>
            <span className="vehicle-state-pair">
              <span>转向灯</span>
              <strong
                className={
                  turnSignalMissing
                    ? ""
                    : turnSignalActive
                      ? "status-warn"
                      : "status-ok"
                }
              >
                {turnSignalText}
              </strong>
            </span>
          </div>
        </div>
      )}
    </div>
  );
}
