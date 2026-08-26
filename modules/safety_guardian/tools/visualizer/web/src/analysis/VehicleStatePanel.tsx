import { SafetyGuardianDebugFrame } from "../data/debugFrame";

interface VehicleStatePanelProps {
  frame: SafetyGuardianDebugFrame | null;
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

  return (
    <div className="panel-block vehicle-state-panel" aria-label="vehicle state">
      <div className="panel-title">车辆状态</div>
      <div className="vehicle-state-grid">
        <div className="vehicle-state-card">
          <span>车速</span>
          <strong>
            {formatNumber(speedMps)} <small>m/s</small>
          </strong>
          <small>
            {speedMps == null || !Number.isFinite(speedMps)
              ? "-"
              : `${formatNumber(speedMps * 3.6, 1)} km/h`}
          </small>
        </div>
        <div className="vehicle-state-card">
          <span>方向盘转角</span>
          <strong>
            {formatNumber(steeringDeg)} <small>deg</small>
          </strong>
          <small>
            cmd {formatNumber(frame?.control_status?.steering_cmd_deg)} deg
          </small>
        </div>
        <div className="vehicle-state-card">
          <span>车辆加速度</span>
          <strong>
            {formatNumber(accelerationMps2)} <small>m/s²</small>
          </strong>
          <small>
            cmd {formatNumber(frame?.control_status?.acceleration_cmd_mps2)}{" "}
            m/s²
          </small>
        </div>
        <div
          className={`vehicle-state-card ${
            globalState == null ? "" : globalOk ? "status-ok" : "status-bad"
          }`}
        >
          <span>定位状态 · global state</span>
          <strong>
            {formatCodeName(globalState, frame?.ego?.global_state_name)}
          </strong>
          <small>10 = AHRS_FUSE_ALL_GOOD</small>
        </div>
        <div className="vehicle-state-card">
          <span>编队状态</span>
          <strong className="vehicle-state-multiline">
            <span>HNP {hnpText}</span>
            <span>IptsFuncModeReq {iptsText}</span>
          </strong>
          <small>chassis vehicle_body_info</small>
        </div>
      </div>
    </div>
  );
}
