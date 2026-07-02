/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// AES_Context.h
#ifndef SAFETY_EAES_CONTEXT_H
#define SAFETY_EAES_CONTEXT_H

#include <cstdint>
#include <cstring>

#include "eaes/BusDefines.h"
#include "eaes/Tools.h"

namespace deepway {
namespace safety {

enum class CutOutDirection : uint8_t {
  kNone = 0,  // No cut-out (target has not left the ego lane)
  kLeft = 1,  // Left cut-out (target is moving to the left)
  kRight = 2  // Right cut-out (target is moving to the right)
};

enum class AES_Mode : uint8_t {
  kOff = 0,          // Off (function disabled)
  kPassive = 1,      // Passive (not activated, conditions not met)
  kStandby = 2,      // Standby (conditions met, waiting for trigger)
  kEnable = 3,       // enable (can steer)
  kLeftActive = 4,   // Left active (currently steering left)
  kRightActive = 5,  // Right active (currently steering right)
  kError = 6         // Error state (disabled)
};

enum class ArbiState : uint8_t { kInit = 0, kBrake = 1, kSteer = 2 };

// ========== CalibrationParams ==========
struct CalibrationParams {
  // ---------- ObjectsExtract ----------
  float MaxTTC = 25.5f;  // Maximum time to collision threshold (s), targets exceeding this are ignored
  float MaxXOLC = 30.0f;  // Maximum extended offset to line of collision threshold (s)
  uint8_t ObjectsConfMin = 60;  // Minimum target confidence (0~100)
  bool TgtDefaultInfo = false;  // Whether to use default target dimensions (pedestrian/car/bicycle)
  bool TgtIsCar = false;        // Whether to focus only on car targets
  bool TgtIsBicycle = false;    // Whether to focus on bicycle targets
  bool AdjustVehWidth = false;  // Whether to adjust vehicle width (add offset)
  float VehWidthOffset = 0.3f;  // Vehicle width adjustment offset (m)
  float ObjRunUpMinLongSpd = 1.0472f;  // Minimum longitudinal speed for "run-up" scenario (m/s)
  float ObjRunUpMaxLatSpd = 0.4f;  // Maximum lateral speed for "run-up" scenario (m/s)
  float ObjRunUpMaxHeadingAng = 1.0472f;  // Maximum heading angle for "run-up" scenario (rad)
  float ObjCrossMinLatSpd = 0.8f;  // Minimum lateral speed for "cross traffic" scenario (m/s)
  float ObjCrossMaxLongSpd = 1.0f;  // Maximum longitudinal speed for "cross traffic" scenario (m/s)
  float ObjCrossMinLongDist = 0.0f;  // Minimum longitudinal distance for "cross traffic" scenario (m)
  float ObjCrossMinHeadingAng = 1.0472f;  // Minimum heading angle for "cross traffic" scenario (rad)
  float ObjCrossMaxHeadingAng = 2.0944f;  // Maximum heading angle for "cross traffic" scenario (rad)
  float ObjOnComingMaxLongSpd = -0.1f;  // Maximum longitudinal speed for "oncoming" scenario (negative means approaching)
  float ObjOnComingMinLongDist = 0.1f;  // Minimum longitudinal distance for "oncoming" scenario (m)
  float ObjOnComingMaxHeadingAngle = 2.0944f;  // Maximum heading angle for "oncoming" scenario (rad)
  float MaxTgtLongRange = 100.0f;  // Maximum longitudinal detection range of target (m)
  float MaxTgtLatRange = 7.0f;  // Maximum lateral detection range of target (m)
  float ObjMove_LonSpdThr = 0.4f;  // Longitudinal speed threshold to determine target motion (m/s)
  float ObjMove_LatSpdThr = 0.4f;  // Lateral speed threshold to determine target motion (m/s)
  float AgeThr_Cross = 3.0f;  // Maximum existence time for cross traffic target (s)
  float AgeThr_Default = 5.0f;  // Default maximum existence time for target (s)

  // ---------- Enable_Evaluation ----------
  float MainTgtBigWidth = 2.65f;  // Main target width above this value is considered "large target" (m)
  float LatBiasOffset = 0.2f;     // Lateral bias offset (m)
  float TgtLatMove_SpdThred = 0.15f;  // Target lateral movement speed threshold (m/s)
  float LeftDrvTorqHiThres = 1.0f;  // Left driver hand torque high threshold (Nm)
  float LeftDrvTorqLoThres = 0.8f;  // Left driver hand torque low threshold (Nm)
  float LeftStrAngHiThres = 6.0f;  // Left steering wheel angle high threshold (deg)
  float LeftStrAngLoThres = 2.0f;  // Left steering wheel angle low threshold (deg)
  float RightDrvTorqHiThres = -1.0f;  // Right driver hand torque high threshold (Nm)
  float RightDrvTorqLoThres = -0.8f;  // Right driver hand torque low threshold (Nm)
  float RightStrAngHiThres = -6.0f;  // Right steering wheel angle high threshold (deg)
  float RightStrAngLoThres = -2.0f;  // Right steering wheel angle low threshold (deg)
  float DrvTqSatisfy_maintain = 0.1f;  // Duration to maintain hand torque satisfaction condition (s)
  float DrvTqNotSatisfy_maintain = 0.5f;  // Duration to maintain hand torque dissatisfaction condition (s)
  float log_vel_threshold = 2.0f;   // 相对速度阈值 (m/s)
  float time_to_eval = 5.2f;  // Time horizon for collision evaluation (s)

  // ---------- NeighborLaneOcc ----------
  bool NeighborLaneOccEnable = true;  // Switch for adjacent lane occupancy check parameters
  float NeighborLaneOccTTCThr = 4.0f;  // TTC threshold (s), only considered dangerous if below this
  float NeighborLaneOccApproachVelThr = 0.5f;  // Approach speed threshold (m/s), only considered if relative speed (approaching) exceeds this
  float NeighborLaneOccLongFront = 50.0f;  // Forward check distance (m)
  float NeighborLaneOccLongRear = 50.0f;   // Rearward check distance (m)
  float NeighborLaneOccLatThr = 2.8f;      // Lateral overlap buffer (m)

  // ---------- TOI ----------
  float TOI_min_long_dist = -5.0f;      // Minimum longitudinal distance (m)
  float TOI_max_long_dist = 150.0f;     // Maximum longitudinal distance (m)
  float TOI_min_ttc = 0.0f;             // Minimum time to collision (s)
  float TOI_max_ttc = 8.0f;             // Maximum time to collision (s)
  float TOI_max_rel_vel_mps = 30.0f;    // Maximum relative speed (m/s)
  float TOI_max_abs_vel_mps = 50.0f;    // Maximum absolute speed (m/s)
  float TOI_max_abs_accel_mps2 = 8.0f;  // Maximum absolute acceleration (m/s²)
  float TOI_max_abs_lat_vel_mps = 5.0f;  // Maximum absolute lateral speed (m/s)
  float TOI_min_overlap = 0.0f;          // Minimum overlap ratio (0~1)
  float TOI_max_overlap = 1.0f;          // Maximum overlap ratio
  float TOI_max_heading_angle_rad = M_PI_F / 3.0f;  // Maximum heading angle (rad)

  // ---------- Path_Planning ----------
  float k_latBiasStep = 0.2f;  // Lateral bias step size (m)
  float k_MaxLatAccel = 4.0f;  // Maximum lateral acceleration (m/s²)
  float k_TTC_Ratio = 1.1f;    // TTC safety factor
  uint8_t k_Num_LatBias = 20;  // Number of lateral bias sample points横向偏置采样点数
  float k_Min_LatBias = 0.7f;  // Minimum lateral bias (m)最小横向偏置
  float kf32_AES_PP_ColCheckSafetyDis_x = 0.5f;  // Collision check longitudinal safety distance (m)碰撞检查纵向安全距离
  float kf32_AES_PP_ColCheckSafetyDis_y = 0.5f;  // Collision check lateral safety distance (m)碰撞检查横向安全距离
  float kf32_AES_PP_FS_LatBuffer = 0.5f;  // Free space lateral buffer (m)                      ///暂时不考虑自由驾驶空间
  float kf32_AES_PP_FS_LgtBuffer = 1.0f;  // Free space longitudinal buffer (m)                 ///暂时不考虑自由驾驶空间
  bool k_AES_PP_FSCheck_Enable = false;   // Whether to enable free space check                 ///暂时不考虑自由驾驶空间
  float k_AES_PP_FSPointsMinConf = 80.0f;  // Minimum confidence for free space points (%)      ///暂时不考虑自由驾驶空间
  float kf32_AES_PP_DeccelCalcLaneRange = 8.0f;  // Lane range for deceleration calculation (m) ///暂时不考虑自由驾驶空间

  // ---------- Motion_Control ----------
  float k_Stable_LatError_Threshold = 0.1f;      // Stable lateral error threshold (m)
  float k_AES_MC_SteerCmplt_DelayBuffer = 0.5f;  // Steering completion delay buffer (s)
  float k_MC_SCC_ForcedCompleteAtvTim = 7.0f;    // SCC forced completion time (s)
  float k_MC_SCC_FunctionResetTim = 20.0f;       // SCC function reset time (s)

  // ---------- PID ----------
  float kp_y = 0.5f; // Proportional gain for lateral error
  float max_desired_heading_rad = 0.4f;   // Maximum desired heading correction (rad)
  float min_vehicle_speed_mps = 0.5f;     // Minimum vehicle speed for control (m/s)
  float kp_psi = 1.2f;  // Proportional gain for heading error
  float kd_psi = 0.3f;  // Derivative gain for heading error
  bool enable_ff = true;  // Whether to enable feedforward control based on desired curvature
  float steering_ratio = 24.85f;  // Steering ratio (for converting wheel angle to steering angle)
  float max_steer_angle_deg = 300.0f;  // Maximum steering angle (deg)
  float max_desired_yaw_rate_rps = 0.6f;  // Maximum desired yaw rate (rad/s)
  float max_steer_rate_dps = 150.0f;  // Maximum steering angle rate (deg/s)
  float max_lateral_accel_mps2 = 3.0f; // Maximum lateral acceleration (m/s²)
  float speed_steer_limit_x[6] = {0.0f, 30.0f, 60.0f, 90.0f, 120.0f, 150.0f}; // Speed breakpoints for steering angle limit (km/h)
  float speed_steer_limit_y[6] = {300.0f, 250.0f, 180.0f, 120.0f, 80.0f, 60.0f}; // Corresponding maximum steering angles at the speed breakpoints (deg)
  int speed_steer_limit_size = 6; // Size of the speed_steer_limit tables
  float output_filter_tau_s = 0.05f;  // Time constant for low-pass filtering the steering output (s)
};

using AES_Context = CalibrationParams;  // Directly use CalibrationParams as
                                        // AES_Context to avoid redefinition.

// ========== Host vehicle dynamic information ==========
class HostContext {
 public:
  HostContext() = default;
  ~HostContext() = default;

  // Motion state
  float heading = 0.0f;       // Host vehicle heading angle (rad, positive left)
  float speed_mps = 0.0f;     // Host vehicle speed (m/s, forward positive)
  float yaw_rate_rps = 0.0f;  // Yaw rate (rad/s, clockwise positive)
  float long_accel_mps2 = 0.0f;  // Longitudinal acceleration (m/s², forward positive)
  float lat_accel_mps2 = 0.0f;  // Lateral acceleration (m/s², left positive)
  float hand_torque_nm = 0.0f;  // Driver hand torque (Nm, left turn positive)
  float steer_angle_deg = 0.0f;  // Steering wheel angle (deg, left turn positive)
  float steer_angle_speed_dps = 0.0f;  // Steering wheel angle speed (deg/s)
  bool emergency_light_signal = false;  // Emergency light status (0=no flash, 1=hazard lights)

  // Vehicle dimensions
  float length_m = 0.0f;          // Host vehicle length (m)
  float width_m = 0.0f;           // Host vehicle width (m)
  float wheelbase_m = 0.0f;       // Wheelbase (m)
  float front_overhang_m = 0.0f;  // Distance from rear axle to front bumper (m)

  // Wheel speed information (for slope calculation)
  float lf_wheel_speed_kph = 0.0f;  // Left front wheel speed (km/h)
  bool lf_wheel_valid = false;      // Left front wheel speed valid flag
  float lr_wheel_speed_kph = 0.0f;  // Left rear wheel speed (km/h)
  bool lr_wheel_valid = false;      // Left rear wheel speed valid flag
  float rf_wheel_speed_kph = 0.0f;  // Right front wheel speed (km/h)
  bool rf_wheel_valid = false;      // Right front wheel speed valid flag
  float rr_wheel_speed_kph = 0.0f;  // Right rear wheel speed (km/h)
  bool rr_wheel_valid = false;      // Right rear wheel speed valid flag

  // Algorithm computed values (filled by AdaptorInput, etc.)
  float estimated_radius_m = 0.0f;  // Estimated turning radius (m)
  float lane_width_m = 0.0f;        // Lane width (m)
  float lane_angle_diff_rad = 0.0f;  // Angle deviation between lane and host heading (rad)
  float road_slope_deg = 0.0f;  // Road slope (degrees)
};

// ========== Target list and tracking state ==========
class ObjectContext {
 public:
  ObjectContext() = default;
  ~ObjectContext() = default;

  AES_ObjElement_T fusion[MAX_OBJ_NUM];   // Fused input targets (provided by perception each cycle)
  AES_ObjElement_T tracked[MAX_OBJ_NUM];  // Internally maintained tracked targets (filtered across cycles)
  uint8_t main_target_idx = 0;   // Index of main target in tracked array
  AES_ObjElement_T main_target;  // Copy of main target (for easy access)
 private:
  void UpdateMainTarget();  // Update main_target copy based on main_target_idx
};

// ========== AES state machine memory (across cycles) ==========
class AESStateMemory {
 public:
  AESStateMemory() = default;
  ~AESStateMemory() = default;

  void InitKalman();  // Initialize Kalman filters (yaw rate,
                      // longitudinal/lateral acceleration)

  // Mode and timing
  AES_Mode mode = AES_Mode::kPassive;  // Current AES mode
  float sustain_time = 0.0f;           // Duration in current mode (s)
  float active_timer_sec = 0.0f;       // Activation state timer (s)
  float stable_timer = 0.0f;           // Stable state timer (s)

  // Target history
  bool tgt_is_high_conf_n_1 = false;  // Whether main target was high confidence in previous cycle
  bool drv_left_str_n_1 = false;  // Driver left turn intent flag in previous cycle
  bool drv_right_str_n_1 = false;  // Driver right turn intent flag in previous cycle
  uint8_t prev_target_id = 0;        // Main target ID from previous cycle
  uint8_t tp_target_id_pro_n_1 = 0;  // "Target prompt" ID from previous cycle
  AES_SceneType tp_target_scene_pro_n_1 = AES_SceneType::kUnknown;  // Scene type from previous cycle
  bool tgt_disappear = false;   // Whether main target has disappeared

  // Steering activation history
  bool left_steer_active_n_1 = false;   // Left activation flag at T-1
  bool right_steer_active_n_1 = false;  // Right activation flag at T-1

  // Planning history (for steering hold)
  bool pp_left_can_avoid_n_1 = false;  // Left avoidable flag from previous cycle
  bool pp_right_can_avoid_n_1 = false;  // Right avoidable flag from previous cycle
  float link_poly_n_1[6] = {0.0f};  // Path polynomial coefficients planned in previous cycle
  uint8_t path_direction_n_1 = 0;  // Planned direction from previous cycle (0=none,1=left,2=right)
  float transition_time_n_1 = 0.0f;  // Transition time from previous cycle (s)
  float end_state_lat_offset_n_1 = 0.0f;    // Final lateral offset from previous cycle (m)
  float base_ttc_n_1 = 0.0f;  // Base TTC from previous cycle (s)
  float init_left_lat = 0.0f;   // 控制激活时，左车道线在预瞄点处的横向坐标 
  float init_right_lat = 0.0f;  // 控制激活时，右车道线在预瞄点处的横向坐标 
  bool steer_complete_n_1 = false;  // Whether steering completed in previous cycle
  bool bsa_steering_active_n_1 = false;  // BSA steering activation flag at T-1
  bool bsa_steering_active_n_2 = false;  // BSA steering activation flag at T-2

  // Slope calculation history
  float prev_avg_whl_spd_mps = -1.0f;  // Average wheel speed from previous cycle (m/s)

  // Filtered values
  float filtered_curvature = 0.0f;  // Filtered lane curvature (1/m)
  float last_raw_curv = 0.0f;       // Raw curvature from previous cycle
  float filtered_lane_angle_diff = 0.0f;  // Filtered lane heading deviation (rad)

  // Driver steering state machine internal states
  int left_drv_state = 0;  // Current state of left turn hand torque state machine
  float left_drv_timer = 0.0f;  // Timer for left turn hand torque state (s)
  int right_drv_state = 0;  // Current state of right turn hand torque state machine
  float right_drv_timer = 0.0f;  // Timer for right turn hand torque state (s)

  // CutOut confirmation counters
  uint8_t cutout_left_counter = 0;   // Continuous count for left cut-out
  uint8_t cutout_right_counter = 0;  // Continuous count for right cut-out
  uint8_t cutout_none_counter = 0;   // Continuous count for no cut-out
  CutOutDirection last_cutout_direction = CutOutDirection::kNone;  // Last cut-out direction

  // AEB CanAvoid confirmation history (currently unused, reserved)
  uint8_t aeb_canavoid_history = 0;     // History bitmask of AEB avoidable flag
  bool aeb_canavoid_confirmed = false;  // Confirmed AEB avoidable flag

  ArbiState arbi_state = ArbiState::kInit;  // Current state of arbitration state machine

  // Timer and flag to suppress re-activation after steering completion (to
  // resolve multi-instance shared static variable issue)
  float suppress_timer = 0.0f;  // Suppression timer (s)
  bool feature_active = false;  // Suppression active flag
  float left_line_A0_n1 = 0.0f;    // 上一周期的左车道线A0
  float right_line_A0_n1 = 0.0f;   // 上一周期的右车道线A0
  bool active_line_change = false;  // 已换道标志位
  Kalman1D yaw_kf;      // Kalman filter for yaw rate
  Kalman1D lon_acc_kf;  // Kalman filter for longitudinal acceleration
  Kalman1D lat_acc_kf;  // Kalman filter for lateral acceleration
};

// ========== Planning and control output (per cycle) ==========
class PlanningOutput {
 public:
  PlanningOutput() = default;
  ~PlanningOutput() = default;

  float link_poly[6] = {0.0f};          // Path polynomial coefficients [C0..C5]
  float transition_time_s = 0.0f;       // Transition time (s)
  float end_state_lat_offset_m = 0.0f;  // Final lateral offset (m)
  float base_ttc_s = 0.0f;              // Base time to collision (s)
  bool left_enable = false;             // Whether a path exists on the left
  bool right_enable = false;            // Whether a path exists on the right
  bool left_can_avoid = false;          // Whether left evasive is possible
  bool right_can_avoid = false;         // Whether right evasive is possible
  uint8_t chosen_direction = 0;  // Chosen direction (0=none, 1=left, 2=right)
  float host_curv_rad = 0.0f;    // Host vehicle curvature (1/m)
};

// ========== Final output (after arbitration) ==========
class AESOutput {
 public:
  AESOutput() = default;
  ~AESOutput() = default;

  void Reset();

  bool aeb_intervention = false;  // Whether AEB is intervening
  bool aes_intervention = false;  // Whether AES is intervening
  bool emergency_steering_required = false;  // Whether emergency steering is requested
  float steering_angle_deg = 0.0f;  // Requested steering wheel angle (deg)
  float steering_rate_dps = 0.0f;   // Requested steering rate (deg/s)
  bool steering_valid = false;      // Whether steering output is valid
  bool emergency_brake_required = false;  // Whether emergency braking is requested
  float brake_deceleration_mps2 = 0.0f;   // Requested brake deceleration (m/s²)
  bool decelerate_isvalid = false;        // Whether brake output is valid
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_CONTEXT_H