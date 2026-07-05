/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// AES_Context.h
#ifndef SAFETY_EAES_CONTEXT_H
#define SAFETY_EAES_CONTEXT_H

#include <cstdint>
#include <cstring>
#include "eaes/Tools.h"

namespace deepway {
namespace safety {

#define MAX_OBJ_NUM 16  // Maximum number of obstacles

#ifndef M_PI
#define M_PI 3.14159265358979323846  // double
#endif

#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f  // float
#endif

#ifndef DEG_TO_RAD_F
#define DEG_TO_RAD_F (M_PI_F / 180.0f)
#endif

#ifndef RAD_TO_DEG_F
#define RAD_TO_DEG_F (180.0f / M_PI_F)
#endif

enum class AES_LineType : uint8_t {
  kUnknown = 0,       // unknown
  kSolid = 1,         // solid line
  kDashed = 2,        // dashed line
  kDoubleDashed = 3,  // double dashed line
  kDashedSolid = 4,   // left dashed, right solid
  kSolidDashed = 5,   // left solid, right dashed
  kDoubleSolid = 6,   // double solid line
  kRoadEdge = 7       // road edge
};

enum class AES_LineColor : uint8_t {
  kUnknown = 0,  // unknown color
  kWhite = 1,    // white
  kYellow = 2,   // yellow
  kGreen = 3,    // green
  kBlue = 4,     // blue
  kRed = 5,      // red
  kOrange = 6    // orange
};

enum class AES_TargetType : uint8_t {
  kUnknown = 0,     // unknown type
  kCar = 1,         // car
  kMotorcycle = 2,  // motorcycle
  kTricycle = 3,    // tricycle
  kBicycle = 4,     // bicycle
  kAnimal = 5,      // animal
  kPedestrian = 6,  // pedestrian
  kRoadBlock = 7    // road block (e.g., cones, water barriers)
};

enum class AES_SceneType : uint8_t {
  kUnknown = 0,        // unknown scene
  kStationary = 1,     // stationary scene (target is stationary)
  kSameDirection = 2,  // same direction (target is moving in the same direction
                       // as the host vehicle)
  kCutInOut = 3,       // cut in/cut out (target is changing lanes)
  kCross = 4,    // cross (target is crossing in front of the host vehicle)
  kOncoming = 5  // oncoming (target is approaching from the opposite direction)
};

enum class AES_MotionState : uint8_t {
  kUnknown = 0,     // unknown state
  kStationary = 1,  // stationary
  kMoving = 2       // moving
};

struct AES_LineElement_T {
  uint8_t ID;  // ID
  uint8_t Source;  // source (0: vision, 1: map, 2: vision+map, 3: other/reserved)
  float LongDistToStart;  // host vehicle to lane line start longitudinal distance (m)
  float LongDistToEnd;  // host vehicle to lane line end longitudinal distance (m)
  AES_LineColor Color;  // lane line color
  float Conf;           // confidence (0~100)
  AES_LineType Type;    // lane line type
  uint8_t Status;       // status flag (bit field definition, reserved)
  bool Valid;           // Valid
  float A0;             // Polynomial constant term (lateral offset, m)
  float A1;             // First-order coefficient (heading angle, rad)
  float A2;             // Quadratic term coefficient (half of curvature, 1/m)
  float A3;             // Cubic term coefficient (curvature derivative, 1/m²)
};

struct AES_Line_T {
  AES_LineElement_T left;   // left current lane line
  AES_LineElement_T right;  // right current lane line
  AES_LineElement_T next_left;  // left adjacent lane line (next segment, for远视)
  AES_LineElement_T next_right;  // right adjacent lane line (next segment)
  AES_LineElement_T left_edge;   // left road edge
  AES_LineElement_T right_edge;  // right road edge
};

struct AES_AI_HostInfo {
  float AI_LeftFrontWhlSpd_kph;    // left front wheel speed (km/h)
  bool AI_LeftFrontWhlSpd_Valid;   // left front wheel speed valid flag
  float AI_LeftRearWhlSpd_kph;     // left rear wheel speed (km/h)
  bool AI_LeftRearWhlSpd_Valid;    // left rear wheel speed valid flag
  float AI_RightFrontWhlSpd_kph;   // right front wheel speed (km/h)
  bool AI_RightFrontWhlSpd_Valid;  // right front wheel speed valid flag
  float AI_RightRearWhlSpd_kph;    // right rear wheel speed (km/h)
  bool AI_RightRearWhlSpd_Valid;   // right rear wheel speed valid flag
  float AI_Host_LongAccel_mps2;    // host vehicle longitudinal acceleration (m/s², forward is positive)
  float AI_Host_LatAccel_mps2;  // host vehicle lateral acceleration (m/s², left is positive)
  float AI_Host_YawRate_rps;  // yaw rate (rad/s, clockwise is positive)
  float AI_Host_Spd_kph;      // host vehicle speed (km/h, forward is positive)
  float AI_Host_Length;       // host vehicle length (m)
  float AI_Host_Width;        // host vehicle width (m)
  float AI_Host_DistanceFromRAtoFB;  // host vehicle distance from rear axis to front bumper (m)
  float AI_Host_WheelBase;           // host vehicle wheelbase (m)
  float AI_HandTorque_Nm;            // steering wheel torque (Nm)
  float AI_StrWhlAng_Deg;     // steering wheel angle (degrees, left turn is positive)
  float AI_StrWhlAngSpd_Dps;  // steering wheel angle speed (degrees/second)
  float AI_EPSMed_deg;        // EPS median angle (degrees, steering wheel zero
                              // position offset)
};

struct AES_ObjElement_T {
  uint8_t ID;               // target unique ID (0~255)
  uint8_t Conf;             // confidence (0~255, 255=highest)
  AES_TargetType Type;      // target type (vehicle, pedestrian, cyclist, etc.)
  AES_SceneType SceneType;  // scene type (stationary, same direction, merging, lateral, opposite)
  AES_MotionState MotionState;  // motion state (stationary/moving)
  uint8_t TaFailCheck;  // threat assessment failure check flag (non-zero
                        // indicates risk)
  float Width;          // target width (m)
  float Length;         // target length (m)
  float Angle;  // target heading angle (rad, counter-clockwise is positive)
  float PosnX;  // longitudinal position (m, forward of host vehicle is positive)
  float PosnY;  // lateral position (m, left of host vehicle is positive)
  float Box_LeftBottom_LongDist;  // boundary box left bottom longitudinal distance (m)
  float Box_LeftBottom_LatDist;   // boundary box left bottom lateral distance (m)
  float Box_RightTop_LongDist;  // boundary box right top longitudinal distance (m)
  float Box_RightTop_LatDist;   // boundary box right top lateral distance (m)
  float VelX_Abs_mps;     // absolute longitudinal velocity (m/s, forward is positive)
  float VelY_Abs_mps;     // absolute lateral velocity (m/s, left is positive)
  float AccelX_Abs_mps2;  // absolute longitudinal acceleration (m/s²)
  float AccelY_Abs_mps2;  // absolute lateral acceleration (m/s²)
  float VelX_Rel_mps;     // relative longitudinal velocity (m/s, approaching is negative)
  float VelY_Rel_mps;     // relative lateral velocity (m/s)
  float AccelX_Rel_mps2;  // relative longitudinal acceleration (m/s²)
  float Jerk_mps3;        // jerk (m/s³)
  float Xolc;             // lateral offset to pre-collision time (XOLC, s)
  float TTC;              // time to collision (TTC, s)
  float Age;              // target age (s)
};
struct AES_Obj_T {
  AES_ObjElement_T obstacle_Front_FCW_Car;  // front FCW vehicle target
  AES_ObjElement_T obstacle_Front_AEB_Car;  // front AEB vehicle target
  AES_ObjElement_T obstacle_Front_FCW_Vru;  // front FCW vulnerable road user (VRU) target
  AES_ObjElement_T obstacle_Front_AEB_Vru;  // front AEB vulnerable road user target
  AES_ObjElement_T obstacle_Front_FCW_Cross;  // front FCW intersection target
  AES_ObjElement_T obstacle_Front_AEB_Cross;  // front AEB intersection target
  AES_ObjElement_T obstacle_Front_FCW_OC;     // front FCW other category target
  AES_ObjElement_T obstacle_Front_AEB_OC;     // front AEB other category target
  AES_ObjElement_T obstacle_FL_FCW_Obj;       // left front FCW target
  AES_ObjElement_T obstacle_FL_AEB_Obj;       // left front AEB target
  AES_ObjElement_T obstacle_FR_FCW_Obj;       // right front FCW target
  AES_ObjElement_T obstacle_FR_AEB_Obj;       // right front AEB target
  AES_ObjElement_T obstacle_RL_FCW_Obj;       // left rear FCW target
  AES_ObjElement_T obstacle_RL_AEB_Obj;       // left rear AEB target
  AES_ObjElement_T obstacle_RR_FCW_Obj;       // right rear FCW target
  AES_ObjElement_T obstacle_RR_AEB_Obj;       // right rear AEB target
};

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
  kLeftInnerActive = 4,   // Left inner active (currently steering left)
  kRightInnerActive = 5,  // Right inner active (currently steering right)
  kLeftActive = 6,   // Left active (currently steering left)
  kRightActive = 7,  // Right active (currently steering right)
  kError = 8         // Error state (disabled)
};

enum class ArbiState : uint8_t { kInit = 0, kBrake = 1, kSteer = 2 };

// ========== CalibrationParams ==========
struct CalibrationParams {
  // ---------- ObjectsExtract ----------
  float kf_MaxTTC = 25.5f;
  float kf_MaxXOLC = 30.0f;
  uint8_t kf_ObjectsConfMin = 60;
  bool kt_TgtDefaultInfo = false;  // Whether to use default target dimensions (pedestrian/car/bicycle)
  bool kt_TgtIsCar = false;        // Whether to focus only on car targets
  bool kt_TgtIsBicycle = false;    // Whether to focus on bicycle targets
  bool kt_AdjustVehWidth = false;  // Whether to adjust vehicle width (add offset)
  float kt_VehWidthOffset = 0.3f;  // Vehicle width adjustment offset (m)
  float k_ObjRunUpMinLongSpd = 1.0472f;  // Minimum longitudinal speed for "run-up" scenario (m/s)
  float k_ObjRunUpMaxLatSpd = 0.4f;  // Maximum lateral speed for "run-up" scenario (m/s)
  float k_ObjRunUpMaxHeadingAng = 1.0472f;  // Maximum heading angle for "run-up" scenario (rad)
  float k_ObjCrossMinLatSpd = 0.8f;  // Minimum lateral speed for "cross traffic" scenario (m/s)
  float k_ObjCrossMaxLongSpd = 1.0f;  // Maximum longitudinal speed for "cross traffic" scenario (m/s)
  float k_ObjCrossMinLongDist = 0.0f;  // Minimum longitudinal distance for "cross traffic" scenario (m)
  float k_ObjCrossMinHeadingAng = 1.0472f;  // Minimum heading angle for "cross traffic" scenario (rad)
  float k_ObjCrossMaxHeadingAng = 2.0944f;  // Maximum heading angle for "cross traffic" scenario (rad)
  float k_ObjOnComingMaxLongSpd = -0.1f;  // Maximum longitudinal speed for "oncoming" scenario (negative means approaching)
  float k_ObjOnComingMinLongDist = 0.1f;  // Minimum longitudinal distance for "oncoming" scenario (m)
  float k_ObjOnComingMaxHeadingAngle = 2.0944f;  // Maximum heading angle for "oncoming" scenario (rad)
  float k_MaxTgtLongRange = 120.0f;  // Maximum longitudinal detection range of target (m)
  float k_MaxTgtLatRange = 7.0f;  // Maximum lateral detection range of target (m)
  float k_ObjMove_LonSpdThr = 0.4f;  // Longitudinal speed threshold to determine target motion (m/s)
  float k_ObjMove_LatSpdThr = 0.4f;  // Lateral speed threshold to determine target motion (m/s)
  float k_AgeThr_Cross = 3.0f;  // Maximum existence time for cross traffic target (s)
  float k_AgeThr_Default = 5.0f;  // Default maximum existence time for target (s)

  // // ---------- Enable_Evaluation ----------
  // float k_MainTgtBigWidth = 2.65f;  // Main target width above this value is considered "large target" (m)
  // float k_LatBiasOffset = 0.2f;     // Lateral bias offset (m)
  // float k_TgtLatMove_SpdThred = 0.15f;  // Target lateral movement speed threshold (m/s)
  // float k_LeftDrvTorqHiThres = 1.0f;  // Left driver hand torque high threshold (Nm)
  // float k_LeftDrvTorqLoThres = 0.8f;  // Left driver hand torque low threshold (Nm)
  // float k_LeftStrAngHiThres = 6.0f;  // Left steering wheel angle high threshold (deg)
  // float k_LeftStrAngLoThres = 2.0f;  // Left steering wheel angle low threshold (deg)
  // float k_RightDrvTorqHiThres = -1.0f;  // Right driver hand torque high threshold (Nm)
  // float k_RightDrvTorqLoThres = -0.8f;  // Right driver hand torque low threshold (Nm)
  // float k_RightStrAngHiThres = -6.0f;  // Right steering wheel angle high threshold (deg)
  // float k_RightStrAngLoThres = -2.0f;  // Right steering wheel angle low threshold (deg)
  // float k_DrvTqSatisfy_maintain = 0.1f;  // Duration to maintain hand torque satisfaction condition (s)
  // float k_DrvTqNotSatisfy_maintain = 0.5f;  // Duration to maintain hand torque dissatisfaction condition (s)
  // float k_log_vel_threshold = 2.0f;   // 相对速度阈值 (m/s)
  // float k_time_to_collision_eval = 5.2f;  // Time horizon for collision evaluation (s)

  // // ---------- NeighborLaneOcc ----------
  // bool k_NeighborLaneObjEnable = true;  // Switch for adjacent lane obj check parameters
  // float k_NeighborLaneObjTTCThr = 4.0f;  // TTC threshold (s), only considered dangerous if below this
  // float k_NeighborLaneObjApproachVelThr = 5.5f;  // Approach speed threshold (m/s), only considered if relative speed (approaching) exceeds this
  // float k_NeighborLaneObjLongFront = 50.0f;  // Forward check distance (m)
  // float k_NeighborLaneObjLongRear = 50.0f;   // Rearward check distance (m)
  // float k_NeighborLaneObjLatThr = 2.8f;      // Lateral overlap buffer (m)
  // bool k_NeighborLaneOccEnable = false;  // Switch for adjacent lane occupancy check parameters

  // // ---------- TOI ----------
  // float k_TOI_min_long_dist = -5.0f;      // Minimum longitudinal distance (m)
  // float k_TOI_max_long_dist = 150.0f;     // Maximum longitudinal distance (m)
  // float k_TOI_min_ttc = 0.0f;             // Minimum time to collision (s)
  // float k_TOI_max_ttc = 8.0f;             // Maximum time to collision (s)
  // float k_TOI_max_rel_vel_mps = 30.0f;    // Maximum relative speed (m/s)
  // float k_TOI_max_abs_vel_mps = 50.0f;    // Maximum absolute speed (m/s)
  // float k_TOI_max_abs_accel_mps2 = 8.0f;  // Maximum absolute acceleration (m/s²)
  // float k_TOI_max_abs_lat_vel_mps = 5.0f;  // Maximum absolute lateral speed (m/s)
  // float k_TOI_min_overlap = 0.0f;          // Minimum overlap ratio (0~1)
  // float k_TOI_max_overlap = 1.0f;          // Maximum overlap ratio
  // float k_TOI_max_heading_angle_rad = M_PI_F / 3.0f;  // Maximum heading angle (rad)

  // // ---------- Path_Planning ----------
  // float k_latBiasStep = 0.1f;  // Lateral bias step size (m)
  // float k_MaxLatAccel = 3.0f;  // Maximum lateral acceleration (m/s²)
  // float k_TTC_Ratio = 1.1f;    // TTC safety factor
  // uint8_t k_Num_LatBias = 40;  // Number of lateral bias sample points横向偏置采样点数
  // float k_Min_LatBias = 0.3f;  // Minimum lateral bias (m)最小横向偏置
  // float k_PP_ColCheckSafetyDis_x = 0.5f;  // Collision check longitudinal safety distance (m)碰撞检查纵向安全距离
  // float k_PP_ColCheckSafetyDis_y = 0.8f;  // Collision check lateral safety distance (m)碰撞检查横向安全距离

  // // ---------- Motion_Control ----------
  // float k_MC_Stable_LatError_Threshold = 0.25f;      // Stable lateral error threshold (m)
  // float k_MC_SteerCmplt_DelayBuffer = 0.5f;  // Steering completion delay buffer (s)
  // float k_MC_ForcedCompleteAtvTim = 7.0f;    // forced completion time (s)
  // float k_MC_FunctionResetTim = 20.0f;       // function reset time (s)

  // // ---------- PID ----------
  // float k_p_y = 1.2f; // Proportional gain for lateral error
  // float k_max_desired_heading_rad = 0.4f;   // Maximum desired heading correction (rad)
  // float k_min_vehicle_speed_mps = 0.5f;     // Minimum vehicle speed for control (m/s)
  // float k_p_psi = 0.8f;  // Proportional gain for heading error
  // float k_d_psi = 0.2f;  // Derivative gain for heading error
  // bool k_enable_ff = true;  // Whether to enable feedforward control based on desired curvature
  // float k_max_steer_angle_deg = 150.0f;  // Maximum steering angle (deg)
  // float k_steering_ratio = 24.85f;  // Steering ratio (for converting wheel angle to steering angle)
  // float k_max_desired_yaw_rate_rps = 0.6f;  // Maximum desired yaw rate (rad/s)
  // float k_max_steer_rate_dps = 350.0f;  // Maximum steering angle rate (deg/s)
  // float k_max_lateral_accel_mps2 = 3.0f; // Maximum lateral acceleration (m/s²)
  // float k_speed_steer_limit_x[6] = {0.0f, 30.0f, 60.0f, 90.0f, 120.0f, 150.0f}; // Speed breakpoints for steering angle limit (km/h)
  // float k_speed_steer_limit_y[6] = {300.0f, 250.0f, 180.0f, 120.0f, 80.0f, 60.0f}; // Corresponding maximum steering angles at the speed breakpoints (deg)
  // int k_speed_steer_limit_size = 6; // Size of the speed_steer_limit tables
  // float k_output_filter_tau_s = 0.05f;  // Time constant for low-pass filtering the steering output (s)

  // // ---------- Arbitration ----------
  // float k_Brake_Hold_Time = 10.0f;       // Brake Hold Time (s)
};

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

  void InitKalman();  // Initialize Kalman filters (yaw rate, longitudinal/lateral acceleration)

  // inhibit & error
  int hand_torque_cnt = 0;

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
  bool emergency_brake_latched_ = false;   // 锁存状态
  int emergency_brake_counter_ = 0;        // 锁存计数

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
  bool left_inner_enable = false;             // Whether a path exists on the left
  bool right_inner_enable = false;            // Whether a path exists on the right
  bool left_can_avoid = false;          // Whether left evasive is possible
  bool right_can_avoid = false;         // Whether right evasive is possible
  uint8_t chosen_direction = 0;  // Chosen direction (0=none, 1=inner_left, 2=inner_right, 3=left, 4=right)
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