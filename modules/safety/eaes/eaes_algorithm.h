/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// eaes_algorithm.h
#ifndef SAFETY_EAES_ALGORITHM_H
#define SAFETY_EAES_ALGORITHM_H

#include <memory>

#include "eaes/AES_Context.h"
#include "eaes/MotionPlanner.h"
#include "eaes/ObjectsExtract.h"
#include "eaes/PID_SteerAng_Control.h"
#include "eaes/Tools.h"
#include "em_occ_obstacle.pb.h"
#include "safety_output.pb.h"
#include "safety_config.pb.h"

namespace deepway {
namespace safety {

class EaesAlgorithm {
 public:
  EaesAlgorithm() = default;
  ~EaesAlgorithm() = default;

  void Init(const SafetyConfig& config);

  void Run(bool inhibit_flg, bool fault_flg, 
           HostContext& host, AES_Line_T& lanes, ObjectContext& objects,
           AESStateMemory& state, PlanningOutput& plan_out, AESOutput& output,
           const pnc::SafetyOutput& lon_safety_output,
           const std::shared_ptr<pnc::EmOccObstacles>& occ_obstacles,
           pnc::SafetyOutput* const safety, float task_period_s);

 private:
  // ========== Target Persistence Manager ==========
  // When the main target briefly disappears and the driver has steering intent,
  // continue the target from the previous cycle to avoid control jitter.
  void TargetSustainManager(bool tgt_high_conf_prev, bool drv_left_prev,
                            bool drv_right_prev, uint8_t tgt_id,
                            AES_SceneType tgt_scene, bool steer_complete,
                            float task_period_s, float max_sustain_time,
                            uint8_t& processed_id,
                            AES_SceneType& processed_scene, bool& sustain_flag,
                            bool& disappear);

  // ========== Lane Type Evaluator ==========
  // Determine whether AES evasion is allowed based on lane line type and color
  // (e.g., double solid lines/road shoulder are forbidden).
  void LaneTypeEvaluator(AES_LineType left_type, AES_LineType right_type,
                         AES_LineColor left_color, AES_LineColor right_color,
                         AES_LineType next_left_type, AES_LineType next_right_type,
                         AES_LineColor next_left_color, AES_LineColor next_right_color, 
                         float left_A0, float right_A0,
                         float next_left_A0, float next_right_A0, 
                         float box_left_lat, float box_right_lat, float host_width,
                         bool& left_denied, bool& right_denied, 
                         bool& left_inner_denied, bool& right_inner_denied);

  // ========== Target Overlap Evaluator ==========
  // Predict the lateral overlap ratio (0~1) between ego and target at TTC
  // moment, used to assess cut-in/cut-out risk.
  float TargetOverlapEvaluator(AES_TargetType type, float ttc, float vel_y_abs,
                               float box_left_lat, float box_right_lat,
                               float posn_y, float length, float angle,
                               float host_width, float lat_move_threshold);

  // ========== Collision Evaluator ==========
  // Simulate the motion of ego and target at discrete time points to determine
  // whether there is a collision risk.
  bool CollisionEvaluator(float host_speed_mps, float host_yaw_rate,
                          float host_width, float host_length, float host_d,
                          const AES_ObjElement_T& target, float task_period_s);

  // ========== Target Lateral Bias Evaluator ==========
  // Evaluate whether the target's lateral position or width prohibits evasion
  // on a side.
  void TargetLateralBiasEvaluator(float box_left_lat, float box_right_lat, float Width, 
                                  AES_TargetType type, AES_SceneType scene,
                                  float vel_y_abs, float host_width,
                                  float main_tgt_big_width,
                                  float lat_bias_offset, bool& left_big,
                                  bool& right_big, bool& left_denied,
                                  bool& right_denied);

  // ========== Movement Type Evaluator ==========
  // Determine whether the target's longitudinal/lateral motion meets evasion
  // enable conditions.
  bool IsLongMoveValid(const AES_ObjElement_T& target, float overlap,float rel_vel_threshold,
                        float ttc_min = 0.5f, float ttc_max = 8.0f);

  bool IsLeftMoveValid(const AES_ObjElement_T& target, float overlap,
                       float lat_vel_threshold = 0.3f, float overlap_threshold = 0.8f);
  bool IsRightMoveValid(const AES_ObjElement_T& target, float overlap,
                        float lat_vel_threshold = 0.3f, float overlap_threshold = 0.8f);

  // ========== Driver Steering Evaluator ==========
  // Based on hand torque and steering wheel angle, determine driver's
  // left/right steering intent via state machine.
  void DriverSteerEvaluator(float hand_torque_nm, float steer_angle_deg,
                            float task_period_s,
                            bool& left_intent, bool& right_intent);
  bool CheckLeftActive(float torque, float angle);

  bool CheckLeftRelease(float torque, float angle);

  bool CheckRightActive(float torque, float angle);

  bool CheckRightRelease(float torque, float angle);

  // ========== TOI Evaluator ==========
  // Check whether the target is a valid Target Of Interest and distinguish high confidence.
  void TOIEvaluator(const AES_ObjElement_T& target, float overlap,
                    const AES_LineElement_T& left_lane, bool& is_conf,
                    bool& is_high_conf);

  // ========== CutOut Evaluator ==========
  // Determine whether the target is leaving the ego lane (moving laterally to
  // adjacent lane), requiring confirmation over 3 consecutive frames.
  CutOutDirection CutOutEvaluator(const AES_ObjElement_T& target,
                                  float host_speed_mps, float host_yaw_rate,
                                  float task_period_s);

  // ========== Enable Checker ==========
  // Synthesize all conditions to determine whether left/right AES is enabled.
  void EnableChecker(bool main_tgt_valid, 
                     bool left_active, bool right_active,
                     bool drv_left, bool drv_right, 
                     bool lat_bias_left_denied, bool lat_bias_right_denied, 
                     bool left_lane_denied, bool right_lane_denied, 
                     bool left_inner_lane_denied, bool right_inner_lane_denied, 
                     bool left_lane_obj, bool right_lane_obj, 
                     bool left_lane_occ, bool right_lane_occ, 
                     bool collision_exist,
                     CutOutDirection cut_dir, float overlap,
                     bool long_move_valid, 
                     bool left_move_valid, bool right_move_valid, 
                     bool& left_enable, bool& right_enable, 
                     bool& left_inner_enable, bool& right_inner_enable, 
                     pnc::SafetyOutput* const safety);

  // ========== Desired Path Calculator ==========
  // Calculate desired lateral position, heading angle, lateral rate, and
  // curvature based on quintic polynomial coefficients and current time.
  void DesiredPathCalculator(const float poly[6], float active_time,
                             float transition_time, float vehicle_speed,
                             float& desired_lat_dist, float& desired_heading,
                             float& desired_lat_rate, float& desired_curvature);

  // ========== Host Curvature Calculator ==========
  // Fuse kinematic curvature and steering curvature, with rate limiting and
  // low-pass filtering.
  float HostCurvatureCalculator(const HostContext& host, 
                                bool left_enable, bool right_enable, 
                                bool left_inner_enable, bool right_inner_enable, 
                                float wheelbase, float steer_ratio, float task_period_s);

  float CalculateMotionCurvature(float speed, float yaw_rate);

  float CalculateSteerCurvature(float steer_angle, float wheelbase, float steer_ratio);
  
  float FuseCurvatures(float motion_curv, float steer_curv, float speed);

  void ApplyRateLimit(float& raw_curv, float task_period_s);

  // ========== AEB Deceleration Sufficiency Check ==========
  bool IsAEBDecelSufficient(const AES_ObjElement_T& main_target,
                            float host_speed_mps, float host_front_overhang_m,
                            float system_response_time, float min_decel_magnitude);

  // ========== AEB Avoidance Confirmer ==========
  // Confirm whether AEB can avoid collision over 3 consecutive frames
  // (currently unused, reserved).
  bool AEBCanAvoidConfirmer(float ego_distance, float aeb_distance,
                            float offset);

  // Adapter input: compute curvature, lane width, angle difference, slope, and
  // call target extraction.
  void AdaptorInput(HostContext& host, AES_Line_T& lanes,
                    ObjectContext& objects, AESStateMemory& state,
                    pnc::SafetyOutput* const safety, float task_period_s);

  // Enable evaluation: synthesize lane, target, driver, collision conditions to
  // determine enable status on left/right.
  void EnableEvaluation(const HostContext& host, const AES_Line_T& lanes,
                        ObjectContext& obj_ctx, AESStateMemory& state,
                        PlanningOutput& plan_out,
                        const std::shared_ptr<pnc::EmOccObstacles>& occ_obstacles,
                        pnc::SafetyOutput* const safety, float task_period_s);

  // Path planning: generate evasion paths for left and right directions, select
  // optimal direction, and save history.
  void PathPlanning(const HostContext& host, const AES_Line_T& lanes,
                    ObjectContext& obj_ctx, AESStateMemory& state,
                    const PlanningOutput& plan_in, PlanningOutput& plan_out,
                    AESStateMemory& state_out, pnc::SafetyOutput* const safety,
                    float task_period_s);

  // Internal state flow: update AES mode (Passive/Standby/Enable/Active) based
  // on enable, activation conditions.
  void InnerStateflow(bool inhibit_flg, bool disable_flg,
                      const PlanningOutput& plan, const ObjectContext& objects,
                      AESStateMemory& state,
                      pnc::SafetyOutput* const safety, float task_period_s);

  // Motion control: compute preview point from planned path, generate steering
  // wheel angle via PID, determine steering completion.
  void MotionControl(const HostContext& host, const AES_Line_T& lanes,
                     const PlanningOutput& plan, AESStateMemory& state,
                     pnc::SafetyOutput* const safety, float task_period_s,
                     AESOutput& output);

  // Brake and steering arbitration: decide final output between AEB braking and
  // AES steering.
  void BrakeSteerArbitration(AESStateMemory& state, const PlanningOutput& plan,
                             const ObjectContext& objects, const HostContext& host,
                             const pnc::SafetyOutput& lon_safety_output, float task_period_s,
                             AESOutput& output, pnc::SafetyOutput* const safety);

  SafetyConfig config_;
  ObjectsExtractor objects_extractor_;        // target extractor
  PIDSteerControl pid_controller_;            // steering controller
  MotionPlanner motion_planner_;              // motion planner
  MathUtils math_utils_;                      // math utilities
  RectCollisionDetector collision_detector_;  // collision detector

  bool pid_initialized_ = false;   // whether PID is initialized
  uint8_t prev_processed_id_ = 0;  // target ID processed in previous cycle
  AES_SceneType prev_processed_scene_ = AES_SceneType::kUnknown;  // scene type processed in previous cycle
  float sustain_time_ = 0.0f;  // duration the current target has been sustained
  bool left_big_ = false;  // flag that left-side target lateral deviation is too large (with hysteresis)
  bool right_big_ = false;  // flag that right-side target lateral deviation is too large
  float filtered_curv_ = 0.0f;  // filtered curvature
  float last_raw_curv_ = 0.0f;  // raw curvature from previous cycle
  int left_state_ = 0;          // current state of left turn state machine
  float left_timer_ = 0.0f;     // left turn state timer
  int right_state_ = 0;         // current state of right turn state machine
  float right_timer_ = 0.0f;    // right turn state timer
  uint8_t left_counter_ = 0;    // consecutive count for left cut-out
  uint8_t right_counter_ = 0;   // consecutive count for right cut-out
  uint8_t none_counter_ = 0;    // consecutive count for no cut-out
  CutOutDirection last_valid_ = CutOutDirection::kNone;  // last confirmed direction

  float stable_timer_memory = 0.0f;           // Stable state timer (s)
  float active_timer_memory = 0.0f;       // Activation state timer (s)

  // Mode and timing
  AES_Mode aes_inner_mode = AES_Mode::kPassive;  // Current AES mode

  ArbiState arbi_state = ArbiState::kInit;  // Current state of arbitration state machine

  float steering_return_value = 0.0f;  // Timer for steering return value
  float steering_return_value_orign = 0.0f;  // Original steering return value

  // Timer and flag to suppress re-activation after steering completion (to
  // resolve multi-instance shared static variable issue)
  float suppress_timer = 0.0f;  // Suppression timer (s)
  bool feature_active = false;  // Suppression active flag

  float init_ego_heading_ = 0.0f;     // 触发时记录的初始绝对航向角
  float ego_heading_diff_ = 0.0f;     // 当前与初始的差值

  float left_line_A0_n1 = 0.0f;    // 上一周期的左车道线A0
  float right_line_A0_n1 = 0.0f;   // 上一周期的右车道线A0
  bool active_line_change = false;  // 已换道标志位
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_ALGORITHM_H