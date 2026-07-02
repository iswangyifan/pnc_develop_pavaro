/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// eaes_algorithm.cpp
#include "eaes_algorithm.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "common/logger.h"
#include "common/safety_gflags.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

// Target persistence management: when the main target briefly disappears and
// the driver has steering intent, continue the target from the previous cycle
// to avoid control jitter.
// =================<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>=======================
void EaesAlgorithm::TargetSustainManager(bool tgt_high_conf_prev, bool drv_left_prev, bool drv_right_prev,
                                      uint8_t tgt_id, AES_SceneType tgt_scene, bool steer_complete,
                                      float task_period_s, float max_sustain_time, uint8_t& processed_id,
                                      AES_SceneType& processed_scene, bool& sustain_flag, bool& disappear) {
// =================<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>=======================
  bool tgt_is_high_conf = tgt_high_conf_prev;

  bool drv_str = drv_left_prev || drv_right_prev;

  // When conditions are met, directly use current target and clear sustain state
  if ((tgt_id != 0) || steer_complete || (!tgt_is_high_conf) ||
      (sustain_time_ > max_sustain_time)) {
    processed_id = tgt_id;
    processed_scene = tgt_scene;
    sustain_flag = false;
    sustain_time_ = 0.0f;
    disappear = false;
  } else if (tgt_is_high_conf && drv_str && disappear) {
    // High-confidence target disappeared and driver has steering intent,
    // continue previous cycle target
    processed_id = prev_processed_id_;
    processed_scene = prev_processed_scene_;
    sustain_flag = true;
    sustain_time_ += task_period_s;
  } else {
    // Default use previous cycle value
    processed_id = prev_processed_id_;
    processed_scene = prev_processed_scene_;
    sustain_flag = false;
  }

  prev_processed_id_ = processed_id;

  prev_processed_scene_ = processed_scene;
}

// Determine whether AES evasion is prohibited based on lane line type and color
// (dashed + white allowed, otherwise prohibited)
void EaesAlgorithm::LaneTypeEvaluator(
    AES_LineType left_type, AES_LineType right_type, AES_LineColor left_color,
    AES_LineColor right_color, AES_LineType next_left_type,
    AES_LineType next_right_type, AES_LineColor next_left_color,
    AES_LineColor next_right_color, float next_left_A0, float next_right_A0,
    bool& left_denied, bool& right_denied) {
  bool left_type_condition = !(left_type == AES_LineType::kUnknown &&
                               left_type == AES_LineType::kRoadEdge);
  bool left_color_condition = (left_color == AES_LineColor::kWhite);

  bool next_left_type_condition = !(next_left_type == AES_LineType::kUnknown);
  bool next_left_color_condition =
      !(next_left_color == AES_LineColor::kUnknown);
  bool next_left_dis_condition = (next_left_A0 >= 3.0f);

  left_denied = !(left_type_condition && left_color_condition &&
                  next_left_type_condition && next_left_color_condition &&
                  next_left_dis_condition);

  bool right_type_condition = !(right_type == AES_LineType::kUnknown &&
                                right_type == AES_LineType::kRoadEdge);
  bool right_color_condition = (right_color == AES_LineColor::kWhite);

  bool next_right_type_condition = !(next_right_type == AES_LineType::kUnknown);
  bool next_right_color_condition =
      !(next_right_color == AES_LineColor::kUnknown);
  bool next_right_dis_condition = (next_right_A0 <= -3.0f);

  right_denied = !(right_type_condition && right_color_condition &&
                   next_right_type_condition && next_right_color_condition &&
                   next_right_dis_condition);
}

// Evaluate target lateral bias, determine whether left/right turn is prohibited
void EaesAlgorithm::TargetLateralBiasEvaluator(
    float box_left_lat, float box_right_lat, 
    float Width, AES_TargetType type,
    AES_SceneType scene, float vel_y_abs, float host_width,
    float main_tgt_big_width, float lat_bias_offset, bool& left_big,
    bool& right_big, bool& left_denied, bool& right_denied) {
  float tgt_width = Width;
  float tgt_center_lat = (box_left_lat + box_right_lat) / 2.0f;

  // Update excessive deviation flag (with hysteresis)
  if (tgt_center_lat >= host_width * 0.05f)
    left_big_ = true;
  else if (tgt_center_lat <=
           std::max(host_width * 0.05f - lat_bias_offset, 0.0001f))
    left_big_ = false;

  if (tgt_center_lat <= -host_width * 0.05f)
    right_big_ = true;
  else if (tgt_center_lat >=
           std::min(-host_width * 0.05f + lat_bias_offset, -0.0001f))
    right_big_ = false;

  left_big = left_big_;
  right_big = right_big_;

  // Left turn prohibited conditions: target is wide and not crossing scene and
  // left deviation too large; or motorcycle/roadblock with lateral speed >0.15
  bool condition1_left = (tgt_width >= main_tgt_big_width &&
                          scene != AES_SceneType::kCross && left_big_);
  bool condition2_left = ((type == AES_TargetType::kMotorcycle ||
                           type == AES_TargetType::kRoadBlock) &&
                          (vel_y_abs > 0.15f));
  left_denied = condition1_left || condition2_left;

  // Right turn prohibited conditions similarly, lateral speed negative
  bool condition1_right = (tgt_width >= main_tgt_big_width &&
                           scene != AES_SceneType::kCross && right_big_);
  bool condition2_right = ((type == AES_TargetType::kMotorcycle ||
                            type == AES_TargetType::kRoadBlock) &&
                           (vel_y_abs < -0.15f));
  right_denied = condition1_right || condition2_right;
}

// Predict lateral overlap ratio (0~1) between ego and target at TTC moment,
// used to assess cut-in/cut-out risk
float EaesAlgorithm::TargetOverlapEvaluator(AES_TargetType type, float ttc,
                                            float vel_y_abs, float box_left_lat,
                                            float box_right_lat, float posn_y,
                                            float /*length*/, float angle,
                                            float host_width,
                                            float lat_move_threshold) {
  bool is_pedestrian = (type == AES_TargetType::kPedestrian);
  float target_center_y = posn_y + sinf(angle) * 0.5f;
  float target_ttc_box_left, target_ttc_box_right;

  if (is_pedestrian) {
    target_ttc_box_left = target_center_y + vel_y_abs * ttc;
    target_ttc_box_right = target_center_y + vel_y_abs * ttc;
  } else {
    target_ttc_box_left = box_left_lat + vel_y_abs * ttc;
    target_ttc_box_right = box_right_lat + vel_y_abs * ttc;
  }

  float overlap = 0.0f;
  if (vel_y_abs >= lat_move_threshold) {
    overlap = (target_ttc_box_left + 0.5f * host_width) / host_width;
  } else if (vel_y_abs <= -lat_move_threshold) {
    overlap = (-target_ttc_box_right + 0.5f * host_width) / host_width;
  } else {
    if (target_center_y >= 0)
      overlap = (-target_ttc_box_right + 0.5f * host_width) / host_width;
    else
      overlap = (target_ttc_box_left + 0.5f * host_width) / host_width;
  }

  return std::max(0.0f, std::min(overlap, 1.0f));
}

bool EaesAlgorithm::CheckLeftActive(float torque, float angle,
                                    const CalibrationParams& cal) {
  return (torque > cal.LeftDrvTorqHiThres && angle > cal.LeftStrAngHiThres);
}

bool EaesAlgorithm::CheckLeftRelease(float torque, float angle,
                                     const CalibrationParams& cal) {
  return (torque < cal.LeftDrvTorqLoThres || angle < cal.LeftStrAngLoThres);
}

bool EaesAlgorithm::CheckRightActive(float torque, float angle,
                                     const CalibrationParams& cal) {
  return (torque < cal.RightDrvTorqHiThres && angle < cal.RightStrAngHiThres);
}

bool EaesAlgorithm::CheckRightRelease(float torque, float angle,
                                      const CalibrationParams& cal) {
  return (torque > cal.RightDrvTorqLoThres || angle > cal.RightStrAngLoThres);
}
// Driver steering intent evaluation (state machine with delay hold)
void EaesAlgorithm::DriverSteerEvaluator(
    float hand_torque_nm, float steer_angle_deg, float task_period_s,
    const CalibrationParams& cal, bool& left_intent, bool& right_intent) {
  bool left_active = CheckLeftActive(hand_torque_nm, steer_angle_deg, cal);
  bool left_release = CheckLeftRelease(hand_torque_nm, steer_angle_deg, cal);

  switch (left_state_) {
    case 0:
      left_intent = false;
      left_timer_ = 0.0f;
      if (left_active) left_state_ = 1;
      break;
    case 1:
      left_intent = false;
      left_timer_ += task_period_s;
      if (left_release && left_timer_ < cal.DrvTqSatisfy_maintain)
        left_state_ = 0;
      else if (left_active && left_timer_ >= cal.DrvTqSatisfy_maintain) {
        left_state_ = 2;
        left_timer_ = 0.0f;
      }
      break;
    case 2:
      left_intent = true;
      if (left_release) {
        left_state_ = 3;
        left_timer_ = 0.0f;
      }
      break;
    case 3:
      left_intent = true;
      left_timer_ += task_period_s;
      if (left_active && left_timer_ < cal.DrvTqNotSatisfy_maintain)
        left_state_ = 2;
      else if (left_release && left_timer_ >= cal.DrvTqNotSatisfy_maintain) {
        left_state_ = 0;
        left_timer_ = 0.0f;
      }
      break;
    default:
      left_state_ = 0;
      left_timer_ = 0.0f;
      break;
  }

  bool right_active = CheckRightActive(hand_torque_nm, steer_angle_deg, cal);
  bool right_release = CheckRightRelease(hand_torque_nm, steer_angle_deg, cal);

  switch (right_state_) {
    case 0:
      right_intent = false;
      right_timer_ = 0.0f;
      if (right_active) right_state_ = 1;
      break;
    case 1:
      right_intent = false;
      right_timer_ += task_period_s;
      if (right_release && right_timer_ < cal.DrvTqSatisfy_maintain)
        right_state_ = 0;
      else if (right_active && right_timer_ >= cal.DrvTqSatisfy_maintain) {
        right_state_ = 2;
        right_timer_ = 0.0f;
      }
      break;
    case 2:
      right_intent = true;
      if (right_release) {
        right_state_ = 3;
        right_timer_ = 0.0f;
      }
      break;
    case 3:
      right_intent = true;
      right_timer_ += task_period_s;
      if (right_active && right_timer_ < cal.DrvTqNotSatisfy_maintain)
        right_state_ = 2;
      else if (right_release && right_timer_ >= cal.DrvTqNotSatisfy_maintain) {
        right_state_ = 0;
        right_timer_ = 0.0f;
      }
      break;
    default:
      right_state_ = 0;
      right_timer_ = 0.0f;
      break;
  }
}

// Simulate ego and target motion at discrete time points, check rectangle
// overlap (SAT separating axis theorem)
bool EaesAlgorithm::CollisionEvaluator(float host_speed_mps,
                                       float host_yaw_rate, float host_width,
                                       float host_length, float host_d,
                                       const AES_ObjElement_T& target,
                                       const CalibrationParams& cal,
                                       float task_period_s) {
  if (FLAGS_longitudinal_distance_buffer_for_test >= 5){
    return true;
  }
  const uint8_t num_points =
      static_cast<uint8_t>(std::max(1.0f, ceilf(cal.time_to_eval / task_period_s)));

  // ================= 1. 目标当前角点在初始主车体坐标系下的坐标 =================
  // 初始时刻，主车参考点位于世界原点(0,0)，航向角为0°
  // 主车体坐标系：X向前，Y向左（与Box的LongDist/LatDist定义一致）
  float obj_lb0_x = target.Box_LeftBottom_LongDist;
  float obj_lb0_y = target.Box_LeftBottom_LatDist;
  float obj_rt0_x = target.Box_RightTop_LongDist;
  float obj_rt0_y = target.Box_RightTop_LatDist;

  for (uint8_t j = 1; j <= num_points; ++j) {
    float dt = task_period_s * j;
    float host_yaw = (fabsf(host_speed_mps) > 0.5f) ? host_yaw_rate * dt : 0.0f;

    // ================= 2. 主车未来世界位姿 =================
    float host_x, host_y;
    if (fabsf(host_yaw_rate) > 0.0001f) {
      host_x = host_speed_mps / host_yaw_rate * sinf(host_yaw);
      host_y = host_speed_mps / host_yaw_rate * (1.0f - cosf(host_yaw));
    } else {
      host_x = host_speed_mps * dt;
      host_y = 0.5f * host_yaw_rate * host_speed_mps * dt * dt;
    }

    float cos_yaw = cosf(host_yaw), sin_yaw = sinf(host_yaw);
    // 主车矩形角点（世界坐标）
    float host_fl_x = host_x + host_d * cos_yaw - 0.5f * host_width * sin_yaw;
    float host_fl_y = host_y + host_d * sin_yaw + 0.5f * host_width * cos_yaw;
    float host_fr_x = host_x + host_d * cos_yaw + 0.5f * host_width * sin_yaw;
    float host_fr_y = host_y + host_d * sin_yaw - 0.5f * host_width * cos_yaw;
    float host_rl_x = host_fl_x - host_length * cos_yaw;
    float host_rl_y = host_fl_y - host_length * sin_yaw;
    float host_rr_x = host_fr_x - host_length * cos_yaw;
    float host_rr_y = host_fr_y - host_length * sin_yaw;

    float host_rect[8] = {host_fl_x, host_fl_y, host_fr_x, host_fr_y,
                          host_rl_x, host_rl_y, host_rr_x, host_rr_y};

    // ================= 3. 目标未来世界位移 =================
    float target_dx = 0.0f, target_dy = 0.0f;
    if (target.MotionState == AES_MotionState::kMoving) {
      target_dx = target.VelX_Abs_mps * dt +
                  0.5f * target.AccelX_Abs_mps2 * dt * dt;
      target_dy = target.VelY_Abs_mps * dt +
                  0.5f * target.AccelY_Abs_mps2 * dt * dt;
    }

    // ================= 4. 目标未来角点世界坐标 =================
    float obj_lb_x = obj_lb0_x + target_dx;
    float obj_lb_y = obj_lb0_y + target_dy;
    float obj_rt_x = obj_rt0_x + target_dx;
    float obj_rt_y = obj_rt0_y + target_dy;

    // 构建目标的轴对齐包围盒（AABB，保守近似，与原始逻辑一致）
    float xmin = std::min(obj_lb_x, obj_rt_x);
    float xmax = std::max(obj_lb_x, obj_rt_x);
    float ymin = std::min(obj_lb_y, obj_rt_y);
    float ymax = std::max(obj_lb_y, obj_rt_y);
    float target_rect[8] = {xmin, ymax, xmax, ymax, xmin, ymin, xmax, ymin};

    ADEBUG << "eAES CollisionEvaluator: dt=" << dt
           << " , host_fl=(" << host_fl_x << "," << host_fl_y << ")"
           << " , fr=(" << host_fr_x << "," << host_fr_y << ")"
           << " , rl=(" << host_rl_x << "," << host_rl_y << ")"
           << " , rr=(" << host_rr_x << "," << host_rr_y << ")";
    ADEBUG << "eAES CollisionEvaluator: target_dx=" << target_dx
           << " , target_dy=" << target_dy
           << " , target_rect= xmin=" << xmin << " ymax=" << ymax
           << " xmax=" << xmax << " ymin=" << ymin;

    // ================= 5. 碰撞检测 =================
    if (collision_detector_.IsRectOverlap(host_rect, target_rect)) {
      return true;
    }
  }
  return false;
}

// Determine whether the target is leaving the ego lane (cut-out), valid after 2
// consecutive frames confirmation
CutOutDirection EaesAlgorithm::CutOutEvaluator(const AES_ObjElement_T& target,
                                               float host_speed_mps,
                                               float host_yaw_rate,
                                               float task_period_s) {
  (void)host_speed_mps;
  (void)host_yaw_rate;
  (void)task_period_s;

  CutOutDirection direction = CutOutDirection::kNone;

  if (target.ID == 0 || target.Type == AES_TargetType::kUnknown)
    return direction;

  float lon_dist = target.PosnX;
  if (lon_dist < 0.5f || lon_dist > 80.0f) return direction;

  float lat_vel_abs = target.VelY_Abs_mps;
  if (fabsf(lat_vel_abs) < 0.5f) return direction;

  float rel_vel_lon = target.VelX_Rel_mps;
  if (rel_vel_lon > 2.0f) return direction;

  float lat_pos = target.PosnY;
  if (lat_pos > 0.0f && lat_vel_abs > 0.5f) {
    float heading = math_utils_.NormalizeAngle(target.Angle);
    if (fabsf(heading) < M_PI_F / 6.0f) direction = CutOutDirection::kLeft;
  } else if (lat_pos < 0.0f && lat_vel_abs < -0.5f) {
    float heading = math_utils_.NormalizeAngle(target.Angle);
    if (fabsf(heading) < M_PI_F / 6.0f) direction = CutOutDirection::kRight;
  }

  if (direction == CutOutDirection::kLeft) {
    left_counter_++;
    right_counter_ = 0;
    none_counter_ = 0;
    if (left_counter_ < 2) direction = CutOutDirection::kNone;
  } else if (direction == CutOutDirection::kRight) {
    right_counter_++;
    left_counter_ = 0;
    none_counter_ = 0;
    if (right_counter_ < 2) direction = CutOutDirection::kNone;
  } else {
    none_counter_++;
    if (none_counter_ >= 2) {
      left_counter_ = 0;
      right_counter_ = 0;
    } else
      direction = last_valid_;
  }

  if (direction != CutOutDirection::kNone) last_valid_ = direction;
  return direction;
}

// Check whether the target is a valid Target Of Interest (TOI) and distinguish
// high confidence
void EaesAlgorithm::TOIEvaluator(const AES_ObjElement_T& target, float overlap,
                                 const AES_LineElement_T& left_lane,
                                 const CalibrationParams& cal, bool& is_conf,
                                 bool& is_high_conf) {
  is_conf = true;
  is_high_conf = true;

  if (target.ID == 0 || target.Type == AES_TargetType::kUnknown) return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 1";

  float long_dist = target.PosnX;
  if (long_dist < cal.TOI_min_long_dist || long_dist > cal.TOI_max_long_dist)
    return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 2";

  if (target.TTC < cal.TOI_min_ttc || target.TTC > cal.TOI_max_ttc) return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 3";

  AES_SceneType scene = target.SceneType;
  if (scene == AES_SceneType::kCutInOut || scene == AES_SceneType::kUnknown)
    return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 4";

  if (fabsf(target.VelX_Rel_mps) > cal.TOI_max_rel_vel_mps) return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 5";

  if (fabsf(target.VelX_Abs_mps) > cal.TOI_max_abs_vel_mps) return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 6";

  if (fabsf(target.AccelX_Abs_mps2) > cal.TOI_max_abs_accel_mps2) return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 7";

  if (fabsf(target.VelY_Abs_mps) > cal.TOI_max_abs_lat_vel_mps) return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 8";

  if (overlap < cal.TOI_min_overlap || overlap > cal.TOI_max_overlap) return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 9";

  if (fabsf(math_utils_.NormalizeAngle(target.Angle)) >
      cal.TOI_max_heading_angle_rad)
    return;
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 10";

  if (scene == AES_SceneType::kOncoming) {
    if (target.Type != AES_TargetType::kCar) return;
    if (left_lane.Valid && target.PosnY <= left_lane.A0) return;
  } else if (scene == AES_SceneType::kCross) {
    AES_TargetType t = target.Type;
    if (!(t == AES_TargetType::kMotorcycle || t == AES_TargetType::kTricycle ||
          t == AES_TargetType::kBicycle || t == AES_TargetType::kPedestrian))
      return;
  }
  // ADEBUG << "eAES EnableEval:TOIEvaluator: 11";

  is_conf = true;
  // Stationary or same-direction scenes are marked as high confidence
  if (scene == AES_SceneType::kStationary ||
      scene == AES_SceneType::kSameDirection)
    is_high_conf = true;
}

// Determine whether the target is a valid longitudinal movement type
bool EaesAlgorithm::IsLongMoveValid(const AES_ObjElement_T& target,
                                    float overlap, float rel_vel_threshold,
                                    float ttc_min, float ttc_max) {
  (void)overlap;
  if (FLAGS_longitudinal_distance_buffer_for_test >= 5){
    return true;
  }
  if (target.ID == 0 || target.Type == AES_TargetType::kUnknown) return false;
  if (fabsf(target.VelX_Rel_mps) < rel_vel_threshold)
    return false;  // 相对速度太小
  if (target.TTC < ttc_min || target.TTC > ttc_max) return false;
  return true;
}

// Determine whether the target is a valid left lateral movement (cut-in from
// left)
bool EaesAlgorithm::IsLeftMoveValid(const AES_ObjElement_T& target,
                                    float overlap, float lat_vel_threshold,
                                    float overlap_threshold) {
  if (target.ID == 0 || target.Type == AES_TargetType::kUnknown) return false;
  bool moving_left = (target.VelY_Abs_mps > lat_vel_threshold);
  bool overlap_ok = (overlap < overlap_threshold);
  return moving_left && overlap_ok;
}

// Determine whether the target is a valid right lateral movement (cut-in from
// right)
bool EaesAlgorithm::IsRightMoveValid(const AES_ObjElement_T& target,
                                     float overlap, float lat_vel_threshold,
                                     float overlap_threshold) {
  if (target.ID == 0 || target.Type == AES_TargetType::kUnknown) return false;
  bool moving_right = (target.VelY_Abs_mps < -lat_vel_threshold);
  bool overlap_ok = (overlap < overlap_threshold);
  return moving_right && overlap_ok;
}

// Synthesize all conditions to determine whether left/right AES is enabled
void EaesAlgorithm::EnableChecker(
    bool main_tgt_valid, bool left_active, bool right_active, bool drv_left,
    bool drv_right, bool lat_bias_left_denied, bool lat_bias_right_denied,
    bool left_lane_denied, bool right_lane_denied, bool left_lane_occ,
    bool right_lane_occ, bool collision_exist, CutOutDirection cut_dir,
    float overlap, bool long_move_valid, bool left_move_valid,
    bool right_move_valid, bool& left_enable, bool& right_enable,
    pnc::SafetyOutput* const safety) {
  (void)overlap;

  bool left_cond1 = main_tgt_valid || left_active;
  bool left_cond2 = collision_exist || left_active;
  bool left_cond3 = (!drv_right) || left_active;
  bool left_cond4 = !left_lane_occ;
  bool left_cond5 = !left_lane_denied;
  bool left_partA = (!lat_bias_left_denied) &&
                    (cut_dir != CutOutDirection::kLeft) && long_move_valid;
  bool left_cond6 = left_partA || left_move_valid;
  left_enable = left_cond1 && left_cond2 && left_cond3 && left_cond4 &&
                left_cond5 && left_cond6;
  uint8_t left_cond_bits = 0;
  if (left_cond1) left_cond_bits |= (1 << 0);
  if (left_cond2) left_cond_bits |= (1 << 1);
  if (left_cond3) left_cond_bits |= (1 << 2);
  if (left_cond4) left_cond_bits |= (1 << 3);
  if (left_cond5) left_cond_bits |= (1 << 4);
  if (left_cond6) left_cond_bits |= (1 << 5);

  bool right_cond1 = main_tgt_valid || right_active;
  bool right_cond2 = collision_exist || right_active;
  bool right_cond3 = (!drv_left) || right_active;
  bool right_cond4 = !right_lane_occ;
  bool right_cond5 = !right_lane_denied;
  bool right_partA = (!lat_bias_right_denied) &&
                     (cut_dir != CutOutDirection::kRight) && long_move_valid;
  bool right_cond6 = right_partA || right_move_valid;
  right_enable = right_cond1 && right_cond2 && right_cond3 && right_cond4 &&
                 right_cond5 && right_cond6;
  uint8_t right_cond_bits = 0;
  if (right_cond1) right_cond_bits |= (1 << 0);
  if (right_cond2) right_cond_bits |= (1 << 1);
  if (right_cond3) right_cond_bits |= (1 << 2);
  if (right_cond4) right_cond_bits |= (1 << 3);
  if (right_cond5) right_cond_bits |= (1 << 4);
  if (right_cond6) right_cond_bits |= (1 << 5);
  AINFO << "eAES EnableEval: left_cond_bits=" << left_cond_bits
        << ", right_cond_bits=" << right_cond_bits;
  auto debug = safety->mutable_safety_control_debug();
  debug->set_aes_left_cond_bits(left_cond_bits);
  debug->set_aes_right_cond_bits(right_cond_bits);
}

// Calculate curvature based on kinematics: yaw rate / vehicle speed
float EaesAlgorithm::CalculateMotionCurvature(float speed, float yaw_rate) {
  if (speed > 0.5f && fabsf(yaw_rate) > 0.01f) return yaw_rate / speed;
  return 0.0f;
}

// Calculate curvature based on steering angle: tan(front wheel angle) /
// wheelbase
float EaesAlgorithm::CalculateSteerCurvature(float steer_angle, float wheelbase,
                                             float steer_ratio) {
  float front_wheel_angle = steer_angle * DEG_TO_RAD_F / steer_ratio;
  if (fabsf(front_wheel_angle) > 1e-4f)
    return tanf(front_wheel_angle) / wheelbase;
  return 0.0f;
}

// Fuse kinematic curvature and steering curvature with speed-dependent
// weighting
float EaesAlgorithm::FuseCurvatures(float motion_curv, float steer_curv,
                                    float speed) {
  const float SPEED_LOW = 2.0f, SPEED_HIGH = 5.0f;
  float weight_motion = 0.0f;
  if (speed <= SPEED_LOW)
    weight_motion = 0.0f;
  else if (speed >= SPEED_HIGH)
    weight_motion = 1.0f;
  else
    weight_motion = (speed - SPEED_LOW) / (SPEED_HIGH - SPEED_LOW);

  float raw_curv =
      (1.0f - weight_motion) * steer_curv + weight_motion * motion_curv;

  if (speed > 2.0f && motion_curv * steer_curv < -0.001f &&
      fabsf(motion_curv) > 0.01f)
    raw_curv = motion_curv;

  return raw_curv;
}

// Curvature change rate limiting: limit curvature change per second to avoid
// control jitter
void EaesAlgorithm::ApplyRateLimit(float& raw_curv, float task_period_s) {
  const float MAX_CURV = 0.125f;
  const float MAX_RATE = 0.2f;

  raw_curv = std::max(-MAX_CURV, std::min(raw_curv, MAX_CURV));

  float delta_curv = raw_curv - last_raw_curv_;
  float max_delta = MAX_RATE * task_period_s;
  if (delta_curv > max_delta) raw_curv = last_raw_curv_ + max_delta;
  if (delta_curv < -max_delta) raw_curv = last_raw_curv_ - max_delta;
  last_raw_curv_ = raw_curv;
}

// calculate filtered ego curvature
float EaesAlgorithm::HostCurvatureCalculator(const HostContext& host,
                                             bool left_enable,
                                             bool right_enable, float wheelbase,
                                             float steer_ratio,
                                             float task_period_s) {
  if (wheelbase <= 0.1f) wheelbase = 3.8f;
  if (steer_ratio <= 0.1f) steer_ratio = 18.0f;

  float motion_curv =
      CalculateMotionCurvature(host.speed_mps, host.yaw_rate_rps);
  float steer_curv = EaesAlgorithm::CalculateSteerCurvature(
      host.steer_angle_deg, wheelbase, steer_ratio);
  float raw_curv =
      EaesAlgorithm::FuseCurvatures(motion_curv, steer_curv, host.speed_mps);

  ApplyRateLimit(raw_curv, task_period_s);

  float alpha = 0.15f;
  if (left_enable || right_enable) alpha = 0.4f;
  if (host.speed_mps < 3.0f) alpha = 0.1f;
  math_utils_.LowPassFilter(raw_curv, filtered_curv_, alpha, task_period_s);

  return filtered_curv_;
}

// Confirm exit condition over 1 consecutive frames
bool EaesAlgorithm::AEBCanAvoidConfirmer(float ego_distance, float aeb_distance,
                                         float offset) {
  if (aeb_distance == 0.0f) return true;
  bool raw = (aeb_distance > 0.0f) && (ego_distance + offset > aeb_distance);
  return raw;
}
// Calculate desired lateral position, heading angle, lateral rate, curvature
// based on quintic polynomial coefficients and time
void EaesAlgorithm::DesiredPathCalculator(
    const float poly[6], float active_time, float transition_time,
    float vehicle_speed, float& desired_lat_dist, float& desired_heading,
    float& desired_lat_rate, float& desired_curvature) {
  float T = (active_time < transition_time) ? active_time : transition_time;
  if (T < 0.0f) T = 0.0f;

  float a0 = poly[0], a1 = poly[1], a2 = poly[2], a3 = poly[3], a4 = poly[4], a5 = poly[5];
  AINFO << "eAES DesiredPathCalculator: a0=" << a0
                                  << ", a1=" << a1
                                  << ", a2=" << a2
                                  << ", a3=" << a3
                                  << ", a4=" << a4
                                  << ", a5=" << a5;

  desired_lat_dist = ((((a5 * T + a4) * T + a3) * T + a2) * T + a1) * T + a0;

  desired_lat_rate = (((5.0f * a5 * T + 4.0f * a4) * T + 3.0f * a3) * T + 2.0f * a2) * T + a1;

  if (vehicle_speed > 0.5f)
    desired_heading = desired_lat_rate / vehicle_speed;
  else
    desired_heading = 0.0f;

  float ddy = ((20.0f * a5 * T + 12.0f * a4) * T + 6.0f * a3) * T + 2.0f * a2;
  float v2 = vehicle_speed * vehicle_speed;
  if (v2 > 0.01f)
    desired_curvature = ddy / v2;
  else
    desired_curvature = 0.0f;
}

void EaesAlgorithm::Init(const CalibrationParams& cal) {
  if (!pid_initialized_) {
    pid_controller_.SetParams(cal);
    pid_controller_.Reset();
    pid_initialized_ = true;
  }
}

void EaesAlgorithm::AdaptorInput(HostContext& host, AES_Line_T& lanes,
                                 ObjectContext& objects, AESStateMemory& state,
                                 pnc::SafetyOutput* const safety,
                                 float task_period_s) {
  (void)lanes;
  (void)state;
  (void)safety;

  // Target extraction (filter, track from fused targets, determine main target)
  objects_extractor_.Extract(objects.fusion, host, calibration_, objects,
                             objects.main_target, task_period_s);

  ADEBUG << "eAES tracked[0]: " << "valid="
         << (objects.tracked[0].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects.tracked[0].ID)
         << ", type=" << static_cast<int>(objects.tracked[0].Type)
         << ", scene=" << static_cast<int>(objects.tracked[0].SceneType)
         << ", motion=" << static_cast<int>(objects.tracked[0].MotionState)
         << ", width=" << objects.tracked[0].Width
         << ", length=" << objects.tracked[0].Length
         << ", angle=" << objects.tracked[0].Angle
         << ", pos_x=" << objects.tracked[0].PosnX
         << ", pos_y=" << objects.tracked[0].PosnY
         << ", box_LB_x=" << objects.tracked[0].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects.tracked[0].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects.tracked[0].Box_RightTop_LongDist
         << ", box_RT_y=" << objects.tracked[0].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects.tracked[0].VelX_Abs_mps
         << ", vel_abs_y=" << objects.tracked[0].VelY_Abs_mps
         << ", acc_abs_x=" << objects.tracked[0].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects.tracked[0].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects.tracked[0].VelX_Rel_mps
         << ", vel_rel_y=" << objects.tracked[0].VelY_Rel_mps
         << ", acc_rel_x=" << objects.tracked[0].AccelX_Rel_mps2;
  ADEBUG << "eAES tracked[1]: " << "valid="
         << (objects.tracked[1].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects.tracked[1].ID)
         << ", type=" << static_cast<int>(objects.tracked[1].Type)
         << ", scene=" << static_cast<int>(objects.tracked[1].SceneType)
         << ", motion=" << static_cast<int>(objects.tracked[1].MotionState)
         << ", width=" << objects.tracked[1].Width
         << ", length=" << objects.tracked[1].Length
         << ", angle=" << objects.tracked[1].Angle
         << ", pos_x=" << objects.tracked[1].PosnX
         << ", pos_y=" << objects.tracked[1].PosnY
         << ", box_LB_x=" << objects.tracked[1].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects.tracked[1].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects.tracked[1].Box_RightTop_LongDist
         << ", box_RT_y=" << objects.tracked[1].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects.tracked[1].VelX_Abs_mps
         << ", vel_abs_y=" << objects.tracked[1].VelY_Abs_mps
         << ", acc_abs_x=" << objects.tracked[1].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects.tracked[1].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects.tracked[1].VelX_Rel_mps
         << ", vel_rel_y=" << objects.tracked[1].VelY_Rel_mps
         << ", acc_rel_x=" << objects.tracked[1].AccelX_Rel_mps2;
  auto debug = safety->mutable_safety_control_debug();
  debug->set_aes_main_tar_id(objects.main_target.ID);
  debug->set_aes_main_tar_type(static_cast<uint8_t>(objects.main_target.Type));
  debug->set_aes_main_tar_scenetype(
      static_cast<uint8_t>(objects.main_target.SceneType));
  debug->set_aes_main_tar_ttc(objects.main_target.TTC);
  debug->set_aes_main_tar_posnx(objects.main_target.PosnX);
  debug->set_aes_main_tar_posny(objects.main_target.PosnY);
}

// Enable evaluation: synthesize lane, target, driver, collision conditions to
// determine enable status on left/right
void EaesAlgorithm::EnableEvaluation(
    const HostContext& host, const AES_Line_T& lanes, ObjectContext& obj_ctx,
    AESStateMemory& state, PlanningOutput& plan_out, AESOutput& output,
    pnc::SafetyOutput* const safety, float task_period_s) {
  (void)output;

  bool left_lane_denied = false, right_lane_denied = false;
  EaesAlgorithm::LaneTypeEvaluator(
      lanes.left.Type, lanes.right.Type, lanes.left.Color, lanes.right.Color,
      lanes.next_left.Type, lanes.next_right.Type, lanes.next_left.Color,
      lanes.next_right.Color, lanes.next_left.A0, lanes.next_right.A0,
      left_lane_denied, right_lane_denied);
  ADEBUG << "eAES EnableEval: left_lane_denied=" << left_lane_denied
         << ", right_lane_denied=" << right_lane_denied;

  bool obj_left_big = false, obj_right_big = false;
  bool left_str_denied = false, right_str_denied = false;
  EaesAlgorithm::TargetLateralBiasEvaluator(
      obj_ctx.main_target.Box_LeftBottom_LatDist, obj_ctx.main_target.Box_RightTop_LatDist, 
      obj_ctx.main_target.Width, obj_ctx.main_target.Type,
      obj_ctx.main_target.SceneType, obj_ctx.main_target.VelY_Abs_mps,
      host.width_m, calibration_.MainTgtBigWidth, calibration_.LatBiasOffset,
      obj_left_big, obj_right_big, left_str_denied, right_str_denied);
  ADEBUG << "eAES EnableEval: obj_left_big=" << obj_left_big
         << ", obj_right_big=" << obj_right_big
         << ", left_str_denied=" << left_str_denied
         << ", right_str_denied=" << right_str_denied;

  float overlap = EaesAlgorithm::TargetOverlapEvaluator(
      obj_ctx.main_target.Type, obj_ctx.main_target.TTC,
      obj_ctx.main_target.VelY_Abs_mps,
      obj_ctx.main_target.Box_LeftBottom_LatDist,
      obj_ctx.main_target.Box_RightTop_LatDist, obj_ctx.main_target.PosnY,
      obj_ctx.main_target.Length, obj_ctx.main_target.Angle, host.width_m,
      calibration_.TgtLatMove_SpdThred);
  ADEBUG << "eAES EnableEval: target_overlap=" << overlap;

  bool drv_left = false, drv_right = false;
  EaesAlgorithm::DriverSteerEvaluator(host.hand_torque_nm, host.steer_angle_deg,
                                      task_period_s, calibration_, drv_left,
                                      drv_right);
  ADEBUG << "eAES EnableEval: drv_left=" << drv_left
         << ", drv_right=" << drv_right;

  bool collision_exist = EaesAlgorithm::CollisionEvaluator(
      host.speed_mps, host.yaw_rate_rps, host.width_m, host.length_m,
      host.front_overhang_m, obj_ctx.main_target, calibration_, task_period_s);
  ADEBUG << "eAES EnableEval: collision_exist=" << collision_exist;

  CutOutDirection cut_dir = EaesAlgorithm::CutOutEvaluator(
      obj_ctx.main_target, host.speed_mps, host.yaw_rate_rps, task_period_s);
  ADEBUG << "eAES EnableEval: cut_out_direction=" << static_cast<int>(cut_dir);

  bool tgt_conf = false, tgt_high_conf = false;
  EaesAlgorithm::TOIEvaluator(obj_ctx.main_target, overlap, lanes.left,
                              calibration_, tgt_conf, tgt_high_conf);
  ADEBUG << "eAES EnableEval: tgt_conf=" << tgt_conf
         << ", tgt_high_conf=" << tgt_high_conf;

  bool long_move_valid =
      EaesAlgorithm::IsLongMoveValid(obj_ctx.main_target, overlap, calibration_.log_vel_threshold);
  bool left_move_valid =
      EaesAlgorithm::IsLeftMoveValid(obj_ctx.main_target, overlap);
  bool right_move_valid =
      EaesAlgorithm::IsRightMoveValid(obj_ctx.main_target, overlap);
  ADEBUG << "eAES EnableEval: long_move_valid=" << long_move_valid
         << ", left_move_valid=" << left_move_valid
         << ", right_move_valid=" << right_move_valid;

  bool left_occ = false, right_occ = false;
  objects_extractor_.CheckNeighborLane(obj_ctx.main_target.ID, host, obj_ctx,
                                       calibration_, left_occ, right_occ);
  ADEBUG << "eAES EnableEval: left_lane_occ=" << left_occ
         << ", right_lane_occ=" << right_occ;

  bool left_enable = false, right_enable = false;
  EaesAlgorithm::EnableChecker(
      tgt_conf, state.left_steer_active_n_1 && state.bsa_steering_active_n_1,
      state.right_steer_active_n_1 && state.bsa_steering_active_n_1, drv_left,
      drv_right, left_str_denied, right_str_denied, left_lane_denied,
      right_lane_denied, left_occ, right_occ, collision_exist, cut_dir, overlap,
      long_move_valid, left_move_valid, right_move_valid, left_enable,
      right_enable, safety);

  plan_out.left_enable = left_enable;
  plan_out.right_enable = right_enable;

  state.tgt_is_high_conf_n_1 = tgt_high_conf;
  state.drv_left_str_n_1 = drv_left;
  state.drv_right_str_n_1 = drv_right;

  AINFO << "eAES EnableEval: left_enable=" << left_enable
        << ", right_enable=" << right_enable;

  auto debug = safety->mutable_safety_control_debug();
  debug->set_aes_main_tar_overlap(overlap);
}

// Path planning: call motion planner for left and right directions, select
// optimal path, and save history
void EaesAlgorithm::PathPlanning(
    const HostContext& host, const AES_Line_T& lanes, ObjectContext& obj_ctx,
    AESStateMemory& state, const PlanningOutput& plan_in,
    PlanningOutput& plan_out, AESStateMemory& state_out,
    pnc::SafetyOutput* const safety, float task_period_s) {
  auto debug = safety->mutable_safety_control_debug();

  float host_curv = EaesAlgorithm::HostCurvatureCalculator(
      host, plan_in.left_enable, plan_in.right_enable, host.wheelbase_m, 18.0f,
      task_period_s);
  ADEBUG << "eAES PathPlanning: host_curv_rad=" << host_curv;

  plan_out.host_curv_rad = host_curv;
  state.filtered_curvature = host_curv;

  struct LaneMarker {
    float a0, a1, a2, a3;
    bool valid;
  };
  LaneMarker left_marker = {lanes.left.A0, lanes.left.A1, lanes.left.A2,
                            lanes.left.A3, lanes.left.Valid};
  LaneMarker right_marker = {lanes.right.A0, lanes.right.A1, lanes.right.A2,
                             lanes.right.A3, lanes.right.Valid};

  const float k_latdist_safebuffer_to_edge = 0.3f;
  const float k_latdist_safebuffer_to_line = 0.15f;
  float latdistlimit_left = left_marker.a0 - 0.5f * host.width_m - k_latdist_safebuffer_to_line;
  if (lanes.next_left.Valid) {
    float limit_next = lanes.next_left.A0 - 0.5f * host.width_m - k_latdist_safebuffer_to_line;
    if (limit_next > latdistlimit_left) latdistlimit_left = limit_next;
  }
  if (lanes.left_edge.Valid) {
    float limit_edge = lanes.left_edge.A0 - 0.5f * host.width_m - k_latdist_safebuffer_to_edge;
    if (limit_edge > k_latdist_safebuffer_to_line &&
        limit_edge < latdistlimit_left)
      latdistlimit_left = limit_edge;
  }
  AINFO << "eAES PathPlanning: latdistlimit_left=" << latdistlimit_left;

  float latdistlimit_right =right_marker.a0 + 0.5f * host.width_m + k_latdist_safebuffer_to_line;
  if (lanes.next_right.Valid) {
    float limit_next = lanes.next_right.A0 + 0.5f * host.width_m + k_latdist_safebuffer_to_line;
    if (limit_next < latdistlimit_right) latdistlimit_right = limit_next;
  }
  if (lanes.right_edge.Valid) {
    float limit_edge = lanes.right_edge.A0 + 0.5f * host.width_m + k_latdist_safebuffer_to_edge;
    if (limit_edge < -k_latdist_safebuffer_to_line &&
        limit_edge > latdistlimit_right)
      latdistlimit_right = limit_edge;
  }
  AINFO << "eAES PathPlanning: latdistlimit_right=" << latdistlimit_right;

  bool steering_active = state.bsa_steering_active_n_1;
  if (steering_active) {
    plan_out.left_can_avoid = state.pp_left_can_avoid_n_1;
    plan_out.right_can_avoid = state.pp_right_can_avoid_n_1;
    memcpy(plan_out.link_poly, state.link_poly_n_1, sizeof(plan_out.link_poly));
    plan_out.chosen_direction = state.path_direction_n_1;
    plan_out.transition_time_s = state.transition_time_n_1;
    plan_out.end_state_lat_offset_m = state.end_state_lat_offset_n_1;
    plan_out.base_ttc_s = state.base_ttc_n_1;
    ADEBUG << "eAES PathPlanning: steering active, maintaining previous path, "
              "direction="
           << plan_out.chosen_direction
           << ", end_lat=" << plan_out.end_state_lat_offset_m
           << ", T=" << plan_out.transition_time_s
           << ", TTC_base=" << plan_out.base_ttc_s;
  } else {
    AES_ObjElement_T main_target = obj_ctx.main_target;

    float left_poly[6] = {0};
    bool left_nc = false;
    float left_T = 0.0f, left_end = 0.0f, left_ttc = 0.0f;
    motion_planner_.Plan(lanes.left, latdistlimit_left, calibration_,
                         host.speed_mps, host_curv, host.length_m, host.width_m,
                         host.front_overhang_m, main_target, 1, obj_ctx.tracked,
                         MAX_OBJ_NUM, nullptr, 0, task_period_s, left_poly,
                         left_nc, left_T, left_end, left_ttc);
    ADEBUG << "eAES PathPlanning: leftplanning=" << left_nc;
    ADEBUG << "eAES PathPlanning: left_T=" << left_T;
    ADEBUG << "eAES PathPlanning: left_end=" << left_end;
    ADEBUG << "eAES PathPlanning: left_ttc=" << left_ttc;

    float right_poly[6] = {0};
    bool right_nc = false;
    float right_T = 0.0f, right_end = 0.0f, right_ttc = 0.0f;
    motion_planner_.Plan(lanes.right, latdistlimit_right, calibration_,
                         host.speed_mps, host_curv, host.length_m, host.width_m,
                         host.front_overhang_m, main_target, 2, obj_ctx.tracked,
                         MAX_OBJ_NUM, nullptr, 0, task_period_s, right_poly,
                         right_nc, right_T, right_end, right_ttc);
    ADEBUG << "eAES PathPlanning: rightplanning=" << right_nc;
    ADEBUG << "eAES PathPlanning: right_T=" << right_T;
    ADEBUG << "eAES PathPlanning: right_end=" << right_end;
    ADEBUG << "eAES PathPlanning: right_ttc=" << right_ttc;

    if (left_nc && right_nc && plan_in.left_enable && plan_in.right_enable) {
      if (fabsf(right_end) <= fabsf(left_end) - host.width_m * 0.25f) {
        plan_out.left_can_avoid = false;
        plan_out.right_can_avoid = true;
        memcpy(plan_out.link_poly, right_poly, sizeof(plan_out.link_poly));
        plan_out.chosen_direction = 2;
        plan_out.transition_time_s = right_T;
        plan_out.end_state_lat_offset_m = right_end;
        plan_out.base_ttc_s = right_ttc;
        AINFO << "eAES PathPlanning: selected RIGHT";
      } else {
        plan_out.left_can_avoid = true;
        plan_out.right_can_avoid = false;
        memcpy(plan_out.link_poly, left_poly, sizeof(plan_out.link_poly));
        plan_out.chosen_direction = 1;
        plan_out.transition_time_s = left_T;
        plan_out.end_state_lat_offset_m = left_end;
        plan_out.base_ttc_s = left_ttc;
        AINFO << "eAES PathPlanning: selected LEFT" ;
      }
    } else if (left_nc && plan_in.left_enable) {
      plan_out.left_can_avoid = true;
      plan_out.right_can_avoid = false;
      memcpy(plan_out.link_poly, left_poly, sizeof(plan_out.link_poly));
      plan_out.chosen_direction = 1;
      plan_out.transition_time_s = left_T;
      plan_out.end_state_lat_offset_m = left_end;
      plan_out.base_ttc_s = left_ttc;
      AINFO << "eAES PathPlanning: only LEFT available";
    } else if (right_nc && plan_in.right_enable) {
      plan_out.left_can_avoid = false;
      plan_out.right_can_avoid = true;
      memcpy(plan_out.link_poly, right_poly, sizeof(plan_out.link_poly));
      plan_out.chosen_direction = 2;
      plan_out.transition_time_s = right_T;
      plan_out.end_state_lat_offset_m = right_end;
      plan_out.base_ttc_s = right_ttc;
      AINFO << "eAES PathPlanning: only RIGHT available";
    } else {
      plan_out.left_can_avoid = false;
      plan_out.right_can_avoid = false;
      memset(plan_out.link_poly, 0, sizeof(plan_out.link_poly));
      plan_out.chosen_direction = 0;
      plan_out.transition_time_s = 0.0f;
      plan_out.end_state_lat_offset_m = 0.0f;
      plan_out.base_ttc_s = 0.0f;
      AWARN << "eAES PathPlanning: NO collision-free path found";
    }
  }

  state.pp_left_can_avoid_n_1 = plan_out.left_can_avoid;
  state.pp_right_can_avoid_n_1 = plan_out.right_can_avoid;
  memcpy(state.link_poly_n_1, plan_out.link_poly, sizeof(state.link_poly_n_1));
  state.path_direction_n_1 = plan_out.chosen_direction;
  state.transition_time_n_1 = plan_out.transition_time_s;
  state.end_state_lat_offset_n_1 = plan_out.end_state_lat_offset_m;
  state.base_ttc_n_1 = plan_out.base_ttc_s;

  state_out = state;

  debug->set_aes_latdistlimit_left(latdistlimit_left);
  debug->set_aes_latdistlimit_right(latdistlimit_right);
  debug->set_aes_plan_transtime(plan_out.transition_time_s);
  debug->set_aes_plan_latoffset(plan_out.end_state_lat_offset_m);
  debug->set_aes_plan_ttc(plan_out.base_ttc_s);
  debug->set_aes_plan_leftavoid(plan_out.left_can_avoid);
  debug->set_aes_plan_rightavoid(plan_out.right_can_avoid);
  debug->set_aes_plan_direction(plan_out.chosen_direction);
  debug->set_aes_plan_hostcurvrad(plan_out.host_curv_rad);
}

// Internal state flow: update AES mode based on enable and activation
// conditions
void EaesAlgorithm::InnerStateflow(bool inhibit_flg, bool disable_flg,
                                   const PlanningOutput& plan,
                                   const ObjectContext& objects,
                                   AESStateMemory& state,
                                   const CalibrationParams& cal,
                                   pnc::SafetyOutput* const safety,
                                   float task_period_s) {
  AES_Mode current_state = state.mode;
  AES_Mode next_state = current_state;

  bool left_enable = plan.left_enable;
  bool right_enable = plan.right_enable;
  bool left_active_ready = plan.left_can_avoid;
  bool right_active_ready = plan.right_can_avoid;
  bool steer_complete = state.steer_complete_n_1;
  bool SteerActive_n_1 = state.bsa_steering_active_n_1;
  bool SteerActive_n_2 = state.bsa_steering_active_n_2;

  if ((!SteerActive_n_1) && SteerActive_n_2) {
    state.feature_active = true;
    state.suppress_timer = 0.0f;
  }
  if (state.feature_active) {
    state.suppress_timer += task_period_s;
    if (FLAGS_longitudinal_distance_buffer_for_test >= 5){
      if (state.suppress_timer >= 0.1f) state.feature_active = false;
    }else{
      if (state.suppress_timer >= cal.k_MC_SCC_FunctionResetTim)
            state.feature_active = false;
    }
  }
  ADEBUG << "eAES InnerStateflow: suppress_timer=" << state.suppress_timer;
  bool MM_FeatureActive = (!state.feature_active) &&
                          (left_active_ready || right_active_ready) &&
                          objects.main_target.TTC < 5.2f;

  AINFO << "eAES InnerStateflow: MM_FeatureActive=" << MM_FeatureActive;

  switch (current_state) {
    case AES_Mode::kPassive:
      if (!inhibit_flg) next_state = AES_Mode::kStandby;
      break;
    case AES_Mode::kStandby:
      if (inhibit_flg)
        next_state = AES_Mode::kPassive;
      else if ((left_enable || right_enable) && !inhibit_flg) {
          next_state = AES_Mode::kEnable;
      }
      break;
    case AES_Mode::kEnable:
      if (inhibit_flg)
        next_state = AES_Mode::kPassive;
      else if (!left_enable && !right_enable) {
          next_state = AES_Mode::kStandby;
      } else if (left_active_ready && MM_FeatureActive){
        next_state = AES_Mode::kLeftActive;
      } else if (right_active_ready && MM_FeatureActive){
        next_state = AES_Mode::kRightActive;
      }
      break;
    case AES_Mode::kLeftActive:
      if (disable_flg)
        next_state = AES_Mode::kPassive;
      else if (steer_complete || !left_active_ready) {
        if (left_enable || right_enable)
          next_state = AES_Mode::kEnable;
        else
          next_state = AES_Mode::kStandby;
      }
      break;
    case AES_Mode::kRightActive:
      if (disable_flg)
        next_state = AES_Mode::kPassive;
      else if (steer_complete || !right_active_ready) {
        if (left_enable || right_enable)
          next_state = AES_Mode::kEnable;
        else
          next_state = AES_Mode::kStandby;
      }
      break;
    default:
      next_state = AES_Mode::kPassive;
  }

  AINFO << "eAES InnerStateflow: State: " << static_cast<int>(next_state);

  auto debug = safety->mutable_safety_control_debug();
  debug->set_aes_mm_featureactive(MM_FeatureActive);
  debug->set_aes_innerstate(static_cast<int>(next_state));

  state.mode = next_state;
  state.left_steer_active_n_1 = (state.mode == AES_Mode::kLeftActive);
  state.right_steer_active_n_1 = (state.mode == AES_Mode::kRightActive);
}

// Motion control: compute preview point from planned path, generate steering
// wheel angle via PID, determine steering completion
void EaesAlgorithm::MotionControl(const HostContext& host,
                                  const AES_Line_T& lanes,
                                  const PlanningOutput& plan,
                                  AESStateMemory& state,
                                  const CalibrationParams& cal,
                                  pnc::SafetyOutput* const safety,
                                  float task_period_s, AESOutput& output) {
  auto debug = safety->mutable_safety_control_debug();

  float host_speed_mps = host.speed_mps;
  float preview_dist = host_speed_mps * 0.25f;
  if (preview_dist < 5.0f) preview_dist = 5.0f;
  if (preview_dist > 40.0f) preview_dist = 40.0f;
  float x = preview_dist;

  float left_lat = lanes.left.A0 + lanes.left.A1 * x + lanes.left.A2 * x * x + lanes.left.A3 * x * x * x; //预瞄点处左车道线的横向位置

  float left_hdg = lanes.left.A1 + 2.0f * lanes.left.A2 * x + 3.0f * lanes.left.A3 * x * x;

  float right_lat = lanes.right.A0 + lanes.right.A1 * x + lanes.right.A2 * x * x + lanes.right.A3 * x * x * x;  //预瞄点处右车道线的横向位置

  float right_hdg = lanes.right.A1 + 2.0f * lanes.right.A2 * x + 3.0f * lanes.right.A3 * x * x;

  float center_lane_lat_dist_preview_ = 0.0f;
  float center_lane_hdg_preview_ = 0.0f;
  if (plan.left_can_avoid && plan.chosen_direction == 1) {
      // 优先使用左车道线推算中心线，因为左避时左线更关键且更可能稳定
      center_lane_lat_dist_preview_ = -(lanes.left.Valid ? (left_lat - host.lane_width_m * 0.5f - 0.01f) 
                                          : (lanes.right.Valid ? (right_lat + host.lane_width_m * 0.5f + 0.01f): 0.0f));
      center_lane_hdg_preview_ = -(lanes.left.Valid ? left_hdg : (lanes.right.Valid ? right_hdg: 0.0f));  // 航向也可用可用侧

      bool left_line_change = fabsf( lanes.left.A0 - state.left_line_A0_n1 ) > 3.0f;

      if ((state.bsa_steering_active_n_1 && left_line_change ) || state.active_line_change) {
        center_lane_lat_dist_preview_ = -(lanes.right.Valid ? (right_lat - host.lane_width_m * 0.5f - 0.01f) 
                                                : (lanes.left.Valid ? (left_lat - host.lane_width_m * 1.5f + 0.01f): 0.0f));
        center_lane_hdg_preview_ = -(lanes.right.Valid ? right_hdg : (lanes.left.Valid ? left_hdg: 0.0f));  // 航向也可用可用侧

        state.active_line_change = true;
      }
  } else if (plan.right_can_avoid && plan.chosen_direction == 2) {
      center_lane_lat_dist_preview_ = -(lanes.right.Valid ? (right_lat + host.lane_width_m * 0.5f + 0.01f) 
                                            : (lanes.left.Valid ? (left_lat - host.lane_width_m * 0.5f - 0.01f): 0.0f));
      center_lane_hdg_preview_ = -(lanes.right.Valid ? right_hdg : (lanes.left.Valid ? left_hdg: 0.0f));

      bool right_line_change = fabsf( lanes.right.A0 - state.right_line_A0_n1 ) > 3.0f;
      
      if ((state.bsa_steering_active_n_1 && right_line_change ) || state.active_line_change) {
        center_lane_lat_dist_preview_ = -(lanes.left.Valid ? (left_lat + host.lane_width_m * 0.5f + 0.01f)
                                                : (lanes.right.Valid ? (right_lat + host.lane_width_m * 1.5f + 0.01f): 0.0f));
        center_lane_hdg_preview_ = -(lanes.left.Valid ? left_hdg : (lanes.right.Valid ? right_hdg: 0.0f));  // 航向也可用可用侧

        state.active_line_change = true;
      }
  }
  state.left_line_A0_n1 = lanes.left.A0;
  state.right_line_A0_n1 = lanes.right.A0;
//   math_utils_.LowPassFilter(center_lane_lat_dist_preview_, center_lane_lat_dist_preview_, 0.7f,
//                             task_period_s);
//   math_utils_.LowPassFilter(center_lane_hdg_preview_, center_lane_hdg_preview_, 0.7f, task_period_s);
//   自车道参考中心线的位置和u角度
  if (state.bsa_steering_active_n_1) {
    state.active_timer_sec += task_period_s;
    if (state.active_timer_sec == 0.1f){
    }
  } else {
    state.active_timer_sec = 0.0f;
    state.active_line_change = false;
  }
  float active_timer = state.active_timer_sec;
  float lateral_error = fabsf(plan.end_state_lat_offset_m - center_lane_lat_dist_preview_);
  float heading_error = fabsf(center_lane_hdg_preview_);  //航向角的误差不用根据历史比较，当前值判断就可以
  AINFO << "eAES MotionControl: active_timer=" << active_timer
        << ", preview_dist=" << preview_dist
        << ", lateral_error=" << lateral_error
        << ", hdg_error=" << heading_error * RAD_TO_DEG_F;
  AINFO << "eAES MotionControl: center_lane_lat_dist_preview_=" << center_lane_lat_dist_preview_
        << ", center_lane_hdg_preview_=" << center_lane_hdg_preview_ * RAD_TO_DEG_F;
  debug->set_aes_lat_dist_preview(lateral_error);
  debug->set_aes_hdg_preview(heading_error);

  const float heading_err_x_table[] = {40, 50, 60, 70, 80, 90, 100, 110, 120};
  const float heading_err_y_table[] = {0.045f, 0.05f,  0.05f,  0.05f, 0.042f,
                                       0.037f, 0.037f, 0.033f, 0.033f};
  int table_size = sizeof(heading_err_x_table) / sizeof(heading_err_x_table[0]);
  float heading_thresh = math_utils_.LinearInterpolation(
      host_speed_mps * 3.6f, heading_err_x_table, heading_err_y_table,
      table_size);
  bool stable_cond = (lateral_error <= cal.k_Stable_LatError_Threshold &&
                      heading_error <= heading_thresh);
  if (active_timer <= 0.5) stable_cond = false;
  if (stable_cond) {
    state.stable_timer += task_period_s;
    if (state.stable_timer > cal.k_AES_MC_SteerCmplt_DelayBuffer)
      state.stable_timer = cal.k_AES_MC_SteerCmplt_DelayBuffer;
  } else {
    state.stable_timer = 0.0f;
  }

  bool stable_cond2 = false;
      (state.stable_timer >= cal.k_AES_MC_SteerCmplt_DelayBuffer) && 
       (active_timer > plan.transition_time_s);
  if (FLAGS_longitudinal_distance_buffer_for_test >= 5){
    stable_cond2 =
      (state.stable_timer >= 5.0f) && (active_timer > plan.transition_time_s);
  }else{
    stable_cond2 = 
      (state.stable_timer >= cal.k_AES_MC_SteerCmplt_DelayBuffer) && 
       (active_timer > plan.transition_time_s);
  }
  bool stable_cond3 = (active_timer > cal.k_MC_SCC_ForcedCompleteAtvTim);
  bool steer_complete = stable_cond2 || stable_cond3;
  state.steer_complete_n_1 = steer_complete;

  AINFO << "eAES MotionControl: steer_complete=" << steer_complete
        << " , active_line_change=" << state.active_line_change;
  debug->set_aes_steer_complete(steer_complete);

  if (state.bsa_steering_active_n_1) {
    float desired_lat = 0.0f;
    float desired_hdg = 0.0f;
    float desired_lat_rate = 0.0f;
    float desired_curv = 0.0f;
    float preview_time = preview_dist / std::max(host_speed_mps, 0.1f);
    float T_des = active_timer + preview_time;          // 预瞄点对应的规划时间
    EaesAlgorithm::DesiredPathCalculator(plan.link_poly, T_des, plan.transition_time_s,
                          host_speed_mps, desired_lat, desired_hdg, desired_lat_rate, desired_curv);
    ADEBUG << "eAES MotionControl: desired_lat=" << desired_lat
           << ", desired_hdg=" << desired_hdg * RAD_TO_DEG_F
           << ", desired_lat_rate=" << desired_lat_rate
           << ", desired_curv=" << desired_curv;

    float result_lat_err = desired_lat - center_lane_lat_dist_preview_;
    float result_heading_err = desired_hdg - center_lane_hdg_preview_;
    ADEBUG << "eAES MotionControl: result_lat_err=" << result_lat_err
           << ", result_heading_err=" << result_heading_err * RAD_TO_DEG_F;
    output.steering_angle_deg = pid_controller_.ComputeWithConstraints(
                host, result_heading_err, desired_hdg, desired_lat_rate,
                desired_curv, task_period_s);
  } else {
    pid_controller_.Reset();
  }

  output.steering_valid = state.bsa_steering_active_n_1;
  ADEBUG << "eAES MotionControl: active=" << state.bsa_steering_active_n_1
         << ", steer_angle=" << output.steering_angle_deg;
  debug->set_aes_control_active(output.steering_valid);
  debug->set_aes_control_angle(output.steering_angle_deg);
}

// Brake and steering arbitration: decide final output between AEB braking and
// AES steering
void EaesAlgorithm::BrakeSteerArbitration(
    AESStateMemory& state, const PlanningOutput& plan,
    const ObjectContext& objects, const HostContext& host,
    const pnc::SafetyOutput& lon_safety_output, AESOutput& output,const CalibrationParams& cal,
    pnc::SafetyOutput* const safety) {
  (void)host;

    bool AEB_Active =
        lon_safety_output.risk_level() == pnc::SafetyOutput::IMMINENT_BRAKE;
    bool AEB_Trigger =
        lon_safety_output.risk_level() == pnc::SafetyOutput::IMMINENT_BRAKE;
    bool AEB_CanAvoid = EaesAlgorithm::AEBCanAvoidConfirmer(
        objects.main_target.PosnX - 2.76f,
        static_cast<float>(lon_safety_output.safety_control_debug().d_min()),
        1.0f);
        AINFO << "eAES Arbitration: dis= " << objects.main_target.PosnX - 2.76f
              << " , d_min= " << static_cast<float>(lon_safety_output.safety_control_debug().d_min());
  if (FLAGS_longitudinal_distance_buffer_for_test >= 5){
    AEB_Active = objects.main_target.TTC <= 4.2f && host.speed_mps >= 5.55f;
    AEB_Trigger = objects.main_target.TTC <= 4.2f && host.speed_mps >= 5.55f;
    AEB_CanAvoid = false;
  }
  bool AES_Active =
      (state.left_steer_active_n_1 || state.right_steer_active_n_1);
  bool AES_CanAvoid = (plan.left_can_avoid || plan.right_can_avoid);
  bool SteerComplete = state.steer_complete_n_1;

  ArbiState current = state.arbi_state;
  ArbiState next = current;

  switch (current) {
    case ArbiState::kInit:
      if (AEB_Trigger) {
        if (AEB_Active && !AEB_CanAvoid && AES_Active && AES_CanAvoid) {
          next = ArbiState::kSteer;
        } else {
          next = ArbiState::kBrake;
        }
      } else {
        next = ArbiState::kInit;
      }
      break;
    case ArbiState::kBrake:
      if (!AEB_Trigger) {
        next = ArbiState::kInit;
      } else {
        next = ArbiState::kBrake;
      }
      break;
    case ArbiState::kSteer:
      if (SteerComplete || host.speed_mps < 0.1f || !AES_Active) {
        next = ArbiState::kInit;
      } else {
        next = ArbiState::kSteer;
      }
      break;
    default:
      next = ArbiState::kInit;
      break;
  }

  state.arbi_state = next;

  bool aes_intv = (next == ArbiState::kSteer);

  bool aeb_intv = (next == ArbiState::kBrake) || (next == ArbiState::kInit);

  AINFO << "eAES Arbitration: AEB_Trigger=" << AEB_Trigger
        << ", AEB_Active=" << AEB_Active << ", AEB_CanAvoid=" << AEB_CanAvoid
        << ", AES_Active=" << AES_Active
        << ", result: " << (next == ArbiState::kSteer ? "STEER" : (next == ArbiState::kBrake ? "BRAKE" : "NONE"));
  auto debug = safety->mutable_safety_control_debug();
  debug->set_aes_arbi_state(static_cast<int>(state.arbi_state));

  output.aes_intervention = aes_intv;
  output.aeb_intervention = aeb_intv;
  output.emergency_steering_required = aes_intv && (output.steering_angle_deg != 0.0f);
  output.steering_rate_dps = output.emergency_steering_required ? cal.max_steer_rate_dps : 0.0f;
  output.steering_valid = output.steering_angle_deg != 0.0f;
  output.brake_deceleration_mps2 = aes_intv ? -2.0f : 0.0f;
  output.decelerate_isvalid = output.brake_deceleration_mps2 != 0.0f;
  output.emergency_brake_required = aes_intv;
  state.bsa_steering_active_n_2 = state.bsa_steering_active_n_1;
  state.bsa_steering_active_n_1 = aes_intv;
}

void EaesAlgorithm::Run(bool inhibit_flg, bool fault_flg,
                        const CalibrationParams& cal, HostContext& host,
                        AES_Line_T& lanes, ObjectContext& objects,
                        AESStateMemory& state, PlanningOutput& plan_out,
                        AESOutput& output,
                        const pnc::SafetyOutput& lon_safety_output,
                        pnc::SafetyOutput* const safety, float task_period_s) {

  AdaptorInput(host, lanes, objects, state, safety, task_period_s);

  EnableEvaluation(host, lanes, objects, state, plan_out, output, safety, task_period_s);

  PathPlanning(host, lanes, objects, state, plan_out, plan_out, state, safety, task_period_s);

  InnerStateflow(inhibit_flg, fault_flg, plan_out, objects, state, cal, safety, task_period_s);

  MotionControl(host, lanes, plan_out, state, cal, safety, task_period_s, output);

  BrakeSteerArbitration(state, plan_out, objects, host, lon_safety_output, output, cal, safety);

  AINFO << "eAES Algorithm Run end";
}

}  // namespace safety
}  // namespace deepway