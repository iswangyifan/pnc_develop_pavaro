/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// eaes_algorithm.cc
#include "eaes_algorithm.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "common/logger.h"
#include "common/safety_gflags.h"
#include "safety_output.pb.h"

namespace deepway {
namespace safety {

// Determine whether AES evasion is prohibited based on lane line type and color
// (dashed + white allowed, otherwise prohibited)
void EaesAlgorithm::LaneTypeEvaluator(const AES_Line_T& lanes,
  float box_left_lat, float box_right_lat, float host_width,
  float host_speed_mps,
  bool& left_denied, bool& right_denied, bool& left_inner_denied, bool& right_inner_denied,
  pnc::SafetyOutput* const safety) {
  AES_LineType left_type = lanes.left.Type;
  AES_LineType right_type = lanes.right.Type;
  AES_LineColor left_color = lanes.left.Color;
  AES_LineColor right_color = lanes.right.Color;
  AES_LineType next_left_type = lanes.next_left.Type;
  AES_LineType next_right_type = lanes.next_right.Type;
  AES_LineColor next_left_color = lanes.next_left.Color;
  AES_LineColor next_right_color = lanes.next_right.Color;
  float left_A0 = lanes.left.A0;
  float right_A0 = lanes.right.A0;
  float next_left_A0 = lanes.next_left.A0;
  float next_right_A0 = lanes.next_right.A0;

  const float V_MIN = 10.0f / 3.6f;
  const float V_MAX = 90.0f / 3.6f;
  const float DECEL = 2.0f;
  float end_thr = 10.0f;
  if (host_speed_mps >= V_MIN) {
    float v = std::min(host_speed_mps, V_MAX);
    end_thr = (v * v) / (2.0f * DECEL);
    end_thr = std::max(end_thr, 10.0f);
  }
  bool left_covered = (lanes.left.LongDistToStart < 0.0f && lanes.left.LongDistToEnd > end_thr);
  bool next_left_covered = (lanes.next_left.LongDistToStart < 0.0f && lanes.next_left.LongDistToEnd > end_thr);
  bool right_covered = (lanes.right.LongDistToStart < 0.0f && lanes.right.LongDistToEnd > end_thr);
  bool next_right_covered = (lanes.next_right.LongDistToStart < 0.0f && lanes.next_right.LongDistToEnd > end_thr);

  bool left_type_condition = !(left_type == AES_LineType::kUnknown ||
                               left_type == AES_LineType::kRoadEdge ||
                               left_type == AES_LineType::kDoubleSolid ||
                               left_type == AES_LineType::kDoubleDashed ||
                               left_type == AES_LineType::kDashedSolid ||
                               left_type == AES_LineType::kSolidDashed) && left_covered;
  bool left_type_condition2 = !(left_type == AES_LineType::kUnknown) && left_covered;
  bool left_color_condition = (left_color == AES_LineColor::kWhite);
  bool left_color_condition2 = (left_color == AES_LineColor::kUnknown);

  bool next_left_type_condition = !(next_left_type == AES_LineType::kUnknown) && next_left_covered;
  bool next_left_color_condition = !(next_left_color == AES_LineColor::kUnknown);
  bool next_left_dis_condition = (next_left_A0 >= 3.0f);
  float left_space = fabsf(left_A0 - box_left_lat);

  left_inner_denied = !(left_type_condition2 && left_color_condition2 && (left_space > host_width));

  left_denied = !(left_type_condition && left_color_condition &&
                  next_left_type_condition && next_left_color_condition &&
                  next_left_dis_condition);

  bool right_type_condition = !(right_type == AES_LineType::kUnknown ||
                                right_type == AES_LineType::kRoadEdge ||
                                right_type == AES_LineType::kDoubleSolid ||
                                right_type == AES_LineType::kDoubleDashed ||
                                right_type == AES_LineType::kDashedSolid ||
                                right_type == AES_LineType::kSolidDashed) && right_covered;
  bool right_type_condition2 = !(right_type == AES_LineType::kUnknown) && right_covered;
  bool right_color_condition = (right_color == AES_LineColor::kWhite);
  bool right_color_condition2 = (right_color == AES_LineColor::kUnknown);

  bool next_right_type_condition = !(next_right_type == AES_LineType::kUnknown) && next_right_covered;
  bool next_right_color_condition = !(next_right_color == AES_LineColor::kUnknown);
  bool next_right_dis_condition = (next_right_A0 <= -3.0f);
  float right_space = fabsf(right_A0 - box_right_lat);

  right_inner_denied = !(right_type_condition2 && right_color_condition2 && (right_space > host_width));

  right_denied = !(right_type_condition && right_color_condition &&
                   next_right_type_condition && next_right_color_condition &&
                   next_right_dis_condition);

  if (FLAGS_aes_neighbor_line_debug_mode && safety != nullptr) {
    double code = 0.0;
    if (!left_denied) {
      code += 10.0;
    }
    if (!left_inner_denied) {
      code += 1.0;
    }
    if (!right_inner_denied) {
      code += 0.1;
    }
    if (!right_denied) {
      code += 0.01;
    }
    safety->mutable_safety_control_debug()->set_current_distance(code);
  }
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

bool EaesAlgorithm::CheckLeftActive(float torque, float angle) {
  return (torque > static_cast<float>(config_.kaes_drv_torq_hi_thres()) && angle > static_cast<float>(config_.kaes_str_ang_hi_thres()));
}

bool EaesAlgorithm::CheckLeftRelease(float torque, float angle) {
  return (torque < static_cast<float>(config_.kaes_drv_torq_lo_thres()) || angle < static_cast<float>(config_.kaes_str_ang_lo_thres()));
}

bool EaesAlgorithm::CheckRightActive(float torque, float angle) {
  return (torque < -static_cast<float>(config_.kaes_drv_torq_hi_thres()) && angle < -static_cast<float>(config_.kaes_str_ang_hi_thres()));
}

bool EaesAlgorithm::CheckRightRelease(float torque, float angle) {
  return (torque > -static_cast<float>(config_.kaes_drv_torq_lo_thres()) || angle > -static_cast<float>(config_.kaes_str_ang_lo_thres()));
}
// Driver steering intent evaluation (state machine with delay hold)
void EaesAlgorithm::DriverSteerEvaluator(
    float hand_torque_nm, float steer_angle_deg, float task_period_s,
    bool& left_intent, bool& right_intent) {
  bool left_active = CheckLeftActive(hand_torque_nm, steer_angle_deg);
  bool left_release = CheckLeftRelease(hand_torque_nm, steer_angle_deg);

  switch (left_state_) {
    case 0:
      left_intent = false;
      left_timer_ = 0.0f;
      if (left_active) left_state_ = 1;
      break;
    case 1:
      left_intent = false;
      left_timer_ += task_period_s;
      if (left_release && left_timer_ < static_cast<float>(config_.kaes_drv_tq_satisfy_maintain()))
        left_state_ = 0;
      else if (left_active && left_timer_ >= static_cast<float>(config_.kaes_drv_tq_satisfy_maintain())) {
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
      if (left_active && left_timer_ < static_cast<float>(config_.kaes_drv_tq_not_satisfy_maintain()))
        left_state_ = 2;
      else if (left_release && left_timer_ >= static_cast<float>(config_.kaes_drv_tq_not_satisfy_maintain())) {
        left_state_ = 0;
        left_timer_ = 0.0f;
      }
      break;
    default:
      left_state_ = 0;
      left_timer_ = 0.0f;
      break;
  }

  bool right_active = CheckRightActive(hand_torque_nm, steer_angle_deg);
  bool right_release = CheckRightRelease(hand_torque_nm, steer_angle_deg);

  switch (right_state_) {
    case 0:
      right_intent = false;
      right_timer_ = 0.0f;
      if (right_active) right_state_ = 1;
      break;
    case 1:
      right_intent = false;
      right_timer_ += task_period_s;
      if (right_release && right_timer_ < static_cast<float>(config_.kaes_drv_tq_satisfy_maintain()))
        right_state_ = 0;
      else if (right_active && right_timer_ >= static_cast<float>(config_.kaes_drv_tq_satisfy_maintain())) {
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
      if (right_active && right_timer_ < static_cast<float>(config_.kaes_drv_tq_not_satisfy_maintain()))
        right_state_ = 2;
      else if (right_release && right_timer_ >= static_cast<float>(config_.kaes_drv_tq_not_satisfy_maintain())) {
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
                                       float task_period_s) {
  // if (FLAGS_aes_lon_distance_buffer_for_test >= 5){
  //   return true;
  // }
  const uint8_t num_points =
      static_cast<uint8_t>(std::max(1.0f, ceilf(static_cast<float>(config_.kaes_time_to_collision_eval()) / task_period_s)));

  // ================= 1. 目标定向矩形角点（几何中心 + 航向，非 AABB） =================
  // 初始时刻，主车参考点位于世界原点(0,0)，航向角为0°
  // 主车体坐标系：X向前，Y向左
  const float half_l = 0.5f * target.Length;
  const float half_w = 0.5f * target.Width;
  const float c = cosf(target.Angle);
  const float s = sinf(target.Angle);
  float obj_fl0_x = target.PosnX + half_l * c - half_w * s;
  float obj_fl0_y = target.PosnY + half_l * s + half_w * c;
  float obj_fr0_x = target.PosnX + half_l * c + half_w * s;
  float obj_fr0_y = target.PosnY + half_l * s - half_w * c;
  float obj_rl0_x = target.PosnX - half_l * c - half_w * s;
  float obj_rl0_y = target.PosnY - half_l * s + half_w * c;
  float obj_rr0_x = target.PosnX - half_l * c + half_w * s;
  float obj_rr0_y = target.PosnY - half_l * s - half_w * c;

  for (uint8_t j = 1; j <= num_points; ++j) {
    float dt = task_period_s * j;
    // Small yaw (lane-keep / noise) must not be integrated over the 5.2 s
    // horizon; only trust a clear turn. Default 0.1 rad/s matches XOLC.
    const float yaw_gate =
        static_cast<float>(config_.kaes_collision_yaw_gate_rps());
    const bool use_yaw =
        (fabsf(host_speed_mps) > 0.5f) && (fabsf(host_yaw_rate) > yaw_gate);
    float host_yaw = 0.0f;
    float host_x = host_speed_mps * dt;
    float host_y = 0.0f;
    if (use_yaw) {
      host_yaw = host_yaw_rate * dt;
      host_x = host_speed_mps / host_yaw_rate * sinf(host_yaw);
      host_y = host_speed_mps / host_yaw_rate * (1.0f - cosf(host_yaw));
    }

    float cos_yaw = cosf(host_yaw), sin_yaw = sinf(host_yaw);

    // ================= 3. 目标在 t=0 车体系（当惯性系）沿自身航向外推 =================
    float target_dx = 0.0f, target_dy = 0.0f;
    if (target.MotionState == AES_MotionState::kMoving) {
      const float ch = cosf(target.Angle);
      const float sh = sinf(target.Angle);
      // const float v_lon =
      //     target.VelX_Abs_mps * ch + target.VelY_Abs_mps * sh;
      const float v_lon =
          target.VelX_Abs_mps * ch + target.VelY_Abs_mps * 0.5f * sh; //目标横向速度按 0.5 倍衰减，避免过度预测
      float a_lon =
          target.AccelX_Abs_mps2 * ch + target.AccelY_Abs_mps2 * sh;
      if (FLAGS_aes_lon_distance_buffer_for_test >= 5) {
        a_lon = std::min(a_lon, -2.5f);
      }
      // Braking targets stop at v=0; do not integrate reverse motion.
      constexpr float kAccelEps = 0.025f;
      constexpr float kSpeedEps = 0.1f;
      float ds = 0.0f;
      if (v_lon > kSpeedEps) {
        if (a_lon < -kAccelEps) {
          const float t_int = std::min(dt, v_lon / -a_lon);
          ds = v_lon * t_int + 0.5f * a_lon * t_int * t_int;
        } else {
          ds = v_lon * dt + 0.5f * a_lon * dt * dt;
        }
      }
      target_dx = ds * ch;
      target_dy = ds * sh;
    }

    // ================= 4. 目标未来四个角点世界坐标 =================
    float obj_rl_x = obj_rl0_x + target_dx;
    float obj_rl_y = obj_rl0_y + target_dy;
    float obj_rr_x = obj_rr0_x + target_dx;
    float obj_rr_y = obj_rr0_y + target_dy;
    float obj_fl_x = obj_fl0_x + target_dx;
    float obj_fl_y = obj_fl0_y + target_dy;
    float obj_fr_x = obj_fr0_x + target_dx;
    float obj_fr_y = obj_fr0_y + target_dy;

    // ================= 5. 将目标角点从世界坐标转换到未来主车车体坐标系 =================
    // 变换公式（世界 → 车体）：
    //   x_body =  dx * cos(yaw) + dy * sin(yaw)
    //   y_body = -dx * sin(yaw) + dy * cos(yaw)
    // 在主车车体坐标系下，主车为轴对齐矩形，可直接用SAT检测
    float dx, dy;

    dx = obj_rl_x - host_x;
    dy = obj_rl_y - host_y;
    float rl_x =  dx * cos_yaw + dy * sin_yaw;
    float rl_y = -dx * sin_yaw + dy * cos_yaw;

    dx = obj_rr_x - host_x;
    dy = obj_rr_y - host_y;
    float rr_x =  dx * cos_yaw + dy * sin_yaw;
    float rr_y = -dx * sin_yaw + dy * cos_yaw;

    dx = obj_fl_x - host_x;
    dy = obj_fl_y - host_y;
    float fl_x =  dx * cos_yaw + dy * sin_yaw;
    float fl_y = -dx * sin_yaw + dy * cos_yaw;

    dx = obj_fr_x - host_x;
    dy = obj_fr_y - host_y;
    float fr_x =  dx * cos_yaw + dy * sin_yaw;
    float fr_y = -dx * sin_yaw + dy * cos_yaw;

    // ================= 6. 在车体坐标系下构建矩形并检测碰撞（SAT） =================
    // 主车在车体坐标系下为轴对齐矩形（后轴中心为原点）
    float host_fl_x = host_d;
    float host_fl_y =  0.5f * host_width;
    float host_fr_x = host_d;
    float host_fr_y = -0.5f * host_width;
    float host_rl_x = host_d - host_length;
    float host_rl_y =  0.5f * host_width;
    float host_rr_x = host_d - host_length;
    float host_rr_y = -0.5f * host_width;
    float host_rect[8] = {host_fl_x, host_fl_y, host_fr_x, host_fr_y,
                          host_rl_x, host_rl_y, host_rr_x, host_rr_y};

    // 目标矩形：4个角点的车体坐标
    float target_rect[8] = {fl_x, fl_y, fr_x, fr_y,
                            rl_x, rl_y, rr_x, rr_y};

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
                                 const AES_LineElement_T& left_lane, bool& is_conf,
                                 bool& is_high_conf) {
  is_conf = false;
  is_high_conf = false;

  uint16_t tgt_cond_bits = 0;

  bool cond1 = (target.ID != 0 && target.Type != AES_TargetType::kUnknown);
  if (cond1) tgt_cond_bits |= (1 << 0);

  float long_dist = target.PosnX;
  bool cond2 = (long_dist >= static_cast<float>(config_.kaes_min_long_dist()) &&
                long_dist <= static_cast<float>(config_.kaes_max_long_dist()));
  if (cond2) tgt_cond_bits |= (1 << 1);

  bool cond3 = (target.TTC >= static_cast<float>(config_.kaes_min_ttc()) &&
                target.TTC <= static_cast<float>(config_.kaes_max_ttc()));
  if (cond3) tgt_cond_bits |= (1 << 2);

  AES_SceneType scene = target.SceneType;
  bool cond4 = (scene != AES_SceneType::kCutInOut && scene != AES_SceneType::kUnknown);
  if (cond4) tgt_cond_bits |= (1 << 3);

  bool cond5 = (fabsf(target.VelX_Rel_mps) <= static_cast<float>(config_.kaes_max_rel_vel_mps()));
  if (cond5) tgt_cond_bits |= (1 << 4);

  bool cond6 = (fabsf(target.VelX_Abs_mps) <= static_cast<float>(config_.kaes_max_abs_vel_mps()));
  if (cond6) tgt_cond_bits |= (1 << 5);

  bool cond7 = (fabsf(target.AccelX_Abs_mps2) <= static_cast<float>(config_.kaes_max_abs_accel_mps2()));
  if (cond7) tgt_cond_bits |= (1 << 6);

  bool cond8 = (fabsf(target.VelY_Abs_mps) <= static_cast<float>(config_.kaes_max_abs_lat_vel_mps()));
  if (cond8) tgt_cond_bits |= (1 << 7);

  bool cond9 = (overlap >= static_cast<float>(config_.kaes_min_overlap()) &&
                overlap <= static_cast<float>(config_.kaes_max_overlap()));
  if (cond9) tgt_cond_bits |= (1 << 8);

  bool cond10 = (fabsf(math_utils_.NormalizeAngle(target.Angle)) <=
                 static_cast<float>(config_.kaes_max_heading_angle_rad()));
  if (cond10) tgt_cond_bits |= (1 << 9);

  bool cond11 = true;
  if (scene == AES_SceneType::kOncoming) {
    cond11 = (target.Type == AES_TargetType::kCar &&
              (!left_lane.Valid || target.PosnY > left_lane.A0));
  } else if (scene == AES_SceneType::kCross) {
    AES_TargetType t = target.Type;
    cond11 = (t == AES_TargetType::kMotorcycle || t == AES_TargetType::kTricycle ||
              t == AES_TargetType::kBicycle || t == AES_TargetType::kPedestrian);
  }
  if (cond11) tgt_cond_bits |= (1 << 10);

  bool cond12 = scene == AES_SceneType::kStationary || scene == AES_SceneType::kSameDirection;
  if (cond12) tgt_cond_bits |= (1 << 11);

  bool basic_conf_met = ((tgt_cond_bits & 2047) == 2047);
  bool high_conf_met = ((tgt_cond_bits & 4095) == 4095);

  if (basic_conf_met) is_conf = true;
  if (high_conf_met) is_high_conf = true;
  AINFO << "eAES TOIEvaluator: cond_bits=" << tgt_cond_bits;
}

// Determine whether the target is a valid longitudinal movement type
bool EaesAlgorithm::IsLongMoveValid(const AES_ObjElement_T& target,
                                    float overlap, float rel_vel_threshold,
                                    float ttc_min, float ttc_max) {
  (void)overlap;
  if (target.ID == 0 || target.Type == AES_TargetType::kUnknown) return false;
  if (target.VelX_Rel_mps > rel_vel_threshold) return false;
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
void EaesAlgorithm::EnableChecker(bool main_tgt_valid, 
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
  pnc::SafetyOutput* const safety) {
  (void)overlap;

  bool left_cond1 = main_tgt_valid || left_active;
  bool left_cond2 = collision_exist || left_active;
  bool left_cond3 = (!drv_right) || left_active;
  bool left_cond4 = !left_lane_obj;
  bool left_cond5 = !left_lane_occ;
  bool left_cond6 = !left_lane_denied;
  bool left_cond7 = !left_inner_lane_denied;
  bool left_partA = (!lat_bias_left_denied) &&
                    (cut_dir != CutOutDirection::kLeft) && long_move_valid;
  bool left_cond8 = left_partA || left_move_valid;


  left_enable = left_cond1 && left_cond2 && left_cond3 && left_cond4 &&
                left_cond5 && left_cond6 && left_cond8;
  left_inner_enable = left_cond1 && left_cond2 && left_cond3 && left_cond4 &&
                left_cond5 && left_cond7 && left_cond8;

  uint8_t left_cond_bits = 0;
  if (left_cond1) left_cond_bits |= (1 << 0);
  if (left_cond2) left_cond_bits |= (1 << 1);
  if (left_cond3) left_cond_bits |= (1 << 2);
  if (left_cond4) left_cond_bits |= (1 << 3);
  if (left_cond5) left_cond_bits |= (1 << 4);
  if (left_cond6) left_cond_bits |= (1 << 5);
  if (left_cond7) left_cond_bits |= (1 << 6);
  if (left_cond8) left_cond_bits |= (1 << 7);

  bool right_cond1 = main_tgt_valid || right_active;
  bool right_cond2 = collision_exist || right_active;
  bool right_cond3 = (!drv_left) || right_active;
  bool right_cond4 = !right_lane_obj;
  bool right_cond5 = !right_lane_occ;
  bool right_cond6 = !right_lane_denied;
  bool right_cond7 = !right_inner_lane_denied;
  bool right_partA = (!lat_bias_right_denied) &&
                     (cut_dir != CutOutDirection::kRight) && long_move_valid;
  bool right_cond8 = right_partA || right_move_valid;

  right_enable = right_cond1 && right_cond2 && right_cond3 && right_cond4 &&
                 right_cond5 && right_cond6 && right_cond8;
  right_inner_enable = right_cond1 && right_cond2 && right_cond3 && right_cond4 &&
                 right_cond5 && right_cond7 && right_cond8;

  uint8_t right_cond_bits = 0;
  if (right_cond1) right_cond_bits |= (1 << 0);
  if (right_cond2) right_cond_bits |= (1 << 1);
  if (right_cond3) right_cond_bits |= (1 << 2);
  if (right_cond4) right_cond_bits |= (1 << 3);
  if (right_cond5) right_cond_bits |= (1 << 4);
  if (right_cond6) right_cond_bits |= (1 << 5);
  if (right_cond7) right_cond_bits |= (1 << 6);
  if (right_cond8) right_cond_bits |= (1 << 7);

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
                                             bool left_enable, bool right_enable, 
                                             bool left_inner_enable, bool right_inner_enable, 
                                             float wheelbase, float steer_ratio,
                                             float task_period_s,
                                             float steering_offset_deg) {
  if (wheelbase <= 0.1f) wheelbase = 3.8f;
  if (steer_ratio <= 0.1f) steer_ratio = 18.0f;

  float motion_curv =
      CalculateMotionCurvature(host.speed_mps, host.yaw_rate_rps);
  float steer_curv = EaesAlgorithm::CalculateSteerCurvature(
      host.steer_angle_deg - steering_offset_deg, wheelbase, steer_ratio);
  float raw_curv =
      EaesAlgorithm::FuseCurvatures(motion_curv, steer_curv, host.speed_mps);

  ApplyRateLimit(raw_curv, task_period_s);

  float alpha = 0.15f;
  if (left_enable || right_enable || left_inner_enable || right_inner_enable) alpha = 0.4f;
  if (host.speed_mps < 3.0f) alpha = 0.1f;
  math_utils_.LowPassFilter(raw_curv, filtered_curv_, alpha, task_period_s);

  return filtered_curv_;
}

// Calculate required ego deceleration from main_target kinematic info
bool EaesAlgorithm::IsAEBDecelSufficient(
    const AES_ObjElement_T& main_target, float host_speed_mps,
    float host_front_overhang_m, float system_response_time,
    float min_decel_magnitude, float& req_ego_decel_out) {
  const float kSafetyDist = 1.0f;
  float closest_tgt_x = std::min(main_target.Box_LeftBottom_LongDist,
                                 main_target.Box_RightTop_LongDist);
  float distance = closest_tgt_x - host_front_overhang_m;
  float rel_vel = main_target.VelX_Rel_mps;  // negative = approaching
  float target_accel = main_target.AccelX_Abs_mps2;

  // Invalid scenario: no target ahead or not approaching
  if (distance <= 0.0f || rel_vel >= 0.0f) {
    return false;
  }

  // During system reaction time, the ego continues approaching the target.
  // The gap shrinks by rel_vel * t_response (rel_vel < 0 reduces the gap).
  float remaining_gap = distance + rel_vel * system_response_time;
  if (remaining_gap <= 0.0f) {
    return false;
  }

  // Effective distance accounting for 1m safety buffer
  float effective_dist = std::max(remaining_gap - kSafetyDist, 0.01f);

  // Method 1: Distance-based approach with safety buffer
  float req_ego_decel = target_accel - (rel_vel * rel_vel) / (2.0f * effective_dist);

  // Method 2: TTC-based approach for cross-validation
  float ttc_ego_decel = 0.0f;
  if (main_target.TTC > 0.0f) {
    ttc_ego_decel = target_accel + rel_vel / (2.0f * main_target.TTC);
  }

  // Method 3: If target is stationary (or nearly so), also consider
  float stop_decel = -8.0f;
  if (fabsf(main_target.VelX_Abs_mps) < 0.1f) {
    float stop_decel_tmp = -(host_speed_mps * host_speed_mps) / (2.0f * effective_dist);
    if(stop_decel_tmp < 0.0f)stop_decel = stop_decel_tmp;
  }

  // All applicable methods must independently meet the threshold.
  bool req_ok = req_ego_decel <= min_decel_magnitude;
  bool ttc_ok = ttc_ego_decel <= min_decel_magnitude;
  bool stop_ok = stop_decel <= min_decel_magnitude;
  bool sufficient = req_ok && ttc_ok && stop_ok;

  req_ego_decel_out = req_ego_decel;

  AINFO << "eAES IsAEBDecelSufficient: req_ego_decel=" << req_ego_decel
        << ", ttc_ego_decel=" << ttc_ego_decel
        << ", stop_decel=" << stop_decel
        << ", sufficient=" << sufficient;

  return sufficient;
}

// Confirm exit condition over 1 consecutive frames
bool EaesAlgorithm::AEBCanAvoidConfirmer(float ego_distance, float aeb_distance,
                                         float offset) {
  if (aeb_distance == 0.0f) return false;
  if (ego_distance <= 0.0f) return false;
  bool raw = (ego_distance + offset) > aeb_distance;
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
  AINFO << "eAES MotionControl: DesiredPathCalculator: a0=" << a0
                                  << ", a1=" << a1
                                  << ", a2=" << a2
                                  << ", a3=" << a3
                                  << ", a4=" << a4
                                  << ", a5=" << a5;

  desired_lat_dist = ((((a5 * T + a4) * T + a3) * T + a2) * T + a1) * T;

  desired_lat_rate = (((5.0f * a5 * T + 4.0f * a4) * T + 3.0f * a3) * T + 2.0f * a2) * T + a1;

  if (vehicle_speed > 0.5f)
    desired_heading = desired_lat_rate / vehicle_speed;
    // desired_heading = atan2f(desired_lat_rate, vehicle_speed);
  else
    desired_heading = 0.0f;

  float ddy = ((20.0f * a5 * T + 12.0f * a4) * T + 6.0f * a3) * T + 2.0f * a2;
  float v2 = vehicle_speed * vehicle_speed;
  // float lat_rate2 = desired_lat_rate * desired_lat_rate;
  if (v2 > 0.01f)
    desired_curvature = ddy / v2;
    // desired_curvature = (ddy * vehicle_speed) / powf(v2 + lat_rate2, 1.5f);
  else
    desired_curvature = 0.0f;
}

void EaesAlgorithm::Init(const SafetyConfig& config) {
  if (!pid_initialized_) {
    config_ = config;
    pid_controller_.Reset();
    objects_extractor_.Init(config);
    pid_controller_.Init(config);
    motion_planner_.Init(config);
    pid_initialized_ = true;
  }
}

void EaesAlgorithm::Reset() {
  left_big_ = false;
  right_big_ = false;
  filtered_curv_ = 0.0f;
  last_raw_curv_ = 0.0f;
  left_state_ = 0;
  left_timer_ = 0.0f;
  right_state_ = 0;
  right_timer_ = 0.0f;
  left_counter_ = 0;
  right_counter_ = 0;
  none_counter_ = 0;
  last_valid_ = CutOutDirection::kNone;
  stable_timer_memory = 0.0f;
  active_timer_memory = 0.0f;
  aes_inner_mode = AES_Mode::kPassive;
  arbi_state_n_1 = ArbiState::kInit;
  AEB_Active_n_1 = false;
  AEB_CanAvoid_fromAEB_n_1 = false;
  steering_return_value = 0.0f;
  steering_return_value_orign = 0.0f;
  suppress_timer = 0.0f;
  feature_active = false;
  init_ego_heading_ = 0.0f;
  ego_heading_diff_ = 0.0f;
  left_line_A0_n_1 = 0.0f;
  right_line_A0_n_1 = 0.0f;
  left_line_valid_n_1 = false;
  right_line_valid_n_1 = false;
  active_line_change = false;
  center_lane_lat_dist_preview_init_ = 0.0f;
  result_lat_err_n_1 = 0.0f;
  has_result_lat_err_n_1 = false;
}

void EaesAlgorithm::AdaptorInput(HostContext& host, AES_Line_T& lanes,
                                 ObjectContext& objects, AESStateMemory& state,
                                 pnc::SafetyOutput* const safety,
                                 float task_period_s) {
  (void)lanes;
  (void)safety;

  // Target extraction (filter, track from fused targets, determine main target)
  objects_extractor_.Extract(objects.fusion, host, objects,
                             objects.main_target, task_period_s);
  float driver_front_wheel_angle =
      (host.steer_angle_deg - state.steering_offset_deg) /
      static_cast<float>(config_.kaes_steering_ratio()) * DEG_TO_RAD_F;
  float driver_ay_estimate =
      host.speed_mps * host.speed_mps * tanf(driver_front_wheel_angle) / host.wheelbase_m;
  AINFO << "eAES AdaptorInput: driver_front_wheel_angle= " << driver_front_wheel_angle * RAD_TO_DEG_F
        << " , driver_ay_estimate=  " << driver_ay_estimate;
        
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
  ADEBUG << "eAES tracked[2]: " << "valid="
         << (objects.tracked[2].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects.tracked[2].ID)
         << ", type=" << static_cast<int>(objects.tracked[2].Type)
         << ", scene=" << static_cast<int>(objects.tracked[2].SceneType)
         << ", motion=" << static_cast<int>(objects.tracked[2].MotionState)
         << ", width=" << objects.tracked[2].Width
         << ", length=" << objects.tracked[2].Length
         << ", angle=" << objects.tracked[2].Angle
         << ", pos_x=" << objects.tracked[2].PosnX
         << ", pos_y=" << objects.tracked[2].PosnY
         << ", box_LB_x=" << objects.tracked[2].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects.tracked[2].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects.tracked[2].Box_RightTop_LongDist
         << ", box_RT_y=" << objects.tracked[2].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects.tracked[2].VelX_Abs_mps
         << ", vel_abs_y=" << objects.tracked[2].VelY_Abs_mps
         << ", acc_abs_x=" << objects.tracked[2].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects.tracked[2].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects.tracked[2].VelX_Rel_mps
         << ", vel_rel_y=" << objects.tracked[2].VelY_Rel_mps
         << ", acc_rel_x=" << objects.tracked[2].AccelX_Rel_mps2;
  ADEBUG << "eAES tracked[3]: " << "valid="
         << (objects.tracked[3].Type != AES_TargetType::kUnknown)
         << ", ID=" << static_cast<int>(objects.tracked[3].ID)
         << ", type=" << static_cast<int>(objects.tracked[3].Type)
         << ", scene=" << static_cast<int>(objects.tracked[3].SceneType)
         << ", motion=" << static_cast<int>(objects.tracked[3].MotionState)
         << ", width=" << objects.tracked[3].Width
         << ", length=" << objects.tracked[3].Length
         << ", angle=" << objects.tracked[3].Angle
         << ", pos_x=" << objects.tracked[3].PosnX
         << ", pos_y=" << objects.tracked[3].PosnY
         << ", box_LB_x=" << objects.tracked[3].Box_LeftBottom_LongDist
         << ", box_LB_y=" << objects.tracked[3].Box_LeftBottom_LatDist
         << ", box_RT_x=" << objects.tracked[3].Box_RightTop_LongDist
         << ", box_RT_y=" << objects.tracked[3].Box_RightTop_LatDist
         << ", vel_abs_x=" << objects.tracked[3].VelX_Abs_mps
         << ", vel_abs_y=" << objects.tracked[3].VelY_Abs_mps
         << ", acc_abs_x=" << objects.tracked[3].AccelX_Abs_mps2
         << ", acc_abs_y=" << objects.tracked[3].AccelY_Abs_mps2
         << ", vel_rel_x=" << objects.tracked[3].VelX_Rel_mps
         << ", vel_rel_y=" << objects.tracked[3].VelY_Rel_mps
         << ", acc_rel_x=" << objects.tracked[3].AccelX_Rel_mps2;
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
    AESStateMemory& state, PlanningOutput& plan_out,
    const std::shared_ptr<pnc::EmOccObstacles>& occ_obstacles,
    pnc::SafetyOutput* const safety, float task_period_s) {

  bool left_lane_denied = false, right_lane_denied = false;
  bool left_inner_lane_denied = false, right_inner_lane_denied = false;
      EaesAlgorithm::LaneTypeEvaluator(lanes,
        obj_ctx.main_target.Box_LeftBottom_LatDist, obj_ctx.main_target.Box_RightTop_LatDist, host.width_m,
        host.speed_mps,
        left_lane_denied, right_lane_denied, left_inner_lane_denied, right_inner_lane_denied,
        safety);
  ADEBUG << "eAES EnableEval: left_lane_denied=" << left_lane_denied
         << ", right_lane_denied=" << right_lane_denied
         << ", left_inner_lane_denied=" << left_inner_lane_denied
         << ", right_inner_lane_denied=" << right_inner_lane_denied;

  bool obj_left_big = false, obj_right_big = false;
  bool left_str_denied = false, right_str_denied = false;
  EaesAlgorithm::TargetLateralBiasEvaluator(
      obj_ctx.main_target.Box_LeftBottom_LatDist, obj_ctx.main_target.Box_RightTop_LatDist, 
      obj_ctx.main_target.Width, obj_ctx.main_target.Type,
      obj_ctx.main_target.SceneType, obj_ctx.main_target.VelY_Abs_mps,
      host.width_m, static_cast<float>(config_.kaes_main_tgt_big_width()), static_cast<float>(config_.kaes_lat_bias_offset()),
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
      static_cast<float>(config_.kaes_tgt_lat_move_spd_thred()));
  ADEBUG << "eAES EnableEval: target_overlap=" << overlap;

  bool drv_left = false, drv_right = false;
  EaesAlgorithm::DriverSteerEvaluator(host.hand_torque_nm, host.steer_angle_deg,
                                      task_period_s, drv_left, drv_right);
  ADEBUG << "eAES EnableEval: drv_left=" << drv_left
         << ", drv_right=" << drv_right;

  bool collision_exist = EaesAlgorithm::CollisionEvaluator(
      host.speed_mps, host.yaw_rate_rps, host.width_m, host.length_m,
      host.front_overhang_m, obj_ctx.main_target, task_period_s);
  ADEBUG << "eAES EnableEval: collision_exist=" << collision_exist;

  CutOutDirection cut_dir = EaesAlgorithm::CutOutEvaluator(
      obj_ctx.main_target, host.speed_mps, host.yaw_rate_rps, task_period_s);
  ADEBUG << "eAES EnableEval: cut_out_direction=" << static_cast<int>(cut_dir);

  bool tgt_conf = false, tgt_high_conf = false;
  EaesAlgorithm::TOIEvaluator(obj_ctx.main_target, overlap, lanes.left, tgt_conf, tgt_high_conf);
  ADEBUG << "eAES EnableEval: tgt_conf=" << tgt_conf
         << ", tgt_high_conf=" << tgt_high_conf;

  bool long_move_valid =
      EaesAlgorithm::IsLongMoveValid(obj_ctx.main_target, overlap, static_cast<float>(config_.kaes_log_vel_threshold()));
  bool left_move_valid =
      EaesAlgorithm::IsLeftMoveValid(obj_ctx.main_target, overlap);
  bool right_move_valid =
      EaesAlgorithm::IsRightMoveValid(obj_ctx.main_target, overlap);
  ADEBUG << "eAES EnableEval: long_move_valid=" << long_move_valid
         << ", left_move_valid=" << left_move_valid
         << ", right_move_valid=" << right_move_valid;

  bool left_obj = false, right_obj = false;
  objects_extractor_.CheckNeighbor_obj(obj_ctx.main_target.ID, host, obj_ctx,
                                       left_obj, right_obj, safety);
  ADEBUG << "eAES EnableEval: left_obj=" << left_obj
         << ", right_obj=" << right_obj;

  bool left_occ = false, right_occ = false;
  objects_extractor_.CheckNeighbor_occ(host, occ_obstacles, left_occ, right_occ, safety, left_obj, right_obj);
  ADEBUG << "eAES EnableEval: left_occ=" << left_occ
         << ", right_occ=" << right_occ;

  bool left_enable = false, right_enable = false;
  bool left_inner_enable = false, right_inner_enable = false;
  EaesAlgorithm::EnableChecker(
      tgt_conf, state.left_steer_active_n_1 && state.bsa_steering_active_n_1,
      state.right_steer_active_n_1 && state.bsa_steering_active_n_1, 
      drv_left, drv_right, left_str_denied, right_str_denied, 
      left_lane_denied, right_lane_denied, left_inner_lane_denied, right_inner_lane_denied, 
      left_obj, right_obj, left_occ, right_occ, 
      collision_exist, cut_dir, overlap,
      long_move_valid, left_move_valid, right_move_valid, 
      left_enable, right_enable, left_inner_enable, right_inner_enable, safety);

  plan_out.left_enable = left_enable;
  plan_out.right_enable = right_enable;
  plan_out.left_inner_enable = left_inner_enable;
  plan_out.right_inner_enable = right_inner_enable;

  state.tgt_is_high_conf_n_1 = tgt_high_conf;
  state.drv_left_str_n_1 = drv_left;
  state.drv_right_str_n_1 = drv_right;

  AINFO << "eAES EnableEval: left_enable=" << left_enable
        << ", right_enable=" << right_enable
        << ", left_inner_enable=" << left_inner_enable
        << ", right_inner_enable=" << right_inner_enable;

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
      host, plan_in.left_enable, plan_in.right_enable, 
      plan_in.left_inner_enable, plan_in.right_inner_enable, 
      host.wheelbase_m, static_cast<float>(config_.kaes_steering_ratio()), task_period_s,
      state.steering_offset_deg);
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
  float latdistlimit_inner_left = left_marker.a0 - 0.5f * host.width_m - k_latdist_safebuffer_to_line;
  float latdistlimit_left = latdistlimit_inner_left;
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
  AINFO << "eAES PathPlanning: latdistlimit_inner_left=" << latdistlimit_inner_left
        << " , latdistlimit_left=" << latdistlimit_left;

  float latdistlimit_inner_right = right_marker.a0 + 0.5f * host.width_m + k_latdist_safebuffer_to_line;
  float latdistlimit_right = latdistlimit_inner_right;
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
  AINFO << "eAES PathPlanning: latdistlimit_inner_right=" << latdistlimit_inner_right
        << " , latdistlimit_right=" << latdistlimit_right;

  bool steering_active = state.bsa_steering_active_n_1;
  if (steering_active) {
    plan_out.left_can_avoid = state.pp_left_can_avoid_n_1;
    plan_out.right_can_avoid = state.pp_right_can_avoid_n_1;
    memcpy(plan_out.link_poly, state.link_poly_n_1, sizeof(plan_out.link_poly));
    plan_out.chosen_direction = state.path_direction_n_1;
    plan_out.transition_time_s = state.transition_time_n_1;
    plan_out.end_state_lat_offset_m = state.end_state_lat_offset_n_1;
    plan_out.base_ttc_s = state.base_ttc_n_1;
    AINFO << "eAES PathPlanning: steering active, maintaining previous path, "
              "direction=" << plan_out.chosen_direction
           << ", end_lat=" << plan_out.end_state_lat_offset_m
           << ", T=" << plan_out.transition_time_s
           << ", TTC_base=" << plan_out.base_ttc_s;
  } else {
    AES_ObjElement_T main_target = obj_ctx.main_target;

    float left_inner_poly[6] = {0};
    bool left_inner_nc = false;
    float left_inner_T = 0.0f, left_inner_end = 0.0f, left_inner_ttc = 0.0f;
    if (plan_in.left_inner_enable) {
    motion_planner_.Plan(lanes.left, latdistlimit_inner_left,
                         host.speed_mps, host_curv, host.length_m, host.width_m,
                         host.front_overhang_m, main_target, 1, obj_ctx.tracked,
                         MAX_OBJ_NUM, nullptr, 0, task_period_s, left_inner_poly,
                         left_inner_nc, left_inner_T, left_inner_end, left_inner_ttc);
    AINFO << "eAES PathPlanning: left_inner_planning=" << left_inner_nc;
    AINFO << "eAES PathPlanning: left_inner_T=" << left_inner_T;
    AINFO << "eAES PathPlanning: left_inner_end=" << left_inner_end;
    AINFO << "eAES PathPlanning: left_inner_ttc=" << left_inner_ttc;
    }

    float right_inner_poly[6] = {0};
    bool right_inner_nc = false;
    float right_inner_T = 0.0f, right_inner_end = 0.0f, right_inner_ttc = 0.0f;
    if (plan_in.right_inner_enable) {
    motion_planner_.Plan(lanes.right, latdistlimit_inner_right,
                         host.speed_mps, host_curv, host.length_m, host.width_m,
                         host.front_overhang_m, main_target, 2, obj_ctx.tracked,
                         MAX_OBJ_NUM, nullptr, 0, task_period_s, right_inner_poly,
                         right_inner_nc, right_inner_T, right_inner_end, right_inner_ttc);
    AINFO << "eAES PathPlanning: right_inner_planning=" << right_inner_nc;
    AINFO << "eAES PathPlanning: right_inner_T=" << right_inner_T;
    AINFO << "eAES PathPlanning: right_inner_end=" << right_inner_end;
    AINFO << "eAES PathPlanning: right_inner_ttc=" << right_inner_ttc;
    }

    float left_poly[6] = {0};
    bool left_nc = false;
    float left_T = 0.0f, left_end = 0.0f, left_ttc = 0.0f;
    if (plan_in.left_enable) {
    motion_planner_.Plan(lanes.left, latdistlimit_left,
                         host.speed_mps, host_curv, host.length_m, host.width_m,
                         host.front_overhang_m, main_target, 3, obj_ctx.tracked,
                         MAX_OBJ_NUM, nullptr, 0, task_period_s, left_poly,
                         left_nc, left_T, left_end, left_ttc);
    AINFO << "eAES PathPlanning: leftplanning=" << left_nc;
    AINFO << "eAES PathPlanning: left_T=" << left_T;
    AINFO << "eAES PathPlanning: left_end=" << left_end;
    AINFO << "eAES PathPlanning: left_ttc=" << left_ttc;
    }

    float right_poly[6] = {0};
    bool right_nc = false;
    float right_T = 0.0f, right_end = 0.0f, right_ttc = 0.0f;
    if (plan_in.right_enable) {
    motion_planner_.Plan(lanes.right, latdistlimit_right,
                         host.speed_mps, host_curv, host.length_m, host.width_m,
                         host.front_overhang_m, main_target, 4, obj_ctx.tracked,
                         MAX_OBJ_NUM, nullptr, 0, task_period_s, right_poly,
                         right_nc, right_T, right_end, right_ttc);
    AINFO << "eAES PathPlanning: rightplanning=" << right_nc;
    AINFO << "eAES PathPlanning: right_T=" << right_T;
    AINFO << "eAES PathPlanning: right_end=" << right_end;
    AINFO << "eAES PathPlanning: right_ttc=" << right_ttc;
    }

    if (left_inner_nc && plan_in.left_inner_enable) {
      plan_out.left_can_avoid = true;
      plan_out.right_can_avoid = false;
      memcpy(plan_out.link_poly, left_inner_poly, sizeof(plan_out.link_poly));
      plan_out.chosen_direction = 1;
      plan_out.transition_time_s = left_inner_T;
      plan_out.end_state_lat_offset_m = left_inner_end;
      plan_out.base_ttc_s = left_inner_ttc;
      AINFO << "eAES PathPlanning: INNER_LEFT";
    } else if (right_inner_nc && plan_in.right_inner_enable) {
      plan_out.left_can_avoid = false;
      plan_out.right_can_avoid = true;
      memcpy(plan_out.link_poly, right_inner_poly, sizeof(plan_out.link_poly));
      plan_out.chosen_direction = 2;
      plan_out.transition_time_s = right_inner_T;
      plan_out.end_state_lat_offset_m = right_inner_end;
      plan_out.base_ttc_s = right_inner_ttc;
      AINFO << "eAES PathPlanning: INNER_RIGHT";
    }else if (left_nc && right_nc && plan_in.left_enable && plan_in.right_enable) {
      if (fabsf(right_end) <= fabsf(left_end) - host.width_m * 0.25f) {
        plan_out.left_can_avoid = false;
        plan_out.right_can_avoid = true;
        memcpy(plan_out.link_poly, right_poly, sizeof(plan_out.link_poly));
        plan_out.chosen_direction = 4;
        plan_out.transition_time_s = right_T;
        plan_out.end_state_lat_offset_m = right_end;
        plan_out.base_ttc_s = right_ttc;
        AINFO << "eAES PathPlanning: SELECT_RIGHT";
      } else {
        plan_out.left_can_avoid = true;
        plan_out.right_can_avoid = false;
        memcpy(plan_out.link_poly, left_poly, sizeof(plan_out.link_poly));
        plan_out.chosen_direction = 3;
        plan_out.transition_time_s = left_T;
        plan_out.end_state_lat_offset_m = left_end;
        plan_out.base_ttc_s = left_ttc;
        AINFO << "eAES PathPlanning: SELECT_LEFT" ;
      }
    } else if (left_nc && plan_in.left_enable) {
      plan_out.left_can_avoid = true;
      plan_out.right_can_avoid = false;
      memcpy(plan_out.link_poly, left_poly, sizeof(plan_out.link_poly));
      plan_out.chosen_direction = 3;
      plan_out.transition_time_s = left_T;
      plan_out.end_state_lat_offset_m = left_end;
      plan_out.base_ttc_s = left_ttc;
      AINFO << "eAES PathPlanning: only LEFT";
    } else if (right_nc && plan_in.right_enable) {
      plan_out.left_can_avoid = false;
      plan_out.right_can_avoid = true;
      memcpy(plan_out.link_poly, right_poly, sizeof(plan_out.link_poly));
      plan_out.chosen_direction = 4;
      plan_out.transition_time_s = right_T;
      plan_out.end_state_lat_offset_m = right_end;
      plan_out.base_ttc_s = right_ttc;
      AINFO << "eAES PathPlanning: only RIGHT";
    } else {
      plan_out.left_can_avoid = false;
      plan_out.right_can_avoid = false;
      memset(plan_out.link_poly, 0, sizeof(plan_out.link_poly));
      plan_out.chosen_direction = 0;
      plan_out.transition_time_s = 0.0f;
      plan_out.end_state_lat_offset_m = 0.0f;
      plan_out.base_ttc_s = 0.0f;
      AWARN << "eAES PathPlanning: NO PATH";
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
                                   pnc::SafetyOutput* const safety,
                                   float task_period_s) {
  AES_Mode current_state = aes_inner_mode;
  AES_Mode next_state = current_state;

  bool left_enable = plan.left_enable;
  bool right_enable = plan.right_enable;
  bool left_inner_enable = plan.left_inner_enable;
  bool right_inner_enable = plan.right_inner_enable;
  bool left_active_ready = plan.left_can_avoid;
  bool right_active_ready = plan.right_can_avoid;
  bool steer_complete = state.steer_complete_n_1;
  bool SteerActive_n_1 = state.bsa_steering_active_n_1;
  bool SteerActive_n_2 = state.bsa_steering_active_n_2;

  if ((!SteerActive_n_1) && SteerActive_n_2) {
    feature_active = true;
    suppress_timer = 0.0f;
  }
  if (feature_active) {
    suppress_timer += task_period_s;
      if (suppress_timer >= static_cast<float>(config_.kaes_function_reset_tim()))
            feature_active = false;
  }
  ADEBUG << "eAES InnerStateflow: suppress_timer=" << suppress_timer;
  bool MM_FeatureActive = (!feature_active) &&
                          (left_active_ready || right_active_ready) &&
                          objects.main_target.TTC < 8.0f;

  AINFO << "eAES InnerStateflow: MM_FeatureActive=" << MM_FeatureActive;

  switch (current_state) {
    case AES_Mode::kPassive:
      if (!inhibit_flg) next_state = AES_Mode::kStandby;
      break;
    case AES_Mode::kStandby:
      if (inhibit_flg) next_state = AES_Mode::kPassive;
      else if ((left_enable || right_enable || left_inner_enable || right_inner_enable) && !inhibit_flg) {
          next_state = AES_Mode::kEnable;
      }
      break;
    case AES_Mode::kEnable:
      if (inhibit_flg)
        next_state = AES_Mode::kPassive;
      else if (!left_enable && !right_enable && !left_inner_enable && !right_inner_enable) {
          next_state = AES_Mode::kStandby;
      } else if (left_inner_enable && left_active_ready && MM_FeatureActive){
        next_state = AES_Mode::kLeftInnerActive;
      } else if (right_inner_enable && right_active_ready && MM_FeatureActive){
        next_state = AES_Mode::kRightInnerActive;
      } else if (left_enable && left_active_ready && MM_FeatureActive){
        next_state = AES_Mode::kLeftActive;
      } else if (right_enable && right_active_ready && MM_FeatureActive){
        next_state = AES_Mode::kRightActive;
      }
      break;
    case AES_Mode::kLeftInnerActive:
      if (disable_flg)
        next_state = AES_Mode::kPassive;
      else if (!SteerActive_n_1 && !MM_FeatureActive) {
          next_state = AES_Mode::kEnable;
      }
      else if (steer_complete || !left_active_ready) {
        if (left_enable || right_enable || left_inner_enable || right_inner_enable)
          next_state = AES_Mode::kEnable;
        else
          next_state = AES_Mode::kStandby;
      }
      break;
    case AES_Mode::kRightInnerActive:
      if (disable_flg)
        next_state = AES_Mode::kPassive;
      else if (!SteerActive_n_1 && !MM_FeatureActive) {
          next_state = AES_Mode::kEnable;
      }
      else if (steer_complete || !right_active_ready) {
        if (left_enable || right_enable || left_inner_enable || right_inner_enable)
          next_state = AES_Mode::kEnable;
        else
          next_state = AES_Mode::kStandby;
      }
      break;
    case AES_Mode::kLeftActive:
      if (disable_flg)
        next_state = AES_Mode::kPassive;
      else if (!SteerActive_n_1 && !MM_FeatureActive) {
          next_state = AES_Mode::kEnable;
      }
      else if (steer_complete || !left_active_ready) {
        if (left_enable || right_enable || left_inner_enable || right_inner_enable)
          next_state = AES_Mode::kEnable;
        else
          next_state = AES_Mode::kStandby;
      }
      break;
    case AES_Mode::kRightActive:
      if (disable_flg)
        next_state = AES_Mode::kPassive;
      else if (!SteerActive_n_1 && !MM_FeatureActive) {
          next_state = AES_Mode::kEnable;
      }
      else if (steer_complete || !right_active_ready) {
        if (left_enable || right_enable || left_inner_enable || right_inner_enable)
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

  aes_inner_mode = next_state;
  state.left_steer_active_n_1 = (aes_inner_mode == AES_Mode::kLeftActive || aes_inner_mode == AES_Mode::kLeftInnerActive);
  state.right_steer_active_n_1 = (aes_inner_mode == AES_Mode::kRightActive || aes_inner_mode == AES_Mode::kRightInnerActive);
}

// Motion control: compute preview point from planned path, generate steering
// wheel angle via PID, determine steering completion
void EaesAlgorithm::MotionControl(const HostContext& host,
                                  const AES_Line_T& lanes,
                                  const PlanningOutput& plan,
                                  AESStateMemory& state,
                                  pnc::SafetyOutput* const safety,
                                  float task_period_s, AESOutput& output) {
  auto debug = safety->mutable_safety_control_debug();

  float host_speed_mps = host.speed_mps;
  float preview_dist = host_speed_mps * 0.3f;
  if (preview_dist < 2.0f) preview_dist = 2.0f;
  if (preview_dist > 20.0f) preview_dist = 20.0f;
  float x = preview_dist;

  float left_lat = lanes.left.A0 + lanes.left.A1 * x + lanes.left.A2 * x * x + lanes.left.A3 * x * x * x; //预瞄点处左车道线的横向位置
  ADEBUG << "eAES MotionControl: left_lat=" << left_lat;
  float left_hdg = lanes.left.A1 + 2.0f * lanes.left.A2 * x + 3.0f * lanes.left.A3 * x * x;
  ADEBUG << "eAES MotionControl: left_hdg=" << left_hdg * RAD_TO_DEG_F;
  float right_lat = lanes.right.A0 + lanes.right.A1 * x + lanes.right.A2 * x * x + lanes.right.A3 * x * x * x;  //预瞄点处右车道线的横向位置
  ADEBUG << "eAES MotionControl: right_lat=" << right_lat;
  float right_hdg = lanes.right.A1 + 2.0f * lanes.right.A2 * x + 3.0f * lanes.right.A3 * x * x;
  ADEBUG << "eAES MotionControl: right_hdg=" << right_hdg * RAD_TO_DEG_F;
  float center_lane_lat_dist_preview_ = 0.0f;
  float center_lane_hdg_preview_ = 0.0f;

  if (plan.left_can_avoid && (plan.chosen_direction == 1 || plan.chosen_direction == 3)) {
    center_lane_lat_dist_preview_ = -(lanes.left.Valid ? (left_lat - host.lane_width_m * 0.5f) 
                                        : (lanes.right.Valid ? (right_lat + host.lane_width_m * 0.5f): 0.0f));
    center_lane_hdg_preview_ = -(lanes.left.Valid ? left_hdg : (lanes.right.Valid ? right_hdg: 0.0f));

    bool left_line_lost = left_line_valid_n_1 && !lanes.left.Valid;
    bool left_line_change =
        left_line_lost ||
        (lanes.left.Valid && fabsf(lanes.left.A0 - left_line_A0_n_1) > 3.0f);
    if (left_line_lost) {
      AINFO << "eAES MotionControl: left line lost, hold A0=" << left_line_A0_n_1;
    }

    if ((state.bsa_steering_active_n_1 && left_line_change ) || active_line_change) {
      // 检测是否返回原车道（压过右侧车道线回到原车道）
      bool returned_to_original = false;
      if (active_line_change) {
        bool right_line_return =
            lanes.right.Valid && fabsf(lanes.right.A0 - right_line_A0_n_1) > 3.0f;
        if (right_line_return) {
          active_line_change = false;
          returned_to_original = true;
        }
      }
      if (active_line_change) {
        center_lane_lat_dist_preview_ = -(lanes.right.Valid ? (right_lat - host.lane_width_m * 0.5f) 
                                                : (lanes.left.Valid ? (left_lat - host.lane_width_m * 1.5f): 0.0f));
        center_lane_hdg_preview_ = -(lanes.right.Valid ? right_hdg : (lanes.left.Valid ? left_hdg: 0.0f));
      } else if (!returned_to_original && state.bsa_steering_active_n_1 && left_line_change) {
        active_line_change = true;
        center_lane_lat_dist_preview_ = -(lanes.right.Valid ? (right_lat - host.lane_width_m * 0.5f)
                                                : (lanes.left.Valid ? (left_lat - host.lane_width_m * 1.5f): 0.0f));
        center_lane_hdg_preview_ = -(lanes.right.Valid ? right_hdg : (lanes.left.Valid ? left_hdg: 0.0f));
      }
    }
  } else if (plan.right_can_avoid && (plan.chosen_direction == 2 || plan.chosen_direction == 4)) {
    center_lane_lat_dist_preview_ = -(lanes.right.Valid ? (right_lat + host.lane_width_m * 0.5f) 
                                          : (lanes.left.Valid ? (left_lat - host.lane_width_m * 0.5f): 0.0f));
    center_lane_hdg_preview_ = -(lanes.right.Valid ? right_hdg : (lanes.left.Valid ? left_hdg: 0.0f));

    bool right_line_lost = right_line_valid_n_1 && !lanes.right.Valid;
    bool right_line_change =
        right_line_lost ||
        (lanes.right.Valid && fabsf(lanes.right.A0 - right_line_A0_n_1) > 3.0f);
    if (right_line_lost) {
      AINFO << "eAES MotionControl: right line lost, hold A0=" << right_line_A0_n_1;
    }
    
    if ((state.bsa_steering_active_n_1 && right_line_change ) || active_line_change) {
      // 检测是否返回原车道（压过左侧车道线回到原车道）
      bool returned_to_original = false;
      if (active_line_change) {
        bool left_line_return =
            lanes.left.Valid && fabsf(lanes.left.A0 - left_line_A0_n_1) > 3.0f;
        if (left_line_return) {
          active_line_change = false;
          returned_to_original = true;
        }
      }
      if (active_line_change) {
        center_lane_lat_dist_preview_ = -(lanes.left.Valid ? (left_lat + host.lane_width_m * 0.5f)
                                                : (lanes.right.Valid ? (right_lat + host.lane_width_m * 1.5f): 0.0f));
        center_lane_hdg_preview_ = -(lanes.left.Valid ? left_hdg : (lanes.right.Valid ? right_hdg: 0.0f));
      } else if (!returned_to_original && state.bsa_steering_active_n_1 && right_line_change) {
        active_line_change = true;
        center_lane_lat_dist_preview_ = -(lanes.left.Valid ? (left_lat + host.lane_width_m * 0.5f)
                                                : (lanes.right.Valid ? (right_lat + host.lane_width_m * 1.5f): 0.0f));
        center_lane_hdg_preview_ = -(lanes.left.Valid ? left_hdg : (lanes.right.Valid ? right_hdg: 0.0f));
      }
    }
  }
  if (lanes.left.Valid) {
    left_line_A0_n_1 = lanes.left.A0;
    left_line_valid_n_1 = true;
  }
  if (lanes.right.Valid) {
    right_line_A0_n_1 = lanes.right.A0;
    right_line_valid_n_1 = true;
  }
//   math_utils_.LowPassFilter(center_lane_lat_dist_preview_, center_lane_lat_dist_preview_, 0.7f,
//                             task_period_s);
//   math_utils_.LowPassFilter(center_lane_hdg_preview_, center_lane_hdg_preview_, 0.7f, task_period_s);
//   自车道参考中心线的位置和u角度
  if (state.bsa_steering_active_n_1) {
    active_timer_memory += task_period_s;
    if (active_timer_memory == 0.1f){
    }
  } else {
    active_timer_memory = 0.0f;
    active_line_change = false;
  }
  float active_timer = active_timer_memory;
  // 记录center_lane_lat_dist_preview_初始偏移，使AES转向激活时横向偏差从0开始累积
  if (state.bsa_steering_active_n_1 && !state.bsa_steering_active_n_2) {
      center_lane_lat_dist_preview_init_ = center_lane_lat_dist_preview_;
  } else if (!state.bsa_steering_active_n_1) {
      center_lane_lat_dist_preview_init_ = 0.0f;
  }
  if (state.bsa_steering_active_n_1) {
      center_lane_lat_dist_preview_ = center_lane_lat_dist_preview_ - center_lane_lat_dist_preview_init_;
  }
  float lateral_error = plan.end_state_lat_offset_m - center_lane_lat_dist_preview_;
  if (state.bsa_steering_active_n_1 && !state.bsa_steering_active_n_2) {
      init_ego_heading_ = host.abs_heading;
      ego_heading_diff_ = 0.0f;
  } else if (state.bsa_steering_active_n_1) {
      float diff = host.abs_heading - init_ego_heading_;
      ego_heading_diff_ = math_utils_.NormalizeAngle(diff);
  } else {
      init_ego_heading_ = 0.0f;
      ego_heading_diff_ = 0.0f;
  }
  AINFO << "eAES MotionControl: active_timer=" << active_timer
        << ", preview_dist=" << preview_dist
        << ", lateral_error=" << lateral_error
        << ", hdg_error=" << ego_heading_diff_ * RAD_TO_DEG_F;
  AINFO << "eAES MotionControl: center_lane_lat_dist_preview_=" << center_lane_lat_dist_preview_
        << ", center_lane_hdg_preview_=" << center_lane_hdg_preview_ * RAD_TO_DEG_F;
  debug->set_aes_lat_dist_preview(lateral_error);
  debug->set_aes_hdg_preview(ego_heading_diff_ * RAD_TO_DEG_F);

  const float heading_err_x_table[] = {40, 50, 60, 70, 80, 90, 100, 110, 120};
  const float heading_err_y_table[] = {0.05f, 0.05f,  0.05f,  0.05f, 0.042f,
                                       0.037f, 0.037f, 0.033f, 0.033f};
  int table_size = sizeof(heading_err_x_table) / sizeof(heading_err_x_table[0]);
  float heading_thresh = math_utils_.LinearInterpolation(
      host_speed_mps * 3.6f, heading_err_x_table, heading_err_y_table, table_size);

  bool lateral_error_valid = false;
  if (plan.left_can_avoid && (plan.chosen_direction == 1 || plan.chosen_direction == 3)) {
    lateral_error_valid = lateral_error <= static_cast<float>(config_.kaes_stable_lat_error_threshold());
  } else if (plan.right_can_avoid && (plan.chosen_direction == 2 || plan.chosen_direction == 4)) {
    lateral_error_valid = lateral_error >= -static_cast<float>(config_.kaes_stable_lat_error_threshold());
  }
  bool heading_diff_valid = false;
    if (plan.left_can_avoid && (plan.chosen_direction == 1 || plan.chosen_direction == 3)) {
      heading_diff_valid = ego_heading_diff_ <= static_cast<float>(config_.kaes_stable_head_error_k()) * heading_thresh;
    } else if (plan.right_can_avoid && (plan.chosen_direction == 2 || plan.chosen_direction == 4)) {
      heading_diff_valid = ego_heading_diff_ >= -static_cast<float>(config_.kaes_stable_head_error_k()) * heading_thresh;
    }
  bool steer_angle_valid =
      fabsf(host.steer_angle_deg - state.steering_offset_deg) <=
      static_cast<float>(config_.kaes_stable_steer_error_threshold());
  
  bool stable_cond = (lateral_error_valid && heading_diff_valid && steer_angle_valid && active_timer >= 1.0f);

  AINFO << "eAES MotionControl: lateral_error_valid=" << lateral_error_valid
         << " , heading_diff=" << heading_diff_valid
         << " , steer_angle=" << steer_angle_valid
         << " , active_timer=" << (active_timer >= 1.0f);

  if (stable_cond) {
    stable_timer_memory += task_period_s;
    if (stable_timer_memory > static_cast<float>(config_.kaes_steer_cmplt_delay_buffer()))
      stable_timer_memory = static_cast<float>(config_.kaes_steer_cmplt_delay_buffer());
  } else {
    stable_timer_memory = 0.0f;
  }

  bool stable_cond2 = 
      ((stable_timer_memory >= static_cast<float>(config_.kaes_steer_cmplt_delay_buffer())) &&
      (active_timer > plan.transition_time_s - 0.2f));
  bool stable_cond3 = (active_timer > static_cast<float>(config_.kaes_forced_complete_atv_tim()));
  bool steer_complete = stable_cond2 || stable_cond3;
  state.steer_complete_n_1 = steer_complete;

  AINFO << "eAES MotionControl: steer_complete=" << steer_complete
        << " , active_line_change=" << active_line_change;
  debug->set_aes_steer_complete(steer_complete);

  if (state.bsa_steering_active_n_1) {
    float desired_lat = 0.0f;
    float desired_hdg = 0.0f;
    float desired_lat_rate = 0.0f;
    float desired_curv = 0.0f;
    float preview_time = preview_dist / std::max(host_speed_mps, 0.01f);
    float T_des = active_timer + preview_time;          // 预瞄点对应的规划时间
    EaesAlgorithm::DesiredPathCalculator(plan.link_poly, T_des, plan.transition_time_s,
                          host_speed_mps, desired_lat, desired_hdg, desired_lat_rate, desired_curv);
    AINFO << "eAES MotionControl: desired_lat=" << desired_lat
           << ", desired_hdg=" << desired_hdg * RAD_TO_DEG_F
           << ", desired_lat_rate=" << desired_lat_rate
           << ", desired_curv=" << desired_curv;

    float result_lat_err_raw = desired_lat - center_lane_lat_dist_preview_;
    float result_lat_err = result_lat_err_raw;
    bool jump_held = false;
    bool lat_clamped = false;
    if (plan.left_can_avoid && (plan.chosen_direction == 1 || plan.chosen_direction == 3)) {
      if (has_result_lat_err_n_1 && fabsf(result_lat_err - result_lat_err_n_1) > 2.8f) {
        result_lat_err = result_lat_err_n_1;
        jump_held = true;
      }
      if (result_lat_err_raw < 0.0f) lat_clamped = true;
      result_lat_err = std::max(result_lat_err, 0.0f);
    } else if (plan.right_can_avoid && (plan.chosen_direction == 2 || plan.chosen_direction == 4)) {
      if (has_result_lat_err_n_1 && fabsf(result_lat_err - result_lat_err_n_1) > 2.8f) {
        result_lat_err = result_lat_err_n_1;
        jump_held = true;
      }
      if (result_lat_err_raw > 0.0f) lat_clamped = true;
      result_lat_err = std::min(result_lat_err, 0.0f);
    }
    result_lat_err_n_1 = result_lat_err;
    has_result_lat_err_n_1 = true;
    float result_heading_err = desired_hdg - ego_heading_diff_; //这个也可以这么处理
    AINFO << "eAES MotionControl: result_lat_err=" << result_lat_err
          << ", jump_held=" << jump_held
          << ", result_heading_err=" << result_heading_err * RAD_TO_DEG_F;
    output.steering_angle_deg = pid_controller_.ComputeWithConstraints(plan,
                host, result_lat_err, result_heading_err, ego_heading_diff_, lat_clamped,
                desired_lat_rate, desired_curv, task_period_s, state.steering_offset_deg,
                active_timer, plan.transition_time_s);
  } else {
    output.steering_angle_deg = 0.0f;
    pid_controller_.Reset();
    has_result_lat_err_n_1 = false;
  }

  output.steering_valid = state.bsa_steering_active_n_1;
  ADEBUG << "eAES MotionControl: steering_valid=" << output.steering_valid
         << ", steer_angle=" << output.steering_angle_deg;
  debug->set_aes_control_active(output.steering_valid);
  debug->set_aes_control_angle(output.steering_angle_deg);
}

// Brake and steering arbitration: decide final output between AEB braking and
// AES steering
void EaesAlgorithm::BrakeSteerArbitration(
    AESStateMemory& state, const PlanningOutput& plan,
    const ObjectContext& objects, const HostContext& host,
    const pnc::SafetyOutput& lon_safety_output, float task_period_s, 
    AESOutput& output, pnc::SafetyOutput* const safety) {
    
  (void)task_period_s;
  bool AEB_Active =
      (lon_safety_output.risk_level() == pnc::SafetyOutput::IMMINENT_BRAKE) &&
      ((lon_safety_output.risk_type() == pnc::SafetyOutput::LON_LEAD_VEHICLE_RISK) ||
      (lon_safety_output.risk_type() == pnc::SafetyOutput::LON_SOCIAL_VEHICLE_RISK) ||
      (lon_safety_output.risk_type() == pnc::SafetyOutput::LON_NOT_VEHICLE_RISK));
  float aes_inner_aeb_req_decel = 0.0f;
  bool AEB_Trigger = EaesAlgorithm::IsAEBDecelSufficient(objects.main_target, host.speed_mps, 
    host.front_overhang_m, config_.system_response_time(), -4.0f, aes_inner_aeb_req_decel);
  bool AEB_CanAvoid_fromAEB = EaesAlgorithm::AEBCanAvoidConfirmer(
      static_cast<float>(lon_safety_output.safety_control_debug().aeb_current_distance()),
      static_cast<float>(lon_safety_output.safety_control_debug().d_min()),
      static_cast<float>(config_.kaes_aeb_canavoid_offset_dis()));
  bool AEB_CanAvoid_fromAES = aes_inner_aeb_req_decel >= static_cast<float>(config_.kaes_aeb_canavoid_req_decel());
  bool AEB_CanAvoid = AEB_CanAvoid_fromAEB_n_1 && AEB_CanAvoid_fromAES;

  if (!FLAGS_aes_active_trigger_from_aeb){
    AEB_Active = objects.main_target.TTC <= 5.2f && host.speed_mps >= 5.55f && objects.main_target.VelX_Rel_mps < 0.0f;
    float dummy_decel = 0.0f;
    AEB_Trigger = EaesAlgorithm::IsAEBDecelSufficient(objects.main_target, host.speed_mps, 
      host.front_overhang_m, config_.system_response_time(), -2.5f, dummy_decel);
    AEB_CanAvoid = false;
  }else{
    AINFO << "eAES Arbitration: aeb_d_min= " << static_cast<float>(lon_safety_output.safety_control_debug().d_min())
          << " , aeb_current_distance= " << static_cast<float>(lon_safety_output.safety_control_debug().aeb_current_distance())
          << " , aes_inner_aeb_req_decel= " << aes_inner_aeb_req_decel
          << " , AEB_CanAvoid_fromAEB_n_1= " << AEB_CanAvoid_fromAEB_n_1
          << " , AEB_CanAvoid_fromAEB= " << AEB_CanAvoid_fromAEB
          << " , AEB_CanAvoid_fromAES= " << AEB_CanAvoid_fromAES
          << " , AEB_CanAvoid= " << AEB_CanAvoid;
  }
  bool AES_Active = (state.left_steer_active_n_1 || state.right_steer_active_n_1);
  bool AES_CanAvoid = (plan.left_can_avoid || plan.right_can_avoid); //后续可以再优化一下
  bool SteerComplete = state.steer_complete_n_1;

  // Debugging information for AES arbitration
  if (FLAGS_aes_trigger_debug_mode){
      // 编码 testnum: 个位表示 AEB 能否避撞，十位表示躲避路径方向
      // 个位: 0=AEB不能避撞, 1=AEB能避撞
      int ones_digit = AEB_CanAvoid ? 1 : 0;
      
      // 十位: 0=无躲避路径, 1=左躲避路径, 2=右躲避路径
      int tens_digit = 0;
      if (plan.left_can_avoid) {
        tens_digit = 1;
      } else if (plan.right_can_avoid) {
        tens_digit = 2;
      }
      
      double testnum = static_cast<double>(tens_digit * 10 + ones_digit);
      
      auto debug = safety->mutable_safety_control_debug();
      debug->set_target_obstacle_id(testnum);
      AINFO << "eAES Arbitration: trigger_debug= " << testnum;
  }

  // Arbitration logic based on the current state and conditions
  ArbiState arbi_state = arbi_state_n_1;
  if (!FLAGS_aes_active_trigger_from_aeb){
    switch (arbi_state_n_1) {
      case ArbiState::kInit:
        if (AEB_Active_n_1) {
          if (AEB_Trigger && !AEB_CanAvoid && AES_Active && AES_CanAvoid) {
            arbi_state = ArbiState::kSteer;
          } else {
            arbi_state = ArbiState::kInit;
          }
        } else {
          arbi_state = ArbiState::kInit;
        }
        break;
      case ArbiState::kBrake:
        if (!AEB_Active_n_1) {
          arbi_state = ArbiState::kInit;
        } else {
          arbi_state = ArbiState::kBrake;
        }
        break;
      case ArbiState::kSteer:
        if (SteerComplete || host.speed_mps < 0.1f || !AES_Active) {
          arbi_state = ArbiState::kInit;
        } else {
          arbi_state = ArbiState::kSteer;
        }
        break;
      default:
        arbi_state = ArbiState::kInit;
        break;
    }
  }else{
    switch (arbi_state_n_1) {
      case ArbiState::kInit:
        if (AEB_Active_n_1) {
          if (AEB_Trigger && !AEB_CanAvoid && AES_Active && AES_CanAvoid) {
            arbi_state = ArbiState::kSteer;
          } else {
            arbi_state = ArbiState::kBrake;
          }
        } else {
          arbi_state = ArbiState::kInit;
        }
        break;
      case ArbiState::kBrake:
        if (!AEB_Active_n_1) {
          arbi_state = ArbiState::kInit;
        } else {
          arbi_state = ArbiState::kBrake;
        }
        break;
      case ArbiState::kSteer:
        if (SteerComplete || host.speed_mps < 0.1f || !AES_Active) {
          arbi_state = ArbiState::kInit;
        } else {
          arbi_state = ArbiState::kSteer;
        }
        break;
      default:
        arbi_state = ArbiState::kInit;
        break;
    }
  }



  bool aes_intv = (arbi_state == ArbiState::kSteer);

  bool aeb_intv = (arbi_state == ArbiState::kBrake) || (arbi_state == ArbiState::kInit);

  AINFO << "eAES Arbitration: AEB_Active=" << AEB_Active_n_1 << ", AEB_Trigger=" << AEB_Trigger 
        << ", AEB_CanAvoid=" << AEB_CanAvoid << ", AES_Active=" << AES_Active
        << ", result: " << (arbi_state == ArbiState::kSteer ? "STEER" : (arbi_state == ArbiState::kBrake ? "BRAKE" : "NONE"));
  auto debug = safety->mutable_safety_control_debug();
  debug->set_aes_arbi_state(static_cast<int>(arbi_state));

  arbi_state_n_1 = arbi_state;
  AEB_Active_n_1 = AEB_Active;
  AEB_CanAvoid_fromAEB_n_1 = AEB_CanAvoid_fromAEB;
  output.aes_intervention = aes_intv;
  output.aeb_intervention = aeb_intv;
  output.emergency_steering_required = aes_intv;
  state.bsa_steering_active_n_2 = state.bsa_steering_active_n_1;
  state.bsa_steering_active_n_1 = aes_intv;

  // AES 结束后软回正：从当前 AES 指令逐步收到几何直行，避免控制权切换时方向盘跳变
  if ((!state.bsa_steering_active_n_1) && state.bsa_steering_active_n_2) {
    state.steering_returning_ = true;
    // 几何直行对应执行器角 ≈ offset；本帧 MotionControl 仍算过最后一拍 PID，用其作起点
    const float return_target_deg = state.steering_offset_deg;
    const float start_deg = output.steering_angle_deg;
    steering_return_value_orign = start_deg - return_target_deg;
    steering_return_value = start_deg;
  }
  if (state.steering_returning_) {
    const float return_target_deg = state.steering_offset_deg;
    if (fabsf(steering_return_value_orign) < 1e-3f) {
      output.steering_angle_deg = return_target_deg;
      state.steering_returning_ = false;
      steering_return_value = 0.0f;
      steering_return_value_orign = 0.0f;
    } else {
      output.steering_angle_deg =
          steering_return_value - steering_return_value_orign * 0.2f;
      steering_return_value = output.steering_angle_deg;
      if (fabsf(output.steering_angle_deg - return_target_deg) <=
          fabsf(steering_return_value_orign) * 0.1f) {
        output.steering_angle_deg = return_target_deg;
        state.steering_returning_ = false;
        steering_return_value = 0.0f;
        steering_return_value_orign = 0.0f;
      }
    }
  }
  // ------ 锁存逻辑 ------
  if (output.emergency_steering_required) {
      state.emergency_brake_latched_ = true;
      state.emergency_brake_latched_time_s_ += task_period_s;
  } else {
      if (state.emergency_brake_latched_) {
          state.emergency_brake_latched_time_s_ += task_period_s;
          if (host.speed_mps < 0.05f) {
              state.emergency_brake_latched_ = false;
          }
          if (state.emergency_brake_latched_time_s_ >= 15.0f) {
              state.emergency_brake_latched_ = false;
          }
      }
  }
  if (!state.emergency_brake_latched_) {
      state.emergency_brake_latched_time_s_ = 0.0f;
  }
  output.emergency_brake_required = state.emergency_brake_latched_;
  output.decelerate_isvalid = output.emergency_brake_required;
  if (output.emergency_brake_required) {
      if (state.steering_returning_ || state.bsa_steering_active_n_1) {
          output.brake_deceleration_mps2 = -2.0f;
      } else {
          output.brake_deceleration_mps2 = -4.0f;
      }
  } else {
      output.brake_deceleration_mps2 = 0.0f;
  }

  output.emergency_steering_required = state.emergency_brake_latched_;
  output.steering_rate_dps =  output.emergency_steering_required ? static_cast<float>(config_.kaes_max_steer_rate_dps()) : 0.0f;
  output.steering_valid = output.emergency_steering_required;
}

void EaesAlgorithm::Run(bool inhibit_flg, bool fault_flg, HostContext& host,
                        AES_Line_T& lanes, ObjectContext& objects,
                        AESStateMemory& state, PlanningOutput& plan_out,
                        AESOutput& output,
                        const pnc::SafetyOutput& lon_safety_output,
                        const std::shared_ptr<pnc::EmOccObstacles>& occ_obstacles,
                        pnc::SafetyOutput* const safety, float task_period_s) {

  AdaptorInput(host, lanes, objects, state, safety, task_period_s);

  EnableEvaluation(host, lanes, objects, state, plan_out, occ_obstacles, safety, task_period_s);

  PathPlanning(host, lanes, objects, state, plan_out, plan_out, state, safety, task_period_s);

  InnerStateflow(inhibit_flg, fault_flg, plan_out, objects, state, safety, task_period_s);

  MotionControl(host, lanes, plan_out, state, safety, task_period_s, output);

  BrakeSteerArbitration(state, plan_out, objects, host, lon_safety_output, task_period_s, output, safety);

  ADEBUG << "eAES Algorithm Run end";
}

}  // namespace safety
}  // namespace deepway