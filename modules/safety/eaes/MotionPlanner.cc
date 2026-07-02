/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// MotionPlanner.cc
#include "MotionPlanner.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "common/logger.h"
#include "eaes/Tools.h"

namespace deepway {
namespace safety {

void MotionPlanner::ThreatAssessment(AES_ObjElement_T& obj,
                                     float host_speed_mps, float host_length,
                                     float host_width, float lat_bias_dist,
                                     float lat_steer_time) {

  const float front_target_relvel_upthred = -22.2f;  
  const float rear_target_relvel_upthred = 16.67f;  
  const float rear_range_close_host = -10.0f; 
  const float rear_target_low_relvel_safe_range = -15.0f; 
  const float rear_target_stationary_buffer = -4.0f; 
  const float target_cutin_rear_buffer = -4.0f;
  const float target_in_zone_side_buffer = 0.5f;
  const float estimated_host_brake_accel = 5.0f;
  const float estimated_in_avoid_path_target_brake_accel = 3.0f;

  float host_cv_dist =
      host_speed_mps * lat_steer_time;

  // ---- Scenario: CutInOut and target is within the buffer zone behind the host ----
  if (obj.SceneType == AES_SceneType::kCutInOut &&
      obj.Box_RightTop_LongDist > -host_length + target_cutin_rear_buffer) {
    bool overlap_left =
        (lat_bias_dist >= 0 &&
         ((0 <= obj.Box_RightTop_LatDist &&
           obj.Box_RightTop_LatDist <= lat_bias_dist + 0.5f * host_width +
                                           target_in_zone_side_buffer) ||
          (0 <= obj.Box_LeftBottom_LatDist &&
           obj.Box_LeftBottom_LatDist <= lat_bias_dist + 0.5f * host_width +
                                             target_in_zone_side_buffer)));
    bool overlap_right =
        (lat_bias_dist < 0 &&
         ((lat_bias_dist - 0.5f * host_width - target_in_zone_side_buffer <=
               obj.Box_LeftBottom_LatDist &&
           obj.Box_LeftBottom_LatDist <= 0) ||
          (lat_bias_dist - 0.5f * host_width - target_in_zone_side_buffer <=
               obj.Box_RightTop_LatDist &&
           obj.Box_RightTop_LatDist <= 0)));
    if (overlap_left || overlap_right) {
      obj.TaFailCheck = 11; 
      return;
    }
  }

  // ---- Determine whether the target is within the planned evasive path region ----
  bool in_avoid_path = false;
  if ((obj.SceneType == AES_SceneType::kStationary ||
       obj.SceneType == AES_SceneType::kSameDirection ||
       obj.SceneType == AES_SceneType::kOncoming) &&
      ((lat_bias_dist - 0.5f * host_width - target_in_zone_side_buffer <=
            obj.Box_RightTop_LatDist &&
        obj.Box_RightTop_LatDist <=
            lat_bias_dist + 0.5f * host_width + target_in_zone_side_buffer) ||
       (lat_bias_dist - 0.5f * host_width - target_in_zone_side_buffer <=
            obj.Box_LeftBottom_LatDist &&
        obj.Box_LeftBottom_LatDist <=
            lat_bias_dist + 0.5f * host_width + target_in_zone_side_buffer))) {
    in_avoid_path = true;
  }

  if (!in_avoid_path) {
    obj.TaFailCheck = 0;
    return;
  }

  // ---- Handle separately according to scene type ----
  if (obj.SceneType == AES_SceneType::kStationary) {
    if ((obj.Box_RightTop_LongDist >=
             -host_length + rear_target_stationary_buffer &&
         obj.Box_RightTop_LongDist <= 0) ||
        (obj.Box_LeftBottom_LongDist >=
             -host_length + rear_target_stationary_buffer &&
         obj.Box_LeftBottom_LongDist <= 0)) {
      obj.TaFailCheck = 12;
      return;
    }
    if (obj.Box_LeftBottom_LongDist > 0 &&
        (obj.Box_LeftBottom_LongDist <= host_cv_dist ||
         ((host_speed_mps * host_speed_mps / (2 * estimated_host_brake_accel) +
           host_cv_dist) >= obj.Box_LeftBottom_LongDist))) {
      float width =
          fabsf(obj.Box_RightTop_LatDist - obj.Box_LeftBottom_LatDist);
      obj.TaFailCheck = (width > 1.5f) ? 1 : 2; 
      return;
    }
    obj.TaFailCheck = 0;
    return;
  } else if (obj.SceneType == AES_SceneType::kOncoming) {
    obj.TaFailCheck = 3;
    return;
  } else { 
    bool is_fast_vehicle = (obj.Type == AES_TargetType::kCar ||
                            obj.Type == AES_TargetType::kTricycle ||
                            obj.Type == AES_TargetType::kRoadBlock ||
                            obj.Type == AES_TargetType::kMotorcycle);

    // Case 1: Target behind the host's rear bumper and is a fast vehicle
    if (obj.Box_RightTop_LongDist <= -host_length && is_fast_vehicle) {
      if (obj.VelX_Rel_mps > 0.001f) {
        float dist_after_steer = obj.VelX_Abs_mps * lat_steer_time -
                                 host_cv_dist + obj.Box_RightTop_LongDist +
                                 host_length;
        float ttc_temp = math_utils_.SafeDivision(
            fabsf(dist_after_steer), fabsf(obj.VelX_Rel_mps), 100.0f);
        if (dist_after_steer >= rear_range_close_host || ttc_temp < 2.5f) {
          obj.TaFailCheck = 4;
          return;
        }
      } else if (obj.VelX_Rel_mps < 0.001f &&
                 obj.Box_RightTop_LongDist >
                     -host_length + rear_target_low_relvel_safe_range) {
        obj.TaFailCheck = 4;
        return;
      } else if (obj.VelX_Rel_mps > rear_target_relvel_upthred) {
        obj.TaFailCheck = 4;
        return;
      }
    }

    // Case 2: Target within 20m behind the host with deceleration greater than 2 m/s²
    if (((obj.Box_RightTop_LongDist < -host_length &&
          obj.Box_RightTop_LongDist >= -20.0f && obj.AccelX_Abs_mps2 < -2.0f) ||
         (obj.Box_LeftBottom_LongDist > 0 && obj.AccelX_Abs_mps2 < -2.0f)) &&
        is_fast_vehicle) {
      obj.TaFailCheck = 4;
      return;
    }

    // Case 3: Target longitudinally overlaps with host (within host length range)
    if ((-host_length <= obj.Box_RightTop_LongDist &&
         obj.Box_RightTop_LongDist <= 0) ||
        (-host_length <= obj.Box_LeftBottom_LongDist &&
         obj.Box_LeftBottom_LongDist <= 0)) {
      obj.TaFailCheck = 5;
      return;
    }

    // Case 4: Leading target relative speed below -80 km/h (fast approaching)
    if (obj.Box_LeftBottom_LongDist > 0 &&
        obj.VelX_Rel_mps < front_target_relvel_upthred) {
      obj.TaFailCheck = 6;
      return;
    }

    // Case 5: Target ahead of host and within steering distance range
    if (obj.Box_LeftBottom_LongDist > 0 &&
        obj.Box_LeftBottom_LongDist <= host_cv_dist) {
      float obj_max_decel_time = std::min(
          obj.VelX_Abs_mps / estimated_in_avoid_path_target_brake_accel,
          lat_steer_time);
      float dist_diff =
          host_cv_dist - (obj.VelX_Abs_mps * obj_max_decel_time -
                          0.5f * estimated_in_avoid_path_target_brake_accel *
                              obj_max_decel_time * obj_max_decel_time);
      if (dist_diff >= obj.Box_LeftBottom_LongDist) {
        float width =
            fabsf(obj.Box_RightTop_LatDist - obj.Box_LeftBottom_LatDist);
        if (obj.Type == AES_TargetType::kCar ||
            (width > 1.5f && (obj.Type == AES_TargetType::kTricycle ||
                              obj.Type == AES_TargetType::kBicycle))) {
          obj.TaFailCheck = 7;
        } else {
          obj.TaFailCheck = 11;
        }
        return;
      } else {
        float host_brake_dist = host_speed_mps * host_speed_mps /
                                (2.0f * estimated_host_brake_accel);
        float host_brake_time = host_speed_mps / estimated_host_brake_accel;
        float obj_predict_dist =
            obj.VelX_Abs_mps * (lat_steer_time + host_brake_time) -
            0.5f * estimated_in_avoid_path_target_brake_accel *
                (lat_steer_time + host_brake_time) *
                (lat_steer_time + host_brake_time);
        if (host_brake_dist + host_cv_dist - obj_predict_dist >=
            obj.Box_LeftBottom_LongDist) {
          float width =
              fabsf(obj.Box_RightTop_LatDist - obj.Box_LeftBottom_LatDist);
          if (obj.Type == AES_TargetType::kCar ||
              (width > 1.5f && (obj.Type == AES_TargetType::kTricycle ||
                                obj.Type == AES_TargetType::kBicycle))) {
            obj.TaFailCheck = 8;
          } else {
            obj.TaFailCheck = 9;
          }
          return;
        }
      }
    }

    // Case 6: Target is farther ahead after steering completes
    if (obj.Box_LeftBottom_LongDist > host_cv_dist) {
      float host_brake_dist =
          host_speed_mps * host_speed_mps / (2.0f * estimated_host_brake_accel);
      float host_brake_time = host_speed_mps / estimated_host_brake_accel;
      float obj_predict_dist =
          obj.VelX_Abs_mps * (lat_steer_time + host_brake_time) +
          0.5f * obj.AccelX_Abs_mps2 * (lat_steer_time + host_brake_time) *
              (lat_steer_time + host_brake_time);
      if (host_brake_dist + host_cv_dist - obj_predict_dist >=
          obj.Box_LeftBottom_LongDist) {
        obj.TaFailCheck = 10;
        return;
      }
    }

    obj.TaFailCheck = 0; 
  }
}

bool MotionPlanner::CheckCollision(
    uint16_t num_points, float task_period_s,
    float lat_dist_to_lane, 
    float cv_time, const AES_LineElement_T& lane_marker,
    const float link_poly[6], float host_speed_mps, float host_distance_to_fb,
    float host_length, float host_width, const AES_ObjElement_T& target_info,
    float safety_x, float safety_y) {

  // ================= 1. 计算当前（t=0）主车初始位姿（在世界车道坐标系下） =================
  // 车道中心线模型：y = A0 + A1*x + A2*x^2 + A3*x^3
  // 当前主车在车道线上的投影 x=0，横向偏移 l0 = -A0（与 Plan 函数中 l0 的定义一致）
  // float l0 = -lane_marker.A0;
  // 初始航向角：车道切线方向的角度（假设车辆完美沿车道线行驶）
  float host_heading0 = atanf(lane_marker.A1);

  // ================= 2. 计算目标当前两个角点（LB, RT）在世界坐标系下的坐标 =================
  // 注意：LongDist / LatDist 是在当前主车车体坐标系下的坐标
  // 主车车体系：X 向前，Y 向左；当前主车原点在世界系下的坐标设为 (0, l0)
  float cos_h0 = cosf(host_heading0);
  float sin_h0 = sinf(host_heading0);

  // 目标左下角点（Box_LeftBottom）
  float obj_lb0_x = 0.0f + target_info.Box_LeftBottom_LongDist * cos_h0
                    - target_info.Box_LeftBottom_LatDist * sin_h0;
  float obj_lb0_y = lat_dist_to_lane + target_info.Box_LeftBottom_LongDist * sin_h0
                    + target_info.Box_LeftBottom_LatDist * cos_h0;

  // 目标右上角点（Box_RightTop）
  float obj_rt0_x = 0.0f + target_info.Box_RightTop_LongDist * cos_h0
                    - target_info.Box_RightTop_LatDist * sin_h0;
  float obj_rt0_y = lat_dist_to_lane + target_info.Box_RightTop_LongDist * sin_h0
                    + target_info.Box_RightTop_LatDist * cos_h0;

  // ================= 3. 逐时间步检测 =================
  for (uint16_t j = 1; j <= num_points; ++j) {
    float dt = task_period_s * j;

    // --- 3.1 计算未来主车在世界系下的位置和航向 ---
    float host_x = host_speed_mps * (cv_time + dt);
    float host_y =
        ((((link_poly[5] * dt + link_poly[4]) * dt + link_poly[3]) * dt +
          link_poly[2]) * dt + link_poly[1]) * dt +
        link_poly[0] +
        ((lane_marker.A3 * host_x + lane_marker.A2) * host_x + lane_marker.A1) * host_x;

    float host_dy =
        (((5 * link_poly[5] * dt + 4 * link_poly[4]) * dt + 3 * link_poly[3]) * dt +
         2 * link_poly[2]) * dt + link_poly[1];
    float host_heading =
        host_dy / std::max(0.0078125f, host_speed_mps) +
        (2 * lane_marker.A2 * host_x + 3 * lane_marker.A3 * host_x * host_x);
    float cos_h = cosf(host_heading), sin_h = sinf(host_heading);

    // --- 3.2 计算目标未来的世界位移（世界坐标系下） ---
    float target_dx = 0.0f, target_dy = 0.0f;
    if (target_info.MotionState == AES_MotionState::kMoving) {
      float t_total = cv_time + dt;
      target_dx = target_info.VelX_Abs_mps * t_total +
                  0.5f * target_info.AccelX_Abs_mps2 * t_total * t_total;
      target_dy = target_info.VelY_Abs_mps * t_total +
                  0.5f * target_info.AccelY_Abs_mps2 * t_total * t_total;
    }

    // --- 3.3 目标角点未来世界坐标 = 初始世界坐标 + 未来位移 ---
    float obj_lb_future_x = obj_lb0_x + target_dx;
    float obj_lb_future_y = obj_lb0_y + target_dy;
    float obj_rt_future_x = obj_rt0_x + target_dx;
    float obj_rt_future_y = obj_rt0_y + target_dy;

    // --- 3.4 将目标未来世界坐标转换到未来主车车体坐标系 ---
    // 未来主车原点在世界系下为 (host_x, host_y)，航向 host_heading
    // 变换公式（世界 → 车体）：
    //   x_body =  (dx)*cos_h + (dy)*sin_h
    //   y_body = -(dx)*sin_h + (dy)*cos_h
    float dx_lb = obj_lb_future_x - host_x;
    float dy_lb = obj_lb_future_y - host_y;
    float target_lb_x_body =  dx_lb * cos_h + dy_lb * sin_h;
    float target_lb_y_body = -dx_lb * sin_h + dy_lb * cos_h;

    float dx_rt = obj_rt_future_x - host_x;
    float dy_rt = obj_rt_future_y - host_y;
    float target_rt_x_body =  dx_rt * cos_h + dy_rt * sin_h;
    float target_rt_y_body = -dx_rt * sin_h + dy_rt * cos_h;

    // --- 3.5 应用安全裕度，得到扩展后的目标矩形（在车体坐标系下）---
    float lb_x = target_lb_x_body - safety_x;
    float lb_y = target_lb_y_body - safety_y;
    float rt_x = target_rt_x_body + safety_x;
    float rt_y = target_rt_y_body + safety_y;

    float xmin = std::min(lb_x, rt_x);
    float xmax = std::max(lb_x, rt_x);
    float ymin = std::min(lb_y, rt_y);
    float ymax = std::max(lb_y, rt_y);
    float target_rect[8] = {xmin, ymax, xmax, ymax, xmin, ymin, xmax, ymin};

    // --- 3.6 构建未来主车矩形（在车体坐标系下）---
    // 主车车体系原点通常在后轴中心，本代码使用 distance_to_fb 作为前向参考点
    // 角点顺序: FL, FR, RL, RR
    float fl_x_body = host_distance_to_fb;
    float fl_y_body = 0.5f * host_width;
    float fr_x_body = host_distance_to_fb;
    float fr_y_body = -0.5f * host_width;
    float rl_x_body = host_distance_to_fb - host_length;
    float rl_y_body = 0.5f * host_width;
    float rr_x_body = host_distance_to_fb - host_length;
    float rr_y_body = -0.5f * host_width;
    float host_rect[8] = {fl_x_body, fl_y_body, fr_x_body, fr_y_body,
                          rl_x_body, rl_y_body, rr_x_body, rr_y_body};

    // ADEBUG << "eAES CheckCollision: dt=" << dt
    //        << " , host_rect_fl=(" << fl_x_body << "," << fl_y_body << ")"
    //        << " , fr=(" << fr_x_body << "," << fr_y_body << ")"
    //        << " , rl=(" << rl_x_body << "," << rl_y_body << ")"
    //        << " , rr=(" << rr_x_body << "," << rr_y_body << ")";
    // ADEBUG << "eAES CheckCollision: target_dx=" << target_dx
    //        << " , target_dy=" << target_dy
    //        << " , target_rect= xmin=" << xmin << " ymax=" << ymax
    //        << " xmax=" << xmax << " ymin=" << ymin;
    if (RectCollisionDetector::IsRectOverlap(host_rect, target_rect)) {
      return false;
    }
  }
  return true;
}

void MotionPlanner::Plan(
    const AES_LineElement_T& lane_marker, float latdistlimit,
    const CalibrationParams& cal, float host_speed_mps, float host_curve_rad,
    float host_length, float host_width, float host_distance_to_fb,
    const AES_ObjElement_T& target_info, uint8_t direction_idx,
    AES_ObjElement_T* objects_info, uint8_t objects_num,
    const FreeSpacePoint* /*free_space_points*/, uint8_t /*fs_points_num*/,
    float task_period_s, float link_poly[6], bool& no_collision,
    float& transition_time, float& end_state_lat_offset, float& base_ttc) {

  no_collision = false;
  transition_time = 0.0f;
  end_state_lat_offset = 0.0f;
  base_ttc = 0.0f;
  bool can_extend = true;// Flag indicating whether lateral bias can be further increased

  // Pre-calculate target lateral movement distance (only valid for cross or oncoming scenarios)
  float target_lat_move_dist = 0.0f;
  if (target_info.SceneType == AES_SceneType::kCross ||
      target_info.SceneType == AES_SceneType::kOncoming) {
    if (target_info.Type == AES_TargetType::kPedestrian ||
        target_info.Type == AES_TargetType::kBicycle) {
      target_lat_move_dist = target_info.VelY_Abs_mps * target_info.TTC;
    } else {
      if (fabsf(target_info.AccelY_Abs_mps2) > 0.1f) {
        target_lat_move_dist = target_info.VelY_Abs_mps * target_info.TTC +
                               0.5f * target_info.AccelY_Abs_mps2 *
                                   target_info.TTC * target_info.TTC;
      } else {
        target_lat_move_dist = target_info.VelY_Abs_mps * target_info.TTC;
      }
    }
  }

  // Iterate over different lateral offsets
  for (uint8_t i = 0; i <= cal.k_Num_LatBias; ++i) {
    ADEBUG << "eAES Planner: i=" << i;
    float lat_bias = cal.k_latBiasStep * i + cal.k_Min_LatBias;

    // Calculate final lateral offset relative to lane center based on steering direction
    if (direction_idx == 1) { 
      if (target_info.SceneType == AES_SceneType::kCross) {
        end_state_lat_offset =
            -lane_marker.A0 +
            1.25f * (target_info.Box_LeftBottom_LatDist + target_lat_move_dist +
                     0.5f * host_width) +
            lat_bias;
      } else {
        end_state_lat_offset =
            -lane_marker.A0 + target_info.Box_LeftBottom_LatDist +
            target_lat_move_dist + 0.5f * host_width + lat_bias;
      }
      if (end_state_lat_offset > latdistlimit) {
      ADEBUG << "eAES Planner: end_state_lat_offset=" << end_state_lat_offset;
        break;
      }  // Exceeds limit, exit iteration
    } else { 
      if (target_info.SceneType == AES_SceneType::kCross) {
        end_state_lat_offset =
            -lane_marker.A0 +
            1.25f * (target_info.Box_RightTop_LatDist + target_lat_move_dist -
                     0.5f * host_width) -
            lat_bias;
      } else {
        end_state_lat_offset =
            -lane_marker.A0 + target_info.Box_RightTop_LatDist -
            0.5f * host_width + target_lat_move_dist - lat_bias;
      }
      if (end_state_lat_offset < latdistlimit) {
      ADEBUG << "eAES Planner: end_state_lat_offset=" << end_state_lat_offset;
        break;
      }
    }
    ADEBUG << "eAES Planner: end_state_lat_offset=" << end_state_lat_offset;
    // Exit early if offset is too large
    if (fabsf(end_state_lat_offset + lane_marker.A0) - cal.k_Min_LatBias > 4.5f)
      break;

    // Calculate transition time: T = sqrtf(5.773 * lateral_offset / max_lateral_accel)
    // Coefficient 5.773 ≈ 10/√3, derived from quintic polynomial boundary conditions
    transition_time =
        sqrtf(5.773f * fabsf(end_state_lat_offset + lane_marker.A0) /
              cal.k_MaxLatAccel);
    if (transition_time <= 0.0f) continue;
    ADEBUG << "eAES Planner: transition_time=" << transition_time;
    // ---------- Threat assessment stage ----------
    bool threat_fail = true;  // Whether any target is judged dangerous and cannot extend
    bool threat_extend = true;  // Whether all dangerous targets allow extending lateral bias
    for (uint8_t idx = 0; idx < objects_num; ++idx) {
      if (objects_info[idx].ID != 0 && objects_info[idx].ID != target_info.ID) {
        ThreatAssessment(objects_info[idx], host_speed_mps, host_length,
                         host_width, end_state_lat_offset + lane_marker.A0,
                         transition_time);
        uint8_t fail = objects_info[idx].TaFailCheck;
        ADEBUG << "eAES Planner: Obj_idx=" << idx;
        ADEBUG << "eAES Planner: fail_num=" << fail;
        if (fail == 0) continue;
        if (!(fail == 2 || fail == 9 || fail == 10 || fail == 11)) {
          threat_extend = false;  // Dangerous and cannot extend
          threat_fail = false;
        } else {
          threat_fail = false;  // Dangerous but can extend
        }
      }
    }
    ADEBUG << "eAES Planner: threat_fail=" << threat_fail;
    ADEBUG << "eAES Planner: threat_extend=" << threat_extend;
    if (!threat_fail && !threat_extend) break;  // Cannot continue increasing bias
    if (!threat_fail && threat_extend)
      continue;  // Current bias not usable, try larger bias

    //---------- Calculate quintic polynomial coefficients ----------
    float l0 = -lane_marker.A0;
    float dl0 = host_speed_mps * sinf(-lane_marker.A1); 
    float ddl0 = (host_curve_rad - 2 * lane_marker.A2) * host_speed_mps *
                 host_speed_mps; 
    float l_end = end_state_lat_offset; 
    float T = std::max(transition_time, 1e-3f);
    float T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;

    link_poly[0] = l0;
    link_poly[1] = dl0;
    link_poly[2] = ddl0 / 2.0f;
    link_poly[3] = math_utils_.SafeDivision(10.0f * l_end, T3, 0.0f) -
                   math_utils_.SafeDivision(10.0f * l0, T3, 0.0f) -
                   math_utils_.SafeDivision(6.0f * dl0, T2, 0.0f) -
                   math_utils_.SafeDivision(3.0f * ddl0, 2.0f * T, 0.0f);
    link_poly[4] = math_utils_.SafeDivision(3.0f * ddl0, 2.0f * T2, 0.0f) +
                   math_utils_.SafeDivision(8.0f * dl0, T3, 0.0f) +
                   math_utils_.SafeDivision(15.0f * l0, T4, 0.0f) -
                   math_utils_.SafeDivision(15.0f * l_end, T4, 0.0f);
    link_poly[5] = math_utils_.SafeDivision(6.0f * l_end, T5, 0.0f) -
                   math_utils_.SafeDivision(6.0f * l0, T5, 0.0f) -
                   math_utils_.SafeDivision(3.0f * dl0, T4, 0.0f) -
                   math_utils_.SafeDivision(ddl0, 2.0f * T3, 0.0f);

    uint16_t num_points =
        static_cast<uint16_t>(roundf(transition_time / task_period_s));
    if (num_points > 0) {
      base_ttc = cal.k_TTC_Ratio * transition_time;
      float cv_time =
          (target_info.TTC >= base_ttc) ? (target_info.TTC - base_ttc) : 0.0f;
      ADEBUG << "eAES Planner: cv_time=" << cv_time;
      // Collision check with main target
      no_collision = CheckCollision(
          num_points, task_period_s, -lane_marker.A0, cv_time, lane_marker,
          link_poly, host_speed_mps, host_distance_to_fb, host_length,
          host_width, target_info, 0.0f, 0.0f);
      ADEBUG << "eAES Planner: no_collision1= " << no_collision;
      if (!no_collision) continue;
      // Check all other obstacles
      for (uint8_t idx = 0; idx < objects_num; ++idx) {
        if (objects_info[idx].ID != 0 &&
            objects_info[idx].ID != target_info.ID) {
          float width = fabsf(objects_info[idx].Box_RightTop_LatDist -
                              objects_info[idx].Box_LeftBottom_LatDist);
          if (target_info.Type == AES_TargetType::kCar ||
              target_info.Type == AES_TargetType::kMotorcycle ||
              ((target_info.Type == AES_TargetType::kTricycle ||
                target_info.Type == AES_TargetType::kBicycle) &&
               width > 1.5f)) {
            can_extend = false;
          } else {
            can_extend = true;
          }
          no_collision = CheckCollision(
              num_points, task_period_s, -lane_marker.A0, cv_time, lane_marker,
              link_poly, host_speed_mps, host_distance_to_fb, host_length,
              host_width, objects_info[idx],
              cal.kf32_AES_PP_ColCheckSafetyDis_x,
              cal.kf32_AES_PP_ColCheckSafetyDis_y);
          ADEBUG << "eAES Planner: no_collision2= " << no_collision;
          if (!no_collision) break;
        }
      }
    }

    // ========== New: Print when collision-free path is found ==========
    if (no_collision) {
      ADEBUG << "eAES Planner: dir=" << (direction_idx == 1 ? "LEFT" :
      "RIGHT")
          << ", T=" << transition_time
          << ", end_offset=" << end_state_lat_offset
          << ", base_TTC=" << base_ttc;
    }

    // If current path is collision-free, or if it has collision but cannot further increase bias, end search
    if (no_collision || (!no_collision && !can_extend)) break;
  }

  if (!no_collision) {
    ADEBUG << "eAES Planner: no collision-free path for dir="
          << (direction_idx == 1 ? "LEFT" : "RIGHT");
  }
}

}  // namespace safety
}  // namespace deepway