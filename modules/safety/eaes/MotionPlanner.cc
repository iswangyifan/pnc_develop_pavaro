/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// MotionPlanner.cc
#include "MotionPlanner.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "common/logger.h"
#include "common/safety_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "eaes/Tools.h"

namespace deepway {
namespace safety {

void MotionPlanner::Init(const SafetyConfig& config) {
    config_ = config;
}
  
float MotionPlanner::Poly(float t, const float p[6]) {
    return ((((p[5]*t + p[4])*t + p[3])*t + p[2])*t + p[1])*t + p[0];
}
float MotionPlanner::PolyDerivative(float t, const float p[6]) {
    return (((5*p[5]*t + 4*p[4])*t + 3*p[3])*t + 2*p[2])*t + p[1];
}

void MotionPlanner::ThreatAssessment(AES_ObjElement_T& obj,
                                     float host_speed_mps, float host_length,
                                     float host_width, float lat_bias_dist,
                                     float lat_steer_time) {
  // ---------- 常量 ----------
  const float kFrontTargetRelVelUpThred   = -22.2f;
  const float kRearTargetRelVelUpThred    = 16.67f;
  const float kRearRangeCloseHost         = -10.0f;
  const float kRearTargetLowRelvelSafeRng = -15.0f;
  const float kRearTargetStationaryBuffer = -4.0f;
  const float kTargetCutinRearBuffer      = -4.0f;
  const float kTargetInZoneSideBuffer     = 0.5f;
  const float kEstimatedHostBrakeAccel    = 5.0f;
  const float kEstimatedInAvoidPathTargetBrakeAccel = 3.0f;
  // ---------- 变量 ----------
  const float host_cv_dist = host_speed_mps * lat_steer_time;

  // ---------- CutInOut 尾部缓冲区检查 ----------
  if (obj.SceneType == AES_SceneType::kCutInOut &&
    obj.Box_RightTop_LongDist > -host_length + kTargetCutinRearBuffer) {
    const float half_width = 0.5f * host_width;
    auto in_range_left = [&](float y) {
        return y >= 0 && y <= lat_bias_dist + half_width + kTargetInZoneSideBuffer;
    };
    auto in_range_right = [&](float y) {
        return y >= lat_bias_dist - half_width - kTargetInZoneSideBuffer && y <= 0;
    };

    bool overlap = false;
    if (lat_bias_dist >= 0) {
      overlap = in_range_left(obj.Box_RightTop_LatDist) ||
                in_range_left(obj.Box_LeftBottom_LatDist);
    } else {
      overlap = in_range_right(obj.Box_LeftBottom_LatDist) ||
                in_range_right(obj.Box_RightTop_LatDist);
    }
    if (overlap) {
      obj.TaFailCheck = 11;
      return;
    }
  }

  // ---------- 是否在规划的避让路径横向范围内 ----------
  const float half_w = 0.5f * host_width;
  const float lo = lat_bias_dist - half_w - kTargetInZoneSideBuffer;
  const float hi = lat_bias_dist + half_w + kTargetInZoneSideBuffer;
  const bool in_avoid_path =
      (obj.SceneType == AES_SceneType::kStationary ||
        obj.SceneType == AES_SceneType::kSameDirection ||
        obj.SceneType == AES_SceneType::kOncoming) &&
      ((obj.Box_RightTop_LatDist >= lo && obj.Box_RightTop_LatDist <= hi) ||
        (obj.Box_LeftBottom_LatDist >= lo && obj.Box_LeftBottom_LatDist <= hi));

  if (!in_avoid_path) {
    obj.TaFailCheck = 0;
    return;
  }

  // ---------- 按场景分发 ----------
  if (obj.SceneType == AES_SceneType::kStationary) {
    CheckStationary(obj, host_speed_mps, host_length,
                    kRearTargetStationaryBuffer, host_cv_dist,
                    kEstimatedHostBrakeAccel);
  } else if (obj.SceneType == AES_SceneType::kOncoming) {
    obj.TaFailCheck = 3;
  } else {
    // SameDirection / CutInOut（未在 CutInOut 分支被捕获时）
    CheckSameDirectionOrCutIn(obj, host_speed_mps, host_length,
                              host_cv_dist, lat_steer_time,
                              kEstimatedHostBrakeAccel,
                              kEstimatedInAvoidPathTargetBrakeAccel,
                              kRearRangeCloseHost,
                              kRearTargetLowRelvelSafeRng,
                              kRearTargetRelVelUpThred,
                              kFrontTargetRelVelUpThred);
  }
}

// ================== 辅助函数实现 ==================

void MotionPlanner::CheckStationary(AES_ObjElement_T& obj,
                                    float host_speed_mps, float host_length,
                                    float rear_buffer, float host_cv_dist,
                                    float host_brake_accel) {
  // 在后方缓冲区且纵向重叠主机
  if ((obj.Box_RightTop_LongDist >= -host_length + rear_buffer &&
                obj.Box_RightTop_LongDist <= 0) ||
              (obj.Box_LeftBottom_LongDist >= -host_length + rear_buffer &&
                obj.Box_LeftBottom_LongDist <= 0)) {
    obj.TaFailCheck = 12;
    return;
  }

  // 前方且在转向距离内或制动距离内
  if (obj.Box_LeftBottom_LongDist > 0 &&
        (obj.Box_LeftBottom_LongDist <= host_cv_dist ||
          (host_speed_mps * host_speed_mps / (2.0f * host_brake_accel) + host_cv_dist)
              >= obj.Box_LeftBottom_LongDist)) {
    float width = fabsf(obj.Box_RightTop_LatDist - obj.Box_LeftBottom_LatDist);
    obj.TaFailCheck = (width > 1.5f) ? 1 : 2;
    return;
  }

  obj.TaFailCheck = 0;
}

void MotionPlanner::CheckSameDirectionOrCutIn(
        AES_ObjElement_T& obj,
        float host_speed_mps, float host_length,
        float host_cv_dist, float lat_steer_time,
        float host_brake_accel, float target_brake_accel,
        float rear_range_close, float rear_low_relvel_safe,
        float rear_relvel_up_thred, float front_relvel_up_thred) {

  auto is_fast_vehicle = [&]() {
    return obj.Type == AES_TargetType::kCar ||
            obj.Type == AES_TargetType::kTricycle ||
            obj.Type == AES_TargetType::kRoadBlock ||
            obj.Type == AES_TargetType::kMotorcycle;
  };

  // Case 1: 后方快速车辆（完全在车后）
  if (obj.Box_RightTop_LongDist <= -host_length && is_fast_vehicle()) {
    if (CheckRearFastVehicle(obj, host_speed_mps, host_length,
                              lat_steer_time, host_cv_dist,
                              rear_range_close, rear_low_relvel_safe,
                              rear_relvel_up_thred)) {
      return;
    }
  }

  // Case 2: 后方 20m 内快速减速或前方快速减速
  if (CheckFastDeceleration(obj, host_length, is_fast_vehicle())) {
    obj.TaFailCheck = 4;
    return;
  }

  // Case 3: 纵向与自车重叠
  if ((-host_length <= obj.Box_RightTop_LongDist && obj.Box_RightTop_LongDist <= 0) ||
      (-host_length <= obj.Box_LeftBottom_LongDist && obj.Box_LeftBottom_LongDist <= 0)) {
    obj.TaFailCheck = 5;
    return;
  }

  // Case 4: 前方目标相对速度过快
  if (obj.Box_LeftBottom_LongDist > 0 &&
      obj.VelX_Rel_mps < front_relvel_up_thred) {
    obj.TaFailCheck = 6;
    return;
  }

  // Case 5: 前方目标在转向距离内
  if (obj.Box_LeftBottom_LongDist > 0 &&
      obj.Box_LeftBottom_LongDist <= host_cv_dist) {
    if (CheckFrontWithinSteerDist(obj, host_speed_mps,
                                  host_cv_dist, lat_steer_time,
                                  host_brake_accel, target_brake_accel)) {
      return;
    }
  }

  // Case 6: 前方目标超出转向距离，但制动后可能碰撞
  if (obj.Box_LeftBottom_LongDist > host_cv_dist) {
      CheckFrontBeyondSteerDist(obj, host_speed_mps,
                                host_cv_dist, lat_steer_time,
                                host_brake_accel);
    return; // 此分支要么设置10，要么0，已经处理完
  }

  obj.TaFailCheck = 0;
}

bool MotionPlanner::CheckRearFastVehicle(
    AES_ObjElement_T& obj,
    float host_speed_mps, float host_length,
    float lat_steer_time, float host_cv_dist,
    float rear_range_close, float rear_low_relvel_safe,
    float rear_relvel_up_thred) {

  (void)host_speed_mps;
  if (obj.VelX_Rel_mps > 0.001f) {
    float dist_after_steer = obj.VelX_Abs_mps * lat_steer_time -
                              host_cv_dist + obj.Box_RightTop_LongDist +
                              host_length;
    float ttc_temp = math_utils_.SafeDivision(
        fabsf(dist_after_steer), fabsf(obj.VelX_Rel_mps), 100.0f);
    if (dist_after_steer >= rear_range_close || ttc_temp < 2.5f) {
      obj.TaFailCheck = 4;
      return true;
    }
  } else if (obj.VelX_Rel_mps < 0.001f &&
              obj.Box_RightTop_LongDist > -host_length + rear_low_relvel_safe) {
    obj.TaFailCheck = 4;
    return true;
  } else if (obj.VelX_Rel_mps > rear_relvel_up_thred) {
    obj.TaFailCheck = 4;
    return true;
  }
  return false;
}

bool MotionPlanner::CheckFastDeceleration(const AES_ObjElement_T& obj,
                                         float host_length, bool is_fast) {
  if (!is_fast) return false;
  return (obj.Box_RightTop_LongDist < -host_length &&
          obj.Box_RightTop_LongDist >= -20.0f &&
          obj.AccelX_Abs_mps2 < -2.0f) ||
          (obj.Box_LeftBottom_LongDist > 0.0f &&
          obj.Box_LeftBottom_LongDist <= 30.0f &&
          obj.AccelX_Abs_mps2 < -2.0f);
}

bool MotionPlanner::CheckFrontWithinSteerDist(
    AES_ObjElement_T& obj,
    float host_speed_mps,
    float host_cv_dist, float lat_steer_time,
    float host_brake_accel, float target_brake_accel) {

  // 先尝试目标减速场景
  float obj_max_decel_time = std::min(
      obj.VelX_Abs_mps / target_brake_accel, lat_steer_time);
  float dist_diff = host_cv_dist -
      (obj.VelX_Abs_mps * obj_max_decel_time -
        0.5f * target_brake_accel * obj_max_decel_time * obj_max_decel_time);

  if (dist_diff >= obj.Box_LeftBottom_LongDist) {
    float width = fabsf(obj.Box_RightTop_LatDist - obj.Box_LeftBottom_LatDist);
    // 根据目标类型和宽度设置 fail code
    if (obj.Type == AES_TargetType::kCar ||
                          (width > 1.5f && (obj.Type == AES_TargetType::kTricycle ||
                          obj.Type == AES_TargetType::kBicycle))) {
      obj.TaFailCheck = 7;
    } else {
      obj.TaFailCheck = 11;
    }
    return true;
  }

  // 否则考虑自车制动
  float host_brake_dist = host_speed_mps * host_speed_mps / (2.0f * host_brake_accel);
  float host_brake_time = host_speed_mps / host_brake_accel;
  float obj_predict_dist = obj.VelX_Abs_mps * (lat_steer_time + host_brake_time) -
          0.5f * target_brake_accel *
          (lat_steer_time + host_brake_time) *
          (lat_steer_time + host_brake_time);

  if (host_brake_dist + host_cv_dist - obj_predict_dist >= obj.Box_LeftBottom_LongDist) {
    float width = fabsf(obj.Box_RightTop_LatDist - obj.Box_LeftBottom_LatDist);
    if (obj.Type == AES_TargetType::kCar ||
        (width > 1.5f && (obj.Type == AES_TargetType::kTricycle ||
                          obj.Type == AES_TargetType::kBicycle))) {
        obj.TaFailCheck = 8;
    } else {
        obj.TaFailCheck = 9;
    }
    return true;
  }

  return false; // 两种假设下均不碰撞，继续后续检查
}

void MotionPlanner::CheckFrontBeyondSteerDist(
    AES_ObjElement_T& obj,
    float host_speed_mps,
    float host_cv_dist, float lat_steer_time,
    float host_brake_accel) {

  float host_brake_dist = host_speed_mps * host_speed_mps / (2.0f * host_brake_accel);
  float host_brake_time = host_speed_mps / host_brake_accel;
  float obj_predict_dist = obj.VelX_Abs_mps * (lat_steer_time + host_brake_time) +
          0.5f * obj.AccelX_Abs_mps2 * (lat_steer_time + host_brake_time) *
          (lat_steer_time + host_brake_time);

  if (host_brake_dist + host_cv_dist - obj_predict_dist >= obj.Box_LeftBottom_LongDist) {
      obj.TaFailCheck = 10;
  } else {
      obj.TaFailCheck = 0;
  }
}

bool MotionPlanner::CheckCollision(
    uint16_t num_points, float task_period_s, float transition_time, float cv_time, 
    const AES_LineElement_T& lane_marker, const float link_poly[6], 
    float end_state_lat_offset, float host_speed_mps, float host_distance_to_fb,
    float host_length, float host_width, const AES_ObjElement_T& target_info,
    bool Target_check, float safety_x, float safety_y) {
  (void)cv_time;

  // ================= 1. 目标定向矩形角点（几何中心 + 航向）再转到车道系 =================
  const float half_l = 0.5f * target_info.Length;
  const float half_w = 0.5f * target_info.Width;
  const float c = cosf(target_info.Angle);
  const float s = sinf(target_info.Angle);
  const float lane_y0 = -lane_marker.A0;
  float obj_lt0_x = target_info.PosnX + half_l * c - half_w * s;
  float obj_lt0_y = lane_y0 + target_info.PosnY + half_l * s + half_w * c;
  float obj_rt0_x = target_info.PosnX + half_l * c + half_w * s;
  float obj_rt0_y = lane_y0 + target_info.PosnY + half_l * s - half_w * c;
  float obj_lb0_x = target_info.PosnX - half_l * c - half_w * s;
  float obj_lb0_y = lane_y0 + target_info.PosnY - half_l * s + half_w * c;
  float obj_rb0_x = target_info.PosnX - half_l * c + half_w * s;
  float obj_rb0_y = lane_y0 + target_info.PosnY - half_l * s - half_w * c;
  ADEBUG << "eAES CheckCollision: obj_lb0=(" << obj_lb0_x << "," << obj_lb0_y
         << ") , obj_rb0=(" << obj_rb0_x << "," << obj_rb0_y
         << ") , obj_lt0=(" << obj_lt0_x << "," << obj_lt0_y
         << ") , obj_rt0=(" << obj_rt0_x << "," << obj_rt0_y;

  // ================= 2. 逐时间步检测 =================
  for (uint16_t j = 1; j <= num_points; ++j) {
    float dt = task_period_s * j;
    // ADEBUG << "eAES CheckCollision: dt=" << dt;

    // --- 3.1 计算未来主车在世界系下的位置和航向 ---
    // 考虑 AES 触发时的 -2 m/s² 减速度，使用匀减速模型
    float aes_decel = 1.8f;
    float host_x = host_speed_mps * dt - 0.5f * aes_decel * dt * dt;
    float lateral_offset = -lane_marker.A0 + MotionPlanner::Poly(dt, link_poly);
    if (dt > transition_time) {
        lateral_offset = end_state_lat_offset;
    }

    float host_y = lateral_offset + ((lane_marker.A3 * host_x + lane_marker.A2) * host_x + lane_marker.A1) * host_x;
    
    // 航向计算也需对应调整
    float host_dy = MotionPlanner::PolyDerivative(dt, link_poly);
    if (dt > transition_time) {
      host_dy = 0.0f;   // 转向完成后横向速度归零
    }

    float host_heading =
        atanf(host_dy / std::max(0.0078125f, host_speed_mps)) +
        (2 * lane_marker.A2 * host_x + 3 * lane_marker.A3 * host_x * host_x);
    if (dt > transition_time) {
        host_heading = atanf(lane_marker.A1 + 2.0f * lane_marker.A2 * host_x 
                         + 3.0f * lane_marker.A3 * host_x * host_x);
    }

    float cos_h = cosf(host_heading), sin_h = sinf(host_heading);

    // --- 2.2 目标在 t=0 车体系（当惯性系）沿自身航向外推 ---
    float target_dx = 0.0f, target_dy = 0.0f;
    if (target_info.MotionState == AES_MotionState::kMoving) {
      const float ch = cosf(target_info.Angle);
      const float sh = sinf(target_info.Angle);
      // const float v_lon =
      //     target_info.VelX_Abs_mps * ch + target_info.VelY_Abs_mps * sh;
      const float v_lon =
          target_info.VelX_Abs_mps * ch + target_info.VelY_Abs_mps * 0.5f * sh; //目标横向速度按 0.5 倍衰减，避免过度预测
      float a_lon =
          target_info.AccelX_Abs_mps2 * ch + target_info.AccelY_Abs_mps2 * sh;
      if (FLAGS_aes_lon_distance_buffer_for_test >= 5 && Target_check) {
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

    // --- 2.3 目标角点未来世界坐标 = 初始世界坐标 + 未来位移 ---
    float obj_lb_future_x = obj_lb0_x + target_dx;
    float obj_lb_future_y = obj_lb0_y + target_dy;
    float obj_rb_future_x = obj_rb0_x + target_dx;
    float obj_rb_future_y = obj_rb0_y + target_dy;
    float obj_lt_future_x = obj_lt0_x + target_dx;
    float obj_lt_future_y = obj_lt0_y + target_dy;
    float obj_rt_future_x = obj_rt0_x + target_dx;
    float obj_rt_future_y = obj_rt0_y + target_dy;

    // --- 2.4 将目标未来世界坐标转换到未来主车车体坐标系 ---
    // 未来主车原点在世界系下为 (host_x, host_y)，航向 host_heading
    // 变换公式（世界 → 车体）：
    //   x_body =  (dx)*cos_h + (dy)*sin_h
    //   y_body = -(dx)*sin_h + (dy)*cos_h
    float dx_lb = obj_lb_future_x - host_x;
    float dy_lb = obj_lb_future_y - host_y;
    float target_lb_x_body =  dx_lb * cos_h + dy_lb * sin_h;
    float target_lb_y_body = -dx_lb * sin_h + dy_lb * cos_h;

    float dx_rb = obj_rb_future_x - host_x;
    float dy_rb = obj_rb_future_y - host_y;
    float target_rb_x_body =  dx_rb * cos_h + dy_rb * sin_h;
    float target_rb_y_body = -dx_rb * sin_h + dy_rb * cos_h;

    float dx_lt = obj_lt_future_x - host_x;
    float dy_lt = obj_lt_future_y - host_y;
    float target_lt_x_body =  dx_lt * cos_h + dy_lt * sin_h;
    float target_lt_y_body = -dx_lt * sin_h + dy_lt * cos_h;

    float dx_rt = obj_rt_future_x - host_x;
    float dy_rt = obj_rt_future_y - host_y;
    float target_rt_x_body =  dx_rt * cos_h + dy_rt * sin_h;
    float target_rt_y_body = -dx_rt * sin_h + dy_rt * cos_h;

    // 2.5 应用安全裕度（修正版）
    // 计算全部四个角点的横向范围，取最小最小值、最大最大值
    float y_min_raw = std::min({target_lb_y_body, target_rb_y_body, target_lt_y_body, target_rt_y_body});
    float y_max_raw = std::max({target_lb_y_body, target_rb_y_body, target_lt_y_body, target_rt_y_body});
    float y_min = y_min_raw - safety_y;
    float y_max = y_max_raw + safety_y;

    // x方向用四个角点取包络再外扩
    float x_min_raw = std::min({target_lb_x_body, target_rb_x_body,
                                target_lt_x_body, target_rt_x_body});
    float x_max_raw = std::max({target_lb_x_body, target_rb_x_body,
                                target_lt_x_body, target_rt_x_body});
    float x_min = x_min_raw - safety_x;
    float x_max = x_max_raw + safety_x;

    // --- 2.6 构建未来主车边界并检测重叠 ---
    // 主车在车体坐标系下的边界（后轴中心为原点）
    float host_x_min = host_distance_to_fb - host_length;
    float host_x_max = host_distance_to_fb;
    float host_y_min = -0.5f * host_width;
    float host_y_max =  0.5f * host_width;

    // 目标边界已由 xmin, xmax, ymin, ymax 给出，直接比较
    bool overlap = !(host_x_max < x_min || host_x_min > x_max ||
                    host_y_max < y_min || host_y_min > y_max);
    if (j == num_points) {
      ADEBUG << "eAES CheckCollision: LAST dt=" << dt << ", j=" << j
             << ", host_speed=" << host_speed_mps
             << ", T=" << transition_time
             << ", world_lat=" << end_state_lat_offset + lane_marker.A0
             << ", host_x=" << host_x << ", host_y=" << host_y
             << ", host_heading=" << host_heading * RAD_TO_DEG_F << " deg";
      ADEBUG << "eAES CheckCollision: LAST ranges"
             << ", safety_x=" << safety_x << ", safety_y=" << safety_y
             << ", obj_x=[" << x_min << ", " << x_max
             << "], obj_y=[" << y_min << ", " << y_max << "]"
             << ", host_x_range=[" << host_x_min << ", " << host_x_max
             << "], host_y_range=[" << host_y_min << ", " << host_y_max << "]";
      ADEBUG << "eAES CheckCollision: LAST target_body"
             << ", lb=(" << target_lb_x_body << "," << target_lb_y_body
             << "), rb=(" << target_rb_x_body << "," << target_rb_y_body
             << "), lt=(" << target_lt_x_body << "," << target_lt_y_body
             << "), rt=(" << target_rt_x_body << "," << target_rt_y_body << ")"
             << ", target_dx=" << target_dx << ", target_dy=" << target_dy;
    }
    if (overlap) {
      ADEBUG << "eAES CheckCollision: COLLISION at dt=" << dt
             << ", j=" << j << "/" << num_points
             << ", host_speed=" << host_speed_mps
             << ", T=" << transition_time
             << ", world_lat=" << end_state_lat_offset + lane_marker.A0
             << ", host_x=" << host_x << ", host_y=" << host_y
             << ", host_heading=" << host_heading * RAD_TO_DEG_F << " deg";
      ADEBUG << "eAES CheckCollision: COLLISION ranges"
             << ", safety_x=" << safety_x << ", safety_y=" << safety_y
             << ", obj_x=[" << x_min << ", " << x_max
             << "], obj_y=[" << y_min << ", " << y_max << "]"
             << ", host_x_range=[" << host_x_min << ", " << host_x_max
             << "], host_y_range=[" << host_y_min << ", " << host_y_max << "]";
      ADEBUG << "eAES CheckCollision: COLLISION target_body"
             << ", lb=(" << target_lb_x_body << "," << target_lb_y_body
             << "), rb=(" << target_rb_x_body << "," << target_rb_y_body
             << "), lt=(" << target_lt_x_body << "," << target_lt_y_body
             << "), rt=(" << target_rt_x_body << "," << target_rt_y_body << ")"
             << ", target_dx=" << target_dx << ", target_dy=" << target_dy;
      return false;
    }
  }
  ADEBUG << "eAES CheckCollision: NO COLLISION, num_points=" << num_points;
  return true;
}

bool MotionPlanner::HasEndStateLateralClearance(
    float end_lat_offset_ego, float host_width,
    const AES_ObjElement_T& target_info, float safety_y) {
  const float half_l = 0.5f * target_info.Length;
  const float half_w = 0.5f * target_info.Width;
  const float c = cosf(target_info.Angle);
  const float s = sinf(target_info.Angle);
  const float y0 = target_info.PosnY;
  const float ys[4] = {
      y0 + half_l * s + half_w * c, y0 + half_l * s - half_w * c,
      y0 - half_l * s + half_w * c, y0 - half_l * s - half_w * c};
  const float tgt_ymin = std::min({ys[0], ys[1], ys[2], ys[3]}) - safety_y;
  const float tgt_ymax = std::max({ys[0], ys[1], ys[2], ys[3]}) + safety_y;
  const float half_host = 0.5f * host_width;
  const float ego_ymin = end_lat_offset_ego - half_host;
  const float ego_ymax = end_lat_offset_ego + half_host;
  const bool overlap = !(ego_ymax < tgt_ymin || ego_ymin > tgt_ymax);
  if (overlap) {
    ADEBUG << "eAES Planner: end-state lat clearance FAIL"
           << " end_offset=" << end_lat_offset_ego
           << " ego_y=[" << ego_ymin << "," << ego_ymax << "]"
           << " tgt_y=[" << tgt_ymin << "," << tgt_ymax << "]"
           << " safety_y=" << safety_y;
  }
  return !overlap;
}

void MotionPlanner::Plan(
    const AES_LineElement_T& lane_marker, float latdistlimit,
    float host_speed_mps, float host_curve_rad,
    float host_length, float host_width, float host_distance_to_fb,
    const AES_ObjElement_T& target_info, uint8_t direction_idx,
    AES_ObjElement_T* objects_info, uint8_t objects_num,
    const FreeSpacePoint* /*free_space_points*/, uint8_t /*fs_points_num*/,
    float task_period_s, float link_poly[6], bool& no_collision,
    float& transition_time, float& end_lat_offset_real, float& base_ttc) {

  no_collision = false;
  transition_time = 0.0f;
  base_ttc = 0.0f;
  float end_state_lat_offset = 0.0f;
 
  // bool can_extend = true;// Flag indicating whether lateral bias can be further increased


  // Iterate over different lateral offsets
  for (uint8_t i = 0; i <= static_cast<uint8_t>(config_.kaes_num_lat_bias()); ++i) {
    ADEBUG << "eAES Planner: i=" << i;
    float lat_bias = static_cast<float>(config_.kaes_lat_bias_step()) * i + static_cast<float>(config_.kaes_min_lat_bias());

    // Calculate final lateral offset relative to lane center based on steering direction
    if (direction_idx == 1) { 
        end_state_lat_offset = -lane_marker.A0 + lat_bias + 0.0f;
      if (end_state_lat_offset  + lane_marker.A0 > latdistlimit) {
      ADEBUG << "eAES Planner: end_state_lat_offset=" << end_state_lat_offset + lane_marker.A0;
        break;
      }
    } else if (direction_idx == 2) { 
        end_state_lat_offset = -lane_marker.A0 - lat_bias - 0.0f;
      if (end_state_lat_offset  + lane_marker.A0 < latdistlimit) {
      ADEBUG << "eAES Planner: end_state_lat_offset=" << end_state_lat_offset + lane_marker.A0;
        break;
      }
    } else if (direction_idx == 3) { 
        end_state_lat_offset = -lane_marker.A0 + lat_bias + 0.5f;
      if (end_state_lat_offset  + lane_marker.A0 > latdistlimit) {
      ADEBUG << "eAES Planner: end_state_lat_offset=" << end_state_lat_offset + lane_marker.A0;
        break;
      }
    } else if (direction_idx == 4) { 
        end_state_lat_offset = -lane_marker.A0 - lat_bias - 0.5f;
      if (end_state_lat_offset  + lane_marker.A0 < latdistlimit) {
      ADEBUG << "eAES Planner: end_state_lat_offset=" << end_state_lat_offset + lane_marker.A0;
        break;
      }
    }
    ADEBUG << "eAES Planner: end_state_lat_offset=" << end_state_lat_offset + lane_marker.A0;
    // Exit early if offset is too large
    if (fabsf(end_state_lat_offset + lane_marker.A0) - static_cast<float>(config_.kaes_min_lat_bias()) > 4.5f)
      break;
    end_lat_offset_real = end_state_lat_offset + lane_marker.A0;
    // Calculate transition time: T = sqrtf(5.773 * lateral_offset / max_lateral_accel)
    // Coefficient 5.773 ≈ 10/√3, derived from quintic polynomial boundary conditions
    // Dynamically adjust max lateral acceleration based on vehicle mass:
    //   heavier vehicle -> lower lateral acceleration -> longer/smoother transition
    float max_lat_accel = static_cast<float>(config_.kaes_max_lat_accel());
    // if (FLAGS_aes_enable_mass_config) {
    //   float vehicle_mass = static_cast<float>(pnc::TruckStateProvider::mass());
    //   if (vehicle_mass > 40000.0f) {        // 40t~49t 重载
    //     max_lat_accel = std::min(max_lat_accel, 2.6f);
    //   } else if (vehicle_mass > 25000.0f) { // 25t~40t 中载
    //     max_lat_accel = std::min(max_lat_accel, 2.8f);
    //   } else if (vehicle_mass > 15000.0f) { // 15t~25t 轻载
    //     max_lat_accel = std::min(max_lat_accel, 3.0f);
    //   }
    //   AINFO << "eAES Planner: vehicle_mass=" << vehicle_mass
    //          << " , max_lat_accel=" << max_lat_accel;
    // }

    transition_time =
        sqrtf(5.773f * fabsf(end_state_lat_offset + lane_marker.A0) /
              max_lat_accel);
    ADEBUG << "eAES Planner: transition_time=" << transition_time;
    if (transition_time <= 0.0f) continue;
    base_ttc = static_cast<float>(config_.kaes_ttc_ratio()) * transition_time;
    if (base_ttc >= target_info.TTC) break;
    // ---------- Threat assessment stage ----------
    // bool threat_fail = true;  // Whether any target is judged dangerous and cannot extend
    // bool threat_extend = true;  // Whether all dangerous targets allow extending lateral bias
    // for (uint8_t idx = 0; idx < objects_num; ++idx) {
    //   if (objects_info[idx].ID != 0 && objects_info[idx].ID != target_info.ID) {
    //     ThreatAssessment(objects_info[idx], host_speed_mps, host_length,
    //                      host_width, end_state_lat_offset + lane_marker.A0,
    //                      transition_time);
    //     uint8_t fail = objects_info[idx].TaFailCheck;
    //     // 0：无威胁（安全）
    //     // 1：前方静止目标（大型/宽体）
    //     // 2：前方静止目标（小型/窄体）
    //     // 3：对向来车（Oncoming）
    //     // 4：后方快速接近 或 快速减速（紧急追尾风险）
    //     // 5：纵向与自车重叠（侧方盲区 / 并排）
    //     // 6：前方目标相对速度过快
    //     // 7：前方目标在转向距离内，目标减速不足（大型/宽体）
    //     // 8：前方目标在转向距离内，需本车全力制动（大型/宽体）
    //     // 9：前方目标在转向距离内，需本车全力制动（小型/窄体）
    //     // 10：前方目标超出转向距离，制动后仍可能碰撞
    //     // 11：Cut-In 尾部入侵 或 前方窄目标避让失败
    //     // 12：后方静止目标入侵尾部缓冲区

    //     ADEBUG << "eAES Planner: Obj_idx=" << idx
    //            << " , TaFailCheck=" << fail;
    //     if (fail == 0) continue;
    //     if (!(fail == 2 || fail == 4 || fail == 9 || fail == 10 || fail == 11 || fail == 12)) {
    //       threat_extend = false;  // Dangerous and cannot extend
    //       threat_fail = false;
    //     } else {
    //       threat_fail = false;  // Dangerous but can extend
    //     }
    //   }
    // }
    // ADEBUG << "eAES Planner: threat_fail=" << threat_fail
    //        << " , threat_extend=" << threat_extend;
    // if (!threat_fail && !threat_extend) break;  // Cannot continue increasing bias
    // if (!threat_fail && threat_extend) continue;  // Current bias not usable, try larger bias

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

    float cv_time =
        (target_info.TTC >= base_ttc) ? (target_info.TTC - base_ttc) : 0.0f;
    // ADEBUG << "eAES Planner: cv_time=" << cv_time;

    // AES 触发时伴随 -1.8 m/s² 减速度，确保碰撞检测覆盖到自车停稳
    float aes_decel = 1.8f;
    float host_stop_time = host_speed_mps / aes_decel;
    float check_duration = std::max(transition_time, host_stop_time);
    uint16_t num_points =
        static_cast<uint16_t>(roundf(check_duration / task_period_s));

    const float safety_x =
        static_cast<float>(config_.kaes_pp_col_check_safety_dis_x());
    const float safety_y =
        static_cast<float>(config_.kaes_pp_col_check_safety_dis_y());
    const float end_offset_ego = end_state_lat_offset + lane_marker.A0;

    // Collision check with main target
    no_collision = CheckCollision(
        num_points, task_period_s, transition_time, cv_time, lane_marker,
        link_poly, end_state_lat_offset, host_speed_mps, host_distance_to_fb, host_length,
        host_width, target_info, true, safety_x, safety_y);
    if (no_collision) {
      no_collision = HasEndStateLateralClearance(end_offset_ego, host_width,
                                                 target_info, safety_y);
    }
    ADEBUG << "eAES Planner: no_collision1= " << no_collision;
    if (!no_collision) continue;
    // Check all other obstacles
    if (config_.kaes_neighbor_lane_obj_enable()) {
      for (uint8_t idx = 0; idx < objects_num; ++idx) {
        if (objects_info[idx].ID != 0 && objects_info[idx].ID != target_info.ID) {
          no_collision = CheckCollision(
              num_points, task_period_s, transition_time, cv_time, lane_marker,
              link_poly, end_state_lat_offset, host_speed_mps, host_distance_to_fb, host_length,
              host_width, objects_info[idx], false, safety_x, safety_y);
          if (no_collision) {
            no_collision = HasEndStateLateralClearance(
                end_offset_ego, host_width, objects_info[idx], safety_y);
          }
          ADEBUG << "eAES Planner: no_collision2= " << no_collision;
          if (!no_collision) break;
        }
      }
    }
    // ========== New: Print when collision-free path is found ==========
    if (no_collision) {
      ADEBUG << "eAES Planner: dir=" << (direction_idx == 1 ? "innerLEFT" : direction_idx == 2 ? "innerRIGHT" : direction_idx == 3 ? "LEFT" : "RIGHT")
          << ", T=" << transition_time
          << ", end_offset=" << end_state_lat_offset + lane_marker.A0
          << ", base_TTC=" << base_ttc;
      break;
    }
  }
  if (!no_collision) {
    ADEBUG << "eAES Planner: no collision-free path for dir="
           << (direction_idx == 1 ? "innerLEFT" : direction_idx == 2 ? "innerRIGHT" : direction_idx == 3 ? "LEFT" : "RIGHT");
  }
}
}  // namespace safety
}  // namespace deepway