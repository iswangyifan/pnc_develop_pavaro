/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// ObjectsExtract.cc
#include "ObjectsExtract.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "common/logger.h"
#include "common/safety_gflags.h"
#include "eaes/Tools.h"

namespace deepway {
namespace safety {

void ObjectsExtractor::Init(const SafetyConfig& config) {
    config_ = config;
}

// Convert target rear-bumper coordinates to geometric center in host vehicle frame.
// fusion Posn is already center; this helper is kept for rear-referenced inputs.
void ObjectsExtractor::RearToVCS(float pos_x, float pos_y, float angle,
                                 float length, float& long_dist,
                                 float& lat_dist) {
  long_dist = pos_x + 0.5f * length * cosf(angle);
  lat_dist = pos_y + 0.5f * length * sinf(angle);
}

// Calculate the four corner points of the target projected rectangle and extract the min/max boundaries
void ObjectsExtractor::GetProjectRectCoord(const AES_ObjElement_T& target,
                                           float& pro_left_long,
                                           float& pro_left_lat,
                                           float& pro_right_long,
                                           float& pro_right_lat) {
  // Posn is geometric center. Corners: ±half_l along heading, ±half_w laterally.
  const float half_l = 0.5f * target.Length;
  const float half_w = 0.5f * target.Width;
  const float c = cosf(target.Angle);
  const float s = sinf(target.Angle);
  float fl_x = target.PosnX + half_l * c - half_w * s;
  float fl_y = target.PosnY + half_l * s + half_w * c;
  float fr_x = target.PosnX + half_l * c + half_w * s;
  float fr_y = target.PosnY + half_l * s - half_w * c;
  float rl_x = target.PosnX - half_l * c - half_w * s;
  float rl_y = target.PosnY - half_l * s + half_w * c;
  float rr_x = target.PosnX - half_l * c + half_w * s;
  float rr_y = target.PosnY - half_l * s - half_w * c;

  // Extract rectangle boundaries (left/right by longitudinal min/max, top/bottom by lateral max/min)
  pro_left_long = std::min({fl_x, fr_x, rl_x, rr_x});
  pro_left_lat = std::max({fl_y, fr_y, rl_y, rr_y});
  pro_right_long = std::max({fl_x, fr_x, rl_x, rr_x});
  pro_right_lat = std::min({fl_y, fr_y, rl_y, rr_y});
}

// Determine motion state (stationary/moving) based on target absolute velocity
AES_MotionState ObjectsExtractor::ResetMotionState(const AES_ObjElement_T& obj,
                                                   float lon_spd_thr,
                                                   float lat_spd_thr) {
  return (fabsf(obj.VelX_Abs_mps) > lon_spd_thr ||
          fabsf(obj.VelY_Abs_mps) > lat_spd_thr)
             ? AES_MotionState::kMoving
             : AES_MotionState::kStationary;
}

// Calculate target relative longitudinal/lateral velocity with respect to host vehicle (considering host yaw rate)
void ObjectsExtractor::CalculateRelativeVelocity(
    float host_speed_mps, float host_yaw_rate, float delta_t,
    float target_long_spd_abs, float target_lat_spd_abs,
    float& target_long_spd_rel, float& target_lat_spd_rel) {
  target_long_spd_rel =
      target_long_spd_abs - host_speed_mps * cosf(host_yaw_rate * delta_t);
  target_lat_spd_rel =
      target_lat_spd_abs - host_speed_mps * sinf(host_yaw_rate * delta_t);
}

// Re-evaluate scene type (stationary/same direction/cut-in-out/cross/oncoming) based on target motion state and geometry
AES_SceneType ObjectsExtractor::ResetSceneType(const AES_ObjElement_T& obj,
                                               float host_width,
                                               float host_length) {
  float normalized_angle = math_utils_.NormalizeAngle(obj.Angle);

  if (obj.MotionState == AES_MotionState::kUnknown)
    return AES_SceneType::kUnknown;
  if (obj.MotionState == AES_MotionState::kStationary)
    return AES_SceneType::kStationary;

  // Same direction scenario: sufficient longitudinal speed, small lateral speed and heading angle
  if (obj.VelX_Abs_mps >= calibration_.k_ObjRunUpMinLongSpd &&
      fabsf(obj.VelY_Abs_mps) <= calibration_.k_ObjRunUpMaxLatSpd &&
      fabsf(normalized_angle) <= calibration_.k_ObjRunUpMaxHeadingAng) {
    return AES_SceneType::kSameDirection;
  }

  // Cross traffic scenario: sufficient lateral speed, small longitudinal speed, and target near front of host
  bool cross_condition = ((obj.VelY_Abs_mps <= -calibration_.k_ObjCrossMinLatSpd &&
                           -calibration_.k_ObjCrossMinHeadingAng >= normalized_angle &&
                           normalized_angle >= -calibration_.k_ObjCrossMaxHeadingAng) ||
                          (obj.VelY_Abs_mps >= calibration_.k_ObjCrossMinLatSpd &&
                           calibration_.k_ObjCrossMinHeadingAng <= normalized_angle &&
                           normalized_angle <= calibration_.k_ObjCrossMaxHeadingAng));

  if (cross_condition && fabsf(obj.VelX_Abs_mps) <= calibration_.k_ObjCrossMaxLongSpd &&
      obj.Box_RightTop_LongDist >= -host_length - calibration_.k_ObjCrossMinLongDist) {
    return AES_SceneType::kCross;
  }

  // Oncoming scenario: negative longitudinal speed (towards each other) and heading angle near ±π
  if (obj.VelX_Abs_mps <= calibration_.k_ObjOnComingMaxLongSpd &&
      obj.Box_RightTop_LongDist >= -host_length - calibration_.k_ObjOnComingMinLongDist) {
    const float pi_eps = 0.01f;
    bool angle_near_pi = (fabsf(normalized_angle) > M_PI_F - pi_eps);
    bool left_oncoming =
        (angle_near_pi && normalized_angle > 0 && obj.PosnY <= 0);
    bool right_oncoming =
        (angle_near_pi && normalized_angle < 0 && obj.PosnY > 0);
    if (left_oncoming || right_oncoming) return AES_SceneType::kOncoming;
  }

  // Cut-in/out scenario: target in adjacent lane, lateral velocity pointing toward ego lane, reasonable longitudinal distance
  if (obj.VelX_Abs_mps > 0 && obj.Box_LeftBottom_LongDist < 50.0f) {
    float obj_center_y =
        (obj.Box_LeftBottom_LatDist + obj.Box_RightTop_LatDist) * 0.5f;
    if (obj_center_y > host_width * 0.5f &&
        obj.VelY_Rel_mps < -0.8f)
      return AES_SceneType::kCutInOut;
    if (obj_center_y < -host_width * 0.5f &&
        obj.VelY_Rel_mps > 0.8f)
      return AES_SceneType::kCutInOut;
  }

  return AES_SceneType::kStationary;
}

// Clear target info, set to default invalid values (for unmatched or invalid targets)
void ObjectsExtractor::ClearObjInfo(AES_ObjElement_T& obj) {
  obj.ID = 0;
  obj.Conf = 0;
  obj.Type = AES_TargetType::kUnknown;
  obj.SceneType = AES_SceneType::kUnknown;
  obj.MotionState = AES_MotionState::kUnknown;
  obj.TaFailCheck = 0;
  obj.Width = 0.0f;
  obj.Length = 0.0f;
  obj.Angle = 0.0f;
  obj.PosnX = 100.0f;
  obj.PosnY = 20.0f;  // 远处无效值
  obj.Box_LeftBottom_LongDist = 100.0f;
  obj.Box_LeftBottom_LatDist = 20.0f;
  obj.Box_RightTop_LongDist = 100.0f;
  obj.Box_RightTop_LatDist = 20.0f;
  obj.VelX_Abs_mps = 0.0f;
  obj.VelY_Abs_mps = 0.0f;
  obj.AccelX_Abs_mps2 = 0.0f;
  obj.AccelY_Abs_mps2 = 0.0f;
  obj.VelX_Rel_mps = 0.0f;
  obj.VelY_Rel_mps = 0.0f;
  obj.AccelX_Rel_mps2 = 0.0f;
  obj.Jerk_mps3 = 0.0f;
  obj.Xolc = calibration_.kf_MaxXOLC;
  obj.TTC = calibration_.kf_MaxTTC;
  obj.Age = 0.0f;
  obj.frenet = AES_FrenetState_T{};
}

// Return target allowed age threshold based on scene type (for target aging management)
float ObjectsExtractor::TargetAgeThrCalc(AES_SceneType scene_type,
                                         float age_cross, float age_default) {
  return (scene_type == AES_SceneType::kCross) ? age_cross : age_default;
}

// Extract information from a single fused target and update into tracked target (includes coordinate conversion, motion state, scene type, etc.)
void ObjectsExtractor::ExtractFromFusion(AES_ObjElement_T& obj_element,
                                         const AES_ObjElement_T& fusion_obj,
                                         const HostContext& host,
                                         float delta_t) {
  obj_element.ID = fusion_obj.ID;
  obj_element.Conf = fusion_obj.Conf;
  obj_element.PosnX = fusion_obj.PosnX;
  obj_element.PosnY = fusion_obj.PosnY;
  obj_element.Angle = fusion_obj.Angle;
  obj_element.frenet = fusion_obj.frenet;

  // Target type override (calibration can force a specific type)
  if (calibration_.kt_TgtIsBicycle)
    obj_element.Type = AES_TargetType::kBicycle;
  else if (calibration_.kt_TgtIsCar)
    obj_element.Type = AES_TargetType::kCar;
  else
    obj_element.Type = fusion_obj.Type;

  // Validity check: ID, confidence, type, position range
  if (obj_element.ID == 0 || obj_element.Conf <= calibration_.kf_ObjectsConfMin ||
      obj_element.Type == AES_TargetType::kUnknown ||
      obj_element.PosnX > calibration_.k_MaxTgtLongRange ||
      obj_element.PosnX < -calibration_.k_MaxTgtLongRange ||
      obj_element.PosnY > calibration_.k_MaxTgtLatRange ||
      obj_element.PosnY < -calibration_.k_MaxTgtLatRange) {
    ClearObjInfo(obj_element);
    return;
  }

  // Dimension handling (calibration can provide default dimensions or width offset)
  if (calibration_.kt_TgtDefaultInfo && obj_element.Type == AES_TargetType::kPedestrian) {
    obj_element.Width = 0.5f;
    obj_element.Length = 0.6f;
  } else if (calibration_.kt_TgtDefaultInfo && obj_element.Type == AES_TargetType::kCar) {
    obj_element.Width = 2.0f;
    obj_element.Length = 4.0f;
  } else if (calibration_.kt_TgtDefaultInfo &&
             obj_element.Type == AES_TargetType::kBicycle) {
    obj_element.Width = 0.7f;
    obj_element.Length = 1.7f;
  } else if (calibration_.kt_AdjustVehWidth && obj_element.Type == AES_TargetType::kCar) {
    obj_element.Width = fusion_obj.Width + calibration_.kt_VehWidthOffset;
    obj_element.Length = fusion_obj.Length;
  } else {
    obj_element.Width = fusion_obj.Width;
    obj_element.Length = fusion_obj.Length;
  }

  // fusion Posn is already geometric center; recompute AABB from center.
  GetProjectRectCoord(obj_element, obj_element.Box_LeftBottom_LongDist,
                      obj_element.Box_LeftBottom_LatDist,
                      obj_element.Box_RightTop_LongDist,
                      obj_element.Box_RightTop_LatDist);

  obj_element.VelX_Abs_mps = fusion_obj.VelX_Abs_mps;
  obj_element.VelY_Abs_mps = fusion_obj.VelY_Abs_mps;
  obj_element.AccelX_Abs_mps2 = fusion_obj.AccelX_Abs_mps2;
  obj_element.AccelY_Abs_mps2 = fusion_obj.AccelY_Abs_mps2;
  obj_element.MotionState = ResetMotionState(obj_element, calibration_.k_ObjMove_LonSpdThr,
                                             calibration_.k_ObjMove_LatSpdThr);

  float rel_vel_x, rel_vel_y;
  CalculateRelativeVelocity(host.speed_mps, host.yaw_rate_rps, delta_t,
                            obj_element.VelX_Abs_mps, obj_element.VelY_Abs_mps,
                            rel_vel_x, rel_vel_y);
  obj_element.VelX_Rel_mps = rel_vel_x;
  obj_element.VelY_Rel_mps = rel_vel_y;
  obj_element.AccelX_Rel_mps2 =
      fusion_obj.AccelX_Abs_mps2 - host.long_accel_mps2;
  obj_element.Jerk_mps3 = 0.0f;

  obj_element.SceneType =
      ResetSceneType(obj_element, host.width_m, host.length_m);
  obj_element.Xolc =
      CalculateXOLC(obj_element.PosnX, obj_element.PosnY,
                    host.estimated_radius_m, host.yaw_rate_rps, 0);
  obj_element.TTC = CalculateTTC(obj_element, host.speed_mps);
  obj_element.Age = fusion_obj.Age;
}

// extract from fused targets, maintain tracked target list, and determine the AES main target
void ObjectsExtractor::Extract(
    const AES_ObjElement_T fusion_objects[MAX_OBJ_NUM], const HostContext& host,
    ObjectContext& obj_ctx, AES_ObjElement_T& main_target, float task_period_s) {
  const uint8_t num_objs = MAX_OBJ_NUM;
  const float delta_t = task_period_s;

  // Matching table: map_for_aes[i][1] marks whether tracked[i] is matched
  // map_for_fus[fus_index][1] records unmatched fused target indices
  uint8_t map_for_aes[MAX_OBJ_NUM][2] = {0};
  uint8_t map_for_fus[MAX_OBJ_NUM][2] = {0};
  memset(map_for_aes, 0, sizeof(map_for_aes));
  for (uint8_t k = 0; k < num_objs; ++k) map_for_fus[k][1] = 0xFF;
  uint8_t fus_index = 0;

  // First pass: match and update existing targets
  for (uint8_t i = 0; i < num_objs; i++) {
    if (fusion_objects[i].ID == 0) continue;
    bool found = false;
    for (uint8_t j = 0; j < num_objs; j++) {
      if (fusion_objects[i].ID == obj_ctx.tracked[j].ID) {
        found = true;
        ExtractFromFusion(obj_ctx.tracked[j], fusion_objects[i], host, delta_t);
        map_for_aes[j][1] = 1;
        break;
      }
    }
    if (!found) {
      map_for_fus[fus_index][1] = i;
      fus_index++;
    }
  }

  // Second pass: clear invalid targets and add new targets
  fus_index = 0;
  for (uint8_t i = 0; i < num_objs; i++) {
    if (map_for_aes[i][1] == 0) {
      ClearObjInfo(obj_ctx.tracked[i]);
      if (fus_index < MAX_OBJ_NUM && map_for_fus[fus_index][1] != 0xFF) {
        uint8_t fusion_idx = map_for_fus[fus_index][1];
        ExtractFromFusion(obj_ctx.tracked[i], fusion_objects[fusion_idx], host, delta_t);
        fus_index++;
      }
    }
  }

  // Output main target: directly use fusion_objects[0] as the main target
  float target_id = fusion_objects[0].ID;
  bool found_main = false;
  if (target_id != 0) {
    for (uint8_t i = 0; i < num_objs; i++) {
      if (obj_ctx.tracked[i].ID == target_id &&
          obj_ctx.tracked[i].PosnX > 0.0f &&
          obj_ctx.tracked[i].PosnX < 100.0f) {
        main_target = obj_ctx.tracked[i];
        obj_ctx.main_target = main_target;
        obj_ctx.main_target_idx = i;
        found_main = true;
        break;
      }
    }
  }
  if (found_main) {
    AINFO << "eAES input summary: MainTarget: ID=" << main_target.ID
          << ", type=" << static_cast<int>(main_target.Type)
          << ", scene=" << static_cast<int>(main_target.SceneType)
          << ", motion=" << static_cast<int>(main_target.MotionState)
          << ", TTC=" << main_target.TTC 
          << ", angle=" << main_target.Angle
          << ", PosX=" << main_target.PosnX
          << ", PosY=" << main_target.PosnY
          << ", VelX=" << main_target.VelX_Abs_mps
          << ", VelY=" << main_target.VelY_Abs_mps
          << ", AccelX=" << main_target.AccelX_Abs_mps2
          << ", AccelY=" << main_target.AccelY_Abs_mps2;
    AINFO << "eAES input summary: MainTarget: bottom: sl_valid=" << main_target.frenet.sl_valid
          << ", s=" << main_target.frenet.s
          << ", l=" << main_target.frenet.l
          << ", ds_min=" << main_target.frenet.ds_min
          << ", s_dot=" << main_target.frenet.s_dot
          << ", l_dot=" << main_target.frenet.l_dot;
    AINFO << "eAES input summary: MainTarget: vel_rel_x=" << main_target.VelX_Rel_mps
          << ", vel_rel_y=" << main_target.VelY_Rel_mps
          << ", acc_rel_x=" << main_target.AccelX_Rel_mps2
          << ", width=" << main_target.Width
          << ", length=" << main_target.Length
          << ", box_LB_x=" << main_target.Box_LeftBottom_LongDist
          << ", box_LB_y=" << main_target.Box_LeftBottom_LatDist
          << ", box_RT_x=" << main_target.Box_RightTop_LongDist
          << ", box_RT_y=" << main_target.Box_RightTop_LatDist;
  } else {
    ClearObjInfo(main_target);
    obj_ctx.main_target = main_target;
    AWARN << "eAES input summary: MainTarget: none valid";
  }
}
// Check whether adjacent lanes are occupied by other targets (to determine feasibility of evasive direction)
void ObjectsExtractor::CheckNeighbor_obj(float main_tar_id,
                                         const HostContext& host,
                                         const ObjectContext& obj_ctx,
                                         bool& left_lane_obj,
                                         bool& right_lane_obj,
                                        pnc::SafetyOutput* const safety) {
  left_lane_obj = false;
  right_lane_obj = false;
  if (!config_.kaes_neighbor_lane_obj_enable()) return;

  constexpr float kFusion0IdOffset = 10000.f;
  const float main_raw_id =
      (main_tar_id >= kFusion0IdOffset) ? (main_tar_id - kFusion0IdOffset)
                                        : main_tar_id;

  float half_host_width = host.width_m * 0.5f;
  int left_lane_obj_cnt = 0;
  int right_lane_obj_cnt = 0;
  for (uint8_t i = 0; i < MAX_OBJ_NUM; ++i) {
    const auto& obj = obj_ctx.tracked[i];
    if (obj.ID == 0 || obj.Type == AES_TargetType::kUnknown) {
      continue;
    }
    const float obj_raw_id =
        (obj.ID >= kFusion0IdOffset) ? (obj.ID - kFusion0IdOffset) : obj.ID;
    if (obj.ID == main_tar_id || obj_raw_id == main_raw_id) {
      continue;
    }

    if ((obj.PosnX == obj_ctx.main_target.PosnX) && (obj.PosnY == obj_ctx.main_target.PosnY)){
      // AINFO << "eAES repeat obj";
      continue;    
    }
    // ----- 1. Longitudinal range filter -----
    float obj_min_x = obj.Box_LeftBottom_LongDist;
    float obj_max_x = obj.Box_RightTop_LongDist;
    bool in_front =
        (obj_min_x <= static_cast<float>(config_.kaes_neighbor_lane_obj_long_front()) && obj_max_x >= 0);
    bool in_rear =
        (obj_max_x >= -static_cast<float>(config_.kaes_neighbor_lane_obj_long_rear()) && obj_min_x <= 0);
    ADEBUG << "eAES CheckNeighbor_obj 1: obj_ID=" << obj.ID
                                      << ", in_front=" << in_front 
                                      << ", in_rear=" << in_rear 
                                      << ", obj_max_x=" << obj_max_x
                                      << ", obj_min_x=" << obj_min_x;
    if (!in_front && !in_rear) continue;

    // ----- 2. Lateral overlap check (with buffer) -----
    // Static method: current frame box center
    float obj_center_y_static =
        (obj.Box_LeftBottom_LatDist + obj.Box_RightTop_LatDist) * 0.5f;
    // Dynamic method: predict lateral position at main target TTC moment
    float TTC_tmp = (obj_ctx.main_target.TTC < 10.0f) ? obj_ctx.main_target.TTC : 0.0f;
    float obj_center_y_dynamic = 
        obj.PosnY + obj.VelY_Rel_mps * TTC_tmp;
    float obj_half_width =
        fabsf(obj.Box_LeftBottom_LatDist - obj.Box_RightTop_LatDist) * 0.5f;
    float lat_thr = static_cast<float>(config_.kaes_neighbor_lane_obj_lat_thr());
    bool lat_overlap_static =
        (fabsf(obj_center_y_static) < half_host_width + obj_half_width + lat_thr);
    bool lat_overlap_dynamic =
        (fabsf(obj_center_y_dynamic) < half_host_width + obj_half_width + lat_thr);
    // OR: if either method predicts overlap, treat as potential obstacle
    bool lat_overlap = lat_overlap_static || lat_overlap_dynamic;
    ADEBUG << "eAES CheckNeighbor_obj 2: obj_center_y_static=" << obj_center_y_static
           << ", obj_center_y_dynamic=" << obj_center_y_dynamic
           << ", half_host_width=" << half_host_width
           << ", obj_half_width=" << obj_half_width
           << ", lat_overlap_static=" << lat_overlap_static
           << ", lat_overlap_dynamic=" << lat_overlap_dynamic;
    if (!lat_overlap) continue;

    // ----- 3. Approaching trend judgment -----
    float rel_vel_long = obj.VelX_Abs_mps - host.speed_mps;
    float rear_TTC = math_utils_.SafeDivision(fabsf(obj_max_x), fabsf(rel_vel_long), 25.5f);
    bool approaching = false;
    ADEBUG << "eAES CheckNeighbor_obj 3: rel_vel_long=" << rel_vel_long
                                      << " , front_TTC=" << obj.TTC
                                      << " , rear_TTC=" << rear_TTC;
    if (obj_min_x > 40) {
      approaching = (obj.TTC <= static_cast<float>(config_.kaes_neighbor_lane_obj_ttc_thr())); 
    } else if (obj_max_x < -30) { 
      approaching = ((rel_vel_long >= static_cast<float>(config_.kaes_neighbor_lane_obj_approach_vel_thr())) && 
                    (rear_TTC <= static_cast<float>(config_.kaes_neighbor_lane_obj_ttc_thr()))); 
    } else {
      approaching = true;
    }
    ADEBUG << "eAES CheckNeighbor_obj 4: approaching=" << approaching;
    if (!approaching) continue;

    // ----- 4. Determine occupancy left/right (OR of both methods) -----
    bool left_pred = (obj_center_y_static > 0.0f) || (obj_center_y_dynamic > 0.0f);
    bool right_pred = (obj_center_y_static <= 0.0f) || (obj_center_y_dynamic <= 0.0f);
    if (left_pred) {
      left_lane_obj = true;
      left_lane_obj_cnt++;
    }
    if (right_pred) {
      right_lane_obj = true;
      right_lane_obj_cnt++;
    }
    if (left_lane_obj_cnt > 0 && right_lane_obj_cnt > 0) break;
  }
  if (left_lane_obj_cnt > 0) {
    left_lane_obj = true;
    if (FLAGS_aes_neighbor_obj_debug_mode){
      safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED);
    }
  }
  if (right_lane_obj_cnt > 0) {
    right_lane_obj = true;
    if (FLAGS_aes_neighbor_obj_debug_mode){
      safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED);
    }
  }
  if (right_lane_obj_cnt > 0 && left_lane_obj_cnt > 0) {
    if (FLAGS_aes_neighbor_obj_debug_mode){
      safety->set_error_code(pnc::SafetyOutput::CHECK_SLIPPERY_ROAD_ERROR);
    }
  }
  if (left_lane_obj || right_lane_obj) {
    AINFO << "eAES CheckNeighbor_obj: left=" << left_lane_obj
          << ", right=" << right_lane_obj;
  }
}

// Check whether adjacent lanes are occupied by OCC obstacles (to determine feasibility of evasive direction)
void ObjectsExtractor::CheckNeighbor_occ(const HostContext& host,
                                         const std::shared_ptr<pnc::EmOccObstacles>& occ_obstacles,
                                         bool& left_lane_occupy,
                                         bool& right_lane_occupy,
                                         pnc::SafetyOutput* const safety,
                                         bool& left_lane_obj,
                                         bool& right_lane_obj) {
  left_lane_occupy = false;
  right_lane_occupy = false;
  if (!config_.kaes_neighbor_lane_occ_enable()) return;
  if (!occ_obstacles || !occ_obstacles->has_header()) {
    ADEBUG << "eAES CheckNeighbor_occ: no OCC obstacles data.";
    return;
  }
  auto occ_obstacle_list = occ_obstacles->occ_obstacles();
  if (occ_obstacle_list.empty()) {
    ADEBUG << "eAES CheckNeighbor_occ: No OCC detection in road.";
    return;
  }

  // 车辆坐标系：x向前为正，y向左为正
  // 自车宽度的一半，用于判断左右车道区域
  const double half_host_width = host.width_m * 0.5;
  // 旁车道横向检测范围：自车边缘到旁车道外侧的距离
  const double lat_range = config_.kaes_neighbor_lane_occ_lat_range();
  // 纵向检测范围
  const double long_front = config_.kaes_neighbor_lane_occ_long_front();
  const double long_rear = config_.kaes_neighbor_lane_occ_long_rear();
  const double preview_time = config_.kaes_neighbor_lane_occ_preview_time();
  // OCC点最小间距，避免重复检测
  const double point_min_dist = config_.kaes_neighbor_lane_occ_point_min_dist();

  // 左车道区域：y 为正（左侧），范围 [half_host_width, half_host_width + lat_range]
  // 右车道区域：y 为负（右侧），范围 [-(half_host_width + lat_range), -half_host_width]
  const double left_lane_y_min = half_host_width;
  const double left_lane_y_max = half_host_width + lat_range;
  const double right_lane_y_min = -(half_host_width + lat_range);
  const double right_lane_y_max = -half_host_width;

  double last_left_x = -1.0;
  double last_left_y = -1.0;
  double last_right_x = -1.0;
  double last_right_y = -1.0;
  int left_lane_occ_cnt = 0;
  int right_lane_occ_cnt = 0;

  for (const auto& occ_obstacle : occ_obstacle_list) {
    const auto& velocity = occ_obstacle.velocity();
    const auto& acceleration = occ_obstacle.acceleration();

    for (const auto& occ_point : occ_obstacle.points()) {
      bool point_occupied_left = false;
      bool point_occupied_right = false;

      for (double t = 0.0; t <= preview_time; t += 0.5) {
        double predicted_x = occ_point.x() + velocity.x() * t +
                             0.5 * acceleration.x() * t * t;
        double predicted_y = occ_point.y() + velocity.y() * t +
                             0.5 * acceleration.y() * t * t;

        // 过滤掉纵向范围外的点
        if (predicted_x > long_front || predicted_x < -long_rear) {
          continue;
        }

        // 判断是否在左车道区域
        if (!point_occupied_left &&
            predicted_y >= left_lane_y_min && predicted_y <= left_lane_y_max) {
          const double dist = std::sqrt(
              (last_left_x - predicted_x) * (last_left_x - predicted_x) +
              (last_left_y - predicted_y) * (last_left_y - predicted_y));
          if (dist >= point_min_dist) {
            last_left_x = predicted_x;
            last_left_y = predicted_y;
            point_occupied_left = true;
            left_lane_occ_cnt++;
            // ADEBUG << "eAES CheckNeighbor_occ: left lane occupied, predicted_x="
            //       << predicted_x << ", predicted_y=" << predicted_y
            //       << ", t=" << t;
          }
        }

        // 判断是否在右车道区域
        if (!point_occupied_right &&
            predicted_y >= right_lane_y_min && predicted_y <= right_lane_y_max) {
          const double dist = std::sqrt(
              (last_right_x - predicted_x) * (last_right_x - predicted_x) +
              (last_right_y - predicted_y) * (last_right_y - predicted_y));
          if (dist >= point_min_dist) {
            last_right_x = predicted_x;
            last_right_y = predicted_y;
            point_occupied_right = true;
            right_lane_occ_cnt++;
            // ADEBUG << "eAES CheckNeighbor_occ: right lane occupied, predicted_x="
            //       << predicted_x << ", predicted_y=" << predicted_y
            //       << ", t=" << t;
          }
        }

        // 如果该点在左右车道都已确认，提前退出时间循环
        if (point_occupied_left && point_occupied_right) break;
      }

      // 如果左右车道都已经检测到占用，提前退出点循环
      if (left_lane_occ_cnt > 0 && right_lane_occ_cnt > 0) break;
    }
    if (left_lane_occ_cnt > 0 && right_lane_occ_cnt > 0) {
      break;
    }
  }

  if (left_lane_occ_cnt > 0 || left_lane_obj) {
    left_lane_occupy = true;
    if (FLAGS_aes_neighbor_occ_debug_mode){
      safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OBS_SAFETY_FAILED);
    }
  }
  if (right_lane_occ_cnt > 0 || right_lane_obj) {
    right_lane_occupy = true;
    if (FLAGS_aes_neighbor_occ_debug_mode){
      safety->set_error_code(pnc::SafetyOutput::CHECK_LON_OCC_SAFETY_FAILED);
    }
  }
  if ((right_lane_occ_cnt > 0 || right_lane_obj) && (left_lane_occ_cnt > 0 || left_lane_obj)) {
    if (FLAGS_aes_neighbor_occ_debug_mode){
      safety->set_error_code(pnc::SafetyOutput::CHECK_SLIPPERY_ROAD_ERROR);
    }
  }
  if (left_lane_occ_cnt > 0 || right_lane_occ_cnt > 0) {
    ADEBUG << "eAES CheckNeighbor_occ: left=" << left_lane_occupy
          << ", right=" << right_lane_occupy;
  }
}

// Calculate eXtended Offset to Line of Collision (XOLC)
float ObjectsExtractor::CalculateXOLC(float obj_long_dis, float obj_lat_dis,
                                      float est_roc, float host_yaw_rate,
                                      uint8_t sel) {
  float lower_roc = 35.0f, upper_roc = 8191.0f, yaw_gate = 0.1f;
  est_roc = std::max(est_roc, lower_roc);
  est_roc = std::min(est_roc, upper_roc);

  if (sel == 0) {
    float alpha = atan2f(obj_long_dis, (est_roc - obj_lat_dis));
    if (alpha == 0.0f) alpha = 0.0078125f;
    if (fabsf(host_yaw_rate) >= yaw_gate) {
      return est_roc - obj_long_dis / sinf(alpha);
    } else {
      return obj_lat_dis;
    }
  } else {
    if ((est_roc * est_roc - obj_long_dis * obj_long_dis) >= 0) {
      return obj_lat_dis -
             (est_roc - sqrtf(est_roc * est_roc - obj_long_dis * obj_long_dis));
    } else {
      return -est_roc;
    }
  }
}

// TTC: SL along planning path when valid, else nearest AABB face in ego frame.
// Approaching relative speed is negative. If the target is braking, integrate
// constant accel only until its speed reaches 0, then switch to constant-speed
// closing so stopped targets are not propagated backwards.
float ObjectsExtractor::CalculateTTC(const AES_ObjElement_T& object,
                                     float host_speed_mps) {
  const float max_ttc = calibration_.kf_MaxTTC;
  if (object.ID == 0 || object.Type == AES_TargetType::kUnknown) {
    return max_ttc;
  }

  if (config_.kaes_ttc_use_frenet() && object.frenet.sl_valid &&
      object.frenet.sl_vel_valid) {
    const float ds = object.frenet.ds_min;
    const float v_rel_s = object.frenet.s_dot - host_speed_mps;
    if (ds <= 0.0f) {
      return (v_rel_s < 0.0f) ? 0.0f : max_ttc;
    }
    if (v_rel_s >= 0.0f) {
      return max_ttc;
    }
    return std::min(max_ttc,
                    math_utils_.SafeDivision(ds, -v_rel_s, max_ttc));
  }

  const float obj_min_x = std::min(object.Box_LeftBottom_LongDist,
                                   object.Box_RightTop_LongDist);
  const float obj_max_x = std::max(object.Box_LeftBottom_LongDist,
                                   object.Box_RightTop_LongDist);
  if (obj_max_x <= 0.0f) {
    return max_ttc;
  }
  const float v_rel = object.VelX_Rel_mps;
  if (obj_min_x <= 0.0f) {
    return (v_rel < 0.0f) ? 0.0f : max_ttc;
  }

  const float delta_dist = obj_min_x;
  const float a_rel = object.AccelX_Rel_mps2;
  constexpr float kAccelEps = 0.025f;
  constexpr float kSpeedEps = 0.1f;

  auto const_vel_ttc = [&](float dist, float vel) -> float {
    if (vel >= 0.0f) {
      return max_ttc;
    }
    return std::min(max_ttc,
                    math_utils_.SafeDivision(dist, -vel, max_ttc));
  };

  auto quadratic_ttc = [&](float dist, float vel, float acc) -> float {
    const float disc = vel * vel - 2.0f * acc * dist;
    if (disc < 0.0f) {
      return max_ttc;
    }
    const float sqrt_disc = sqrtf(disc);
    const float root1 = (-vel + sqrt_disc) / acc;
    const float root2 = (-vel - sqrt_disc) / acc;
    float ttc = max_ttc;
    if (root1 > 0.0f) {
      ttc = std::min(ttc, root1);
    }
    if (root2 > 0.0f) {
      ttc = std::min(ttc, root2);
    }
    return ttc;
  };

  const float v_tgt = object.VelX_Abs_mps;
  const float a_tgt = object.AccelX_Abs_mps2;

  // Target already stopped: only ego motion remains, use constant-speed TTC.
  if (v_tgt <= kSpeedEps) {
    return const_vel_ttc(delta_dist, v_rel);
  }

  // Target braking to a stop: keep accel model only until v_tgt=0, then
  // switch to constant relative speed so we do not integrate reverse motion.
  if (a_tgt < -kAccelEps) {
    const float t_stop = v_tgt / -a_tgt;
    const float s_at_stop =
        delta_dist + v_rel * t_stop + 0.5f * a_rel * t_stop * t_stop;
    if (s_at_stop <= 0.0f) {
      return quadratic_ttc(delta_dist, v_rel, a_rel);
    }
    const float v_rel_after = v_rel + a_rel * t_stop;
    return std::min(max_ttc, t_stop + const_vel_ttc(s_at_stop, v_rel_after));
  }

  if (fabsf(a_rel) < kAccelEps) {
    return const_vel_ttc(delta_dist, v_rel);
  }
  return quadratic_ttc(delta_dist, v_rel, a_rel);
}

}  // namespace safety
}  // namespace deepway