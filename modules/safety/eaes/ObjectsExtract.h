/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

// ObjectsExtract.h
#ifndef SAFETY_EAES_OBJECTS_EXTRACT_H
#define SAFETY_EAES_OBJECTS_EXTRACT_H

#include <memory>

#include "eaes/AES_Context.h"
#include "em_occ_obstacle.pb.h"
#include "safety_output.pb.h"
#include "safety_config.pb.h"

namespace deepway {
namespace safety {

class ObjectsExtractor {
 public:
  ObjectsExtractor() = default;
  ~ObjectsExtractor() = default;

  void Init(const SafetyConfig& config);

  void Extract(const AES_ObjElement_T fusion_objects[MAX_OBJ_NUM],
               const HostContext& host, ObjectContext& obj_ctx, AES_ObjElement_T& main_target,
               float task_period_s);

  void CheckNeighbor_obj(float main_tar_id, const HostContext& host,
                         const ObjectContext& obj_ctx,
                         bool& left_lane_obj, bool& right_lane_obj, pnc::SafetyOutput* const safety);

  void CheckNeighbor_occ(const HostContext& host,
                         const std::shared_ptr<pnc::EmOccObstacles>& occ_obstacles,
                         bool& left_lane_occupy, bool& right_lane_occupy,
                         pnc::SafetyOutput* const safety,
                         bool& left_lane_obj, bool& right_lane_obj);

 private:

  float CalculateXOLC(float obj_long_dis, float obj_lat_dis, float est_roc,
                      float host_yaw_rate, uint8_t sel);

  float CalculateTTC(const AES_ObjElement_T& object, float host_speed_mps);

  void RearToVCS(float pos_x, float pos_y, float angle, float length,
                 float& long_dist, float& lat_dist);

  void GetProjectRectCoord(const AES_ObjElement_T& target, float& pro_left_long,
                           float& pro_left_lat, float& pro_right_long,
                           float& pro_right_lat);

  AES_MotionState ResetMotionState(const AES_ObjElement_T& obj, float lon_spd_thr, float lat_spd_thr);

  void CalculateRelativeVelocity(float host_speed_mps, float host_yaw_rate,
                                 float delta_t, float target_long_spd_abs,
                                 float target_lat_spd_abs,
                                 float& target_long_spd_rel,
                                 float& target_lat_spd_rel);

  AES_SceneType ResetSceneType(const AES_ObjElement_T& obj, float host_width, float host_length);

  void ClearObjInfo(AES_ObjElement_T& obj);

  float TargetAgeThrCalc(AES_SceneType scene_type, float age_cross, float age_default);

  void ExtractFromFusion(AES_ObjElement_T& obj_element, const AES_ObjElement_T& fusion_obj,
                         const HostContext& host, float delta_t);
  MathUtils math_utils_;
  RectCollisionDetector collision_detector_;
  CalibrationParams calibration_;             // calibration parameters
  SafetyConfig config_;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_EAES_OBJECTS_EXTRACT_H