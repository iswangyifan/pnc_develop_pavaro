/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_REFERENCE_LINE_PROVIDER_H_
#define PNC_MAP_REFERENCE_LINE_PROVIDER_H_

#include <list>
#include <vector>
#include <string>

#include "em_lane.pb.h"
#include "routing.pb.h"
#include "pnc_map_config.pb.h"
#include "pnc_map/reference_line.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/math/smoothness/cubic_spline_smoother.h"
#include "pnc_map/topology_cognition/topology_cognition.h"

namespace deepway {
namespace planning {

class ReferenceLineProvider {
 public:
  using LaneMark = deepway::pnc::LaneMark;
  using LaneInfo = deepway::pnc::LaneInfo;
  using HdmapLaneUnit = deepway::pnc::HdmapLaneUnit;
  using Point3D = deepway::pnc::Point3D;
  using PathPoint = deepway::pnc::PathPoint;
  using LaneOrder = deepway::pnc::LaneOrder;
  using LocalizePose = deepway::pnc::LocalizePose;

 public:
  ReferenceLineProvider() = default;
  ~ReferenceLineProvider() = default;

  bool Start();

  void Stop() {}

  bool CreateReferenceLines(
      const std::shared_ptr<pnc::Routing>& routing,
      const std::shared_ptr<pnc::EmLanes>& em_lanes,
      std::list<ReferenceLine>* const reference_lines);

  double time_delay_ms() {
    return time_delay_ms_;
  }

 private:
  bool GetLaneMarkbyId(
      const int id, 
      const google::protobuf::RepeatedPtrField<LaneMark>& lane_marks,
      LaneMark* const target_lane_mark);

  //TODO(mpt): Using the lane sequence calculation is incorrect 
  // because it is not always a through lane.
  void GetAdjacentLaneIdByOrder(
      const LaneOrder& lane_order,
      const google::protobuf::RepeatedPtrField<LaneInfo>& lane_infos,
      std::string* const left_lane_id,
      std::string* const right_lane_id);
  
  //TODO(mpt): Using the lane sequence calculation is incorrect 
  // because it is not always a through lane.
  void GetRoadWidth(
      const LaneOrder& lane_order, 
      const google::protobuf::RepeatedPtrField<LaneInfo>& lane_infos,
      double* const left_road_width,
      double* const right_road_width);

  bool ConstructPathPoints(
      const google::protobuf::RepeatedPtrField<Point3D>& line,
      std::vector<PathPoint>* const path_points);

  void TransformCoordinate(
      std::vector<PathPoint>* const path_points);

  void TrimPathPoints(
      std::vector<PathPoint>* const path_points);

  bool SmoothRefrenceLine(
      const bool is_right_turn_lane,
      std::vector<PathPoint>* const path_points);

  void SmoothPointsSample(
      const std::vector<PathPoint>& path_points,
      std::vector<double>* const s_vec,
      std::vector<double>* const x_vec,
      std::vector<double>* const y_vec);

  void ConstructPointFromSpline(
      const double s,
      pnc::CubicSplineSmoother* const spline_xs,
      pnc::CubicSplineSmoother* const spline_ys,
      PathPoint* const path_point);

  void SetLaneProperties(
      const pnc::LaneInfo& lane_info,
      const google::protobuf::RepeatedPtrField<LaneInfo>& lane_infos,
      ReferenceLine* const reference_line);

  void ExtractSectionInfo (
      const google::protobuf::RepeatedPtrField<HdmapLaneUnit>& sections,
      ReferenceLine* const reference_line);

  bool IsRightTurnLane(const LaneInfo& lane_info);

  bool LinkIdMatched(
    const std::shared_ptr<pnc::Routing>& routing,
    const google::protobuf::RepeatedPtrField<HdmapLaneUnit>& sections);

 private:
  std::list<ReferenceLine> reference_lines_;
  double time_delay_ms_;

  PncMapConfig config_;
  LocalizePose pnc_localize_;
  LocalizePose em_localize_;
  LaneMark left_lane_mark_; 
  LaneMark right_lane_mark_;

  TopologyCognition topology_cognition_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PNC_MAP_REFERENCE_LINE_PROVIDER_H_