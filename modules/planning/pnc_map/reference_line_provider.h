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
#include "common/math/line_segment2d.h"
#include "pnc_map/pure_pursuite_controller.h"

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
  using Point2D = deepway::pnc::Point2D;
  using LineSegment2d = deepway::pnc::LineSegment2d;
  using Vec2d = deepway::pnc::Vec2d;

 public:
  ReferenceLineProvider() = default;
  ~ReferenceLineProvider() = default;

  bool Start();

  void Stop() {}

  bool CreateReferenceLines(const std::shared_ptr<pnc::Routing>& routing,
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
  
  void CalculateRoadWidth(
      ReferenceLine* const reference_line);

  std::shared_ptr<const TollGateAvmRoadBoundaryData>
  BuildTollGateAvmRoadBoundaryData(const pnc::EmLanes& em_lanes);

  bool ConstructPathPoints(
      const google::protobuf::RepeatedPtrField<Point3D>& line,
      std::vector<PathPoint>* const path_points);

  void TransformCoordinate(
      std::vector<PathPoint>* const path_points);

  void TransformCoordinate(
      std::vector<Point2D>* const points);

  void TransformCoordinate(
      google::protobuf::RepeatedPtrField<Point2D>* const points);

  void TrimPathPoints(
      std::vector<PathPoint>* const path_points);

  bool SmoothRefrenceLine(
      const bool is_right_turn_lane,
      const bool is_u_turn_lane,
      std::vector<PathPoint>* const path_points);

  void SmoothPointsSample(
      const std::vector<PathPoint>& path_points,
      const bool is_right_turn_lane,
      const bool is_u_turn_lane,
      std::vector<double>* const s_vec,
      std::vector<double>* const x_vec,
      std::vector<double>* const y_vec);

  void ConstructPointFromSpline(
      const double s,
      pnc::CubicSplineSmoother* const spline_xs,
      pnc::CubicSplineSmoother* const spline_ys,
      PathPoint* const path_point);

  void SetLaneProperties(
      const std::shared_ptr<pnc::Routing>& routing,
      const pnc::LaneInfo& lane_info,
      const google::protobuf::RepeatedPtrField<LaneInfo>& lane_infos,
      ReferenceLine* const reference_line);

  void ExtractSectionInfo (
      const google::protobuf::RepeatedPtrField<HdmapLaneUnit>& sections,
      ReferenceLine* const reference_line);

  bool IsRightTurnLane(const LaneInfo& lane_info);

  bool IsUTurnLane(const LaneInfo& lane_info);

  bool CheckLaneIdMatched(const std::shared_ptr<pnc::Routing>& routing,
                          const std::vector<std::string>& lane_ids);

  bool CheckLinkIdMatched(const std::shared_ptr<pnc::Routing>& routing,
                          const std::vector<std::string>& lane_link_ids);

  void ConstrucRoadBoundary(
      const google::protobuf::RepeatedPtrField<Point2D>& left_boundary,
      const google::protobuf::RepeatedField<int>& left_types,
      const google::protobuf::RepeatedPtrField<Point2D>& right_boundary,
      const google::protobuf::RepeatedField<int>& right_types);

  // 自车所在车道（中心线离自车最近）左右车道线有一根 quality 为 0。
  bool IsEgoLaneMarkingInvalid(const pnc::EmLanes& em_lanes);

  // 求每个参考点到真实道路边界的左右宽度和边界类型。
  void CalculateRoadBoundary(ReferenceLine* const reference_line) const;

  // 本帧左右边界折线原样打包，两侧都没有返回 nullptr。
  std::shared_ptr<const RoadBoundaryGeometry> BuildRoadBoundaryGeometry() const;

  // 点到边界折线的最近距离：index 是最近的线段，ratio 是最近点在线段上的
  // 位置（0 起点、1 终点）。
  static bool NearestRoadEdge(const Vec2d& point,
                              const std::vector<LineSegment2d>& segments,
                              double* const distance, size_t* const index,
                              double* const ratio);

  void Distance(
      const double x, const double y,
      const std::vector<LineSegment2d>& line,
      double* const min_distance);

  double ProjectionDistance(
    const double x, const double y,
    const Point2D& p0, const Point2D& p1);

 private:
  std::list<ReferenceLine> reference_lines_;
  double time_delay_ms_;

  PncMapConfig config_;
  LocalizePose pnc_localize_;
  LocalizePose em_localize_;
  LaneMark left_lane_mark_;
  LaneMark right_lane_mark_;

  std::vector<LineSegment2d> left_road_boudary_;
  std::vector<LineSegment2d> right_road_boudary_;
  // 每个边界点的类型，比线段多一个。
  std::vector<int> left_road_boudary_types_;
  std::vector<int> right_road_boudary_types_;

  TopologyCognition topology_cognition_;

//   PurePursuitController pp_controller_;

  Vec2d origin_;
};

}  // namespace planning
}  // namespace deepway

#endif  // PNC_MAP_REFERENCE_LINE_PROVIDER_H_
