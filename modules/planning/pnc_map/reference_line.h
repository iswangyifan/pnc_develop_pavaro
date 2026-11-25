/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PNC_MAP_REFERENCE_LINE_H_
#define PNC_MAP_REFERENCE_LINE_H_

#include <memory>
#include <string>
#include <vector>
#include <limits>

#include "common/math/line_segments.h"
#include "common/math/box2d.h"
#include "sl_boundary.pb.h"
#include "pnc_point.pb.h"
#include "em_lane.pb.h"

namespace deepway {
namespace planning {

enum RightTurnPosition {
  UNKNOWNPOSITION,
  RIGHTTURNFRONT,
  RIGHTTURNBACK,
  INRIGHTTURN,
};

struct PlatooningRefLineProperty {
  enum Type {
    LANE_CENTER_LINE = 0,
    LEADING_VEHICLE_CRUISE_PATH,
    LEADING_VEHICLE_LANE_CHANGE_PATH,
    PRECEDING_VEHICLE_CRUISE_PATH,
    PRECEDING_VEHICLE_LANE_CHANGE_PATH,
    SOCIAL_VEHICLE_CRUISE_PATH,
  };
  PlatooningRefLineProperty() = default;
  PlatooningRefLineProperty(const Type& _type, const std::string& _virtual_id,
                            const std::string& _lane_id,
                            const double _history_path_start_s,
                            const double _history_path_end_s)
      : type(_type),
        virtual_id(_virtual_id),
        lane_id(_lane_id),
        history_path_start_s(_history_path_start_s),
        history_path_end_s(_history_path_end_s) {}
  Type type;
  std::string virtual_id;
  std::string lane_id;
  double history_path_start_s;
  double history_path_end_s;
};

struct TollGateAvmRoadBoundaryPoint {
  double relative_s = 0.0;
  pnc::Vec2d xy;
  pnc::RoadBoundaryPointType type = pnc::ROAD_BOUNDARY_TYPE_NONE;
};

struct TollGateAvmRoadBoundaryObservation {
  bool left_valid = false;
  bool right_valid = false;
  pnc::Vec2d left_xy;
  pnc::Vec2d right_xy;
  pnc::RoadBoundaryPointType left_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
  pnc::RoadBoundaryPointType right_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
};

struct TollGateAvmRoadBoundaryData {
  std::vector<TollGateAvmRoadBoundaryPoint> left_boundary;
  std::vector<TollGateAvmRoadBoundaryPoint> right_boundary;
};

// 参考点处的真实道路边界。宽度是参考点到这一侧边界折线的最近距离；没有边界
// 的一侧宽度为 +inf。
struct RoadBoundarySection {
  double s = 0.0;
  double left_width = std::numeric_limits<double>::infinity();
  double right_width = std::numeric_limits<double>::infinity();
  pnc::RoadBoundaryPointType left_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
  pnc::RoadBoundaryPointType right_type = pnc::ROAD_BOUNDARY_TYPE_NONE;
};

// 本帧真实道路边界折线（局部系），点按行驶方向排，类型和点一一对应。所有参考
// 线共用一份。
struct RoadBoundaryGeometry {
  std::vector<pnc::Vec2d> left;
  std::vector<pnc::Vec2d> right;
  std::vector<pnc::RoadBoundaryPointType> left_types;
  std::vector<pnc::RoadBoundaryPointType> right_types;
};

class ReferenceLine {

using WidthSection = std::pair<double, std::pair<double, double>>;
using LaneMarkingTypeSection = std::pair<double, 
    std::pair<pnc::LaneMarkingType, pnc::LaneMarkingType>>;
using RestrictedLaneTypeSection = std::pair<double, pnc::RestrictedLaneType>;
using LaneTypeSection = std::pair<std::pair<double, double>, pnc::LaneType>;

 public:

  ReferenceLine() = default;
  ~ReferenceLine() = default;

  const std::string id() const;
  const std::string left_lane_id() const;
  const std::string right_lane_id() const;
  bool is_emergency_lane() const;
  std::pair<bool, double> is_death_lane() const;
  bool is_recommended_lane() const;
  bool is_matched_routing_links() const;
  double length() const;
  const pnc::LaneOrder lane_order() const;
  const pnc::LaneType lane_type() const;
  const pnc::TravelDirection travel_direction() const;
  const bool is_right_turn_lane() const;
  bool is_from_platooning_member() const;
  PlatooningRefLineProperty platoon_property() const;
  const pnc::LaneMarkingQuality left_lane_marking_quality() const;
  const pnc::LaneMarkingQuality right_lane_marking_quality() const;

  const std::vector<pnc::PathPoint>& reference_points() const;
  
  bool GetLaneWidth(const double s, double* const left, double* const right) const;
  bool GetRoadWidth(const double s, double* const left, double* const right) const;
  bool HasRoadWidthProfile() const { return !road_width_section_.empty(); }
  bool GetTollGateAvmRoadBoundaryByRelativeS(
      const double relative_s,
      TollGateAvmRoadBoundaryObservation* const observation) const;
  // 取离 s 最近的真实道路边界，没有或离得太远返回 false。
  bool GetRoadBoundary(const double s, double* const left_width,
                       double* const right_width,
                       pnc::RoadBoundaryPointType* const left_type,
                       pnc::RoadBoundaryPointType* const right_type) const;
  bool HasRoadBoundary() const { return !road_boundary_section_.empty(); }
  const std::shared_ptr<const RoadBoundaryGeometry>& road_boundary_geometry()
      const {
    return road_boundary_geometry_;
  }

  const double max_speed_limit() const;
  const double min_speed_limit() const;

  double lane_width() const;

  bool GetLaneMarkingType(
      const double s, pnc::LaneMarkingType* const left,  pnc::LaneMarkingType* const right) const;

  bool GetRestrictedLaneType(const double s, pnc::RestrictedLaneType* const type) const;

  bool GetLaneType(const double s, pnc::LaneType* const type) const;

  const std::vector<std::string>& GetHdMapLaneIds() const;

  const std::vector<std::string>& GetHdMapLinkIds() const;

  pnc::PathPoint GetReferencePoint(const double s) const;
  pnc::PathPoint GetReferencePoint(const double x, const double y) const;

  bool XYToSL(const pnc::Vec2d& xy_point, pnc::SLPoint* const sl_point) const;

  // 增量搜索版本：利用上次的 s 值作为搜索起点
  bool XYToSLWithHint(const pnc::Vec2d& xy_point, double s_hint,
                      pnc::SLPoint* const sl_point) const;

  template <class XYPoint>
  bool XYToSL(const XYPoint& xy, pnc::SLPoint* const sl_point) const {
    return XYToSL(pnc::Vec2d(xy.x(), xy.y()), sl_point);
  }

  bool SLToXY(const pnc::SLPoint& sl_point, pnc::Vec2d* const xy_point) const;

  pnc::FrenetFramePoint GetFrenetPoint(const pnc::PathPoint& path_point) const;

  std::pair<std::array<double, 3>, std::array<double, 3>> 
  ToFrenetFrame(const pnc::TrajectoryPoint& trajectory_point) const;

  // 凸多边形顶点（逆时针）的 SL 包络。感知发多边形的目标直接用它，不必先
  // 退化成盒子。
  bool GetSLBoundary(const std::vector<pnc::Vec2d>& corners,
                     planning::SLBoundary* const sl_boundary) const;

  bool GetSLBoundary(const pnc::Box2d& box, planning::SLBoundary* const sl_boundary) const;

// 快速版本：只投影 4 个角点，不投影边中点，减少 50% 投影调用
  // 适用于车辆与参考线夹角较小的场景（< 15°）
  bool GetSLBoundaryFast(const pnc::Box2d& box,
                         planning::SLBoundary* const sl_boundary) const;

  // 快速版本：同时包含 4 角点和增量搜索优化
  // 内部会自动检测风险（参考线曲率、box 与参考线夹角），在高风险时自动退化到原版 GetSLBoundary
  // s_hint: 上次的 s 值，用于增量搜索。传入 0 或负值表示不使用增量搜索
  bool GetSLBoundaryFast(const pnc::Box2d& box,
                         planning::SLBoundary* const sl_boundary,
                         double s_hint) const;

  bool GetSpeedLimitFromS(const double s, double* const speed) const;

  void AddSpeedLimit(double start_s, double end_s, double speed_limit);

  void AddLaneMarkingType(const double start_s,
                          const pnc::LaneMarkingType& left_lane_marking_type,
                          const pnc::LaneMarkingType& right_lane_marking_type);

  void AddRestrictedLaneType(
      const double start_s,
      const pnc::RestrictedLaneType& restricted_lane_type);

  void AddLaneType(
      const double start_s,
      const double end_s,
      const pnc::LaneType& lane_type);

  void DistanceToTurn(
      const double s, 
      double* const distance,
      RightTurnPosition* const position = nullptr) const;

  void DistanceToTurn(
      const double s, 
      std::vector<double>* const distance) const;

  void DistanceToUTurn(const double s, double* const distance) const;

  void DistanceToUTurn(
      const double s, 
      std::vector<double>* const distance) const;

  void AddHdMapLaneIds(const std::string& lane_id);

  void AddHdMapLinkIds(const std::string& link_id);
  
  void AddLaneWidth(const double s, const double l_w, const double r_w);

  void AddRoadWidth(const double s, const double l_w, const double r_w);
  void SetTollGateAvmRoadBoundary(
      std::shared_ptr<const TollGateAvmRoadBoundaryData> boundary_data);
  void AddRoadBoundary(const RoadBoundarySection& section);
  void SetRoadBoundaryGeometry(
      std::shared_ptr<const RoadBoundaryGeometry> geometry) {
    road_boundary_geometry_ = std::move(geometry);
  }

  bool IsOnLane(const pnc::Vec2d& xy) const;
  
  template <class XYPoint> 
  bool IsOnLane(const XYPoint& xy) const {
    return IsOnLane(pnc::Vec2d(xy.x(), xy.y()));
  }

  bool IsOnLane(const pnc::SLPoint& sl_point) const;

  bool IsOnLane(const planning::SLBoundary& sl_boundary) const;

  bool IsOnLane(const planning::SLBoundary& sl_boundary,
                const double& lat_buffer) const;

  bool IsCompletelyInsideLane(const planning::SLBoundary& sl_boundary) const;
  bool IsCompletelyInsideLane(const planning::SLBoundary& sl_boundary,
                              double lat_buffer) const;

  bool IsOnRoad(const pnc::Vec2d& xy) const;
  
  template <class XYPoint> 
  bool IsOnRoad(const XYPoint& xy) const {
    return IsOnRoad(pnc::Vec2d(xy.x(), xy.y()));
  }

  bool IsOnRoad(const pnc::SLPoint& sl_point) const;
  
  bool IsOnRoad(const planning::SLBoundary& sl_boundary) const;

  void set_id(const std::string& id);

  void set_left_lane_id(const std::string& id);

  void set_right_lane_id(const std::string& id);

  void set_path_points(const std::vector<pnc::PathPoint>& points);

  void set_lane_width(const double width);

  void set_left_road_width(const double width);

  void set_right_road_width(const double width);

  void set_min_speed_limit(const double limit);

  void set_max_speed_limit(const double limit);

  void set_left_lane_marking_type(const pnc::LaneMarkingType& type);

  void set_right_lane_marking_type(const pnc::LaneMarkingType& type);

  void set_left_lane_marking_quality(const pnc::LaneMarkingQuality& quality);

  void set_right_lane_marking_quality(const pnc::LaneMarkingQuality& quality);

  void set_restricted_lane_type(const pnc::RestrictedLaneType& type);

  void set_lane_order(const pnc::LaneOrder& order);

  void set_lane_type(const pnc::LaneType& type);

  void set_travel_direction(const pnc::TravelDirection& direction);

  void set_is_emergency_lane(const bool value);

  void set_is_death_lane(const bool value, const double end_length);

  void set_is_recommended_lane(const bool value);

  void set_is_matched_routing_links(const bool value);

  void set_is_from_platooning_member(const bool value);

  void set_platooning_property(const PlatooningRefLineProperty::Type& type,
                               const std::string& virtual_id,
                               const std::string& lane_id,
                               const double history_path_start_s,
                               const double history_path_end_s);

  void FilterRoadWidth();

 private:
  void LookUpWidthByS(
      const std::vector<WidthSection>& width_section, const double s,
      double* const left, double* const right) const;

  // Points of one polygon may project onto different branches of a
  // self-approaching line (U-turn loop); pull outliers back near the center
  void KeepOnOneBranch(const std::vector<pnc::Vec2d>& corners,
                       std::vector<pnc::SLPoint>* const sl_corners,
                       std::vector<pnc::SLPoint>* const sl_mids) const;

  void maxSlidingWindow(
      const std::vector<double>& origin_nums,
      const int window_size,
      std::vector<double>* const result);

 private:
  std::string id_;
  std::string left_lane_id_;
  std::string right_lane_id_;
  double length_;
  
  int num_of_points_;
  std::vector<pnc::PathPoint> path_points_;
  // the size is equal to (num_of_points_ - 1)
  pnc::LineSegments segments_;
  // the size is equal to num_of_points_
  std::vector<double> accumulated_s_;
  
  double lane_width_;
  double left_road_width_;
  double right_road_width_;

  double min_speed_limit_;
  double max_speed_limit_;

  pnc::LaneMarkingType left_lane_marking_type_;
  pnc::LaneMarkingType right_lane_marking_type_;
  pnc::LaneMarkingQuality left_lane_marking_quality_;
  pnc::LaneMarkingQuality right_lane_marking_quality_;
  pnc::RestrictedLaneType restricted_lane_type_;
  pnc::LaneOrder lane_order_;
  pnc::LaneType lane_type_;
  pnc::TravelDirection travel_direction_;
  bool is_right_turn_lane_ = false;

  bool is_emergency_lane_ = false;
  std::pair<bool, double> is_death_lane_;
  bool is_recommended_lane_ = false;
  bool is_matched_routing_links_ = true;
  bool is_from_platooning_member_ = false;

  std::vector<WidthSection> lane_width_section_;
  std::vector<WidthSection> road_width_section_;
  std::shared_ptr<const TollGateAvmRoadBoundaryData>
      toll_gate_avm_road_boundary_data_;
  std::vector<RoadBoundarySection> road_boundary_section_;
  std::shared_ptr<const RoadBoundaryGeometry> road_boundary_geometry_;

  std::vector<LaneMarkingTypeSection> lane_marking_type_section_;
  std::vector<RestrictedLaneTypeSection> restricted_lane_type_section_;
  std::vector<LaneTypeSection> lane_type_section_;
  std::vector<std::string> hd_map_lane_ids_;
  std::vector<std::string> hd_map_link_ids_;

  struct SpeedLimit {
    double start_s = 0.0;
    double end_s = 0.0;
    double speed_limit = 0.0;
    SpeedLimit() = default;
    SpeedLimit(double _start_s, double _end_s, double _speed_limit)
        : start_s(_start_s), end_s(_end_s), speed_limit(_speed_limit) {}
  };
  std::vector<SpeedLimit> speed_limit_;
  PlatooningRefLineProperty platooning_property_;
};

} // namespace planning
} // namespace deepway


#endif // PNC_MAP_REFERENCE_LINE_H_
