/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/reference_line_info/reference_line_info.h"

#include <algorithm>
#include <cmath>

#include "common/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "common/util/truck_helper.h"
#include "common/math/vec2d.h"
#include "common/planning_gflags/planning_gflags.h"
#include "platoon_state.pb.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"

namespace deepway {
namespace planning {

namespace {
  using pnc::Box2d;
  using pnc::TruckConfigProvider;

  constexpr double kOutOfReferenceLineL = 10.0;  // in meters
}  // namespace


ReferenceLineInfo::ReferenceLineInfo(const pnc::TruckState& truck_state,
                                     const pnc::TrajectoryPoint& planning_start_point,
                                     const ReferenceLine& reference_line,
                                     const std::shared_ptr<PlanningInternal> internal)
    : truck_state_(truck_state),
      planning_start_point_(planning_start_point),
      reference_line_(reference_line),
      internal_(internal) {}

bool ReferenceLineInfo::Init(const std::vector<const Obstacle*>& obstacles) {
  if (reference_line_.left_lane_marking_quality() !=
          pnc::LaneMarkingQuality::MARKING_VALID ||
      reference_line_.right_lane_marking_quality() !=
          pnc::LaneMarkingQuality::MARKING_VALID) {
    AINFO << "Ref line id: " << reference_line_.id()
          << ", lane marking quality invalid";
    return false;
  }

  const auto& path_point = planning_start_point_.path_point();
  Box2d tractor_box = pnc::TruckHelper::TractorBox(path_point);
  
  if (!reference_line_.GetSLBoundary(tractor_box, &tractor_sl_boundary_)) {
    AERROR << "Failed to get Tractor boundary from box: " << tractor_box.DebugString();
    return false;
  }

  adc_sl_boundary_ = tractor_sl_boundary_;

  if (adc_sl_boundary_.end_s() < 0 ||
      adc_sl_boundary_.start_s() > reference_line_.length()) {
    AWARN << "Tractor SL " << adc_sl_boundary_.ShortDebugString()
          << " is not on reference line:[0, " << reference_line_.length()
          << "]";
  }

  if (adc_sl_boundary_.start_l() > kOutOfReferenceLineL ||
      adc_sl_boundary_.end_l() < -kOutOfReferenceLineL) {
    AERROR << "Truck is too far away from reference line. Ref line id: "
           << reference_line_.id();
    return false;
  }

  if (truck_state_.trailer_state_valid() && path_point.has_theta_sub()) {
    Box2d trailer_box = pnc::TruckHelper::TrailerBox(path_point);
    if (!reference_line_.GetSLBoundary(trailer_box, &trailer_sl_boundary_)) {
      AERROR << "Failed to get Trailer boundary from box: " << trailer_box.DebugString();
      trailer_sl_boundary_vailed_ = false;
      return false;
    }
    trailer_sl_boundary_vailed_ = true;
  } else {
    AWARN << "Failed to Get Trailer Box.";
  }
  
  is_change_lane_ = !(reference_line_.IsOnLane(
      pnc::Vec2d(truck_state_.tractor_state().x(), truck_state_.tractor_state().y())));
  is_adc_on_reference_line_ = reference_line_.IsOnLane(adc_sl_boundary_);
  if (!AddObstacles(obstacles)) {
    AERROR << "Failed to add obstacles to reference line";
    return false;
  }
  set_cruise_speed(FLAGS_default_cruise_speed);

  if (PlatoonInstruction::Instance()->is_valid()) {
    double cruise_speed = PlatoonInstruction::Instance()->command().target_speed();
    set_cruise_speed(cruise_speed);
    AINFO << "编队模式-设置巡航车速: " << cruise_speed;
  }

  // Trick: set cruise speed according distance to death lane end
  // std::pair<bool, double> is_death_lane = reference_line_.is_death_lane();
  // if (is_death_lane.first) {
  //   double speed_limit = 120.0 / 3.6;
  //   if (FLAGS_enable_map_speed_limit &&
  //       !reference_line_.GetSpeedLimitFromS(adc_sl_boundary_.end_s(),
  //                                           &speed_limit)) {
  //     AERROR << "Error in get frenet points speed limit";
  //     return false;
  //   }
  //   double target_speed = std::min(speed_limit, FLAGS_default_cruise_speed);
  //   const double speed_down_start = 155.0;
  //   const double speed_down_end = 90.0;
  //   double speed = (is_death_lane.second - speed_down_end) /
  //                  (speed_down_start - speed_down_end) * target_speed;
  //   speed = std::max(2.0, std::min(speed, target_speed));
  //   set_cruise_speed(speed);
  //   ADEBUG << "death lane length: " << is_death_lane.second
  //          << ", set cruise speed: " << speed;
  // }
  return true;
}

Obstacle* ReferenceLineInfo::AddObstacle(
    const Obstacle* obstacle,
    const pnc::LineSegments* const ref_line_segments) {

  if (!obstacle) {
    AERROR << "The provided obstacle is empty";
    return nullptr;
  }
  auto* mutable_obstacle = path_decision_.AddObstacle(*obstacle);
  if (!mutable_obstacle) {
    AERROR << "failed to add obstacle " << obstacle->id();
    return nullptr;
  }

  SLBoundary perception_sl;
  const bool sl_ok =
      obstacle->use_polygon_geometry()
          ? reference_line_.GetSLBoundary(obstacle->polygon().corners(),
                                          &perception_sl)
          : reference_line_.GetSLBoundary(obstacle->bounding_box(),
                                          &perception_sl);
  if (!sl_ok) {
    AERROR << "Failed to get sl boundary for obstacle: " << obstacle->id();
    return mutable_obstacle;
  }
  mutable_obstacle->set_sl_boundary(perception_sl);

  if (IsIrrelevantObstacle(*mutable_obstacle, ref_line_segments)) {
    ObjectDecisionType ignore;
    ObjectIgnore* object_ignore_ptr = ignore.mutable_ignore();
    object_ignore_ptr->mutable_fence_point()->set_x(
        obstacle->perception_obstacle().position().x());
    object_ignore_ptr->mutable_fence_point()->set_y(
        obstacle->perception_obstacle().position().y());
    object_ignore_ptr->set_fence_heading(
        obstacle->perception_obstacle().heading());
    path_decision_.SetLateralDecision(obstacle->id(), ignore);
    path_decision_.SetLongitudinalDecision(obstacle->id(), ignore);
    ADEBUG << "Irrelevant Obstacle id: " << obstacle->id();
  }
  return mutable_obstacle;
}

bool ReferenceLineInfo::AddObstacles(
    const std::vector<const Obstacle*>& obstacles) {
  //TODO(mpt): add multi thread to add obstacles
  pnc::LineSegments ref_line_segments = SampleLineSegments();
  for (const auto* obstacle : obstacles) {
    if (!AddObstacle(obstacle, &ref_line_segments)) {
      AERROR << "Failed to add obstacle " << obstacle->id();
      return false;
    }
  }
  return true;
}

pnc::LineSegments ReferenceLineInfo::SampleLineSegments() {
  int min_dis_index = 0;
  double min_dis = std::numeric_limits<double>::infinity();
  for (int i = 0; i < reference_line_.reference_points().size(); ++i) {
    double dis = std::fabs(reference_line_.reference_points().at(i).s() - adc_sl_boundary_.end_s());
    if (dis < min_dis) {
      min_dis = dis;
      min_dis_index = i;
    }
  }

  std::vector<pnc::Vec2d> vec2ds;
  vec2ds.emplace_back(reference_line_.reference_points().at(min_dis_index).x(),
                      reference_line_.reference_points().at(min_dis_index).y());
  double s = reference_line_.reference_points().at(min_dis_index).s();
  for (int i = min_dis_index; i < reference_line_.reference_points().size(); ++i) {
    if (reference_line_.reference_points().at(i).s() - s > 20.0) {
      vec2ds.emplace_back(reference_line_.reference_points().at(i).x(),
                          reference_line_.reference_points().at(i).y());
      s = reference_line_.reference_points().at(i).s();
    }
  }
  if (vec2ds.size() == 1) {
    vec2ds.emplace_back(reference_line_.reference_points().at(min_dis_index).x(),
                       reference_line_.reference_points().at(min_dis_index).y());
  }
  return pnc::LineSegments(vec2ds);
}

bool ReferenceLineInfo::IsIrrelevantObstacle(
    const Obstacle& obstacle,
    const pnc::LineSegments* const ref_line_segments) {
  if (obstacle.is_caution()) {
    return false;
  }
  // if adc is on the road, and obstacle behind adc, ignore
  const auto& obstacle_boundary = obstacle.sl_boundary();
  if (obstacle_boundary.end_s() > reference_line_.length()) {
    ADEBUG << "reference line length: " << reference_line_.length() 
           << " , obstacle_boundary end_s: " << obstacle_boundary.end_s();
    return true;
  }
  //TODO(mpt): refine
  double dis;
  reference_line_.DistanceToUTurn(tractor_sl_boundary_.end_s(), &dis);
  bool is_obj_traj_overlap = IsTrajectoryOverlap(obstacle, ref_line_segments);
  // ADEBUG << "IsIrrelevantObstacle, end_s: " << tractor_sl_boundary_.end_s() << ", dist: " << dis;
  if (dis > 5.0 && (obstacle_boundary.start_l() > kOutOfReferenceLineL ||
                    obstacle_boundary.end_l() < -kOutOfReferenceLineL) &&
      !is_obj_traj_overlap) {
    ADEBUG << "obstacle_boundary.start_l: " << obstacle_boundary.start_l()
           << " , obstacle_boundary.end_l: " << obstacle_boundary.end_l();
    return true;
  }
  return false;
}

bool ReferenceLineInfo::IsTrajectoryOverlap(
    const Obstacle& obstacle,
    const pnc::LineSegments* const ref_line_segments) {
  if (obstacle.is_static()) {
    return false;
  }

  if (ref_line_segments == nullptr) {
    return false;
  }

  if (ref_line_segments->empty()) {
    return false;
  }

  if (!obstacle.HasTrajectory() ||
      obstacle.trajectory().trajectory_point().size() < 2) {
    return false;
  }
  
  int nums = obstacle.trajectory().trajectory_point().size();
  pnc::Vec2d obj_start_pt(obstacle.trajectory().trajectory_point(0).path_point().x(), 
                          obstacle.trajectory().trajectory_point(0).path_point().y());
  pnc::Vec2d obj_end_pt(obstacle.trajectory().trajectory_point(nums - 1).path_point().x(), 
                        obstacle.trajectory().trajectory_point(nums - 1).path_point().y());
  pnc::LineSegment2d obj_segment = pnc::LineSegment2d(obj_start_pt, obj_end_pt);

  for (const auto& seg : *ref_line_segments) {
    if (seg.HasIntersect(obj_segment)) {
      return true;
    }
  }
  return false;
}

void ReferenceLineInfo::SetBlockingObstacle(
    const std::string& blocking_obstacle_id) {
  blocking_obstacle_ = path_decision_.Find(blocking_obstacle_id);
}

const pnc::TruckState& ReferenceLineInfo::truck_state() const { 
  return truck_state_; 
}

const pnc::TrajectoryPoint& ReferenceLineInfo::planning_start_point() const { 
  return planning_start_point_; 
}

const PathData& ReferenceLineInfo::path_data() const { 
  return path_data_;
}

PathData* ReferenceLineInfo::mutable_path_data() { 
  return &path_data_; 
}

const PathData& ReferenceLineInfo::raw_path_data() const { 
  return raw_path_data_;
}

PathData* ReferenceLineInfo::mutable_raw_path_data() { 
  return &raw_path_data_; 
}

const SpeedData& ReferenceLineInfo::speed_data() const { 
  return speed_data_; 
}

SpeedData* ReferenceLineInfo::mutable_speed_data() { 
  return &speed_data_; 
}

const std::vector<PathBoundary>& ReferenceLineInfo::path_boundary() const {
  return path_boundary_;
}

std::vector<PathBoundary>* ReferenceLineInfo::mutable_path_boundary() {
  return &path_boundary_;
}

const StGraphData& ReferenceLineInfo::st_graph_data() const { 
  return st_graph_data_; 
}

StGraphData* ReferenceLineInfo::mutable_st_graph_data() { 
  return &st_graph_data_; 
}

PathDecision* ReferenceLineInfo::path_decision() {
  return &path_decision_;
}

const PathDecision& ReferenceLineInfo::path_decision() const {
  return path_decision_;
}

const double ReferenceLineInfo::cruise_speed() const {
  return cruise_speed_ > 0.0 ? cruise_speed_ : FLAGS_default_cruise_speed;
}

void ReferenceLineInfo::set_cruise_speed(const double speed) {
  cruise_speed_ = speed; 
}

const ReferenceLine& ReferenceLineInfo::reference_line() const {
  return reference_line_;
}

const std::string ReferenceLineInfo::path_id() const {
  return reference_line_.id();
}

bool ReferenceLineInfo::CombinePathAndSpeedProfile(
    DiscretizedTrajectory* ptr_discretized_trajectory) {
  if (ptr_discretized_trajectory == nullptr) {
    AERROR << "Input ptr is null.";
    return false;
  }
  
  const double relative_time = planning_start_point_.relative_time();
  const double start_s = planning_start_point_.path_point().s();
  const double kDenseTimeResoltuion = FLAGS_trajectory_time_min_interval;
  const double kSparseTimeResolution = FLAGS_trajectory_time_max_interval;
  const double kDenseTimeSec = FLAGS_trajectory_time_high_density_period;

  if (path_data_.planned_path().empty()) {
    AERROR << "path data is empty.";
    return false;
  }

  if (speed_data_.empty()) {
    AERROR << "speed data is empty.";
    return false;
  }

  const bool path_by_step =
      IsPathAlignedWithSpeed(path_data_.planned_path(), speed_data_);
  for (double cur_rel_time = 0.0;
       cur_rel_time < speed_data_.TotalTime() + pnc::kMathEpsilon;) {
    pnc::SpeedPoint speed_point;
    if (!speed_data_.EvaluateByTime(cur_rel_time, &speed_point)) {
      AERROR << "Fail to get speed point with relative time " << cur_rel_time;
      return false;
    }

    if (speed_point.s() > path_data_.TotalLength()) {
      break;
    }
    pnc::PathPoint path_point;
    if (!path_data_.GetPathPointByS(speed_point.s(), &path_point)) {
      return false;
    }
    if (path_by_step) {
      KeepStationarySteer(path_data_.planned_path(), speed_data_, cur_rel_time,
                          &path_point);
    }
    path_point.set_s(speed_point.s() + start_s);
    pnc::TrajectoryPoint trajectory_point;
    trajectory_point.mutable_path_point()->CopyFrom(path_point);
    trajectory_point.set_v(speed_point.v());
    trajectory_point.set_a(speed_point.a());
    trajectory_point.set_relative_time(speed_point.t() + relative_time);
    ptr_discretized_trajectory->AppendTrajectoryPoint(trajectory_point);

    cur_rel_time += (cur_rel_time < kDenseTimeSec ? kDenseTimeResoltuion
                                                  : kSparseTimeResolution);
  }
  return true;
}

bool ReferenceLineInfo::IsPathAlignedWithSpeed(
    const std::vector<pnc::PathPoint>& path, const SpeedData& speed) {
  constexpr double kSEpsilon = 1e-6;
  if (path.size() < 2 || path.size() != speed.size()) {
    return false;
  }
  for (size_t i = 0; i < path.size(); ++i) {
    if (std::fabs(path[i].s() - speed[i].s()) > kSEpsilon) {
      return false;
    }
  }
  return true;
}

void ReferenceLineInfo::KeepStationarySteer(
    const std::vector<pnc::PathPoint>& path, const SpeedData& speed,
    const double t, pnc::PathPoint* const path_point) {
  constexpr double kStationaryDs = 1e-3;  // m
  const auto it = std::upper_bound(
      speed.begin(), speed.end(), t,
      [](const double t, const pnc::SpeedPoint& p) { return t < p.t(); });
  if (it == speed.begin() || it == speed.end()) {
    return;
  }
  const size_t i = static_cast<size_t>(std::distance(speed.begin(), it)) - 1;
  // 本段或上一段车没动，s 查不准，按时间取
  const bool stationary =
      path[i + 1].s() - path[i].s() < kStationaryDs ||
      (i > 0 && path[i].s() - path[i - 1].s() < kStationaryDs);
  if (!stationary) {
    return;
  }
  const double dt = speed[i + 1].t() - speed[i].t();
  const double r = dt > pnc::kMathEpsilon ? (t - speed[i].t()) / dt : 0.0;
  path_point->set_kappa(path[i].kappa() +
                        r * (path[i + 1].kappa() - path[i].kappa()));
}

void ReferenceLineInfo::set_trajectory(
    const DiscretizedTrajectory& trajectory) {
  trajectory_ = trajectory;
}

const DiscretizedTrajectory& ReferenceLineInfo::trajectory() const {
  return trajectory_;
}

DiscretizedTrajectory* ReferenceLineInfo::mutable_trajectory() { 
  return &trajectory_; 
}

} // namespace planning
} // namespace deepway
