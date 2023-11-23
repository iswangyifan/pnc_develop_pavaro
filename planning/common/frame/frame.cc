/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/frame/frame.h"

#include <cmath>
#include <limits>

#include "common/logger/logger.h"
#include "common/thread_pool/thread_pool.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "common/util/truck_helper.h"
#include "planning/common/planning_gflags/planning_gflags.h"

namespace deepway {
namespace planning {

namespace {
using ReferenceLine = pnc_map::ReferenceLine;
}  // namespace
std::string Frame::last_ego_lane_id_;

bool Frame::Init(const double current_timestamp,
                 const pnc::TruckState& truck_state,
                 const std::list<ReferenceLine>& reference_lines,
                 const LocalView& local_view,
                 const bool is_replan,
                 std::vector<pnc::TrajectoryPoint>* const stitching_trajectory) {
  const double time_1 = pnc::Time::NowInSeconds();
  planning_start_time_ = current_timestamp;
  is_replan_ = is_replan;
  planning_start_point_ = stitching_trajectory->back();
  stitching_trajectory_ = stitching_trajectory;
  truck_state_ = truck_state;
  local_view_ = local_view;

  Reset();
  if (!InitFrameData()) {
    return false;
  }
  if (!BuildReferenceLineInfo(reference_lines)) {
    return false;
  }
  CalculationReferenceLineInfo();
  BuildRoadChangeInfo();
  const double time_2 = pnc::Time::NowInSeconds();
  ADEBUG << "cost time for frame init is: " << (time_2 - time_1) * 1e3 << " ms";
  return true;
}

bool Frame::InitFrameData() {
  if (!pnc::TruckHelper::IsTruckStateValid(truck_state_)) {
    AERROR << "truck state is not valided.";
    return false;
  }
  AlignPredictionTime();
  for (auto& ptr :
       Obstacle::CreateObstacles(*local_view_.prediction_obstacles)) {
    AddObstacle(*ptr);
  }
  DestinationConvert();
  return true;
}

void Frame::AlignPredictionTime() {
  auto prediction_obstacles = local_view_.prediction_obstacles;
  if (!prediction_obstacles || !prediction_obstacles->has_header() ||
      !prediction_obstacles->header().has_timestamp_sec()) {
    return;
  }

  double prediction_header_time =
      prediction_obstacles->header().timestamp_sec();
  for (auto& obstacle : *prediction_obstacles->mutable_prediction_obstacle()) {
    for (auto& prediction_trajectory :
         *obstacle.mutable_prediction_trajectory()) {
      auto& trajectory = *prediction_trajectory.mutable_trajectory();
      for (auto& point : *trajectory.mutable_trajectory_point()) {
        point.set_relative_time(prediction_header_time + point.relative_time() -
                                planning_start_time_);
      }
      if (!trajectory.trajectory_point().empty() &&
          trajectory.trajectory_point().begin()->relative_time() < 0) {
        auto it = trajectory.trajectory_point().begin();
        while (it != trajectory.trajectory_point().end() &&
               it->relative_time() < 0) {
          ++it;
        }
        trajectory.mutable_trajectory_point()->erase(
            trajectory.trajectory_point().begin(), it);
      }
    }
  }
}

bool Frame::BuildReferenceLineInfo(
    const std::list<ReferenceLine>& reference_lines) {
  const double time_1 = pnc::Time::NowInSeconds();
  reference_line_infos_.clear();

  std::vector<std::future<std::shared_ptr<ReferenceLineInfo>>> futures;
  auto pool = deepway::pnc::ThreadPool::Instance();
  auto init_ref_info =
      [](std::shared_ptr<ReferenceLineInfo> reference_line_info_ptr,
         const decltype(obstacles())& obs)
      -> std::shared_ptr<ReferenceLineInfo> {
    if (reference_line_info_ptr->Init(obs)) {
      return reference_line_info_ptr;
    } else {
      return nullptr;
    }
  };

  for (const ReferenceLine& reference_line : reference_lines) {
    auto reference_line_info = std::make_shared<ReferenceLineInfo>(
        truck_state_, planning_start_point_, reference_line);

    if (reference_line.is_recommended_lane()) {
      recommended_lane_id_ = reference_line.id();
    }

    futures.push_back(
        pool->submit(init_ref_info, reference_line_info, obstacles()));
    // if (reference_line_info->Init(obstacles())) {
    //   reference_line_infos_.push_back(reference_line_info);
    // }
  }

  for (auto& future : futures) {
    auto res = future.get();
    if (res) {
      reference_line_infos_.push_back(res);
    }
  }

  double min_dis = std::numeric_limits<double>::infinity();
  pnc::Vec2d truck_xy(planning_start_point_.path_point().x(),
                      planning_start_point_.path_point().y());

  pnc::SLPoint truck_sl;
  for (const auto& reference_line_info : reference_line_infos_) {
    if (!reference_line_info->reference_line().XYToSL(truck_xy, &truck_sl)) {
      continue;
    }

    if (!last_ego_lane_id_.empty() &&
        std::fabs(truck_sl.l()) < FLAGS_keep_lane_id_range &&
        last_ego_lane_id_ == reference_line_info->reference_line().id()) {
      min_dis = truck_sl.l();
      ego_lane_id_ = reference_line_info->reference_line().id();
      break;
    }

    if (std::fabs(truck_sl.l()) < min_dis) {
      min_dis = std::fabs(truck_sl.l());
      ego_lane_id_ = reference_line_info->reference_line().id();
    }
  }
  ADEBUG << "cost time for BuildReferenceLineInfo is: "
         << (pnc::Time::NowInSeconds() - time_1) * 1e3 << " ms";
  return !ego_lane_id_.empty();
}

const std::shared_ptr<ReferenceLineInfo> Frame::FindDriveReferenceLineInfo() {
  double min_cost = std::numeric_limits<double>::infinity();
  std::shared_ptr<ReferenceLineInfo> drive_reference_line_info = nullptr;
  for (const auto& reference_line_info : reference_line_infos_) {
    if (reference_line_info->drivable() &&
        reference_line_info->cost() < min_cost) {
      drive_reference_line_info = reference_line_info;
      min_cost = reference_line_info->cost();
    }
  }
  return drive_reference_line_info;
}

void Frame::CalculationReferenceLineInfo() {
  using ReferenceLineInfoPair =
      std::pair<std::shared_ptr<ReferenceLineInfo>, double>;
  const double time_1 = pnc::Time::NowInSeconds();

  std::vector<ReferenceLineInfoPair> left_reference_line_info_group;
  std::vector<ReferenceLineInfoPair> right_reference_line_info_group;
  for (auto& reference_line_info : reference_line_infos_) {
    if (reference_line_info->reference_line().id() == ego_lane_id_ &&
        ego_lane_id_ != "") {
      cur_reference_line_info_ = reference_line_info;
      continue;
    }

    pnc::Vec2d truck_xy(planning_start_point_.path_point().x(),
                        planning_start_point_.path_point().y());
    pnc::SLPoint truck_sl;
    if (!reference_line_info->reference_line().XYToSL(truck_xy, &truck_sl)) {
      continue;
    } else {
      if (truck_sl.l() < 0.0) {
        left_reference_line_info_group.push_back(
            std::make_pair(reference_line_info, truck_sl.l()));
      } else if (truck_sl.l() > 0.0) {
        right_reference_line_info_group.push_back(
            std::make_pair(reference_line_info, truck_sl.l()));
      }
    }
  }

  if (cur_reference_line_info_ == nullptr) {
    last_ego_lane_id_.clear();
  } else {
    last_ego_lane_id_ = ego_lane_id_;
  }

  std::sort(left_reference_line_info_group.begin(),
            left_reference_line_info_group.end(),
            [](const ReferenceLineInfoPair& left,
               const ReferenceLineInfoPair& right) {
              return left.second > right.second;
            });
  if (!left_reference_line_info_group.empty()) {
    left_reference_line_info_ = left_reference_line_info_group[0].first;
  } else {
    left_reference_line_info_ = nullptr;
  }

  std::sort(right_reference_line_info_group.begin(),
            right_reference_line_info_group.end(),
            [](const ReferenceLineInfoPair& left,
               const ReferenceLineInfoPair& right) {
              return left.second < right.second;
            });
  if (!right_reference_line_info_group.empty()) {
    right_reference_line_info_ = right_reference_line_info_group[0].first;
  } else {
    right_reference_line_info_ = nullptr;
  }
  const double time_2 = pnc::Time::NowInSeconds();
  ADEBUG << "cost time for CalculationReferenceLineInfo is: "
         << (time_2 - time_1) * 1e3 << " ms";
}

const Obstacle* Frame::CreateStopObstacle(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::string& obstacle_id, const double obstacle_s) {
  if (reference_line_info == nullptr) {
    AERROR << "reference_line_info nullptr";
    return nullptr;
  }

  const auto& reference_line = reference_line_info->reference_line();
  const double box_center_s = obstacle_s + FLAGS_virtual_stop_wall_length / 2.0;
  auto box_center = reference_line.GetReferencePoint(box_center_s);
  double heading = box_center.theta();
  static constexpr double kStopWallWidth = 4.0;
  pnc::Box2d stop_wall_box{box_center, heading, FLAGS_virtual_stop_wall_length,
                           kStopWallWidth};

  return CreateStaticVirtualObstacle(obstacle_id, stop_wall_box);
}

const Obstacle* Frame::CreateStaticVirtualObstacle(const std::string& id,
                                                   const pnc::Box2d& box) {
  const auto* object = obstacles_.Find(id);
  if (object) {
    AWARN << "obstacle " << id << " already exist.";
    return object;
  }
  auto* ptr =
      obstacles_.Add(id, *Obstacle::CreateStaticVirtualObstacles(id, box));
  if (!ptr) {
    AERROR << "Failed to create virtual obstacle " << id;
  }
  return ptr;
}

void Frame::AddObstacle(const Obstacle& obstacle) {
  obstacles_.Add(obstacle.id(), obstacle);
}

const std::vector<const Obstacle*> Frame::obstacles() const {
  return obstacles_.Items();
}

const double Frame::planning_start_time() const { return planning_start_time_; }

const bool Frame::is_replan() const { return is_replan_; }

const std::string& Frame::ego_lane_id() const { return ego_lane_id_; }

const std::string& Frame::recommended_lane_id() const {
  return recommended_lane_id_;
}

const pnc::TruckState& Frame::truck_state() const { return truck_state_; }

const pnc::TrajectoryPoint& Frame::planning_start_point() const {
  return planning_start_point_;
}

const bool Frame::NearDestination() const {
  if (!local_view_.routing->valid()) {
    return false;
  }
  if (!cur_reference_line_info_) {
    return false;
  }

  const pnc::Vec2d destination_xy = destination();
  pnc::SLPoint destination_sl;
  bool status = cur_reference_line_info_->reference_line().XYToSL(
      destination_xy, &destination_sl);
  if (!status) {
    return false;
  }
  ADEBUG << "local_view_.routing->destination().x() = "
         << local_view_.routing->destination().x();
  ADEBUG << "local_view_.routing->destination().y() = "
         << local_view_.routing->destination().y();
  ADEBUG << "local_destination_x = " << destination_xy.x();
  ADEBUG << "local_destination_y = " << destination_xy.y();
  double distance =
      std::hypot(destination_xy.x() - truck_state_.tractor_state().x(),
                 destination_xy.y() - truck_state_.tractor_state().y());
  ADEBUG << "distance = " << distance;
  ADEBUG << "destination_sl.s() = " << destination_sl.s();
  ADEBUG << "destination_sl.l() = " << destination_sl.l();
  ADEBUG << "reference_line().length()"
         << cur_reference_line_info_->reference_line().length();
  if (distance < 200 && destination_sl.l() < 10 &&
      destination_sl.s() <
          cur_reference_line_info_->reference_line().length()) {
    ADEBUG << "near destination";
    return true;
  } else {
    return false;
  }
}

void Frame::DestinationConvert() {
  auto localize_pose = pnc::TruckStateProvider::localize_pose();
  double destination_x = local_view_.routing->destination().x();
  double destination_y = local_view_.routing->destination().y();
  deepway::pnc::TransformLocalToVehicleCoord(
      local_view_.localization->gloal_localize().x(),
      local_view_.localization->gloal_localize().y(),
      local_view_.localization->gloal_localize().theta(), &destination_x,
      &destination_y);
  destination_xy_.set_x(destination_x);
  destination_xy_.set_y(destination_y);
}

//TODO(liuzhenhuan):temp funciton for lane_change_by_panel
pnc::TurnSignal Frame::LaneChangeByPanel() const{
  if(local_view_.lane_change_by_paddle->lane_change_command_from_panel == -1) {
    return pnc::TurnSignal::TURN_LEFT;
  } else if(local_view_.lane_change_by_paddle->lane_change_command_from_panel == 1) {
    return pnc::TurnSignal::TURN_RIGHT;
  } else {
    return pnc::TurnSignal::TURN_NONE;
  }
}

//TODO(liuzhenhuan):temp funciton for lane_change_by_panel
bool Frame::LaneChangeByPanelTriggerStatus() const {
  if(local_view_.lane_change_by_paddle->lane_change_trigger) {
    return true;
  } else {
    return false;
  }
}

const pnc::Vec2d& Frame::destination() const { return destination_xy_; }

void Frame::BuildRoadChangeInfo() {
  if (!local_view_.routing->mutable_header()->has_timestamp_sec() ||
      pnc::Time::NowInSeconds() -
              local_view_.routing->mutable_header()->timestamp_sec() >
          1.0) {
    return;
  }

  // auto equal = [](double x, double y) { return std::abs(x - y) < 1e-6; };
  // if (equal(local_view_.routing->change_point().x(), change_point_xy_.x()) &&
  //     equal(local_view_.routing->change_point().y(), change_point_xy_.y()) &&
  //     local_view_.routing->direction() == change_direction_) {
  //   return;
  // }

  change_point_xy_.set_x(local_view_.routing->change_point().x());
  change_point_xy_.set_y(local_view_.routing->change_point().y());
  change_direction_ = local_view_.routing->direction();

  if ((change_direction_ == pnc::Routing::FORWARD ||
       change_direction_ == pnc::Routing::NA) &&
      lane_ids_.size() > 1) {  // todo: better to use lane_change_status
    return;
  }

  // todo by tony: analyze lane path from hdmap
  lane_ids_.clear();
  if (cur_reference_line_info_) {
    lane_ids_.emplace_back(cur_reference_line_info_->reference_line().id());
  }
  switch (change_direction_) {
    case pnc::Routing::LEFT:
      if (left_reference_line_info_) {
        lane_ids_.emplace_back(
            left_reference_line_info_->reference_line().id());
      }
      break;
    case pnc::Routing::RIGHT:
      if (right_reference_line_info_) {
        lane_ids_.emplace_back(
            right_reference_line_info_->reference_line().id());
      }
      break;
    case pnc::Routing::FORWARD:
    case pnc::Routing::NA:
    default:
      break;
  }
}

const double Frame::DistToChangePoint() const {
  auto equal = [](double x, double y) { return std::abs(x - y) < 1e-6; };
  if (equal(0, change_point_xy_.x()) && equal(0, change_point_xy_.y())) {
    return std::numeric_limits<double>::max();
  }

  auto localize_pose = pnc::TruckStateProvider::localize_pose();
  double local_x = change_point_xy_.x();
  double local_y = change_point_xy_.y();
  deepway::pnc::TransformLocalToVehicleCoord(
      local_view_.localization->gloal_localize().x(),
      local_view_.localization->gloal_localize().y(),
      local_view_.localization->gloal_localize().theta(), &local_x, &local_y);

  auto distance = std::hypot(local_x - truck_state_.tractor_state().x(),
                             local_y - truck_state_.tractor_state().y());
  if (!cur_reference_line_info_) {
    return distance;
  }

  pnc::Vec2d point_xy(local_x, local_y);
  pnc::Vec2d truck_xy(truck_state_.tractor_state().x(),
                      truck_state_.tractor_state().y());
  pnc::SLPoint point_sl, truck_sl;
  if (!cur_reference_line_info_->reference_line().XYToSL(point_xy, &point_sl) ||
      !cur_reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl)) {
    return distance;
  }

  if (distance < 200 && point_sl.l() < 3.0 &&
      point_sl.s() < cur_reference_line_info_->reference_line().length()) {
    auto s_diff = point_sl.s() - truck_sl.s();
    ADEBUG << "extremely close to change point " << s_diff;
    return s_diff;
  }

  return distance;
}

const std::vector<std::string>& Frame::LanesToChangePoint() const {
  return lane_ids_;
}

void Frame::Reset() {
  ego_lane_id_.clear();
  recommended_lane_id_.clear();
}

}  // namespace planning
}  // namespace deepway
