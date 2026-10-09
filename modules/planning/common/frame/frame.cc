/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/frame/frame.h"

#include <cmath>
#include <limits>

#include "common/logger.h"
#include "common/thread_pool/thread_pool.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/util/coordinate.h"
#include "common/util/truck_helper.h"
#include "common/util/util.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/projection_tool/projection_tool.h"
#include "common/gflags/global_gflags.h"
#include "platoon/target_vehicle.h"
#include "pnc_map/data_pool.h"
#include "patterns/pattern_fsm.h"

namespace deepway {
namespace planning {

std::string Frame::last_ego_lane_id_;
int Frame::traffic_light_red_counter_ = 0;
int Frame::traffic_light_yellow_blinking_counter_ = 0;
int Frame::stopped_stop_line_id_ = 0;
std::deque<bool> Frame::green_light_color_queue_;
std::deque<bool> Frame::yellow_light_color_queue_;
bool Frame::can_see_traffic_light_ = false;
bool Frame::set_cruise_speed_for_traffic_light_ = false;
pnc::HNPStatus::Status Frame::last_hnp_work_status_;
bool Frame::start_hnp_near_destination_ = false;
pnc::GlobalLocalizeState Frame::last_global_localization_state_;

bool Frame::Init(const double current_timestamp,
                 const pnc::TruckState& truck_state,
                 std::list<ReferenceLine>& reference_lines,
                 const LocalView& local_view,
                 const std::shared_ptr<PlanningInternal> internal,
                 const bool is_replan,
                 std::vector<pnc::TrajectoryPoint>* const stitching_trajectory) {
  const double time_1 = pnc::Time::NowInSeconds();
  planning_start_time_ = current_timestamp;
  is_replan_ = is_replan;
  planning_start_point_ = stitching_trajectory->back();
  stitching_trajectory_ = stitching_trajectory;
  truck_state_ = truck_state;
  local_view_ = local_view;
  internal_ = internal;
  polygon_decomposer_.Init(FLAGS_occ_config_file);

  Reset();
  if (!InitFrameData()) {
    return false;
  }

  if (!LeadVehicle::Instance()->is_valided() ||
      FLAGS_force_follow_social_vehicle) {
    TargetVehicle::Instance()->UpdateInfo(reference_lines, obstacles_.Items());
  } else {
    TargetVehicle::Instance()->Reset();
  }
  last_global_localization_state_ = local_view_.localization->global_state();

  if (!BuildReferenceLineInfo(reference_lines)) {
    return false;
  }
  CalculationReferenceLineInfo();
  CheckNearDestination();
  TrafficRuleDecider();
  BuildRoadChangeInfo();
  const double time_2 = pnc::Time::NowInSeconds();
  last_hnp_work_status_ = local_view_.HNP_status->status();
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

  if (local_view_.occ_obstacles && local_view_.occ_obstacles->has_header()) {
    // for (const auto& occ_obstacle : local_view_.occ->occ_obstacles()) {
    //   ADEBUG << "em occ id: " << occ_obstacle.id()
    //          << " , v: " << occ_obstacle.velocity().x()
    //          << " , a: " << occ_obstacle.acceleration().x()
    //          << " , is_lead: " << (occ_obstacle.platoon_veh_order() == 0);
    // }
    
    std::vector<pnc::occ::OBB> boxes;
    polygon_decomposer_.Process(*local_view_.occ_obstacles, &boxes);
    for (auto& ptr : Obstacle::CreateObstacles(boxes)) {
      AddObstacle(*ptr);
      // ADEBUG << "occ id: " << ptr->id()
      //        << " , x: " << ptr->perception_obstacle().position().x()
      //        << " , y: " << ptr->perception_obstacle().position().y()
      //        << " , v: " << ptr->speed() << " , a: " << ptr->acceleration()
      //        << " , is_lead: " << ptr->is_lead_vehicle();
    }
    DataPool::Instance()->set_occ_boxes(boxes);
  }

  AlignFollowVehicleTime();
  for (auto& f_v :
       FollowVehicle::CreateFollowVehicle(*local_view_.follow_vehicle)) {
    AddFollowVehicle(*f_v);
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

void Frame::AlignFollowVehicleTime() {

}

void Frame::AddFollowVehicle(const FollowVehicle& follow_vehicle) {
  follow_vehicles_.Add(follow_vehicle.id(), follow_vehicle);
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
        truck_state_, planning_start_point_, reference_line, internal_);

    if (reference_line.is_recommended_lane()) {
      recommended_lane_ids_.emplace_back(reference_line.id());
      ADEBUG << "recommended_lane_id: " << reference_line.id();
    }

    futures.push_back(
        pool->submit(init_ref_info, reference_line_info, obstacles()));
    // if (reference_line_info->Init(obstacles())) {
    //   reference_line_infos_.push_back(reference_line_info);
    // }
  }
  ADEBUG << "recommended_lane_ids_.size: " << recommended_lane_ids_.size();

  for (auto& future : futures) {
    auto res = future.get();
    if (res) {
      reference_line_infos_.push_back(res);
    }
  }

  double min_dis = std::numeric_limits<double>::infinity();
  pnc::Vec2d truck_xy(planning_start_point_.path_point().x(),
                      planning_start_point_.path_point().y());
  double ego_lane_length = 0.0;
  pnc::SLPoint truck_sl;
  bool has_lead_vehicle_ref_line = false;
  bool has_target_vehicle_ref_line = false;
  for (const auto& reference_line_info : reference_line_infos_) {
    auto type = reference_line_info->reference_line().platoon_property().type;
    if (type == planning::PlatooningRefLineProperty::Type::
                    LEADING_VEHICLE_CRUISE_PATH ||
        type == planning::PlatooningRefLineProperty::Type::
                    LEADING_VEHICLE_LANE_CHANGE_PATH ||
        type == planning::PlatooningRefLineProperty::Type::
                    SOCIAL_VEHICLE_CRUISE_PATH) {
      if (type == planning::PlatooningRefLineProperty::Type::
                      SOCIAL_VEHICLE_CRUISE_PATH) {
        has_target_vehicle_ref_line = true;
      } else {
        has_lead_vehicle_ref_line = true;
      }
      continue;
    }
    if (!reference_line_info->reference_line().XYToSL(truck_xy, &truck_sl)) {
      continue;
    }

    constexpr double longi_offset_thres = 0.0;
    if (truck_sl.s() < reference_line_info->reference_line()
                               .reference_points()
                               .front()
                               .s() -
                           longi_offset_thres ||
        truck_sl.s() > reference_line_info->reference_line()
                               .reference_points()
                               .back()
                               .s() +
                           longi_offset_thres) {
      continue;
    }

    if (!last_ego_lane_id_.empty() &&
        std::fabs(truck_sl.l()) < FLAGS_keep_lane_id_range &&
        last_ego_lane_id_ == reference_line_info->reference_line().id()) {
      min_dis = truck_sl.l();
      ego_lane_id_ = reference_line_info->reference_line().id();
      ego_lane_length = reference_line_info->reference_line().length();
      break;
    }

    if (std::fabs(truck_sl.l()) < min_dis) {
      min_dis = std::fabs(truck_sl.l());
      ego_lane_id_ = reference_line_info->reference_line().id();
      ego_lane_length = reference_line_info->reference_line().length();
    }
  }

  std::string leader_lane_id = LeadVehicle::Instance()->lane_id();
  std::list<std::shared_ptr<ReferenceLineInfo>>::iterator ego_iter =
      std::find_if(reference_line_infos_.begin(), reference_line_infos_.end(),
                   [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                     return ref->reference_line().id() == ego_lane_id_;
                   });
  auto overlap_lane_ids =
      RoadTopologyHelper::Instance()->GetOverlapLaneIds(ego_lane_id_);
  double truck_s_on_ego_lane = truck_sl.s();
  for (auto& overlap_id : overlap_lane_ids) {
    auto overlap_type =
        RoadTopologyHelper::Instance()->OverlapType(ego_lane_id_, overlap_id);
    if (overlap_type != OverlapInfo::Type::kSplit &&
        overlap_type != OverlapInfo::Type::KCross) {
      continue;
    }
    std::list<std::shared_ptr<ReferenceLineInfo>>::iterator overlap_iter =
        std::find_if(reference_line_infos_.begin(), reference_line_infos_.end(),
                     [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                       return ref->reference_line().id() == overlap_id;
                     });

    if (overlap_iter != reference_line_infos_.end() &&
        ego_iter != reference_line_infos_.end()) {
      pnc::SLPoint truck_sl_on_overlap_lane;
      if (!(*overlap_iter)
               ->reference_line().XYToSL(truck_xy, &truck_sl_on_overlap_lane)) {
        continue;
      }
      if (!RoadTopologyHelper::Instance()->HasOverlap(
              overlap_id, truck_sl_on_overlap_lane.s())) {
        continue;
      }
      const double length_thr = 8.0;
      double overlapped_lane_front_length =
          (*overlap_iter)->reference_line().length() - truck_sl_on_overlap_lane.s();

      if (local_view_.routing->link_ids_size() > 0 && FLAGS_use_road_level_routing) {
        // Check lane matching with routing link ids
        if (!(*ego_iter)->reference_line().is_matched_routing_links() &&
            (*overlap_iter)->reference_line().is_matched_routing_links()) {
          ADEBUG << "overlapped lane match routing link_id";
          ego_lane_length = (*overlap_iter)->reference_line().length();
          truck_s_on_ego_lane = truck_sl_on_overlap_lane.s();
          ego_lane_id_ = overlap_id;
        } else if ((*ego_iter)->reference_line().is_matched_routing_links() &&
                 (*overlap_iter)->reference_line().is_matched_routing_links()) {
          if (FLAGS_use_lane_level_routing &&
              local_view_.routing->lane_ids_size() > 0) {
            if (!(*ego_iter)->reference_line().is_recommended_lane() &&
                (*overlap_iter)->reference_line().is_recommended_lane()) {
              ADEBUG << "overlapped lane is recommended lane";
              ego_lane_length = (*overlap_iter)->reference_line().length();
              truck_s_on_ego_lane = truck_sl_on_overlap_lane.s();
              ego_lane_id_ = overlap_id;
            }
          }
        }
      } else if (LeadVehicle::Instance()->is_valided() &&
                 !leader_lane_id.empty() && leader_lane_id != ego_lane_id_) {
        if (leader_lane_id == overlap_id) {
          ADEBUG << "leader lane id is overlapped with ego lane id, use leader "
                    "lane id, overlap_type: " << overlap_type;
          ego_lane_length = (*overlap_iter)->reference_line().length();
          truck_s_on_ego_lane = truck_sl_on_overlap_lane.s();
          ego_lane_id_ = overlap_id;
        } else {
          std::list<std::shared_ptr<ReferenceLineInfo>>::iterator leader_iter =
              std::find_if(
                  reference_line_infos_.begin(), reference_line_infos_.end(),
                  [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                    return ref->reference_line().id() == leader_lane_id;
                  });
          if (leader_iter != reference_line_infos_.end()) {
            int leader_lane_order =
                static_cast<int>((*leader_iter)->reference_line().lane_order());
            int ego_lane_order =
                static_cast<int>((*ego_iter)->reference_line().lane_order());
            auto overlap_lane_order = static_cast<int>(
                (*overlap_iter)->reference_line().lane_order());
            if (std::fabs(leader_lane_order - overlap_lane_order) <
                std::fabs(leader_lane_order - ego_lane_order)) {
              ADEBUG << "overlapped lane is closer to leader lane, use "
                        "overlapped lane";
              ego_lane_length = (*overlap_iter)->reference_line().length();
              truck_s_on_ego_lane = truck_sl_on_overlap_lane.s();
              ego_lane_id_ = overlap_id;
            }
          }
        }
      } else if (LeadVehicle::Instance()->is_valided() &&
                 !leader_lane_id.empty() && leader_lane_id == ego_lane_id_) {
        // Ego is already on the leader's lane at this split/cross. Keep
        // following the leader instead of switching to the geometrically
        // longer overlap lane; otherwise ego_lane_id_ flip-flops between the
        // two split branches every frame (leader-follow branch pulls it back
        // to the leader lane, the "longest front length" branch pushes it to
        // the longer branch).
        ADEBUG << "leader lane id is same as ego lane id, use leader lane id, "
                  "overlap_type: " << overlap_type;
        continue;
      } else {
        // find the longest one
        double ego_lane_front_length = ego_lane_length - truck_s_on_ego_lane;
        if (overlapped_lane_front_length > ego_lane_front_length + length_thr) {
          ego_lane_length = (*overlap_iter)->reference_line().length();
          truck_s_on_ego_lane = truck_sl_on_overlap_lane.s();
          ego_lane_id_ = overlap_id;
        } else {
          // select the lane whose order is closer to last ego lane
          std::list<std::shared_ptr<ReferenceLineInfo>>::iterator last_iter =
              std::find_if(
                  reference_line_infos_.begin(), reference_line_infos_.end(),
                  [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                    return ref->reference_line().id() == last_ego_lane_id_;
                  });
          if (last_iter == reference_line_infos_.end() ||
              ego_iter == reference_line_infos_.end()) {
            continue;
          }
          pnc::LaneOrder last_lane_order =
              (*last_iter)->reference_line().lane_order();
          pnc::LaneOrder ego_lane_order =
              (*ego_iter)->reference_line().lane_order();
          pnc::LaneOrder overlap_lane_order =
              (*overlap_iter)->reference_line().lane_order();
          int order_diff_ego_to_last =
              std::abs(static_cast<int>(ego_lane_order) -
                       static_cast<int>(last_lane_order));
          int order_diff_overlap_to_last =
              std::abs(static_cast<int>(overlap_lane_order) -
                       static_cast<int>(last_lane_order));
          if (order_diff_overlap_to_last < order_diff_ego_to_last) {
            ego_lane_length = (*overlap_iter)->reference_line().length();
            ego_lane_id_ = overlap_id;
          }
        }
      }
    }
  }

  // ADEBUG << "cost time for BuildReferenceLineInfo is: "
  //        << (pnc::Time::NowInSeconds() - time_1) * 1e3 << " ms";
  refline_info_build_time_ = (pnc::Time::NowInSeconds() - time_1) * 1e3;

  ADEBUG << "Ego lane id: " << ego_lane_id_;

  return !ego_lane_id_.empty() || has_lead_vehicle_ref_line ||
         has_target_vehicle_ref_line;
}

const std::shared_ptr<ReferenceLineInfo> Frame::FindNearestReferenceLineInfo(
    const double truck_x, const double truck_y) {
  double min_dis = std::numeric_limits<double>::infinity();
  pnc::Vec2d truck_xy(truck_x, truck_y);
  pnc::SLPoint truck_sl;
  std::shared_ptr<ReferenceLineInfo> nearest_ref_line_info;
  for (const auto& info : reference_line_infos_) {
    if (!info->reference_line().XYToSL(truck_xy, &truck_sl)) {
      continue;
    }
    if (std::fabs(truck_sl.l()) < min_dis) {
      min_dis = std::fabs(truck_sl.l());
      nearest_ref_line_info = info;
    }
  }
  constexpr double kLateralOffsetThreshold = 8.0;
  if (min_dis < kLateralOffsetThreshold) {
    return nearest_ref_line_info;
  }
  return nullptr;
}

const std::shared_ptr<ReferenceLineInfo> Frame::FindReferenceLineInfoById(
    std::string id) {
  std::list<std::shared_ptr<ReferenceLineInfo>>::iterator iter =
      std::find_if(reference_line_infos_.begin(), reference_line_infos_.end(),
                   [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                     return ref->reference_line().id() == id;
                   });
  if (iter != reference_line_infos_.end()) {
    return *iter;
  }
  return nullptr;
}

const std::shared_ptr<ReferenceLineInfo> Frame::FindReferenceLineInfoByOrder(
    int order) {
  std::list<std::shared_ptr<ReferenceLineInfo>>::iterator iter = std::find_if(
      reference_line_infos_.begin(), reference_line_infos_.end(),
      [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
        return static_cast<int>(ref->reference_line().lane_order()) == order;
      });
  if (iter != reference_line_infos_.end()) {
    return *iter;
  }
  return nullptr;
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

std::string Frame::FindExactAdjacentLaneId(const std::string& lane_id,
                                           const int lane_order,
                                           const std::string& direction) {
  std::string adjacent_id;
  if (lane_id == "") {
    return adjacent_id;
  }
  std::list<std::shared_ptr<ReferenceLineInfo>>::iterator cur_iter =
      std::find_if(reference_line_infos_.begin(), reference_line_infos_.end(),
                   [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                     return ref->reference_line().id() == lane_id &&
                            ref->reference_line().lane_order() == lane_order;
                   });
  if (cur_iter != reference_line_infos_.end()) {
    int adjacent_lane_order = 0;
    if (direction == "left") {
      adjacent_lane_order = (*cur_iter)->reference_line().lane_order() + 1;
    } else if (direction == "right") {
      adjacent_lane_order = (*cur_iter)->reference_line().lane_order() - 1;
    }
    std::list<std::shared_ptr<ReferenceLineInfo>>::iterator adjacent_iter =
        reference_line_infos_.end();

    if ((*cur_iter)->reference_line().is_matched_routing_links()) {
      adjacent_iter = std::find_if(
          reference_line_infos_.begin(), reference_line_infos_.end(),
          [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
            return ref->reference_line().lane_order() == adjacent_lane_order &&
                   ref->reference_line().is_matched_routing_links();
          });
    } else {
      adjacent_iter = std::find_if(
          reference_line_infos_.begin(), reference_line_infos_.end(),
          [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
            return ref->reference_line().lane_order() == adjacent_lane_order;
          });
    }

    if (adjacent_iter != reference_line_infos_.end()) {
      adjacent_id = (*adjacent_iter)->reference_line().id();
      ADEBUG << "curr_id: " << lane_id << ", direction: " << direction
             << ", adjacent_id: " << adjacent_id;
      if (RoadTopologyHelper::Instance()->IsOverlap(lane_id, adjacent_id)) {
        pnc::Vec2d truck_xy(planning_start_point_.path_point().x(),
                            planning_start_point_.path_point().y());
        pnc::SLPoint truck_sl;
        if (!(*cur_iter)->reference_line().XYToSL(truck_xy, &truck_sl)) {
          return adjacent_id;
        }
        pnc::SLPoint truck_sl_adjacent;
        if (!(*adjacent_iter)->reference_line().XYToSL(truck_xy, 
                                                       &truck_sl_adjacent)) {
          return adjacent_id;
        }
        // ADEBUG << "truck_sl.s(): " << truck_sl.s()
        //        << ", truck_sl_adjacent.s(): " << truck_sl_adjacent.s();
        // ADEBUG << "lane_id: " << lane_id << ", HasOverlap: "
        //        << RoadTopologyHelper::Instance()->HasOverlap(lane_id,
        //                                                      truck_sl.s())
        //        << ", adjacent_id: " << adjacent_id << ", HasOverlap: "
        //        << RoadTopologyHelper::Instance()->HasOverlap(
        //               adjacent_id, truck_sl_adjacent.s());
        if (!RoadTopologyHelper::Instance()->HasOverlap(lane_id,
                                                        truck_sl.s()) ||
            !RoadTopologyHelper::Instance()->HasOverlap(adjacent_id, 
                                                       truck_sl_adjacent.s())) {
          return adjacent_id;
        }
        return FindExactAdjacentLaneId(adjacent_id, adjacent_lane_order, direction);
      } else {
        return adjacent_id;
      }
    } else {
      return adjacent_id;
    }
  } else {
    return adjacent_id;
  }
}

void Frame::CalculationReferenceLineInfo() {
  const double time_1 = pnc::Time::NowInSeconds();
  ego_lane_dist_to_leader_line_ = 0.0;

  if (ego_lane_id_.empty()) {
    ADEBUG << "cannot find ego lane id";
    for (auto const& reference_line_info : reference_line_infos_) {
      auto type = reference_line_info->reference_line().platoon_property().type;
      if (type == planning::PlatooningRefLineProperty::Type::
                      LEADING_VEHICLE_CRUISE_PATH ||
          type == planning::PlatooningRefLineProperty::Type::
                      LEADING_VEHICLE_LANE_CHANGE_PATH) {
        ADEBUG << "found leading vehicle reference line";
        platoon_leader_reference_line_info_ = reference_line_info;
      } else if (type == planning::PlatooningRefLineProperty::Type::
                             SOCIAL_VEHICLE_CRUISE_PATH) {
        ADEBUG << "found social target vehicle reference line";
        social_target_vehicle_reference_line_info_ = reference_line_info;
      }
    }
    return;
  }

  std::string left_id, right_id;
  std::list<std::shared_ptr<ReferenceLineInfo>>::iterator ego_iter =
      std::find_if(reference_line_infos_.begin(), reference_line_infos_.end(),
                   [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                     return ref->reference_line().id() == ego_lane_id_;
                   });
  if (ego_iter != reference_line_infos_.end()) {
    cur_reference_line_info_ = *ego_iter;
    left_id = cur_reference_line_info_->reference_line().left_lane_id();
    right_id = cur_reference_line_info_->reference_line().right_lane_id();
    last_ego_lane_id_ = ego_lane_id_;
  } else {
    last_ego_lane_id_.clear();
  }

  auto left_lane_id = FindExactAdjacentLaneId(
      cur_reference_line_info_->reference_line().id(),
      cur_reference_line_info_->reference_line().lane_order(), "left");
  auto right_lane_id = FindExactAdjacentLaneId(
      cur_reference_line_info_->reference_line().id(),
      cur_reference_line_info_->reference_line().lane_order(), "right");
  pnc::LaneOrder left_lane_order = pnc::LaneOrder::UNKOWN_ORDER;
  pnc::LaneOrder right_lane_order = pnc::LaneOrder::UNKOWN_ORDER;
  for (auto const& reference_line_info : reference_line_infos_) {
    if (reference_line_info->reference_line().id() == left_lane_id) {
      left_lane_order = reference_line_info->reference_line().lane_order();
    }
    if (reference_line_info->reference_line().id() == right_lane_id) {
      right_lane_order = reference_line_info->reference_line().lane_order();
    }
  }
  auto left_left_lane_id =
      FindExactAdjacentLaneId(left_lane_id, left_lane_order, "left");
  auto right_right_lane_id =
      FindExactAdjacentLaneId(right_lane_id, right_lane_order, "right");
  ADEBUG << "curr_id: " << cur_reference_line_info_->reference_line().id()
         << ", left_lane_id: " << left_lane_id
         << ", left_left_lane_id: " << left_left_lane_id;
  ADEBUG << "curr_id: " << cur_reference_line_info_->reference_line().id()
         << ", right_lane_id: " << right_lane_id
         << ", right_right_lane_id: " << right_right_lane_id;

  left_reference_line_info_ = nullptr;
  right_reference_line_info_ = nullptr;
  left_left_reference_line_info_ = nullptr;
  right_right_reference_line_info_ = nullptr;
  for (auto const& reference_line_info : reference_line_infos_) {
    auto type = reference_line_info->reference_line().platoon_property().type;
    if (type == planning::PlatooningRefLineProperty::Type::
                    LEADING_VEHICLE_CRUISE_PATH ||
        type == planning::PlatooningRefLineProperty::Type::
                    LEADING_VEHICLE_LANE_CHANGE_PATH) {
      platoon_leader_reference_line_info_ = reference_line_info;
    }
    if (type ==
        planning::PlatooningRefLineProperty::Type::SOCIAL_VEHICLE_CRUISE_PATH) {
      social_target_vehicle_reference_line_info_ = reference_line_info;
    }
    if (reference_line_info->reference_line().id() == left_lane_id) {
      left_reference_line_info_ = reference_line_info;
    }
    if (reference_line_info->reference_line().id() == right_lane_id) {
      right_reference_line_info_ = reference_line_info;
    }
    if (reference_line_info->reference_line().id() == left_left_lane_id) {
      left_left_reference_line_info_ = reference_line_info;
    }
    if (reference_line_info->reference_line().id() == right_right_lane_id) {
      right_right_reference_line_info_ = reference_line_info;
    }
    if (reference_line_info->reference_line().lane_order() ==
            pnc::LaneOrder::FIRST_LANE &&
        reference_line_info->reference_line().is_emergency_lane()) {
      has_emergency_lane_ = true;
    }
  }
  ADEBUG << "has_emergency_lane_: " << has_emergency_lane_;
  ego_lane_dist_to_leader_line_ = MaxDistToLeaderLine();

  const double time_2 = pnc::Time::NowInSeconds();
  ADEBUG << "cost time for CalculationReferenceLineInfo is: "
         << (time_2 - time_1) * 1e3 << " ms";
}

double Frame::MaxDistToLeaderLine() {
  constexpr double kHorizon = 6.0;        // s，EUDM 推演时长
  constexpr double kMinLookAhead = 30.0;  // m
  constexpr double kStep = 2.0;           // m
  const auto leader_ref = platoon_leader_reference_line_info_;
  const auto ego_ref = FindReferenceLineInfoById(ego_lane_id_);
  if (leader_ref == nullptr || ego_ref == nullptr) {
    return 0.0;
  }
  const auto& leader_line = leader_ref->reference_line();
  const auto& ego_line = ego_ref->reference_line();
  const auto& start = planning_start_point_;
  pnc::SLPoint start_sl;
  if (!ego_line.XYToSL(
          pnc::Vec2d(start.path_point().x(), start.path_point().y()),
          &start_sl)) {
    return 0.0;
  }
  const double end_s =
      std::min(ego_line.length(),
               start_sl.s() + std::max(kMinLookAhead, start.v() * kHorizon));
  double max_dist = 0.0;
  for (double s = std::max(0.0, start_sl.s()); s <= end_s; s += kStep) {
    const auto pt = ego_line.GetReferencePoint(s);
    pnc::SLPoint sl;
    // 投到领航车线两端以外的点不算，那段没有线可比。
    if (!leader_line.XYToSL(pnc::Vec2d(pt.x(), pt.y()), &sl) ||
        sl.s() < 0.0 || sl.s() > leader_line.length()) {
      continue;
    }
    max_dist = std::max(max_dist, std::fabs(sl.l()));
  }
  return max_dist;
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

const Obstacle* Frame::CreateStopObstacle(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::string& obstacle_id, const double obstacle_s,
    const double obstacle_length, const double obstacle_width) {
  if (reference_line_info == nullptr) {
    AERROR << "reference_line_info nullptr";
    return nullptr;
  }

  const auto& reference_line = reference_line_info->reference_line();
  const double box_center_s = obstacle_s + obstacle_length / 2.0;
  auto box_center = reference_line.GetReferencePoint(box_center_s);
  double heading = box_center.theta();
  pnc::Box2d stop_wall_box{box_center, heading, obstacle_length,
                           obstacle_width};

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

const std::vector<std::string>& Frame::recommended_lane_ids() const {
  return recommended_lane_ids_;
}

const bool Frame::has_emergency_lane() const {
  return has_emergency_lane_;
}

const bool Frame::has_right_turn_lane() const {
  for (auto const& reference_line_info : reference_line_infos_) {
    if (reference_line_info->reference_line().is_right_turn_lane()) {
      return true;
    }
  }
  return false;
}

const std::tuple<bool, int, pnc::Vec2d> Frame::nearest_stop_line() const {
  return nearest_stop_line_;
}

const double Frame::nearest_stop_line_distance() const {
  return nearest_stop_line_distance_;
}

const std::vector<pnc::RoadMark> Frame::toll_gate_stop_lines() const {
  std::vector<pnc::RoadMark> toll_gate_stop_lines;
  for (const auto& lane_info : local_view_.em_lanes->lane_info()) {
    if (lane_info.road_mark().roadmark_type() == 301) {
      toll_gate_stop_lines.push_back(lane_info.road_mark());
    }
  }
  return toll_gate_stop_lines;
}

const pnc::TollGate& Frame::GetTollGateStatus() const {
  if (local_view_.toll_access == nullptr) {
    return pnc::TollGate::default_instance();
  }
  return local_view_.toll_access->toll_gate_status();
}

const pnc::TruckState& Frame::truck_state() const { return truck_state_; }

const pnc::TrajectoryPoint& Frame::planning_start_point() const {
  return planning_start_point_;
}

const bool Frame::is_near_destination() const { return is_near_destination_; };

void Frame::CheckNearDestination() {
  if (!local_view_.routing->valid()) {
    start_hnp_near_destination_ = true;  // routing topic may be lost within the
                                         // first few seconds after starting AD"
    return;
  }
  if (!cur_reference_line_info_) {
    return;
  }

  const pnc::Vec2d destination_xy = destination();
  pnc::SLPoint destination_sl;
  bool status = cur_reference_line_info_->reference_line().XYToSL(
      destination_xy, &destination_sl);
  if (!status) {
    return;
  }

  double distance =
      std::hypot(destination_xy.x() - truck_state_.tractor_state().x(),
                 destination_xy.y() - truck_state_.tractor_state().y());

  double left_road_width = 5.0;
  double right_road_width = 5.0;
  cur_reference_line_info_->reference_line().GetRoadWidth(
      destination_sl.s(), &left_road_width, &right_road_width);
  left_road_width = std::max(left_road_width, 5.0);
  right_road_width = std::max(right_road_width, 5.0);
  // ADEBUG << "destination, x: " << destination_xy.x() << ", y: " <<
  // destination_xy.y(); ADEBUG << "distance to destination: " << distance
  //        << ", destination_sl.l(): " << destination_sl.l()
  //        << ", left_road_width: " << left_road_width
  //        << ", right_road_width: " << right_road_width;
  if (distance < 70.0 && destination_sl.l() < left_road_width &&
      destination_sl.l() > -right_road_width) {
    is_near_destination_ = true;
  } else {
    is_near_destination_ = false;
  }

  pnc::HNPStatus::Status hnp_work_status = local_view_.HNP_status->status();
  if ((last_hnp_work_status_ != pnc::HNPStatus::HNP_CONTROL &&
       last_hnp_work_status_ != pnc::HNPStatus::HNP_MRM_1) &&
      (hnp_work_status == pnc::HNPStatus::HNP_CONTROL ||
       hnp_work_status == pnc::HNPStatus::HNP_MRM_1)) {
    start_hnp_near_destination_ = is_near_destination_;
  }

  if (!is_near_destination_) {
    start_hnp_near_destination_ = is_near_destination_;
  }

  if (start_hnp_near_destination_) {
    is_near_destination_ = false;
  }

  ADEBUG << "start_hnp_near_destination_: " << start_hnp_near_destination_
         << ", is_near_destination_: " << is_near_destination_;
  return;
}

void Frame::DestinationConvert() {
  auto localize_pose = pnc::TruckStateProvider::localize_pose();
  double destination_x = local_view_.routing->destination().x();
  double destination_y = local_view_.routing->destination().y();
  // ADEBUG << "Befroe trans, destination_x: " << destination_x
  //        << ", destination_y: " << destination_y;

  // if (FLAGS_enable_destination_configs) {
  //   double latitude = local_view_.localization->latitude();
  //   double longitude = local_view_.localization->longitude();
  //   double utm_x, utm_y;
  //   ProjectionTool::convert_lonlat2utm(longitude, latitude, utm_x, utm_y);
  //   double heading = local_view_.localization->gloal_localize().theta();
  //   // ADEBUG << "latitude: " << latitude << ", longitude: " << longitude
  //   //        << ", utm_x: " << utm_x << ", utm_y: " << utm_y;
  //   deepway::pnc::TransformLocalToVehicleCoord(utm_x, utm_y, heading,
  //                                              &destination_x, &destination_y);
  // } else {
  //   deepway::pnc::TransformLocalToVehicleCoord(
  //       local_view_.localization->gloal_localize().x(),
  //       local_view_.localization->gloal_localize().y(),
  //       local_view_.localization->gloal_localize().theta(), &destination_x,
  //       &destination_y);
  // }

  double latitude = local_view_.localization->latitude();
  double longitude = local_view_.localization->longitude();
  double utm_x, utm_y;
  ProjectionTool::convert_lonlat2utm(longitude, latitude, utm_x, utm_y);
  double heading = local_view_.localization->gloal_localize().theta();
  // ADEBUG << "latitude: " << latitude << ", longitude: " << longitude
  //        << ", utm_x: " << utm_x << ", utm_y: " << utm_y;
  deepway::pnc::TransformLocalToVehicleCoord(utm_x, utm_y, heading,
                                             &destination_x, &destination_y);

  ADEBUG << "destination_x: " << destination_x
         << ", destination_y: " << destination_y;
  destination_xy_.set_x(destination_x);
  destination_xy_.set_y(destination_y);
}

//TODO(liuzhenhuan):temp funciton for lane_change_by_panel
pnc::TurnSignal Frame::LaneChangeByPanel() const{
  if(local_view_.lane_change_by_paddle->lane_change_command_from_panel == -1) {
    return pnc::TurnSignal::TURN_LEFT;
  } else if(local_view_.lane_change_by_paddle->lane_change_command_from_panel == 1) {
    return pnc::TurnSignal::TURN_RIGHT;
  } else if(local_view_.lane_change_by_paddle->lane_change_command_from_panel == 0) {
    return pnc::TurnSignal::TURN_NONE;
  }
  return pnc::TurnSignal::TURN_NONE;
}

//TODO(liuzhenhuan):temp funciton for lane_change_by_panel
bool Frame::LaneChangeByPanelTriggerStatus() const {
  if(local_view_.lane_change_by_paddle->lane_change_trigger) {
    return true;
  } else {
    return false;
  }
}

bool Frame::TrafficLightLaneChangeByRemote() const {
  return local_view_.chassis_info->vehicle_body_info().sim_traffic_light();
}

bool Frame::EmergencyStopByRemote() const {
  return local_view_.chassis_info->vehicle_body_info().sim_traffic_light();
}

bool Frame::PulloverSignalByPanel() const {
  return local_view_.lane_change_by_paddle->lane_change_command_from_panel ==
         2.0;
}

bool Frame::IsCurrentLaneMarkingValid() const {
  if (cur_reference_line_info_ == nullptr ||
      FLAGS_set_current_lane_mark_invalid) {
    return false;
  }
  if (cur_reference_line_info_->reference_line().left_lane_marking_quality() ==
          pnc::LaneMarkingQuality::MARKING_VALID &&
      cur_reference_line_info_->reference_line().right_lane_marking_quality() ==
          pnc::LaneMarkingQuality::MARKING_VALID) {
    return true;
  }
  return false;
}

const pnc::Vec2d& Frame::destination() const { return destination_xy_; }

void Frame::BuildRoadChangeInfo() {

  if ((local_view_.routing->direction() == pnc::Routing::FORWARD ||
       local_view_.routing->direction() == pnc::Routing::NA) &&
      lane_ids_.size() > 1) {
    return;
  }

  change_point_xy_.set_x(local_view_.routing->change_point().x());
  change_point_xy_.set_y(local_view_.routing->change_point().y());
  change_direction_ = local_view_.routing->direction();

  //TODO(mpt): What is its purpose?
  lane_ids_.clear();
  if (cur_reference_line_info_) {
    lane_ids_.emplace_back(cur_reference_line_info_->reference_line().id());
  }
  switch (change_direction_) {
    case pnc::Routing::LEFT:
      if (left_reference_line_info_ &&
        !left_reference_line_info_->reference_line().is_death_lane().first &&
        !left_reference_line_info_->reference_line().is_emergency_lane()) {
        lane_ids_.emplace_back(
            left_reference_line_info_->reference_line().id());
      }
      break;
    case pnc::Routing::RIGHT:
      if (right_reference_line_info_ &&
        !right_reference_line_info_->reference_line().is_death_lane().first && 
        !right_reference_line_info_->reference_line().is_emergency_lane()) {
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
  auto equal = [](const double x, const double y) { 
    return std::fabs(x - y) < 1e-6; 
  };

  if (equal(0, change_point_xy_.x()) && equal(0, change_point_xy_.y())) {
    return std::numeric_limits<double>::max();
  }

  static double negative_distance = 1.0;
  static pnc::Vec2d last_change_point_xy;
  if (!equal(last_change_point_xy.x(), change_point_xy_.x()) ||
      !equal(last_change_point_xy.y(), change_point_xy_.y())) {
    negative_distance = 1.0;
  }
  last_change_point_xy = change_point_xy_;
  auto localize_pose = pnc::TruckStateProvider::localize_pose();
  double local_x = change_point_xy_.x();
  double local_y = change_point_xy_.y();
  
  if (!FLAGS_use_utm_coordinate) { 
    double latitude = local_view_.localization->latitude();
    double longitude = local_view_.localization->longitude();
    double utm_x, utm_y;
    ProjectionTool::convert_lonlat2utm(longitude, latitude, utm_x, utm_y);
    double heading = local_view_.localization->gloal_localize().theta();
    deepway::pnc::TransformLocalToVehicleCoord(utm_x, utm_y, heading,
                                               &local_x, &local_y);
  }

  // deepway::pnc::TransformLocalToVehicleCoord(
  //     local_view_.localization->gloal_localize().x(),
  //     local_view_.localization->gloal_localize().y(),
  //     local_view_.localization->gloal_localize().theta(), &local_x, &local_y);

  double distance = negative_distance * std::hypot(local_x -truck_state_.tractor_state().x(), 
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

  if (distance > 0 && distance < 200 && point_sl.l() < 3.0 &&
      point_sl.s() < cur_reference_line_info_->reference_line().length()) {
    double s_diff = point_sl.s() - truck_sl.s();
    if (s_diff < 0.0) {
      negative_distance = -1.0;
    }
    ADEBUG << "extremely close to change point " << s_diff;
    return s_diff;
  }

  ADEBUG << "change point dis = " << distance;
  return distance;
}

const std::vector<std::string>& Frame::LanesToChangePoint() const {
  return lane_ids_;
}

const pnc::Routing::DirectionType& Frame::DirectionToChangePoint() const {
  return change_direction_;
}

void Frame::TrafficRuleDecider() {
  SetCruiseSpeedForDeathLane();
  CalculateNearestStopLine();
  TrafficLightDecider();
  if (internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::LANE_FOLLOW) {
    RightTurnYieldDecider();
  }
}

void Frame::TrafficLightDecider() {
  if (!cur_reference_line_info_) {
    return;
  }
  const auto& reference_line = cur_reference_line_info_->reference_line();
  if (!std::get<0>(nearest_stop_line_)) {
    traffic_light_red_counter_ = 0;
    green_light_color_queue_.clear();
    yellow_light_color_queue_.clear();
    can_see_traffic_light_ = false;
    set_cruise_speed_for_traffic_light_ = false;
    return;
  }

  pnc::SLPoint stop_line_center_sl;
  if (!reference_line.XYToSL(std::get<2>(nearest_stop_line_),
                             &stop_line_center_sl)) {
    return;
  }

  const double stop_line_s = stop_line_center_sl.s();
  if (stop_line_s < 0 || stop_line_s > reference_line.length()) {
    ADEBUG << "stop_line_s[" << stop_line_s << "] is not on reference line";
    return;
  }

  double ego_front_end_s =
      cur_reference_line_info_->tractor_sl_boundary().end_s();
  double back_end_buffer = -5.0;
  double ego_back_end_s =
      (cur_reference_line_info_->trailer_sl_boundary_vailed()
          ? cur_reference_line_info_->trailer_sl_boundary().start_s()
          : cur_reference_line_info_->tractor_sl_boundary().start_s()) +
                back_end_buffer;
  double front_end_to_stop_line = stop_line_s - ego_front_end_s;
  double back_end_to_stop_line = stop_line_s - ego_back_end_s;
  ADEBUG << "front_end_to_stop_line: " << front_end_to_stop_line
         << ", back_end_to_stop_line: " << back_end_to_stop_line
         << ", ego_front_end_s: " << ego_front_end_s
         << ", ego_back_end_s: " << ego_back_end_s
         << ", stop_line_s: " << stop_line_s << ", trailer_sl_boundary_vailed: "
         << cur_reference_line_info_->trailer_sl_boundary_vailed();
  if (back_end_to_stop_line < 0.0 || back_end_to_stop_line > 120.0) {
    ADEBUG << "back_end_to_stop_line distance not in [0.0, 120]";
    return;
  }

  pnc::TrafficLight nearest_light;
  bool has_valid_nearest_traffic_light = GetNearestTrafficLight(&nearest_light);
  if (internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::LANE_FOLLOW) {
    AdjustCruiseSpeedForTrafficLight(has_valid_nearest_traffic_light,
                                     nearest_light, front_end_to_stop_line);
  }
  bool is_green_blinking =
      CheckGreenLightBlinking(has_valid_nearest_traffic_light, nearest_light);
  bool is_yellow_blinking =
      CheckYellowLightBlinking(has_valid_nearest_traffic_light, nearest_light);

  if (is_yellow_blinking) {
    traffic_light_yellow_blinking_counter_++;
  } else {
    traffic_light_yellow_blinking_counter_-= 2;
    traffic_light_yellow_blinking_counter_ = traffic_light_yellow_blinking_counter_ < 0
                                                 ? 0
                                                 : traffic_light_yellow_blinking_counter_;
  }
  const int yellow_blinking_connter_thres = 20;
  bool is_yellow_blinking_continuously = false;
  if (traffic_light_yellow_blinking_counter_ > yellow_blinking_connter_thres) {
    is_yellow_blinking_continuously = true;
  }
  if (internal_->planning_status().scenario_status().scenario_type() ==
      pnc::ScenarioType::PLATOON) {
    if (is_yellow_blinking || nearest_light.color() == pnc::TrafficLight::YELLOW) {
      is_yellow_blinking_continuously = true;
    }
  }
  ADEBUG << "is_green_blinking: " << is_green_blinking
         << ", is_yellow_blinking: " << is_yellow_blinking
         << ", traffic_light_yellow_blinking_counter_: "
         << traffic_light_yellow_blinking_counter_
         << ", is_yellow_blinking_continuously: "
         << is_yellow_blinking_continuously;

  const int max_counter = 10;
  const int counter_threshold = 2;
  if ((has_valid_nearest_traffic_light && !is_yellow_blinking_continuously &&
       (nearest_light.color() == pnc::TrafficLight::YELLOW ||
        nearest_light.color() == pnc::TrafficLight::RED)) ||
      is_green_blinking ||
      (is_yellow_blinking && !is_yellow_blinking_continuously)) {
    traffic_light_red_counter_++;
    traffic_light_red_counter_ = traffic_light_red_counter_ > max_counter
                                     ? max_counter
                                     : traffic_light_red_counter_;
    ADEBUG << "has valid traffic light and nearest_light color is not GREEN";
  } else {
    if (traffic_light_red_counter_ > counter_threshold) {
      if (FLAGS_drive_off_must_see_green_light) {
        if (has_valid_nearest_traffic_light &&
            nearest_light.color() == pnc::TrafficLight::GREEN) {
          traffic_light_red_counter_--;
          traffic_light_red_counter_ =
              traffic_light_red_counter_ < 0 ? 0 : traffic_light_red_counter_;
          ADEBUG << "drive_off_must_see_green_light = true, has valid traffic "
                    "light and nearest_light color is GREEN";
        }
      } else {
        if (!has_valid_nearest_traffic_light ||
            nearest_light.color() == pnc::TrafficLight::GREEN ||
            is_yellow_blinking_continuously) {
          traffic_light_red_counter_--;
          traffic_light_red_counter_ =
              traffic_light_red_counter_ < 0 ? 0 : traffic_light_red_counter_;
          ADEBUG << "drive_off_must_see_green_light = false, not has valid "
                    "traffic light or nearest_light color is GREEN or yellow "
                    "light blinking continuously";
        }
      }

    } else {
      if (!has_valid_nearest_traffic_light ||
          nearest_light.color() == pnc::TrafficLight::GREEN || is_yellow_blinking_continuously) {
        traffic_light_red_counter_--;
        traffic_light_red_counter_ =
            traffic_light_red_counter_ < 0 ? 0 : traffic_light_red_counter_;
        ADEBUG << "not has valid traffic light or nearest_light color is GREEN "
                  " or yellow light blinking continuously";
      }
    }
  }
  ADEBUG << "traffic_light_red_counter_: " << traffic_light_red_counter_;

  if (traffic_light_red_counter_ > counter_threshold || is_green_blinking) {
    const double stop_buffer = -2.0;
    double stop_distance = 0.0;;
    double min_acc = -6.0;
    double min_jerk = -8.0;
    bool can_stop_before_stop_line = true;
    bool can_stop_back_end_before_stop_line = true;
    if (is_green_blinking && traffic_light_red_counter_ <= counter_threshold) {
      ADEBUG << "Green light is blinking, use comfortable acc and jerk";
      min_acc = -4.0;
      min_jerk = -3.0;
      can_stop_before_stop_line = planning::util::CanStopBeforeStopLine(
        ego_front_end_s, stop_line_s, planning_start_point_.v(),
        planning_start_point_.a(), min_jerk, min_acc);
      ADEBUG << "can_stop_before_stop_line: " << can_stop_before_stop_line
             << ", init_v: " << planning_start_point_.v()
             << ", init_a: " << planning_start_point_.a();
      if (!can_stop_before_stop_line) {
        ADEBUG << "green light blinking, stop distance is small for slow down "
                  "comfortably, SKIP!";
        return;
      }
      stop_distance = stop_buffer;
      ADEBUG << "green light blinking, stop comfortably";
    } else {
      can_stop_before_stop_line = planning::util::CanStopBeforeStopLine(
          ego_front_end_s, stop_line_s, planning_start_point_.v(),
          planning_start_point_.a(), min_jerk, min_acc);
      can_stop_back_end_before_stop_line =
          planning::util::CanStopBeforeStopLine(
              ego_back_end_s, stop_line_s, planning_start_point_.v(),
              planning_start_point_.a(), min_jerk, min_acc);
      ADEBUG << "can_stop_before_stop_line: " << can_stop_before_stop_line
             << ", can_stop_back_end_before_stop_line: "
             << can_stop_back_end_before_stop_line
             << ", init_v: " << planning_start_point_.v()
             << ", init_a: " << planning_start_point_.a();
      if (can_stop_before_stop_line) {
        ADEBUG << "can stop before stop line";
        stop_distance = stop_buffer;
      } else if (can_stop_back_end_before_stop_line) {
        ADEBUG << "cannot stop before stop line, can stop back end before "
                  "stop line";
        double init_v = planning_start_point_.v();
        double slow_down_s = -(init_v * init_v) / (2 * min_acc);
        double buffer = ego_front_end_s + slow_down_s - stop_line_s;
        double max_buffer = ego_front_end_s - ego_back_end_s;
        ADEBUG << "buffer: " << buffer << ", max_buffer: " << max_buffer
               << ", ego_front_end_s: " << ego_front_end_s
               << ", slow_down_s: " << slow_down_s
               << ", stop_line_s: " << stop_line_s;
        buffer = std::min(std::max(0.0, buffer), max_buffer);
        stop_distance = stop_buffer - buffer;
      } else {
        ADEBUG << "cannot stop back end before stop line, SKIP red light";
        return;
      }
    }

    const std::string stop_wall_id = "8500000" + reference_line.id();
    const double stop_wall_length = 0.5;
    const double stop_wall_width = 12.0;
    stop_distance += stop_wall_length / 2;
    ADEBUG << "Create stop wall for red traffic light, stop_line_s: "
           << stop_line_s << ", stop_distance: " << stop_distance;
    const auto* obstacle =
        CreateStopObstacle(cur_reference_line_info_, stop_wall_id, stop_line_s,
                           stop_wall_length, stop_wall_width);
    if (!obstacle) {
      AERROR << "Failed to create obstacle [" << stop_wall_id << "]";
      return;
    }
    planning::util::BuildStopDecision(obstacle, stop_line_s, stop_distance,
                                      cur_reference_line_info_);
    if (left_reference_line_info_ != nullptr) {
      pnc::SLPoint left_stop_line_center_sl;
      if (!left_reference_line_info_->reference_line().XYToSL(
              std::get<2>(nearest_stop_line_), &left_stop_line_center_sl)) {
        ADEBUG << "XYToSL in left reference line failed.";
      } else {
        planning::util::BuildStopDecision(
            obstacle, left_stop_line_center_sl.s(), stop_distance,
            left_reference_line_info_);
      }
    }
    if (right_reference_line_info_ != nullptr) {
      pnc::SLPoint right_stop_line_center_sl;
      if (!right_reference_line_info_->reference_line().XYToSL(
              std::get<2>(nearest_stop_line_), &right_stop_line_center_sl)) {
        ADEBUG << "XYToSL in right reference line failed.";
      } else {
        planning::util::BuildStopDecision(
            obstacle, right_stop_line_center_sl.s(), stop_distance,
            right_reference_line_info_);
      }
    }
    if (platoon_leader_reference_line_info_ != nullptr) {
      pnc::SLPoint platoon_stop_line_center_sl;
      if (!platoon_leader_reference_line_info_->reference_line().XYToSL(
              std::get<2>(nearest_stop_line_), &platoon_stop_line_center_sl)) {
        ADEBUG << "XYToSL in platoon reference line failed.";
      } else {
        planning::util::BuildStopDecision(
            obstacle, platoon_stop_line_center_sl.s(), stop_distance,
            platoon_leader_reference_line_info_);
      }
    }
    if (social_target_vehicle_reference_line_info_ != nullptr) {
      pnc::SLPoint target_vehicel_stop_line_center_sl;
      if (!social_target_vehicle_reference_line_info_->reference_line().XYToSL(
              std::get<2>(nearest_stop_line_),
              &target_vehicel_stop_line_center_sl)) {
        ADEBUG << "XYToSL in target vehicel reference line failed.";
      } else {
        planning::util::BuildStopDecision(
            obstacle, target_vehicel_stop_line_center_sl.s(), stop_distance,
            social_target_vehicle_reference_line_info_);
      }
    }
    auto overlap_lane_ids =
        RoadTopologyHelper::Instance()->GetOverlapLaneIds(ego_lane_id_);
    for (auto& overlap_id : overlap_lane_ids) {
      std::list<std::shared_ptr<ReferenceLineInfo>>::iterator overlap_iter =
          std::find_if(reference_line_infos_.begin(),
                       reference_line_infos_.end(),
                       [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                         return ref->reference_line().id() == overlap_id;
                       });
      if (overlap_iter != reference_line_infos_.end()) {
        pnc::SLPoint overlap_stop_line_center_sl;
        if (!(*overlap_iter)
                 ->reference_line()
                 .XYToSL(std::get<2>(nearest_stop_line_),
                         &overlap_stop_line_center_sl)) {
          ADEBUG << "XYToSL in overlap reference line failed.";
        } else {
          planning::util::BuildStopDecision(obstacle,
                                            overlap_stop_line_center_sl.s(),
                                            stop_distance, *overlap_iter);
        }
      }
    }
    // set cruise speed to avoid unnecessary accelerating
    double speed_limit_red_light = 3.0;
    double speed_buffer = 0.3;
    double cruise_speed = planning_start_point_.v() + speed_buffer;
    cruise_speed = std::max(speed_limit_red_light, cruise_speed);
    ADEBUG << "planning_start_point_.v(): " << planning_start_point_.v()
           << ", planning_start_point_.a(): " << planning_start_point_.a();
    if (front_end_to_stop_line < 100.0 && front_end_to_stop_line > 10.0) {
      cruise_speed =
          std::min(cruise_speed, cur_reference_line_info_->cruise_speed());
      cur_reference_line_info_->set_cruise_speed(cruise_speed);
      if (left_reference_line_info_) {
        cruise_speed =
            std::min(cruise_speed, left_reference_line_info_->cruise_speed());
        left_reference_line_info_->set_cruise_speed(cruise_speed);
      }
      if (right_reference_line_info_) {
        cruise_speed =
            std::min(cruise_speed, right_reference_line_info_->cruise_speed());
        right_reference_line_info_->set_cruise_speed(cruise_speed);
      }
    }
  }
}

void Frame::RightTurnYieldDecider() {
  if (!cur_reference_line_info_) {
    return;
  } 
  const auto& reference_line = cur_reference_line_info_->reference_line();

  double ego_front_edge_s =
      cur_reference_line_info_->tractor_sl_boundary().end_s();
  double distance_to_right_turn = 0.0;
  reference_line.DistanceToTurn(ego_front_edge_s, &distance_to_right_turn);
  ADEBUG << "distance_to_right_turn: " << distance_to_right_turn;
  bool in_right_turn_lane = (distance_to_right_turn > -pnc::kMathEpsilon &&
                             distance_to_right_turn < 30.0);

  if (!in_right_turn_lane || !std::get<0>(nearest_stop_line_)) {
    stopped_stop_line_id_ = 0;
    return;
  }
  ADEBUG << "In right turn lane, and encounter a stop line.";
  if (std::get<1>(nearest_stop_line_) == stopped_stop_line_id_) {
    ADEBUG << "stop line [" << stopped_stop_line_id_ << "] has stopped, skip";
    return;
  }
  pnc::SLPoint stop_line_center_sl;
  if (!reference_line.XYToSL(std::get<2>(nearest_stop_line_),
                             &stop_line_center_sl)) {
    return;
  }
  const double stop_line_s = stop_line_center_sl.s();
  if (stop_line_s < 0 || stop_line_s > reference_line.length()) {
    ADEBUG << "stop_line_s[" << stop_line_s << "] is not on reference line";
    return;
  }
       
  ADEBUG << "ego_front_edge_s: " << ego_front_edge_s
         << ", stop_line_s: " << stop_line_s;
  double distance = stop_line_s - ego_front_edge_s;
  if (distance < 0.0 || distance > 120.0) {
    ADEBUG << "Stop line's distance not in [0, 120]";
    return;
  }
  
  const double stop_speed = 2.0;
  if (distance >= 0.0 && distance < 20.0 &&
      pnc::TruckStateProvider::speed() < stop_speed) {
    ADEBUG << "Stopped in front of stop line["
           << std::get<1>(nearest_stop_line_) << "], distance: " << distance;
    stopped_stop_line_id_ = std::get<1>(nearest_stop_line_);
    return;
  }

  ADEBUG << "Create stop wall for right turn yield, stop_line_s: "
         << stop_line_s;
  const std::string stop_wall_id = "8600000" + reference_line.id();
  const double stop_wall_length = 0.5;
  const double stop_wall_width = 12.0;
  const auto* obstacle =
      CreateStopObstacle(cur_reference_line_info_, stop_wall_id, stop_line_s,
                         stop_wall_length, stop_wall_width);
  if (!obstacle) {
    AERROR << "Failed to create obstacle [" << stop_wall_id << "]";
    return;
  }
  const double stop_buffer = -3.0;
  const double stop_distance = stop_wall_length / 2 + stop_buffer;
  planning::util::BuildStopDecision(obstacle, stop_line_s, stop_distance,
                                    cur_reference_line_info_);
  if (left_reference_line_info_ != nullptr) {
    pnc::SLPoint left_stop_line_center_sl;
    if (!left_reference_line_info_->reference_line().XYToSL(
            std::get<2>(nearest_stop_line_), &left_stop_line_center_sl)) {
      ADEBUG << "XYToSL in left reference line failed.";
    } else {
      planning::util::BuildStopDecision(obstacle, left_stop_line_center_sl.s(),
                                        stop_distance,
                                        left_reference_line_info_);
    }
  }
  if (right_reference_line_info_ != nullptr) {
    pnc::SLPoint right_stop_line_center_sl;
    if (!right_reference_line_info_->reference_line().XYToSL(
            std::get<2>(nearest_stop_line_), &right_stop_line_center_sl)) {
      ADEBUG << "XYToSL in right reference line failed.";
    } else {
      planning::util::BuildStopDecision(obstacle, right_stop_line_center_sl.s(),
                                        stop_distance,
                                        right_reference_line_info_);
    }
  }
  auto overlap_lane_ids =
      RoadTopologyHelper::Instance()->GetOverlapLaneIds(ego_lane_id_);
  for (auto& overlap_id : overlap_lane_ids) {
    std::list<std::shared_ptr<ReferenceLineInfo>>::iterator overlap_iter =
        std::find_if(reference_line_infos_.begin(), reference_line_infos_.end(),
                     [&](std::shared_ptr<planning::ReferenceLineInfo>& ref) {
                       return ref->reference_line().id() == overlap_id;
                     });
    if (overlap_iter != reference_line_infos_.end()) {
      pnc::SLPoint overlap_stop_line_center_sl;
      if (!(*overlap_iter)
               ->reference_line()
               .XYToSL(std::get<2>(nearest_stop_line_),
                       &overlap_stop_line_center_sl)) {
        ADEBUG << "XYToSL in overlap reference line failed.";
      } else {
        planning::util::BuildStopDecision(obstacle,
                                          overlap_stop_line_center_sl.s(),
                                          stop_distance, *overlap_iter);
      }
    }
  }
}

void Frame::SetCruiseSpeedForDeathLane() {
  // set criuse speed for death lane considering lane order (trick
  // for Hefei demo)
  if (cur_reference_line_info_ == nullptr) {
    return;
  }
  if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON) {
    return;
  }
  std::pair<bool, double> is_current_lane_death =
      cur_reference_line_info_->reference_line().is_death_lane();
  if (!is_current_lane_death.first ||
      cur_reference_line_info_->reference_line().is_right_turn_lane()) {
    return;
  }
  if (is_current_lane_death.second < 0.0) {
    return;
  }
  pnc::LaneOrder cur_lane_order =
      cur_reference_line_info_->reference_line().lane_order();
  // find the nearest non-death lane
  int min_order_diff = std::numeric_limits<int>::max();
  bool has_non_death_lane = false;
  for (auto& reference_line_info : reference_line_infos_) {
    if (reference_line_info == nullptr) {
      continue;
    }
    auto& reference_line = reference_line_info->reference_line();
    if (reference_line.is_death_lane().first) {
      continue;
    }
    has_non_death_lane = true;
    int order_diff = std::abs(static_cast<int>(reference_line.lane_order()) -
                              static_cast<int>(cur_lane_order));
    if (order_diff < min_order_diff) {
      min_order_diff = order_diff;
    }
  }

  if (!has_non_death_lane) {
    ADEBUG << "all lanes are death lane";
    return;
  }

  constexpr double speed_step = 25.0;
  const double min_target_speed = 3.0;
  const double slow_down_start = 200.0 + min_order_diff * speed_step;
  const double slow_down_end = 25.0 + min_order_diff * speed_step;
  ADEBUG << "min_order_diff: " << min_order_diff
         << ", slow_down_start: " << slow_down_start
         << ", slow_down_end: " << slow_down_end;

  double speed_limit = 120.0 / 3.6;
  pnc::Vec2d truck_xy{planning_start_point_.path_point().x(),
                      planning_start_point_.path_point().y()};
  pnc::SLPoint truck_sl;
  cur_reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
  if (FLAGS_enable_map_speed_limit &&
      !cur_reference_line_info_->reference_line().GetSpeedLimitFromS(
          truck_sl.s(), &speed_limit)) {
    AERROR << "Error in get frenet points speed limit";
    return;
  }
  double target_speed = std::min(speed_limit, FLAGS_default_cruise_speed);
  // double target_speed = FLAGS_default_cruise_speed;
  double speed = (is_current_lane_death.second - slow_down_end) /
                 (slow_down_start - slow_down_end) * target_speed;
  speed = std::max(min_target_speed, std::min(speed, target_speed));
  ADEBUG << "target_speed: " << target_speed << ", speed: " << speed;
  cur_reference_line_info_->set_cruise_speed(speed);
}

void Frame::CalculateNearestStopLine() {
  if (!cur_reference_line_info_) {
    return;
  }
  // const auto& reference_line = cur_reference_line_info_->reference_line();
  for (const auto& lane_info : local_view_.em_lanes->lane_info()) {
    if (ego_lane_id_ == std::to_string(lane_info.lane_id())) {
      if (lane_info.road_mark().roadmark_id() != 0 &&
          lane_info.road_mark().roadmark_type() == 5) {
        pnc::Vec2d center(lane_info.road_mark().mark_center().x(),
                          lane_info.road_mark().mark_center().y());
        nearest_stop_line_ =
            std::make_tuple(true, lane_info.road_mark().roadmark_id(), center);
        ADEBUG << "Encounter a traffic light stop line, id: "
               << lane_info.road_mark().roadmark_id() << ", center: ("
               << center.x() << ", " << center.y() << ")";
      }
      break;
    }
  }
  if (std::get<0>(nearest_stop_line_)) {
    pnc::SLPoint stop_line_center_sl;
    cur_reference_line_info_->reference_line().XYToSL(
        std::get<2>(nearest_stop_line_), &stop_line_center_sl);
    double ego_front_end_s =
        cur_reference_line_info_->tractor_sl_boundary().end_s();
    nearest_stop_line_distance_ = stop_line_center_sl.s() - ego_front_end_s;
  } else {
    nearest_stop_line_distance_ = std::numeric_limits<double>::infinity();
  }
  return;
}

bool Frame::GetNearestTrafficLight(pnc::TrafficLight* const nearest_light) {
  double nearest_light_distance = std::numeric_limits<double>::infinity();
  bool has_valid_nearest_traffic_light = false;
  for (const auto& light : local_view_.traffic_lights->traffic_light()) {
    ADEBUG << "traffic light, laneids: " << light.lane_ids()
           << ", x: " << light.position().x() << ", color: " << light.color();
    bool traffic_light_in_lane = false;
    for (const auto lane_id :
         cur_reference_line_info_->reference_line().GetHdMapLaneIds()) {
      std::string current_id = lane_id;
      current_id += ',';
      if (light.lane_ids().find(current_id) != std::string::npos) {
        traffic_light_in_lane = true;
        break;
      }
    }
    if (traffic_light_in_lane) {
      if (nearest_light->lane_ids().empty()) {
        ADEBUG << "not has nearest light";
        has_valid_nearest_traffic_light = true;
        nearest_light_distance = light.position().x();
        *nearest_light = light;
        continue;
      }
      if (light.color() == nearest_light->color()) {
        ADEBUG << "color is same, use nearer light";
        if (light.position().x() < nearest_light_distance) {
          has_valid_nearest_traffic_light = true;
          nearest_light_distance = light.position().x();
          *nearest_light = light;
        }
      } else {
        ADEBUG << "color is different";
        if (std::abs(light.position().x() - nearest_light->position().x()) <
            10.0) {
          ADEBUG << "distance is nearly the same, green light has priority";
          if (light.color() == pnc::TrafficLight::GREEN) {
            has_valid_nearest_traffic_light = true;
            nearest_light_distance = light.position().x();
            *nearest_light = light;
          }
        } else {
          ADEBUG << "distance larger than 10 m, use nearer light";
          if (light.position().x() < nearest_light_distance) {
            has_valid_nearest_traffic_light = true;
            nearest_light_distance = light.position().x();
            *nearest_light = light;
          }
        }
      }
    }
  }
  return has_valid_nearest_traffic_light;
}

void Frame::AdjustCruiseSpeedForTrafficLight(
    const bool& has_valid_nearest_traffic_light,
    const pnc::TrafficLight& nearest_light,
    const double& distance_to_stop_line) {
  if (!can_see_traffic_light_ && has_valid_nearest_traffic_light) {
    can_see_traffic_light_ = true;
    // if the light seen at the first glance is green, slow down by reset cruise
    // speed; else, not set cruise speed
    if (nearest_light.color() == pnc::TrafficLight::GREEN) {
      set_cruise_speed_for_traffic_light_ = true;
    }
  }

  // alway slow down before traffic light
  set_cruise_speed_for_traffic_light_ = true;
  
  ADEBUG << "can_see_traffic_light_: " << can_see_traffic_light_
         << ", set_cruise_speed_for_traffic_light_: "
         << set_cruise_speed_for_traffic_light_;
  const double start_slow_down_distance = 130.0;
  if (set_cruise_speed_for_traffic_light_ && distance_to_stop_line > 15.0 &&
      distance_to_stop_line < start_slow_down_distance) {
    double target_speed = FLAGS_traffic_light_cruise_speed;
    double speed_limit = 80.0 / 3.6;
    if (FLAGS_enable_map_speed_limit &&
        !cur_reference_line_info_->reference_line().GetSpeedLimitFromS(
            cur_reference_line_info_->tractor_sl_boundary().end_s(),
            &speed_limit)) {
      AERROR << "Error in get frenet points speed limit";
    }
    double cruise_speed =
        std::min(cur_reference_line_info_->cruise_speed(), speed_limit);
    if (target_speed < cruise_speed) {
      target_speed =
          cruise_speed + (distance_to_stop_line - start_slow_down_distance) /
                             start_slow_down_distance *
                             (cruise_speed - target_speed);
      cur_reference_line_info_->set_cruise_speed(target_speed);
      ADEBUG << "set cruise speed for traffic light to: " << target_speed;
    }
  }
}

bool Frame::CheckGreenLightBlinking(const bool& has_valid_nearest_traffic_light,
                                    const pnc::TrafficLight& nearest_light) {
  bool is_blinking = false;
  if (has_valid_nearest_traffic_light &&
      nearest_light.color() == pnc::TrafficLight::GREEN) {
    green_light_color_queue_.push_back(true);
  } else {
    green_light_color_queue_.push_back(false);
  }
  if (green_light_color_queue_.size() > 15) {
    green_light_color_queue_.pop_front();
  }
  if (!green_light_color_queue_.empty()) {
    int size = static_cast<int>(green_light_color_queue_.size());
    int i = 0, j = 0, k = 0;
    while (i < size && j < size && k < size) {
      if (!green_light_color_queue_[i] && !green_light_color_queue_[j] &&
          !green_light_color_queue_[k]) {
        i++;
        j++;
        k++;
      } else if (green_light_color_queue_[i] && green_light_color_queue_[j] &&
                 green_light_color_queue_[k]) {
        j++;
        k++;
      } else if (green_light_color_queue_[i] && !green_light_color_queue_[j] &&
                 !green_light_color_queue_[k]) {
        k++;
      } else if (green_light_color_queue_[i] && !green_light_color_queue_[j] &&
                 green_light_color_queue_[k]) {
        break;
      }
    }
    if (j > i && k - j > 5 && k < size) {
      is_blinking = true;
    }
    ADEBUG << "green is_blinking: " << (is_blinking ? "true" : "false")
           << ", i: " << i << ", j: " << j << ", k: " << k;
  }
  return is_blinking;
}

bool Frame::CheckYellowLightBlinking(const bool& has_valid_nearest_traffic_light,
                                    const pnc::TrafficLight& nearest_light) {
  bool is_blinking = false;
  if (has_valid_nearest_traffic_light &&
      nearest_light.color() == pnc::TrafficLight::YELLOW) {
    yellow_light_color_queue_.push_back(true);
  } else {
    yellow_light_color_queue_.push_back(false);
  }
  if (yellow_light_color_queue_.size() > 15) {
    yellow_light_color_queue_.pop_front();
  }
  // for (const auto& light_color : yellow_light_color_queue_) {
  //   ADEBUG << "light_color: " << (light_color ? "true" : "false");
  // }
  if (!yellow_light_color_queue_.empty()) {
    int size = static_cast<int>(yellow_light_color_queue_.size());
    int i = 0, j = 0, k = 0;
    while (i < size && j < size && k < size) {
      if (!yellow_light_color_queue_[i] && !yellow_light_color_queue_[j] &&
          !yellow_light_color_queue_[k]) {
        i++;
        j++;
        k++;
      } else if (yellow_light_color_queue_[i] && yellow_light_color_queue_[j] &&
                 yellow_light_color_queue_[k]) {
        j++;
        k++;
      } else if (yellow_light_color_queue_[i] && !yellow_light_color_queue_[j] &&
                 !yellow_light_color_queue_[k]) {
        k++;
      } else if (yellow_light_color_queue_[i] && !yellow_light_color_queue_[j] &&
                 yellow_light_color_queue_[k]) {
        break;
      }
    }
    if (j > i && k - j > 3 && k < size) {
      is_blinking = true;
    }
    ADEBUG << "yellow is_blinking: " << (is_blinking ? "true" : "false")
           << ", i: " << i << ", j: " << j << ", k: " << k;
  }
  return is_blinking;
}

void Frame::Reset() {
  ego_lane_id_.clear();
  recommended_lane_ids_.clear();
  eudm_data_.Clear();
}

void Frame::AssignObstaclesToLane() {
  for(auto& obstacle_pair : *(obstacles_.mutable_dict())) {
    double min_dis_to_lane = std::numeric_limits<double>::max();
    std::string lane_id = "";
    double nearest_s = std::numeric_limits<double>::max();
    for (const auto& reference_line_info : reference_line_infos_) {
      SLBoundary perception_sl;
      if (!reference_line_info->reference_line().GetSLBoundary(
               obstacle_pair.second.bounding_box(), &perception_sl)) {
        continue;
      }
      std::string id = reference_line_info->reference_line().id();
      double s = (perception_sl.start_s() + perception_sl.end_s()) / 2.0;
      double l = (perception_sl.start_l() + perception_sl.end_l()) / 2.0;
      if (reference_line_info->reference_line().IsOnLane(perception_sl)) {
        obstacle_pair.second.InsertProjectInfo(ProjectInfo(id, s, l));
      }

      if (std::fabs(l) < std::fabs(min_dis_to_lane)) {
        nearest_s = s;
        min_dis_to_lane = l;
        lane_id = id;
      }
    }
    if (std::fabs(min_dis_to_lane) < 2.0) {
      obstacle_pair.second.set_nearest_project_info(
          ProjectInfo(lane_id, nearest_s, min_dis_to_lane));
    }
  }
}

}  // namespace planning
}  // namespace deepway
