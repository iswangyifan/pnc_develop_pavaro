/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "patterns/pattern_manager.h"

#include "patterns/autonomy/autonomy_pattern.h"
#include "patterns/platoon/platoon_pattern.h"
#include "patterns/l2_plus/level_two_plus_pattern.h"
#include "common/planning_gflags/planning_gflags.h"
#include "pattern_fsm.h"
#include "platoon/lead_vehicle.h"
#include "platoon/target_vehicle.h"
#include "common/math/math_utils.h"
#include "common/util/truck_helper.h"
#include "common/util/coordinate.h"

namespace deepway {
namespace planning {

bool PatternManager::Init(
    const std::shared_ptr<PlanningInternal>& internal) {
  internal_ = internal;
  RegisterPatterns();
  default_pattern_type_ = PatternType::AUTONOMY;
  current_pattern_ = CreatePattern(default_pattern_type_);
  return true;
}

void PatternManager::Update(Frame& frame) {
  PatternType pattern_type = current_pattern_->pattern_type();

  ADEBUG << "Current pattern: " << PatternType_Name(pattern_type);

  // calculate join platoon status
  if (!CalculatePlatoonStates(frame)) {
    AERROR << "calculate platoon states error";
  }

  // if (current_pattern_->pattern_type() != PatternType::PLATOON &&
  //     PatternFsm::Instance()->pattern_type() == PatternType::PLATOON) {
  //   pattern_type = PatternType::PLATOON;
  // }
  // if (current_pattern_->pattern_type() == PatternType::PLATOON &&
  //     PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
  //   pattern_type = PatternType::AUTONOMY;
  // }

  switch (current_pattern_->pattern_type()) {
    case PatternType::AUTONOMY:
      if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON) {
        pattern_type = PatternType::PLATOON;
      } else if (PatternFsm::Instance()->pattern_type() ==
                 PatternType::L2_PLUS) {
        pattern_type = PatternType::L2_PLUS;
      }
      break;
    case PatternType::PLATOON:
      if (PatternFsm::Instance()->pattern_type() == PatternType::AUTONOMY) {
        pattern_type = PatternType::AUTONOMY;
      } else if (PatternFsm::Instance()->pattern_type() ==
                 PatternType::L2_PLUS) {
        pattern_type = PatternType::L2_PLUS;
      }
      break;
    case PatternType::L2_PLUS:
      if (PatternFsm::Instance()->pattern_type() == PatternType::PLATOON) {
        pattern_type = PatternType::PLATOON;
      } else if (PatternFsm::Instance()->pattern_type() ==
                 PatternType::AUTONOMY) {
        pattern_type = PatternType::AUTONOMY;
      }
      break;
    default:
      break;
  }

  if (current_pattern_->pattern_type() != pattern_type) {
    current_pattern_ = CreatePattern(pattern_type);
  }
}

void PatternManager::UpdatePlanningInternal(
    const PatternType& pattern_type) {
  (void)pattern_type;
}

bool PatternManager::RegisterPatterns() {
  if (!Pattern::LoadConfig(FLAGS_pattern_autonomy_config_file, 
                           &pattern_config_map_[PatternType::AUTONOMY])) {
    AERROR << "Register pattern AUTONOMY ERROR.";
    return false;
  }
  if (!Pattern::LoadConfig(FLAGS_pattern_platoon_config_file, 
                           &pattern_config_map_[PatternType::PLATOON])) {
    AERROR << "Register pattern PLATOON ERROR.";
    return false;
  }
  if (!Pattern::LoadConfig(FLAGS_pattern_level_two_plus_config_file, 
                           &pattern_config_map_[PatternType::L2_PLUS])) {
    AERROR << "Register pattern L2_PLUS ERROR.";
    return false;
  }
  return true;
}

std::unique_ptr<Pattern> PatternManager::CreatePattern(
    const PatternType& pattern_type) {
    std::unique_ptr<Pattern> ptr;
  switch(pattern_type) {
    case PatternType::AUTONOMY:
      ptr.reset(new AutonomyPattern(pattern_config_map_[pattern_type], internal_));
      break;
    case PatternType::PLATOON:
      ptr.reset(new PlatoonPattern(pattern_config_map_[pattern_type], internal_));
      break;
    case PatternType::L2_PLUS:
      ptr.reset(new LevelTwoPlusPattern(pattern_config_map_[pattern_type], internal_));
      break;
    default:
      return nullptr;
  }

  if (ptr != nullptr) {
    ptr->Init(internal_);
  }

  return ptr;
}

bool PatternManager::CalculatePlatoonStates(Frame& frame) {
  std::shared_ptr<ReferenceLineInfo> reference_line_info = nullptr;

  const auto& cur_refrence_line_info = frame.GetCurrentReferenceLineInfo();
  const auto& leader_refence_line_info =
      frame.GetPlatoonLeaderReferenceLineInfo();
  const auto& social_vehicle_reference_line_info =
      frame.GetSocialTargetVehicleReferenceLineInfo();

  auto* join_platoon_status = internal_->mutable_planning_status()
                                  ->mutable_platooning_status()
                                  ->mutable_join_platoon_status();
  join_platoon_status->set_time_headway(pnc::kMathBigEpsilon);
  join_platoon_status->set_speed_difference(0.0);
  join_platoon_status->set_heading_difference(0.0);
  join_platoon_status->set_front_bumper_distance(pnc::kMathBigEpsilon);
  join_platoon_status->set_is_in_same_lane(true);
  join_platoon_status->set_has_blocking_obstacles(false);
  join_platoon_status->set_find_valid_leading_vehicle(
      LeadVehicle::Instance()->is_valided());
  join_platoon_status->set_leading_vehicle_x(0.0);
  join_platoon_status->set_leading_vehicle_y(0.0);

  if (!LeadVehicle::Instance()->is_valided() &&
      TargetVehicle::Instance()->has_target_vehicle()) {
    ADEBUG << "follow social target vehicle";
    if (!social_vehicle_reference_line_info) {
      ADEBUG << "social_vehicle_reference_line_info is empty";
      return false;
    }
    pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
    pnc::PathPoint ego_pos;
    ego_pos.set_x(truck_state.tractor_state().x());
    ego_pos.set_y(truck_state.tractor_state().y());
    ego_pos.set_theta(truck_state.tractor_state().heading());
    pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos);
    SLBoundary ego_tractor_sl_boundary;
    double ego_end_s =
        social_vehicle_reference_line_info->tractor_sl_boundary().end_s();
    if (social_vehicle_reference_line_info->reference_line().GetSLBoundary(
            ego_tractor_box, &ego_tractor_sl_boundary)) {
      ego_end_s = ego_tractor_sl_boundary.end_s();
    }
    ADEBUG << "ego_end_s: " << ego_end_s;

    auto target_obstacle = TargetVehicle::Instance()->target_vehicle_obstacle();
    double target_start_s, target_end_s;
    if (target_obstacle) {
      pnc::Vec2d target_xy{
          target_obstacle->perception_obstacle().position().x(),
          target_obstacle->perception_obstacle().position().y()};
      pnc::SLPoint target_sl;
      social_vehicle_reference_line_info->reference_line().XYToSL(target_xy,
                                                                  &target_sl);

      SLBoundary target_sl_boundary;

      if (social_vehicle_reference_line_info->reference_line().GetSLBoundary(
              target_obstacle->bounding_box(), &target_sl_boundary)) {
        target_start_s = target_sl_boundary.start_s();
        target_end_s = target_sl_boundary.end_s();
      } else {
        double length = target_obstacle->perception_obstacle().length();
        target_start_s = target_sl.s() + length / 2;
        target_end_s = target_sl.s() - length / 2;
      }
    }
    ADEBUG << "target_start_s: " << target_start_s
           << ", target_end_s: " << target_end_s;
    double inter_distance = target_start_s - ego_end_s;

    join_platoon_status->set_front_bumper_distance(inter_distance);

    return false;
  }

  if (leader_refence_line_info) {
    reference_line_info = leader_refence_line_info;
  } else if (cur_refrence_line_info) {
    reference_line_info = cur_refrence_line_info;
  } else {
    ADEBUG << "leader_refence_line_info and cur_refrence_line_info are empty";
    return false;
  }

  if (!LeadVehicle::Instance()->is_valided()) {
    ADEBUG << "no valid leading vehicle, cannot calculate platoon states";
    return false;
  }

  pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  double ego_heading = truck_state.tractor_state().heading();
  pnc::Vec2d ego_xy{truck_state.tractor_state().x(),
                    truck_state.tractor_state().y()};
  double leader_heading = LeadVehicle::Instance()->current_path_point().theta();
  pnc::Vec2d leader_xy{LeadVehicle::Instance()->current_path_point().x(),
                       LeadVehicle::Instance()->current_path_point().y()};
  double ego_speed = truck_state.tractor_state().linear_velocity();
  double leader_speed = LeadVehicle::Instance()->speed();
  double speed_difference = (leader_speed - ego_speed) * 3.6;
  double heading_difference =
      pnc::NormalizeAngle(ego_heading - leader_heading) * 180 / M_PI;

  double inter_distance = pnc::kMathBigEpsilon;
  bool has_blocking_obstacles = false;
  bool is_in_same_lane = false;
  double time_headway = pnc::kMathBigEpsilon;

  if (reference_line_info == nullptr) {
    ADEBUG << "reference_line_info is empty";
    inter_distance =
        std::hypot(leader_xy.x() - ego_xy.x(), leader_xy.y() - ego_xy.y());
    if (ego_xy.x() > leader_xy.x()) {
      inter_distance = leader_xy.x() - ego_xy.x();
    }
    ADEBUG << "ego_x: " << ego_xy.x() << ", leader_x: " << leader_xy.x();
    if (ego_speed >= pnc::TruckConfigProvider::GetConfig()
                         .tractor_config()
                         .max_abs_speed_when_stopped()) {
      time_headway =
          (inter_distance - FLAGS_default_following_safe_distance) / ego_speed;
    }
    time_headway = std::max(0.0, time_headway);
  } else {
    pnc::SLPoint ego_sl;
    reference_line_info->reference_line().XYToSL(ego_xy, &ego_sl);

    double ego_left_lane_width = 3.75 / 2.0;
    double ego_right_lane_width = 3.75 / 2.0;
    reference_line_info->reference_line().GetLaneWidth(
        ego_sl.s(), &ego_left_lane_width, &ego_right_lane_width);

    std::string leader_lane_id = LeadVehicle::Instance()->lane_id();
    pnc::SLPoint leader_sl;
    reference_line_info->reference_line().XYToSL(leader_xy, &leader_sl);

    if (cur_refrence_line_info) {
      if (leader_lane_id == cur_refrence_line_info->reference_line().id()) {
        ADEBUG << "leader and ego in same lane, and have the same lane id";
        is_in_same_lane = true;
      } else {
        if (RoadTopologyHelper::Instance()->IsOverlap(
                leader_lane_id,
                cur_refrence_line_info->reference_line().id())) {
          ADEBUG << "leader and ego in same lane, lane id overlapped";
          is_in_same_lane = true;
        }
      }
    } else {
      if (ego_sl.l() > -ego_right_lane_width &&
          ego_sl.l() < ego_left_lane_width) {
        ADEBUG << "leader and ego in same lane, checked by sl";
        is_in_same_lane = true;
      } else {
        ADEBUG << "leader and ego not in same lane";
      }
    }

    SLBoundary leader_sl_boundary;
    double leader_start_s, leader_end_s;
    if (LeadVehicle::Instance()->is_trailer_valided() &&
        reference_line_info->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->trailer_obstacle_ptr()->bounding_box(),
            &leader_sl_boundary)) {
      leader_start_s = leader_sl_boundary.start_s();
      leader_end_s = leader_sl_boundary.end_s();
    } else if (reference_line_info->reference_line().GetSLBoundary(
                   LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
                   &leader_sl_boundary)) {
      leader_start_s = leader_sl_boundary.start_s();
      leader_end_s = leader_sl_boundary.end_s();
    } else {
      leader_start_s = leader_sl.s() + LeadVehicle::Instance()->length() / 2;
      leader_end_s = leader_sl.s() - LeadVehicle::Instance()->length() / 2;
    }
    ADEBUG << "leader_start_s: " << leader_start_s
           << ", leader_end_s: " << leader_end_s;

    pnc::PathPoint ego_pos;
    ego_pos.set_x(ego_xy.x());
    ego_pos.set_y(ego_xy.y());
    ego_pos.set_theta(ego_heading);
    pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos);
    SLBoundary ego_tractor_sl_boundary;
    double ego_end_s = reference_line_info->tractor_sl_boundary().end_s();
    if (reference_line_info->reference_line().GetSLBoundary(
            ego_tractor_box, &ego_tractor_sl_boundary)) {
      ego_end_s = ego_tractor_sl_boundary.end_s();
    }
    ADEBUG << "ego_end_s: " << ego_end_s;

    inter_distance = leader_start_s - ego_end_s;
    if (ego_xy.x() > leader_xy.x()) {
      inter_distance = leader_xy.x() - ego_xy.x();
    }
    ADEBUG << "ego_x: " << ego_xy.x() << ", leader_x: " << leader_xy.x();
    if (ego_speed >= pnc::TruckConfigProvider::GetConfig()
                         .tractor_config()
                         .max_abs_speed_when_stopped()) {
      time_headway =
          (inter_distance - FLAGS_default_following_safe_distance) / ego_speed;
    }
    time_headway = std::max(0.0, time_headway);
    // ADEBUG << "ego_end_s: " << ego_end_s << ", leader_start_s: " <<
    // leader_start_s
    //        << ", leader_end_s: " << leader_end_s
    //        << ", leader_s: " << leader_sl.s();

    if (is_in_same_lane) {
      for (const auto* iter : frame.obstacles()) {
        if (iter->is_occ() || iter->is_lead_vehicle()) {
          continue;
        }
        SLBoundary obstacle_sl_boundary_cur;
        Obstacle* obstacle_in_cur_ref =
            reference_line_info->path_decision()->Find(iter->id());
        if (obstacle_in_cur_ref) {
          obstacle_sl_boundary_cur = obstacle_in_cur_ref->sl_boundary();
          if (reference_line_info->reference_line().IsOnLane(
                  obstacle_sl_boundary_cur, 0.8)) {
            double obst_start_s = obstacle_sl_boundary_cur.start_s();
            double obst_end_s = obstacle_sl_boundary_cur.end_s();
            if ((obst_start_s > ego_end_s && obst_start_s < leader_start_s) ||
                (obst_end_s > ego_end_s && obst_end_s < leader_start_s)) {
              has_blocking_obstacles = true;
              // ADEBUG << "obst_start_s: " << obst_start_s
              //        << ", obst_end_s: " << obst_end_s;
              // ADEBUG << "obst, x: " <<
              // iter->perception_obstacle().position().x()
              //        << ", y: " <<
              //        iter->perception_obstacle().position().y();
              break;
            }
          }
        }
      }
    }
  }

  pnc::LocalizationPose leader_pos =
      LeadVehicle::Instance()->current_localize();
  pnc::Vec2d ego_pos_localized =
      pnc::Vec2d(pnc::TruckStateProvider::localize_pose().x,
                 pnc::TruckStateProvider::localize_pose().y);
  double egp_heading_localized = pnc::TruckStateProvider::localize_pose().heading;
  double leader_x_vehicle = leader_pos.x();
  double leader_y_vehicle = leader_pos.y();
  pnc::TransformLocalToVehicleCoord(
      ego_pos_localized.x(), ego_pos_localized.y(), egp_heading_localized,
      &leader_x_vehicle, &leader_y_vehicle);

  ADEBUG << "time_headway: " << time_headway
         << ", speed_difference: " << speed_difference
         << ", heading_difference: " << heading_difference
         << ", inter_distance: " << inter_distance
         << ", is_in_same_lane: " << is_in_same_lane
         << ", has_blocking_obstacles: " << has_blocking_obstacles
         << ", leader_x_vehicle: " << leader_x_vehicle
         << ", leader_y_vehicle: " << leader_y_vehicle;

  join_platoon_status->set_time_headway(time_headway);
  join_platoon_status->set_speed_difference(speed_difference);
  join_platoon_status->set_heading_difference(heading_difference);
  join_platoon_status->set_front_bumper_distance(inter_distance);
  join_platoon_status->set_is_in_same_lane(is_in_same_lane);
  join_platoon_status->set_has_blocking_obstacles(has_blocking_obstacles);
  join_platoon_status->set_leading_vehicle_x(leader_x_vehicle);
  join_platoon_status->set_leading_vehicle_y(leader_y_vehicle);

  return true;
}

} // namespace planning
} // namespace deepway