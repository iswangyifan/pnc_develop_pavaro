/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/deciders/path_decider/path_decider.h"

#include "object_decision.pb.h"
#include "common/planning_gflags/planning_gflags.h"
#include "patterns/pattern_fsm.h"

namespace deepway {
namespace planning {

PathDecider::PathDecider(const pnc::TaskConfig& config,
                         const std::shared_ptr<PlanningInternal>& internal)
    : internal_(internal), Task(config, internal) {
  truck_config_ = deepway::pnc::TruckConfigProvider::GetConfig();
}

void PathDecider::Init(const pnc::TaskConfig& config) { config_ = config; }

void PathDecider::Reset() {}

bool PathDecider::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  Task::Process(reference_line_info, frame);

  if (!config_.path_decider_config().enabled()) {
    AERROR << "Skip PathDecider according config.";
    return true;
  }

  std::string blocking_obstacle_id;
  const auto* blocking_obstacle = reference_line_info->GetBlockingObstacle();
  if (blocking_obstacle != nullptr) {
    blocking_obstacle_id = blocking_obstacle->id();
  }
  ADEBUG << "blocking obstacle id is: " << blocking_obstacle_id;
  if (!MakeObjectDecision(reference_line_info->path_data(),
                          blocking_obstacle_id,
                          reference_line_info->path_decision())) {
    AERROR << "failed to make decision";
    return false;
  }

  if (/* internal_->planning_status().platooning_status().pattern_type() !=
          PatternType::PLATOON ||
      internal_->planning_status().platooning_status().platoon_mode() !=
          PlatoonMode::FOLLOW_MODE || */
      reference_line_info->reference_line().platoon_property().type !=
          PlatooningRefLineProperty::LEADING_VEHICLE_CRUISE_PATH) {
    // reference_line_short stop wall
    if (AddReferencelineEndStop(frame, reference_line_info) == -1) {
      AERROR << "Creation of refernce_line_end_stop wall is failed ";
    }
  }

  // path_end_stop wall
  const bool is_toll_gate_occ_block =
      internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::PLATOON_TOLL_GATE &&
      blocking_obstacle != nullptr && blocking_obstacle->is_occ();
  if (blocking_obstacle_id.empty() || is_toll_gate_occ_block) {
    if (AddPathEndStop(frame, reference_line_info) == -1) {
      AERROR << "Creation of path_end_stop wall is failed ";
      return false;
    }
  }

  // destination stop wall
  if (AddDestinationStop(frame, reference_line_info) == -1) {
    AERROR << "Creation of destination_stop wall is failed ";
    return false;
  }
  return true;
}

bool PathDecider::MakeObjectDecision(const PathData& path_data,
                                     const std::string& blocking_obstacle_id,
                                     PathDecision* const path_decision) {
  if (!MakeStaticObstacleDecision(path_data, blocking_obstacle_id,
                                  path_decision)) {
    AERROR << "failed to make decisions for static obstacles";
    return false;
  }
  for (const auto* obstacle : path_decision->obstacles().Items()) {
    ADEBUG << "final obstacle id is : " << obstacle->id() << ", "
           << (obstacle->longitudinal_decision().has_ignore()
                   ? "is ignore."
                   : "is not ignore.");
  }
  return true;
}

bool PathDecider::MakeStaticObstacleDecision(
    const PathData& path_data, const std::string& blocking_obstacle_id,
    PathDecision* const path_decision) {
  // Sanity checks and get important values.
  if (path_decision == nullptr) {
    AERROR << "path decision is null.";
    return false;
  }
  const auto frenet_path = path_data.frenet_points();
  if (frenet_path.empty()) {
    AERROR << "planned path is empty.";
    return false;
  }
  const double half_width = truck_config_.tractor_config().width() / 2.0;
  const double lateral_radius =
      half_width + config_.path_decider_config().lateral_ignore_buffer();  // 3m

  pnc::Vec2d truck_xy(frame_->truck_state().tractor_state().x(),
                      frame_->truck_state().tractor_state().y());
  pnc::SLPoint truck_sl;
  reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
  const double truck_front_s =
      truck_sl.s() + truck_config_.tractor_config().wheel_base() +
      truck_config_.tractor_config().front_overhang_length();

  ADEBUG << "half width of truck is : " << half_width;
  ADEBUG << "lateral radius is : " << lateral_radius;
  ADEBUG << "tractor front overhang's s: " << truck_front_s;
  // Go through every obstacle and make decisions.
  ADEBUG << "obstacles size is : " << path_decision->obstacles().Items().size();
  for (const auto* obstacle : path_decision->obstacles().Items()) {
    if (!obstacle) {
      continue;
    }
    if (obstacle->is_occ()) {
      continue;
    }
    ADEBUG << "obstacle id is : " << obstacle->id() << ", "
           << (obstacle->is_static() ? "is static, " : "is not static, ")
           << (obstacle->longitudinal_decision().has_ignore()
                   ? "is ignore."
                   : "is not ignore.");
    // const std::string& obstacle_id = obstacle->id();
    if (/*blocking_obstacle_id.empty() &&*/
        (!obstacle->is_static() || obstacle->is_virtual())) {
      continue;
    }
    // - skip decision making for obstacles with IGNORE/STOP decisions already.
    if (obstacle->HasLongitudinalDecision() &&
        obstacle->longitudinal_decision().has_ignore() &&
        obstacle->HasLateralDecision() &&
        obstacle->lateral_decision().has_ignore()) {
      continue;
    }
    if (obstacle->HasLongitudinalDecision() &&
        obstacle->longitudinal_decision().has_stop()) {
      // STOP decision
      continue;
    }
    if (internal_->planning_status().scenario_status().stage_type() ==
            pnc::StageType::PLATOON_FOLLOW_STAGE &&
        LeadVehicle::Instance()->is_valided()) {
      pnc::Vec2d leader_xy{LeadVehicle::Instance()->current_path_point().x(),
                           LeadVehicle::Instance()->current_path_point().y()};
      pnc::SLPoint leader_sl;
      reference_line_info_->reference_line().XYToSL(leader_xy, &leader_sl);

      const auto& sl_boundary = obstacle->sl_boundary();
      SLBoundary platoon_leader_sl_boundary;
      if (!reference_line_info_->reference_line().GetSLBoundary(
              LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
              &platoon_leader_sl_boundary)) {
        AERROR << "platoon_leader_sl_boundary get failed";
        return false;
      }
      bool is_overlap_with_platoon_leader = true;
      if (platoon_leader_sl_boundary.start_l() > sl_boundary.end_l() ||
          platoon_leader_sl_boundary.end_l() < sl_boundary.start_l()) {
        ADEBUG << "id " << obstacle->id()
               << " is not overlap with platoon leader";
        is_overlap_with_platoon_leader = false;
      }

      const double back_axel_to_front_edge =
          pnc::TruckConfigProvider::GetConfig()
              .tractor_config()
              .front_overhang_length() +
          pnc::TruckConfigProvider::GetConfig().tractor_config().wheel_base();
      if (is_overlap_with_platoon_leader &&
          obstacle->sl_boundary().start_s() >
              leader_sl.s() + back_axel_to_front_edge) {
        ADEBUG << "obstacle is beyond leading vehicle, ignore";
        continue;
      }
    }

    if (obstacle->id() == blocking_obstacle_id) {
      // Add stop decision
      ADEBUG << "blocking obstacle id is: " << blocking_obstacle_id;
      if (obstacle->sl_boundary().start_s() > truck_front_s) {
        ObjectDecisionType object_decision;
        *object_decision.mutable_stop() = GenerateObjectStopDecision(*obstacle);
        ADEBUG << "stop distance is: "
               << object_decision.mutable_stop()->distance_m();
        ADEBUG << "stop point coordinate (x, y) = ("
               << object_decision.mutable_stop()->mutable_stop_point()->x()
               << " ,"
               << object_decision.mutable_stop()->mutable_stop_point()->y()
               << ")";
        path_decision->SetLongitudinalDecision(obstacle->id(), object_decision);
        continue;
      }
    }

    // IGNORE by default and if obstacle is not in path s at all.
    ObjectDecisionType object_decision;
    ObjectIgnore* object_ignore_ptr = object_decision.mutable_ignore();
    object_ignore_ptr->mutable_fence_point()->set_x(
        obstacle->perception_obstacle().position().x());
    object_ignore_ptr->mutable_fence_point()->set_y(
        obstacle->perception_obstacle().position().y());
    object_ignore_ptr->set_fence_heading(
        obstacle->perception_obstacle().heading());
    const auto& sl_boundary = obstacle->sl_boundary();
    ADEBUG << "start_s of obstacle is : " << sl_boundary.start_s();
    ADEBUG << "end_s of obstacle is : " << sl_boundary.end_s();
    ADEBUG << "start_s of planned path is : " << frenet_path.front().s();
    ADEBUG << "end_s of planned path is : " << frenet_path.back().s();
    if (!obstacle->is_static() &&
        (sl_boundary.end_s() < frenet_path.front().s() ||
         sl_boundary.start_s() > frenet_path.back().s())) {
      path_decision->SetLongitudinalDecision(obstacle->id(), object_decision);
      path_decision->SetLateralDecision(obstacle->id(), object_decision);
      continue;
    }
    // 
    constexpr double kLongiIgnoreBuffer = 2.0;
    if (sl_boundary.start_s() < truck_front_s - kLongiIgnoreBuffer) {
      path_decision->SetLongitudinalDecision(obstacle->id(), object_decision);
      path_decision->SetLateralDecision(obstacle->id(), object_decision);
      continue;
    }

    const auto frenet_point = GetNearestPoint(frenet_path, sl_boundary);
    const double curr_l = frenet_point.l();
    double min_nudge_l =
        half_width + config_.path_decider_config().static_obstacle_buffer();
    ADEBUG << "min nudge l is : " << min_nudge_l;
    ADEBUG << "curr l is: " << curr_l;
    ADEBUG << "start_l of obstacle is : " << sl_boundary.start_l();
    ADEBUG << "end_l of obstacle is : " << sl_boundary.end_l();
    if (curr_l - lateral_radius > sl_boundary.end_l() ||
        curr_l + lateral_radius < sl_boundary.start_l()) {
      // IGNORE if laterally too far away.
      ObjectIgnore* object_ignore_ptr = object_decision.mutable_ignore();
      object_ignore_ptr->mutable_fence_point()->set_x(
          obstacle->perception_obstacle().position().x());
      object_ignore_ptr->mutable_fence_point()->set_y(
          obstacle->perception_obstacle().position().y());
      object_ignore_ptr->set_fence_heading(
          obstacle->perception_obstacle().heading());
      path_decision->SetLateralDecision(obstacle->id(), object_decision);
    } else if (path_data.label() != "regular" &&
               sl_boundary.end_l() >= curr_l - min_nudge_l &&
               sl_boundary.start_l() <= curr_l + min_nudge_l) {
      AINFO << "obstacle is too close to truck: stop";
      *object_decision.mutable_stop() = GenerateObjectStopDecision(*obstacle);
      ADEBUG << "stop distance is : "
             << object_decision.mutable_stop()->distance_m();
      ADEBUG << "stop point coordinate (x, y) = ("
             << object_decision.mutable_stop()->mutable_stop_point()->x()
             << " ,"
             << object_decision.mutable_stop()->mutable_stop_point()->y()
             << ")";
      path_decision->SetLongitudinalDecision(obstacle->id(), object_decision);
    } else {
      // NUDGE if laterally very close.
      if (sl_boundary.end_l() < curr_l - min_nudge_l) {
        ADEBUG << "left nurge";
        ObjectNudge* object_nudge_ptr = object_decision.mutable_nudge();
        object_nudge_ptr->mutable_fence_point()->set_x(
            obstacle->perception_obstacle().position().x());
        object_nudge_ptr->mutable_fence_point()->set_y(
            obstacle->perception_obstacle().position().y());
        object_nudge_ptr->set_fence_heading(
            obstacle->perception_obstacle().heading());
        object_nudge_ptr->set_type(ObjectNudge::LEFT_NUDGE);
        path_decision->SetLateralDecision(obstacle->id(), object_decision);
      } else if (sl_boundary.start_l() > curr_l + min_nudge_l) {
        ADEBUG << "right nurge";
        ObjectNudge* object_nudge_ptr = object_decision.mutable_nudge();
        object_nudge_ptr->mutable_fence_point()->set_x(
            obstacle->perception_obstacle().position().x());
        object_nudge_ptr->mutable_fence_point()->set_y(
            obstacle->perception_obstacle().position().y());
        object_nudge_ptr->set_fence_heading(
            obstacle->perception_obstacle().heading());
        object_nudge_ptr->set_type(ObjectNudge::RIGHT_NUDGE);
        path_decision->SetLateralDecision(obstacle->id(), object_decision);
      }
    }
  }
  if (!MakeLeaderStopDecision(path_data, truck_front_s)) {
    ADEBUG << "failed to make stop decisions for lead vehicle";
  }

  return true;
}

bool PathDecider::MakeLeaderStopDecision(const PathData& path_data,
                                         const double& ego_front_s) {
  if (!LeadVehicle::Instance()->is_valided() /* ||
      internal_->planning_status().platooning_status().pattern_type() ==
          PatternType::AUTONOMY*/) {
    ADEBUG << "lead vehicle is invalid";
    return false;
  }
  const auto frenet_path = path_data.frenet_points();
  if (frenet_path.empty()) {
    AERROR << "planned path is empty.";
    return false;
  }
  double lead_vehicle_stop_speed_thres = 0.3;
  double leader_acc = LeadVehicle::Instance()->acceleration();
  // if (leader_acc < 0.1) {
  //   lead_vehicle_stop_speed_thres = 0.8;
  // }
  ADEBUG << "lead vehicle speed: " << LeadVehicle::Instance()->speed()
         << ", lead vehicle acc: " << LeadVehicle::Instance()->acceleration()
         << ", stop speed: "
         << lead_vehicle_stop_speed_thres;
  double lead_vehicle_stop_torque_thres = 1000.0;
  double lead_vehicle_torque = LeadVehicle::Instance()->motor_torque_actual();
  ADEBUG << "lead_vehicle_torque: " << lead_vehicle_torque
         << ", thres: " << lead_vehicle_stop_torque_thres;
  if (LeadVehicle::Instance()->speed() < lead_vehicle_stop_speed_thres &&
      lead_vehicle_torque < lead_vehicle_stop_torque_thres) {
    ADEBUG << "lead vehicle is stopped, speed: "
           << LeadVehicle::Instance()->speed();
    SLBoundary leader_sl_boundary;
    if (!reference_line_info_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
            &leader_sl_boundary)) {
      ADEBUG << "cannot get lead vehicle sl boundary";
      return false;
    }
    const auto frenet_point = GetNearestPoint(frenet_path, leader_sl_boundary);
    const double curr_l = frenet_point.l();
    const double half_width = truck_config_.tractor_config().width() / 2.0;
    double min_nudge_l =
        half_width + config_.path_decider_config().static_obstacle_buffer();
    constexpr double buffer = -5.0;
    if (leader_sl_boundary.start_s() >= ego_front_s + buffer &&
        leader_sl_boundary.end_l() >= curr_l - min_nudge_l &&
        leader_sl_boundary.start_l() <= curr_l + min_nudge_l) {
      ADEBUG << "make lead vehicle stop decision";
      ObjectDecisionType object_decision;
      *object_decision.mutable_stop() =
          GenerateObjectStopDecision(leader_sl_boundary);
      // path_decision->AddObstacle(
      //     *(LeadVehicle::Instance()->obstacle_ptr().get()));
      // path_decision->SetLongitudinalDecision(
      //     LeadVehicle::Instance()->obstacle_ptr()->id(), object_decision);
      LeadVehicle::Instance()->obstacle_ptr()->set_longitudinal_decision(
          object_decision);
    }
  }
  return true;
}

ObjectStop PathDecider::GenerateObjectStopDecision(
    const Obstacle& obstacle) const {
  ObjectStop object_stop;
  object_stop.set_distance_m(-config_.path_decider_config().stop_distance());
  ADEBUG << "start_s of obstacle is: " << obstacle.sl_boundary().start_s();
  const double stop_ref_s = obstacle.sl_boundary().start_s() -
                            config_.path_decider_config().stop_distance();
  const auto stop_ref_point =
      reference_line_info_->reference_line().GetReferencePoint(stop_ref_s);
  object_stop.mutable_stop_point()->set_x(stop_ref_point.x());
  object_stop.mutable_stop_point()->set_y(stop_ref_point.y());
  object_stop.mutable_stop_point()->set_z(0.0);
  object_stop.set_stop_heading(stop_ref_point.theta());
  object_stop.set_obstacle_stop_type(ObstacleStopType::BLOCK);
  return object_stop;
}

ObjectStop PathDecider::GenerateObjectStopDecision(
    const SLBoundary& sl_boundary) const {
  ObjectStop object_stop;
  object_stop.set_distance_m(-config_.path_decider_config().stop_distance());
  ADEBUG << "start_s of obstacle is: " << sl_boundary.start_s();
  const double stop_ref_s =
      sl_boundary.start_s() - config_.path_decider_config().stop_distance();
  const auto stop_ref_point =
      reference_line_info_->reference_line().GetReferencePoint(stop_ref_s);
  object_stop.mutable_stop_point()->set_x(stop_ref_point.x());
  object_stop.mutable_stop_point()->set_y(stop_ref_point.y());
  object_stop.mutable_stop_point()->set_z(0.0);
  object_stop.set_stop_heading(stop_ref_point.theta());
  object_stop.set_obstacle_stop_type(ObstacleStopType::BLOCK);
  return object_stop;
}

int PathDecider::AddPathEndStop(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (frame->is_near_destination()) {
    return 0;
  }

  if (reference_line_info->path_data().frenet_points().empty()) {
    AWARN << "path point is empty, we can't create virtual obstacle";
    return 0;
  }
  if (reference_line_info->path_data().frenet_points().back().s() -
          reference_line_info->path_data().frenet_points().front().s() <
      config_.path_decider_config().short_path_length_threshold()) {
    const std::string stop_wall_id =
        PATH_END_VO_ID_PREFIX + reference_line_info->reference_line().id();
    ADEBUG << "path_end stop wall id is : " << stop_wall_id;
    const double path_end_obstable_start_s =
        std::fmax(0.0,
                  reference_line_info->path_data().frenet_points().back().s()) -
        FLAGS_virtual_stop_wall_length;
    ADEBUG << "path_end_obstable start s is : " << path_end_obstable_start_s;
    int status =
        BuildStopDecision(stop_wall_id, path_end_obstable_start_s, 0.0,
                          ObstacleStopType::OTHER, frame, reference_line_info);
    if (status < 0) {
      AERROR << "Create path_end stop wall failure";
      return -1;
    }
  }
  return 0;
}

int PathDecider::AddDestinationStop(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (!frame->is_near_destination() ||
      PatternFsm::Instance()->pattern_type() == PatternType::PLATOON) {
    return 0;
  }

  pnc::Vec2d truck_xy{frame->planning_start_point().path_point().x(),
                      frame->planning_start_point().path_point().y()};
  pnc::SLPoint truck_sl;
  reference_line_info->reference_line().XYToSL(truck_xy, &truck_sl);
  const pnc::Vec2d destination = frame->destination();
  pnc::SLPoint truck_destination_sl;
  reference_line_info->reference_line().XYToSL(destination,
                                               &truck_destination_sl);
  const double stop_distance = -70.0;
  // if (truck_sl.s() > truck_destination_sl.s() + 10.0) {
  //   ADEBUG << "destination is behind truck. SKIP.";
  //   return 0;
  // }
  const double dest_obstacle_start_s = std::fmax(
      0.0, truck_destination_sl.s() +
               truck_config_.tractor_config().wheel_base() +
               truck_config_.tractor_config().front_overhang_length());
  ADEBUG << "dest virtual obstacle start s is : " << dest_obstacle_start_s;
  const std::string stop_wall_id =
      DESTINATION_VO_ID_PREFIX + reference_line_info->reference_line().id();
  ADEBUG << "stop_wall_id is : " << stop_wall_id;

  int status = BuildStopDecision(stop_wall_id, dest_obstacle_start_s,
                                 stop_distance, ObstacleStopType::DESTINATION,
                                 frame, reference_line_info);
  if (status < 0) {
    AERROR << "Create destination stop wall failure";
    return -1;
  }
  return 0;
}

int PathDecider::AddReferencelineEndStop(
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  if (frame->is_near_destination()) {
    return 0;
  }
  if (reference_line_info->reference_line().reference_points().empty()) {
    AWARN << "reference line is empty, we can't create virtual obstacle";
    return 0;
  }
  double remain_s =
      reference_line_info->reference_line().reference_points().back().s() -
      reference_line_info->tractor_sl_boundary().end_s();
  if (remain_s >
      config_.path_decider_config().min_reference_line_remain_length()) {
    return 0;
  }
  ADEBUG << "remain_s is : " << remain_s;
  const double reference_short_obstacle_start_s = std::fmax(
      0.0, reference_line_info->reference_line().reference_points().back().s() -
               truck_config_.tractor_config().wheel_base() -
               truck_config_.tractor_config().front_overhang_length() - 2.0);
  ADEBUG << "reference short virtual obstacle start s is : "
         << reference_short_obstacle_start_s;
  const std::string stop_wall_id = REFERENCELINE_END_VO_ID_PREFIX +
                                   reference_line_info->reference_line().id();
  ADEBUG << "ReferencelineEnd stop wall id is : " << stop_wall_id;
  int status =
      BuildStopDecision(stop_wall_id, reference_short_obstacle_start_s, 0.0,
                        ObstacleStopType::OTHER, frame, reference_line_info);
  if (status < 0) {
    AERROR << "Create referenceline_end stop wall failure";
    return -1;
  }
  return 0;
}

int PathDecider::BuildStopDecision(
    const std::string& stop_wall_id, const double stop_line_s,
    const double stop_distance, const ObstacleStopType& obstacle_stop_type,
    Frame* const frame,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info) {
  // check
  ADEBUG << "virtual obstacle start_s is : " << stop_line_s;
  ADEBUG << "stop_distance = " << stop_distance;
  const auto& reference_line = reference_line_info->reference_line();
  if (stop_line_s < 0 || stop_line_s > reference_line.length()) {
    AERROR << "virtual obstacle start_s[" << stop_line_s
           << "] is not on reference line";
    return 0;
  }

  // create virtual stop wall
  const auto* obstacle =
      frame->CreateStopObstacle(reference_line_info, stop_wall_id, stop_line_s);
  if (!obstacle) {
    AERROR << "Failed to create obstacle [" << stop_wall_id << "]";
    return -1;
  }
  ADEBUG << "obstacle id: " << obstacle->id() << ", is "
         << (obstacle->is_virtual() ? "Virtual." : "not Virtual.") << " is  "
         << (obstacle->is_static() ? "static." : "not static.")
         << ",x: " << obstacle->perception_obstacle().position().x()
         << ",y: " << obstacle->perception_obstacle().position().y()
         << ",heading: " << obstacle->perception_obstacle().heading()
         << ",speed: " << obstacle->perception_obstacle().velocity().x()
         << ",length: " << obstacle->perception_obstacle().length()
         << ",width: " << obstacle->perception_obstacle().width();

  const Obstacle* stop_wall = reference_line_info->AddObstacle(obstacle);
  if (!stop_wall) {
    AERROR << "Failed to add obstacle[" << stop_wall_id << "]";
    return -1;
  }
  ADEBUG << "stop wall start_s is: " << stop_wall->sl_boundary().start_s();
  ADEBUG << "stop wall end_s is: " << stop_wall->sl_boundary().end_s();
  ADEBUG << "stop wall start_l is: " << stop_wall->sl_boundary().start_l();
  ADEBUG << "stop wall end_l is: " << stop_wall->sl_boundary().end_l();
  // build stop decision
  const double stop_s = stop_line_s - stop_distance;
  const auto& stop_point = reference_line.GetReferencePoint(stop_s);
  const double stop_heading = reference_line.GetReferencePoint(stop_s).theta();

  ObjectDecisionType stop;
  auto* stop_decision = stop.mutable_stop();
  stop_decision->set_distance_m(-stop_distance);
  stop_decision->set_stop_heading(stop_heading);
  stop_decision->mutable_stop_point()->set_x(stop_point.x());
  stop_decision->mutable_stop_point()->set_y(stop_point.y());
  stop_decision->mutable_stop_point()->set_z(0.0);
  stop_decision->set_obstacle_stop_type(obstacle_stop_type);
  auto* path_decision = reference_line_info->path_decision();
  path_decision->SetLongitudinalDecision(stop_wall->id(), stop);
  return 0;
}

pnc::FrenetFramePoint PathDecider::GetNearestPoint(
    const std::vector<pnc::FrenetFramePoint>& frenet_path,
    const SLBoundary& sl) const {
  auto LowerBoundComparator = [](const pnc::FrenetFramePoint& p,
                                 const double s) { return p.s() < s; };

  auto it_lower = std::lower_bound(frenet_path.begin(), frenet_path.end(),
                                   sl.start_s(), LowerBoundComparator);
  if (it_lower == frenet_path.end()) {
    return frenet_path.back();
  }

  auto UpperBoundComparator =
      [](const double s, const pnc::FrenetFramePoint& p) { return p.s() > s; };

  auto it_upper = std::upper_bound(it_lower, frenet_path.end(), sl.end_s(),
                                   UpperBoundComparator);
  double min_dist = std::numeric_limits<double>::max();
  auto min_it = it_upper;
  for (auto it = it_lower; it != it_upper; ++it) {
    if (it->l() >= sl.start_l() && it->l() <= sl.end_l()) {
      return *it;
    } else if (it->l() > sl.end_l()) {
      double diff = it->l() - sl.end_l();
      if (diff < min_dist) {
        min_dist = diff;
        min_it = it;
      }
    } else {
      double diff = sl.start_l() - it->l();
      if (diff < min_dist) {
        min_dist = diff;
        min_it = it;
      }
    }
  }
  return *min_it;
}

}  // namespace planning
}  // namespace deepway
