/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "tasks/deciders/speed_decider/speed_decider.h"

#include "common/math/linear_interpolation.h"
#include "common/math/path_matcher.h"
#include "common/math/polynomial_x_order.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/frame/frame.h"
#include "common/planning_gflags/planning_gflags.h"
#include "common/speed/st_point.h"
#include "common/util/truck_helper.h"
#include "tasks/deciders/speed_decider/gridded_path_time_graph.h"
#include "tasks/deciders/speed_decider/trajectory1d_generator.h"
#include "pnc_point.pb.h"
#include "common/util/coordinate.h"
#include "platoon/lead_vehicle.h"
#include "platoon/platoon_instruction.h"

namespace {
constexpr double kDoubleEpsilon = 1e-6;
constexpr double kEpsilon = 1.0e-6;
}  // namespace

namespace deepway {
namespace planning {

const int kDebugStep = 1;
const int kDebugAllStep = 10;

SpeedDecider::SpeedDecider(const pnc::TaskConfig& config,
                           const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  if (config.has_speed_decider_config()) {
    speed_decider_config_ = config.speed_decider_config();
  } else {
    AERROR << "Loaded config has not speed_decider_config.";
  }

  pnc::ContinuousTimeSystem longitudinal_dynamics_model;
  pnc::StateSpace state_space;
  int n = 3;
  state_space.A = Eigen::MatrixXd::Zero(n, n);
  state_space.B = Eigen::MatrixXd::Zero(n, 1);
  state_space.C = Eigen::MatrixXd::Identity(n, n);
  state_space.D = Eigen::MatrixXd::Zero(n, 1);

  // const double tau = 0.2;
  // state_space.A.block(0, 1, 2, 2).setIdentity();
  // state_space.A.row(2) << 0.0, 0.0, -1 / tau;
  // state_space.B(2) = 1 / tau;
  state_space.A.row(0) << 0.0, 1.0, 0.0;
  state_space.B(1) = 1.0;
  longitudinal_dynamics_model.init_model(state_space);
  longitudinal_dynamics_model_ = 
      std::make_shared<pnc::ContinuousTimeSystem>(longitudinal_dynamics_model);

}

void SpeedDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
  speed_decider_config_ = config.speed_decider_config();
}

void SpeedDecider::Reset() {
  reference_line_info_ = nullptr;
  frame_ = nullptr;
  is_use_ego_position_ = false;
}

bool SpeedDecider::Process(
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    Frame* const frame) {
  if (reference_line_info == nullptr || frame == nullptr) {
    AERROR << "The pointer to reference line info is nullptr";
    return false;
  }
  Task::Process(reference_line_info, frame);

  // auto final_poly_ptr = std::make_shared<pnc::PolynomialXOrder>();
  // const double time_1 = pnc::Time::NowInSeconds();
  // if (!GenerateLonPolynomial(final_poly_ptr)) {
  //   AERROR << "Generate longitudinal polynomial failed";
  //   return false;
  // }
  // const double time_2 = pnc::Time::NowInSeconds();
  // ADEBUG << "The cost time for Generate longitudinal polynomial = "
  //        << (time_2 - time_1) * 1e3 << " ms";
  // if (!MakeObjectsDecision(final_poly_ptr)) {
  //   AERROR << "Make Objects Decision failed";
  //   return false;
  // };
  // if (!UpdateSpeedData(final_poly_ptr)) {
  //   AERROR << "Update Speed Data failed";
  //   return false;
  // }

  // parameter initialization
  const StGraphData& st_graph_data = reference_line_info_->st_graph_data();
  PathDecision* path_decision = reference_line_info_->path_decision();
  const pnc::TrajectoryPoint& planning_start_point = frame_->planning_start_point();
  GriddedPathTimeGraph st_graph(st_graph_data, 
                                path_decision->obstacles(), 
                                planning_start_point, 
                                reference_line_info_);
  target_obstacle_ = nullptr;
  has_stop_obstacle_ = false;
  stop_obstacle_ = nullptr;
  is_simulation_completed_ = false;
  cross_st_boundaries_.clear();

  // platoon information
  if (internal_->planning_status().platooning_status().pattern_type() == PatternType::PLATOON) {
    const auto& command = PlatoonInstruction::Instance()->command();
    ADEBUG << "target_speed, s0, thw: " << command.target_speed()
          << ", " << command.min_safe_following_distance()
          << ", " << command.time_headway();
    auto platooning_status = internal_->planning_status().platooning_status();
    ADEBUG << "pattern_type, platoon_mode, join_platoon_status: " << platooning_status.pattern_type() 
          << ", " << platooning_status.platoon_mode();
  }


  // DP search
  SpeedData* speed_data = reference_line_info_->mutable_speed_data();
  if (!st_graph.Search(speed_data)) {
    AERROR << "failed to solve with DP.";
    if (!OnLaneForwardSimulation(speed_data)) {
      AERROR << "failed to solve with on lane forward simulation.";
      return false;
    }
  }
  // Keep a copy of the speed profile right after DP for debug plotting.
  dp_init_speed_data_ = *speed_data;

  // speed decision
  if (!MakeObjectsDecision(speed_data)) {
    AERROR << "Make Objects Decision failed";
    return false;
  }

  // IDM model
  FindTargetObstacle();
  GetTargetObstacleAcc();
  if (!OnLaneForwardSimulation(speed_data)) {
      AERROR << "failed to solve with on lane forward simulation.";
      return false;
  }

  // If the final profile crosses any ST boundary (CROSS), re-run with the yield constraint.
  for (const auto* obs_ptr : path_decision->obstacles().Items()) {
    const auto& obs_st_boundary = obs_ptr->st_boundary();
    if (obs_st_boundary.IsEmpty() || obs_st_boundary.is_leading_vehicle()) {
      continue;
    }
    if (GetSTLocation(obs_st_boundary, speed_data) ==
        SpeedDecider::STLocation::CROSS) {
      cross_st_boundaries_.push_back(&obs_st_boundary);
    }
  }
  if (!cross_st_boundaries_.empty()) {
    AINFO << "CrossYield: " << cross_st_boundaries_.size()
          << " obstacles crossed by final profile, re-run simulation";
    is_simulation_completed_ = false;
    if (!OnLaneForwardSimulation(speed_data)) {
      AERROR << "failed to re-run on lane forward simulation.";
      return false;
    }
  }

  // resample
  if (!ResampleSpeedData(speed_data)) {
    AERROR << "Resample speed data failed";
    return false;
  }

  DrawDebugInfo();

  return true;
}

bool SpeedDecider::GenerateLonPolynomial(
    std::shared_ptr<pnc::PolynomialXOrder> final_poly_ptr) {
  const pnc::TrajectoryPoint& planning_start_point =
      frame_->planning_start_point();
  std::array<double, 3> init_s{0.0, planning_start_point.v(),
                               planning_start_point.a()};
  const StGraphData& st_graph_data = reference_line_info_->st_graph_data();
  double cruising_speed = reference_line_info_->cruise_speed();
  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();

  const auto& lane_change_status =
      internal_->planning_status().lane_change_status();
  Trajectory1dGenerator trajectory1d_generator(
      cruising_speed, speed_decider_config_, truck_config, init_s,
      reference_line_info_->path_data(), st_graph_data, lane_change_status,
      *reference_line_info_->path_decision());

  std::vector<std::shared_ptr<pnc::PolynomialXOrder>> lon_trajectory_boundle;
  if (!trajectory1d_generator.GenerateLonTrajectoryBundle(
          &lon_trajectory_boundle)) {
    AERROR << "generate longitudianl trajectory boundle failed.";
    return false;
  }
  ADEBUG << "longitudianl trajectory boundle size is: "
         << lon_trajectory_boundle.size();

  if (!trajectory1d_generator.TrajectoryEvaluate(lon_trajectory_boundle,
                                                 final_poly_ptr)) {
    AERROR << "the cost of all longitudianl trajectories is less than zero";
    return false;
  }
  ADEBUG << "final polynomial end state: s = "
         << final_poly_ptr->end_state().first[0]
         << "m ,v= " << final_poly_ptr->end_state().first[1]
         << "m/s ,t = " << final_poly_ptr->end_state().second
         << "s, label= " << final_poly_ptr->label();
  return true;
}

bool SpeedDecider::MakeObjectsDecision(
    const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr) {
  if (final_poly_ptr->Coef().empty()) {
    return false;
  }
  PathDecision* path_decision = reference_line_info_->path_decision();
  for (const auto* obstacle : path_decision->obstacles().Items()) {
    auto* mutable_obstacle = path_decision->Find(obstacle->id());
    const auto& st_boundary = mutable_obstacle->st_boundary();

    if (st_boundary.IsEmpty() || st_boundary.max_s() < 0.0 ||
        st_boundary.max_t() < 0.0 ||
        st_boundary.min_t() > FLAGS_trajectory_time_length) {
      // st_boundary.set_boundary_type(STBoundary::BoundaryType::IGNORE);
      continue;
    }
    if (st_boundary.boundary_type() == STBoundary::BoundaryType::STOP) {
      ObjectDecisionType* stop_decision =
          mutable_obstacle->mutable_longitudinal_decision();
      UpdateObjectStopDecision(st_boundary, stop_decision);
      continue;
    }
    const SpeedDecider::STLocation& location =
        GetSTLocation(st_boundary, final_poly_ptr);
    switch (location) {
      case SpeedDecider::STLocation::BELOW: {
        if (IsFollowTooClose(*mutable_obstacle)) {
          ObjectDecisionType stop_decision;
          *stop_decision.mutable_stop() =
              GenerateObjectStopDecision(st_boundary, *mutable_obstacle);
          mutable_obstacle->set_longitudinal_decision(stop_decision);
          ADEBUG << "id: " << obstacle->id() << ", stop";
        } else {
          ObjectDecisionType follow_decision;
          *follow_decision.mutable_follow() =
              GenerateObjectFollowDecision(st_boundary);
          mutable_obstacle->set_longitudinal_decision(follow_decision);
          ADEBUG << "id: " << obstacle->id() << ", follow";
        }
        break;
      }
      case SpeedDecider::STLocation::ABOVE: {
        ObjectDecisionType overtake_decision;
        *overtake_decision.mutable_overtake() =
            GenerateObjectOvertakeDecision(st_boundary);
        mutable_obstacle->set_longitudinal_decision(overtake_decision);
        ADEBUG << "id: " << obstacle->id() << ", overtake";
        break;
      }
      default: {
        break;
      }
    }
    // ADEBUG << "st_boundary id: " << st_boundary.id()
    //        << " boundary_type is: " << st_boundary.boundary_type();
  }
  return true;
}

bool SpeedDecider::MakeObjectsDecision(const SpeedData* speed_data) {
  if (speed_data == nullptr) {
    return false;
  }

  // leading vehicle
  double lead_vehicle_min_s = std::numeric_limits<double>::max();
  double lead_vehicle_max_s = std::numeric_limits<double>::max();
  if (LeadVehicle::Instance()->is_valided()) {
    auto mutable_obstacle = LeadVehicle::Instance()->obstacle_ptr();
    const auto& st_boundary = mutable_obstacle->st_boundary();

    if (st_boundary.IsEmpty() || st_boundary.max_s() < 0.0 ||
        st_boundary.max_t() < 0.0 ||
        st_boundary.min_t() > FLAGS_trajectory_time_length) {
      AERROR << "leading vehicle is not available!";
    } else if (st_boundary.boundary_type() == STBoundary::BoundaryType::STOP) {
      ADEBUG << "leading vehicle has STOP st_boundary";
      ObjectDecisionType* stop_decision =
          mutable_obstacle->mutable_longitudinal_decision();
      UpdateObjectStopDecision(st_boundary, stop_decision);
    } else {
      // ADEBUG << "leading vehicle longitudinal decision";
      if (IsFollowTooClose(*mutable_obstacle)) {
        ObjectDecisionType stop_decision;
        *stop_decision.mutable_stop() =
            GenerateObjectStopDecision(st_boundary, *mutable_obstacle);
        mutable_obstacle->set_longitudinal_decision(stop_decision);
        ADEBUG << "leading vehicle longitudinal decision: sotp";
      } else {
        ObjectDecisionType follow_decision;
        *follow_decision.mutable_follow() =
            GenerateObjectFollowDecision(st_boundary);
        mutable_obstacle->set_longitudinal_decision(follow_decision);
        ADEBUG << "leading vehicle longitudinal decision: follow";
      }
    }

    // ADEBUG << "st_boundary id: " << st_boundary.id()
    //        << " boundary_type is: " << st_boundary.boundary_type();
    lead_vehicle_min_s = st_boundary.min_s();
    lead_vehicle_max_s =
        st_boundary.min_s() + mutable_obstacle->perception_obstacle().length();
    ADEBUG << "lead_vehicle_min_s, lead_vehicle_max_s: " << lead_vehicle_min_s
           << ", " << lead_vehicle_max_s;
  }

  pnc::Vec2d truck_xy(pnc::TruckStateProvider::tractor_x(), 
                      pnc::TruckStateProvider::tractor_y());
  pnc::SLPoint truck_sl;
  reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);

  SLBoundary platoon_leader_sl_boundary;
  if (LeadVehicle::Instance()->is_valided()) {
    if (!reference_line_info_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
            &platoon_leader_sl_boundary)) {
      AERROR << "platoon_leader_sl_boundary get failed";
      return false;
    }
  }
  if (LeadVehicle::Instance()->is_valided()) {
    ADEBUG << "lead vechile l: " << platoon_leader_sl_boundary.start_l() << ", "
           << platoon_leader_sl_boundary.end_l();
  }

  double lead_vehicle_end_s = platoon_leader_sl_boundary.end_s() - truck_sl.s();
  double lead_vehicle_start_s = platoon_leader_sl_boundary.start_s() - truck_sl.s();
  ADEBUG << "lead_vehicle_start_s ,lead_vehicle_end_s: " << lead_vehicle_start_s
         << ", " << lead_vehicle_end_s;

  // em obstacle
  PathDecision* path_decision = reference_line_info_->path_decision();
  for (const auto* obstacle : path_decision->obstacles().Items()) {
    auto* mutable_obstacle = path_decision->Find(obstacle->id());
    const auto& st_boundary = mutable_obstacle->st_boundary();

    // ADEBUG << "id " << obstacle->id() << " min s: " << st_boundary.min_s();

    // const auto& sl_boundary = mutable_obstacle->sl_boundary();
    // ADEBUG << "id " << obstacle->id() << " l: " << sl_boundary.start_l() << ", "
    //        << sl_boundary.end_l();

    // bool is_overlap_with_platoon_leader = true;
    // if (platoon_leader_sl_boundary.start_l() > sl_boundary.end_l() ||
    //     platoon_leader_sl_boundary.end_l() < sl_boundary.start_l()) {
    //   ADEBUG << "id " << obstacle->id()
    //          << " is not overlap with platoon leader";
    //   is_overlap_with_platoon_leader = false;
    // }

    if (FLAGS_enable_occ_in_speed_planning) {
      if (obstacle->is_occ() && pnc::TruckStateProvider::speed() >=
                                    FLAGS_speed_using_occ_in_speed_planning) {
        ADEBUG << "id " << obstacle->id() << ", v " << obstacle->speed()
               << ", obstacle is occ, ignore";
        continue;
      }
    } else {
      if (obstacle->is_occ()) {
        ADEBUG << "id " << obstacle->id() << ", obstacle is occ, ignore";
        continue;
      }
    }

    double lead_vehicle_s = lead_vehicle_min_s;
    if (obstacle->is_occ()) {
      lead_vehicle_s = lead_vehicle_min_s;
    } else {
      lead_vehicle_s = lead_vehicle_max_s;
    }

    if (st_boundary.IsEmpty() || st_boundary.max_s() < 0.0 ||
        st_boundary.max_t() < 0.0 ||
        st_boundary.min_t() > FLAGS_trajectory_time_length) {
      // st_boundary.set_boundary_type(STBoundary::BoundaryType::IGNORE);
      continue;
    }
    if (st_boundary.boundary_type() == STBoundary::BoundaryType::STOP) {
      ADEBUG << "id " << st_boundary.id() << " has STOP boundary type";
      ObjectDecisionType* stop_decision =
          mutable_obstacle->mutable_longitudinal_decision();
      UpdateObjectStopDecision(st_boundary, stop_decision);
      continue;
    }

    if (LeadVehicle::Instance()->is_valided() &&
        internal_->planning_status().scenario_status().stage_type() ==
            pnc::StageType::PLATOON_FOLLOW_STAGE &&
        // is_overlap_with_platoon_leader &&
        st_boundary.min_s() > lead_vehicle_s) {
      ADEBUG << "id " << obstacle->id()
             << ", min_s greater than lead vehicle, ignore";
      continue;
    }

    const SpeedDecider::STLocation& location = 
        GetSTLocation(st_boundary, speed_data);
    switch (location) {
      // Apollo semantics: a CROSS profile cannot overtake; treat as BELOW.
      case SpeedDecider::STLocation::CROSS:
      case SpeedDecider::STLocation::BELOW: {
        if (IsFollowTooClose(*mutable_obstacle)) {
          ObjectDecisionType stop_decision;
          *stop_decision.mutable_stop() =
              GenerateObjectStopDecision(st_boundary, *mutable_obstacle);
          mutable_obstacle->set_longitudinal_decision(stop_decision);
          ADEBUG << "id " << mutable_obstacle->id() << " stop";
        } else {
          ObjectDecisionType follow_decision;
          *follow_decision.mutable_follow() =
              GenerateObjectFollowDecision(st_boundary);
          mutable_obstacle->set_longitudinal_decision(follow_decision);
          ADEBUG << "id " << mutable_obstacle->id() << " follow";
        }
        break;
      }
      case SpeedDecider::STLocation::ABOVE: {
        ObjectDecisionType overtake_decision;
        *overtake_decision.mutable_overtake() =
            GenerateObjectOvertakeDecision(st_boundary);
        mutable_obstacle->set_longitudinal_decision(overtake_decision);
        ADEBUG << "id " << mutable_obstacle->id() << " overtake";
        break;
      }
      default: {
        break;
      }
    }
    // ADEBUG << "st_boundary id: " << st_boundary.id()
    //        << " boundary_type is: " << st_boundary.boundary_type();
  }
  return true;
}

ObjectFollow SpeedDecider::GenerateObjectFollowDecision(
    const STBoundary& st_boundary) const {
  ObjectFollow follow_decision;
  double thw = FLAGS_longitudinal_follow_time_gap,
         safe_distance = FLAGS_longitudinal_safe_distance;
  if (st_boundary.is_leading_vehicle()) {
    thw = PlatoonInstruction::Instance()->command().time_headway();
    safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
  }
  double left_btm_s = st_boundary.bottom_left_point().s();
  double delta_s =
      left_btm_s -
      (reference_line_info_->planning_start_point().v() * thw + safe_distance);
  const auto& path_data = reference_line_info_->path_data();
  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  double delta_s_from_ego_head =
      delta_s + truck_config.tractor_config().wheel_base() +
      truck_config.tractor_config().front_overhang_length();
  follow_decision.set_distance_m(delta_s_from_ego_head);

  pnc::PathPoint match_point;
  if (st_boundary.is_leading_vehicle()) {
    pnc::Vec2d truck_xy(pnc::TruckStateProvider::tractor_x(),
                        pnc::TruckStateProvider::tractor_y());
    pnc::SLPoint truck_sl;
    reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
    match_point = reference_line_info_->reference_line().GetReferencePoint(
        truck_sl.s() + delta_s_from_ego_head);
  } else {
    match_point = pnc::PathMatcher::MatchToPath(path_data.planned_path(),
                                                delta_s_from_ego_head);
  }
  follow_decision.mutable_fence_point()->set_x(match_point.x());
  follow_decision.mutable_fence_point()->set_y(match_point.y());
  follow_decision.set_fence_heading(match_point.theta());
  return follow_decision;
}

ObjectStop SpeedDecider::GenerateObjectStopDecision(
    const STBoundary& st_boundary, const Obstacle& obstacle) const {
  ObjectStop stop_decision;   
  const double stop_ref_s = obstacle.sl_boundary().start_s();

  const auto stop_point =
      reference_line_info_->reference_line().GetReferencePoint(stop_ref_s);
  stop_decision.mutable_stop_point()->set_x(stop_point.x());
  stop_decision.mutable_stop_point()->set_y(stop_point.y());
  stop_decision.mutable_stop_point()->set_z(0.0);
  stop_decision.set_stop_heading(stop_point.theta());
  stop_decision.set_obstacle_stop_type(ObstacleStopType::BLOCK);

  const auto& path_data = reference_line_info_->path_data();
  double stop_distance_ = st_boundary.longitudinal_distance_buffer();

  double delta_s_from_ego_head = 0.0;
  if (st_boundary.is_leading_vehicle()) {
    pnc::Vec2d truck_xy(pnc::TruckStateProvider::tractor_x(),
                        pnc::TruckStateProvider::tractor_y());
    pnc::SLPoint truck_sl;
    reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
    SLBoundary leader_sl_boundary;
    if (reference_line_info_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
            &leader_sl_boundary)) {
      double leader_relative_s = leader_sl_boundary.start_s() - truck_sl.s();
      delta_s_from_ego_head = leader_relative_s - stop_distance_;
    } else {
      const auto& match_stop_point = pnc::PathMatcher::MatchToPath(
                path_data.planned_path(), stop_point.x(), stop_point.y());
      delta_s_from_ego_head = match_stop_point.s() - stop_distance_;
    }
  } else {
    const auto& match_stop_point = pnc::PathMatcher::MatchToPath(
              path_data.planned_path(), stop_point.x(), stop_point.y());
    delta_s_from_ego_head = match_stop_point.s() - stop_distance_;
  }
  stop_decision.set_distance_m(delta_s_from_ego_head);

  pnc::PathPoint match_point;
  if (st_boundary.is_leading_vehicle()) {
    pnc::Vec2d truck_xy(pnc::TruckStateProvider::tractor_x(),
                        pnc::TruckStateProvider::tractor_y());
    pnc::SLPoint truck_sl;
    reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
    match_point = reference_line_info_->reference_line().GetReferencePoint(
        truck_sl.s() + delta_s_from_ego_head);
  } else {
    match_point = pnc::PathMatcher::MatchToPath(path_data.planned_path(),
                                                delta_s_from_ego_head);
  }
  stop_decision.mutable_fence_point()->set_x(match_point.x());
  stop_decision.mutable_fence_point()->set_y(match_point.y());
  stop_decision.set_fence_heading(match_point.theta());
  return stop_decision;

}

void SpeedDecider::UpdateObjectStopDecision(
    const STBoundary& st_boundary, ObjectDecisionType* stop_decision) const {
  double stop_distance_ = st_boundary.longitudinal_distance_buffer();
  const auto& path_data = reference_line_info_->path_data();
  const auto& stop_point = stop_decision->stop().stop_point();

  double delta_s_from_ego_head = 0.0;
  if (st_boundary.is_leading_vehicle()) {
    pnc::Vec2d truck_xy(pnc::TruckStateProvider::tractor_x(),
                        pnc::TruckStateProvider::tractor_y());
    pnc::SLPoint truck_sl;
    reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
    SLBoundary leader_sl_boundary;
    if (reference_line_info_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
            &leader_sl_boundary)) {
      double leader_relative_s = leader_sl_boundary.start_s() - truck_sl.s();
      delta_s_from_ego_head = leader_relative_s - stop_distance_;
    } else {
      const auto& match_stop_point = pnc::PathMatcher::MatchToPath(
                path_data.planned_path(), stop_point.x(), stop_point.y());
      delta_s_from_ego_head = match_stop_point.s() - stop_distance_;
    }
  } else {
    const auto& match_stop_point = pnc::PathMatcher::MatchToPath(
              path_data.planned_path(), stop_point.x(), stop_point.y());
    delta_s_from_ego_head = match_stop_point.s() - stop_distance_;
  }

  stop_decision->mutable_stop()->set_distance_m(delta_s_from_ego_head);

  pnc::PathPoint match_point;
  if (st_boundary.is_leading_vehicle()) {
    pnc::Vec2d truck_xy(pnc::TruckStateProvider::tractor_x(),
                        pnc::TruckStateProvider::tractor_y());
    pnc::SLPoint truck_sl;
    reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
    match_point = reference_line_info_->reference_line().GetReferencePoint(
        truck_sl.s() + delta_s_from_ego_head);
  } else {
    match_point = pnc::PathMatcher::MatchToPath(path_data.planned_path(),
                                                delta_s_from_ego_head);
  }
  stop_decision->mutable_stop()->mutable_fence_point()->set_x(match_point.x());
  stop_decision->mutable_stop()->mutable_fence_point()->set_y(match_point.y());
  stop_decision->mutable_stop()->set_fence_heading(match_point.theta());
}

ObjectOvertake SpeedDecider::GenerateObjectOvertakeDecision(
    const STBoundary& st_boundary) const {
  ObjectOvertake overtake_decision;
  double thw = FLAGS_longitudinal_follow_time_gap,
         safe_distance = FLAGS_longitudinal_safe_distance;
  if (st_boundary.is_leading_vehicle()) {
    thw = PlatoonInstruction::Instance()->command().time_headway();
    safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
  }
  double left_up_s = st_boundary.upper_left_point().s();
  double delta_s =
      left_up_s +
      (reference_line_info_->planning_start_point().v() * thw + safe_distance);
  const auto& path_data = reference_line_info_->path_data();
  auto match_point =
      pnc::PathMatcher::MatchToPath(path_data.planned_path(), delta_s);
  overtake_decision.mutable_fence_point()->set_x(match_point.x());
  overtake_decision.mutable_fence_point()->set_y(match_point.y());
  overtake_decision.set_fence_heading(match_point.theta());
  return overtake_decision;
}

SpeedDecider::STLocation SpeedDecider::GetSTLocation(
    const STBoundary& st_boundary,
    const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr) {
  if (st_boundary.IsEmpty()) {
    return BELOW;
  }
  double t_0 = st_boundary.bottom_left_point().t();

  double s_upper = st_boundary.upper_left_point().s();
  double s_lower = st_boundary.bottom_left_point().s();
  double traj_s = 0.0;
  if (t_0 >= final_poly_ptr->end_state().second) {
    traj_s = final_poly_ptr->end_state().first[0];
  } else {
    traj_s = final_poly_ptr->Eval(0, t_0);
  }

  PathDecision* path_decision = reference_line_info_->path_decision();
  const auto* obstacle = path_decision->Find(st_boundary.id());
  double box_center_x = obstacle->bounding_box().center_x();
  double box_center_y = obstacle->bounding_box().center_y();
  if (FLAGS_use_utm_coordinate) {
    auto localize_pose = pnc::TruckStateProvider::localize_pose();
    pnc::TransformLocalToVehicleCoord(
        localize_pose.x, localize_pose.y, localize_pose.heading,
        &box_center_x, &box_center_y);
  }
  double edge_diff = std::fabs(box_center_y) - 
                     obstacle->bounding_box().half_width() - 
                     pnc::TruckConfigProvider::GetConfig()
                     .tractor_config()
                     .width() / 2.0;
  ADEBUG << "edge_diff: " << edge_diff;
  constexpr double kEdgeValue = 0.8;
  double thw = FLAGS_longitudinal_follow_time_gap;
  if (st_boundary.is_leading_vehicle()) {
    thw = PlatoonInstruction::Instance()->command().time_headway();
    // safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
  }
  if ((t_0 > thw || std::fabs(edge_diff) >= kEdgeValue) && 
      traj_s > s_lower && traj_s < s_upper) {
    AINFO << "id " << st_boundary.id() << " will be nudged.";
    return ABOVE;
  }
  return (traj_s > s_upper) ? ABOVE : BELOW;
}

SpeedDecider::STLocation SpeedDecider::GetSTLocation(
    const STBoundary& st_boundary,
    const SpeedData* speed_data) {
  if (st_boundary.IsEmpty()) {
    return BELOW;
  }

  // Apollo-style: CROSS if the profile intersects the ST boundary; ABOVE if above the upper edge; else BELOW.
  STLocation st_location = BELOW;
  bool st_position_set = false;
  const double start_t = st_boundary.min_t();
  const double end_t = st_boundary.max_t();
  for (size_t i = 0; i + 1 < speed_data->size(); ++i) {
    const STPoint curr_st((*speed_data)[i].s(), (*speed_data)[i].t());
    const STPoint next_st((*speed_data)[i + 1].s(), (*speed_data)[i + 1].t());
    if (curr_st.t() < start_t && next_st.t() < start_t) {
      continue;
    }
    if (curr_st.t() > end_t) {
      break;
    }

    const pnc::LineSegment2d speed_line(curr_st, next_st);
    if (st_boundary.HasOverlap(speed_line)) {
      ADEBUG << "speed profile cross st_boundaries, id "
             << st_boundary.id();
      st_location = CROSS;
      break;
    }

    // note: st_position can be calculated by checking two st points once
    //       but we need iterate all st points to make sure there is no CROSS
    if (!st_position_set) {
      if (start_t < next_st.t() && curr_st.t() < end_t) {
        // STPoint is stored as Vec2d(t, s): x is time, y is s.
        // side > 0 means the profile is above the boundary upper edge.
        const STPoint bd_point_front = st_boundary.upper_points().front();
        const double side =
            (next_st.t() - bd_point_front.t()) *
                (curr_st.s() - bd_point_front.s()) -
            (curr_st.t() - bd_point_front.t()) *
                (next_st.s() - bd_point_front.s());
        st_location = side > 0.0 ? ABOVE : BELOW;
        st_position_set = true;
      }
    }
  }
  return st_location;
}

bool SpeedDecider::ResampleSpeedData(SpeedData* const speed_data) {
  double t_length = FLAGS_trajectory_time_length;
  double t_step = speed_decider_config_.dense_time_resolution();
  int index = 1;
  std::vector<pnc::SpeedPoint> speed_profile;
  for (double t = 0; t <= t_length; t += t_step) {
    if (t > speed_data->at(index).t()) {
      index++;
    }
    if (index < speed_data->size()) {
      speed_profile.push_back(pnc::Interpolate(
          speed_data->at(index - 1), speed_data->at(index), t));
    }
  }

  if (speed_profile.size() < 2) {
    return false;
  }

  *speed_data = SpeedData(speed_profile);

  // for (size_t i = 0; i < speed_profile.size(); ++i) {
  //   ADEBUG << "t, s: "
  //          << speed_profile[i].t() << ", " 
  //          << speed_profile[i].s();
  // }

  return true;
}

bool SpeedDecider::IsFollowTooClose(const Obstacle& obstacle) {
  
  if (obstacle.st_boundary().min_t() > 0.5) {
    // ADEBUG << "min_t > 0.5";
    return false;
  }
  if (FLAGS_use_utm_coordinate) {
    auto localize_pose = pnc::TruckStateProvider::localize_pose();
    double heading_diff = obstacle.perception_obstacle().heading() - localize_pose.heading;
    // ADEBUG << "heading_diff: " << heading_diff;
    if (std::fabs(heading_diff) > M_PI / 6) {
      // ADEBUG << "heading > M_PI / 6, " << heading_diff;
      return false;
    }
  } else {
    if (std::fabs(obstacle.perception_obstacle().heading()) > M_PI / 6) {
      // ADEBUG << "heading > M_PI / 6, " << std::fabs(obstacle.perception_obstacle().heading());
      return false;
    }
  }
  
  const double obs_speed = obstacle.speed();
  const double ego_speed = reference_line_info_->planning_start_point().v();
  const double delta_v = obs_speed - ego_speed;
  if (delta_v > 0) {
    // ADEBUG << "delta_v > 0";
    return false;
  }

  static constexpr double kSpeedValue = 5 / 3.6;
  if (obs_speed > kSpeedValue) {
    // ADEBUG << "obs_speed > kSpeedValue";
    return false;
  }

  ADEBUG << "obstacle : " << obstacle.id();
  const double distance =
      obstacle.st_boundary().min_s() - obstacle.st_boundary().longitudinal_distance_buffer();


  // double distance_numerator = std::pow((ego_speed - obs_speed), 2) * 0.5;
  // double distance_denominator = pnc::TruckStateProvider::GetMaxDeceleration();
  // ADEBUG << "unsafe distance: " << distance_numerator / distance_denominator;

  // if (distance < distance_numerator / distance_denominator) {
  //   ADEBUG << "obstacle : " << obstacle.id() << " is follow too close";
  //   return true;
  // }
  const double ttc_safe = -1.0;
  ADEBUG << "delta_v : " << delta_v << ", delta_s: " << distance
         << ", ttc: " << delta_v / (distance + kDoubleEpsilon);
  if (delta_v / (distance + kDoubleEpsilon) <= ttc_safe)  {
    ADEBUG << "obstacle : " << obstacle.id() << " is follow too close";
    // return true;
  }
  return false;
}

bool SpeedDecider::UpdateSpeedData(
    const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr) {
  if (final_poly_ptr->Coef().empty()) {
    AERROR << "get final polynomial failed";
    return false;
  }
  SpeedData* speed_data = reference_line_info_->mutable_speed_data();
  speed_data->clear();
  const pnc::TrajectoryPoint& planning_start_point =
      frame_->planning_start_point();
  speed_data->AppendSpeedPoint(0.0, 0.0, planning_start_point.v(),
                               planning_start_point.a(),
                               planning_start_point.da());

  double s = 0.0, v = 0.0, a = 0.0, da = 0.0;
  double end_sample_time = final_poly_ptr->end_state().second;
  double t_step = speed_decider_config_.dense_time_resolution();

  // backward: modify reverse conditions
  int sample_num = (int)(end_sample_time / t_step);
  std::vector<double> ref_s(sample_num + 1);
  std::vector<double> ref_ds(sample_num + 1);
  std::vector<double> ref_dds(sample_num + 1);
  ref_s[sample_num] = std::max(0.0, final_poly_ptr->Eval(0, sample_num * t_step));
  ref_ds[sample_num] = std::max(0.0, final_poly_ptr->Eval(1, sample_num * t_step));
  ref_s[0] = 0.0;
  ref_ds[0] = planning_start_point.v();
  ref_dds[0] = planning_start_point.a();
  // modify: 
  for (int i = sample_num - 1; i > 0; --i) {
    s = std::max(0.0, final_poly_ptr->Eval(0, i * t_step));
    v = std::max(0.0, final_poly_ptr->Eval(1, i * t_step));
    if (s > ref_s[i + 1]) {
      s = ref_s[i + 1];
      // v = 0.0;
    }
    ref_s[i] = s;
    ref_ds[i] = v;
  }
  // forwark: modify speed more than cruising speed
  for (int i = 1; i < sample_num + 1; ++i) {
    if (ref_ds[i] > reference_line_info_->cruise_speed()) {
      ref_ds[i] = reference_line_info_->cruise_speed();
    }
    ref_s[i] = ref_s[i - 1] + ref_ds[i] * t_step;
    // ref_dds[i] = (ref_ds[i] - ref_ds[i - 1]) / t_step;
    ref_dds[i] = final_poly_ptr->Eval(2, i * t_step);
    // da = 2.0 * (ref_ds[i] - ref_ds[i - 1] - ref_dds[i - 1] * t_step) /
    //      (t_step * t_step);
    da = (ref_dds[i] - ref_dds[i - 1]) / t_step;
    speed_data->AppendSpeedPoint(t_step * i, ref_s[i], ref_ds[i], ref_dds[i],
                                 da);
  }
  s = ref_s.back();
  for (double t = t_step * (sample_num + 1); t <= FLAGS_trajectory_time_length;
       t += t_step) {
    s += ref_ds.back() * t_step;
    v = ref_ds.back();
    a = 0;
    da = 0;
    speed_data->AppendSpeedPoint(t, s, v, a, da);
  }

  if (speed_data->size() < 2) {
    return false;
  }
  // ADEBUG << speed_data->DebugString();
  return true;
};

bool SpeedDecider::FindTargetObstacle() {
  PathDecision* path_decision = reference_line_info_->path_decision();

  double closest_distance = std::numeric_limits<double>::infinity();

  SLBoundary platoon_leader_sl_boundary;
  bool is_overlap_lead_vehicle = true;
  if (LeadVehicle::Instance()->is_valided()) {
    // check overlap
    pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
    pnc::PathPoint ego_pos;
    ego_pos.set_x(truck_state.tractor_state().x());
    ego_pos.set_y(truck_state.tractor_state().y());
    ego_pos.set_theta(truck_state.tractor_state().heading());
    pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos);
    SLBoundary ego_tractor_sl_boundary;
    if (!reference_line_info_->reference_line().GetSLBoundary(
            ego_tractor_box, &ego_tractor_sl_boundary)) {
      AERROR << "ego_tractor_sl_boundary get failed";
      return false;
    }

    if (!reference_line_info_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
            &platoon_leader_sl_boundary)) {
      AERROR << "platoon_leader_sl_boundary get failed";
      return false;
    }
    
    if (platoon_leader_sl_boundary.start_l() >
            ego_tractor_sl_boundary.end_l() ||
        platoon_leader_sl_boundary.end_l() <
            ego_tractor_sl_boundary.start_l()) {
      ADEBUG << "ego is not overlap with platoon leader";
      is_overlap_lead_vehicle = false;
    }

    auto* obstacle_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
    ADEBUG << "leading vehicle is valid, id: " << obstacle_ptr->id();
    const auto& st_boundary = obstacle_ptr->st_boundary();
    if (!st_boundary.IsEmpty()) {
      const auto& lon_decision = obstacle_ptr->longitudinal_decision();
      if (lon_decision.has_follow() || lon_decision.has_stop()) {
        double distance_m = std::numeric_limits<double>::infinity();
        if (lon_decision.has_stop()) {
          has_stop_obstacle_ = true;
          stop_obstacle_ = path_decision->Find(obstacle_ptr->id());
          distance_m = lon_decision.stop().distance_m();
        } else if (lon_decision.has_follow()) {
          distance_m = lon_decision.follow().distance_m();
        }
        if (closest_distance > distance_m) {
          closest_distance = distance_m;
          target_obstacle_ = obstacle_ptr;
        }
      } else {
        AERROR << "leading vehicle has not longitudinal decision";
      }
    } else {
      AERROR << "leading vehicle' st_boundary is empty";
    }
  }

  for (const auto* obstacle_ptr : path_decision->obstacles().Items()) {
    const auto& st_boundary = obstacle_ptr->st_boundary();
    if (st_boundary.IsEmpty()) {
      continue;
    }
    const auto& lon_decision = obstacle_ptr->longitudinal_decision();
    if (lon_decision.has_follow() || lon_decision.has_stop()) {
      double distance_m = std::numeric_limits<double>::infinity();
      if (lon_decision.has_stop()) {
        has_stop_obstacle_ = true;
        stop_obstacle_ = path_decision->Find(obstacle_ptr->id());
        distance_m = lon_decision.stop().distance_m();
      } else if (lon_decision.has_follow()) {
        distance_m = lon_decision.follow().distance_m();
      }
      ADEBUG << "id, distance: " << obstacle_ptr->id() << ", " << distance_m;
      if (closest_distance > distance_m) {
        closest_distance = distance_m;
        target_obstacle_ = path_decision->Find(obstacle_ptr->id());
      }
    }
  }
  if (stop_obstacle_) {
    ADEBUG << "find stop obstacle, id: " << stop_obstacle_->id();
  }

  if (stop_obstacle_ && LeadVehicle::Instance()->is_valided()) {
    SLBoundary stop_sl_boundary;
    if (reference_line_info_->reference_line().GetSLBoundary(
            stop_obstacle_->bounding_box(), &stop_sl_boundary)) {
      double leader_end_s = platoon_leader_sl_boundary.end_s();
      if (stop_sl_boundary.start_s() <= leader_end_s) {
        ADEBUG << "stop obstacle is behind/within leader box, "
               << "stop_start_s=" << stop_sl_boundary.start_s()
               << ", leader_end_s=" << leader_end_s
               << ", override target_obstacle to stop obstacle";
        target_obstacle_ = stop_obstacle_;
        has_stop_obstacle_ = true;
      }
    }
  }

  if (target_obstacle_) {
    ADEBUG << "find target obstacle, id: " << target_obstacle_->id();
    return true;
  }
  return false;
}

SpeedDecider::FrontFrontVehicleInfo SpeedDecider::FindFrontFrontVehicle(
    const Obstacle* leading_vehicle,
    const PathDecision* path_decision,
    const SLBoundary& ego_tractor_sl_boundary,
    double ego_end_s) const {
  FrontFrontVehicleInfo result;

  // collect all candidate obstacles with valid longitudinal decisions,
  // following the same pattern as FindTargetObstacle()
  struct CandidateInfo {
    const Obstacle* obstacle;
    double distance_m;
  };
  std::vector<CandidateInfo> candidates;

  // include leading vehicle from LeadVehicle instance
  if (LeadVehicle::Instance()->is_valided()) {
    auto* lv_ptr = LeadVehicle::Instance()->obstacle_ptr().get();
    const auto& st_boundary = lv_ptr->st_boundary();
    if (!st_boundary.IsEmpty()) {
      const auto& lon_decision = lv_ptr->longitudinal_decision();
      if (lon_decision.has_follow() || lon_decision.has_stop()) {
        double dist = lon_decision.has_stop() ? lon_decision.stop().distance_m()
                                              : lon_decision.follow().distance_m();
        candidates.push_back({lv_ptr, dist});
      }
    }
  }

  // include all obstacles from path_decision
  for (const auto* obs_ptr : path_decision->obstacles().Items()) {
    const auto& st_boundary = obs_ptr->st_boundary();
    if (st_boundary.IsEmpty()) continue;
    const auto& lon_decision = obs_ptr->longitudinal_decision();
    if (!lon_decision.has_follow() && !lon_decision.has_stop()) continue;

    // skip if this is the same obstacle as the LeadVehicle already added
    if (LeadVehicle::Instance()->is_valided() &&
        obs_ptr->id() == LeadVehicle::Instance()->obstacle_ptr()->id()) {
      continue;
    }

    double dist = lon_decision.has_stop() ? lon_decision.stop().distance_m()
                                          : lon_decision.follow().distance_m();
    candidates.push_back({obs_ptr, dist});
  }

  // sort by distance_m ascending
  std::sort(candidates.begin(), candidates.end(),
            [](const CandidateInfo& a, const CandidateInfo& b) {
              return a.distance_m < b.distance_m;
            });

  // skip the current target obstacle (nearest leading vehicle),
  // then pick the first candidate that overlaps laterally with ego lane
  for (size_t idx = 0; idx < candidates.size(); ++idx) {
    const auto* cand = candidates[idx].obstacle;
    // skip the current leading vehicle
    if (leading_vehicle != nullptr &&
        cand->id() == leading_vehicle->id()) {
      continue;
    }
    // check lateral overlap with ego lane
    SLBoundary cand_sl_boundary;
    if (!reference_line_info_->reference_line().GetSLBoundary(
            cand->bounding_box(), &cand_sl_boundary)) {
      continue;
    }
    if (cand_sl_boundary.start_l() >= ego_tractor_sl_boundary.end_l() ||
        cand_sl_boundary.end_l() <= ego_tractor_sl_boundary.start_l()) {
      continue;  // not in same lane
    }

    // found the front-front vehicle
    result.is_valid = true;
    result.s_obs = cand_sl_boundary.start_s() - ego_end_s;
    result.v_obs = cand->speed();
    result.a_obs = cand->acceleration();
    ADEBUG << "front_front_vehicle: id=" << cand->id()
           << ", s=" << result.s_obs << ", v=" << result.v_obs
           << ", a=" << result.a_obs;
    break;
  }

  return result;
}

void SpeedDecider::GetTargetObstacleAcc() {
  std::string obs_id = "";
  double obs_v = 0.0;
  double obs_a = 0.0;

  if (target_obstacle_ != nullptr) {
    obs_id = target_obstacle_->id();
    obs_v = target_obstacle_->speed();
    obs_a = target_obstacle_->acceleration();
  }
  ADEBUG << "pre_obs_id_: " << pre_obs_id_;
  ADEBUG << "obs_id: " << obs_id;

  if (obs_id == pre_obs_id_) {
    double acc = (obs_v - pre_obs_v_) / (1 / FLAGS_planning_loop_rate);
    if (acc <= 5.0 && acc >= FLAGS_longitudinal_acceleration_lower_bound) {
      double a_temp = acc_mean_filter_.Update(acc);
      if (acc_mean_filter_.values_size() >= acc_mean_filter_.window_size()) {
        target_obstacle_acceleration_ = a_temp;
      } else {
        target_obstacle_acceleration_ = obs_a;
      }
    } else {
      AERROR << "Abnormal deceleration";
    }
  } else {
    target_obstacle_acceleration_ = obs_a;
    acc_mean_filter_.Clear();
  }
  target_obstacle_acceleration_ = pnc::Clamp(
      target_obstacle_acceleration_, 
      FLAGS_longitudinal_acceleration_lower_bound, 
      FLAGS_longitudinal_acceleration_upper_bound
  );
  
  ADEBUG << "pre_obs_v_: " << pre_obs_v_;
  ADEBUG << "obs_v: " << obs_v;
  ADEBUG << "target_obstacle_acceleration_: " << target_obstacle_acceleration_;

  pre_obs_id_ = obs_id;
  pre_obs_v_ = obs_v;
}

double SpeedDecider::CalThwRatio(std::string obs_id) {
  if (obs_id != pre_obs_id_) {
    obs_start_time_ = pnc::Time::NowInSeconds();
  }
  pre_obs_id_ = obs_id;

  constexpr double kMaxObstacleTime = 5.0;
  double obs_time = (pnc::Time::NowInSeconds() - obs_start_time_);
  obs_time = pnc::Clamp(obs_time, 0.0, kMaxObstacleTime);
  double thw_ratio = obs_time / kMaxObstacleTime;
  thw_ratio = pnc::Clamp(thw_ratio, 0.0, 1.0);
  ADEBUG << "obs_time, thw_ratio: " << obs_time << " s, " << thw_ratio;
  return thw_ratio;
}

double SpeedDecider::GetObsTime(std::string obs_id) {
  if (obs_id != pre_obs_id_) {
    obs_start_time_ = pnc::Time::NowInSeconds();
  }
  pre_obs_id_ = obs_id;
  double obs_time = (pnc::Time::NowInSeconds() - obs_start_time_);
  constexpr double kMaxObstacleTime = 5.0;
  obs_time = pnc::Clamp(obs_time, 0.0, kMaxObstacleTime);
  return obs_time;
}

bool SpeedDecider::HasKmerge() {
  // merge distance
  pnc::SLPoint truck_sl;
  pnc::Vec2d truck_xy{frame_->planning_start_point().path_point().x(),
                      frame_->planning_start_point().path_point().y()};
  frame_->GetCurrentReferenceLineInfo()->reference_line().XYToSL(truck_xy, &truck_sl);
  auto current_id = frame_->GetCurrentReferenceLineInfo()->reference_line().id();
  double dist_backward = 0.0;
  double dist_forward = 0.0;
  RoadTopologyHelper::Instance()->DistanceIntoOverlap(
      current_id, truck_sl.s(), &dist_backward, &dist_forward);
  ADEBUG << "dist_forward: " << dist_forward;
  if (dist_forward > 50.0) {
    return false;
  }
  // merge on the left or right
  auto left_reference_line_info = frame_->GetLeftReferenceLineInfo();
  auto right_reference_line_info = frame_->GetRightReferenceLineInfo();
  std::string ego_lane_id = reference_line_info_->path_id();
  if (left_reference_line_info != nullptr) {
    std::string left_lane_id = left_reference_line_info->path_id();
    if (RoadTopologyHelper::Instance()->OverlapType(ego_lane_id, left_lane_id)
            == OverlapInfo::Type::KMerge) {
      left_lateral_buffer_ = 1.8 + 3.6;
      right_lateral_buffer_ = -1.8;
      ADEBUG << "Ego lane merge left.";
      return true;
    }
  }
  if (right_reference_line_info != nullptr) {
    std::string right_lane_id = right_reference_line_info->path_id();
    if (RoadTopologyHelper::Instance()->OverlapType(ego_lane_id, right_lane_id)
            == OverlapInfo::Type::KMerge) {
      left_lateral_buffer_ = 1.8;
      right_lateral_buffer_ = -(1.8 + 3.6);
      ADEBUG << "Ego lane merge right.";
      return true;
    }
  }

  left_lateral_buffer_ = 1.8;
  right_lateral_buffer_ = -1.8;

  return false;
}

double SpeedDecider::MinVelocity(const double t, const double init_v, const double init_a) {
  if (init_a <= FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit) {
    double v =
        init_v + FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit * t;
    return v >= 0 ? v : 0.0;
  }

  double temp_t =
      (init_a - FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit) /
      (-FLAGS_comfortable_longitudinal_jerk_lower_bound);
  
  if (temp_t >= t) {
    double v = init_v + init_a * t +
               0.5 * FLAGS_comfortable_longitudinal_jerk_lower_bound * t * t;
    return v >= 0 ? v : 0.0;
  }

  double v =
      init_v + init_a * temp_t +
      0.5 * FLAGS_comfortable_longitudinal_jerk_lower_bound * temp_t * temp_t;
  v = v +
      FLAGS_comfortable_longitudinal_acceleration_lower_bound_by_speed_limit * (t - temp_t);
  return v >= 0 ? v : 0.0;
}

double SpeedDecider::CalAccelerationWithIDM(double v,
                                               double v_obs,
                                               double s,
                                               double s_desired,
                                               double a_obs,
                                               double v_ref,
                                               const ProblemParams &params) {
  int i = params.time_index;
  // desired acceleration
  double v_ratio = v / (v_ref + kEpsilon);
  double s_ratio = s_desired / (s + kEpsilon);
  double s_factor = 1.0;
  if (s > s_desired) {
    double s_diff = s - s_desired;
    s_diff = pnc::Clamp(s_diff, 0.0, 10.0);
    s_factor = -0.1 * s_diff + 1.0;
    s_ratio = s_ratio * s_factor;
  }
  // deceleration for high speed vehicle
  double obs_time = GetObsTime(params.obs_id);
  // ADEBUG << "obs_time: " << obs_time;
  static constexpr double kSRatioHighSpeed = 1.0;
  if (obs_time <= 2.0 && v_obs > v) {
    s_ratio = std::fmin(s_ratio, kSRatioHighSpeed);
  }

  if (i % kDebugStep == 0 && i <= kDebugAllStep) {
    ADEBUG << "t: " << i * params.unit_t
          << ", s, s_desired: " << s << ", " << s_desired
          << ", v, v_ref, v_obs: " << v << ", " << v_ref << "," << v_obs
          << ", v_ratio, s_ratio: " << v_ratio << ", " << s_ratio
          << ", s_thw, v * (v - v_obs), ab: " << v * params.thw << ", " 
          << v * (v - v_obs) << ", " << (2 * std::sqrt(params.max_acceleration * params.soft_deceleration) + kEpsilon);
  }

  // IIDM, free acceleration
  double a_iidm = 0.0;
  if (v <= v_ref) {
    a_iidm = params.max_acceleration * 
      (1 - std::pow(v_ratio, params.kDelta) - std::pow(s_ratio, 2));
  } else {
    a_iidm = params.soft_deceleration * 
      (1 - std::pow(v_ratio, params.max_acceleration / params.soft_deceleration * params.kDelta) - 
        std::pow(s_ratio, 2));
  }

  // CAH, constant acceleration heuristic model
  double a_cah = 0.0;
  if (v_obs * (v - v_obs) <= -2 * s * a_obs &&
      ((v_obs * v_obs - 2 * s * a_obs) != 0)) {
    a_cah = a_obs * (v * v) / (v_obs * v_obs - 2 * s * a_obs);
  } else {
    double v_theta = (v - v_obs < 0) ? 0 : 1;
    a_cah = a_obs - (v - v_obs) * (v - v_obs) * v_theta / (2 * s);
  }

  // adjust acceleration, except for emergency braking
  // a_obs = 0 is em obstacle
  // ADEBUG << "a_iidm, a_cah: " << a_iidm << ", " << a_cah;
  double a_desired = 0.0;
  if (a_obs == 0 || (a_obs != 0 && a_iidm >= a_cah) || a_obs < -1 * params.kDeltaDeceleration) {
    // ADEBUG << "use iidm";
    a_desired = a_iidm;
  } else {
    // ADEBUG << "use CAH";
    double c_acc = 0.5;
    a_desired = (1 - c_acc) * a_iidm +
                c_acc * (a_cah + params.soft_deceleration *
                                  std::tanh((a_iidm - a_cah) / params.soft_deceleration));
  }
  
  if (i % kDebugStep == 0 && i <= kDebugAllStep) {
    ADEBUG << "t: " << i * params.unit_t
          << ", a_desired: " << a_desired
          << ", s, s_desired: " << s << ", " << s_desired
          << ", v, v_ref, v_obs: " << v << ", " << v_ref << "," << v_obs
          << ", v_ratio, s_ratio: " << v_ratio << ", " << s_ratio;
  }

  return a_desired;
}

double SpeedDecider::CalAccelerationWithPID(double v,
                                            double v_obs,
                                            double s,
                                            double s_desired,
                                            double a_obs,
                                            double v_ref,
                                            const ProblemParams &params) {
  // (void)a_obs;
  double a_desired = 0.0;

  double v_delta = std::max(v - v_obs, 0.0);
  // double s_comfort_approach = v_delta * v_delta / (2.0 * params.soft_deceleration);
  double s_comfort_approach = 0.0;

  double distance_error = s - (s_desired + s_comfort_approach);
  double speed_offset = params.kPosition * distance_error;
  speed_offset = pnc::Clamp(speed_offset, params.speed_offset_lower, params.speed_offset_upper);

  double v_obs_ref = v_obs + speed_offset;
  double speed_error_upper = v_obs_ref - v;
  double speed_error_limit = std::min(v_obs_ref, v_ref) - v;
  
  double dec_delta = 0;
  double s_factor = 0;
  if (v_delta > 0 && v >= 10 / 3.6) {
    // double t_delta = s / v_delta;
    // dec_delta = - v_delta / t_delta;

    double s_diff = s - s_desired;
    const double s_delta = 10.0;
    s_diff = pnc::Clamp(s_diff, 0.0, s_delta);
    s_factor = - 1 / s_delta * s_diff + 1;
    s_factor = pnc::Clamp(s_factor, 0.0, 1.0);

    dec_delta = s_factor * a_obs + (v_delta * v_delta) / (-2 * std::max(s, 1.0));
  }

  double a_offset_limit = params.kPosition * speed_error_limit;
  a_offset_limit = pnc::Clamp(a_offset_limit, -1.5, 2.0);
  double a_desired_1 = dec_delta + a_offset_limit;

  double a_offset_upper = params.kPosition * speed_error_upper;
  double a_desired_2 = dec_delta + a_offset_upper;

  if (a_desired_2 > 0) {
    a_desired = a_desired_2;
  } else {
    a_desired = a_desired_1;
  }

  int i = params.time_index;
  if (i % kDebugStep == 0 && i <= kDebugAllStep) {
    ADEBUG << "t: " << i * params.unit_t
          // << ", speed_offset, speed_error_upper, speed_error_limit: "
          // << speed_offset << ", " << speed_error_upper << ", " << speed_error_limit << ", "
          << ", s_factor, dec_delta, a_offset_limit, a_offset_upper: "
          << s_factor << ", " << dec_delta << ", " << a_offset_limit << ", " << a_offset_upper << ", "
          << ", s, s_desired, s_comfort_approach: " 
          << s << ", " << s_desired << ", " << s_comfort_approach << ", "
          << ", v, v_obs, v_ref: " 
          << v << ", " << v_obs << ", " << v_ref << ", "
          << "a_obs, a_desired, a_desired_1:, a_desired_2: " 
          << a_obs << ", "
          << a_desired << ", "
          << a_desired_1 << ", "
          << a_desired_2 << ", ";
  }

  return a_desired;
}

double SpeedDecider::CalAccelerationWithCACC(double v_ego, double v_obs,
                                             double s_ego, double s_obs,
                                             double s_desired, double a_obs,
                                             double v_ref,
                                             const ProblemParams& params) {
  double kP = 0.1;
  const double kV = 0.4;
  const double kA = 0.9;

  double s_gap = s_obs - s_ego;

  double effective_s_desired = s_desired;
  double transition_factor = 1.0;
  if (params.leading_vehicle &&
      params.leading_vehicle->is_lead_vehicle() == false) {
    const double kMinGapBuffer = 1.0;  // 最小缓冲距离
    double v_rel = v_ego - v_obs;
    transition_factor = std::clamp((v_rel + 3.0) / 3.0, 0.0, 1.0);
    double s_target_min = s_gap + kMinGapBuffer;
    effective_s_desired = s_target_min * (1.0 - transition_factor) +
                          s_desired * transition_factor;
  }

  if (params.leading_vehicle &&
      params.leading_vehicle->is_lead_vehicle() == true && v_ego < 0.5 &&
      v_obs > 0.1 && a_obs > 0.0) {
    effective_s_desired = std::min(effective_s_desired, s_gap + 0.5);
  }

  double s_error = effective_s_desired - s_gap;
  s_error = pnc::Clamp(s_error, -15.0, 60.0);
  double a_position = -kP * s_error;

  const double kGapBlendStart = 1.5 * s_desired;
  const double kGapBlendEnd = 2.5 * s_desired;
  double gap_ratio = std::clamp(
      (s_gap - kGapBlendStart) / (kGapBlendEnd - kGapBlendStart + kEpsilon),
      0.0, 1.0);
  double v_target = (1.0 - gap_ratio) * std::min(v_obs, v_ref) +
                    gap_ratio * v_ref;

  double v_error = v_ego - v_target;
  double a_velocity = -kV * v_error;

  auto CalcDistFactor = [s_desired](double s_gap) {
    const double s_delta = 20.0;
    return s_gap <= s_desired
               ? 1.0
               : std::max(0.0, 1.0 - (s_gap - s_desired) / s_delta);
  };

  double a_feedforward = CalcDistFactor(s_gap) * kA * a_obs;

  if (params.leading_vehicle &&
      params.leading_vehicle->is_lead_vehicle() == false && v_obs > v_ego) {
    a_feedforward = 0.0;
  }

  double a_desired = a_position + a_velocity + a_feedforward;

  int i = params.time_index;
  if (i % kDebugStep == 0 && i <= kDebugAllStep) {
    ADEBUG << "---t=" << i * 0.1 << ", v_ego=" << v_ego << ", v_obs=" << v_obs
           << ", s_ego=" << s_ego << ",s_obs=" << s_obs
           << ", s_desired=" << s_desired << ", a_obs=" << a_obs
           << ", effective_s_desired=" << effective_s_desired
           << ", s_gap=" << s_gap << ", v_ref=" << v_ref;
    ADEBUG << "---a_p=" << a_position << ", a_v=" << a_velocity
           << ", a_obs=" << a_feedforward;
  }

  return a_desired;
}

bool SpeedDecider::OnLaneForwardSimulation(SpeedData* const speed_data) {
  if (is_simulation_completed_) {
    return true;
  }

  ProblemParams params;

  PathDecision* path_decision = reference_line_info_->path_decision();
  double ego_front_edge_to_center = pnc::TruckConfigProvider::GetConfig()
                                    .tractor_config()
                                    .front_edge_to_center() - 1.0;
  pnc::Vec2d truck_xy(pnc::TruckStateProvider::tractor_x(), 
                      pnc::TruckStateProvider::tractor_y());
  pnc::SLPoint truck_sl;
  reference_line_info_->reference_line().XYToSL(truck_xy, &truck_sl);
  ego_front_edge_to_center = ego_front_edge_to_center + truck_sl.s();
  ADEBUG << "ego_front_edge_to_center: " << ego_front_edge_to_center;

  // get ego vehicle position
  pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
  pnc::PathPoint ego_pos;
  if (pnc::TruckStateProvider::speed() <= 20.0 / 3.6) {
    is_use_ego_position_ = false;
  } else if (pnc::TruckStateProvider::speed() >= 30.0 / 3.6) {
    is_use_ego_position_ = true;
  }
  if (is_use_ego_position_) {
    ego_pos.set_x(truck_state.tractor_state().x());
    ego_pos.set_y(truck_state.tractor_state().y());
    ego_pos.set_theta(truck_state.tractor_state().heading());
  } else {
    ego_pos.set_x(frame_->planning_start_point().path_point().x());
    ego_pos.set_y(frame_->planning_start_point().path_point().y());
    ego_pos.set_theta(frame_->planning_start_point().path_point().theta());
  }
  pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos);
  SLBoundary ego_tractor_sl_boundary;
  double ego_end_s = reference_line_info_->tractor_sl_boundary().end_s();
  if (reference_line_info_->reference_line().GetSLBoundary(
          ego_tractor_box, &ego_tractor_sl_boundary)) {
    ego_end_s = ego_tractor_sl_boundary.end_s();
  }
  ADEBUG << "ego_end_s: " << ego_end_s;

  // get leading vehicle
  params.leading_vehicle = nullptr;
  const StGraphData& st_graph_data = reference_line_info_->st_graph_data();
  const auto& speed_limit = st_graph_data.speed_limit();
  if (target_obstacle_ == nullptr) {
    ADEBUG << "target_obstale is null";
    SLBoundary leading_vehicle_sl_boundary;
    for (const auto* boundary : st_graph_data.st_boundaries()) {
      Obstacle* obstacle = nullptr;
      if (boundary->is_leading_vehicle()) { 
        obstacle = LeadVehicle::Instance()->obstacle_ptr().get();
      } else {
        obstacle = path_decision->Find(boundary->id());
      }
      ADEBUG << "id: " << boundary->id();

      SLBoundary sl_boundary;
      if (obstacle != nullptr && 
          reference_line_info_->reference_line().GetSLBoundary(
                            obstacle->bounding_box(), &sl_boundary)) {
        ADEBUG << "start_s=" << sl_boundary.start_s()
               << ", end_s=" << sl_boundary.end_s();
        if (params.leading_vehicle == nullptr && 
          obstacle != nullptr &&
          sl_boundary.start_s() >= ego_end_s) {
          params.leading_vehicle = obstacle;
          leading_vehicle_sl_boundary = sl_boundary;
          ADEBUG << "自车前方";
        } else if (obstacle != nullptr && sl_boundary.end_s() >= ego_end_s &&
            sl_boundary.start_s() < leading_vehicle_sl_boundary.start_s()) {
          params.leading_vehicle = obstacle;
          leading_vehicle_sl_boundary = sl_boundary;
          ADEBUG << "自车前方更近的车";
        }
      }
    }
  } else {
    params.leading_vehicle = target_obstacle_;
  }
  if (params.leading_vehicle) {
      ADEBUG << "target_obstacle: " << params.leading_vehicle->id();
  }

  // get platoon leadding vechile position
  SLBoundary platoon_leader_sl_boundary;
  double platoon_obs_start_s = 300.0;
  if (internal_->planning_status().platooning_status().pattern_type() == PatternType::PLATOON) {
    if (LeadVehicle::Instance()->is_trailer_valided() &&
        reference_line_info_->reference_line().GetSLBoundary(
            LeadVehicle::Instance()->trailer_obstacle_ptr()->bounding_box(),
            &platoon_leader_sl_boundary)) {
      platoon_obs_start_s = platoon_leader_sl_boundary.start_s();
    } else if (LeadVehicle::Instance()->is_valided() &&
               reference_line_info_->reference_line().GetSLBoundary(
                   LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
                   &platoon_leader_sl_boundary)) {
      platoon_obs_start_s = platoon_leader_sl_boundary.start_s();
    }
  } else {
    if(params.leading_vehicle != nullptr && 
       reference_line_info_->reference_line().GetSLBoundary(
        params.leading_vehicle->bounding_box(),
        &platoon_leader_sl_boundary)) {
      platoon_obs_start_s = platoon_leader_sl_boundary.start_s();
    }
  }
  double platoon_s_obs = platoon_obs_start_s - ego_end_s;
  ADEBUG << "platoon_s_obs: " << platoon_s_obs;

  // // box
  // pnc::PathPoint ego_pos_act;
  // ego_pos_act.set_x(truck_state.tractor_state().x());
  // ego_pos_act.set_y(truck_state.tractor_state().y());
  // ego_pos_act.set_theta(truck_state.tractor_state().heading());
  // pnc::Box2d ego_tractor_act_box = pnc::TruckHelper::TractorBox(ego_pos_act);
  // double box_s_diff =
  //     ego_tractor_box.center_x() - ego_tractor_act_box.center_x();
  // ADEBUG << "ego_tractor_act_box: " << ego_tractor_act_box.DebugString();
  // ADEBUG << "ego_tractor_box: " << ego_tractor_box.DebugString();
  // ADEBUG << "box_s_diff: " << box_s_diff;

  // get leading vehicle's position and speed
  double t_obs = 0.0;
  double s_obs = 0.0;
  double v_obs = 0.0;
  double a_obs = 0.0;
  std::string obs_id = "";
  static constexpr bool kEnableStBoundary = true;
  STBoundary* leading_vehicle_st_boundary = nullptr;
  if (params.leading_vehicle != nullptr) {
    // obstacle position
    if (kEnableStBoundary) {
      for (const auto* boundary : st_graph_data.st_boundaries()) {
        if (boundary->id() == params.leading_vehicle->id()) {
          ADEBUG << "find leading vehicle's st_boundary";
          leading_vehicle_st_boundary = const_cast<STBoundary*>(boundary);
          if (params.leading_vehicle->is_lead_vehicle()) {
            SLBoundary leader_sl_boundary;
            if (LeadVehicle::Instance()->is_trailer_valided() &&
                reference_line_info_->reference_line().GetSLBoundary(
                    LeadVehicle::Instance()
                        ->trailer_obstacle_ptr()
                        ->bounding_box(),
                    &leader_sl_boundary)) {
              s_obs = leader_sl_boundary.start_s() - ego_end_s;
              t_obs = leading_vehicle_st_boundary->bottom_left_point().t();
              ADEBUG << "leader_start_s: " << leader_sl_boundary.start_s()
                     << ", leader_end_s: " << leader_sl_boundary.end_s();
            } else if (LeadVehicle::Instance()->is_valided() &&
                       reference_line_info_->reference_line().GetSLBoundary(
                           LeadVehicle::Instance()
                               ->obstacle_ptr()
                               ->bounding_box(),
                           &leader_sl_boundary)) {
              s_obs = leader_sl_boundary.start_s() - ego_end_s;
              t_obs = leading_vehicle_st_boundary->bottom_left_point().t();
              ADEBUG << "leader_start_s: " << leader_sl_boundary.start_s()
                      << ", leader_end_s: " << leader_sl_boundary.end_s();
            } else {
              s_obs = leading_vehicle_st_boundary->bottom_left_point().s();
              t_obs = leading_vehicle_st_boundary->bottom_left_point().t();
            }
          } else {
            s_obs = leading_vehicle_st_boundary->bottom_left_point().s();
            t_obs = leading_vehicle_st_boundary->bottom_left_point().t();
          }
          break;
        }
      }
    } else {
      s_obs = params.leading_vehicle->bounding_box().center_x() - 
            params.leading_vehicle->bounding_box().length() / 2 -
            ego_end_s;
    }
    
    // v and a
    if (params.leading_vehicle->is_lead_vehicle()) {
      v_obs = params.leading_vehicle->speed();
      a_obs = params.leading_vehicle->acceleration();
    } else {
      if (FLAGS_use_utm_coordinate) {
        auto localize_pose = pnc::TruckStateProvider::localize_pose();
        double heading_diff = params.leading_vehicle->perception_obstacle().heading() - localize_pose.heading;
        v_obs = params.leading_vehicle->speed() * std::cos(heading_diff);
      } else {
        // v_obs = params.leading_vehicle->speed() *
        //     std::cos(params.leading_vehicle->perception_obstacle().heading());
        pnc::PathPoint proj_pt =
            reference_line_info_->reference_line().GetReferencePoint(
                params.leading_vehicle->perception_obstacle().position().x(),
                params.leading_vehicle->perception_obstacle().position().y());
        v_obs = params.leading_vehicle->perception_obstacle().velocity().x() *
                    std::cos(proj_pt.theta()) +
                params.leading_vehicle->perception_obstacle().velocity().y() *
                    std::sin(proj_pt.theta());
        ADEBUG << "proj_pt.theta: " << proj_pt.theta() * 57.3;
        ADEBUG << "v, proj_v: " << v_obs << ", "
               << params.leading_vehicle->speed();
      }
    }

    // id
    obs_id = params.leading_vehicle->id();

    // range
    double consider_range = 100;
    if (params.leading_vehicle->is_lead_vehicle()) {
      consider_range = 300;
    }
    if (s_obs > consider_range) {
      s_obs = 300.0;
      v_obs = reference_line_info_->cruise_speed();
      obs_id = "";
      ADEBUG << "longitudinal distance is too far, leading vehicle is virtual";
    }

    // debug
    ADEBUG << "leading vehicle(id, s, v, a): " << params.leading_vehicle->id()
           << ", " << s_obs << ", " << v_obs << ", " << a_obs;
    

  } else {
    // virtual obstacle
    s_obs = 300.0;
    v_obs = reference_line_info_->cruise_speed();
    obs_id = "";
    ADEBUG << "leading vehicle is virtual";
  }
  params.obs_id = obs_id;

  // s_obs = s_obs_mean_filter_.Update(s_obs); // 需要均值滤波，每帧之间跳变比较大
  // v_obs = v_obs_mean_filter_.Update(v_obs); // 需要均值滤波，每帧之间跳变比较大
  // a_obs = a_obs_mean_filter_.Update(a_obs); // 不需要，该值需要及时性
  AERROR << "mean_filter(s, v, a): " << s_obs << ", " << v_obs << ", " << a_obs;

  // 估计的障碍物加速度, 编队直接用加速度，社会车辆或加速度不可用时估计加速度
  if ((params.leading_vehicle != nullptr && !params.leading_vehicle->is_lead_vehicle()) ||
      (params.leading_vehicle != nullptr && params.leading_vehicle->is_lead_vehicle() && 
       LeadVehicle::Instance()->is_acc_invalid())) {
    a_obs = target_obstacle_acceleration_;
  }
  ADEBUG << "id, t_obs, s_obs, v_obs, a_obs: " << obs_id << ", " << t_obs
         << ", " << s_obs << ", " << v_obs << ", " << a_obs;

  // 交互障碍物的位置还原
  if (params.leading_vehicle != nullptr &&
      !params.leading_vehicle->is_lead_vehicle()) {
    double t_obs_diff = std::max(t_obs - 0.3, 0.0);
    double s_obs_diff =
        v_obs * t_obs_diff + 0.5 * a_obs * t_obs_diff * t_obs_diff;
    s_obs = std::max(s_obs - s_obs_diff, 0.0);
    ADEBUG << "update, id, t_obs, s_obs: " << obs_id << ", 0, " << s_obs;
  } else {
    ADEBUG << "not update";
  }

  double delta_s_obs = s_obs - pre_s_obs_;
  double delta_v_obs = v_obs - pre_v_obs_;
  double delta_a_obs = a_obs - pre_a_obs_;
  pre_s_obs_ = s_obs;
  pre_v_obs_ = v_obs;
  pre_a_obs_ = a_obs;
  ADEBUG << "cal_delta_s: " << (frame_->planning_start_point().v() - v_obs) * 0.1;
  ADEBUG << "delta_s_obs, delta_v_obs, delta_a_obs: " 
         << delta_s_obs << ", "
         << delta_v_obs << ", "
         << delta_a_obs;

  // IDM parameters
  params.unit_t = speed_decider_config_.dense_time_resolution();
  params.dimension_t = static_cast<int>(FLAGS_trajectory_time_length / params.unit_t);

  // vehicle state
  double v = frame_->planning_start_point().v();
  double v_ref = reference_line_info_->cruise_speed();

  // time headway and safety distance
  if (FLAGS_is_l4_licence_test) {
    FLAGS_longitudinal_follow_time_gap = 2.0;
  }
  double thw = FLAGS_longitudinal_follow_time_gap;
  double safe_distance = FLAGS_longitudinal_safe_distance;
  double thw_tolerance = FLAGS_longitudinal_follow_time_gap_tolerance;
  if (params.leading_vehicle != nullptr && params.leading_vehicle->is_lead_vehicle()) {
    thw = PlatoonInstruction::Instance()->command().time_headway();
    safe_distance = PlatoonInstruction::Instance()->command().min_safe_following_distance();
  }
  if (params.leading_vehicle != nullptr && params.leading_vehicle->is_virtual()) {
    ADEBUG << "leading vehicle is virtual";
    thw = 1.0;
    safe_distance = 5.0;
  }
  thw = std::max(thw, 0.0);
  params.thw = thw;
  params.safe_distance = safe_distance;
  // double thw_ratio = CalThwRatio(obs_id);
  // thw = thw * thw_ratio;
  ADEBUG << "thw and s0: " << thw << ", " << safe_distance;

  double obs_time = GetObsTime(obs_id);
  ADEBUG << "obs_time: " << obs_time;

  // max aceceleration and deceleration
  params.max_acceleration = 
      pnc::TruckStateProvider::GetComfortableAcceleration();
  params.soft_deceleration = 2.0;
  if (params.leading_vehicle != nullptr && params.leading_vehicle->is_lead_vehicle()) {
    params.max_acceleration = std::max(params.max_acceleration, a_obs);
  }
  max_accel_tracker_.Update(params.max_acceleration);
  params.max_acceleration = max_accel_tracker_.GetMax();

  const auto& steer_info = frame_->GetSteerInfo();
  double steer_angle_actual = steer_info.steer_angle_actual() * 57.3;  // deg
  double max_acc_factor =
      1.0 + (0.2 - 1.0) * (std::fabs(steer_angle_actual) - 30) / (180 - 30);
  max_acc_factor = pnc::Clamp(max_acc_factor, 0.2, 1.0);
  double speed_factor_for_acc = 1.0;
  if (max_acc_factor <= 0.8) {
    speed_factor_for_acc = pnc::TruckStateProvider::speed() / (10.0 / 3.6);
    speed_factor_for_acc = pnc::Clamp(speed_factor_for_acc, 0.2, 1.0);
    max_acc_factor = max_acc_factor / speed_factor_for_acc;
  }
  double max_acc_limit_by_steer_angle =
      max_acc_factor * params.max_acceleration;
  params.max_acceleration =
      std::fmin(params.max_acceleration, max_acc_limit_by_steer_angle);
  ADEBUG << "steer_angle_actual=" << steer_angle_actual
         << ", speed_factor_for_acc=" << speed_factor_for_acc
         << ", max_acc_factor=" << max_acc_factor
         << ", max_acceleration=" << params.max_acceleration
         << ", max_acc_limit_by_steer_angle=" << max_acc_limit_by_steer_angle;

  pnc::TruckStateProvider::UpdateMaxAcceleration(params.max_acceleration);
  ADEBUG << "max_acceleration, soft_deceleration: " << params.max_acceleration << ", " << params.soft_deceleration;
  
  params.kDeltaDeceleration = 3.0;
  params.max_deceleration = FLAGS_longitudinal_acceleration_lower_bound;
  if (FLAGS_is_l4_licence_test) {
    params.max_deceleration = -1 * pnc::TruckConfigProvider::GetConfig()
                                       .tractor_config()
                                       .max_deceleration();
  }
  if (params.leading_vehicle != nullptr && params.leading_vehicle->is_lead_vehicle()) {
    params.max_deceleration = std::fmin(params.max_deceleration, a_obs - params.kDeltaDeceleration);
    params.max_deceleration = std::fmax(params.max_deceleration,
                                 -1 * pnc::TruckConfigProvider::GetConfig().tractor_config().max_deceleration());
  }
  pnc::TruckStateProvider::UpdateMaxDeceleration(params.max_deceleration);
  ADEBUG << "max_deceleration: " << params.max_deceleration;

  // simulation
  std::vector<double> s_vec;
  std::vector<double> v_vec;
  std::vector<double> a_vec;
  double s_current = 0.0;
  double v_limit = v_ref;
  double a_desired = 0.0;
  double a_desired_normal = 0.0;
  double a_desired_economical = 0.0;
  double a_cruise = 0.0;
  // double a_iidm = 0.0;
  // double a_cah = 0.0;
  ADEBUG << "start_point(s, v, a): "
         << frame_->planning_start_point().path_point().s() << ", " 
         << frame_->planning_start_point().v() << ", " 
         << frame_->planning_start_point().a();
  ADEBUG << "v: " << v;
  ADEBUG << "s_obs, v_obs, a_obs: " << s_obs << ", " << v_obs << ", " << a_obs;

  double a_pre = frame_->planning_start_point().a();
  double soft_jerk = -FLAGS_comfortable_longitudinal_jerk_lower_bound;

  double s_obs_t0 = s_obs;
  double s_ref_t0 = safe_distance + v * thw;

  double stop_s_obs = 300.0;
  double stop_v_obs = 0.0;
  double stop_a_obs = 0.0;
  if (has_stop_obstacle_ && stop_obstacle_) {
    stop_s_obs = 300.0;
    const STBoundary* stop_st_boundary = nullptr;
    for (const auto* boundary : st_graph_data.st_boundaries()) {
      if (boundary != nullptr &&
          boundary->id() == stop_obstacle_->id()) {
        stop_st_boundary = boundary;
        break;
      }
    }
    if (stop_st_boundary != nullptr && !stop_st_boundary->IsEmpty()) {
      stop_s_obs = stop_st_boundary->bottom_left_point().s();
    }
    stop_v_obs = stop_obstacle_->speed();
    stop_a_obs = stop_obstacle_->acceleration();
    ADEBUG << "stop-s_obs, v_obs, a_obs: " << stop_s_obs << ", " << stop_v_obs
           << ", " << stop_a_obs;
  }

  // min stop distance
  {
    pnc::PathPoint ego_pos_actual;
    ego_pos_actual.set_x(truck_state.tractor_state().x());
    ego_pos_actual.set_y(truck_state.tractor_state().y());
    ego_pos_actual.set_theta(truck_state.tractor_state().heading());
    pnc::Box2d ego_tractor_box = pnc::TruckHelper::TractorBox(ego_pos_actual);
    SLBoundary ego_tractor_sl_boundary_new;
    double ego_end_s_actual =
        reference_line_info_->tractor_sl_boundary().end_s();
    if (reference_line_info_->reference_line().GetSLBoundary(
            ego_tractor_box, &ego_tractor_sl_boundary_new)) {
      ego_end_s_actual = ego_tractor_sl_boundary_new.end_s();
    }

    if (has_stop_obstacle_ && stop_obstacle_) {
      SLBoundary stop_obstacle_sl_boundary;
      double stop_s_obs_actural = 300.0;
      if (reference_line_info_->reference_line().GetSLBoundary(
              stop_obstacle_->bounding_box(), &stop_obstacle_sl_boundary)) {
        stop_s_obs_actural = stop_obstacle_sl_boundary.start_s() - ego_end_s_actual;
      }
      stop_s_obs_actural = std::max(stop_s_obs_actural, 0.0);
      reference_line_info_->set_min_stop_distance(stop_s_obs_actural);
      ADEBUG << "[min stop distance]stop-s_obs: " << stop_s_obs_actural;
    }
  }

  bool is_oncoming_vehicle = false;
  if (params.leading_vehicle != nullptr &&
      params.leading_vehicle->is_lead_vehicle() == false &&
      params.leading_vehicle->speed() *
              cos(params.leading_vehicle->perception_obstacle().heading()) <
          -1.0) {
    is_oncoming_vehicle = true;
  }
  ADEBUG << "is_oncoming_vehicle: " << is_oncoming_vehicle;

  // Detect crossing obstacle when platoon is in a turn (turn-yield-straight)
  const Obstacle* crossing_obs = FindCrossingObstacleInTurn();
  double crossing_s = 300.0;
  double crossing_v = 0.0;
  if (crossing_obs != nullptr) {
    PathDecision* path_decision = reference_line_info_->path_decision();
    auto* mutable_crossing_obs = path_decision->Find(crossing_obs->id());
    if (mutable_crossing_obs != nullptr &&
        !mutable_crossing_obs->st_boundary().IsEmpty()) {
      crossing_s = mutable_crossing_obs->st_boundary().min_s();
    } else {
      // Fallback: use SL boundary when ST boundary is empty (memory case)
      SLBoundary crossing_sl;
      if (reference_line_info_->reference_line().GetSLBoundary(
              crossing_obs->bounding_box(), &crossing_sl)) {
        crossing_s = crossing_sl.start_s() - ego_end_s;
      }
    }
    crossing_v = crossing_obs->speed();
    AINFO << "Turn-yield: crossing_obs=" << crossing_obs->id()
          << ", crossing_s=" << crossing_s << ", crossing_v=" << crossing_v;
  }

  // Log CROSS obstacles (populated by Process()) for the yield constraint below.
  if (!cross_st_boundaries_.empty()) {
    for (const auto* boundary : cross_st_boundaries_) {
      AINFO << "CrossYield: CROSS obstacle id=" << boundary->id()
            << ", t range=[" << boundary->min_t() << ", "
            << boundary->max_t() << "]";
    }
  }

  // find front-front vehicle (disabled when leading vehicle is platoon leader)
  double ff_s_obs = 300.0;
  double ff_v_obs = 0.0;
  double ff_a_obs = 0.0;
  bool has_front_front_vehicle = false;
  if (params.leading_vehicle == nullptr ||
      !params.leading_vehicle->is_lead_vehicle()) {
    auto ff_info = FindFrontFrontVehicle(params.leading_vehicle, path_decision,
                                         ego_tractor_sl_boundary, ego_end_s);
    ff_s_obs = ff_info.s_obs;
    ff_v_obs = ff_info.v_obs;
    ff_a_obs = ff_info.a_obs;
    has_front_front_vehicle = ff_info.is_valid;
  }

  // dynamic model
  Eigen::VectorXd init_states(3);
  double init_a = frame_->planning_start_point().a();
  init_states << s_current, v, init_a;
  longitudinal_dynamics_model_->init_states(init_states);

  double pre_s_state = 0.0;

  double max_speed_limit = 120 / 3.6;
  if (frame_->GetCurrentReferenceLineInfo() != nullptr) {
    max_speed_limit = frame_->GetCurrentReferenceLineInfo()->reference_line().max_speed_limit();
  } else {
    max_speed_limit = reference_line_info_->reference_line().max_speed_limit();
  }

  ADEBUG << "v: " << v;
  for (int i = 0; i <= params.dimension_t; i++) {
    params.time_index = i;
    double t = i * params.unit_t;
    double v_ref_prefered = reference_line_info_->cruise_speed();
    if (i > 0) {
      // reference speed
      speed_limit.GetSpeedLimitByS(s_current + v * thw, &v_limit); // map speed limit
      v_limit = std::fmin(v_limit, reference_line_info_->cruise_speed());
      const double min_speed = MinVelocity((i + 1) * params.unit_t, 
                                           frame_->planning_start_point().v(), 
                                           frame_->planning_start_point().a());
      // ADEBUG << "t, speed_limit, min_speed: " << i * unit_t << ", " << v_limit << ", " << min_speed;
      v_ref = std::fmax(std::fmax(v_limit, min_speed), 0.0); // target_speed
      double target_speed = reference_line_info_->cruise_speed();
      const auto& lane_change_status = internal_->planning_status().lane_change_status();
      if (lane_change_status.status() == LaneChangeStatus::LANE_CHANGE_PREPARE) {
        v_ref = std::fmin(v_ref, lane_change_status.prepare_speed());
      }
      v_ref_prefered = v_ref;

      // cal a_cruise
      double gain_velocity = 0.4;
      a_cruise = gain_velocity * (v_ref - v);
      a_cruise = std::max(a_cruise, -0.5);  

      // if (i % kDebugStep == 0 && i <= kDebugAllStep) ADEBUG << "v_ref: " << v_ref;

      // reference distance, <s, v>
      // if (t <= s_limit_end_t && i < s_v_limit.size() && 
      //     s_v_limit[i].first != 0 && s_obs > s_v_limit[i].first) {
      //   ADEBUG << "t = " << t 
      //          << " s, change s_obs: " << s_obs << " -> " << s_v_limit[i].first
      //          << " , change v_obs: " << v_obs << " -> " << s_v_limit[i].second;
      //   s_obs = s_v_limit[i].first;
      //   v_obs = s_v_limit[i].second;
      // }

      double v_diff = std::fabs(v - v_obs);
      double max_v_diff = 3.0;
      double min_v_diff = 1.0;
      v_diff = pnc::Clamp(v_diff, min_v_diff, max_v_diff);
      double v_factor = 1.0;
      v_factor = (1 / (max_v_diff - min_v_diff)) * v_diff - (min_v_diff / (max_v_diff - min_v_diff));

      double s = std::fmax(kEpsilon, s_obs - s_current);

      double s_desired = safe_distance + std::fmax(0.0,
          v * thw + v_factor * v * (v - v_obs) / 
          (2 * std::sqrt(params.max_acceleration * params.soft_deceleration) + kEpsilon));
      double s_desired_max = safe_distance + std::fmax(0.0,
          v * (thw + thw_tolerance) + v_factor * v * (v - v_obs) / 
          (2 * std::sqrt(params.max_acceleration * params.soft_deceleration) + kEpsilon));
      double s_desired_min = safe_distance + std::fmax(0.0,
          v * (thw - thw_tolerance) + v_factor * v * (v - v_obs) / 
          (2 * std::sqrt(params.max_acceleration * params.soft_deceleration) + kEpsilon));
      if (i % kDebugStep == 0 && i <= kDebugAllStep) {
        // ADEBUG << "safe_distance, v * thw, v_factor, s_other: " 
        //        << safe_distance << ", "
        //        << v * thw << ", "
        //        << v_factor << ", "
        //        << v_factor * v * (v - v_obs) / 
        //   (2 * std::sqrt(params.max_acceleration * params.soft_deceleration) + kEpsilon) << ", ";
        // ADEBUG << "s_desired, s_desired_max, s_desired_min: " 
        //        << s_desired << ", "
        //        << s_desired_max << ", "
        //        << s_desired_min;
      }

      double s_desired_economical = s_desired;
      double v_ref_temp = v_ref;
      if (params.leading_vehicle != nullptr) {
        // s_desired_economical
        double v_obs_temp = v_obs;
        if (s_obs > s_desired_max) {
          s_desired_economical = s_desired_max;
          v_obs_temp += (s_obs - s_desired_max) * 0.1; // 这个有问题
        } else if (s_obs < s_desired_min) {
          s_desired_economical = s_desired_min;
        } else {
          s_desired_economical = s_desired;
        }
        // v_ref, IDM need v_obs_temp * 1.5
        v_ref_temp = std::fmin(v_obs_temp, v_ref_temp); // target_speed

        // // platoon
        // if (params.leading_vehicle->is_lead_vehicle() == false &&
        //     LeadVehicle::Instance()->is_valided()) {
        //   v_ref_temp = std::fmin(LeadVehicle::Instance()->speed(), v_ref_temp);
        // }
      }
      v_ref = std::fmin(v_ref_temp, v_ref);
      v_ref = std::fmin(target_speed, v_ref);

      /* select algorithm */
      // a_desired_normal = CalAccelerationWithIDM(v, v_obs, s, s_desired, a_obs, v_ref, params);
      // a_desired_economical = CalAccelerationWithIDM(v, v_obs, s, s_desired_economical, a_obs, v_ref, params);

      // a_desired_normal = CalAccelerationWithPID(v, v_obs, s, s_desired, a_obs, v_ref, params);
      // a_desired_economical = CalAccelerationWithPID(v, v_obs, s, s_desired_economical, a_obs, v_ref, params);

      // 时距距离
      s_desired = safe_distance + std::fmax(0.0, v * thw);

      // // 安全距离
      // if (params.leading_vehicle &&
      //     params.leading_vehicle->is_lead_vehicle() == false) {
      //   const double AObsMax = -6.0;
      //   const double AEgoSoft = -3.0;
      //   double s_safe =
      //       (v_obs * v_obs) / (2 * AObsMax) - (v * v) / (2 * AEgoSoft);

      //   if (i % kDebugStep == 0 && i <= kDebugAllStep) {
      //     ADEBUG << "s_desired=" << s_desired << ", s_safe=" << s_safe;
      //   }

      //   s_desired = std::max(s_desired, s_safe);
      // }

      a_desired_normal = CalAccelerationWithCACC(v, v_obs, s_current, s_obs, s_desired, a_obs, v_ref, params);
      a_desired_economical = a_desired_normal;    

      // cal dec_safe
      double obs_factor = obs_time / 3.0;
      obs_factor = pnc::Clamp(obs_factor, 0.0, 1.0);
      double v_approach_positive = std::max(v - v_obs, 0.0); // 10 - 5 = 5
      double s_max_approach = std::max(s - safe_distance, 1.0); // 20 - 40 = -20
      double dec_safe = 0.0;
      if (a_obs <= -0.2 || target_obstacle_acceleration_ <= -0.2 || v > v_obs || FLAGS_is_l4_licence_test) {
        // 匀速模型
        s_max_approach = std::max(s - (safe_distance * 2), 0.5); // 20 - 40 = -20
        dec_safe = v_approach_positive * v_approach_positive / (-2 * s_max_approach);
      } else {
        s_max_approach = std::max(s - safe_distance, 0.5);
        dec_safe = v_approach_positive * v_approach_positive / (-2 * s_max_approach);
      }
      if (params.leading_vehicle && !params.leading_vehicle->is_lead_vehicle() &&
          (params.leading_vehicle->maneuver_type() == ManeuverType::LEFT_CHANGE ||
          params.leading_vehicle->maneuver_type() == ManeuverType::RIGHT_CHANGE)) {
        dec_safe = 0.0;
      }
      // if (i % kDebugStep == 0 && i <= kDebugAllStep) {
      //   ADEBUG << "v, v_obs, s, safe_distance + v * thw: " 
      //             << v << ", " << v_obs << ", " << s << ", " << safe_distance + v * thw;
      //   ADEBUG << "dec_safe: " << dec_safe;
      // }

      // pull over
      double dec_pull_over = 5.0;
      // const double min_v_pull_over = 18.0 / 3.6;
      if (internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::EMERGENCY_PULL_OVER) {
        dec_pull_over = gain_velocity * (target_speed - v);
        dec_pull_over = std::max(dec_pull_over, -1.0);
      }

      // emergency stop
      double dec_stop = 5.0;
      if (internal_->planning_status().scenario_status().scenario_type() ==
          pnc::ScenarioType::EMERGENCY_STOP) {
        if (has_stop_obstacle_ && stop_obstacle_ != nullptr) {
          const auto& st_boundary = stop_obstacle_->st_boundary();
          if (!st_boundary.IsEmpty() &&
              st_boundary.boundary_type() == STBoundary::BoundaryType::STOP) {
            SLBoundary stop_sl_boundary;
            if (reference_line_info_->reference_line().GetSLBoundary(
                    stop_obstacle_->bounding_box(), &stop_sl_boundary)) {
              double stop_distance = std::fmax(
                  stop_sl_boundary.start_s() - ego_end_s - s_current, 0.5);
              double v_approach = std::fmax(v, 0.0);
              // Compute safe deceleration: v^2 = 2 * |a| * s => a = -v^2 / (2*s)
              double dec_stop_calc = -(v_approach * v_approach) / (2.0 * stop_distance);
              dec_stop = std::fmin(dec_stop, dec_stop_calc);
              ADEBUG << "EMERGENCY_STOP: stop_obs_id=" << stop_obstacle_->id()
                     << ", stop_distance=" << stop_distance
                     << ", v=" << v << ", dec_stop=" << dec_stop_calc;
            }
          }
        }
      }

      // 取减速意愿比较弱的
      if (s_obs > s_desired) {
        // a_desired
        if (a_desired_normal >= 0) {
          a_desired = std::max(a_desired_economical, 0.0);
        } else {
          a_desired = a_desired_normal;
        }
        // a_cruise
        if (a_cruise < 0 && a_cruise > -0.25) {
          a_cruise = -0.01; // 小减速度直接按不响应下发即可
        } 
        // allow_cruising_without_deceleration_
        if (a_cruise <= -0.25) {
          allow_cruising_without_deceleration_ = false;
        } else if (a_cruise >= -0.05) {
          allow_cruising_without_deceleration_ = true;
        }
      } else {
        if (a_desired_economical >= 0) {
          a_desired = std::max(a_desired_normal, 0.0);
        } else {
          a_desired = a_desired_economical;
        }
      }

      // 选择巡航或者跟随障碍物
      a_desired = std::min(a_desired, a_cruise);

      // safe check
      if (dec_safe <= -2.0) {
        a_desired = std::fmin(a_desired, dec_safe);
      }

      // Turn-yield-straight: crossing obstacle safety constraint
      // Follows dec_safe pattern: use safe_distance buffer and -0.5 threshold
      if (crossing_obs != nullptr && crossing_s < 60.0) {
        pnc::PathPoint proj_pt =
            reference_line_info_->reference_line().GetReferencePoint(
                crossing_obs->perception_obstacle().position().x(),
                crossing_obs->perception_obstacle().position().y());
        double crossing_v_s =
            crossing_obs->perception_obstacle().velocity().x() *
                std::cos(proj_pt.theta()) +
            crossing_obs->perception_obstacle().velocity().y() *
                std::sin(proj_pt.theta());

        double crossing_s_gap = std::fmax(crossing_s - s_current, 0.5);
        double crossing_v_approach = std::fmax(v - crossing_v_s, 0.0);
        double crossing_s_available =
            std::fmax(crossing_s_gap - safe_distance, 0.5);
        double dec_crossing = -(crossing_v_approach * crossing_v_approach) /
                              (2.0 * crossing_s_available);
        if (dec_crossing <= 0) {
          a_desired = std::fmin(a_desired, dec_crossing);
        }
        if (i % kDebugStep == 0 && i <= kDebugAllStep) {
          ADEBUG << "turn_yield: crossing_s_gap=" << crossing_s_gap
                 << ", crossing_s_available=" << crossing_s_available
                 << ", dec_crossing=" << dec_crossing;
        }
      }

      // Yield to CROSS obstacles: stop before their ST occupation window (turn yields straight).
      for (const STBoundary* cross_boundary : cross_st_boundaries_) {
        if (t > cross_boundary->max_t()) {
          continue;  // occupation window already cleared
        }
        // Occupation window at the occupation moment (window start if not yet open).
        const double t_query = std::fmin(
            std::fmax(t, cross_boundary->min_t()), cross_boundary->max_t());
        double lower_s = 0.0;
        double upper_s = 0.0;
        if (!cross_boundary->GetBoundarySRange(t_query, lower_s, upper_s)) {
          continue;
        }
        if (s_current > upper_s) {
          continue;  // ego already passed the crossing region
        }
        const double stop_buffer = 0.5;   // stop margin before the window
        const double s_stop = lower_s - stop_buffer;
        bool need_yield = false;
        if (t >= cross_boundary->min_t()) {
          need_yield = true;  // window occupied now
        } else {
          // Lookahead: brake now if ego would enter the stop point when the window opens.
          const double s_at_window_open =
              s_current + v * (cross_boundary->min_t() - t);
          need_yield = (s_at_window_open > s_stop);
        }
        if (need_yield) {
          const double dist_to_stop = s_stop - s_current;
          double dec_cross = -2.0;
          if (dist_to_stop > kDoubleEpsilon && v > kDoubleEpsilon) {
            dec_cross = -(v * v) / (2.0 * dist_to_stop);
          }
          a_desired = std::fmin(a_desired, dec_cross);
          if (i % kDebugStep == 0 && i <= kDebugAllStep) {
            ADEBUG << "cross_yield: id=" << cross_boundary->id()
                   << ", t=" << t << ", window_t=[" << cross_boundary->min_t()
                   << ", " << cross_boundary->max_t()
                   << "], lower_s=" << lower_s << ", upper_s=" << upper_s
                   << ", s_current=" << s_current << ", dec_cross=" << dec_cross;
          }
        }
      }

      // front-front vehicle safety constraint
      if (has_front_front_vehicle) {
        double ff_s_gap = std::fmax(ff_s_obs - s_current, 0.5);
        double ff_v_approach = std::fmax(v - ff_v_obs, 0.0);
        if (ff_v_approach > kEpsilon) {
          double ff_thw = FLAGS_longitudinal_follow_time_gap;
          double ff_safe_dist = FLAGS_longitudinal_safe_distance;
          
          double ff_safe_distance = ff_safe_dist + std::fmax(0.0, v * ff_thw);
          double ff_s_available = std::fmax(ff_s_gap - ff_safe_distance, 0.5);
          double dec_ff = ff_v_approach * ff_v_approach / (-2.0 * ff_s_available);
          if (dec_ff <= -0.1) {
            a_desired = std::fmin(a_desired, dec_ff);
          }
          if (i % kDebugStep == 0 && i <= kDebugAllStep) {
            ADEBUG << "ff: s_gap=" << ff_s_gap << ", v_app=" << ff_v_approach
                   << ", dec_ff=" << dec_ff;
          }
        }
      }

      // pull over 
      a_desired = std::fmin(a_desired, dec_pull_over);

      // emergency stop
      a_desired = std::fmin(a_desired, dec_stop);

      // 加速度限值
      a_desired = std::fmin(a_desired, params.max_acceleration);

      // // 防止二次起步
      // if (v_obs < 0.1 && s_obs < (safe_distance + 0.0)) {
      //   a_desired = std::min(a_desired, -0.1);
      // }

      if (i % kDebugStep == 0 && i <= kDebugAllStep) {
        ADEBUG << "a_desired_normal= " << a_desired_normal
               << ", a_desired_economical=" << a_desired_economical
               << ", a_cruise=" << a_cruise << ", dec_safe=" << dec_safe
               << ", dec_pull_over=" << dec_pull_over
               << ", dec_stop=" << dec_stop
               << ", max_acceleration=" << params.max_acceleration;
        ADEBUG << "a_desired: " << a_desired;
      }

      // 控制时域
      // if (FLAGS_is_l4_licence_test) {
      //   const double kControlHorizon = 10;
      //   if (i > kControlHorizon) {
      //     a_desired = a_pre;
      //   }
      // }
      // if (i > FLAGS_speed_control_horizon) {
      //   a_desired = a_pre;
      // }

    } else {
      a_desired = frame_->planning_start_point().a();
    }

    // emergency synchronous brake
    const double s_emergency_buffer = 10.0;
    double dec_emergency = 0.0;
    if (params.leading_vehicle != nullptr && 
        params.leading_vehicle->is_lead_vehicle() && 
        a_obs < -1 * params.kDeltaDeceleration &&
        s_obs_t0 < s_ref_t0 + s_emergency_buffer) {
      // ADEBUG << "a_desired, a_obs: " << a_desired << ", " << a_obs;
      dec_emergency = std::fmin(a_desired, a_obs);
    }
    if (dec_emergency < -2.5) {
      a_desired = std::fmin(a_desired, dec_emergency);
    }

    // acceleration limit  
    a_desired = pnc::Clamp(a_desired, 
                            params.max_deceleration,
                            pnc::TruckStateProvider::GetMaxAcceleration());

    // jerk limit, except for emergency braking
    if (params.leading_vehicle && !params.leading_vehicle->is_lead_vehicle()) {
      if (params.leading_vehicle->maneuver_type() ==
              ManeuverType::LEFT_CHANGE ||
          params.leading_vehicle->maneuver_type() ==
              ManeuverType::RIGHT_CHANGE) {
        if (v > v_obs) {
          const double kCutInJerk = soft_jerk;  // 2.0
          a_desired = pnc::Clamp(a_desired, a_pre - kCutInJerk * params.unit_t,
                                 a_pre * kCutInJerk * params.unit_t);
        } else {
          const double kCutInJerk = 0.5 * soft_jerk;  // 2.0
          a_desired = pnc::Clamp(a_desired, a_pre - kCutInJerk * params.unit_t,
                                 a_pre * kCutInJerk * params.unit_t);
        }
      } else if (a_obs > -1 * params.kDeltaDeceleration &&
                 a_desired > -1 * params.kDeltaDeceleration) {
        a_desired = pnc::Clamp(a_desired, a_pre - soft_jerk * params.unit_t,
                               a_pre + soft_jerk * params.unit_t);
      } else {
        const double kEmergencyJerk = 10.0;
        a_desired =
            pnc::Clamp(a_desired, a_pre - kEmergencyJerk * params.unit_t,
                       a_pre + 0.5 * kEmergencyJerk * params.unit_t);
      }
    }
    if (i % kDebugStep == 0 && i <= kDebugAllStep) {
      ADEBUG << "dec_emergency= " << dec_emergency << ", a_pre=" << a_pre;
      ADEBUG << "a_desired: " << a_desired;
    }

    // update vector
    s_vec.push_back(s_current);
    v_vec.push_back(v);
    a_vec.push_back(a_desired);
    a_pre = a_desired;

    // update next state
    Eigen::VectorXd acc_command = (Eigen::VectorXd(1) << a_desired).finished();
    longitudinal_dynamics_model_->do_step(acc_command, params.unit_t);
    Eigen::VectorXd states = longitudinal_dynamics_model_->get_states();
    double s_state = states(0);
    double v_state = states(1);

    double s_delta_state = s_state - pre_s_state;
    s_delta_state = std::fmax(s_delta_state, 0.0);
    s_current = std::fmax(pre_s_state + s_delta_state, 0.0);
    pre_s_state = s_current;

    // v_state = std::fmin(v_state, v_ref_prefered);
    v = std::fmax(v_state, 0.0);

    // s_current += std::fmax(v * params.unit_t + 0.5 * a_desired * params.unit_t * params.unit_t, 0.0);
    // v += a_desired * params.unit_t;
    // v = std::fmax(v, 0.0);

    if (!is_oncoming_vehicle) {
      s_obs += std::fmax(v_obs * params.unit_t + 0.5 * a_obs * params.unit_t * params.unit_t, 0.0);
    } else {
      s_obs += std::fmin(v_obs * params.unit_t + 0.5 * a_obs * params.unit_t * params.unit_t, 0.0);
    }
    
    v_obs += a_obs * params.unit_t;

    if (!is_oncoming_vehicle) {
      v_obs = std::fmax(v_obs, 0.0);
    } else {
      v_obs = std::fmin(v_obs, 0.0);
    }

    // update front-front vehicle prediction
    if (has_front_front_vehicle) {
      ff_s_obs += std::fmax(ff_v_obs * params.unit_t +
                            0.5 * ff_a_obs * params.unit_t * params.unit_t, 0.0);
      ff_v_obs += ff_a_obs * params.unit_t;
      ff_v_obs = std::fmax(ff_v_obs, 0.0);
    }

    // if the obstacle disappears
    if (leading_vehicle_st_boundary != nullptr &&
        !leading_vehicle_st_boundary->is_leading_vehicle() &&
        t > leading_vehicle_st_boundary->max_t() &&
        params.leading_vehicle != nullptr) {
      bool is_obstacle_dissappears = false;
      if (FLAGS_use_utm_coordinate) {
        auto localize_pose = pnc::TruckStateProvider::localize_pose();
        double heading_diff =
            params.leading_vehicle->perception_obstacle().heading() -
            localize_pose.heading;
        if (std::fabs(heading_diff) > M_PI / 6) {
          is_obstacle_dissappears = true;
        }
      } else {
        if (std::fabs(params.leading_vehicle->perception_obstacle().heading()) >
            M_PI / 6) {
          ADEBUG << "obs heading: "
                 << params.leading_vehicle->perception_obstacle().heading() *
                        180 / M_PI;
          is_obstacle_dissappears = true;
        }
      }

      if (is_obstacle_dissappears && crossing_obs == nullptr) {
        s_obs = 300.0;
        v_obs = reference_line_info_->cruise_speed();
        a_obs = 0.0;
        obs_id = "";
        leading_vehicle_st_boundary = nullptr;
        ADEBUG << t
               << "s, target obstacle is changed to virtual leading vehicle";
      }

    }

    if (has_stop_obstacle_ && stop_s_obs < s_obs) {
      s_obs = stop_s_obs;
      v_obs = stop_v_obs;
      a_obs = stop_a_obs;
    }

    if (i % kDebugStep == 0 && i <= kDebugAllStep) {
      ADEBUG << "t, s, v, a: " << (i + 1) * 0.1 << ", " << s_current << ", " << v
             << ", " << a_desired;
      ADEBUG << "t, s_obs, v_obs, a_obs: " << (i + 1) * 0.1 << ", " << s_obs << ", "
             << v_obs << ", " << a_obs;
    }
  }

  // update speed data
  std::vector<pnc::SpeedPoint> speed_profile;
  for (int i = 0; i <= params.dimension_t; i++) {
    pnc::SpeedPoint speed_point;
    speed_point.set_t(i * params.unit_t);
    if (i == 0) {
      speed_point.set_s(s_vec[i]);
      speed_point.set_v(v_vec[i]);
      double initial_a = (v_vec[i] <= 0.0) ? 0.0 : a_vec[i]; 
      speed_point.set_a(initial_a);
    } else {
      double v_theoretical = v_vec[i - 1] + a_vec[i] * params.unit_t;
      double v = std::fmax(v_theoretical, 0.0);
      
      double a = a_vec[i];
      double delta_s = 0.0;
      if (v <= 1e-3) { 
        a = 0.0;
        delta_s = 0.0;
      } else {
        delta_s = v_vec[i - 1] * params.unit_t + 0.5 * a_vec[i] * params.unit_t * params.unit_t;
        delta_s = std::fmax(delta_s, 0.0);
      }
      double s = s_vec[i - 1] + delta_s;

      speed_point.set_s(s);
      speed_point.set_v(v);
      speed_point.set_a(a);
    }

    speed_point.set_da(0.0);
    speed_profile.push_back(speed_point);
  }

  // return
  *speed_data = SpeedData(speed_profile);

  // for (size_t i = 0; i < speed_profile.size(); ++i) {
  //   ADEBUG << "t, s, v, a: " 
  //           << speed_profile[i].t() << ", " 
  //           << speed_profile[i].s() << ", " 
  //           << speed_profile[i].v() << ", "
  //           << speed_profile[i].a() << ", ";
  // }
  is_simulation_completed_ = true;
  ADEBUG << "On lane forward simulation successful";
  return true;
}

const Obstacle* SpeedDecider::FindCrossingObstacleInTurn() {
  // Condition 1: must be in PLATOON mode
  if (internal_->planning_status().platooning_status().pattern_type()
      != PatternType::PLATOON) {
    AINFO << "[TurnYield] SKIP: not PLATOON mode";
    return nullptr;
  }
  // Condition 2: lead vehicle must be valid
  if (!LeadVehicle::Instance()->is_valided()) {
    AINFO << "[TurnYield] SKIP: lead vehicle not valid";
    return nullptr;
  }
  // Condition 3: heading difference between leader and ego > 20 deg (turning)
  double heading_diff = std::fabs(pnc::NormalizeAngle(
      LeadVehicle::Instance()->current_path_point().theta()
      - frame_->planning_start_point().path_point().theta()));
  AINFO << "[TurnYield] heading_diff=" << heading_diff * 180.0 / M_PI << " deg";
  if (heading_diff < 20.0 / 180.0 * M_PI) {
    AINFO << "[TurnYield] SKIP: heading_diff < 20 deg, not turning";
    return nullptr;
  }

  // Condition 4: find a dynamic crossing obstacle
  PathDecision* path_decision = reference_line_info_->path_decision();
  double ego_end_s = reference_line_info_->tractor_sl_boundary().end_s();
  int obs_count = 0;
  for (const auto* obs : path_decision->obstacles().Items()) {
    obs_count++;
    if (obs->is_occ()) {
      AINFO << "[TurnYield] obs " << obs->id() << " skipped: is_occ";
      continue;
    }
    if (obs->speed() < 1.0) {
      AINFO << "[TurnYield] obs " << obs->id() << " skipped: v=" << obs->speed() << " < 1.0";
      continue;
    }

    // Condition 4: check if this obstacle qualifies as crossing
    // Compute heading angle for both primary and fallback checks
    double obs_heading = obs->perception_obstacle().heading();
    double ego_heading = frame_->planning_start_point().path_point().theta();
    double angle_diff = std::fabs(pnc::NormalizeAngle(obs_heading - ego_heading));

    const auto* mutable_obs = path_decision->Find(obs->id());
    if (mutable_obs == nullptr) {
      AINFO << "[TurnYield] obs " << obs->id()
            << " skipped: not found in path_decision";
      continue;
    }
    const auto& st_boundary = mutable_obs->st_boundary();
    bool st_valid = !st_boundary.IsEmpty();

    bool is_crossing_candidate = false;
    if (st_valid) {
      // ST boundary non-empty = predicted trajectory overlaps ego path; no FOLLOW/STOP decision required here.
      is_crossing_candidate = true;
    } else if (!st_valid && obs->id() == prev_crossing_obs_id_) {
      // Fallback: ST boundary empty but was crossing last frame; keep if angle still valid within 1s.
      double elapsed = pnc::Time::NowInSeconds() - crossing_obs_first_detect_time_;
      bool angle_valid = (angle_diff > 20.0 / 180.0 * M_PI &&
                          angle_diff < 170.0 / 180.0 * M_PI);
      if (elapsed <= 1.0 && angle_valid) {
        // Reset timer: each successful memory keep refreshes the 1s window
        crossing_obs_first_detect_time_ = pnc::Time::NowInSeconds();
        AINFO << "[TurnYield] obs " << obs->id()
              << " ST boundary empty but kept as crossing (memory reset, angle_diff="
              << angle_diff * 180.0 / M_PI << " deg)";
        is_crossing_candidate = true;
      } else if (elapsed > 1.0) {
        AINFO << "[TurnYield] obs " << obs->id()
              << " crossing memory expired (elapsed=" << elapsed << "s)";
        continue;
      } else {
        AINFO << "[TurnYield] obs " << obs->id()
              << " memory fallback rejected: angle_diff="
              << angle_diff * 180.0 / M_PI << " deg out of (20, 170)";
        continue;
      }
    } else {
      AINFO << "[TurnYield] obs " << obs->id()
            << " skipped: ST boundary is empty";
      continue;
    }

    // Condition 5: obstacle within 60m ahead; when ST valid use boundary min_s (future crossing distance).
    SLBoundary obs_sl;
    if (!reference_line_info_->reference_line().GetSLBoundary(
            obs->bounding_box(), &obs_sl)) {
      AINFO << "[TurnYield] obs " << obs->id() << " skipped: GetSLBoundary failed";
      continue;
    }
    double forward_dist = st_valid ? st_boundary.min_s()
                                   : obs_sl.start_s() - ego_end_s;
    if (forward_dist < -1.0 || forward_dist > 60.0) {
      AINFO << "[TurnYield] obs " << obs->id() << " skipped: forward_dist="
            << forward_dist << " out of [0, 60]";
      continue;
    }

    // Condition 5b: lateral distance must be within reasonable range
    double lateral_dist = std::min(std::fabs(obs_sl.start_l()),
                                   std::fabs(obs_sl.end_l()));
    if (lateral_dist > 10.0) {
      AINFO << "[TurnYield] obs " << obs->id() << " skipped: lateral_dist="
            << lateral_dist << " > 10.0";
      continue;
    }

    // Condition 6: crossing point must be between ego and lead vehicle
    SLBoundary leader_sl;
    bool has_leader_sl = false;
    if (LeadVehicle::Instance()->is_trailer_valided()) {
      has_leader_sl = reference_line_info_->reference_line().GetSLBoundary(
          LeadVehicle::Instance()->trailer_obstacle_ptr()->bounding_box(),
          &leader_sl);
    }
    if (!has_leader_sl && LeadVehicle::Instance()->is_valided()) {
      has_leader_sl = reference_line_info_->reference_line().GetSLBoundary(
          LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
          &leader_sl);
    }
    if (has_leader_sl) {
      double leader_rear_s = leader_sl.end_s();
      if (obs_sl.start_s() > leader_rear_s) {
        AINFO << "[TurnYield] obs " << obs->id()
              << " skipped: obs_s=" << obs_sl.start_s()
              << " beyond leader_rear_s=" << leader_rear_s
              << ", not between ego and leader";
        continue;
      }
    } else {
      AINFO << "[TurnYield] obs " << obs->id()
            << " skipped: cannot get leader SL boundary for collision check";
      continue;
    }

    // Update crossing obstacle memory
    if (obs->id() != prev_crossing_obs_id_) {
      prev_crossing_obs_id_ = obs->id();
      crossing_obs_first_detect_time_ = pnc::Time::NowInSeconds();
    }

    AINFO << "[TurnYield] FOUND crossing obstacle: id=" << obs->id()
          << ", v=" << obs->speed() << ", s=" << forward_dist
          << ", angle_diff=" << angle_diff * 180.0 / M_PI
          << ", st_empty=" << !st_valid
          << ", x=" << obs->perception_obstacle().position().x()
          << ", y=" << obs->perception_obstacle().position().y()
          << ", heading=" << obs->perception_obstacle().heading();
    return obs;
  }
  AINFO << "[TurnYield] No crossing obstacle found among " << obs_count << " obstacles";
  return nullptr;
}

void SpeedDecider::DrawDebugInfo() {
  pnc::Debug* debug_info = internal_->mutable_debug_info();
  // debug_info->clear_charts();
  pnc::Chart* chart_1 = debug_info->add_charts();
  // draw st_boundaries and speed_data s;
  chart_1->set_title("s-t");
  chart_1->mutable_options()->mutable_x()->set_min(0);
  chart_1->mutable_options()->mutable_x()->set_max(9);
  chart_1->mutable_options()->mutable_x()->set_label_string("t(s)");
  const auto& st_graph_data = reference_line_info_->st_graph_data();

  chart_1->mutable_options()->mutable_y()->set_min(-5);
  chart_1->mutable_options()->mutable_y()->set_max(st_graph_data.path_length() *
                                                   1.1);
  chart_1->mutable_options()->mutable_y()->set_label_string("s(m)");
  const auto& st_boundaries = st_graph_data.st_boundaries();

  for (const auto* st_boundary : st_boundaries) {
    pnc::Polygon* polygon = chart_1->add_polygon();
    polygon->set_label("st " + st_boundary->id());
    if (st_boundary->is_leading_vehicle()) {
      (*polygon->mutable_properties())["color"] = "g";
    } else {
      (*polygon->mutable_properties())["color"] = "b";
    }
    const std::vector<STPoint>& lower_points = st_boundary->lower_points();
    const std::vector<STPoint>& upper_points = st_boundary->upper_points();
    auto prev_s = 0.0;
    for (auto it = lower_points.begin(); it != lower_points.end(); ++it) {
      pnc::Point2D* point2d = polygon->add_point();

      double a_obs = 0.0;
      if (!st_boundary->is_leading_vehicle() && 
          target_obstacle_ && 
          st_boundary->id() == target_obstacle_->id()) {
        a_obs = target_obstacle_acceleration_;
      }
      if (target_obstacle_ && 
          target_obstacle_->is_lead_vehicle() && 
          LeadVehicle::Instance()->is_acc_invalid()) {
        a_obs = target_obstacle_acceleration_;
      }

      double s = it->s() + 0.5 * a_obs * it->t() * it->t();
      if (it == lower_points.begin()) {
        prev_s = lower_points.begin()->s();
      }
      s = std::max(s, prev_s);
      prev_s = s;

      point2d->set_x(it->t());
      point2d->set_y(s);
    }
    std::vector<pnc::Point2D> point2d_vec;
    for (auto it = upper_points.begin(); it != upper_points.end(); ++it) {
      pnc::Point2D point2d;
      double a_obs = 0.0;
      if (!st_boundary->is_leading_vehicle() && 
          target_obstacle_ && 
          st_boundary->id() == target_obstacle_->id()) {
        a_obs = target_obstacle_acceleration_;
      }
      if (target_obstacle_ && 
          target_obstacle_->is_lead_vehicle() && 
          LeadVehicle::Instance()->is_acc_invalid()) {
        a_obs = target_obstacle_acceleration_;
      }

      double s = it->s() + 0.5 * a_obs * it->t() * it->t();
      if (it == upper_points.begin()) {
        prev_s = upper_points.begin()->s();
      }
      s = std::max(s, prev_s);
      prev_s = s;

      point2d.set_x(it->t());
      point2d.set_y(s);

      point2d_vec.push_back(point2d);
    }

    for (auto it = point2d_vec.rbegin(); it != point2d_vec.rend(); ++it) {
      pnc::Point2D* point2d = polygon->add_point();
      pnc::Point2D point = *it;
      point2d->set_x(point.x());
      point2d->set_y(point.y());
    }
  }
  pnc::Line* s_line = chart_1->add_line();
  s_line->set_label("DP");
  for (const auto& speed_point : reference_line_info_->speed_data()) {
    pnc::Point2D* point2d = s_line->add_point();
    point2d->set_x(speed_point.t());
    point2d->set_y(speed_point.s());
  }

  // DP-init: speed profile right after DP search, for comparing with the final profile.
  if (!dp_init_speed_data_.empty()) {
    pnc::Line* dp_init_line = chart_1->add_line();
    dp_init_line->set_label("DP-init");
    (*dp_init_line->mutable_properties())["color"] = "r";
    (*dp_init_line->mutable_properties())["linestyle"] = "dashed";
    for (const auto& speed_point : dp_init_speed_data_) {
      pnc::Point2D* point2d = dp_init_line->add_point();
      point2d->set_x(speed_point.t());
      point2d->set_y(speed_point.s());
    }
  }

  pnc::Line* planed_path_length = chart_1->add_line();
  planed_path_length->set_label("path_length");
  (*planed_path_length->mutable_properties())["color"] = "g";
  (*planed_path_length->mutable_properties())["linestyle"] = "dashed";
  for (const auto& speed_point : reference_line_info_->speed_data()) {
    pnc::Point2D* point2d = planed_path_length->add_point();
    point2d->set_x(speed_point.t());
    point2d->set_y(st_graph_data.path_length());
  }

  // //draw speed data velocity
  pnc::Chart* chart_2 = debug_info->add_charts();
  chart_2->set_title("v-t");
  chart_2->mutable_options()->mutable_x()->set_min(0);
  chart_2->mutable_options()->mutable_x()->set_max(9);
  chart_2->mutable_options()->mutable_x()->set_label_string("t(s)");
  chart_2->mutable_options()->mutable_y()->set_label_string("v(m/s)");
  chart_2->mutable_options()->mutable_y()->set_min(-3);
  chart_2->mutable_options()->mutable_y()->set_max(
      std::fmax(frame_->planning_start_point().v() * 1.2, 
                reference_line_info_->cruise_speed() * 1.2));
  if (target_obstacle_ != nullptr && target_obstacle_->is_lead_vehicle()) {
    double speed_limit = target_obstacle_->speed();
    speed_limit = fmax(reference_line_info_->cruise_speed() * 1.2, speed_limit * 1.7);
    chart_2->mutable_options()->mutable_y()->set_max(speed_limit);
  }
  pnc::Line* v_line = chart_2->add_line();
  v_line->set_label("DP");
  for (const auto& speed_point : reference_line_info_->speed_data()) {
    pnc::Point2D* point2d = v_line->add_point();
    point2d->set_x(speed_point.t());
    point2d->set_y(speed_point.v());
  }

  // //draw speed data velocity
  pnc::Chart* chart_3 = debug_info->add_charts();
  chart_3->set_title("a-t");
  chart_3->mutable_options()->mutable_x()->set_min(0);
  chart_3->mutable_options()->mutable_x()->set_max(9);
  chart_3->mutable_options()->mutable_x()->set_label_string("t(s)");
  chart_3->mutable_options()->mutable_y()->set_label_string("a(m/s2)");
  chart_3->mutable_options()->mutable_y()->set_min(
      pnc::TruckStateProvider::GetMaxDeceleration() - 0.1);
  chart_3->mutable_options()->mutable_y()->set_max(
      pnc::TruckStateProvider::GetMaxAcceleration() + 0.1);
  pnc::Line* a_line = chart_3->add_line();
  a_line->set_label("DP");
  for (const auto& speed_point : reference_line_info_->speed_data()) {
    pnc::Point2D* point2d = a_line->add_point();
    point2d->set_x(speed_point.t());
    point2d->set_y(speed_point.a());
  }
}

}  // namespace planning
}  // namespace deepway
