/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "planning/tasks/deciders/speed_decider/speed_decider.h"

#include "object_decision.pb.h"
#include "common/math/polynomial_x_order.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "planning/common/frame/frame.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "planning/tasks/deciders/speed_decider/trajectory1d_generator.h"
#include "pnc_point.pb.h"

namespace {
const double kDenseTimeResolution = 0.1;
}  // namespace
namespace deepway {
namespace planning {

SpeedDecider::SpeedDecider(const pnc::TaskConfig& config,
                           const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  CHECK(config.has_speed_decider_config());
  speed_decider_config_ = config.speed_decider_config();
}

void SpeedDecider::Init(const pnc::TaskConfig& config) { config_ = config; }

void SpeedDecider::Reset() {
  reference_line_info_ = nullptr;
  frame_ = nullptr;
}

bool SpeedDecider::Process(ReferenceLineInfo* const reference_line_info,
                           Frame* const frame) {
  if (reference_line_info == nullptr || frame == nullptr) {
    AERROR << "ptr reference line info is nullptr";
    return false;
  }
  Task::Process(reference_line_info, frame);
  auto final_poly_ptr = std::make_shared<pnc::PolynomialXOrder>();
  const double time_1 =  pnc::Time::NowInSeconds();
  if (!GenerateLonPolynomial(final_poly_ptr)) {
    AERROR << "Generate longitudinal polynomial failed";
    return false;
  }
  const double time_2 =  pnc::Time::NowInSeconds();
  ADEBUG << "The cost time for Generate longitudinal polynomial = " 
         << (time_2 - time_1) *1e3<< " ms";
  if (!MakeObjectsDecision(final_poly_ptr)) {
    AERROR << "Make Objects Decision failed";
    return false;
  };
  if (!UpdateSpeedData(final_poly_ptr)) {
    AERROR << "Update Speed Data failed";
    return false;
  }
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
  Trajectory1dGenerator trajectory1d_generator(
      cruising_speed, speed_decider_config_, truck_config, init_s,
      st_graph_data);
  
  std::vector<std::shared_ptr<pnc::PolynomialXOrder>> lon_trajectory_boundle;
  if (!trajectory1d_generator.GenerateLonTrajectoryBundle(
          &lon_trajectory_boundle)) {
    AINFO << "generate longitudianl trajectory boundle failed";
    return false;
  }
  ADEBUG << "longitudianl trajectory boundle size is: "
         << lon_trajectory_boundle.size();

  if (!trajectory1d_generator.TrajectoryEvaluate(lon_trajectory_boundle,
                                                 final_poly_ptr)) {
    AINFO << "the cost of all longitudianl trajectories is less than zero";
    return false;
  }
  ADEBUG << "final polynomial end state: s = "
         << final_poly_ptr->end_state().first[0]
         << "m ,v= " << final_poly_ptr->end_state().first[1]
         << "m/s ,t = " << final_poly_ptr->end_state().second;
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
        st_boundary.min_t() > speed_decider_config_.total_time()) {
      // st_boundary.set_boundary_type(STBoundary::BoundaryType::IGNORE);
      continue;
    }
    if (st_boundary.boundary_type() == STBoundary::BoundaryType::STOP) {
      continue;
    }
    const SpeedDecider::STLocation& location =
        GetSTLocation(st_boundary, final_poly_ptr);
    switch (location) {
      case SpeedDecider::STLocation::BELOW: {
        ObjectDecisionType follow_decision;
        follow_decision.mutable_follow();
        mutable_obstacle->set_longitudinal_decision(follow_decision);
        break;
      }
      case SpeedDecider::STLocation::ABOVE: {
        ObjectDecisionType overtake_decision;
        overtake_decision.mutable_overtake();
        mutable_obstacle->set_longitudinal_decision(overtake_decision);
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

SpeedDecider::STLocation SpeedDecider::GetSTLocation(
    const STBoundary& st_boundary,
    const std::shared_ptr<pnc::PolynomialXOrder>& final_poly_ptr) {
  if (st_boundary.IsEmpty()) {
    return BELOW;
  }
  double t_0 = st_boundary.bottom_left_point().t();
  double s_lower = st_boundary.bottom_left_point().s();
  double s_upper = st_boundary.upper_left_point().s();
  double traj_s = final_poly_ptr->Eval(0, t_0);
  return (traj_s > s_upper) ? ABOVE : BELOW;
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

  for (double t = speed_decider_config_.dense_time_resolution();
       t <= FLAGS_trajectory_time_length;
       t += speed_decider_config_.dense_time_resolution()) {
    s = final_poly_ptr->Eval(0, t);
    v = final_poly_ptr->Eval(1, t);
    a = final_poly_ptr->Eval(2, t);
    da = final_poly_ptr->Eval(3, t);
    speed_data->AppendSpeedPoint(t, s, v, a, da);
  }
  if (speed_data->size() < 2) {
    return false;
  }
  // ADEBUG << "speed data:" << speed_data->DebugString();
  return true;
};
}  // namespace planning
}  // namespace deepway