/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "planning/tasks/deciders/speed_decider/speed_decider.h"

#include "common/math/polynomial_x_order.h" 
#include "common/truck_state/truck_state_provider.h"
#include "planning/common/frame/frame.h"
#include "planning/tasks/deciders/speed_decider/trajectory1d_generator.h"
#include "pnc_point.pb.h"

namespace {
  const double kPlanningHorizon = 8.0;
  const double kDenseTimeResolution = 0.1;
} // namespace
namespace deepway {
namespace planning {

SpeedDecider::SpeedDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {
  CHECK(config.has_speed_decider_config());
  speed_decider_config_ = config.speed_decider_config();
}

void SpeedDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void SpeedDecider::Reset() {
  reference_line_info_ = nullptr;
  frame_ = nullptr;
}

bool SpeedDecider::Process(
  ReferenceLineInfo* const reference_line_info, Frame* frame) {
  if (reference_line_info == nullptr || frame == nullptr) {
    AERROR << "ptr reference line info is nullptr";
    return false;
  }
  Reset();
  Task::Process(reference_line_info, frame);

  pnc::PolynomialXOrder* ptr_final_poly;
  if (!GenerateLonPolynomial(ptr_final_poly)) {
    AERROR << "Generate longitudinal polynomial failed";
    return false;
  }
  if(!MakeObjectsDecision(*ptr_final_poly)) {
    return false;
  };

  if (!UpdateSpeedData (*ptr_final_poly)) {
    return false;
  }

  return true;
}


bool SpeedDecider::GenerateLonPolynomial(
  pnc::PolynomialXOrder* const ptr_final_poly) {
  pnc::TrajectoryPoint planning_start_point = frame_->planning_start_point();
  std::array<double, 3>init_s{
      0.0, planning_start_point.v(), planning_start_point.a()};
  auto ptr_st_graph_data = std::make_shared<StGraphData>(
      reference_line_info_->st_graph_data());
  
  double start_s = planning_start_point.path_point().s();
  double speed_limit = 
      reference_line_info_->reference_line().max_speed_limit();
  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  Trajectory1dGenerator trajectory1d_generator(
      speed_decider_config_, truck_config, init_s, ptr_st_graph_data);
  std::vector<pnc::PolynomialXOrder*> lon_trajectory_boundle;
  if (!trajectory1d_generator.GenerateLonTrajectoryBoundle(
      speed_limit, &lon_trajectory_boundle)) {
    AINFO << "generate longitudianl trajectory boundle failed";
    return false;
  }

  if (!trajectory1d_generator.TrajectoryEvaluate(
      &lon_trajectory_boundle, ptr_final_poly)) {
    AINFO << "the cost of all longitudianl trajectories is less than zero";
    return false;
  }  
  return true;
}

bool SpeedDecider::MakeObjectsDecision(pnc::PolynomialXOrder final_poly) {
  if (final_poly.Coef().empty()) {
    return false;
  }
  auto st_graph_data = reference_line_info_->st_graph_data();
  for (const auto& ptr_st_bounary : 
      st_graph_data.st_boundaries()) {
    if (!ptr_st_bounary) continue;
    STBoundary st_boundary = *ptr_st_bounary;
    if (st_boundary.IsEmpty() || st_boundary.max_s() < 0.0 ||
        st_boundary.max_t() < 0.0 || st_boundary.min_t() > kPlanningHorizon) {
      // st_boundary.set_boundary_type(STBoundary::BoundaryType::IGNORE);
      continue;  
    }
    if (st_boundary.boundary_type() == STBoundary::BoundaryType::STOP) {
      continue;
    }
    SpeedDecider::STLocation location = GetSTLocation(st_boundary, final_poly);
    switch (location) {
    case SpeedDecider::STLocation::BELOW:
      st_boundary.set_boundary_type(STBoundary::BoundaryType::FOLLOW);
      break;
    case SpeedDecider::STLocation::ABOVE:
      st_boundary.set_boundary_type(STBoundary::BoundaryType::OVERTAKE);
    case SpeedDecider::STLocation::CROSS:
      st_boundary.set_boundary_type(STBoundary::BoundaryType::FOLLOW);
      break;
    default:
      break;
    }
  }
  return true;

}

SpeedDecider::STLocation SpeedDecider::GetSTLocation(
    const STBoundary& st_boundary, pnc::PolynomialXOrder final_poly) {
  
  if (st_boundary.IsEmpty()) {
    return BELOW;
  }
  double t_0 = st_boundary.bottom_left_point().t();
  double s_lower = st_boundary.bottom_left_point().s();
  double s_upper = st_boundary.upper_left_point().s();
  double traj_s = final_poly.Eval(0, t_0);
  return (traj_s > s_upper) ? ABOVE : BELOW; 
}

bool SpeedDecider::UpdateSpeedData(pnc::PolynomialXOrder final_poly) {
  if (final_poly.Coef().empty()) {
    return false;
  }
  SpeedData* ptr_speed_data = reference_line_info_->mutable_speed_data();
  std::vector<pnc::SpeedPoint> speed_profile;
  
  for (double t = 0; t <= kPlanningHorizon; t += kDenseTimeResolution) {
    pnc::SpeedPoint tmp_speed_point;
    tmp_speed_point.set_t(t);
    tmp_speed_point.set_s(final_poly.Eval(0, t));
    tmp_speed_point.set_v(final_poly.Eval(1, t));
    tmp_speed_point.set_a(final_poly.Eval(2, t));
    tmp_speed_point.set_da(final_poly.Eval(3, t));
    speed_profile.push_back(std::move(tmp_speed_point));
  }
  *ptr_speed_data = SpeedData(speed_profile);
  if (ptr_speed_data->size() < 2) {
    return false;
  }
};
} // namespace planning
} // namespace deepway