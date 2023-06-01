/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "planning/tasks/deciders/speed_decider/trajectory1d_generator.h"

#include <cmath>
#include <utility>

#include "common/truck_config/truck_config_provider.h"
#include "planning/tasks/deciders/speed_decider/kinematics_model.h"


namespace {
  constexpr double kPlanningHorizon = 8.0;
  constexpr double kSampleMinTime = 0.1;
  constexpr size_t kNumVelocitySample = 2;
  constexpr double kMinVelocityResolution = 1.0;
  constexpr double kStopLonDistBuffer = 5.0;
  constexpr double kDoubleEpsilon = 1e-6;
  constexpr double kFollowLonDistBuffer = 5.0;
  constexpr double kOvertakeLonDistBuffer = 5.0;
  constexpr double kDefaultLonBuffer = 10.0;
  constexpr double kMinSResolution = 1.0;
  constexpr double kDenseTimeResolution = 0.1;
  constexpr double kMaxAcceleration = 5.0;
  constexpr double kMaxJerk = 10.0;
  constexpr double kWeightLonVelocity = 1.0;
  constexpr double kWeightLonAcce = 1.0;
  constexpr double kWeightLonJerk = 1.0;
  constexpr double kWeightLonJerkCollision = 1.0;
  constexpr bool kEnableSpeedLimit = true;


} // namespace 

namespace deepway {
namespace planning {

using PolynomialXOrder = pnc::PolynomialXOrder;
using State = std::array<double, 3>; //(s,v,a)
using SampleState = std::pair<State, double>; //((s,v,a),t)


Trajectory1dGenerator::Trajectory1dGenerator(
    const SpeedDeciderConfig& speed_decider_config,
    const pnc::TruckConfig& truck_config,
    const std::array<double, 3>& init_s,
    StGraphData* const ptr_st_graph_data)
    : speed_decider_config_(speed_decider_config),
      truck_config_(truck_config),
      init_s_(init_s), 
      ptr_st_graph_data_(ptr_st_graph_data),
      feasible_region_(init_s){};

bool Trajectory1dGenerator::GenerateLonTrajectoryBoundle(
    double crusing_speed, 
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {
  if(!ptr_st_graph_data_) {
    AERROR << "ptr_st_graph_data is null";
    return false;
  }
  auto st_boundaries = ptr_st_graph_data_->st_boundaries();
  if (!GenerateSpeedProfilesForCruising(
      crusing_speed, ptr_lon_trajectory_bundle)) {
    return false;
  }
  
  if (!st_boundaries.empty()) {
    for (const auto* ptr_st_boundary : st_boundaries) {
      if (ptr_st_boundary->IsEmpty()) {
        continue;
      }
      if (ptr_st_boundary->boundary_type() == STBoundary::BoundaryType::STOP) {
        has_stop_point_ = true;
        stop_point_s_ = ptr_st_boundary->bottom_left_point().s();
        GenerateSpeedProfilesForStopping(
            *ptr_st_boundary, ptr_lon_trajectory_bundle);
        continue;
      }
      GenerateSpeedProfilesForFollow(
          crusing_speed, *ptr_st_boundary, ptr_lon_trajectory_bundle);
      GenerateSpeedProfilesForOvertake(
          crusing_speed, *ptr_st_boundary, ptr_lon_trajectory_bundle);
    }
  }
  return true;
} 

bool Trajectory1dGenerator::GenerateSpeedProfilesForCruising(
    double crusing_speed, 
    std::vector<PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {
  if (crusing_speed < -1e-3) {
    return false;
  }
  static constexpr size_t num_of_t_sample = 9;
  std::array<double, num_of_t_sample> t_samples;
  for (size_t i = 1; i < num_of_t_sample; ++i) {
    auto ratio = static_cast<double>(i) /
                 static_cast<double>(num_of_t_sample -1);
    t_samples[i] = kPlanningHorizon * ratio;
  }
  t_samples[0] = kSampleMinTime;
  std::vector<SampleState> end_sample_states;
  for (size_t j = 0; j < t_samples.size(); ++j) {
    double t = t_samples[j];
    end_sample_states.emplace_back(
        std::pair<State, double>({0.0, init_s_[1], 0.0}, t));
    end_sample_states.emplace_back(
        std::pair<State, double>({0.0, crusing_speed, 0.0}, t));
    double v_upper = std::min(feasible_region_.VUpper(t), crusing_speed);
    double v_lower = std::max(0.0, feasible_region_.VLower(t));
    // ADEBUG << "v_upper: " << v_upper << " v_lower: "<< v_lower;
    size_t num_of_v_sample = 3;
    double v_step = (v_upper - v_lower) / 
                    static_cast<double>(num_of_v_sample);

    v_step = std::max(kMinVelocityResolution, v_step);
    for (double v_tmp = v_upper; v_tmp >= v_lower; v_tmp -= v_step) {
      State end_state = {0.0, v_tmp, 0.0};
      SampleState end_sample_state = std::make_pair(end_state, t);
      end_sample_states.push_back(end_sample_state);
    }
  }
  ADEBUG << "Generate Speed Profiles For Cruising end sample states size: " 
         << end_sample_states.size();
  for (const auto& end_sample_state : end_sample_states) {
    PolynomialXOrder s_poly;
    CalQuarticPolyCurve(init_s_[0], init_s_[1], init_s_[2], 
                        end_sample_state.first[1], end_sample_state.first[2], 
                        end_sample_state.second, &s_poly);
    ptr_lon_trajectory_bundle->push_back(new PolynomialXOrder(s_poly));
  }
  return true;
}

void Trajectory1dGenerator::GenerateSpeedProfilesForStopping(
    const STBoundary& st_boundary,
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {
  static constexpr size_t num_of_t_sample = 9;
  std::array<double, num_of_t_sample> t_samples;
  for (size_t i = 1; i < num_of_t_sample; ++i) {
    auto ratio = static_cast<double>(i) / 
                 static_cast<double>(num_of_t_sample - 1);
    t_samples[i] = kPlanningHorizon * ratio;
  }
  t_samples[0] = 0.1;
  for (const auto& t : t_samples) {
    double end_s = st_boundary.bottom_left_point().s() -  kStopLonDistBuffer;
    State end_state = {end_s, 0.0, 0.0};
    SampleState end_sample_state = std::make_pair(end_state, t);
    pnc::PolynomialXOrder s_poly;
    CalQuinticPolyCurve(init_s_[0], init_s_[1], init_s_[2],
                 end_state[0], end_state[1], end_state[2], t, &s_poly);
    ptr_lon_trajectory_bundle->push_back(new PolynomialXOrder(s_poly));
  }
  return;
}

void Trajectory1dGenerator::GenerateSpeedProfilesForFollow(
    double crusing_speed, 
    const STBoundary& st_boundary, 
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {

  std::vector<STPoint> st_points;
  auto speed_limit = ptr_st_graph_data_->speed_limit();
  if(GetStBoundarySurroundingPoints(  
      st_boundary, -kDoubleEpsilon, kDenseTimeResolution, st_points)) {
    for (const auto& st_point : st_points) {
      double t = st_point.t();
      double v_lower = 0.0; 
      double v_upper = 0.0; 
      st_boundary.GetBoundarySlopes(t, v_lower, v_upper);
      
      double s_upper = st_point.s() - kFollowLonDistBuffer;
      s_upper = std::min(feasible_region_.SUpper(t), s_upper);
      double s_lower = std::max(feasible_region_.SLower(t), s_upper - kDefaultLonBuffer);
      if (s_upper - s_lower < 1e-3) {
        continue;; 
      }
      for(double end_s = s_upper; end_s >= s_lower; end_s -= kMinSResolution) {
        if (kEnableSpeedLimit) {
          crusing_speed = speed_limit.GetSpeedLimitByS(end_s);
        }
        double end_v = std::min((v_lower + v_upper) / 2.0, crusing_speed);
        pnc::PolynomialXOrder s_poly;
        CalQuinticPolyCurve(init_s_[0], init_s_[1], init_s_[2],
            end_s, end_v, 0.0, t, &s_poly);
        ptr_lon_trajectory_bundle->push_back(new PolynomialXOrder(s_poly));
      }
    }
  }
  return;
}

void Trajectory1dGenerator::GenerateSpeedProfilesForOvertake(
    double crusing_speed, 
    const STBoundary& st_boundary, 
    std::vector<pnc::PolynomialXOrder*>* ptr_lon_trajectory_bundle) {                    
  std::vector<STPoint> st_points;
  if(GetStBoundarySurroundingPoints(
      st_boundary, kDoubleEpsilon, kDenseTimeResolution,st_points)) {
    for (const auto& st_point : st_points) {
      double t = st_point.t();
      double v_lower = 0.0; 
      double v_upper = 0.0; 
      st_boundary.GetBoundarySlopes(t, v_lower, v_upper);
      double s_lower = st_point.s() + kOvertakeLonDistBuffer;
      s_lower = std::max(feasible_region_.SLower(t), s_lower);
      double s_upper = std::min(feasible_region_.SUpper(t), s_lower + kDefaultLonBuffer);
      if (s_upper - s_lower < 1e-3) {
        continue;; 
      }
      for(double end_s = s_lower; end_s <= s_upper; end_s += kMinSResolution) {
        if (kEnableSpeedLimit) {
          auto speed_limit = ptr_st_graph_data_->speed_limit();
          crusing_speed = speed_limit.GetSpeedLimitByS(end_s);
        }
        double end_v = std::min((v_lower + v_upper) / 2.0, crusing_speed);
        pnc::PolynomialXOrder s_poly;
        CalQuinticPolyCurve(init_s_[0], init_s_[1], init_s_[2],
            end_s, end_v, 0.0, t, &s_poly);
        ptr_lon_trajectory_bundle->push_back(new PolynomialXOrder(s_poly));
      }
    }
  }
  return;
}


bool Trajectory1dGenerator::GetStBoundarySurroundingPoints(
    const STBoundary& st_boundary, const double s_dist, 
    const double t_min_density, std::vector<STPoint>& st_points) {
  st_points.clear();                                                          
  double t_0 = 0.0, t_1 = 0.0;
  if (s_dist > 1e-6) {
    t_0 = st_boundary.upper_left_point().t();
    t_1 = st_boundary.upper_right_point().t();
  } else {
    t_0 = st_boundary.bottom_left_point().t();
    t_1 = st_boundary.bottom_right_point().t();
  }
  double t_gap = t_1 - t_0;
  if (t_gap < 1e-6) {
    return false;
  }
  for(double t = t_0; t <= t_1; t += t_min_density) {
    double s_lower = 0, s_upper = 0;
    st_boundary.GetBoundarySRange(t, s_lower, s_upper);
    double s = (s_dist < 1e-6) ? s_lower : s_upper;
    STPoint ptt;
    ptt.set_s(s);
    ptt.set_t(t);
    st_points.push_back(std::move(ptt));
  }
  return true;
}

bool Trajectory1dGenerator::TrajectoryEvaluate(
    std::vector<pnc::PolynomialXOrder*>* lon_trajectory_bundle,
    PolynomialXOrder* ptr_final_poly) {

  if (lon_trajectory_bundle->empty()) {
    return false;
  }
  std::vector<double> ref_s_dot = ComputeStopGuideVelocity();

  std::vector<std::pair<double, PolynomialXOrder*>>cost_sample_poly_vec_;
  for (auto it = lon_trajectory_bundle->begin(); 
      it != lon_trajectory_bundle->end(); ++it) {
    double cost_tmp = CalLonTrajCost(*it, ref_s_dot);
    if (cost_tmp < -1e-3) {
      it = lon_trajectory_bundle->erase(it);
      --it;
    } else {
      cost_sample_poly_vec_.push_back(
        std::pair<double, PolynomialXOrder*>(cost_tmp, *it));
    }
  }
  if (!cost_sample_poly_vec_.empty()) {
    std::sort(
        cost_sample_poly_vec_.begin(),
        cost_sample_poly_vec_.end(),
        [](std::pair<double, PolynomialXOrder*> s1,
           std::pair<double, PolynomialXOrder*> s2) {
          return std::get<0>(s1) < std::get<0>(s2);
        });
    ptr_final_poly = cost_sample_poly_vec_.front().second;
  } else {
    return false;
  }
}

double Trajectory1dGenerator::CalLonTrajCost(
    PolynomialXOrder* ptr_s_poly, const std::vector<double>& ref_s_dot) {
  if (!ptr_s_poly) {
    return -1.0;
  }

  double lon_velocity_cost = LonVelocityCost(ptr_s_poly, ref_s_dot);
  if (lon_velocity_cost <1e-3) return -1.0;
  double lon_collision_cost = LonCollisionCost(ptr_s_poly);
  if (lon_collision_cost < 1e-3) return -1.0;
  double lon_acce_cost = LonAcceCost(ptr_s_poly);
  if (lon_acce_cost < 1e-3) return -1.0;
  double lon_jerk_cost = LonJerkCost(ptr_s_poly);
  if (lon_jerk_cost < 1e-3) return -1.0;


  return lon_velocity_cost * kWeightLonVelocity +
         lon_acce_cost * kWeightLonAcce +
         lon_jerk_cost * kWeightLonJerk +
         lon_collision_cost * kWeightLonJerkCollision; 
}

double Trajectory1dGenerator::LonVelocityCost(
    PolynomialXOrder* ptr_s_poly, const std::vector<double>& ref_s_dot) {
  double speed_cost_sqr_sum = 0.0;
  double speed_cost_weight_sum = 0.0;
  double cost = 0.0;
  for (size_t i = 0; i < ref_s_dot.size(); ++i) {
    double t = static_cast<double>(i) * kDenseTimeResolution;
    if(!has_stop_point_) {
      double traj_s = ptr_s_poly->Eval(0, t);
      cost = ptr_st_graph_data_->speed_limit().GetSpeedLimitByS(traj_s) - 
             ptr_s_poly->Eval(1, t);
    } else {
      cost = ref_s_dot[i] - ptr_s_poly->Eval(1, t);
    }
    speed_cost_sqr_sum += t * t * std::fabs(cost);
    speed_cost_weight_sum += t * t;
  }
  return speed_cost_sqr_sum / (speed_cost_weight_sum + kDoubleEpsilon);
  
}

double Trajectory1dGenerator::LonCollisionCost(
    PolynomialXOrder* ptr_s_poly) {
  static constexpr double kLonCollisionCostStd = 0.5;
  double cost_sqr_sum = 0.0;
  double cost_abs_sum = 0.0;
  for (double t = 0.0; t <= kPlanningHorizon; t += kDenseTimeResolution) {
    double s = ptr_s_poly->Eval(0, t);
    if (s > feasible_region_.SUpper(t) || s < feasible_region_.SLower(t)) {
      return -1.0;
    }
    double sigma = kLonCollisionCostStd;
    for (const auto& prt_st_boundary :ptr_st_graph_data_->st_boundaries()) {
      STBoundary st_boundary = *prt_st_boundary;
      double obs_s_lower = 0.0;
      double obs_s_upper = 0.0;
      double dist = 0.0;
      st_boundary.GetBoundarySRange(t, obs_s_lower, obs_s_upper);
      if (s < obs_s_lower - kFollowLonDistBuffer){
        dist = obs_s_lower - kFollowLonDistBuffer - s;
      } else if (s > obs_s_upper + kOvertakeLonDistBuffer){
        dist = s - obs_s_upper - kOvertakeLonDistBuffer;
      } else {
        return -1.0;
      }
      double cost = std::exp(-dist *dist / (2.0 * sigma *sigma));
      cost_sqr_sum += cost *cost;
      cost_abs_sum += std::fabs(cost);
      return cost_sqr_sum /(cost_abs_sum + kDoubleEpsilon);
    }
  }
  
}

double Trajectory1dGenerator::LonAcceCost(
    PolynomialXOrder* ptr_s_poly) {
  double cost_sqr_sum = 0.0;
  double cost_abs_sum = 0.0;

  for (double t = 0.0; t <= kPlanningHorizon; t += kDenseTimeResolution) {
    double acc = ptr_s_poly->Eval(2, t);
    if (std::fabs(acc) > kMaxAcceleration) {
      return -1.0;
    }
    double cost = acc / kMaxAcceleration;
    cost_sqr_sum += cost * cost;
    cost_abs_sum += std::fabs(cost);
    return cost_sqr_sum / (cost_abs_sum + kDoubleEpsilon);
  }
  
}

double Trajectory1dGenerator::LonJerkCost(
    PolynomialXOrder* ptr_s_poly) {
  double cost_sqr_sum = 0.0;
  double cost_abs_sum = 0.0;
  
  for (double t = 0.0; t < kPlanningHorizon; t += kDenseTimeResolution) {
    double jerk = ptr_s_poly->Eval(3, t);
    if (std::fabs(jerk) > kMaxJerk) {
      return -1.0;
    }
    double cost = jerk / kMaxJerk;
    cost_sqr_sum += cost * cost;
    cost_abs_sum += std::fabs(cost);
    return cost_sqr_sum / (cost_abs_sum + kDoubleEpsilon); 
  }
}


std::vector<double> Trajectory1dGenerator::ComputeStopGuideVelocity() {
  std::vector<double> ref_s_dot;
  if (!has_stop_point_) {
    return ref_s_dot;
  }
  double d_comfortable = -2.0;
  double dist = -init_s_[1] * init_s_[1] / (2 * d_comfortable + kDoubleEpsilon);
  ConstantAccelerationModelT motion;
  if (dist < stop_point_s_ - kStopLonDistBuffer) {
    motion.Init(0.0, init_s_[1], -d_comfortable);
  } else {
    double safe_dist = std::min(0.0, stop_point_s_ - kStopLonDistBuffer);
    double d_cmd  = -init_s_[1] * init_s_[1] / (2 * safe_dist + kDoubleEpsilon);
    motion.Init(0.0, init_s_[1], d_cmd);
  } 
  for (double t = 0.0; t <= kPlanningHorizon; t += kDenseTimeResolution) {
    ref_s_dot.push_back(motion.EvaluateVelocity(t));
  }

  return ref_s_dot;
};

void Trajectory1dGenerator::CalQuinticPolyCurve(
    double x_0, double dx_0, double ddx_0, double x_1, 
    double dx_1, double ddx_1, double t, 
    pnc::PolynomialXOrder* const s_poly) {

  double t_2 = t * t;
  double t_3 = t_2 * t;
  double t_4 = t_2 * t_2;
  double t_5 = t_3 * t_2;
  double rf = x_0;
  double re = dx_0;
  double rd = ddx_0 * 0.5;
  double rc = (20 * (x_1 - x_0) - (8 * dx_1 + 12 * dx_0) * t + (ddx_1 - 3 * ddx_0) * t_2) / 2.0 / t_3;
  double rb = (30 * (x_0 - x_1) + (14  * dx_1 + 16 * dx_0) * t + (3 * ddx_0 - 2 * ddx_1) * t_2) / 2.0 / t_4;
  double ra = (12 * (x_1 - x_0) - 6 * (dx_1 + dx_0) * t + (ddx_1 - ddx_0) * t_2) / 2.0/ t_5;
  s_poly->Init({ra, rb, rc, rd, re, rf});
  s_poly->set_start_state({x_0, dx_0, ddx_0});
  s_poly->set_end_state({x_1, dx_1, ddx_1});
};

void Trajectory1dGenerator::CalQuarticPolyCurve(
    double x_0, double dx_0, double ddx_0, double dx_1,
    double ddx_1, double t, 
    pnc::PolynomialXOrder* s_poly) {

  double t_2 = t * t;
  double t_3 = t_2 * t;
  double re = x_0;
  double rd = dx_0;
  double rc = ddx_0;
  double rb = (3 * (dx_1 - dx_0) - 4 * rc * t -ddx_1 * t) / 3.0 / t_2;
  double ra = (dx_0 - dx_1 + rc * t + 0.5 * ddx_1 * t) / 2.0 / t_3;
  s_poly->Init({ra, rb, rc, rd, re}); 
  s_poly->set_start_state({x_0, dx_0, ddx_0});
  s_poly->set_end_state({0.0, dx_1, ddx_1});
};

// void Trajectory1dGenerator::CalQuinticPolyCurve(
//     std::array<double, 3> init_s, std::array<double, 3>end_s,
//     double t, pnc::PolynomialXOrder* s_poly) {
//   return CalQuinticPolyCurve(init_s[0], init_s[1], init_s[2], 
//                              end_s[0], end_s[1], end_s[2], t, s_poly);
// };

// void Trajectory1dGenerator::CalQuarticPolyCurve(
//     std::array<double, 3> init_s, std::array<double, 3>end_s,
//     double t, pnc::PolynomialXOrder* s_poly) {
//   return CalQuarticPolyCurve(init_s[0], init_s[1], init_s[2], 
//                              end_s[1], end_s[2], t, s_poly);
// };

} // namespace planning

} // namespace deepway
