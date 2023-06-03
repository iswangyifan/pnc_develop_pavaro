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
  constexpr double kFollowLonDistBuffer = 1.0;
  constexpr double kOvertakeLonDistBuffer = 1.0;
  constexpr double kDefaultLonBuffer = 10.0;
  constexpr double kMinSResolution = 1.0;
  constexpr double kDenseTimeResolution = 0.1;
  constexpr double kMaxDeltaV = 33;
  constexpr double kMaxAcceleration = 5.0;
  constexpr double kMaxJerk = 10.0;
  constexpr double kWeightSampleT = 1.0;
  constexpr double kWeightLonVelocity = 1.0;
  constexpr double kWeightLonAcce = 10;
  constexpr double kWeightLonJerk = 10;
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
    const StGraphData&  st_graph_data)
    : speed_decider_config_(speed_decider_config),
      truck_config_(truck_config),
      init_s_(init_s), 
      st_graph_data_(st_graph_data),
      feasible_region_(init_s){};

bool Trajectory1dGenerator::GenerateLonTrajectoryBoundle(
    double crusing_speed, 
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {

  auto st_boundaries = st_graph_data_.st_boundaries();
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

  for (const auto& end_sample_state : end_sample_states) {
    pnc::PolynomialXOrder* s_poly = new PolynomialXOrder();
    CalQuarticPolyCurve(init_s_[0], init_s_[1], init_s_[2], 
                        end_sample_state.first[1], end_sample_state.first[2], 
                        end_sample_state.second, s_poly);                 
    ptr_lon_trajectory_bundle->push_back(s_poly);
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
    pnc::PolynomialXOrder* s_poly = new PolynomialXOrder();
    CalQuinticPolyCurve(init_s_[0], init_s_[1], init_s_[2],
                 end_state[0], end_state[1], end_state[2], t, s_poly);
    ptr_lon_trajectory_bundle->push_back(s_poly);
  }

  return;
}

void Trajectory1dGenerator::GenerateSpeedProfilesForFollow(
    double crusing_speed, 
    const STBoundary& st_boundary, 
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {

  std::vector<STPoint> st_points;
  auto speed_limit = st_graph_data_.speed_limit();
  if(GetStBoundarySurroundingPoints(  
      st_boundary, -kDoubleEpsilon, 1.0, st_points)) {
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
        pnc::PolynomialXOrder* s_poly = new PolynomialXOrder();
        CalQuinticPolyCurve(init_s_[0], init_s_[1], init_s_[2],
            end_s, end_v, 0.0, t, s_poly);
        ptr_lon_trajectory_bundle->push_back(s_poly);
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
  auto speed_limit = st_graph_data_.speed_limit();
  if(GetStBoundarySurroundingPoints(
      st_boundary, kDoubleEpsilon, 1.0, st_points)) {
    for (const auto& st_point : st_points) {
      double t = st_point.t();
      double v_lower = 0.0; 
      double v_upper = 0.0; 
      st_boundary.GetBoundarySlopes(t, v_lower, v_upper);
      double s_lower = st_point.s() + kOvertakeLonDistBuffer;
      s_lower = std::max(feasible_region_.SLower(t), s_lower);
      double s_upper = std::min(feasible_region_.SUpper(t), 
                                s_lower + kDefaultLonBuffer);
      if (s_upper - s_lower < 1e-3) {
        continue;; 
      }
      for(double end_s = s_lower; end_s <= s_upper; end_s += kMinSResolution) {
        if (kEnableSpeedLimit) {

          crusing_speed = speed_limit.GetSpeedLimitByS(end_s);
        }
        double end_v = std::min((v_lower + v_upper) / 2.0, crusing_speed);
        pnc::PolynomialXOrder* s_poly = new PolynomialXOrder();
        CalQuinticPolyCurve(init_s_[0], init_s_[1], init_s_[2],
            end_s, end_v, 0.0, t, s_poly);
        ptr_lon_trajectory_bundle->push_back(s_poly);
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
    double crusing_speed,
    std::vector<pnc::PolynomialXOrder*>* lon_trajectory_bundle,
    PolynomialXOrder* const ptr_final_poly) {

  if (lon_trajectory_bundle->empty()) {
    return false;
  }
  auto ref_s_dot = ComputeGuideVelocity(crusing_speed);
  std::vector<std::pair<double, PolynomialXOrder*>>cost_sample_poly_vec;
  for (auto it = lon_trajectory_bundle->begin(); 
      it != lon_trajectory_bundle->end(); ++it) {
    double cost_tmp = CalLonTrajCost(*it, ref_s_dot);

    ADEBUG << "sample end state: " << (*it)->end_state().first[0]
           << " ," << (*it)->end_state().first[1]
           << " ," << (*it)->end_state().first[2]
           << " . sample end time: " 
           << (*it)->end_state().second << " s."
           << " ,trajectory cost= " << cost_tmp;
    if (cost_tmp < -1e-3) {
      it = lon_trajectory_bundle->erase(it);
      --it;
    } else {
      cost_sample_poly_vec.push_back(
        std::pair<double, PolynomialXOrder*>(cost_tmp, *it));
    }
  }
  ADEBUG << "cost_sample_poly_vec: " << cost_sample_poly_vec.size();
  if (!cost_sample_poly_vec.empty()) {
    std::sort(
        cost_sample_poly_vec.begin(),
        cost_sample_poly_vec.end(),
        [](std::pair<double, PolynomialXOrder*> s1,
           std::pair<double, PolynomialXOrder*> s2) {
          return std::get<0>(s1) < std::get<0>(s2);
        });
    *ptr_final_poly = *cost_sample_poly_vec.front().second;
  } else {
    return false;
  }
}

double Trajectory1dGenerator::CalLonTrajCost(
    PolynomialXOrder* ptr_s_poly, 
    const std::vector<std::pair<double, double>>& ref_s_dot) {
  if (!ptr_s_poly) {
    return -1.0;
  }
  double t_sample = ptr_s_poly->end_state().second;
  double t_sample_cost = 0.0;
  double speed_cost = 0.0;
  double acc_cost = 0.0;
  double jerk_cost = 0.0;
  int  num = 0;
  for (size_t i =0; i < ref_s_dot.size(); ++i) {
    num += 1;
    double t = ref_s_dot[i].first;
    if (t > t_sample) {
      break;
    }
    double delta_v = 0.0;
    double v_tmp = ptr_s_poly->Eval(1, t);
    double a_tmp = ptr_s_poly->Eval(2, t);
    if (std::fabs(a_tmp) > kMaxAcceleration) {
      return -1.0;
    }
    double jerk_tmp = ptr_s_poly->Eval(3, t);
    if (std::fabs(a_tmp) > kMaxJerk) {
      return -1.0;
    }
    if(!has_stop_point_&&kEnableSpeedLimit) {
      double traj_s = ptr_s_poly->Eval(0, t);
      delta_v = st_graph_data_.speed_limit().GetSpeedLimitByS(traj_s) - v_tmp;
    } else {
      delta_v = ref_s_dot[i].second - v_tmp;
    }
    speed_cost += std::fabs(delta_v) /kMaxDeltaV;
    acc_cost += std::fabs(a_tmp) / kMaxAcceleration;
    jerk_cost += std::fabs(jerk_tmp) / kMaxJerk;

  }
  t_sample_cost = (kPlanningHorizon - t_sample) * kWeightSampleT;
  speed_cost = speed_cost / static_cast<double>(num) * kWeightLonVelocity;
  acc_cost = acc_cost / static_cast<double>(num) * kWeightLonAcce;
  jerk_cost = jerk_cost / static_cast<double>(num) * kWeightLonJerk;
  double cost_sum = t_sample_cost + speed_cost + acc_cost + jerk_cost;
  ADEBUG << "cost_sum: " << cost_sum
         << " , t_sample_cost: " << t_sample_cost
         << " , lon_velocity_cost: " << speed_cost
         << " , lon_acce_cost: " << acc_cost
         << " , lon_jerk_cost: " << jerk_cost;
  return cost_sum;
}

double Trajectory1dGenerator::LonCollisionCost(
    PolynomialXOrder* ptr_s_poly) {
  static constexpr double kLonCollisionCostStd = 0.5;
  double cost_sqr_sum = 0.0;
  double cost_abs_sum = 0.0;
  for (double t = 0.1; t <= ptr_s_poly->end_state().second; t += kDenseTimeResolution) {
    double s = ptr_s_poly->Eval(0, t);
    // if (s > feasible_region_.SUpper(t) || s < feasible_region_.SLower(t)) {
    //   return -1.0;
    // }
    double sigma = kLonCollisionCostStd;
    for (const auto& prt_st_boundary :st_graph_data_.st_boundaries()) {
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
        ADEBUG << "has collision with obs, and dist: " << dist;
        return -1.0;
      }
      double cost = std::exp(-dist *dist / (2.0 * sigma *sigma));
      cost_sqr_sum += cost *cost;
      cost_abs_sum += std::fabs(cost);
    }
  }
  return cost_sqr_sum /(cost_abs_sum + kDoubleEpsilon) * kWeightLonJerkCollision;
}


std::vector<std::pair<double, double>> 
Trajectory1dGenerator::ComputeGuideVelocity(double crusing_speed) {
  std::vector<std::pair<double, double>> ref_s_dot;
  ConstantAccelerationModelT motion;
  double start_t = 0.0;
  if (!has_stop_point_) {
    motion.Init(0.0, crusing_speed, 0.0);
    ADEBUG << "motion init, a = " << 0.0;
  } else {
    double d_comfortable = -2.0;
    double dist_comfortable = 
        -init_s_[1] * init_s_[1] / (2 * d_comfortable + kDoubleEpsilon);
    double delta_dist = stop_point_s_ - kStopLonDistBuffer - dist_comfortable;
    if (delta_dist > kDoubleEpsilon) {
      start_t = delta_dist / init_s_[1];
      motion.Init(delta_dist, init_s_[1], d_comfortable);
      ADEBUG << "motion init, a = " << d_comfortable;
    } else {
      double safe_dist = std::fmax(0.0, stop_point_s_ - kStopLonDistBuffer);
      double d_cmd  = -init_s_[1] * init_s_[1] / (2 * safe_dist + kDoubleEpsilon);
      motion.Init(0.0, init_s_[1], d_cmd);
      ADEBUG << "motion init, a = " << d_cmd;
    } 
  }
  for (double t = 0.0; t <= kPlanningHorizon; t += kDenseTimeResolution) {
    if (t < start_t) {
      ref_s_dot.emplace_back(
        std::pair<double, double>(t, init_s_[1]));
    } else {
      ref_s_dot.emplace_back(
          std::pair<double, double>(t, motion.EvaluateVelocity(t)));
    }
  }
  return ref_s_dot;
};

void Trajectory1dGenerator::CalQuinticPolyCurve(
    double start_s, double start_v, double start_a, double end_s,
    double end_v, double end_a, double dt, PolynomialXOrder* result) {
  double t1_2 = dt * dt;
  double t1_3 = dt * t1_2;
  double t1_4 = t1_2 * t1_2;
  double t1_5 = t1_2 * t1_3;

  double rf = start_s;
  double re = start_v;
  double rd = start_a * 0.5;
  double rc = (20 * (end_s - start_s) - (8 * end_v + 12 * start_v) * dt + (end_a - 3 * start_a) * t1_2) / 2.0 / t1_3;
  double rb =
      (30 * (start_s - end_s) + (14 * end_v + 16 * start_v) * dt + (3 * start_a - 2 * end_a) * t1_2) / 2.0 / t1_4;
  double ra = (12 * (end_s - start_s) - 6 * (end_v + start_v) * dt + (end_a - start_a) * t1_2) / 2.0 / t1_5;
  result->Init({rf, re, rd, rc, rb, ra});
  result->set_start_state({start_s, start_v, start_a});
  result->set_end_state(
      std::pair<std::array<double, 3>, double>({end_s, end_v, end_a}, dt));
};

void Trajectory1dGenerator::CalQuarticPolyCurve(
    double start_s, double start_v, double start_a, 
    double end_v, double end_a, double dt, PolynomialXOrder* result) {

  double t1_2 = dt * dt;
  double t1_3 = dt * t1_2;
  double re = start_s;
  double rd = start_v;
  double rc = start_a * 0.5;
  double rb = (3 * (end_v - start_v) - 4 * rc * dt - end_a * dt) / (3 * t1_2);
  double ra = (start_v - end_v + rc * dt + 0.5 * end_a * dt) / (2 * t1_3);
  result->Init({re, rd, rc, rb, ra});
  result->set_start_state({start_s, start_v, start_a});
  result->set_end_state(
      std::pair<std::array<double, 3>, double>({0.0, end_v, end_a}, dt));
};


} // namespace planning

} // namespace deepway
