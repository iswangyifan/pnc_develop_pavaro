/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "planning/tasks/deciders/speed_decider/trajectory1d_generator.h"

#include <cmath>
#include <utility>

#include "common/truck_config/truck_config_provider.h"
#include "planning/tasks/deciders/speed_decider/kinematics_model.h"


namespace {
  // constexpr double kPlanningHorizon = 8.0;
  // constexpr double kSampleMinTime = 0.1;
  // constexpr size_t kNumVelocitySample = 2;
  // constexpr double kMinVelocityResolution = 1.0;
  // constexpr double kStopLonDistBuffer = 5.0;
  constexpr double kDoubleEpsilon = 1e-6;
  // constexpr double kFollowLonDistBuffer = 1.0;
  // constexpr double kOvertakeLonDistBuffer = 1.0;
  // constexpr double kDefaultLonBuffer = 10.0;
  // constexpr double kMinSResolution = 1.0;
  // constexpr double kDenseTimeResolution = 0.1;
  // constexpr double kMaxDeltaV = 33;
  // constexpr double kMaxAcceleration = 5.0;
  // constexpr double kMaxJerk = 10.0;
  // constexpr double kWeightSampleT = 1.0;
  // constexpr double kWeightLonVelocity = 1.0;
  // constexpr double kWeightLonAcce = 10;
  // constexpr double kWeightLonJerk = 10;
  // constexpr double kWeightLonJerkCollision = 1.0;
  // constexpr bool kEnableSpeedLimit = true;
  


} // namespace 

namespace deepway {
namespace planning {

using PolynomialXOrder = pnc::PolynomialXOrder;
using State = std::array<double, 3>; //(s,v,a)
using SampleState = std::pair<State, double>; //((s,v,a),t)
using BoundaryType = STBoundary::BoundaryType;

Trajectory1dGenerator::Trajectory1dGenerator(
    const double cruising_speed, 
    const SpeedDeciderConfig& speed_decider_config,
    const pnc::TruckConfig& truck_config,
    const std::array<double, 3>& init_s,
    const StGraphData&  st_graph_data)
    : speed_decider_config_(speed_decider_config),
      truck_config_(truck_config),
      init_s_(init_s), 
      st_graph_data_(st_graph_data),
      cruising_speed_(cruising_speed),
      feasible_region_(init_s){};

bool Trajectory1dGenerator::GenerateLonTrajectoryBoundle(
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {

  const auto& st_boundaries = st_graph_data_.st_boundaries();
  if (!GenerateSpeedProfilesForCruising(ptr_lon_trajectory_bundle)) {
    return false;
  }
  if (!st_boundaries.empty()) {
    for (const auto* ptr_st_boundary : st_boundaries) {
      if (ptr_st_boundary->IsEmpty()) {
        continue;
      }
      if(ptr_st_boundary->boundary_type() != BoundaryType::UNKNOWN) {
        GenerateSpeedProfilesWithDecision(
            *ptr_st_boundary, ptr_lon_trajectory_bundle);
      } else {
        GenerateSpeedProfilesForFollow(
            *ptr_st_boundary, ptr_lon_trajectory_bundle);
        GenerateSpeedProfilesForOvertake(
            *ptr_st_boundary, ptr_lon_trajectory_bundle);
      }
    }
  }
  return true;
} 

bool Trajectory1dGenerator::GenerateSpeedProfilesForCruising(
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {
  if (cruising_speed_ < -1e-3) {
    return false;
  }
  static constexpr size_t num_of_t_sample = 9;
  std::array<double, num_of_t_sample> t_samples;
  for (size_t i = 1; i < num_of_t_sample; ++i) {
    auto ratio = static_cast<double>(i) /
                 static_cast<double>(num_of_t_sample -1);
    t_samples[i] = speed_decider_config_.total_time() * ratio;
  }
  t_samples[0] = speed_decider_config_.min_sample_time();
  std::vector<SampleState> end_sample_states;
  for (size_t j = 0; j < t_samples.size(); ++j) {
    double t = t_samples[j];
    end_sample_states.emplace_back(
        std::pair<State, double>({0.0, init_s_[1], 0.0}, t));
    end_sample_states.emplace_back(
        std::pair<State, double>({0.0, cruising_speed_, 0.0}, t));
    double v_upper = std::fmin(feasible_region_.VUpper(t), cruising_speed_);
    double v_lower = std::fmax(0.0, feasible_region_.VLower(t));
    static constexpr size_t num_of_v_sample = 5;
    double v_step = (v_upper - v_lower) / 
                    static_cast<double>(num_of_v_sample);

    v_step = std::fmax(speed_decider_config_.min_velocity_resolution(), v_step);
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

void Trajectory1dGenerator::GenerateSpeedProfilesWithDecision(
    const STBoundary& st_boundary, 
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {

  if (st_boundary.boundary_type() == BoundaryType::STOP) {
    has_stop_point_ = true;
    stop_point_s_ = st_boundary.bottom_left_point().s();
    GenerateSpeedProfilesForStopping(
        st_boundary, ptr_lon_trajectory_bundle);
  } else if(st_boundary.boundary_type() == BoundaryType::FOLLOW) {
    GenerateSpeedProfilesForFollow(
        st_boundary, ptr_lon_trajectory_bundle);
  } else if(st_boundary.boundary_type() == BoundaryType::OVERTAKE) {
    GenerateSpeedProfilesForOvertake(
      st_boundary, ptr_lon_trajectory_bundle);
  } else {
    ADEBUG << "error boundary type ";
  }

}

void Trajectory1dGenerator::GenerateSpeedProfilesForStopping(
    const STBoundary& st_boundary,
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {
  static constexpr size_t num_of_t_sample = 9;
  std::array<double, num_of_t_sample> t_samples;
  for (size_t i = 1; i < num_of_t_sample; ++i) {
    auto ratio = static_cast<double>(i) / 
                 static_cast<double>(num_of_t_sample - 1);
    t_samples[i] = speed_decider_config_.total_time() * ratio;
  }
  t_samples[0] = speed_decider_config_.min_sample_time();
  for (const auto& t : t_samples) {
    double end_s = st_boundary.bottom_left_point().s() - 
                   speed_decider_config_.stop_lon_deceision_distance_buffer();
    State end_state = {end_s, 0.0, 0.0};
    SampleState end_sample_state = std::make_pair(end_state, t);
    pnc::PolynomialXOrder* s_poly = new PolynomialXOrder();
    CalQuinticPolyCurve(init_s_[0], init_s_[1], init_s_[2],
                 end_state[0], end_state[1], end_state[2], t, s_poly);
    ptr_lon_trajectory_bundle->emplace_back(s_poly);
  }
  return;
}

void Trajectory1dGenerator::GenerateSpeedProfilesForFollow(
    const STBoundary& st_boundary, 
    std::vector<pnc::PolynomialXOrder*>* const ptr_lon_trajectory_bundle) {

  std::vector<STPoint> st_points;
  const auto& speed_limit = st_graph_data_.speed_limit();
  if(GetStBoundarySurroundingPoints(  
      st_boundary, -kDoubleEpsilon, 1.0, st_points)) {
    double limit_speed = cruising_speed_;
    for (const auto& st_point : st_points) {
      double t = st_point.t();
      double v_lower = 0.0; 
      double v_upper = 0.0; 
      st_boundary.GetBoundarySlopes(t, v_lower, v_upper);
      
      double s_upper = st_point.s() - 
                       speed_decider_config_.follow_lon_deceision_distance_buffer();
      s_upper = std::fmin(feasible_region_.SUpper(t), s_upper);
      double s_lower = s_upper - speed_decider_config_.default_s_sample_buffer();
      s_lower = std::fmax(feasible_region_.SLower(t), s_lower);
      if (s_upper - s_lower < 1e-3) {
        continue;; 
      }
      for (double end_s = s_lower; end_s <= s_upper; 
          end_s += speed_decider_config_.min_s_resolution()) {
        if (speed_decider_config_.enable_speed_limit()) {
          limit_speed = speed_limit.GetSpeedLimitByS(end_s);
        }
        double end_v = std::fmin((v_lower + v_upper) / 2.0, limit_speed);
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
    const STBoundary& st_boundary, 
    std::vector<pnc::PolynomialXOrder*>* ptr_lon_trajectory_bundle) {                    
  std::vector<STPoint> st_points;
  const auto& speed_limit = st_graph_data_.speed_limit();
  if(GetStBoundarySurroundingPoints(
      st_boundary, kDoubleEpsilon, 1.0, st_points)) {
    double limit_speed = cruising_speed_;
    for (const auto& st_point : st_points) {
      double t = st_point.t();
      double v_lower = 0.0; 
      double v_upper = 0.0; 
      st_boundary.GetBoundarySlopes(t, v_lower, v_upper);
      double s_lower = st_point.s() + 
                       speed_decider_config_.overtake_lon_deceision_distance_buffer();
      s_lower = std::fmax(feasible_region_.SLower(t), s_lower);
      double s_upper = s_lower + speed_decider_config_.default_s_sample_buffer();
      s_upper = std::fmin(feasible_region_.SUpper(t), s_upper);
      if (s_upper - s_lower < 1e-3) {
        continue;; 
      }
      for(double end_s = s_lower; end_s <= s_upper; 
          end_s += speed_decider_config_.min_s_resolution()) {
        if (speed_decider_config_.enable_speed_limit()) {
          limit_speed = speed_limit.GetSpeedLimitByS(end_s);
        }
        double end_v = std::fmin((v_lower + v_upper) / 2.0, limit_speed);
        pnc::PolynomialXOrder* s_poly = new pnc::PolynomialXOrder();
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
  // t_0 = std::fmax(t_0, speed_decider_config_.min_sample_time());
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
    std::vector<pnc::PolynomialXOrder*>* const lon_trajectory_bundle,
    PolynomialXOrder* const ptr_final_poly) {

  if (lon_trajectory_bundle->empty()) {
    return false;
  }
  auto ref_s_dot = ComputeGuideVelocity();
  std::vector<std::pair<double, PolynomialXOrder*>>cost_sample_poly_vec;
  for (auto it = lon_trajectory_bundle->begin(); 
      it != lon_trajectory_bundle->end(); ++it) {
    double cost_tmp = CalLonTrajCost(ref_s_dot, *it);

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
    for (const auto& cost_sample_poly : cost_sample_poly_vec) {
      if (!IsCollision(cost_sample_poly.second)) {
        *ptr_final_poly = *cost_sample_poly.second;
        ADEBUG << "final polynomial end state: s = " 
               << ptr_final_poly->end_state().first[0] 
               << "m ,v= " << ptr_final_poly->end_state().first[1]
               << "m/s ,t = " << ptr_final_poly->end_state().second;
        break;
      }
    }
  }
  return ptr_final_poly;

}

double Trajectory1dGenerator::CalLonTrajCost(
    const std::vector<std::pair<double, double>>& ref_s_dot,
    pnc::PolynomialXOrder* const ptr_s_poly) {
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
    if (std::fabs(a_tmp) > speed_decider_config_.max_acceleration()) {
      return -1.0;
    }
    double jerk_tmp = ptr_s_poly->Eval(3, t);
    if (std::fabs(a_tmp) > speed_decider_config_.max_jerk()) {
      return -1.0;
    }
    if(!has_stop_point_ && speed_decider_config_.enable_speed_limit()) {
      double traj_s = ptr_s_poly->Eval(0, t);
      traj_s = std::fmax(0.0, traj_s);
      delta_v = st_graph_data_.speed_limit().GetSpeedLimitByS(traj_s) - v_tmp;
    } else {
      delta_v = ref_s_dot[i].second - v_tmp;
    }
    speed_cost += std::fabs(delta_v) / speed_decider_config_.max_delta_v();
    acc_cost += std::fabs(a_tmp) / speed_decider_config_.max_acceleration();
    jerk_cost += std::fabs(jerk_tmp) / speed_decider_config_.max_jerk();

  }
  t_sample_cost = (speed_decider_config_.total_time() - t_sample) /
                   speed_decider_config_.total_time() * 
                   speed_decider_config_.weigh_sample_t();
  speed_cost = speed_cost / static_cast<double>(num) * 
               speed_decider_config_.weight_lon_velocity();
  acc_cost = acc_cost / static_cast<double>(num) * 
             speed_decider_config_.weight_lon_accelerate();
  jerk_cost = jerk_cost / static_cast<double>(num) * 
              speed_decider_config_.weight_lon_jerk();
  double cost_sum = t_sample_cost + speed_cost + acc_cost + jerk_cost;
  ADEBUG << "cost_sum: " << cost_sum
         << " , t_sample_cost: " << t_sample_cost
         << " , lon_velocity_cost: " << speed_cost
         << " , lon_acce_cost: " << acc_cost
         << " , lon_jerk_cost: " << jerk_cost;
  return cost_sum;
}

bool Trajectory1dGenerator::IsCollision(
    PolynomialXOrder* const ptr_s_poly) {
  if (!ptr_s_poly) {
    AERROR << "ptr_s_poly is nullptr";
    return true;
  }
  for (double t = 0.1; t <= ptr_s_poly->end_state().second; 
      t += speed_decider_config_.dense_time_resolution()) {
    double s = ptr_s_poly->Eval(0, t);
    for (const auto* prt_st_boundary :st_graph_data_.st_boundaries()) {
      // STBoundary st_boundary = *prt_st_boundary;
      double obs_s_lower = 0.0;
      double obs_s_upper = 0.0;
      prt_st_boundary->GetBoundarySRange(t, obs_s_lower, obs_s_upper);
      if (s < obs_s_lower || s > obs_s_upper){
        return false;
      } else {
        ADEBUG << "has collision with obs: " << prt_st_boundary->id();
        return true;
      }
    }
  }
}
// double Trajectory1dGenerator::LonCollisionCost(
//     PolynomialXOrder* const ptr_s_poly) {
//   static constexpr double kLonCollisionCostStd = 0.5;
//   double cost_sqr_sum = 0.0;
//   double cost_abs_sum = 0.0;
//   for (double t = 0.1; t <= ptr_s_poly->end_state().second; t += kDenseTimeResolution) {
//     double s = ptr_s_poly->Eval(0, t);
//     // if (s > feasible_region_.SUpper(t) || s < feasible_region_.SLower(t)) {
//     //   return -1.0;
//     // }
//     double sigma = kLonCollisionCostStd;
//     for (const auto& prt_st_boundary :st_graph_data_.st_boundaries()) {
//       STBoundary st_boundary = *prt_st_boundary;
//       double obs_s_lower = 0.0;
//       double obs_s_upper = 0.0;
//       double dist = 0.0;
//       st_boundary.GetBoundarySRange(t, obs_s_lower, obs_s_upper);

//       if (s < obs_s_lower - kFollowLonDistBuffer){
//         dist = obs_s_lower - kFollowLonDistBuffer - s;
//       } else if (s > obs_s_upper + kOvertakeLonDistBuffer){
//         dist = s - obs_s_upper - kOvertakeLonDistBuffer;
//       } else {
//         ADEBUG << "has collision with obs, and dist: " << dist;
//         return -1.0;
//       }
//       double cost = std::exp(-dist *dist / (2.0 * sigma *sigma));
//       cost_sqr_sum += cost *cost;
//       cost_abs_sum += std::fabs(cost);
//     }
//   }
//   return cost_sqr_sum /(cost_abs_sum + kDoubleEpsilon) * kWeightLonJerkCollision;
// }


std::vector<std::pair<double, double>> 
Trajectory1dGenerator::ComputeGuideVelocity() {
  std::vector<std::pair<double, double>> ref_s_dot;
  ConstantAccelerationModelT motion;
  double start_t = 0.0;
  if (!has_stop_point_) {
    motion.Init(0.0, cruising_speed_, 0.0);
    ADEBUG << "motion init, v = " << cruising_speed_ 
           << " ,a = " << 0.0;
  } else {
    double d_comfortable = -2.0;
    double dist_comfortable = 
        -init_s_[1] * init_s_[1] / (2 * d_comfortable + kDoubleEpsilon);
    double delta_dist = stop_point_s_ - 
                        speed_decider_config_.stop_lon_deceision_distance_buffer() - 
                        dist_comfortable;
    if (delta_dist > kDoubleEpsilon) {
      start_t = delta_dist / init_s_[1];
      motion.Init(delta_dist, init_s_[1], d_comfortable);
      ADEBUG << "motion init: s = " << delta_dist 
             << " ,v = " << init_s_[1] 
             << " ,a = " << d_comfortable;
    } else {
      double safe_dist = std::fmax(
          0.0, stop_point_s_ - speed_decider_config_.stop_lon_deceision_distance_buffer());
      double d_cmd  = -init_s_[1] * init_s_[1] / (2 * safe_dist + kDoubleEpsilon);
      motion.Init(0.0, init_s_[1], d_cmd);
      ADEBUG << "motion init: s = " << 0.0 
             << " ,v = " << init_s_[1] 
             << " ,a = " << d_cmd;
    } 
  }
  for (double t = 0.0; 
      t <= speed_decider_config_.total_time(); 
      t += speed_decider_config_.dense_time_resolution()) {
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
