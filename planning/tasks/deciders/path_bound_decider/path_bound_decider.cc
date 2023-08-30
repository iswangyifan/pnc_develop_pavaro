/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/path_bound_decider/path_bound_decider.h"

#include <math.h>

#include "common/logger/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "planning/common/planning_gflags/planning_gflags.h"
#include "planning/common/reference_line_info/reference_line_info.h"

namespace deepway {
namespace planning {

namespace {
// PathBoundPoint contains: (s, l_min, l_max).
using PathBoundPoint = std::tuple<double, double, double>;
// PathBound contains a vector of PathBoundPoint.
using PathBound = std::vector<PathBoundPoint>;
// ObstacleEdge contains: (is_start_s, s, l_min, l_max, obstacle_id).
using ObstacleEdge = std::tuple<int, double, double, double, std::string>;
}  // namespace

bool IsWithinPathDeciderScopeObstacle(const Obstacle& obstacle) {
  // Obstacle should be non-virtual.
  if (obstacle.is_virtual()) {
    AINFO << "obstacle(" << obstacle.id() << ") is virtual.";
    return false;
  }
  // Obstacle should not have ignore decision.
  if (obstacle.IsIgnore()) {
    AINFO << "obstacle(" << obstacle.id() << ") is ignore.";
    return false;
  }
  // Obstacle should not be moving obstacle.
  if (obstacle.speed() > FLAGS_static_obstacle_speed_threshold) {
    AINFO << "obstacle(" << obstacle.id() << ") is not static, and speed is "
          << obstacle.speed();
    return false;
  }
  return true;
}

PathBoundDecider::PathBoundDecider(
    const pnc::TaskConfig& config,
    const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void PathBoundDecider::Init(const pnc::TaskConfig& config) { config_ = config; }

void PathBoundDecider::Reset() {}

bool PathBoundDecider::Process(std::shared_ptr<ReferenceLineInfo> const reference_line_info,
                               Frame* const frame) {
  PathBound lane_bound;
  PathBound obstacles_bound;
  if (frame == nullptr) {
    AINFO << " frame is null";
    return false;
  }

  if (reference_line_info == nullptr) {
    AINFO << " reference_line_info is null";
    return false;
  }

  // Initialization
  InitPathBoundDecider(*frame, *reference_line_info);
  // Initialize the path boundaries to be an indefinitely large area.
  if (!InitLaneBound(*reference_line_info, &lane_bound)) {
    AERROR << "Failed to initialize flane bound.";
    return false;
  }
  // Generate the lane bound (without obstacle).
  AINFO << "-------Calculate lane bound------";
  bool ret = GenerateLaneBound(*reference_line_info, &lane_bound);
  if (!ret) {
    AERROR << "Can't generate lane bound.";
    return false;
  }
  if (lane_bound.empty()) {
    AERROR << "Failed to get a valid lane boundary.";
    return false;
  }

  if (adc_frenet_l_ < std::get<1>(lane_bound[0]) ||
      adc_frenet_l_ > std::get<2>(lane_bound[0])) {
    AERROR << "adc_frenet_l_ " << adc_frenet_l_ << " " 
      << std::get<1>(lane_bound[0]) << " " << std::get<2>(lane_bound[0]);
    AERROR << "lane boundary is error.";
    return false;
  }

  AINFO << "-------Calculate obstacle bound------";
  // Generate the obstacles bound
  std::string blocking_obstacle_id;
  if (!InitObstacleBound(*reference_line_info, lane_bound, &obstacles_bound)) {
    AERROR << "Failed to initialize obstacle bound.";
    return false;
  }
  ret = GenerateObstaclesBound(*reference_line_info, lane_bound, &obstacles_bound,
                               &blocking_obstacle_id);
  reference_line_info->SetBlockingObstacle(blocking_obstacle_id);
  if (!ret) {
    AERROR << " Failed to generate obstacles bound.";
    return false;
  }

  if (obstacles_bound.empty()) {
    AERROR << "Failed to get a valid obstacles boundary.";
    return false;
  }

  if (lane_bound.size() > obstacles_bound.size()) {
    int size_diff =
        static_cast<int>(lane_bound.size() - obstacles_bound.size());
    for (int i = 0; i < size_diff; ++i) {
      lane_bound.pop_back();
    }
  } else if (lane_bound.size() < obstacles_bound.size()) {
    int size_diff =
        static_cast<int>(obstacles_bound.size() - lane_bound.size());
    for (int i = 0; i < size_diff; ++i) {
      obstacles_bound.pop_back();
    }
  }
  // Update the bound into the reference_line_info
  std::vector<std::pair<double, double>> lane_bound_pair;
  for (size_t i = 0; i < lane_bound.size(); ++i) {
    lane_bound_pair.emplace_back(std::get<1>(lane_bound[i]),
                                 std::get<2>(lane_bound[i]));
  }

  std::vector<std::pair<double, double>> obstacles_bound_pair;
  for (size_t i = 0; i < obstacles_bound.size(); ++i) {
    obstacles_bound_pair.emplace_back(std::get<1>(obstacles_bound[i]),
                                      std::get<2>(obstacles_bound[i]));
  }

  std::vector<std::pair<double, double>> path_bound_pair;
  GeneratePathBoundary(lane_bound_pair, obstacles_bound_pair, &path_bound_pair);

  auto* path_boundary = reference_line_info->mutable_path_boundary();
  path_boundary->set_start_s(std::get<0>(lane_bound[0]));
  path_boundary->set_delta_s(
      config_.path_bound_decider_config().s_resolution());
  path_boundary->set_lane_boundary(lane_bound_pair);
  path_boundary->set_obstacle_boundary(obstacles_bound_pair);
  path_boundary->set_blocking_obstacle_id(blocking_obstacle_id);
  path_boundary->set_path_boundary(path_bound_pair);

  DrawDebugInfo(*path_boundary);
  return true;
}

void PathBoundDecider::InitPathBoundDecider(
    const Frame& frame, const ReferenceLineInfo& reference_line_info) {
  const pnc_map::ReferenceLine& reference_line =
      reference_line_info.reference_line();
  pnc::TrajectoryPoint planning_start_point = frame.planning_start_point();
  AINFO << "Plan at the starting point: x = "
        << planning_start_point.path_point().x()
        << ", y = " << planning_start_point.path_point().y()
        << ", and angle = " << planning_start_point.path_point().theta();

  // Initialize some private variables.
  // ADC s/l info.
  auto adc_sl_info = reference_line.ToFrenetFrame(planning_start_point);
  adc_frenet_s_ = adc_sl_info.first.at(0);
  adc_frenet_l_ = adc_sl_info.second.at(0);
  adc_frenet_sd_ = adc_sl_info.first.at(1);
  adc_frenet_ld_ = adc_sl_info.second.at(1) * adc_frenet_sd_;
  trailer_start_s_ = adc_frenet_s_;
  const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
  if (reference_line_info.truck_state().trailer_state_valid()) {
    trailer_start_s_ -= truck_config.trailer_config().length();
    trailer_start_s_ = std::fmax(trailer_start_s_, 0.0);
  }
  tractor_width_ = truck_config.tractor_config().width();
  tractor_length_ = truck_config.tractor_config().length();
  ADEBUG << " adc_frenet_s_ = " << adc_frenet_s_
         << " adc_frenet_l_ = " << adc_frenet_l_
         << " adc_frenet_sd_ = " << adc_frenet_sd_
         << " adc_frenet_ld_ = " << adc_frenet_ld_
         << " trailer_start_s_ = " << trailer_start_s_
         << " tractor_width_ = " << tractor_width_;
  // ADEBUG << "tracker heading : " << reference_line_info.truck_state().tractor_state().
  //   heading() << " , trailer heading :" << reference_line_info.truck_state().trailer_state().
  //   heading();
}

bool PathBoundDecider::GenerateLaneBound(
    const ReferenceLineInfo& reference_line_info, PathBound* const lane_bound) {
  // Decide a rough boundary based on lane info and ADC's position
  if (!GetBoundaryFromLanesAndADC(reference_line_info, lane_bound)) {
    AERROR << "Failed to decide a rough fallback boundary based on "
              "road information.";
    return false;
  }

  AINFO << "Completed generating lane bound.";
  return true;
}

bool PathBoundDecider::GenerateObstaclesBound(
    const ReferenceLineInfo& reference_line_info, const PathBound& lane_bound,
    PathBound* const obstacles_bound, std::string* const blocking_obstacle_id) {
  if (obstacles_bound->empty()) {
    AERROR << "obstacles_bound is empty.";
    return false;
  }
  if (lane_bound.size() != obstacles_bound->size()) {
    AERROR << "lane_bound size is not equal to obstacles_bound.";
  }
  // sort obstacles
  auto obstacles = reference_line_info.path_decision().obstacles();
  ADEBUG << "obstacles size is " << obstacles.Items().size();
  auto sorted_obstacles = SortObstaclesForSweepLine(obstacles);

  double center_line = adc_frenet_l_;
  size_t obs_idx = 0;
  int path_blocked_idx = -1;
  std::multiset<double, std::greater<double>> right_bounds;
  right_bounds.insert(std::numeric_limits<double>::lowest());
  std::multiset<double> left_bounds;
  left_bounds.insert(std::numeric_limits<double>::max());
  // Maps obstacle ID's to the decided ADC pass direction, if ADC should
  // pass from left, then true; otherwise, false.
  std::unordered_map<std::string, bool> obs_id_to_direction;

  // Step through every path point.
  for (size_t i = 1; i < obstacles_bound->size(); ++i) {
    double curr_s = std::get<0>((*obstacles_bound)[i]);
    // Check and see if there is any obstacle change:
    if (obs_idx < sorted_obstacles.size() &&
        std::get<1>(sorted_obstacles[obs_idx]) < curr_s) {
      while (obs_idx < sorted_obstacles.size() &&
             std::get<1>(sorted_obstacles[obs_idx]) < curr_s) {
        const auto& curr_obstacle = sorted_obstacles[obs_idx];
        const double curr_obstacle_s = std::get<1>(curr_obstacle);
        const double curr_obstacle_l_min = std::get<2>(curr_obstacle);
        const double curr_obstacle_l_max = std::get<3>(curr_obstacle);
        const std::string curr_obstacle_id = std::get<4>(curr_obstacle);
        AINFO << "id[" << curr_obstacle_id << "] s[" << curr_obstacle_s
              << "] curr_obstacle_l_min[" << curr_obstacle_l_min
              << "] curr_obstacle_l_max[" << curr_obstacle_l_max
              << "] center_line[" << center_line << "]";

        if (std::get<0>(curr_obstacle) == 1) {  // 新出现一个障碍物
          // A new obstacle enters into our scope:
          //   - Decide which direction for the ADC to pass.
          //   - Update the left/right bound accordingly.
          //   - If boundaries blocked, then decide whether can side-pass.
          //   - If yes, then borrow neighbor lane to side-pass.
          if (curr_obstacle_l_min + curr_obstacle_l_max <
              center_line * 2 + pnc::kMathEpsilon) {
            // Obstacle is to the right of center-line, should pass from left.
            AINFO << "Obstacle is to the right of center-line, should pass "
                     "from left";
            obs_id_to_direction[curr_obstacle_id] = true;
            right_bounds.insert(curr_obstacle_l_max);
          } else {
            // Obstacle is to the left of center-line, should pass from right.
            AINFO << "Obstacle is to the left of center-line, should pass from "
                     "right";
            obs_id_to_direction[curr_obstacle_id] = false;
            left_bounds.insert(curr_obstacle_l_min);
          }
          if (!UpdateObstaclesBoundaryAndCenterLineWithBuffer(
                  i, *left_bounds.begin(), *right_bounds.begin(),
                  obstacles_bound, &center_line)) {
            path_blocked_idx = static_cast<int>(i);
            *blocking_obstacle_id = curr_obstacle_id;
            break;
          }
        } else {
          // An existing obstacle exits our scope.
          if (obs_id_to_direction[curr_obstacle_id]) {
            right_bounds.erase(right_bounds.find(curr_obstacle_l_max));
          } else {
            left_bounds.erase(left_bounds.find(curr_obstacle_l_min));
          }
          obs_id_to_direction.erase(curr_obstacle_id);
        }
        // Update the bounds and center_line.
        std::get<1>((*obstacles_bound)[i]) = std::fmax(
            std::get<1>((*obstacles_bound)[i]), *right_bounds.begin());
        std::get<2>((*obstacles_bound)[i]) =
            std::fmin(std::get<2>((*obstacles_bound)[i]), *left_bounds.begin());
        
        double passible_bound_left = std::fmin(std::get<2>(lane_bound[i]), std::get<2>((*obstacles_bound)[i]));
        double passible_bound_right = std::fmax(std::get<1>(lane_bound[i]), std::get<1>((*obstacles_bound)[i]));
        if ((passible_bound_left - passible_bound_right) <
            tractor_width_ +
                config_.path_bound_decider_config().passible_buff()) {
          ADEBUG << "Path is blocked at s = " << curr_s;
          path_blocked_idx = static_cast<int>(i);
          if (!obs_id_to_direction.empty()) {
            *blocking_obstacle_id = obs_id_to_direction.begin()->first;
          }
          break;
        } else {
          center_line = (std::get<1>((*obstacles_bound)[i]) +
                         std::get<2>((*obstacles_bound)[i])) /
                        2.0;
        }
        ++obs_idx;
      }
    } else {
      // If no obstacle change, update the bounds and center_line.
      std::get<1>((*obstacles_bound)[i]) =
          std::fmax(std::get<1>((*obstacles_bound)[i]), *right_bounds.begin());
      std::get<2>((*obstacles_bound)[i]) =
          std::fmin(std::get<2>((*obstacles_bound)[i]), *left_bounds.begin());
      double passible_bound_left = std::fmin(std::get<2>(lane_bound[i]), std::get<2>((*obstacles_bound)[i]));
      double passible_bound_right = std::fmax(std::get<1>(lane_bound[i]), std::get<1>((*obstacles_bound)[i]));
      if ((passible_bound_left - passible_bound_right) < tractor_width_) {
        ADEBUG << "Path is blocked at s = " << curr_s;
        path_blocked_idx = static_cast<int>(i);
        if (!obs_id_to_direction.empty()) {
          *blocking_obstacle_id = obs_id_to_direction.begin()->first;
        }
      } else {
        center_line = (std::get<1>((*obstacles_bound)[i]) +
                       std::get<2>((*obstacles_bound)[i])) /
                      2.0;
      }
    }

    // Early exit if path is blocked.
    if (path_blocked_idx != -1) {
      ADEBUG << "path blocked index is : " << path_blocked_idx;
      // reference_line_info.SetBlockingObstacle(blocking_obstacle_id);
      break;
    }
  }
  ADEBUG << "obstacles bound size is " << obstacles_bound->size();
  TrimPathBounds(path_blocked_idx, obstacles_bound);
  ADEBUG << "trim obstacles bound size is " << obstacles_bound->size();
  // for(int i = 0; i < obstacles_bound->size(); ++i) {
  //   ADEBUG << std::get<0>((*obstacles_bound)[i]) << " , "
  //         << std::get<1>((*obstacles_bound)[i]) << " , "
  //         << std::get<2>((*obstacles_bound)[i]);
  // }
  return true;
}

bool PathBoundDecider::InitLaneBound(
    const ReferenceLineInfo& reference_line_info, PathBound* const lane_bound) {
  // Sanity checks.
  if (lane_bound == NULL) {
    AERROR << "Path Bound is NULL.";
    return false;
  }

  lane_bound->clear();
  // obstacles_bound->clear();

  const auto& reference_line = reference_line_info.reference_line();
  const auto& task_config = config_.path_bound_decider_config();
  // Starting from ADC's current position, increment until the horizon, and
  // set lateral bounds to be infinite at every spot.

  const double s_range_start = trailer_start_s_;
  const auto& s_range_end =
      std::fmin(adc_frenet_s_ + std::fmax(task_config.s_horizon(),
                                          reference_line.max_speed_limit() *
                                              FLAGS_trajectory_time_length),
                reference_line.length());
  // ADEBUG << "s range is (" << adc_frenet_s_ << ", " << s_range_end << ")";
  // ADEBUG << "task_config.s_horizon() " << task_config.s_horizon();
  // ADEBUG << "reference_line.max_speed_limit() "
  //        << reference_line.max_speed_limit();
  // ADEBUG << "FLAGS_trajectory_time_length " << FLAGS_trajectory_time_length;
  // ADEBUG << "reference_line.length() " << reference_line.length();
  // ADEBUG << "s resolution is " << task_config.s_resolution();
  // ADEBUG << "obstacle init boundaty is ("
  //        << -task_config.obstacles_bound_lat_max() << ", "
  //        << task_config.obstacles_bound_lat_max() << ")";
  // attention: curr_s start from traliler

  for (double curr_s = s_range_start; curr_s < s_range_end;
       curr_s += task_config.s_resolution()) {
    lane_bound->emplace_back(curr_s, std::numeric_limits<double>::lowest(),
                             std::numeric_limits<double>::max());
  }

  // Return.
  if (lane_bound->empty()) {
    AERROR << "Empty lane boundary in InitLaneBound.";
    return false;
  }
  return true;
}

bool PathBoundDecider::InitObstacleBound(
    const ReferenceLineInfo& reference_line_info, const PathBound& lane_bound,
    PathBound* const obstacles_bound) {
  // Sanity checks.
  if (obstacles_bound == NULL) {
    AERROR << "Obstacle Bound is NULL.";
    return false;
  }
  if (lane_bound.empty()) {
    AERROR << "Input lane bound is empty.";
    return false;
  }

  constexpr double kBoundaryBuffer = 0.05;  // meter

  bool is_left_lane_boundary = true;
  bool is_right_lane_boundary = true;

  double curr_road_left_width = 0.0;
  double curr_road_right_width = 0.0;
  double curr_s = std::get<0>(lane_bound.at(0));
  double curr_lane_right_width = std::get<1>(lane_bound.at(0));
  double curr_lane_left_width = std::get<2>(lane_bound.at(0));
  if (reference_line_info.reference_line().GetRoadWidth(curr_s, curr_road_left_width,
                                  curr_road_right_width)) {
    is_left_lane_boundary =
        (std::fabs(curr_road_left_width - curr_lane_left_width) >
         kBoundaryBuffer);
    is_right_lane_boundary =
        (std::fabs(curr_road_right_width - curr_lane_right_width) >
         kBoundaryBuffer);
  }

  obstacles_bound->clear();
  double kBoundBuffLeft = is_left_lane_boundary ? 1.0 : 0.0;
  double kBoundBuffRight = is_right_lane_boundary ? 1.0 : 0.0; 
  AINFO << "kBoundBuffLeft : " << kBoundBuffLeft << " kBoundBuffRight : " << kBoundBuffRight;
  for (const auto& bound : lane_bound) {
    obstacles_bound->emplace_back(std::get<0>(bound),
                                  std::get<1>(bound) - kBoundBuffRight,
                                  std::get<2>(bound) + kBoundBuffLeft);
  }

  // Return.
  if (obstacles_bound->empty()) {
    AERROR << "Empty obstalce boundary in InitObstacleBound.";
    return false;
  }
  return true;
}

bool PathBoundDecider::GetBoundaryFromLanesAndADC(
    const ReferenceLineInfo& reference_line_info, PathBound* const lane_bound) {
  // Sanity checks.
  if (lane_bound == NULL || lane_bound->empty()) {
    return false;
  }
  const pnc_map::ReferenceLine& reference_line =
      reference_line_info.reference_line();


  double shift_distance_left = 0.0;  
  double shift_distance_right = 0.0;  
  if (internal_->planning_status().lateral_shift_status().type() == LateralShiftStatus::LEFT) {
    shift_distance_right = internal_->planning_status().lateral_shift_status().distance_m();
  } else if (internal_->planning_status().lateral_shift_status().type() == LateralShiftStatus::RIGHT) {
    shift_distance_left = internal_->planning_status().lateral_shift_status().distance_m();
  }
  ADEBUG << " shift_distance_right " << shift_distance_right
         << " shift_distance_left " << shift_distance_left;
  // Go through every point, update the boundary based on lane info and
  // ADC's position.
  double past_lane_left_width =
      config_.path_bound_decider_config().default_lane_width() / 2.0;
  double past_lane_right_width =
      config_.path_bound_decider_config().default_lane_width() / 2.0;

  double curr_left_bound_adc = 0.0;
  double curr_right_bound_adc = 0.0;
  // double adc_buffer = adc_speed_buffer +
  //                     ((adc_speed_buffer > 1e-6 ? 1.0 : -1.0) *
  //                      config_.path_bound_decider_config().adc_bound_buffer());
  // AINFO << "adc_buffer = " << adc_buffer;
  
  ADCBoundWithBuffer(reference_line_info, &curr_left_bound_adc,
                     &curr_right_bound_adc);

  int path_blocked_idx = -1;
  for (size_t i = 0; i < lane_bound->size(); ++i) {
    double curr_s = std::get<0>((*lane_bound)[i]);
    // 1. Get the current lane width at current point.
    double curr_lane_left_width = 0.0;
    double curr_lane_right_width = 0.0;
    double offset_to_lane_center = 0.0;
    if (!reference_line.GetLaneWidth(curr_s, curr_lane_left_width,
                                     curr_lane_right_width)) {
      AERROR << "Failed to get lane width at s = " << curr_s;
      curr_lane_left_width = past_lane_left_width;
      curr_lane_right_width = past_lane_right_width;
    }

    // check if lane boundary is also road boundary

    past_lane_left_width = curr_lane_left_width;
    past_lane_right_width = curr_lane_right_width;

    // 2. Calculate the proper boundary based on lane-width, ADC's position,
    //    and ADC's velocity.
    double curr_left_bound_lane = curr_lane_left_width - shift_distance_left;
    double curr_right_bound_lane = -curr_lane_right_width + shift_distance_right;

    // extend path bounds to include ADC .

    double curr_left_bound =
        std::fmax(curr_left_bound_lane, curr_left_bound_adc);
    double curr_right_bound =
        std::fmin(curr_right_bound_lane, curr_right_bound_adc);
    if (i == 0) {
      ADEBUG << "left " << curr_left_bound_lane 
                  << " " << curr_left_bound_adc 
                  << " " << curr_left_bound;
      ADEBUG << "right " << curr_right_bound_lane 
                  << " " << curr_right_bound_adc 
                  << " " << curr_right_bound;
    }
    // // 3. Update the boundary.
    if (!UpdatePathBoundWithBuffer(i, curr_left_bound, curr_right_bound,
                                   lane_bound)) {
      path_blocked_idx = static_cast<int>(i);
    }
    
    if (path_blocked_idx != -1) {
      ADEBUG << "path blocked index is : " << path_blocked_idx;

      break;
    }
  }

  ADEBUG << "lane_bound size = " << lane_bound->size();
  TrimPathBounds(path_blocked_idx, lane_bound);
  ADEBUG << "Trim lane_bound size = " << lane_bound->size();
  ADEBUG << "final bound is " << std::get<0>((*lane_bound).front()) << " : "
         << std::get<1>((*lane_bound).front()) << " ~ "
         << std::get<2>((*lane_bound).front());
  return true;
}

void PathBoundDecider::ADCBoundWithBuffer(
    const ReferenceLineInfo& reference_line_info,
    double* adc_bound_left, double* adc_bound_right) {
  *adc_bound_left = reference_line_info.tractor_sl_boundary().end_l();
  *adc_bound_right = reference_line_info.tractor_sl_boundary().start_l();
  ADEBUG << "tractor l bound is " << *adc_bound_left << ", " << *adc_bound_right;
  double adc_speed_buffer =
      (adc_frenet_ld_ > 0 ? 1.0 : -1.0) * adc_frenet_ld_ * adc_frenet_ld_ /
      config_.path_bound_decider_config().max_lateral_acceleration() / 2.0;
  AINFO << "adc_speed_buffer = " << adc_speed_buffer;

  *adc_bound_left =
      std::fmax(*adc_bound_left, *adc_bound_left + adc_speed_buffer) +
      config_.path_bound_decider_config().adc_bound_buffer();
  *adc_bound_right =
      std::fmin(*adc_bound_right, *adc_bound_right + adc_speed_buffer) -
      config_.path_bound_decider_config().adc_bound_buffer();
  AINFO << "adc_bound_left: " << *adc_bound_left << ", adc_bound_right" << *adc_bound_right;

  if (reference_line_info.trailer_sl_boundary_vailed()) {
    ADEBUG << "trailer l bound is " << *adc_bound_left << ", "
           << *adc_bound_right;
    *adc_bound_left = std::fmax(
        *adc_bound_left, reference_line_info.trailer_sl_boundary().end_l());
    *adc_bound_right = std::fmin(
        *adc_bound_right, reference_line_info.trailer_sl_boundary().start_l());
    AINFO << "with trailer, adc_bound_left: " << *adc_bound_left << ", adc_bound_right" << *adc_bound_right;
  }
}

bool PathBoundDecider::UpdatePathBoundWithBuffer(size_t idx, double left_bound,
                                                 double right_bound,
                                                 PathBound* const lane_bound) {
  // Update the right bound (l_min):
  double new_l_min = std::fmax(std::get<1>((*lane_bound)[idx]), right_bound);
  // Update the left bound (l_max):
  double new_l_max = std::fmin(std::get<2>((*lane_bound)[idx]), left_bound);
  // Check if ADC is blocked.
  // If blocked, don't update anything, return false.
  if (new_l_min > new_l_max) {
    AINFO << "Path is blocked at idx = " << idx;
    return false;
  }
  // Otherwise, update lane bound and center_line; then return true.
  std::get<1>((*lane_bound)[idx]) = new_l_min;
  std::get<2>((*lane_bound)[idx]) = new_l_max;
  if (idx == 0) {
    ADEBUG << "UpdatePathBoundWithBuffer " << new_l_min << " " << new_l_max;
  }
  return true;
}

double PathBoundDecider::GetBufferBetweenADCCenterAndEdge() {
  double adc_half_width = tractor_width_ / 2.0;

  return (adc_half_width +
          config_.path_bound_decider_config().adc_edge_buffer());
}

void PathBoundDecider::TrimPathBounds(const int path_blocked_idx,
                                      PathBound* const path_boundaries) {
  if (path_blocked_idx != -1) {
    if (path_blocked_idx == 0) {
      AINFO << "Completely blocked. Cannot move at all";
    }
    int range = static_cast<int>(path_boundaries->size()) - path_blocked_idx;
    for (int i = 0; i < range; ++i) {
      path_boundaries->pop_back();
    }
  }
}

// The tuple contains (is_start_s, s, l_min, l_max, obstacle_id)
std::vector<ObstacleEdge> PathBoundDecider::SortObstaclesForSweepLine(
    const IndexedList<std::string, Obstacle>& indexed_obstacles) {
  std::vector<ObstacleEdge> sorted_obstacles;
  // Go through every obstacle and preprocess it.
  for (const auto* obstacle : indexed_obstacles.Items()) {
    // Only focus on those within-scope obstacles.
    if (!IsWithinPathDeciderScopeObstacle(*obstacle)) {
      continue;
    }
    // Only focus on obstacles that are ahead of ADC.
    // TODO: end_s from trailer
    if (obstacle->sl_boundary().end_s() < adc_frenet_s_) {
      AINFO << "obstacle(" << obstacle->id() << ") is behind ADC.";
      continue;
    }

    // Decompose each obstacle's rectangle into two edges: one at
    // start_s; the other at end_s.
    const auto obstacle_sl = obstacle->sl_boundary();
    ADEBUG << "obstacle info :";
    ADEBUG << "id = " << obstacle->id() << ", s(" << obstacle_sl.start_s()
           << "," << obstacle_sl.end_s() << ")"
           << ", l(" << obstacle_sl.start_l() << "," << obstacle_sl.end_l()
           << ")";
    ADEBUG << "FLAGS_obstacle_lon_start_buffer "
           << FLAGS_obstacle_lon_start_buffer;
    ADEBUG << "FLAGS_obstacle_lon_end_buffer " << FLAGS_obstacle_lon_end_buffer;
    ADEBUG << "FLAGS_obstacle_lat_buffer " << FLAGS_obstacle_lat_buffer;
    sorted_obstacles.emplace_back(
        1, obstacle_sl.start_s() - FLAGS_obstacle_lon_start_buffer,
        obstacle_sl.start_l() - FLAGS_obstacle_lat_buffer,
        obstacle_sl.end_l() + FLAGS_obstacle_lat_buffer, obstacle->id());
    sorted_obstacles.emplace_back(
        0, obstacle_sl.end_s() + FLAGS_obstacle_lon_end_buffer,
        obstacle_sl.start_l() - FLAGS_obstacle_lat_buffer,
        obstacle_sl.end_l() + FLAGS_obstacle_lat_buffer, obstacle->id());
  }

  // Sort.
  std::sort(sorted_obstacles.begin(), sorted_obstacles.end(),
            [](const ObstacleEdge& lhs, const ObstacleEdge& rhs) {
              if (std::get<1>(lhs) != std::get<1>(rhs)) {
                return std::get<1>(lhs) < std::get<1>(rhs);
              } else {
                return std::get<0>(lhs) > std::get<0>(rhs);
              }
            });
  for (size_t i = 0; i < sorted_obstacles.size(); ++i) {
    ADEBUG << "sorted_obstacles is ";
    ADEBUG << "No." << i << " index is " << std::get<4>(sorted_obstacles[i])
           << " is_start? " << std::get<0>(sorted_obstacles[i]) << " s is "
           << std::get<1>(sorted_obstacles[i]) << " l is "
           << std::get<2>(sorted_obstacles[i]);
  }
  return sorted_obstacles;
}

bool PathBoundDecider::UpdateObstaclesBoundaryAndCenterLineWithBuffer(
    size_t idx, double left_bound, double right_bound,
    PathBound* const path_boundaries, double* const center_line) {
  double new_l_min =
      std::fmax(std::get<1>((*path_boundaries)[idx]), right_bound);
  double new_l_max =
      std::fmin(std::get<2>((*path_boundaries)[idx]), left_bound);

  std::get<1>((*path_boundaries)[idx]) = new_l_min;
  std::get<2>((*path_boundaries)[idx]) = new_l_max;

  *center_line = (std::get<1>((*path_boundaries)[idx]) +
                  std::get<2>((*path_boundaries)[idx])) /
                 2.0;
  return true;
}

bool PathBoundDecider::GeneratePathBoundary(
    const std::vector<std::pair<double, double>>& lane_bound_pair,
    const std::vector<std::pair<double, double>>& obstacles_bound_pair,
    std::vector<std::pair<double, double>>* const path_bound_pair) {
  if (lane_bound_pair.size() != obstacles_bound_pair.size()) {
    return false;
  }
  size_t bound_size = lane_bound_pair.size();
  for (size_t i = 0; i < bound_size; ++i) {
    double l_min =
        std::fmax(lane_bound_pair[i].first, obstacles_bound_pair[i].first);
    double l_max =
        std::fmin(lane_bound_pair[i].second, obstacles_bound_pair[i].second);
    path_bound_pair->emplace_back(l_min, l_max);
  }
  return true;
}

void PathBoundDecider::DrawDebugInfo(const PathBoundary& path_bound) {
  constexpr double x_min = -10.0;
  constexpr double x_max = 100.0;
  constexpr double y_min = -5.0;
  constexpr double y_max = 5.0;
  pnc::Debug* debug_info = internal_->mutable_debug_info();
  pnc::Chart* chart_bound = debug_info->add_charts();
  chart_bound->set_title("path_bound");
  chart_bound->mutable_options()->mutable_x()->set_min(x_min);
  chart_bound->mutable_options()->mutable_x()->set_max(x_max);
  chart_bound->mutable_options()->mutable_x()->set_label_string("s");

  chart_bound->mutable_options()->mutable_y()->set_min(y_min);
  chart_bound->mutable_options()->mutable_y()->set_max(y_max);
  chart_bound->mutable_options()->mutable_y()->set_label_string("l");

  auto ego_polygon = chart_bound->add_polygon();
  auto left_back = ego_polygon->add_point();
  auto right_back = ego_polygon->add_point();
  auto right_front = ego_polygon->add_point();
  auto left_front = ego_polygon->add_point();

  left_back->set_x(0);
  left_back->set_y(adc_frenet_l_ + tractor_width_ / 2);

  left_front->set_x(0 + tractor_length_);
  left_front->set_y(adc_frenet_l_ + tractor_width_ / 2);

  right_back->set_x(0);
  right_back->set_y(adc_frenet_l_ - tractor_width_ / 2);

  right_front->set_x(0 + tractor_length_);
  right_front->set_y(adc_frenet_l_ - tractor_width_ / 2);

  const double s_start = path_bound.start_s() - adc_frenet_s_;
  const double ds = path_bound.delta_s();
  double s = s_start;

  auto lane_left_bound_line = chart_bound->add_line();
  auto lane_right_bound_line = chart_bound->add_line();
  lane_left_bound_line->set_label("LaneBound_L");
  (*lane_left_bound_line->mutable_properties())["color"] = "g";

  lane_right_bound_line->set_label("LaneBound_R");
  (*lane_right_bound_line->mutable_properties())["color"] = "g";

  for (const auto& bound : path_bound.lane_boundary()) {
    pnc::Point2D* p_l = lane_left_bound_line->add_point(); 
    pnc::Point2D* p_r = lane_right_bound_line->add_point();

    p_l->set_x(s); 
    p_l->set_y(bound.first); 
    p_r->set_x(s); 
    p_r->set_y(bound.second);

    s += ds;
  }

  for (int i = -3.5; i < 3.5; i += 3.5) {
    auto center_line = chart_bound->add_line();
    (*center_line->mutable_properties())["color"] = "r";
    pnc::Point2D* start_p = center_line->add_point();
    pnc::Point2D* end_p = center_line->add_point();
    start_p->set_x(x_min); 
    start_p->set_y(i); 
    end_p->set_x(x_max); 
    end_p->set_y(i); 
  } 

  s = s_start;

  auto obstacle_left_bound_line = chart_bound->add_line();
  auto obstacle_right_bound_line = chart_bound->add_line();
  obstacle_left_bound_line->set_label("ObjBound_L");
  (*obstacle_left_bound_line->mutable_properties())["color"] = "y";
  obstacle_right_bound_line->set_label("ObjBound_R");
  (*obstacle_right_bound_line->mutable_properties())["color"] = "y";

  for (const auto& bound : path_bound.obstacle_boundary()) {
    pnc::Point2D* p_l = obstacle_left_bound_line->add_point(); 
    pnc::Point2D* p_r = obstacle_right_bound_line->add_point();

    p_l->set_x(s); 
    p_l->set_y(bound.first); 
    p_r->set_x(s); 
    p_r->set_y(bound.second);

    s += ds;
  }  

}
}  // namespace planning
}  // namespace deepway
