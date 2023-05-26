/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/path_bound_decider/path_bound_decider.h"

#include <math.h>

#include "common/logger/logger.h"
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
} // namespace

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
  if (!obstacle.is_static() ||
      obstacle.speed() > FLAGS_static_obstacle_speed_threshold) {
    AINFO << "obstacle(" << obstacle.id() << ") is not static, and speed is " 
          << obstacle.speed();
    return false;
  }
  return true;
}

PathBoundDecider::PathBoundDecider(
    const pnc::TaskConfig& config, const std::shared_ptr<PlanningInternal>& internal)
    : Task(config, internal) {}

void PathBoundDecider::Init(const pnc::TaskConfig& config) {
  config_ = config;
}

void PathBoundDecider::Reset() {

}

bool PathBoundDecider::Process(
    ReferenceLineInfo* const reference_line_info, Frame* const frame) {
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
  //Initialize the path boundaries to be an indefinitely large area.
  if (!InitPathBound(*reference_line_info, &lane_bound, &obstacles_bound)) {
    AERROR << "Failed to initialize fallback path boundaries.";
    return false;
  }
  // Generate the lane bound (without obstacle).
#ifdef UNIT_TEST_DEBUG
  AINFO << "-------Calculate lane bound------";
#endif // UNIT_TEST_DEBUG
  bool ret = GenerateLaneBound(*reference_line_info, &lane_bound);
  if(!ret) {
    AERROR << "Can't generate lane bound.";
    return false;
  }
  if (lane_bound.empty()) {
    AERROR << "Failed to get a valid lane boundary.";
    return false;
  }
  if (!lane_bound.empty()) {
    if(adc_frenet_l_ < std::get<1>(lane_bound[0]) || 
       adc_frenet_l_ > std::get<2>(lane_bound[0])) {
      AERROR << "lane boundary is error.";
      return false;
    }
  }
  // Update the lane bound into the reference_line_info
  std::vector<std::pair<double, double>> lane_bound_pair;
  for(size_t i = 0; i < lane_bound.size(); ++i) {
    lane_bound_pair.emplace_back(std::get<1>(lane_bound[i]),
                                 std::get<2>(lane_bound[i]));
  }
#ifdef UNIT_TEST_DEBUG
  AINFO << "-------Calculate obstacle bound------";
#endif // UNIT_TEST_DEBUG
  
  //Generate the obstacles bound
  std::string blocking_obstacle_id;
  PathBound temp_obstacles_bound = obstacles_bound;
  ret = GenerateObstaclesBound(*reference_line_info, &obstacles_bound,
    &blocking_obstacle_id);
  
  if (!ret) {
    AERROR << " Failed to generate obstacles bound.";
    return false;
  }

  // Append some extra obstacles bound points to avoid zero-length path data.
  int counter = 0;
  while (!blocking_obstacle_id.empty() &&
         obstacles_bound.size() < temp_obstacles_bound.size() &&
         counter < config_.path_bound_decider_config().num_extra_tail_bound_point()) {
    obstacles_bound.push_back(temp_obstacles_bound[obstacles_bound.size()]);
    counter++;
  }  
  

  std::vector<std::pair<double, double>> obstacles_bound_pair;
  for(size_t i = 0; i < obstacles_bound.size(); ++i) {
    obstacles_bound_pair.emplace_back(std::get<1>(obstacles_bound[i]),
                                 std::get<2>(obstacles_bound[i]));
  }

  auto* path_boundary = reference_line_info->mutable_path_boundary();
  path_boundary->set_start_s(std::get<0>(lane_bound[0]));
  path_boundary->set_delta_s(
    config_.path_bound_decider_config().path_bound_decider_resolution());
  path_boundary->set_lane_boundary(lane_bound_pair);
  path_boundary->set_obstacle_boundary(obstacles_bound_pair);

  return true;
}

void PathBoundDecider::InitPathBoundDecider(
    const Frame& frame, const ReferenceLineInfo& reference_line_info) {
  const pnc_map::ReferenceLine& reference_line = reference_line_info.reference_line();
  pnc::TrajectoryPoint planning_start_point = frame.planning_start_point();
  AINFO << "Plan at the starting point: x = "
        << planning_start_point.path_point().x()
        << ", y = " << planning_start_point.path_point().y()
        << ", and angle = " << planning_start_point.path_point().theta();

  // Initialize some private variables.
  // ADC s/l info.
  auto adc_sl_info = reference_line.GetFrenetPoint(planning_start_point.path_point());
  adc_frenet_s_ = adc_sl_info.s();
  adc_frenet_l_ = adc_sl_info.l();
  adc_frenet_sd_ = adc_sl_info.ds();
  adc_frenet_ld_ = adc_sl_info.dl() * adc_frenet_sd_;
  adc_l_to_lane_center_ = adc_frenet_l_;
#ifdef UNIT_TEST_DEBUG
  AINFO << " adc_frenet_s_ = " << adc_frenet_s_
        << " adc_frenet_l_ = " << adc_frenet_l_
        << " adc_frenet_sd_ = " << adc_frenet_sd_
        << " adc_frenet_ld_ = " << adc_frenet_ld_
        << " adc_l_to_lane_center_ = " << adc_l_to_lane_center_;
#endif // UNIT_TEST_DEBUG

  double lane_left_width = 0.0;
  double lane_right_width = 0.0;

  if (!reference_line.GetLaneWidth(adc_frenet_s_, lane_left_width,
                                   lane_right_width)) {
    AWARN << "Failed to get lane width at planning start point.";
    adc_lane_width_ = config_.path_bound_decider_config().default_lane_width();
  } else {
    adc_lane_width_ = lane_left_width + lane_right_width;
  }
#ifdef UNIT_TEST_DEBUG
  AINFO << "adc_frenet_s_ lane_left_width = " << lane_left_width << ", lane_right_width = " << lane_right_width << " , adc_lane_width_ = " << adc_lane_width_;
#endif // UNIT_TEST_DEBUG
}

bool PathBoundDecider::GenerateLaneBound(
    const ReferenceLineInfo& reference_line_info, PathBound* const lane_bound) {
  //Decide a rough boundary based on lane info and ADC's position
  std::string dummy_borrow_lane_type;
  if (!GetBoundaryFromLanesAndADC(reference_line_info, 0.5, lane_bound)) {
    AERROR << "Failed to decide a rough fallback boundary based on "
        "road information.";
    return false;
  }

  AINFO << "Completed generating lane bound.";
  return true;
}

bool PathBoundDecider::GenerateObstaclesBound(
  const ReferenceLineInfo& reference_line_info, 
  PathBound* const obstacles_bound,
  std::string* const blocking_obstacle_id) {
  if(obstacles_bound->empty()) {
    AERROR << "obstacles_bound is empty.";
    return false;
  }
  // sort obstacles
  auto obstacles = reference_line_info.path_decision().obstacles();
#ifdef UNIT_TEST_DEBUG
  AINFO << "obstacles size is " << obstacles.Items().size();
#endif // UNIT_TEST_DEBUG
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

        if (std::get<0>(curr_obstacle) == 1) {//新出现一个障碍物
          // A new obstacle enters into our scope:
          //   - Decide which direction for the ADC to pass.
          //   - Update the left/right bound accordingly.
          //   - If boundaries blocked, then decide whether can side-pass.
          //   - If yes, then borrow neighbor lane to side-pass.
          if (curr_obstacle_l_min + curr_obstacle_l_max < center_line * 2 + pnc::kMathEpsilon) {
            // Obstacle is to the right of center-line, should pass from left.
            AINFO << "Obstacle is to the right of center-line, should pass from left";
            obs_id_to_direction[curr_obstacle_id] = true;
            right_bounds.insert(curr_obstacle_l_max);
          } else {
            // Obstacle is to the left of center-line, should pass from right.
            AINFO << "Obstacle is to the left of center-line, should pass from right";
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
        std::get<2>((*obstacles_bound)[i]) = std::fmin(
            std::get<2>((*obstacles_bound)[i]), *left_bounds.begin());
        if (std::get<1>((*obstacles_bound)[i]) >
            std::get<2>((*obstacles_bound)[i])) {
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
          std::fmax(std::get<1>((*obstacles_bound)[i]),
                    *right_bounds.begin());
      std::get<2>((*obstacles_bound)[i]) =
          std::fmin(std::get<2>((*obstacles_bound)[i]),
                    *left_bounds.begin());
      if (std::get<1>((*obstacles_bound)[i]) >
          std::get<2>((*obstacles_bound)[i])) {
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
      break;
    }
  }
#ifdef UNIT_TEST_DEBUG
  AINFO << "obstacles bound size is " << obstacles_bound->size();
  // for(int i = 0; i < obstacles_bound->size(); ++i) {
  //   AINFO << std::get<0>((*obstacles_bound)[i]) << " , " 
  //         << std::get<1>((*obstacles_bound)[i]) << " , "
  //         << std::get<2>((*obstacles_bound)[i]);
  // }
#endif // UNIT_TEST_DEBUG
  TrimPathBounds(path_blocked_idx, obstacles_bound);

#ifdef UNIT_TEST_DEBUG
  AINFO << "trim obstacles bound size is " << obstacles_bound->size();
#endif // UNIT_TEST_DEBUG
  return true;
}

bool PathBoundDecider::InitPathBound(
    const ReferenceLineInfo& reference_line_info, PathBound* const lane_bound,
    PathBound* const obstacles_bound) {
  // Sanity checks.
  if (lane_bound == NULL || obstacles_bound == NULL) {
    AERROR << "Path Bound is NULL.";
    return false;
  }

  lane_bound->clear();
  obstacles_bound->clear();

  const auto& reference_line = reference_line_info.reference_line();

  // Starting from ADC's current position, increment until the horizon, and
  // set lateral bounds to be infinite at every spot.
#ifdef UNIT_TEST_DEBUG
  AINFO << "s range is (" << adc_frenet_s_ << ", " <<
    std::fmin(adc_frenet_s_ +
              std::fmax(config_.path_bound_decider_config().path_bound_decider_horizon(),
                        reference_line.max_speed_limit() * FLAGS_trajectory_time_length),
                        reference_line.length()) << ")"; 
  AINFO << "config_.path_bound_decider_config().path_bound_decider_horizon() " << config_.path_bound_decider_config().path_bound_decider_horizon();
  AINFO << "reference_line.max_speed_limit() " << reference_line.max_speed_limit();
  AINFO << "FLAGS_trajectory_time_length " << FLAGS_trajectory_time_length;
  AINFO << "reference_line.length() " << reference_line.length();
  AINFO << "s resolution is " << config_.path_bound_decider_config().path_bound_decider_resolution();
  AINFO << "obstacle init boundaty is (" << -config_.path_bound_decider_config().obstacles_bound_lat_max()
    << ", " << config_.path_bound_decider_config().obstacles_bound_lat_max() << ")";
#endif // UNIT_TEST_DEBUG

  for (double curr_s = adc_frenet_s_;
       curr_s < std::fmin(adc_frenet_s_ +
        std::fmax(config_.path_bound_decider_config().path_bound_decider_horizon(),
                  reference_line.max_speed_limit() * FLAGS_trajectory_time_length),
                  reference_line.length());
       curr_s += config_.path_bound_decider_config().path_bound_decider_resolution()) {
    lane_bound->emplace_back(curr_s, std::numeric_limits<double>::lowest(),
                             std::numeric_limits<double>::max());
    obstacles_bound->emplace_back(curr_s, 
      -config_.path_bound_decider_config().obstacles_bound_lat_max(), 
      config_.path_bound_decider_config().obstacles_bound_lat_max());
  }

  // Return.
  if (lane_bound->empty() || obstacles_bound->empty()) {
    AERROR << "Empty path boundary in InitPathBoundary.";
    return false;
  }
  return true;
}

bool PathBoundDecider::GetBoundaryFromLanesAndADC(
    const ReferenceLineInfo& reference_line_info,
    double ADC_buffer, PathBound* const lane_bound) {
  // Sanity checks.
  if (lane_bound == NULL || lane_bound->empty()) {
    return false;
  }
  const pnc_map::ReferenceLine& reference_line = reference_line_info.reference_line();
  bool is_left_lane_boundary = true;
  bool is_right_lane_boundary = true;
  const double boundary_buffer = 0.05;  // meter

  // Go through every point, update the boundary based on lane info and
  // ADC's position.
  double past_lane_left_width = adc_lane_width_ / 2.0;
  double past_lane_right_width = adc_lane_width_ / 2.0;
  int path_blocked_idx = -1;

  double ADC_speed_buffer = (adc_frenet_ld_ > 0 ? 1.0 : -1.0) *
    adc_frenet_ld_ * adc_frenet_ld_ /
    config_.path_bound_decider_config().max_lateral_acceleration() / 2.0;
  AINFO << "ADC_speed_buffer = " << ADC_speed_buffer;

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
    } else {
      // check if lane boundary is also road boundary
      double curr_road_left_width = 0.0;
      double curr_road_right_width = 0.0;
      if (reference_line.GetRoadWidth(curr_s, curr_road_left_width,
                                      curr_road_right_width)) {
        is_left_lane_boundary =
            (std::abs(curr_road_left_width - curr_lane_left_width) >
             boundary_buffer);
        is_right_lane_boundary =
            (std::abs(curr_road_right_width - curr_lane_right_width) >
             boundary_buffer);
      }
      past_lane_left_width = curr_lane_left_width;
      past_lane_right_width = curr_lane_right_width;
    }
#ifdef UNIT_TEST_DEBUG
    if (i == 0) {
      AINFO << "curr_s = " << curr_s;
      AINFO << " curr_lane_left_width = " << curr_lane_left_width 
            << ", curr_lane_right_width = " << curr_lane_right_width
            << ", is_left_lane_boundary = " << is_left_lane_boundary
            << ", is_right_lane_boundary = " << is_right_lane_boundary;
    }
#endif
    // 2. Calculate the proper boundary based on lane-width, ADC's position,
    //    and ADC's velocity.
    // Move to the front of the for_loop (zhangzhuo)

    // double ADC_speed_buffer = (adc_frenet_ld_ > 0 ? 1.0 : -1.0) *
    //   adc_frenet_ld_ * adc_frenet_ld_ /
    //   config_.path_bound_decider_config().max_lateral_acceleration() / 2.0;

    double curr_left_bound_lane = curr_lane_left_width;
    double curr_right_bound_lane = -curr_lane_right_width;

    double curr_left_bound = 0.0;
    double curr_right_bound = 0.0;

    // extend path bounds to include ADC .
    double curr_left_bound_adc =
        std::fmax(adc_l_to_lane_center_,
                  adc_l_to_lane_center_ + ADC_speed_buffer) 
        + GetBufferBetweenADCCenterAndEdge() 
        + ADC_buffer;
    curr_left_bound =
        std::fmax(curr_left_bound_lane, curr_left_bound_adc);
    double curr_right_bound_adc =
        std::fmin(adc_l_to_lane_center_,
                  adc_l_to_lane_center_ + ADC_speed_buffer) 
        - GetBufferBetweenADCCenterAndEdge() 
        - ADC_buffer;
    curr_right_bound =
        std::fmin(curr_right_bound_lane, curr_right_bound_adc);

#ifdef UNIT_TEST_DEBUG
    if (i == 0) {
      AINFO << " curr_left_bound_adc = " << curr_left_bound_adc
            << ", curr_right_bound_adc = " << curr_right_bound_adc;
      AINFO << "GetBufferBetweenADCCenterAndEdge " << GetBufferBetweenADCCenterAndEdge();      
      AINFO << "ADC_buffer " << ADC_buffer;      
      AINFO << " curr_left_bound = " << curr_left_bound
            << ", curr_right_bound = " << curr_right_bound; 
    }
   
#endif
    // 3. Update the boundary.
    if (!UpdatePathBoundWithBuffer(i, curr_left_bound, curr_right_bound,
                                      lane_bound, is_left_lane_boundary,
                                      is_right_lane_boundary)) {
      path_blocked_idx = static_cast<int>(i);
    }

    if (path_blocked_idx != -1) {
      AINFO << "path blocked index is : " << path_blocked_idx;
      break;
    }
#ifdef UNIT_TEST_DEBUG
    if(i == 0) {
      AINFO << "final bound is " << std::get<0>((*lane_bound).front()) << " : " 
          << std::get<1>((*lane_bound).front()) << " ~ " << std::get<2>((*lane_bound).front());
    }
#endif
  }

  AINFO << "lane_bound size = " << lane_bound->size();
  TrimPathBounds(path_blocked_idx, lane_bound);
  AINFO << "Trim lane_bound size = " << lane_bound->size();

  return true;
}

double PathBoundDecider::GetBufferBetweenADCCenterAndEdge() {
  double adc_half_width = config_.path_bound_decider_config().vehicle_half_width();
      //VehicleConfigHelper::GetConfig().vehicle_param().width() / 2.0;

  // TODO(all): currently it's a fixed number. But it can take into account many
  // factors such as: ADC length, possible turning angle, speed, etc.
  return (adc_half_width + config_.path_bound_decider_config().adc_edge_buffer());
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

bool PathBoundDecider::UpdatePathBoundWithBuffer(
    size_t idx, double left_bound, double right_bound,
    PathBound* const lane_bound, bool is_left_lane_bound,
    bool is_right_lane_bound) {
  // substract vehicle width when bound does not come from the lane boundary
  const double default_adc_buffer_coeff = 1.0;
  double left_adc_buffer_coeff =
      (is_left_lane_bound
           ? config_.path_bound_decider_config().adc_buff_coeff()
           : default_adc_buffer_coeff);
  double right_adc_buffer_coeff =
      (is_right_lane_bound
           ? config_.path_bound_decider_config().adc_buff_coeff()
           : default_adc_buffer_coeff);

  // Update the right bound (l_min):
  double new_l_min = std::fmax(std::get<1>((*lane_bound)[idx]),
    right_bound + right_adc_buffer_coeff * GetBufferBetweenADCCenterAndEdge());
  // Update the left bound (l_max):
  double new_l_max = std::fmin(std::get<2>((*lane_bound)[idx]),
      left_bound - left_adc_buffer_coeff * GetBufferBetweenADCCenterAndEdge());
  // Check if ADC is blocked.
  // If blocked, don't update anything, return false.
  if (new_l_min > new_l_max) {
    AINFO << "Path is blocked at idx = " << idx;
    return false;
  }
  // Otherwise, update lane bound and center_line; then return true.
  std::get<1>((*lane_bound)[idx]) = new_l_min;
  std::get<2>((*lane_bound)[idx]) = new_l_max;
  return true;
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
    if (obstacle->sl_boundary().end_s() < adc_frenet_s_) {
      AINFO << "obstacle(" << obstacle->id() << ") is behind ADC.";
      continue;
    }

    // Decompose each obstacle's rectangle into two edges: one at
    // start_s; the other at end_s.
    const auto obstacle_sl = obstacle->sl_boundary();
#ifdef UNIT_TEST_DEBUG
    AINFO << "obstacle info :";
    AINFO << "id = " << obstacle->id() 
          << ", s(" << obstacle_sl.start_s() << "," << obstacle_sl.end_s() << ")"
          << ", l(" << obstacle_sl.start_l() << "," << obstacle_sl.end_l() << ")";
    AINFO << "FLAGS_obstacle_lon_start_buffer " << FLAGS_obstacle_lon_start_buffer;
    AINFO << "FLAGS_obstacle_lon_end_buffer " << FLAGS_obstacle_lon_end_buffer;
    AINFO << "FLAGS_obstacle_lat_buffer " << FLAGS_obstacle_lat_buffer;
#endif // UNIT_TEST_DEBUG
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
#ifdef UNIT_TEST_DEBUG
  for(size_t i = 0; i < sorted_obstacles.size(); ++i) {
    AINFO << "sorted_obstacles is ";
    AINFO << "No." << i << " index is " << std::get<4>(sorted_obstacles[i])
                        << " is_start? " << std::get<0>(sorted_obstacles[i])
                        << " s is " << std::get<1>(sorted_obstacles[i])
                        << " l(" << std::get<1>(sorted_obstacles[i])
                        << "," << std::get<2>(sorted_obstacles[i])
                        << ")";
  }
#endif // UNIT_TEST_DEBUG
  return sorted_obstacles;
}

bool PathBoundDecider::UpdateObstaclesBoundaryAndCenterLineWithBuffer(
    size_t idx, double left_bound, double right_bound,
    PathBound* const path_boundaries, double* const center_line) {
  // UpdatePathBoundWithBuffer(idx, left_bound, right_bound, path_boundaries);
  double new_l_min = std::fmax(std::get<1>((*path_boundaries)[idx]), right_bound);
  double new_l_max = std::fmin(std::get<2>((*path_boundaries)[idx]), left_bound);

  std::get<1>((*path_boundaries)[idx]) = new_l_min;
  std::get<2>((*path_boundaries)[idx]) = new_l_max;

  *center_line = (std::get<1>((*path_boundaries)[idx]) +
                  std::get<2>((*path_boundaries)[idx])) /
                  2.0;
  return true;
}

} // namespace planning
} // namespace deepway