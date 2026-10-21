/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/optimizers/multi_candi_traj_optimizer/visualization/debug_visualization.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "common/frame/frame.h"
#include "common/logger/logger.h"
#include "common/truck_config/truck_config_provider.h"
#include "eudm.pb.h"
#include "planning.pb.h"

namespace deepway {
namespace planning {

void DrawEudmMctoDebugInfo(
    const std::shared_ptr<PlanningInternal>& internal,
    const std::vector<State>& optimized_states,
    const Frame* frame,
    const std::string& mcto_label) {
  if (!internal) {
    return;
  }
  pnc::Debug* const debug_info = internal->mutable_debug_info();
  if (debug_info == nullptr) {
    return;
  }

  // --- Get EUDM #1 trajectory from frame ---
  const EudmData* eudm_data = frame ? frame->eudm_data() : nullptr;
  const EudmTrajectory* eudm_top_traj = nullptr;
  std::string eudm_top_label;
  if (eudm_data && eudm_data->opt_future_size() > 0) {
    int best_idx = 0;
    double best_cost = std::numeric_limits<double>::max();
    for (int i = 0; i < eudm_data->opt_future_size(); ++i) {
      if (std::isfinite(eudm_data->opt_future(i).cost()) &&
          eudm_data->opt_future(i).cost() < best_cost) {
        best_cost = eudm_data->opt_future(i).cost();
        best_idx = i;
      }
    }
    const auto& future = eudm_data->opt_future(best_idx);
    if (future.realized_scenarios_size() > 0) {
      eudm_top_traj = &future.realized_scenarios(0).ego_trajectory();
      const auto& seq = future.action_sequence();
      eudm_top_label = EudmLatAction_Name(seq.main_lat_action()) + "/" +
                       EudmLonAction_Name(seq.main_lon_action());
    }
  }

  // Compute XY bounds from EUDM #1 and MCTO best trajectories
  double x_min = std::numeric_limits<double>::max();
  double x_max = -std::numeric_limits<double>::max();
  double y_min = std::numeric_limits<double>::max();
  double y_max = -std::numeric_limits<double>::max();

  if (eudm_top_traj) {
    for (const auto& pt : *eudm_top_traj) {
      const double x = pt.path_point().x();
      const double y = pt.path_point().y();
      if (std::isfinite(x) && std::isfinite(y)) {
        x_min = std::fmin(x_min, x);
        x_max = std::fmax(x_max, x);
        y_min = std::fmin(y_min, y);
        y_max = std::fmax(y_max, y);
      }
    }
  }
  for (const auto& state : optimized_states) {
    if (std::isfinite(state(0)) && std::isfinite(state(1))) {
      x_min = std::fmin(x_min, state(0));
      x_max = std::fmax(x_max, state(0));
      y_min = std::fmin(y_min, state(1));
      y_max = std::fmax(y_max, state(1));
    }
  }

  // Create eudm-mcto chart
  pnc::Chart* chart = debug_info->add_charts();
  chart->set_title("eudm-mcto");
  chart->mutable_options()->mutable_x()->set_min(x_min - 5.0);
  chart->mutable_options()->mutable_x()->set_max(x_max + 5.0);
  chart->mutable_options()->mutable_x()->set_label_string("x(m)");
  chart->mutable_options()->mutable_y()->set_min(std::fmin(-1.0, y_min - 3.0));
  chart->mutable_options()->mutable_y()->set_max(std::fmax(1.0, y_max + 3.0));
  chart->mutable_options()->mutable_y()->set_label_string("y(m)");

  // Add ego vehicle rectangle to control y-axis range
  if (frame) {
    const auto& planning_start = frame->planning_start_point();
    const double ego_x = planning_start.path_point().x();
    const double ego_y = planning_start.path_point().y();
    const double ego_theta = planning_start.path_point().theta();
    
    const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
    const double ego_length = truck_config.tractor_config().length();
    const double ego_width = truck_config.tractor_config().width();
    
    // Calculate rectangle corners (relative to vehicle center)
    const double half_length = ego_length / 2.0;
    const double half_width = ego_width / 2.0;
    
    // Four corners in vehicle frame
    std::vector<std::pair<double, double>> corners = {
      {half_length, half_width},   // front-left
      {half_length, -half_width},  // front-right
      {-half_length, -half_width}, // rear-right
      {-half_length, half_width}   // rear-left
    };
    
    // Transform corners to global frame
    pnc::Polygon* ego_rect = chart->add_polygon();
    ego_rect->set_label("");  // Empty label to hide from legend
    (*ego_rect->mutable_properties())["fillColor"] = "none";
    (*ego_rect->mutable_properties())["borderColor"] = "k";  // black
    (*ego_rect->mutable_properties())["borderWidth"] = "1";
    
    for (const auto& corner : corners) {
      const double local_x = corner.first;
      const double local_y = corner.second;
      // Rotate and translate
      const double global_x = ego_x + local_x * std::cos(ego_theta) - local_y * std::sin(ego_theta);
      const double global_y = ego_y + local_x * std::sin(ego_theta) + local_y * std::cos(ego_theta);
      
      pnc::Point2D* pt = ego_rect->add_point();
      pt->set_x(global_x);
      pt->set_y(global_y);
    }
  }

  // EUDM #1 coarse trajectory (blue, dashed) — always from raw EUDM data
  pnc::Line* line_eudm = chart->add_line();
  line_eudm->set_label("eudm_#1_" + eudm_top_label);
  (*line_eudm->mutable_properties())["color"] = "b";
  (*line_eudm->mutable_properties())["linestyle"] = "dashed";
  int eudm_pt_count = 0;
  if (eudm_top_traj) {
    for (const auto& pt : *eudm_top_traj) {
      const double x = pt.path_point().x();
      const double y = pt.path_point().y();
      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      pnc::Point2D* point2d = line_eudm->add_point();
      point2d->set_x(x);
      point2d->set_y(y);
      ++eudm_pt_count;
    }
  }

  // MCTO best optimized trajectory (red)
  pnc::Line* line_mcto = chart->add_line();
  // Extract behavior part from mcto_label (e.g., "eudm#0_LANE_KEEPING/MODERATE" -> "LANE_KEEPING/MODERATE")
  std::string behavior_label = mcto_label;
  size_t underscore_pos = mcto_label.find('_');
  if (underscore_pos != std::string::npos) {
    behavior_label = mcto_label.substr(underscore_pos + 1);
  }
  line_mcto->set_label("mcto_#1_" + behavior_label);
  (*line_mcto->mutable_properties())["color"] = "r";
  for (const auto& state : optimized_states) {
    if (!std::isfinite(state(0)) || !std::isfinite(state(1))) {
      continue;
    }
    pnc::Point2D* point2d = line_mcto->add_point();
    point2d->set_x(state(0));
    point2d->set_y(state(1));
  }

  ADEBUG << "[MultiCandiOpt] Drew eudm-mcto chart with "
         << eudm_pt_count << " EUDM #1 points and "
         << optimized_states.size() << " MCTO points.";
}

void DrawEudmTopCandidatesDebugInfo(
    const std::shared_ptr<PlanningInternal>& internal,
    const Frame* frame,
    int top_n) {
  if (!internal) {
    return;
  }
  pnc::Debug* const debug_info = internal->mutable_debug_info();
  if (debug_info == nullptr) {
    return;
  }

  const EudmData* eudm_data = frame ? frame->eudm_data() : nullptr;
  if (!eudm_data || eudm_data->opt_future_size() == 0) {
    ADEBUG << "[MultiCandiOpt] No EUDM data for top-candidates chart.";
    return;
  }

  // Collect opt_futures sorted by cost (ascending)
  struct RankedFuture {
    int index;
    double cost;
  };
  std::vector<RankedFuture> ranked;
  ranked.reserve(eudm_data->opt_future_size());
  for (int i = 0; i < eudm_data->opt_future_size(); ++i) {
    if (std::isfinite(eudm_data->opt_future(i).cost())) {
      ranked.push_back({i, eudm_data->opt_future(i).cost()});
    }
  }
  std::sort(ranked.begin(), ranked.end(),
            [](const RankedFuture& a, const RankedFuture& b) {
              return a.cost < b.cost;
            });

  const int actual_top_n = std::min(top_n, static_cast<int>(ranked.size()));
  if (actual_top_n == 0) {
    return;
  }

  // Compute XY bounds from top N EUDM trajectories
  double x_min = std::numeric_limits<double>::max();
  double x_max = -std::numeric_limits<double>::max();
  double y_min = std::numeric_limits<double>::max();
  double y_max = -std::numeric_limits<double>::max();

  for (int rank = 0; rank < actual_top_n; ++rank) {
    const auto& future = eudm_data->opt_future(ranked[rank].index);
    if (future.realized_scenarios_size() == 0) continue;
    for (const auto& pt : future.realized_scenarios(0).ego_trajectory()) {
      const double x = pt.path_point().x();
      const double y = pt.path_point().y();
      if (std::isfinite(x) && std::isfinite(y)) {
        x_min = std::fmin(x_min, x);
        x_max = std::fmax(x_max, x);
        y_min = std::fmin(y_min, y);
        y_max = std::fmax(y_max, y);
      }
    }
  }

  // Create eudm chart
  pnc::Chart* chart = debug_info->add_charts();
  chart->set_title("eudm");
  chart->mutable_options()->mutable_x()->set_min(x_min - 5.0);
  chart->mutable_options()->mutable_x()->set_max(x_max + 5.0);
  chart->mutable_options()->mutable_x()->set_label_string("x(m)");
  chart->mutable_options()->mutable_y()->set_min(std::fmin(-1.0, y_min - 3.0));
  chart->mutable_options()->mutable_y()->set_max(std::fmax(1.0, y_max + 3.0));
  chart->mutable_options()->mutable_y()->set_label_string("y(m)");

  // Add ego vehicle rectangle to control y-axis range
  if (frame) {
    const auto& planning_start = frame->planning_start_point();
    const double ego_x = planning_start.path_point().x();
    const double ego_y = planning_start.path_point().y();
    const double ego_theta = planning_start.path_point().theta();
    
    const auto& truck_config = pnc::TruckConfigProvider::GetConfig();
    const double ego_length = truck_config.tractor_config().length();
    const double ego_width = truck_config.tractor_config().width();
    
    // Calculate rectangle corners (relative to vehicle center)
    const double half_length = ego_length / 2.0;
    const double half_width = ego_width / 2.0;
    
    // Four corners in vehicle frame
    std::vector<std::pair<double, double>> corners = {
      {half_length, half_width},   // front-left
      {half_length, -half_width},  // front-right
      {-half_length, -half_width}, // rear-right
      {-half_length, half_width}   // rear-left
    };
    
    // Transform corners to global frame
    pnc::Polygon* ego_rect = chart->add_polygon();
    ego_rect->set_label("");  // Empty label to hide from legend
    (*ego_rect->mutable_properties())["fillColor"] = "none";
    (*ego_rect->mutable_properties())["borderColor"] = "k";  // black
    (*ego_rect->mutable_properties())["borderWidth"] = "1";
    
    for (const auto& corner : corners) {
      const double local_x = corner.first;
      const double local_y = corner.second;
      // Rotate and translate
      const double global_x = ego_x + local_x * std::cos(ego_theta) - local_y * std::sin(ego_theta);
      const double global_y = ego_y + local_x * std::sin(ego_theta) + local_y * std::cos(ego_theta);
      
      pnc::Point2D* pt = ego_rect->add_point();
      pt->set_x(global_x);
      pt->set_y(global_y);
    }
  }

  // Colors for top N trajectories (only red, green, blue)
  const std::vector<std::string> colors = {"r", "g", "b"};

  // Add top N EUDM raw trajectories (all dashed)
  for (int rank = 0; rank < actual_top_n; ++rank) {
    const auto& future = eudm_data->opt_future(ranked[rank].index);
    if (future.realized_scenarios_size() == 0) continue;
    const auto& seq = future.action_sequence();
    std::string action_label = EudmLatAction_Name(seq.main_lat_action()) + "/" +
                               EudmLonAction_Name(seq.main_lon_action());

    pnc::Line* line = chart->add_line();
    line->set_label("#" + std::to_string(rank + 1) + " " + action_label);
    const std::string& color = colors[rank % colors.size()];
    (*line->mutable_properties())["color"] = color;
    (*line->mutable_properties())["linestyle"] = "dashed";

    for (const auto& pt : future.realized_scenarios(0).ego_trajectory()) {
      const double x = pt.path_point().x();
      const double y = pt.path_point().y();
      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      pnc::Point2D* point2d = line->add_point();
      point2d->set_x(x);
      point2d->set_y(y);
    }
  }

  ADEBUG << "[MultiCandiOpt] Drew eudm chart with top " << actual_top_n
         << " EUDM futures out of " << eudm_data->opt_future_size() << " total.";
}

void DrawMctoDebugInfo(
    const std::shared_ptr<PlanningInternal>& internal,
    const std::vector<State>& optimized_states,
    std::shared_ptr<ReferenceLineInfo> const reference_line_info,
    const std::vector<ConstraintProjection::StepBoundInfo>& step_bounds,
    const std::vector<ConstraintProjection::ObstacleBoundInfo>& obstacle_bounds,
    double time_step) {
  if (!internal || reference_line_info == nullptr) {
    return;
  }
  pnc::Debug* const debug_info = internal->mutable_debug_info();
  if (debug_info == nullptr) {
    return;
  }

  // Compute XY bounds from optimized trajectory
  double x_min = std::numeric_limits<double>::max();
  double x_max = -std::numeric_limits<double>::max();
  double y_min = std::numeric_limits<double>::max();
  double y_max = -std::numeric_limits<double>::max();

  for (const auto& state : optimized_states) {
    if (std::isfinite(state(0)) && std::isfinite(state(1))) {
      x_min = std::fmin(x_min, state(0));
      x_max = std::fmax(x_max, state(0));
      y_min = std::fmin(y_min, state(1));
      y_max = std::fmax(y_max, state(1));
    }
  }

  // Expand bounds to include obstacle polygons
  for (const auto& obs : obstacle_bounds) {
    for (const auto& polygon : obs.polygons_per_step) {
      for (const auto& vertex : polygon) {
        if (std::isfinite(vertex(0)) && std::isfinite(vertex(1))) {
          x_min = std::fmin(x_min, vertex(0));
          x_max = std::fmax(x_max, vertex(0));
          y_min = std::fmin(y_min, vertex(1));
          y_max = std::fmax(y_max, vertex(1));
        }
      }
    }
  }

  // Create mcto chart
  pnc::Chart* chart = debug_info->add_charts();
  chart->set_title("mcto");
  chart->mutable_options()->mutable_x()->set_min(x_min - 5.0);
  chart->mutable_options()->mutable_x()->set_max(x_max + 5.0);
  chart->mutable_options()->mutable_x()->set_label_string("x(m)");
  chart->mutable_options()->mutable_y()->set_min(y_min - 3.0);
  chart->mutable_options()->mutable_y()->set_max(y_max + 3.0);
  chart->mutable_options()->mutable_y()->set_label_string("y(m)");

  // Draw obstacle boundaries as polygons
  // Draw t=0 with solid line, every 0.5s with dashed line
  if (!obstacle_bounds.empty()) {
    ADEBUG << "[MultiCandiOpt] Drawing " << obstacle_bounds.size() << " obstacles";
    const std::vector<std::string> obs_colors = {"r", "g", "b"};
    const double dt = time_step;
    int color_idx = 0;
    for (const auto& obs : obstacle_bounds) {
      if (obs.polygons_per_step.empty()) continue;
      
      const std::string& base_color = obs_colors[color_idx % obs_colors.size()];
      
      for (size_t step = 0; step < obs.polygons_per_step.size(); ++step) {
        const double time = step * dt;
        const auto& polygon = obs.polygons_per_step[step];
        if (polygon.empty()) continue;
        
        // Only draw t=0, t=0.5s, t=1.0s, t=1.5s, etc.
        const bool is_key_time = (std::abs(time) < 1e-6) || 
                                  (std::abs(time - std::round(time * 2) / 2) < 1e-6 && time > 0.1);
        if (!is_key_time) continue;
        
        pnc::Polygon* poly = chart->add_polygon();
        // Label format: obs_<id> (only show once per obstacle)
        poly->set_label(step == 0 ? "obs_" + obs.obstacle_id : "");
        // Use transparent fill with colored border
        (*poly->mutable_properties())["fillColor"] = "rgba(0,0,0,0)";  // transparent fill
        (*poly->mutable_properties())["borderColor"] = base_color;
        (*poly->mutable_properties())["borderWidth"] = "2";
        
        // t=0: solid line, others: dashed line
        if (std::abs(time) < 1e-6) {
          // No borderDash for solid line
        } else {
          (*poly->mutable_properties())["borderDash"] = "5,5";  // dashed
        }
        
        for (const auto& vertex : polygon) {
          if (!std::isfinite(vertex(0)) || !std::isfinite(vertex(1))) continue;
          pnc::Point2D* pt = poly->add_point();
          pt->set_x(vertex(0));
          pt->set_y(vertex(1));
        }
        // Close the polygon
        if (!polygon.empty()) {
          pnc::Point2D* pt = poly->add_point();
          pt->set_x(polygon.front()(0));
          pt->set_y(polygon.front()(1));
        }
      }
      
      ++color_idx;
    }
  }

  // MCTO optimized trajectory (red)
  pnc::Line* line_mcto = chart->add_line();
  line_mcto->set_label("mcto_optimal");
  (*line_mcto->mutable_properties())["color"] = "r";
  for (const auto& state : optimized_states) {
    if (!std::isfinite(state(0)) || !std::isfinite(state(1))) {
      continue;
    }
    pnc::Point2D* point2d = line_mcto->add_point();
    point2d->set_x(state(0));
    point2d->set_y(state(1));
  }

  // Draw lane boundaries from step_bounds (green, dashed)
  if (!step_bounds.empty()) {
    ADEBUG << "[MultiCandiOpt] Using step_bounds for visualization, size: " 
           << step_bounds.size();

    // Get reference line points for distance-based filtering
    const auto& ref_points = reference_line_info->reference_line().reference_points();
    
    if (!ref_points.empty()) {
      ADEBUG << "[MultiCandiOpt] Reference line has " << ref_points.size() 
             << " points, from (" << ref_points.front().x() << ", " << ref_points.front().y()
             << ") to (" << ref_points.back().x() << ", " << ref_points.back().y() << ")";
    }
    
    pnc::Line* line_lane_lower = chart->add_line();
    line_lane_lower->set_label("lane_bound");
    (*line_lane_lower->mutable_properties())["color"] = "b";
    (*line_lane_lower->mutable_properties())["linestyle"] = "dashed";

    pnc::Line* line_lane_upper = chart->add_line();
    (*line_lane_upper->mutable_properties())["color"] = "b";
    (*line_lane_upper->mutable_properties())["linestyle"] = "dashed";

    pnc::Line* line_road_lower = chart->add_line();
    line_road_lower->set_label("road_bound");
    (*line_road_lower->mutable_properties())["color"] = "b";

    pnc::Line* line_road_upper = chart->add_line();
    (*line_road_upper->mutable_properties())["color"] = "b";

    for (size_t i = 0; i < step_bounds.size() && i < optimized_states.size(); ++i) {
      const auto& bound = step_bounds[i];
      if (!bound.has_bound) continue;

      const double px = bound.proj_point(0);
      const double py = bound.proj_point(1);
      const double nx = bound.n(0);
      const double ny = bound.n(1);
      
      // Compute n·proj_point for converting half-plane bounds to Cartesian
      const double n_dot_proj = nx * px + ny * py;
      
      // Check if road width is reasonable
      // road_hi - road_lo represents the road width
      // When there's no valid road boundary, this value becomes abnormally large
      const double road_width = bound.road_hi - bound.road_lo;
      constexpr double kMaxRoadWidth = 10.0;  // meters, normal road width is 3.5-4m
      if (road_width > kMaxRoadWidth) {
        // Skip road bound visualization for this step
        // But still draw lane bound if it's reasonable
        const double lane_width = bound.hi - bound.lo;
        if (lane_width <= kMaxRoadWidth) {
          // Lane bounds: proj_point + n * (bound - n·proj_point)
          double lane_lower_x = px + nx * (bound.lo - n_dot_proj);
          double lane_lower_y = py + ny * (bound.lo - n_dot_proj);
          pnc::Point2D* pt_lane_lower = line_lane_lower->add_point();
          pt_lane_lower->set_x(lane_lower_x);
          pt_lane_lower->set_y(lane_lower_y);

          double lane_upper_x = px + nx * (bound.hi - n_dot_proj);
          double lane_upper_y = py + ny * (bound.hi - n_dot_proj);
          pnc::Point2D* pt_lane_upper = line_lane_upper->add_point();
          pt_lane_upper->set_x(lane_upper_x);
          pt_lane_upper->set_y(lane_upper_y);
        }
        continue;
      }

      // Lane bounds: proj_point + n * (bound - n·proj_point)
      double lane_lower_x = px + nx * (bound.lo - n_dot_proj);
      double lane_lower_y = py + ny * (bound.lo - n_dot_proj);
      pnc::Point2D* pt_lane_lower = line_lane_lower->add_point();
      pt_lane_lower->set_x(lane_lower_x);
      pt_lane_lower->set_y(lane_lower_y);

      double lane_upper_x = px + nx * (bound.hi - n_dot_proj);
      double lane_upper_y = py + ny * (bound.hi - n_dot_proj);
      pnc::Point2D* pt_lane_upper = line_lane_upper->add_point();
      pt_lane_upper->set_x(lane_upper_x);
      pt_lane_upper->set_y(lane_upper_y);

      // Road bounds
      double road_lower_x = px + nx * (bound.road_lo - n_dot_proj);
      double road_lower_y = py + ny * (bound.road_lo - n_dot_proj);
      pnc::Point2D* pt_road_lower = line_road_lower->add_point();
      pt_road_lower->set_x(road_lower_x);
      pt_road_lower->set_y(road_lower_y);

      double road_upper_x = px + nx * (bound.road_hi - n_dot_proj);
      double road_upper_y = py + ny * (bound.road_hi - n_dot_proj);
      pnc::Point2D* pt_road_upper = line_road_upper->add_point();
      pt_road_upper->set_x(road_upper_x);
      pt_road_upper->set_y(road_upper_y);
    }
  } else {
    ADEBUG << "[MultiCandiOpt] step_bounds is empty, no constraint visualization";
  }

  // Reference line (cyan, dotted)
  {
    pnc::Line* line_ref = chart->add_line();
    line_ref->set_label("reference_line");
    (*line_ref->mutable_properties())["color"] = "g";
    (*line_ref->mutable_properties())["linestyle"] = "dotted";

    const auto& ref_points = reference_line_info->reference_line().reference_points();
    for (const auto& pt : ref_points) {
      pnc::Point2D* point2d = line_ref->add_point();
      point2d->set_x(pt.x());
      point2d->set_y(pt.y());
    }
  }

  ADEBUG << "[MultiCandiOpt] Drew mcto chart with " << optimized_states.size()
         << " optimized trajectory points, " << step_bounds.size()
         << " step bounds, " << obstacle_bounds.size() << " obstacles.";
}

}  // namespace planning
}  // namespace deepway
