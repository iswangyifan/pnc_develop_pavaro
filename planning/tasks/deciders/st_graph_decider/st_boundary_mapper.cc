/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/tasks/deciders/st_graph_decider/st_boundary_mapper.h"

#include <vector>
#include <string>

#include "pnc_point.pb.h"
#include "common/truck_config/truck_config_provider.h"

namespace {
  constexpr double kDoubleEpsilon = 1.0e-6;
  constexpr double kMinSampleDistance = 3.0;
}

namespace deepway {
namespace planning {

using TrajectoryPoint = pnc::TrajectoryPoint;
using SLPoint = pnc::SLPoint;
using PathPoint = pnc::PathPoint;
using Box2d = pnc::Box2d;

StBoundaryMapper::StBoundaryMapper(
    StGraphDeciderConfig st_graph_decider_config,
    ReferenceLineInfo* const reference_line_info, 
    Frame* const frame)
    : st_graph_config_(st_graph_decider_config),
      reference_line_info_(reference_line_info), 
      frame_(frame) {
      path_data_ = reference_line_info_->path_data();
      truck_config_ = pnc::TruckConfigProvider::GetConfig();
    }

bool StBoundaryMapper::MapObstaclesToSTBoundaries() {
  if (path_data_.TotalLength() < 1e-3) {
    AERROR << "path data length is too short.";
    return false;
  }
  if (path_data_.planned_path().size() < 2) {
    AERROR << "Number of path points is too few. ";
    return false;
  }
  double min_stop_obs_s = std::numeric_limits<double>::max();
  std::string nearest_stop_obs_id;
  std::vector<std::string> stop_obstacle_ids;
  PathDecision* path_decision = reference_line_info_->path_decision();
  for (const auto* ptr_obstacle_item : path_decision->obstacles().Items()) {
    Obstacle* ptr_obstacle = path_decision->Find(ptr_obstacle_item->id());
    CHECK(ptr_obstacle != nullptr);
    if (!ptr_obstacle->HasLongitudinalDecision()) {
      ComputeSTBoundary(ptr_obstacle);
      continue;
    }
    const ObjectDecisionType& decision = ptr_obstacle->longitudinal_decision();
    if (decision.has_stop()) {
      stop_obstacle_ids.push_back(ptr_obstacle->id());
      if (IsDangerousStopObs(ptr_obstacle)) {
        double stop_s = ptr_obstacle->st_boundary().min_s();
        if (stop_s < min_stop_obs_s) {
          min_stop_obs_s = stop_s;
          nearest_stop_obs_id = ptr_obstacle->id();
        }  
      }
    } else {
      GenerateEmptyStBoundary(ptr_obstacle);
    }
  }
  //update non closest stop obstacles st_boundary
  if (!stop_obstacle_ids.empty()) {
    for(const auto& obs_id : stop_obstacle_ids){
      Obstacle* ptr_stop_obs = path_decision->Find(obs_id);
      if (!nearest_stop_obs_id.empty() && obs_id == nearest_stop_obs_id) {
        continue;
      }
      ObjectDecisionType ignore_decision;
      ignore_decision.mutable_ignore();
      ptr_stop_obs->set_longitudinal_decision(ignore_decision);
      if (!ptr_stop_obs->st_boundary().IsEmpty()) {
        GenerateEmptyStBoundary(ptr_stop_obs);
      }
    }
  }
  return true;
}

void StBoundaryMapper::ComputeSTBoundary(Obstacle* ptr_obstacle) {
  std::vector<STPoint> upper_st_points;
  std::vector<STPoint> lower_st_points;
  if (!GetOverlapBoundaryPoints(path_data_.planned_path(), ptr_obstacle,
                                &upper_st_points, &lower_st_points)) {
    AERROR << "Failed get overlap boundary points";
  }
  STBoundary st_boundary = STBoundary::CreateInstance(
      lower_st_points, upper_st_points);
  st_boundary.set_id(ptr_obstacle->id());
  ptr_obstacle->set_st_boundary(st_boundary);
  return;
}

bool StBoundaryMapper::IsDangerousStopObs(Obstacle* ptr_obstacle) {
  double init_s = path_data_.planned_path().front().s();
  double end_s = path_data_.planned_path().back().s();
  double distance = 0.0;
  const pnc::Box2d& obs_box = ptr_obstacle->bounding_box();
  std::vector<STPoint> upper_st_points;
  std::vector<STPoint> lower_st_points;
  if (ptr_obstacle->HasTrajectory()) {
    AERROR << "obstacle is not static";
    return false;
  }
  for (double pt_s = init_s; pt_s <= end_s; pt_s += distance) {
    if (pt_s > st_graph_config_.max_planning_distance()) {
      break;
    }
    pnc::PathPoint path_point = path_data_.GetPathPointByS(pt_s);
    pt_s = path_point.s();
    distance = CalculateDistance(path_point, obs_box);
    ADEBUG << "The distance between path_point and obs_obs is : " << distance; 
    if (distance <= kDoubleEpsilon) {
      double lower_s = std::max(0.0, pt_s);
      ADEBUG << "stop obs:" << ptr_obstacle->id() 
             << "st_graph lower_s is " << lower_s;
      double upper_s = pt_s + obs_box.length();
      upper_s = std::min(st_graph_config_.max_planning_distance(), upper_s);
      ADEBUG << "stop obs: " << ptr_obstacle->id() 
             <<"st_graph upper_s is: " << upper_s;
      lower_st_points.emplace_back(lower_s, 0.0);
      lower_st_points.emplace_back(lower_s, st_graph_config_.total_time());
      upper_st_points.emplace_back(upper_s, 0.0);
      upper_st_points.emplace_back(upper_s, st_graph_config_.total_time());
      break;
    } 
    distance = std::max(distance, kMinSampleDistance);
  }
  STBoundary st_boundary = STBoundary::CreateInstance(
      lower_st_points, upper_st_points);
  st_boundary.set_id(ptr_obstacle->id());
  ptr_obstacle->set_st_boundary(st_boundary);

  return (lower_st_points.size() > 1 && upper_st_points.size() > 1);;
}

void StBoundaryMapper::GenerateEmptyStBoundary(Obstacle* ptr_obstacle) {
  std::vector<STPoint> upper_st_points;
  std::vector<STPoint> lower_st_points;
  STBoundary st_boundary = STBoundary::CreateInstance(
      lower_st_points, upper_st_points);
  st_boundary.set_id(ptr_obstacle->id());
  ptr_obstacle->set_st_boundary(st_boundary);
}

bool StBoundaryMapper::GetOverlapBoundaryPoints(
    const std::vector<pnc::PathPoint>& planned_path, 
    Obstacle* ptr_obstacle, 
    std::vector<STPoint>* upper_st_points, 
    std::vector<STPoint>* lower_st_points) {
 
  if (!ptr_obstacle->HasTrajectory()) {
    AERROR << "obs: " << ptr_obstacle->id() << "is static obs";
    // double init_s = planned_path.front().s();
    // double end_s = planned_path.back().s();
    // double distance = 0.0;
    // const pnc::Box2d& obs_box = ptr_obstacle->bounding_box();
    // for (double pt_s = init_s; pt_s <= end_s; pt_s += distance) {
    //   if (pt_s > st_graph_config_.max_planning_distance()) {
    //     break;
    //   }
    //   const pnc::PathPoint path_point = path_data_.GetPathPointByS(pt_s);
    //   pt_s = path_point.s();
    //   distance = CalculateDistance(path_point, obs_box);
    //   if (distance <= kDoubleEpsilon) {
    //     double lower_s = pt_s - 
    //                      truck_config_.tractor_config().wheel_base()-
    //                      truck_config_.tractor_config().front_overhang_length();
    //     lower_s = std::max(0.0, lower_s);
    //     double upper_s = pt_s + obs_box.length();
    //     upper_s = std::min(st_graph_config_.max_planning_distance(), upper_s);

    //     lower_st_points->emplace_back(lower_s, 0.0);
    //     lower_st_points->emplace_back(lower_s, st_graph_config_.total_time());
    //     upper_st_points->emplace_back(upper_s, 0.0);
    //     upper_st_points->emplace_back(upper_s, st_graph_config_.total_time());
    //     break;
    //   }
    //   distance = std::max(distance, kMinSampleDistance);
     
  } else {
      pnc::Trajectory obs_trajectory = ptr_obstacle->trajectory();
      for (int i = 0; i < obs_trajectory.trajectory_point_size(); ++i) {
        const auto& obs_trajectory_point = obs_trajectory.trajectory_point(i);
        double traj_point_time = obs_trajectory_point.relative_time();
        if (traj_point_time < -1.0) {
          continue;
        }
        //TODO: get projection of obs trajectory point in planned path
        
        pnc::Box2d obs_box = ptr_obstacle->GetBoundingBox(obs_trajectory_point);
        double init_s = planned_path.front().s();
        double end_s = planned_path.back().s();
        double distance = 0.0;
        for (double pt_s = init_s; pt_s <= end_s; pt_s += distance) {
          if (pt_s > st_graph_config_.max_planning_distance()) {
            break;
          }
          const pnc::PathPoint path_point = path_data_.GetPathPointByS(pt_s);
          pt_s = path_point.s();
          distance = CalculateDistance(path_point, obs_box);
          ADEBUG << "The distance between path_point_s: "<< pt_s 
                 <<" and obs id: " << ptr_obstacle->id() 
                 <<" 's trajectory point: " << i << " is: " << distance; 
          if (distance <= kDoubleEpsilon) {
            bool find_low = false;
            bool find_up = false;
            const double backward_distance = -kMinSampleDistance;
            const double forward_distance = 
                truck_config_.tractor_config().length() + 
                truck_config_.tractor_config().width() + 
                truck_config_.trailer_config().length() + 
                truck_config_.trailer_config().width();
            const double fine_tuning_step_length = 0.1;
            double lower_s = std::max(0.0, pt_s + backward_distance);
            double upper_s = std::min(
                st_graph_config_.max_planning_distance(), pt_s + forward_distance);
            while (lower_s < upper_s) {
              if (find_low && find_up) {
                break;
              }
              if (!find_low) {
                const auto& path_point = path_data_.GetPathPointByS(lower_s);
                if(CheckOverlap(path_point, &obs_box)) {
                  lower_s -= fine_tuning_step_length;
                } else {
                  find_low = true;
                }
              }
              if (!find_up) {
                const auto& path_point = path_data_.GetPathPointByS(upper_s);
                if(CheckOverlap(path_point, &obs_box)) {
                  upper_s += fine_tuning_step_length;
                } else {
                  find_up = true;
                }
              }
            }
            if (find_low && find_up) {
              lower_st_points->emplace_back(lower_s, traj_point_time);
              ADEBUG << "obs st_graph lower st point info: "
                     << "lower_s: " << lower_s
                     << " lower_t: " << traj_point_time;
              upper_st_points->emplace_back(upper_s, traj_point_time);
              ADEBUG << "obs st_graph upper st point info: "
                     << "upper_s: " << upper_s
                     << " upper_t: " << traj_point_time;
            }
            break;
          }
          distance = std::max(distance, kMinSampleDistance);
        }
      } 
  }
  return (lower_st_points->size() > 1 && upper_st_points->size() > 1);
}

double StBoundaryMapper::CalculateDistance(
    const pnc::PathPoint& path_point, const pnc::Box2d& obs_box) {
  double l_buffer = st_graph_config_.boundary_buffer_l();
  pnc::Box2d tractor_box = GenerateTractorBox(path_point, l_buffer);
  pnc::Box2d trailer_box = GenerateTrailerBox(path_point, l_buffer);
  double dis_tractor = Box2d::AccurateDistance(tractor_box, obs_box);
  double dis_trailer = Box2d::AccurateDistance(trailer_box, obs_box);
  return std::min(dis_tractor, dis_trailer);
}

bool StBoundaryMapper::CheckOverlap(const pnc::PathPoint& path_point, 
                                    pnc::Box2d* const obs_box) {
  double l_buffer = st_graph_config_.boundary_buffer_l();
  pnc::Box2d tractor_box = GenerateTractorBox(path_point, l_buffer);
  pnc::Box2d trailer_box = GenerateTrailerBox(path_point, l_buffer);
  return obs_box->IsOverlap(tractor_box) || obs_box->IsOverlap(trailer_box);
}

//calcuate tractor's box
pnc::Box2d StBoundaryMapper::GenerateTractorBox(
    const pnc::PathPoint& path_point, double l_buffer) {
  double l = truck_config_.tractor_config().back_edge_to_center() - 
      truck_config_.tractor_config().back_overhang_length();
  double center_x = path_point.x() + cos(path_point.theta()) * l;
  double center_y = path_point.y() + sin(path_point.theta()) * l;

  return pnc::Box2d(center_x, center_y, path_point.theta(), 
               truck_config_.tractor_config().length(), 
               truck_config_.tractor_config().width() + l_buffer);
}

// calcuate trailer's box
pnc::Box2d StBoundaryMapper::GenerateTrailerBox(
    const pnc::PathPoint& path_point, double l_buffer) {
  double l = truck_config_.tractor_rear_axle_to_hitch();
  double hitch_x = path_point.x() - cos(path_point.theta()) * l;
  double hitch_y = path_point.y() - sin(path_point.theta()) * l;
  
  l = truck_config_.trailer_config().front_edge_to_center() - 
      truck_config_.trailer_config().front_overhang_length();
  double center_x = hitch_x - cos(path_point.theta_sub()) * l;
  double center_y = hitch_y - sin(path_point.theta_sub()) * l;

  return pnc::Box2d(center_x, center_y, path_point.theta_sub(),
               truck_config_.trailer_config().length(), 
               truck_config_.trailer_config().width() + l_buffer);
}

} // namespace planning
} // namespace deepway

