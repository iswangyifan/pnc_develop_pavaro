/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_LOCAL_VIEW_H_
#define PLANNING_COMMON_LOCAL_VIEW_H_

#include <memory>
#include <shared_mutex>

#include "chassis.pb.h"
#include "em_lane.pb.h"
#include "localization.pb.h"
#include "prediction_obstacle.pb.h"
#include "routing.pb.h"
#include "trailer_detection.pb.h"

namespace deepway {
namespace planning {

static std::shared_mutex prediction_obstacles_mutex;
static std::shared_mutex chassis_info_brake_mutex;
static std::shared_mutex chassis_info_throttle_mutex;
static std::shared_mutex chassis_info_steer_mutex;
static std::shared_mutex chassis_info_vehiclespeed_mutex;
static std::shared_mutex chassis_info_vehiclebody_mutex;
static std::shared_mutex chassis_info_gearbox_mutex;
static std::shared_mutex localization_mutex;
static std::shared_mutex global_localization_mutex;
static std::shared_mutex trailer_detection_mutex;
static std::shared_mutex em_lanes_mutex;
static std::shared_mutex routing_mutex;

struct LocalView {
  std::shared_ptr<pnc::PredictionObstacles> prediction_obstacles;
  std::shared_ptr<pnc::ChassisInfo> chassis_info;
  std::shared_ptr<pnc::Localization> localization;
  std::shared_ptr<pnc::Localization> global_localization;
  std::shared_ptr<pnc::TrailerDetection> trailer_detection;
  std::shared_ptr<pnc::EmLanes> em_lanes;
  std::shared_ptr<pnc::Routing> routing;

  LocalView& operator=(const LocalView& local_view_) {
    if (local_view_.prediction_obstacles) {
      std::shared_lock<std::shared_mutex> lock(
          deepway::planning::prediction_obstacles_mutex);
      this->prediction_obstacles = std::make_shared<pnc::PredictionObstacles>(
          *(local_view_.prediction_obstacles));
    }
    if (local_view_.chassis_info) {
      std::shared_lock<std::shared_mutex> lock1(
          deepway::planning::chassis_info_brake_mutex);
      std::shared_lock<std::shared_mutex> lock2(
          deepway::planning::chassis_info_throttle_mutex);
      std::shared_lock<std::shared_mutex> lock3(
          deepway::planning::chassis_info_steer_mutex);
      std::shared_lock<std::shared_mutex> lock4(
          deepway::planning::chassis_info_vehiclespeed_mutex);
      std::shared_lock<std::shared_mutex> lock5(
          deepway::planning::chassis_info_vehiclebody_mutex);
      std::shared_lock<std::shared_mutex> lock6(
          deepway::planning::chassis_info_gearbox_mutex);
      this->chassis_info =
          std::make_shared<pnc::ChassisInfo>(*(local_view_.chassis_info));
    }
    if (local_view_.localization) {
      std::shared_lock<std::shared_mutex> lock(
          deepway::planning::localization_mutex);
      this->localization =
          std::make_shared<pnc::Localization>(*(local_view_.localization));
    }
    if (local_view_.global_localization) {
      std::shared_lock<std::shared_mutex> lock(
          deepway::planning::global_localization_mutex);
      this->global_localization = std::make_shared<pnc::Localization>(
          *(local_view_.global_localization));
    }
    if (local_view_.trailer_detection) {
      std::shared_lock<std::shared_mutex> lock(
          deepway::planning::trailer_detection_mutex);
      this->trailer_detection = std::make_shared<pnc::TrailerDetection>(
          *(local_view_.trailer_detection));
    }
    if (local_view_.em_lanes) {
      std::shared_lock<std::shared_mutex> lock(
          deepway::planning::em_lanes_mutex);
      this->em_lanes = std::make_shared<pnc::EmLanes>(*(local_view_.em_lanes));
    }
    if (local_view_.routing) {
      std::shared_lock<std::shared_mutex> lock(
          deepway::planning::routing_mutex);
      this->routing = std::make_shared<pnc::Routing>(*(local_view_.routing));
    }
    return *this;
  }
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_COMMON_LOCAL_VIEW_H_