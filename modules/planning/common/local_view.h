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
#include "hnp_status.pb.h"
#include "traffic_lights.pb.h"
#include "toll_access.pb.h"
#include "platoon.pb.h"
#include "lead_vehicle.pb.h"
#include "follow_vehicle.pb.h"
#include "platoon_state.pb.h"
#include "control.pb.h"
#include "safety_output.pb.h"
#include "occpnc_detection.pb.h"
#include "em_occ_obstacle.pb.h"

namespace deepway {
namespace planning {

struct LaneChangeByPaddle{
  int lane_change_command_from_panel;
  bool lane_change_trigger; 
};

// safety_guardian 的紧急转向/制动请求
struct SafetyGuardianRequest {
  bool emergency_steering_required = false;
  bool emergency_brake_required = false;
};

struct LocalView {
  static inline std::shared_mutex prediction_obstacles_mutex = {};
  static inline std::shared_mutex chassis_info_mutex = {};
  static inline std::shared_mutex chassis_info_vehiclebody_mutex = {};
  static inline std::shared_mutex localization_mutex = {};
  static inline std::shared_mutex v2v_localization_mutex = {};
  static inline std::shared_mutex trailer_detection_mutex = {};
  static inline std::shared_mutex em_lanes_mutex = {};
  static inline std::shared_mutex routing_mutex = {};
  static inline std::shared_mutex hnp_status_mutex = {};
  static inline std::shared_mutex lane_change_by_panel_mutex = {};
  static inline std::shared_mutex traffic_lights_mutex = {};
  static inline std::shared_mutex toll_access_mutex = {};
  static inline std::shared_mutex lead_vehicles_mutex = {};
  static inline std::shared_mutex follow_vehicle_mutex = {};
  static inline std::shared_mutex platoon_state_mutex = {};
  static inline std::shared_mutex control_mutex = {};
  static inline std::shared_mutex safety_output_mutex = {};
  static inline std::shared_mutex safety_guardian_mutex = {};
  static inline std::shared_mutex occ_obstacles_mutex = {};
  static inline std::shared_mutex master_control_mutex = {};

  std::shared_ptr<pnc::PredictionObstacles> prediction_obstacles;
  std::shared_ptr<pnc::ChassisInfo> chassis_info;
  std::shared_ptr<pnc::Localization> localization;
  std::shared_ptr<pnc::Localization> v2v_localization;
  std::shared_ptr<pnc::TrailerDetection> trailer_detection;
  std::shared_ptr<pnc::EmLanes> em_lanes;
  std::shared_ptr<pnc::Routing> routing;
  std::shared_ptr<pnc::HNPStatus> HNP_status;
  std::shared_ptr<LaneChangeByPaddle> lane_change_by_paddle;
  std::shared_ptr<pnc::TrafficLights> traffic_lights;
  std::shared_ptr<pnc::TollAccess> toll_access;
  std::shared_ptr<pnc::LeadVehicles> lead_vehicles;
  std::shared_ptr<pnc::FollowVehicle> follow_vehicle;
  std::shared_ptr<pnc::PlatoonState> platoon_state;
  std::shared_ptr<control::ControlCommand> control_command;
  std::shared_ptr<pnc::SafetyOutput> safety_output;
  SafetyGuardianRequest safety_guardian_request;
  std::shared_ptr<pnc::EmOccObstacles> occ_obstacles;
  // 从板最近一次收到主板 /pnc/control 的时刻，0 表示没收到过
  double master_control_time = 0.0;
  

  LocalView& operator=(const LocalView& local_view) {
    if (local_view.prediction_obstacles) {
      std::shared_lock<std::shared_mutex> lock(prediction_obstacles_mutex);
      if (this->prediction_obstacles) {
        *(this->prediction_obstacles) = *(local_view.prediction_obstacles);
      } else {
        this->prediction_obstacles = std::make_shared<pnc::PredictionObstacles>(
            *(local_view.prediction_obstacles));
      }
    }
    if (local_view.chassis_info) {
      std::shared_lock<std::shared_mutex> lock1(chassis_info_mutex);
      std::shared_lock<std::shared_mutex> lock2(chassis_info_vehiclebody_mutex);
      if (this->chassis_info) {
        *(this->chassis_info) = *(local_view.chassis_info);
      } else {
        this->chassis_info =
            std::make_shared<pnc::ChassisInfo>(*(local_view.chassis_info));
      }
    }
    if (local_view.localization) {
      std::shared_lock<std::shared_mutex> lock(localization_mutex);
      if (this->localization) {
        *(this->localization) = *(local_view.localization);
      } else {
        this->localization =
            std::make_shared<pnc::Localization>(*(local_view.localization));
      }
    }
    if (local_view.v2v_localization) {
      std::shared_lock<std::shared_mutex> lock(v2v_localization_mutex);
      if (this->v2v_localization) {
        *(this->v2v_localization) = *(local_view.v2v_localization);
      } else {
        this->v2v_localization =
            std::make_shared<pnc::Localization>(*(local_view.v2v_localization));
      }
    }
    if (local_view.trailer_detection) {
      std::shared_lock<std::shared_mutex> lock(trailer_detection_mutex);
      if (this->trailer_detection) {
        *(this->trailer_detection) = *(local_view.trailer_detection);
      } else {
        this->trailer_detection = std::make_shared<pnc::TrailerDetection>(
            *(local_view.trailer_detection));
      }
    }
    if (local_view.em_lanes) {
      std::shared_lock<std::shared_mutex> lock(em_lanes_mutex);
      if (this->em_lanes) {
        *(this->em_lanes) = *(local_view.em_lanes);
      } else {
        this->em_lanes =
            std::make_shared<pnc::EmLanes>(*(local_view.em_lanes));
      }
    }
    if (local_view.routing) {
      std::shared_lock<std::shared_mutex> lock(routing_mutex);
      if (this->routing) {
        *(this->routing) = *(local_view.routing);
      } else {
        this->routing = std::make_shared<pnc::Routing>(*(local_view.routing));
      }
    }
    if (local_view.HNP_status) {
      std::shared_lock<std::shared_mutex> lock(hnp_status_mutex);
      if (this->HNP_status) {
        *(this->HNP_status) = *(local_view.HNP_status);
      } else {
        this->HNP_status = std::make_shared<pnc::HNPStatus>(*(local_view.HNP_status));
      }
    }
    if (local_view.lane_change_by_paddle) {
      std::shared_lock<std::shared_mutex> lock(lane_change_by_panel_mutex);
      if(this->lane_change_by_paddle) {
        *(this->lane_change_by_paddle) = *(local_view.lane_change_by_paddle);
      } else {
        this->lane_change_by_paddle = std::make_shared<LaneChangeByPaddle>(*(local_view.lane_change_by_paddle));
      }
    }
    if (local_view.traffic_lights) {
      std::shared_lock<std::shared_mutex> lock(traffic_lights_mutex);
      if (this->traffic_lights) {
        *(this->traffic_lights) = *(local_view.traffic_lights);
      } else {
        this->traffic_lights =
            std::make_shared<pnc::TrafficLights>(*(local_view.traffic_lights));
      }
    }
    if (local_view.toll_access) {
      std::shared_lock<std::shared_mutex> lock(toll_access_mutex);
      if (this->toll_access) {
        *(this->toll_access) = *(local_view.toll_access);
      } else {
        this->toll_access =
            std::make_shared<pnc::TollAccess>(*(local_view.toll_access));
      }
    }
    if (local_view.lead_vehicles) {
      std::shared_lock<std::shared_mutex> lock(lead_vehicles_mutex);
      if (this->lead_vehicles) {
        *(this->lead_vehicles) = *(local_view.lead_vehicles);
      } else {
        this->lead_vehicles =
            std::make_shared<pnc::LeadVehicles>(*(local_view.lead_vehicles));
      }
    }
    if (local_view.follow_vehicle) {
      std::shared_lock<std::shared_mutex> lock(follow_vehicle_mutex);
      if (this->follow_vehicle) {
        *(this->follow_vehicle) = *(local_view.follow_vehicle);
      } else {
        this->follow_vehicle =
            std::make_shared<pnc::FollowVehicle>(*(local_view.follow_vehicle));
      }
    }
    if (local_view.platoon_state) {
      std::shared_lock<std::shared_mutex> lock(platoon_state_mutex);
      if (this->platoon_state) {
        *(this->platoon_state) = *(local_view.platoon_state);
      } else {
        this->platoon_state =
            std::make_shared<pnc::PlatoonState>(*(local_view.platoon_state));
      }
    }

    if (local_view.control_command) {
      std::shared_lock<std::shared_mutex> lock(control_mutex);
      if (this->control_command) {
        *(this->control_command) = *(local_view.control_command);
      } else {
        this->control_command =
            std::make_shared<control::ControlCommand>(*(local_view.control_command));
      }
    }

    if (local_view.safety_output) {
      std::shared_lock<std::shared_mutex> lock(safety_output_mutex);
      if (this->safety_output) {
        *(this->safety_output) = *(local_view.safety_output);
      } else {
        this->safety_output =
            std::make_shared<pnc::SafetyOutput>(*(local_view.safety_output));
      }
    }

    {
      std::shared_lock<std::shared_mutex> lock(safety_guardian_mutex);
      this->safety_guardian_request = local_view.safety_guardian_request;
    }

    if (local_view.occ_obstacles) {
      std::shared_lock<std::shared_mutex> lock(occ_obstacles_mutex);
      if (this->occ_obstacles) {
        *(this->occ_obstacles) = *(local_view.occ_obstacles);
      } else {
        this->occ_obstacles =
            std::make_shared<pnc::EmOccObstacles>(*(local_view.occ_obstacles));
      }
    }

    {
      std::shared_lock<std::shared_mutex> lock(master_control_mutex);
      this->master_control_time = local_view.master_control_time;
    }
    
    return *this;
  }
};

}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_COMMON_LOCAL_VIEW_H_
