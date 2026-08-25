/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_LOCAL_VIEW_H_
#define SAFETY_COMMON_LOCAL_VIEW_H_

#include <memory>
#include <shared_mutex>
#include <vector>

#include "common/reference_line.h"
#include "common/nn_lanes.h"

#include "chassis.pb.h"
#include "em_lane.pb.h"
#include "localization.pb.h"
#include "prediction_obstacle.pb.h"
#include "empnc_obstacles.pb.h"
#include "trailer_detection.pb.h"
#include "hnp_status.pb.h"
#include "traffic_lights.pb.h"
#include "lead_vehicle.pb.h"
#include "platoon_state.pb.h"
#include "planning.pb.h"
#include "control.pb.h"
#include "occpnc_detection.pb.h"
#include "em_occ_obstacle.pb.h"


namespace deepway {
namespace safety {

struct ObstacleFrenetState {
  double s = 0.0;
  double l = 0.0;
  double s_dot = 0.0;
  double l_dot = 0.0;
  bool sl_valid = false;
  bool velocity_valid = false;
};

struct LocalView {
  static inline std::shared_mutex prediction_obstacles_mutex = {};
  static inline std::shared_mutex safety_related_obstacles_mutex = {};
  static inline std::shared_mutex chassis_info_mutex = {};
  static inline std::shared_mutex chassis_info_vehiclebody_mutex = {};
  static inline std::shared_mutex localization_mutex = {};
  static inline std::shared_mutex trailer_detection_mutex = {};
  static inline std::shared_mutex occ_detect_no_spd_mutex = {};
  static inline std::shared_mutex em_lanes_mutex = {};
  static inline std::shared_mutex nn_lanes_mutex = {};
  static inline std::shared_mutex hnp_status_mutex = {};
  static inline std::shared_mutex lead_vehicles_mutex = {};
  static inline std::shared_mutex platoon_state_mutex = {};
  static inline std::shared_mutex planning_mutex = {};
  static inline std::shared_mutex control_mutex = {};
  static inline std::shared_mutex reference_lines_mutex = {};
  static inline std::shared_mutex occ_obstacles_mutex = {};
  static inline std::shared_mutex occ_obstacles_targets_mutex = {};

  std::shared_ptr<pnc::PredictionObstacles> prediction_obstacles;
  std::shared_ptr<pnc::EmpncObstacles> safety_related_obstacles;
  std::shared_ptr<pnc::ChassisInfo> chassis_info;
  std::shared_ptr<pnc::Localization> localization;
  std::shared_ptr<pnc::TrailerDetection> trailer_detection;
  std::shared_ptr<pnc::EmLanes> em_lanes;
  std::shared_ptr<NnLanes> nn_lanes;
  std::shared_ptr<pnc::HNPStatus> HNP_status;
  std::shared_ptr<pnc::LeadVehicles> lead_vehicles;
  std::shared_ptr<pnc::PlatoonState> platoon_state;
  std::shared_ptr<planning::ADCTrajectory> adc_trajectory;
  std::shared_ptr<control::ControlCommand> control_command;
  std::shared_ptr<ReferenceLines> reference_lines;
  std::shared_ptr<pnc::OccpncDetection> occ_detect_no_spd;
  std::shared_ptr<pnc::EmOccObstacles> occ_obstacles;
  std::shared_ptr<pnc::EmOccObstacles> occ_obstacles_targets;

  // These vectors are index-aligned with their corresponding repeated
  // obstacle fields above.
  std::vector<ObstacleFrenetState> safety_related_obstacle_frenet_states;
  // Per-point Frenet states for OCC obstacles.
  // Outer vector index = obstacle index, inner vector = one state per point.
  std::vector<std::vector<ObstacleFrenetState>> occ_obstacle_frenet_states;
  std::vector<std::vector<ObstacleFrenetState>> occ_target_frenet_states;
  std::vector<ObstacleFrenetState> lead_vehicle_frenet_states;

  // LeadVehicle keeps only scalar speed, so Safety retains vx/vy separately.
  std::vector<pnc::Point3D> lead_vehicle_velocities;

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

    if (local_view.safety_related_obstacles) {
      std::shared_lock<std::shared_mutex> lock(safety_related_obstacles_mutex);
      if (this->safety_related_obstacles) {
        *(this->safety_related_obstacles) = *(local_view.safety_related_obstacles);
      } else {
        this->safety_related_obstacles = std::make_shared<pnc::EmpncObstacles>(
            *(local_view.safety_related_obstacles));
      }
      this->safety_related_obstacle_frenet_states =
          local_view.safety_related_obstacle_frenet_states;
    }


    if (local_view.chassis_info) {
      std::shared_lock<std::shared_mutex> lock(chassis_info_mutex);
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

    if (local_view.trailer_detection) {
      std::shared_lock<std::shared_mutex> lock(trailer_detection_mutex);
      if (this->trailer_detection) {
        *(this->trailer_detection) = *(local_view.trailer_detection);
      } else {
        this->trailer_detection = std::make_shared<pnc::TrailerDetection>(
            *(local_view.trailer_detection));
      }
    }

    if (local_view.occ_detect_no_spd) {
      std::shared_lock<std::shared_mutex> lock(occ_detect_no_spd_mutex);
      if (this->occ_detect_no_spd) {
        *(this->occ_detect_no_spd) = *(local_view.occ_detect_no_spd);
      } else {
        this->occ_detect_no_spd = std::make_shared<pnc::OccpncDetection>(
            *(local_view.occ_detect_no_spd));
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

    if (local_view.nn_lanes) {
      std::shared_lock<std::shared_mutex> lock(nn_lanes_mutex);
      if (this->nn_lanes) {
        *(this->nn_lanes) = *(local_view.nn_lanes);
      } else {
        this->nn_lanes = std::make_shared<NnLanes>(*(local_view.nn_lanes));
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

    if (local_view.lead_vehicles) {
      std::shared_lock<std::shared_mutex> lock(lead_vehicles_mutex);
      if (this->lead_vehicles) {
        *(this->lead_vehicles) = *(local_view.lead_vehicles);
      } else {
        this->lead_vehicles =
            std::make_shared<pnc::LeadVehicles>(*(local_view.lead_vehicles));
      }
      this->lead_vehicle_velocities = local_view.lead_vehicle_velocities;
      this->lead_vehicle_frenet_states =
          local_view.lead_vehicle_frenet_states;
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

    if (local_view.adc_trajectory) {
      std::shared_lock<std::shared_mutex> lock(planning_mutex);
      if (this->adc_trajectory) {
        *(this->adc_trajectory) = *(local_view.adc_trajectory);
      } else {
        this->adc_trajectory =
            std::make_shared<planning::ADCTrajectory>(*(local_view.adc_trajectory));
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

    if (local_view.reference_lines) {
      std::shared_lock<std::shared_mutex> lock(reference_lines_mutex);
      if (this->reference_lines) {
        *(this->reference_lines) = *(local_view.reference_lines);
      } else {
        this->reference_lines =
            std::make_shared<ReferenceLines>(*(local_view.reference_lines));
      }
    }

    if (local_view.occ_obstacles) {
      std::shared_lock<std::shared_mutex> lock(occ_obstacles_mutex);
      if (this->occ_obstacles) {
        *(this->occ_obstacles) = *(local_view.occ_obstacles);
      } else {
        this->occ_obstacles =
            std::make_shared<pnc::EmOccObstacles>(*(local_view.occ_obstacles));
      }
      this->occ_obstacle_frenet_states =
          local_view.occ_obstacle_frenet_states;
    }

    if (local_view.occ_obstacles_targets) {
      std::shared_lock<std::shared_mutex> lock(occ_obstacles_targets_mutex);
      if (this->occ_obstacles_targets) {
        *(this->occ_obstacles_targets) = *(local_view.occ_obstacles_targets);
      } else {
        this->occ_obstacles_targets =
            std::make_shared<pnc::EmOccObstacles>(*(local_view.occ_obstacles_targets));
      }
      this->occ_target_frenet_states =
          local_view.occ_target_frenet_states;
    }

    return *this;
  }
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_LOCAL_VIEW_H_
