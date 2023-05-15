/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "planning/tasks/deciders/st_graph_decider/speed_limit_decider.h"

#include <cmath>
#include <limits>

#include "common/truck_config/truck_config_provider.h"
#include "common/math/vec2d.h"

namespace {
  const double kMaxCentricAccelerationLimit = 2.0;
  const double kMinimalKappa = 0.00001;
  const double kCollisionSafetyLRange = 1.0;
  const double kNudgeStaticObstaclSpeedLimitRatio = 0.6;
  const bool kEnableNudgeSlowdown = true; // FLAGS_enable_nudge_slowdown
  const double kMinSpeedLimit = 2.5;
} // namespace

namespace deepway {
namespace planning {

SpeedLimitDecider::SpeedLimitDecider(
    ReferenceLineInfo* const reference_line_info, Frame* const frame)
    : reference_line_info_(reference_line_info), frame_(frame) {}

bool SpeedLimitDecider::GetSpeedLimit(SpeedLimit* speed_limit) {
 
  pnc_map::ReferenceLine reference_line = reference_line_info_->reference_line();
 
  std::vector<pnc::PathPoint> planned_path = 
      reference_line_info_->path_data().planned_path();
  pnc::TruckConfig truck_config = pnc::TruckConfigProvider::GetConfig();
  
  for (size_t i = 0; i < planned_path.size(); ++i) {
    const pnc::PathPoint path_point = planned_path.at(i);
    double path_point_s = path_point.s();
    // speed limit from map
    //TODO:get referecen line point s
    const pnc::SLPoint sl_point;
    bool ret = reference_line.XYToSL(pnc::Vec2d(path_point), &sl_point);
    double frenet_point_s = sl_point.s();
    double speed_limit_from_reference_line = 
        reference_line.GetSpeedLimitFromS(frenet_point_s);
    // speed limit from
    double speed_limit_from_centripetal_acc = 
        std::sqrt(kMaxCentricAccelerationLimit / 
                  std::max(std::fabs(path_point.kappa()), 
                           kMinimalKappa));
    //speed limit from nudge
    double speed_limit_from_nudge = 
        std::numeric_limits<double>::max();
    auto obstacles = reference_line_info_.path_decision().obstacles();
    for (const auto* ptr_obstacle : obstacles) {
      if(ptr_obstacle->is_virtual()) {
        continue;
      }
      if(!ptr_obstacle->lateral_decision().has_nudge()) {
        continue;
      }
      double veh_rear_axle_to_front = 
          truck_config.tractor_config().wheel_base() + 
          truck_config.tractor_config().front_overhang_length();

      double veh_front_s = frenet_point_s + std::cos(path_point.theta()) * 
                           veh_rear_axle_to_front;
      
      double veh_rear_axle_to_back = 
          truck_config.tractor_rear_axle_to_hitch() - 
          truck_config.trailer_config().wheel_base() - 
          truck_config.trailer_config().back_overhang_length();
        
      double veh_back_s = frenet_point_s - std::cos(path_point.theta()) * 
                          veh_rear_axle_to_back;

      double obs_front_s = ptr_obstacle->sl_boundary().end_s();
      double obs_back_s = ptr_obstacle->sl_boundary().start_s();
      if (veh_front_s < obs_back_s || veh_back_s > obs_front_s) {
        continue;
      }
      const auto& nudge_decision = ptr_obstacle->lateral_decision().nudge();
      
      if (nudge_decision.type() == ObjectNudge::LEFT_NUDGE || 
          nudge_decision.type() == ObjectNudge::RIGHT_NUDGE) {
        double nudge_speed_ratio = 1.0;
        if (ptr_obstacle->is_static()) {
          nudge_speed_ratio =
              kNudgeStaticObstaclSpeedLimitRatio;
        }
        speed_limit_from_nudge =
            nudge_speed_ratio * speed_limit_from_reference_line;
        break;
      }      
    }  
    double current_speed_limit = 0.0;
    if (kEnableNudgeSlowdown) {
      current_speed_limit = 
          std::fmax(kMinSpeedLimit, 
                    std::min({speed_limit_from_nudge,
                             speed_limit_from_centripetal_acc,
                             speed_limit_from_reference_line}));
    } else {
        current_speed_limit = 
          std::fmax(kMinSpeedLimit, 
                    std::min({speed_limit_from_centripetal_acc,
                             speed_limit_from_reference_line}));
    }
    speed_limit->AppendSpeedLimit(path_point_s, current_speed_limit);
  }
}

} // namespace planning
} // namespace deepway
