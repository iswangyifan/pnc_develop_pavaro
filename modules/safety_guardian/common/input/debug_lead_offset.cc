/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/input/debug_lead_offset.h"

#include <cmath>
#include <cstdlib>
#include <string>
#include <utility>

namespace deepway {
namespace safety_guardian {
namespace {

constexpr double kDefaultLeadLengthM = 18.0;
constexpr double kDefaultLeadWidthM = 2.5;

void ShiftPose(double distance_m, pnc::LocalizationPose* pose) {
  if (pose == nullptr || !std::isfinite(pose->x()) ||
      !std::isfinite(pose->y()) || !std::isfinite(pose->theta())) {
    return;
  }
  pose->set_x(pose->x() - distance_m * std::cos(pose->theta()));
  pose->set_y(pose->y() - distance_m * std::sin(pose->theta()));
}

void ShiftPathPoint(double distance_m, double heading, pnc::PathPoint* point) {
  if (point == nullptr || !std::isfinite(heading)) {
    return;
  }
  point->set_x(point->x() - distance_m * std::cos(heading));
  point->set_y(point->y() - distance_m * std::sin(heading));
}

pnc::LeadVehicle* SelectFollowedLead(InputSnapshot* input) {
  auto* leads = input->lead_vehicles_snapshot.mutable_lead_vehicles();
  const std::string& follow_id = input->planning_snapshot.follow_vehicle_id;
  if (!follow_id.empty() && follow_id != "-1") {
    char* end = nullptr;
    const long parsed = std::strtol(follow_id.c_str(), &end, 10);
    const bool numeric = end != nullptr && *end == '\0';
    for (auto& lead : *leads) {
      if (std::to_string(lead.id()) == follow_id ||
          (numeric && lead.id() == parsed)) {
        return &lead;
      }
    }
  }
  return leads->size() == 1 ? leads->Mutable(0) : nullptr;
}

void ShiftMatchedPerceptionObstacle(uint32_t perception_id, double distance_m,
                                    pnc::PredictionObstacles* prediction) {
  for (auto& obstacle : *prediction->mutable_prediction_obstacle()) {
    auto* perception = obstacle.mutable_perception_obstacle();
    if (perception->id() < 0 ||
        static_cast<uint32_t>(perception->id()) != perception_id) {
      continue;
    }
    const double heading = perception->heading();
    if (!std::isfinite(heading)) {
      return;
    }
    const double dx = -distance_m * std::cos(heading);
    const double dy = -distance_m * std::sin(heading);
    auto* position = perception->mutable_position();
    position->set_x(position->x() + dx);
    position->set_y(position->y() + dy);
    for (auto& point : *perception->mutable_polygon_point()) {
      point.set_x(point.x() + dx);
      point.set_y(point.y() + dy);
    }
    for (auto& trajectory : *obstacle.mutable_prediction_trajectory()) {
      for (auto& point :
           *trajectory.mutable_trajectory()->mutable_trajectory_point()) {
        auto* path_point = point.mutable_path_point();
        path_point->set_x(path_point->x() + dx);
        path_point->set_y(path_point->y() + dy);
      }
    }
    return;
  }
}

}  // namespace

const pnc::LeadVehicle* ApplyDebugLeadBackwardOffset(
    const WorldModelConfig& config, InputSnapshot* input) {
  if (!config.debug_lead_backward_offset_enabled || input == nullptr) {
    return nullptr;
  }
  const double distance_m = config.debug_lead_backward_offset_m;
  if (!std::isfinite(distance_m)) {
    return nullptr;
  }
  pnc::LeadVehicle* lead = SelectFollowedLead(input);
  if (lead == nullptr) {
    return nullptr;
  }
  if (lead->has_position()) {
    ShiftPose(distance_m, lead->mutable_position());
  }
  if (lead->has_local_localize()) {
    ShiftPose(distance_m, lead->mutable_local_localize());
  }
  if (lead->has_global_localize_state()) {
    ShiftPose(distance_m, lead->mutable_global_localize_state());
  }
  for (auto& point : *lead->mutable_prediction_trajectory()) {
    ShiftPathPoint(distance_m, point.path_point().theta(),
                   point.mutable_path_point());
  }
  if (lead->has_perception_id() && lead->perception_id() != 0U) {
    ShiftMatchedPerceptionObstacle(lead->perception_id(), distance_m,
                                   &input->prediction_snapshot);
  }
  return lead;
}

bool BuildDebugLeadPredictionObstacle(const pnc::LeadVehicle& lead,
                                      pnc::PredictionObstacle* obstacle) {
  if (obstacle == nullptr || !lead.has_position() ||
      !std::isfinite(lead.position().x()) ||
      !std::isfinite(lead.position().y()) ||
      !std::isfinite(lead.position().theta())) {
    return false;
  }
  const double x = lead.position().x();
  const double y = lead.position().y();
  const double heading = lead.position().theta();
  const double length = lead.has_length() && lead.length() > 0.0
                            ? lead.length()
                            : kDefaultLeadLengthM;
  const double width =
      lead.has_width() && lead.width() > 0.0 ? lead.width() : kDefaultLeadWidthM;
  const double speed =
      lead.has_speed() && std::isfinite(lead.speed()) ? lead.speed() : 0.0;

  obstacle->Clear();
  auto* perception = obstacle->mutable_perception_obstacle();
  perception->set_id(static_cast<int32_t>(kDebugLeadObstacleId));
  perception->set_type(pnc::PerceptionObstacle::VEHICLE);
  perception->mutable_position()->set_x(x);
  perception->mutable_position()->set_y(y);
  perception->set_heading(heading);
  perception->mutable_velocity()->set_x(speed * std::cos(heading));
  perception->mutable_velocity()->set_y(speed * std::sin(heading));
  perception->set_length(length);
  perception->set_width(width);
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  const double hl = 0.5 * length;
  const double hw = 0.5 * width;
  for (const auto& corner : {std::pair<double, double>{hl, hw},
                             {hl, -hw}, {-hl, -hw}, {-hl, hw}}) {
    auto* point = perception->add_polygon_point();
    point->set_x(x + corner.first * c - corner.second * s);
    point->set_y(y + corner.first * s + corner.second * c);
  }
  obstacle->set_is_static(std::fabs(speed) < 1.0e-3);
  return true;
}

}  // namespace safety_guardian
}  // namespace deepway
