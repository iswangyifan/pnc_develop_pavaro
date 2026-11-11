/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_COORDINATE_TRANSFORM_H_
#define MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_COORDINATE_TRANSFORM_H_

#include <cmath>

#include "perception_em_msgs/proto/PredictionLeadVehicles.pb.h"
#include "perception_em_msgs/proto/PredictionObstacles.pb.h"
#include "perception_nn_msgs/proto/Objects.pb.h"

namespace deepway {
namespace simulator {

struct Pose2d {
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  bool valid = false;
};

inline double NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

class CoordinateTransformer {
 public:
  CoordinateTransformer(const Pose2d& source, const Pose2d& target)
      : source_(source), target_(target) {}

  bool TransformTrafficLights(perception_nn_msgs::msg::Objects* message) const {
    for (int i = 0; i < message->objects_size(); ++i) {
      auto* object = message->mutable_objects(i);
      if (!object->has_box3d()) continue;
      auto* box = object->mutable_box3d();
      if (box->center_size() < 2 || !std::isfinite(box->center(0)) ||
          !std::isfinite(box->center(1))) {
        return false;
      }
      double x = box->center(0);
      double y = box->center(1);
      TransformPoint(&x, &y);
      box->set_center(0, static_cast<float>(x));
      box->set_center(1, static_cast<float>(y));
      if (box->has_yaw()) {
        if (!std::isfinite(box->yaw())) return false;
        box->set_yaw(static_cast<float>(TransformHeading(box->yaw())));
      }
    }
    return true;
  }

  void TransformPoint(double* x, double* y, double* heading = nullptr) const {
    VehicleToWorld(source_, x, y, heading);
    WorldToVehicle(target_, x, y, heading);
  }

  void TransformVector(double* x, double* y) const {
    VehicleVectorToWorld(source_, x, y);
    WorldVectorToVehicle(target_, x, y);
  }

  double TransformHeading(double heading) const {
    return NormalizeAngle(heading + source_.heading - target_.heading);
  }

  static void WorldToVehicle(const Pose2d& ego, double* x, double* y,
                             double* heading = nullptr) {
    const double dx = *x - ego.x;
    const double dy = *y - ego.y;
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    *x = dx * c + dy * s;
    *y = dy * c - dx * s;
    if (heading != nullptr) {
      *heading = NormalizeAngle(*heading - ego.heading);
    }
  }

  static void VehicleToWorld(const Pose2d& ego, double* x, double* y,
                             double* heading = nullptr) {
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    const double local_x = *x;
    const double local_y = *y;
    *x = ego.x + local_x * c - local_y * s;
    *y = ego.y + local_y * c + local_x * s;
    if (heading != nullptr) {
      *heading = NormalizeAngle(*heading + ego.heading);
    }
  }

  static void WorldVectorToVehicle(const Pose2d& ego, double* x, double* y) {
    const double raw_x = *x;
    const double raw_y = *y;
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    *x = raw_x * c + raw_y * s;
    *y = raw_y * c - raw_x * s;
  }

  static void VehicleVectorToWorld(const Pose2d& ego, double* x, double* y) {
    const double raw_x = *x;
    const double raw_y = *y;
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    *x = raw_x * c - raw_y * s;
    *y = raw_y * c + raw_x * s;
  }

 private:
  Pose2d source_;
  Pose2d target_;
};

inline Pose2d ToSimWorldPose(const Pose2d& origin, const Pose2d& pose) {
  Pose2d out;
  if (!origin.valid || !pose.valid) return out;
  double x = pose.x;
  double y = pose.y;
  double heading = pose.heading;
  CoordinateTransformer::WorldToVehicle(origin, &x, &y, &heading);
  out.x = x;
  out.y = y;
  out.heading = heading;
  out.valid = true;
  return out;
}

// Resolve capture-time coordinates before overwriting the message pose.
template <typename MessageT>
Pose2d ReplaySourceWorldPose(const MessageT&, const Pose2d& latest_pose) {
  return latest_pose;
}

template <typename MessageT>
Pose2d ReplayCaptureWorldPose(const MessageT& message,
                             const Pose2d& latest_pose) {
  if (!message.has_local_localize_state()) return latest_pose;
  const auto& state = message.local_localize_state();
  if (!state.has_x() || !state.has_y() || !state.has_theta() ||
      !std::isfinite(state.x()) || !std::isfinite(state.y()) ||
      !std::isfinite(state.theta())) {
    return latest_pose;
  }
  return {state.x(), state.y(), state.theta(), true};
}

inline Pose2d ReplaySourceWorldPose(
    const perception_em_msgs::msg::PredictionLeadVehicles& message,
    const Pose2d& latest_pose) {
  return ReplayCaptureWorldPose(message, latest_pose);
}

// Ordinary predictions also carry lidar-time geometry, not publication-time
// ego coordinates. Resolve their capture origin before the relay rewrites it.
inline Pose2d ReplaySourceWorldPose(
    const perception_em_msgs::msg::PredictionObstacles& message,
    const Pose2d& latest_pose) {
  return ReplayCaptureWorldPose(message, latest_pose);
}

}  // namespace simulator
}  // namespace deepway

#endif  // MODULES_SIMULATOR_SAFETY_GUARDIAN_CLOSE_LOOP_COORDINATE_TRANSFORM_H_
