/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "coordinate_transform.h"

#include <iostream>
#include <limits>
#include <string>

namespace {

using deepway::simulator::CoordinateTransformer;
using deepway::simulator::Pose2d;
using deepway::simulator::ReplaySourceWorldPose;
using deepway::simulator::ToSimWorldPose;
using LeadVehicles = perception_em_msgs::msg::PredictionLeadVehicles;
int failures = 0;

void Check(bool condition, const std::string& message) {
  if (!condition) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

void Near(double actual, double expected, const std::string& message) {
  Check(std::isfinite(actual) && std::fabs(actual - expected) < 1.0e-8,
        message);
}

void SetPose(LeadVehicles* message, const Pose2d& pose) {
  auto* state = message->mutable_local_localize_state();
  state->set_x(pose.x);
  state->set_y(pose.y);
  state->set_theta(pose.heading);
}

void TestDelayedCaptureDuringTurn() {
  // Bag sequence 20449 has a capture pose about 240 ms older than publication.
  const Pose2d capture{-6472.207423318793, -3517.9388429817996,
                        0.6027296003351912, true};
  const Pose2d latest{-6471.202165029939, -3517.26759774158,
                       0.572884469460298, true};
  const Pose2d origin{-6506.735595, -3543.445765, 0.655089, true};
  LeadVehicles message;
  SetPose(&message, capture);
  message.mutable_common_header()->set_timestamp_sec(1792549539.6718764);
  const auto source = ReplaySourceWorldPose(message, latest);
  for (const Pose2d target : {
           Pose2d{-6472.722326, -3518.550643, 0.568302, true},
           Pose2d{-6470.0, -3519.0, 0.3, true}}) {
    CoordinateTransformer transform(ToSimWorldPose(origin, source),
                                    ToSimWorldPose(origin, target));
    double x = 30.776774829535672;
    double y = 1.235492142089677;
    double heading = 0.6444429573069319 - capture.heading;
    transform.TransformPoint(&x, &y, &heading);
    CoordinateTransformer::VehicleToWorld(target, &x, &y, &heading);
    Near(x, -6447.554176259139, "capture pose preserves leader world x");
    Near(y, -3499.473910835789, "capture pose preserves leader world y");
    Near(heading, 0.6444429573069319, "capture pose preserves world heading");

    double vx = 7.5;
    double vy = 0.2;
    double expected_vx = vx;
    double expected_vy = vy;
    CoordinateTransformer::VehicleVectorToWorld(capture, &expected_vx,
                                               &expected_vy);
    transform.TransformVector(&vx, &vy);
    CoordinateTransformer::VehicleVectorToWorld(target, &vx, &vy);
    Near(vx, expected_vx, "velocity uses capture frame");
    Near(vy, expected_vy, "lateral velocity uses capture frame");
  }
  double wrong_x = 30.776774829535672;
  double wrong_y = 1.235492142089677;
  CoordinateTransformer::VehicleToWorld(latest, &wrong_x, &wrong_y);
  Check(std::hypot(wrong_x + 6447.554176259139,
                   wrong_y + 3499.473910835789) > 1.5,
        "fixture reproduces original 1.55 m error");
  Near(message.local_localize_state().theta(), capture.heading,
       "source selection leaves input unchanged");
}

void TestCapturePoseValidation() {
  const Pose2d latest{10.0, 20.0, 0.3, true};
  LeadVehicles message;
  auto fallback = [&]() {
    const auto source = ReplaySourceWorldPose(message, latest);
    Near(source.x, latest.x, "invalid capture x falls back");
    Near(source.y, latest.y, "invalid capture y falls back");
    Near(source.heading, latest.heading, "invalid capture heading falls back");
  };
  fallback();
  message.mutable_local_localize_state()->set_x(0.0);
  fallback();
  SetPose(&message, {0.0, 0.0, 0.0, true});
  const auto zero = ReplaySourceWorldPose(message, latest);
  Check(zero.valid && zero.x == 0.0 && zero.y == 0.0 && zero.heading == 0.0,
        "explicit zero capture pose is valid");
  for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
    for (int field = 0; field < 3; ++field) {
      SetPose(&message, {1.0, 2.0, 0.1, true});
      auto* state = message.mutable_local_localize_state();
      if (field == 0) state->set_x(invalid);
      if (field == 1) state->set_y(invalid);
      if (field == 2) state->set_theta(invalid);
      fallback();
    }
  }
}

}  // namespace

int main() {
  TestDelayedCaptureDuringTurn();
  TestCapturePoseValidation();
  if (failures != 0) return 1;
  std::cout << "coordinate transform tests passed\n";
  return 0;
}
