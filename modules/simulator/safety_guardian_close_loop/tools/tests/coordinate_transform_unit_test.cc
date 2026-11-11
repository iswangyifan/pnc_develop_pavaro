/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "coordinate_transform.h"
#include "message_coordinate_transform.h"

#include <algorithm>
#include <iostream>
#include <limits>
#include <string>

#include "perception_em_msgs/proto/PredictionObstacles.pb.h"

namespace {

using deepway::simulator::CoordinateTransformer;
using deepway::simulator::Pose2d;
using deepway::simulator::ReplaySourceWorldPose;
using deepway::simulator::ToSimWorldPose;
using LeadVehicles = perception_em_msgs::msg::PredictionLeadVehicles;
using PredictionObstacles = perception_em_msgs::msg::PredictionObstacles;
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

template <typename MessageT>
void SetPose(MessageT* message, const Pose2d& pose) {
  auto* state = message->mutable_local_localize_state();
  state->set_x(pose.x);
  state->set_y(pose.y);
  state->set_theta(pose.heading);
}

template <typename MessageT>
void TestDelayedCaptureDuringTurn() {
  // Bag sequence 20449 has a capture pose about 240 ms older than publication.
  const Pose2d capture{-6472.207423318793, -3517.9388429817996,
                        0.6027296003351912, true};
  const Pose2d latest{-6471.202165029939, -3517.26759774158,
                       0.572884469460298, true};
  const Pose2d origin{-6506.735595, -3543.445765, 0.655089, true};
  MessageT message;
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

template <typename MessageT>
void TestCapturePoseValidation() {
  const Pose2d latest{10.0, 20.0, 0.3, true};
  MessageT message;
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

void TestFrame562PredictionCapturePose() {
  // Obstacle 8240: using the publication pose instead of the lidar capture
  // pose moves its observed position about 3.03 m forward before handoff.
  const Pose2d capture{4428.265064493886, -3974.4743967821814,
                       1.1712442336164122, true};
  const Pose2d latest{4429.443756884537, -3971.677893242306,
                      1.1715337432140247, true};
  const Pose2d origin{4400.0, -4000.0, 1.0, true};
  PredictionObstacles message;
  SetPose(&message, capture);
  auto* header = message.mutable_common_header();
  header->set_timestamp_sec(1793781273.0280437);
  header->set_lidar_timestamp(1793781272779000000ULL);
  auto* obstacle = message.add_prediction_obstacle()
                       ->mutable_perception_obstacle();
  obstacle->set_id(8240);
  obstacle->mutable_position()->set_x(7.773442363360375);
  obstacle->mutable_position()->set_y(3.95052580652409);
  const std::string before = message.SerializeAsString();

  const auto source = ReplaySourceWorldPose(message, latest);
  Check(source.valid, "prediction capture pose is valid");
  Near(source.x, capture.x, "prediction selects capture x");
  Near(source.y, capture.y, "prediction selects capture y");
  Near(source.heading, capture.heading, "prediction selects capture heading");
  CoordinateTransformer transform(ToSimWorldPose(origin, source),
                                  ToSimWorldPose(origin, latest));
  double x = obstacle->position().x();
  double y = obstacle->position().y();
  transform.TransformPoint(&x, &y);
  Near(x, 4.7398293314743185, "frame 562 compensates ego forward motion");
  Near(y, 3.9471508457299374, "frame 562 preserves lateral geometry");
  Check(obstacle->position().x() - x > 3.0,
        "fixture reproduces the three-meter publication-pose bias");
  Check(message.SerializeAsString() == before,
        "prediction source selection preserves geometry and timestamps");
}

void TestRecordedVirtualPredictionGeometry() {
  const Pose2d capture{10.0, 20.0, 0.2, true};
  const Pose2d latest{14.0, 22.0, 0.3, true};
  const Pose2d origin{-100.0, 200.0, 0.5, true};
  const Pose2d target{12.0, 24.0, 0.6, true};
  PredictionObstacles input;
  SetPose(&input, capture);
  auto* header = input.mutable_common_header();
  header->set_timestamp_sec(100.2);
  header->set_lidar_timestamp(100000000000ULL);
  header->set_module_name("virtual_scene@recorded");
  header->set_sequence_num(123);
  auto* prediction = input.add_prediction_obstacle();
  prediction->set_is_static(false);
  auto* obstacle = prediction->mutable_perception_obstacle();
  obstacle->set_id(803157);
  obstacle->set_is_debug_obstacle(true);
  obstacle->set_theta(0.4);
  obstacle->set_length(1.1);
  obstacle->set_width(0.8);
  obstacle->mutable_position()->set_x(30.0);
  obstacle->mutable_position()->set_y(-1.5);
  obstacle->mutable_position()->set_z(0.7);
  obstacle->mutable_velocity()->set_x(1.2);
  obstacle->mutable_velocity()->set_y(0.4);
  obstacle->mutable_acceleration()->set_x(-0.3);
  obstacle->mutable_acceleration()->set_y(0.1);
  for (double x : {29.5, 30.5}) {
    auto* point = obstacle->add_polygon_point();
    point->set_x(x);
    point->set_y(-1.9);
  }
  auto* trajectory = prediction->add_prediction_trajectory();
  trajectory->set_probability(0.8);
  for (int i = 0; i < 3; ++i) {
    auto* point = trajectory->add_trajectory();
    point->mutable_path_point()->set_x(30.0 + i);
    point->mutable_path_point()->set_y(-1.5 + 0.2 * i);
    point->mutable_path_point()->set_theta(0.4);
    point->mutable_path_point()->set_theta_sub(0.3);
    point->set_relative_time(0.5 * i);
    point->set_v(1.2);
    point->set_a(-0.3);
  }
  const std::string before = input.SerializeAsString();
  auto output = input;
  const auto source = ReplaySourceWorldPose(input, latest);
  CoordinateTransformer transform(ToSimWorldPose(origin, source),
                                  ToSimWorldPose(origin, target));
  deepway::simulator::TransformPrediction(&output, target, transform);
  const auto& result = output.prediction_obstacle(0);
  const auto& body = result.perception_obstacle();
  auto check_point = [&](const auto& src, const auto& dst) {
    double expected_x = src.x();
    double expected_y = src.y();
    CoordinateTransformer::VehicleToWorld(capture, &expected_x, &expected_y);
    double actual_x = dst.x();
    double actual_y = dst.y();
    CoordinateTransformer::VehicleToWorld(target, &actual_x, &actual_y);
    Near(actual_x, expected_x, "virtual geometry preserves world x");
    Near(actual_y, expected_y, "virtual geometry preserves world y");
  };
  auto check_vector = [&](const auto& src, const auto& dst) {
    double expected_x = src.x();
    double expected_y = src.y();
    CoordinateTransformer::VehicleVectorToWorld(capture, &expected_x,
                                                &expected_y);
    double actual_x = dst.x();
    double actual_y = dst.y();
    CoordinateTransformer::VehicleVectorToWorld(target, &actual_x, &actual_y);
    Near(actual_x, expected_x, "virtual vector preserves world x");
    Near(actual_y, expected_y, "virtual vector preserves world y");
  };
  check_point(obstacle->position(), body.position());
  check_vector(obstacle->velocity(), body.velocity());
  check_vector(obstacle->acceleration(), body.acceleration());
  Near(body.theta() + target.heading, 0.4 + capture.heading,
       "virtual heading preserves world heading");
  for (int i = 0; i < obstacle->polygon_point_size(); ++i) {
    check_point(obstacle->polygon_point(i), body.polygon_point(i));
  }
  const auto& output_traj = result.prediction_trajectory(0);
  for (int i = 0; i < trajectory->trajectory_size(); ++i) {
    const auto& src = trajectory->trajectory(i);
    const auto& dst = output_traj.trajectory(i);
    check_point(src.path_point(), dst.path_point());
    Near(dst.path_point().theta() + target.heading, 0.4 + capture.heading,
         "virtual prediction heading transforms");
    Near(dst.path_point().theta_sub() + target.heading, 0.3 + capture.heading,
         "virtual prediction trailer heading transforms");
    Near(dst.relative_time(), src.relative_time(), "prediction time preserved");
    Near(dst.v(), src.v(), "prediction speed preserved");
    Near(dst.a(), src.a(), "prediction acceleration preserved");
  }
  Near(output_traj.probability(), trajectory->probability(),
       "prediction probability preserved");
  Near(body.position().z(), 0.7, "height preserved");
  Near(body.length(), 1.1, "length preserved");
  Near(body.width(), 0.8, "width preserved");
  Check(body.id() == 803157 && body.is_debug_obstacle(),
        "relay preserves virtual identity for Guardian ingestion");
  Check(result.is_static() == prediction->is_static(),
        "relay preserves static flag");
  Check(output.common_header().SerializeAsString() ==
            input.common_header().SerializeAsString(),
        "relay preserves timestamps, sequence and publisher tag");
  for (const auto* state :
       {&output.local_localize_state(), &output.global_localize_state()}) {
    Near(state->x(), target.x, "output origin uses closed ego x");
    Near(state->y(), target.y, "output origin uses closed ego y");
    Near(state->theta(), target.heading, "output origin uses closed heading");
  }
  Check(input.SerializeAsString() == before,
        "relay never mutates the recorded input");
}

void TestStaticVirtualTargetDoesNotFollowClosedEgo() {
  const Pose2d origin{0.0, 0.0, 0.0, true};
  for (int i = 0; i < 4; ++i) {
    // The bag ego keeps driving while the closed ego shifts left then stops.
    const Pose2d source{10.0 * i, 0.0, 0.0, true};
    const Pose2d closed{std::min(5.0 * i, 10.0), std::min(1.5 * i, 3.0), 0.0,
                        true};
    PredictionObstacles input;
    SetPose(&input, source);
    input.mutable_common_header()->set_timestamp_sec(100.0 + i);
    auto* prediction = input.add_prediction_obstacle();
    prediction->set_is_static(true);
    auto* obstacle = prediction->mutable_perception_obstacle();
    obstacle->set_id(803157);
    obstacle->mutable_position()->set_x(40.0 - source.x);
    obstacle->mutable_position()->set_y(-1.5);
    auto output = input;
    CoordinateTransformer transform(ToSimWorldPose(origin, source),
                                    ToSimWorldPose(origin, closed));
    deepway::simulator::TransformPrediction(&output, closed, transform);
    const auto& position =
        output.prediction_obstacle(0).perception_obstacle().position();
    Near(position.x(), 40.0 - closed.x, "virtual target accounts for braking");
    Near(position.y(), -1.5 - closed.y,
         "virtual target accounts for avoidance");
    double world_x = position.x();
    double world_y = position.y();
    CoordinateTransformer::VehicleToWorld(closed, &world_x, &world_y);
    Near(world_x, 40.0, "static virtual world x stays fixed across frames");
    Near(world_y, -1.5, "static virtual world y stays fixed across frames");
    if (i == 3) {
      Check(std::fabs(position.x() - obstacle->position().x()) > 10.0 &&
                std::fabs(position.y() - obstacle->position().y()) > 2.0,
            "fixture reproduces the untransformed chasing-target error");
    }
  }
  // Empty frames must also be relayed, to clear a previously received target.
  PredictionObstacles empty;
  deepway::simulator::TransformPrediction(
      &empty, origin, CoordinateTransformer(origin, origin));
  Check(empty.prediction_obstacle_size() == 0,
        "empty virtual prediction remains empty");
}

}  // namespace

int main() {
  TestDelayedCaptureDuringTurn<LeadVehicles>();
  TestDelayedCaptureDuringTurn<PredictionObstacles>();
  TestCapturePoseValidation<LeadVehicles>();
  TestCapturePoseValidation<PredictionObstacles>();
  TestFrame562PredictionCapturePose();
  TestRecordedVirtualPredictionGeometry();
  TestStaticVirtualTargetDoesNotFollowClosedEgo();
  if (failures != 0) return 1;
  std::cout << "coordinate transform tests passed\n";
  return 0;
}
