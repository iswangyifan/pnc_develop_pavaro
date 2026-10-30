/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "virtual_scene/virtual_scene_publish.h"

#include <limits>

#include "common/input/debug_lead_offset.h"
#include "common/interface/ros/conversion.h"

namespace deepway {
namespace safety_guardian {
namespace {

void FillPerceptionObstacle(
    const pnc::PerceptionObstacle& proto,
    perception_em_msgs::msg::EmObstacle* obs) {
  obs->set_id(proto.id());
  obs->set_theta(proto.heading());
  obs->set_length(proto.length());
  obs->set_width(proto.width());
  obs->set_height(proto.height());
  obs->set_type(proto.type());
  obs->set_sub_type(proto.sub_type());
  obs->set_is_debug_obstacle(proto.is_debug_obstacle());
  obs->set_tracking_times(proto.tracking_times());
  obs->set_fusion_state(proto.fusion_state());
  obs->set_message_source(proto.message_source());
  pnc::Point3DConversion(proto.position(), obs->mutable_position());
  pnc::Point3DConversion(proto.velocity(), obs->mutable_velocity());
  pnc::Point3DConversion(proto.acceleration(), obs->mutable_acceleration());
  obs->clear_polygon_point();
  for (const auto& point : proto.polygon_point()) {
    pnc::Point3DConversion(point, obs->add_polygon_point());
  }
}

}  // namespace

void FillVirtualPredictionMsg(
    const VirtualSceneTick& tick, uint32_t sequence_num,
    perception_em_msgs::msg::PredictionObstacles* msg,
    const std::string& module_name) {
  if (msg == nullptr) {
    return;
  }
  msg->Clear();
  pnc::Header header = tick.prediction.header();
  header.set_sequence_num(sequence_num);
  header.set_module_name(module_name);
  pnc::HeaderConversion(header, msg->mutable_common_header());
  msg->mutable_local_localize_state()->set_x(
      tick.prediction.localization_pose().x());
  msg->mutable_local_localize_state()->set_y(
      tick.prediction.localization_pose().y());
  msg->mutable_local_localize_state()->set_theta(
      tick.prediction.localization_pose().theta());
  for (const auto& proto_obs : tick.prediction.prediction_obstacle()) {
    auto* out = msg->add_prediction_obstacle();
    FillPerceptionObstacle(proto_obs.perception_obstacle(),
                           out->mutable_perception_obstacle());
    out->set_is_static(proto_obs.is_static());
    out->set_is_caution(proto_obs.is_caution());
    for (const auto& traj : proto_obs.prediction_trajectory()) {
      auto* out_traj = out->add_prediction_trajectory();
      out_traj->set_probability(traj.probability());
      out_traj->set_maneuver_type(traj.maneuver_type());
      for (const auto& point : traj.trajectory().trajectory_point()) {
        pnc::TrajectoryPointConversion(point, out_traj->add_trajectory());
      }
    }
  }
}

int AppendSubscribedVirtualObstacles(
    const pnc::PredictionObstacles& input, pnc::PredictionObstacles* dest,
    std::unordered_map<uint32_t, double>* measurement_times) {
  if (dest == nullptr) {
    return 0;
  }
  const bool dest_was_empty = dest->prediction_obstacle_size() == 0;
  const double measurement_time = input.header().has_timestamp_sec()
      ? input.header().timestamp_sec()
      : std::numeric_limits<double>::quiet_NaN();
  int appended = 0;
  for (const auto& src : input.prediction_obstacle()) {
    if (!src.has_perception_obstacle()) {
      continue;
    }
    const int32_t id = src.perception_obstacle().id();
    if (id < 0 || static_cast<uint32_t>(id) == kDebugLeadObstacleId ||
        id > std::numeric_limits<int32_t>::max() - kSubscribedVirtualIdBase) {
      continue;
    }
    auto* copy = dest->add_prediction_obstacle();
    copy->CopyFrom(src);
    copy->mutable_perception_obstacle()->set_id(id + kSubscribedVirtualIdBase);
    if (measurement_times != nullptr) {
      (*measurement_times)[static_cast<uint32_t>(
          id + kSubscribedVirtualIdBase)] = measurement_time;
    }
    ++appended;
  }
  if (dest_was_empty && appended > 0) {
    dest->mutable_header()->CopyFrom(input.header());
    dest->mutable_localization_pose()->CopyFrom(input.localization_pose());
  }
  return appended;
}

}  // namespace safety_guardian
}  // namespace deepway
