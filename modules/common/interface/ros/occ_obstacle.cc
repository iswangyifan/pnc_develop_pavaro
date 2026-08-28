/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
// #include "common/logger/logger.h"

namespace deepway {
namespace pnc {

void EmOccObstaclesConversion(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg_ptr,
    EmOccObstacles* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());

  proto_ptr->mutable_localization_pose()->set_x(msg_ptr->localize_state().x());
  proto_ptr->mutable_localization_pose()->set_y(msg_ptr->localize_state().y());
  proto_ptr->mutable_localization_pose()->set_theta(msg_ptr->localize_state().theta());

  proto_ptr->clear_occ_obstacles();
  for (const auto& occ_obstacle : msg_ptr->occ_obstacles()) {
    auto* occ_obstacle_ptr = proto_ptr->add_occ_obstacles();
    occ_obstacle_ptr->set_id(occ_obstacle.id());

    occ_obstacle_ptr->clear_points();
    for (const auto& pt : occ_obstacle.occ_points()) {
      auto* point = occ_obstacle_ptr->add_points();
      point->set_x(pt.x());
      point->set_y(pt.y());
    }

    Point3DConversion(occ_obstacle.velocity(), occ_obstacle_ptr->mutable_velocity());
    Point3DConversion(occ_obstacle.acceleration(), occ_obstacle_ptr->mutable_acceleration());

    occ_obstacle_ptr->set_type(static_cast<PerceptionObstacle::Type>(occ_obstacle.type()));
    occ_obstacle_ptr->set_sub_type(
      static_cast<PerceptionObstacle::SubType>(occ_obstacle.sub_type()));
    occ_obstacle_ptr->set_tracking_time(occ_obstacle.tracking_time());

    occ_obstacle_ptr->clear_lane_ids();
    for (const auto& id : occ_obstacle.lane_ids()) {
      occ_obstacle_ptr->add_lane_ids(id);
    }

    occ_obstacle_ptr->set_fusion_state(occ_obstacle.fusion_state());
    occ_obstacle_ptr->set_platoon_veh_order(occ_obstacle.platoon_veh_order());
  }
}

}  // namespace pnc
}  // namespace deepway