/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {
void OccpncDetectionConversion(
    const std::shared_ptr<perception_em_msgs::msg::OccObstacles>& msg_ptr,
    OccpncDetection* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->mutable_localization_pose()->set_x(msg_ptr->localize_state().x());
  proto_ptr->mutable_localization_pose()->set_y(msg_ptr->localize_state().y());
  proto_ptr->mutable_localization_pose()->set_theta(msg_ptr->localize_state().theta());

  proto_ptr->clear_polygons();
  for (const auto& occ_polygon : msg_ptr->occ_obstacles()) {
    if (occ_polygon.occ_points_size() > 0) {
      auto* polygon = proto_ptr->add_polygons();
      for (const auto& pt : occ_polygon.occ_points()) {
        auto* point = polygon->add_points();
        point->set_x(pt.x());
        point->set_y(pt.y());
      }
    }
  }
}

void OccpncDetectionConversion(
    const std::shared_ptr<perception_em_msgs::msg::OccPolygons>& msg_ptr,
    OccpncDetection* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  // proto_ptr->mutable_localization_pose()->set_x(msg_ptr->localize_state().x());
  // proto_ptr->mutable_localization_pose()->set_y(msg_ptr->localize_state().y());
  // proto_ptr->mutable_localization_pose()->set_theta(msg_ptr->localize_state().theta());

  proto_ptr->clear_polygons();
  for (const auto& occ_polygon : msg_ptr->occ_polygons()) {
    if (occ_polygon.points_size() > 0) {
      auto* polygon = proto_ptr->add_polygons();
      for (const auto& pt : occ_polygon.points()) {
        auto* point = polygon->add_points();
        point->set_x(pt.x());
        point->set_y(pt.y());
      }
    }
  }
}
}  // namespace pnc
}  // namespace deepway