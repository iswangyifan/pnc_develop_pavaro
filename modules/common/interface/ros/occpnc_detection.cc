/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

void OccpncDetectionConversion(
    const std::shared_ptr<perception_em_msgs::msg::TrailerDetection>& msg_ptr,
    OccpncDetection* const proto_ptr) {
  HeaderConversion(msg_ptr->common_header(), proto_ptr->mutable_header());
  proto_ptr->set_valid(msg_ptr->valid());
  proto_ptr->set_angle(msg_ptr->angle());

  auto* localize_pose = proto_ptr->mutable_localize_pose();
  
  localize_pose->set_x(msg_ptr->localize_state().x());
  localize_pose->set_y(msg_ptr->localize_state().y());
  localize_pose->set_theta(msg_ptr->localize_state().theta());

  // 转换 Vector3D[] -> repeated Point3D
  proto_ptr->clear_head_pts();
  for (const auto& vec : msg_ptr->head_pts()) {
    auto* pt = proto_ptr->add_head_pts();
    pt->set_x(vec.x());
    pt->set_y(vec.y());
    pt->set_z(vec.z());
  }

  proto_ptr->clear_body_pts();
  for (const auto& vec : msg_ptr->body_pts()) {
    auto* pt = proto_ptr->add_body_pts();
    pt->set_x(vec.x());
    pt->set_y(vec.y());
    pt->set_z(vec.z());
  }

  // proto_ptr->set_error_code();
}

}  // namespace pnc
}  // namespace deepway