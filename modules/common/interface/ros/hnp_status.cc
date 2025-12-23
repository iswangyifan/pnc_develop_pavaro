/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"
#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

void HNPStatusConversion(
    const std::shared_ptr<chassis_msgs::msg::VehicleBodyInfo>& msg_ptr,
    HNPStatus* const proto_ptr) {
  if (msg_ptr->hnp_work_status() == chassis_msgs::msg::VehicleBodyInfo::HNP_OFF) {
    proto_ptr->set_status(HNPStatus::HNP_OFF);
  } else if (msg_ptr->hnp_work_status() == chassis_msgs::msg::VehicleBodyInfo::HNP_REJECT) {
    proto_ptr->set_status(HNPStatus::HNP_REJECT);
  } else if (msg_ptr->hnp_work_status() == chassis_msgs::msg::VehicleBodyInfo::HNP_READY) {
    proto_ptr->set_status(HNPStatus::HNP_READY);
  } else if (msg_ptr->hnp_work_status() == chassis_msgs::msg::VehicleBodyInfo::HNP_CONTROL) {
    proto_ptr->set_status(HNPStatus::HNP_CONTROL);
  } else if (msg_ptr->hnp_work_status() == chassis_msgs::msg::VehicleBodyInfo::HNP_MRM_1) {
    proto_ptr->set_status(HNPStatus::HNP_MRM_1);
  } else if (msg_ptr->hnp_work_status() == chassis_msgs::msg::VehicleBodyInfo::HNP_MRM_2) {
    proto_ptr->set_status(HNPStatus::HNP_MRM_2);
  } else if (msg_ptr->hnp_work_status() == chassis_msgs::msg::VehicleBodyInfo::HNP_MRM_3) {
    proto_ptr->set_status(HNPStatus::HNP_MRM_3);
  } else if (msg_ptr->hnp_work_status() == chassis_msgs::msg::VehicleBodyInfo::HNP_FAILURE) {
    proto_ptr->set_status(HNPStatus::HNP_FAILURE);
  }
}

} // namespace pnc
} // namespace deepway