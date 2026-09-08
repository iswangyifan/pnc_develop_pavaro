/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_INTERFACE_ROS_SLAVE_TOPIC_H_
#define COMMON_INTERFACE_ROS_SLAVE_TOPIC_H_

#include <string>
#include <unordered_set>

namespace deepway {
namespace pnc {

// 从板上要加 /slave 前缀的 topic 表，主板保持原名。
// 主从共用的 topic（/perception/em/occ_polygons、/perception/nn/lod）不在表里。
inline const std::unordered_set<std::string>& SlaveRenamedTopics() {
  static const std::unordered_set<std::string> kTopics = {
      "/app_version",
      // csv 里写作 /data_interface/chassis_info，实际 topic 带 /chassis/ 一段
      "/data_interface/chassis/chassis_info",
      "/data_interface/chassis/vehicle_body",
      "/data_interface/hucom/hu_req",
      "/data_interface/sensor/front_radar",
      "/data_interface/sensor/gps_data",
      "/data_interface/sensor/imu_data",
      "/data_interface/sensor/ins_data",
      "/data_interface/sensor/ins_imu_data",
      "/data_interface/sensor/leftfront_radar",
      "/data_interface/sensor/leftrear_radar",
      "/data_interface/sensor/rightfront_radar",
      "/data_interface/sensor/rightrear_radar",
      "/diagnosis_output",
      "/gps_data_flag",
      "/gps_offset_data",
      "/hmi/vehicle_config",
      "/hmi_interface/cmd",
      "/hmi_interface/data",
      "/imu_data_flag",
      "/imu_offset_data",
      "/ins_offset_data",
      "/localization/inner/debugeskf",
      "/localization/output",
      "/master_proxy_resmon",
      "/mcu_data_source/radar",
      "/output_triger_flag",
      "/perception/em/inner/lidar_trailer_detection",
      "/perception/em/inner/obstacles",
      "/perception/em/inner/occ_points",
      "/perception/em/inner/occ_polygons",
      "/perception/em/obstacles",
      "/perception/em/prediction",
      "/perception/em/predictionleadervehicle",
      "/perception/em/safety_related_obstacles",
      "/platoon/config",
      "/pnc/control",
      "/pnc/control_debug",
      "/pnc/planning",
      "/pnc/ref_lines",
      "/pnc/safety_control",
      "/pnc/safety_guardian",
      "/pnc/safety_monitor",
      // "/psc/state_output",
      "/record_bag_st",
      "/sensorparam",
      "/soft/slave_heartbeat",
      "/soft/slave_heartbeat_output",
      "/v2v_comm_status",
      "/vehicle_data_flag",
  };
  return kTopics;
}

// 从板且在表里就加 /slave 前缀，否则原样返回。
inline std::string SlaveTopic(const std::string& master_topic, bool is_slave) {
  if (!is_slave || SlaveRenamedTopics().count(master_topic) == 0) {
    return master_topic;
  }
  return "/slave" + master_topic;
}

// 板角色。node 在 Init 时按 ComponentBase::IsSlave() 写一次，算法层只读。
inline bool& SlaveBoardFlag() {
  static bool is_slave = false;
  return is_slave;
}

inline void SetSlaveBoard(const bool is_slave) { SlaveBoardFlag() = is_slave; }

inline bool IsSlaveBoard() { return SlaveBoardFlag(); }

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_INTERFACE_ROS_SLAVE_TOPIC_H_
