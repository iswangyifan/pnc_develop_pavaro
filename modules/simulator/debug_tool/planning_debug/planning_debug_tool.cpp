
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "simulator/debug_tool/planning_debug/planning_debug_tool.h"

#include "planning/common/alarm/alarm.h"
#include "simulator/common/color_bar.h"
#include "common/math/linear_interpolation.h"
#include "common/math/math_utils.h"
#include "simulator/common/line_marker/line_marker.h"
#include "std_msgs/msg/color_rgba.hpp"
#include "common/gflags/global_gflags.h"
#include "common_msgs/msg/vehicle_signal.hpp"
#include "common/util/coordinate.h"
#include "localization_pose.pb.h"

namespace deepway {
namespace simulator {

namespace planning {
namespace plt = matplotlibcpp;

void DebugTool::InitParam() {
  // load yaml param
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  this->declare_parameter<std::string>("control_mode", "KINEMATICS");
  this->declare_parameter<std::string>("truck_config_file", "");
  this->declare_parameter<bool>("publish_clock", false);
  this->declare_parameter<bool>("use_rviz_sh", false);
  std::string gflag_config_file_path, truck_config_file;
  this->get_parameter("gflag_config_file_path", gflag_config_file_path);
  this->get_parameter("control_mode", control_mode_);
  if (control_mode_ == "p") {
    control_mode_ = "PERFECT";
  } else if (control_mode_ == "k") {
    control_mode_ = "KINEMATICS";
  } else if (control_mode_ == "t") {
    control_mode_ = "TORQUE";
  } else if (control_mode_ == "r") {
    control_mode_ = "VEHICLE";
  }
  this->get_parameter("truck_config_file", truck_config_file);
  this->get_parameter("publish_clock", publish_clock_);
  this->get_parameter("use_sim_time", FLAGS_use_sim_time);
  this->get_parameter("use_rviz_sh", use_rviz_sh_);

  // init gflag param
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path);
  FLAGS_truck_config_file = truck_config_file;
  // get truck config
  auto truck_config = deepway::pnc::TruckConfigProvider::GetConfig();

  tractor_rear_to_back_ = truck_config.tractor_config().back_overhang_length();
  tractor_length_ = truck_config.tractor_config().length();
  tractor_width_ = truck_config.tractor_config().width();
  tractor_height_ = truck_config.tractor_config().height();

  trailer_rear_to_back_ = truck_config.trailer_config().back_overhang_length();
  trailer_length_ = truck_config.trailer_config().length();
  trailer_width_ = truck_config.trailer_config().width();
  trailer_height_ = truck_config.trailer_config().height();

  trailer_wheel_base_ = truck_config.trailer_config().wheel_base();
  tractor_rear_axle_to_hitch_ =
      truck_config.tractor_rear_axle_to_hitch();  // d>0 lizhou //d<0 guozhou
}

void DebugTool::SimCmdCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  if (msg->header.frame_id == "planning_chart") {
    ADEBUG << "Receive SimCmd msg: " << msg->header.frame_id << "  "
           << msg->pose.covariance[0];
    if (msg->pose.covariance[0] > 0) {
      open_debug = true;
    } else {
      open_debug = false;
    }
  } else if (msg->header.frame_id == "change_sim_rate") {
    ADEBUG << "Receive SimCmd msg: " << msg->header.frame_id
           << "  sim_rate:" << msg->pose.covariance[0];
    sim_rate_ = msg->pose.covariance[0];
  } else if (msg->header.frame_id == "vld") {
    ADEBUG << "Receive SimCmd msg: " << msg->header.frame_id
           << "  use_vld:" << msg->pose.covariance[0];
    if (msg->pose.covariance[0] > 0) {
      use_vld_ = true;
    } else {
      use_vld_ = false;
    }
  }
}

void DebugTool::ClearTimeOutTopicShow() {
  double now = pnc::Time::NowInSeconds();
  if (now - last_planning_timestamp_ > 0.5) {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker clear_msg;
    clear_msg.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_msg);
    planning_debug_marker_pub_->publish(marker_array);
  }

  if (now - last_reference_lines_timestamp_ > 0.5) {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker clear_msg;
    clear_msg.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_msg);
    pub_debug_marker_->publish(marker_array);
  }
  
  if (now - last_em_obstalces_timestamp_ > 0.5) {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker clear_msg;
    clear_msg.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_msg);
    em_object_marker_pub_->publish(marker_array);
  }

  if (now - last_em_lanes_timestamp_ > 0.5) {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker clear_msg;
    clear_msg.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_msg);
    em_lanes_marker_pub_->publish(marker_array);
  }

  if (now - last_prediction_timestamp_ > 0.5) {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker clear_msg;
    clear_msg.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_msg);
    pred_traj_marker_pub_->publish(marker_array);
  }

  if (now - last_lead_vehicle_tiemstamp_ > 0.5) {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker clear_msg;
    clear_msg.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_msg);
    lead_vehicle_marker_pub_->publish(marker_array);
  }

  if (now - last_localization_timestamp_ > 0.5) {
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker clear_msg;
    clear_msg.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_msg);
    ego_marker_pub_->publish(marker_array);
  }

}

void DebugTool::LocalizationCallback(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  if (!localization_) {
    localization_ =
        std::make_unique<localization_msgs::msg::LocalizeOutput>(*msg);
  } else {
    *localization_ = *msg;
    if (FLAGS_use_utm_coordinate) {
      x_1_ = localization_->global_localize_result.global_level.mercator_x;
      y_1_ = localization_->global_localize_result.global_level.mercator_y;
      theta_1_ = localization_->global_localize_result.global_level.yaw + M_PI_2;
    } else {
      x_1_ = 0.0;
      y_1_ = 0.0;
      theta_1_ = 0.0;
    }
    v_1_ = localization_->local_localize_result.velocity_in_vehicle.x;
    a_1_ = localization_->local_localize_result.linear_acceleration_in_vehicle.x;
    roll_ = localization_->global_localize_result.global_level.roll;
    yawrate_ = localization_->local_localize_result.angular_velocity_in_vehicle.z;
  }
  last_localization_timestamp_ = msg->common_header.timestamp_sec;
  // publish tf
  PublishTF();
}

void DebugTool::PublishTF() {
  geometry_msgs::msg::TransformStamped t;
  // t.header.stamp = this->get_clock()->now();
  t.header.stamp.sec = localization_->common_header.timestamp_sec;
  t.header.stamp.nanosec =
      (localization_->common_header.timestamp_sec - t.header.stamp.sec) * 1e9;
  t.header.frame_id = "local";
  t.child_frame_id = "vehicle";

  t.transform.translation.x = localization_->local_localize_result.position.x;
  t.transform.translation.y = localization_->local_localize_result.position.y;
  t.transform.translation.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0, 0, localization_->local_localize_result.euler_ypr.x);
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  if (FLAGS_use_utm_coordinate) {
    t.transform.translation.x = localization_->global_localize_result.global_level.mercator_x - x_1_;
    t.transform.translation.y = localization_->global_localize_result.global_level.mercator_y - y_1_;
    t.transform.translation.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0, 0, localization_->global_localize_result.global_level.yaw + M_PI_2);
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
  }

  // t.header.frame_id = "vehicle";
  // t.child_frame_id = "local";
  // tf2::Transform tf2_tf;
  // tf2::fromMsg(t.transform, tf2_tf);
  // tf2_tf = tf2_tf.inverse();
  // t.transform = tf2::toMsg(tf2_tf);

  tf_br_->sendTransform(t);
}

void DebugTool::TrailerDetectionCallback(
    const perception_em_msgs::msg::TrailerDetection::SharedPtr msg) {
  trailer_rec_time_ = pnc::Time::NowInSeconds();
  is_trailer_ = msg->valid;
  trailer_angle_ = msg->angle;  // vehicle
}

void DebugTool::TrafficLightsCallback(
    const perception_nn_msgs::msg::Objects::SharedPtr msg) {
  last_traffic_lights_timestamp_ = msg->common_header.timestamp_sec;

  traffic_lights_map_.clear();
  for (auto const& object : msg->objects) {
    if (traffic_lights_map_.find(object.box3d.version) !=
        traffic_lights_map_.end()) {
      continue;
    }
    if (object.type.type ==
        perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN) {
      traffic_lights_map_[object.box3d.version] = Color::RED;
    } else if (object.type.type ==
               perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN_MOVABLE) {
      traffic_lights_map_[object.box3d.version] = Color::GREEN;
    } else if (object.type.type ==
               perception_nn_msgs::msg::Type::OBJECT_TYPE_UNKNOWN_UNMOVABLE) {
      traffic_lights_map_[object.box3d.version] = Color::YELLOW;
    }
  }
}

void DebugTool::EmlanesCallback(
    const perception_em_msgs::msg::EmLanes::SharedPtr msg) {
  em_lane_quality_ = msg->common_header.sequence_num;
  em_lane_source_ = msg->common_header.common_frame_id;
  last_em_lanes_timestamp_ = msg->common_header.timestamp_sec;
  
  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  std::unordered_set<int> emergency_lane_line_ids;
  for (const auto& lane : msg->lane_info) {
    if (lane.lane_type == pnc::LaneType::LAT_EMERGENCY) {
      emergency_lane_line_ids.insert(lane.leftline_id);
      emergency_lane_line_ids.insert(lane.rightline_id);
    }
    if (planning_traj_ != nullptr && lane.lane_id == planning_traj_->lane_id) {
      max_speed_limit_ = lane.max_speed_limit;
    }
  }

  for (const auto& lane_mark : msg->lane_mark) {
    std::vector<deepway::pnc::Vec2d> points;

    if (lane_mark.pts_vehicle_coord.empty()) {
      // 得到每条车道线的方程和起止点
      float c0 = lane_mark.curve_vehicle_coord.c0;
      float c1 = lane_mark.curve_vehicle_coord.c1;
      float c2 = lane_mark.curve_vehicle_coord.c2;
      float c3 = lane_mark.curve_vehicle_coord.c3;
      float s_start = lane_mark.curve_vehicle_coord.start;
      float s_end = lane_mark.curve_vehicle_coord.end;

      // 在起止点区间内采样，得到离散点
      float s_diff = 0.5;
      int16_t n_pnt =
          (s_end > s_start) ? (int16_t(s_end - s_start) / s_diff) : 0;
      for (int16_t i = 0; i < n_pnt; i++) {
        double x = s_start + float(i) * s_diff - x_1_;
        double y = c0 + c1 * x + c2 * x * x + c3 * x * x * x - y_1_;
        points.emplace_back(x, y);
      }
    } else {
      double s_diff = 5.0;
      for (const auto& it : lane_mark.pts_vehicle_coord) {
        if (points.empty()) {
          points.emplace_back(it.x - x_1_, it.y - y_1_);
        } else {
          deepway::pnc::Vec2d last_pt = points.back();
          if (std::hypot(it.x - x_1_ - last_pt.x(), it.y - y_1_ - last_pt.y()) > s_diff) {
            points.emplace_back(it.x - x_1_, it.y - y_1_);
          }
        }
      }
    }

    int new_id = 0;
    if (marker_array.markers.empty()) {
      new_id = 0;
    } else {
      new_id = marker_array.markers.back().id + 1;
    }

    if (lane_mark.type == 1 && emergency_lane_line_ids.find(lane_mark.id) ==
                                   emergency_lane_line_ids.end()) {
      // sigle dash line
      SingleDashLine sdl(3, 3);
      sdl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        sdl.set_frame_id("local");
      }
      // sdl.set_lifetime_in_seconds(0.2);
      sdl.set_scale(0.15, 0.15, 0.15);
      sdl.set_points(points);
      sdl.set_rgba(1.0, 1.0, 1.0, 0.5);
      sdl.set_ns("other_lane");
      const auto& markers = sdl.GetMarkers(new_id);
      for (const auto& marker : markers) {
        marker_array.markers.push_back(marker);
      }
    } else {
      // single solid line
      SingleSolidLine ssl;
      ssl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        ssl.set_frame_id("local");
      }
      // ssl.set_lifetime_in_seconds(0.2);
      ssl.set_scale(0.15, 0.15, 0.15);
      ssl.set_points(points);
      ssl.set_rgba(1.0, 1.0, 1.0, 0.5);
      ssl.set_ns("other_lane");
      if (emergency_lane_line_ids.find(lane_mark.id) !=
          emergency_lane_line_ids.end()) {
        ssl.set_rgba(1.0, 1.0, 1.0, 0.75);
        ssl.set_ns("emergency_lane");
      }
      marker_array.markers.push_back(ssl.GetMarker(new_id));
    }
  }

  // lane_center_lines
  double s_step = 0.0;
  for (const auto& lane_info : msg->lane_info) {
    std::vector<deepway::pnc::Vec2d> points;

    if (lane_info.pts_center.empty()) {
      // 得到每条车道线的方程和起止点
      float c0 = lane_info.curve_center.c0;
      float c1 = lane_info.curve_center.c1;
      float c2 = lane_info.curve_center.c2;
      float c3 = lane_info.curve_center.c3;
      float s_start = lane_info.curve_center.start;
      float s_end = lane_info.curve_center.end;

      // 在起止点区间内采样，得到离散点
      float s_diff = 0.5;
      int16_t n_pnt =
          (s_end > s_start) ? (int16_t(s_end - s_start) / s_diff) : 0;
      for (int16_t i = 0; i < n_pnt; i++) {
        double x = s_start + float(i) * s_diff;
        double y = c0 + c1 * x + c2 * x * x + c3 * x * x * x - x_1_;
        points.emplace_back(x - x_1_, y - y_1_);
      }
    } else {
      double s_diff = 5.0;
      for (const auto& it : lane_info.pts_center) {
        if (points.empty()) {
          points.emplace_back(it.x - x_1_, it.y - y_1_);
        } else {
          deepway::pnc::Vec2d last_pt = points.back();
          if (std::hypot(it.x - x_1_ - last_pt.x(), it.y - y_1_ - last_pt.y()) >
              s_diff) {
            points.emplace_back(it.x - x_1_, it.y - y_1_);
          }
        }
      }
    }

    int new_id = 0;
    if (marker_array.markers.empty()) {
      new_id = 0;
    } else {
      new_id = marker_array.markers.back().id + 1;
    }

    // single solid line
    SingleSolidLine ssl;
    ssl.set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ssl.set_frame_id("local");
    }
    // ssl.set_lifetime_in_seconds(0.2);
    ssl.set_scale(0.15, 0.15, 0.15);
    ssl.set_points(points);
    ssl.set_rgba(1.0, 0.0, 0.0, 0.2);
    ssl.set_ns("center_line");
    marker_array.markers.push_back(ssl.GetMarker(new_id));

    ShowLaneID(s_step, std::to_string(lane_info.lane_id),
               std::to_string(lane_info.lane_order), points, &marker_array);
    s_step += 5.0;

    // stop line
    if (lane_info.roadmark_id != 0 && lane_info.roadmark_type == 5) {
      // marker
      visualization_msgs::msg::Marker stop_line_marker;
      stop_line_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        stop_line_marker.header.frame_id = "local";
      }
      stop_line_marker.ns = "stop_line";
      if (marker_array.markers.empty()) {
        stop_line_marker.id = 0;
      } else {
        stop_line_marker.id = marker_array.markers.back().id + 1;
      }
      stop_line_marker.type = visualization_msgs::msg::Marker::CUBE;
      stop_line_marker.action = visualization_msgs::msg::Marker::ADD;
      pnc::LineSegments line_seg(points);
      double s, l;
      line_seg.GetProjection({lane_info.mark_center.x - x_1_, lane_info.mark_center.y - y_1_},
                             &s, &l);
      double previous_x, previous_y;
      double previous_s = s - 1.0;
      line_seg.GetXY(previous_s, &previous_x, &previous_y);
      double project_x, project_y;
      line_seg.GetXY(s, &project_x, &project_y);
      double heading = (pnc::Vec2d(project_x, project_y) -
                        pnc::Vec2d(previous_x, previous_y))
                           .Angle();
      tf2::Quaternion temp_qua;
      temp_qua.setRPY(0.0, 0.0, heading);
      stop_line_marker.pose.orientation.x = temp_qua.x();
      stop_line_marker.pose.orientation.y = temp_qua.y();
      stop_line_marker.pose.orientation.z = temp_qua.z();
      stop_line_marker.pose.orientation.w = temp_qua.w();
      stop_line_marker.pose.position.x = project_x;
      stop_line_marker.pose.position.y = project_y;
      stop_line_marker.pose.position.z = 0.0;
      stop_line_marker.scale.x = 0.3;
      stop_line_marker.scale.y = lane_info.width;
      stop_line_marker.scale.z = 4;
      stop_line_marker.color.a = 1.0;
      stop_line_marker.color.r = 1.0;
      stop_line_marker.color.g = 1.0;
      stop_line_marker.color.b = 1.0;
      marker_array.markers.push_back(stop_line_marker);
      // info
      visualization_msgs::msg::Marker info_text;
      info_text.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        info_text.header.frame_id = "local";
      }
      info_text.ns = "stop_line_info";
      if (marker_array.markers.empty()) {
        info_text.id = 0;
      } else {
        info_text.id = marker_array.markers.back().id + 1;
      }
      info_text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      info_text.action = visualization_msgs::msg::Marker::ADD;
      info_text.scale.x = 0.1;
      info_text.scale.y = 1;
      info_text.scale.z = 1;
      info_text.color.r = 1.0;
      info_text.color.g = 1.0;
      info_text.color.b = 1.0;
      info_text.color.a = 0.4;
      info_text.pose.position.x = lane_info.mark_center.x - x_1_;
      info_text.pose.position.y = lane_info.mark_center.y - y_1_;
      info_text.pose.position.z = 0.0;
      info_text.text = "STOP_LINE";
      marker_array.markers.push_back(info_text);
      // traffic light
      if (!use_rviz_sh_ && pnc::Time::NowInSeconds() - last_traffic_lights_timestamp_ < 0.5) {
        for (const auto& light : traffic_lights_map_) {
          std::string current_lane_id = std::to_string(lane_info.lane_id);
          current_lane_id += ',';
          bool traffic_ligth_in_lane = false;
          for (const auto& section : lane_info.hdmap_lane_data) {
            std::string id = std::to_string(section.lane_id);
            id += ',';
            if (light.first.find(id) != std::string::npos) {
              traffic_ligth_in_lane = true;
              break;
            }
          }
          if (traffic_ligth_in_lane) {
            visualization_msgs::msg::Marker traffic_light_marker;
            traffic_light_marker.header.frame_id = "vehicle";
            if (FLAGS_use_utm_coordinate) {
              traffic_light_marker.header.frame_id = "local";
            }
            traffic_light_marker.ns = "traffic_light";
            if (marker_array.markers.empty()) {
              traffic_light_marker.id = 0;
            } else {
              traffic_light_marker.id = marker_array.markers.back().id + 1;
            }
            traffic_light_marker.type = visualization_msgs::msg::Marker::CYLINDER;
            traffic_light_marker.action = visualization_msgs::msg::Marker::ADD;
            traffic_light_marker.scale.x = 2.0;
            traffic_light_marker.scale.y = 2.0;
            traffic_light_marker.scale.z = 0.01;
            traffic_light_marker.color.r = 0.0;
            traffic_light_marker.color.g = 0.0;
            traffic_light_marker.color.b = 0.0;
            traffic_light_marker.color.a = 0.0;
            if (light.second == Color::RED) {
              traffic_light_marker.color.r = 1.0;
              traffic_light_marker.color.g = 0.0;
              traffic_light_marker.color.b = 0.0;
              traffic_light_marker.color.a = 0.5;
            } else if (light.second == Color::GREEN) {
              traffic_light_marker.color.r = 0.0;
              traffic_light_marker.color.g = 1.0;
              traffic_light_marker.color.b = 0.0;
              traffic_light_marker.color.a = 0.5;
            } else if (light.second == Color::YELLOW) {
              traffic_light_marker.color.r = 1.0;
              traffic_light_marker.color.g = 0.8;
              traffic_light_marker.color.b = 0.0;
              traffic_light_marker.color.a = 0.7;
            }
            traffic_light_marker.pose.position.x = project_x;
            traffic_light_marker.pose.position.y = project_y;
            traffic_light_marker.pose.position.z = 3.0;
            marker_array.markers.push_back(traffic_light_marker);
            break;
          }
        }
      }
    }
  }

  // road boundaries
  if (!msg->left_road_boudary.empty()) {
    double s_diff = 5.0;
    std::vector<deepway::pnc::Vec2d> left_boundary_points;
    for (const auto& it : msg->left_road_boudary) {
      if (left_boundary_points.empty()) {
        left_boundary_points.emplace_back(it.x - x_1_, it.y - y_1_);
      } else {
        deepway::pnc::Vec2d last_pt = left_boundary_points.back();
        if (std::hypot(it.x - x_1_ - last_pt.x(), it.y - y_1_ - last_pt.y()) >
            s_diff) {
          left_boundary_points.emplace_back(it.x - x_1_, it.y - y_1_);
        }
      }
    }
    int new_id = 0;
    if (marker_array.markers.empty()) {
      new_id = 0;
    } else {
      new_id = marker_array.markers.back().id + 1;
    }
    // single solid line
    SingleSolidLine ssl;
    ssl.set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ssl.set_frame_id("local");
    }
    // ssl.set_lifetime_in_seconds(0.2);
    ssl.set_scale(0.15, 0.15, 0.15);
    ssl.set_points(left_boundary_points);
    ssl.set_rgba(1.0, 0, 0.0, 0.8);
    ssl.set_ns("left_road_boundary");
    marker_array.markers.push_back(ssl.GetMarker(new_id));
  }
  if (!msg->right_road_boudary.empty()) {
    double s_diff = 5.0;
    std::vector<deepway::pnc::Vec2d> right_boundary_points;
    for (const auto& it : msg->right_road_boudary) {
      if (right_boundary_points.empty()) {
        right_boundary_points.emplace_back(it.x - x_1_, it.y - y_1_);
      } else {
        deepway::pnc::Vec2d last_pt = right_boundary_points.back();
        if (std::hypot(it.x - x_1_ - last_pt.x(), it.y - y_1_ - last_pt.y()) >
            s_diff) {
          right_boundary_points.emplace_back(it.x - x_1_, it.y - y_1_);
        }
      }
    }
    int new_id = 0;
    if (marker_array.markers.empty()) {
      new_id = 0;
    } else {
      new_id = marker_array.markers.back().id + 1;
    }
    // single solid line
    SingleSolidLine ssl;
    ssl.set_frame_id("vehicle");
    if (FLAGS_use_utm_coordinate) {
      ssl.set_frame_id("local");
    }
    // ssl.set_lifetime_in_seconds(0.2);
    ssl.set_scale(0.15, 0.15, 0.15);
    ssl.set_points(right_boundary_points);
    ssl.set_rgba(0.0, 0.0, 1.0, 0.8);
    ssl.set_ns("right_road_boundary");
    marker_array.markers.push_back(ssl.GetMarker(new_id));
  }

  em_lanes_marker_pub_->publish(marker_array);
}

void DebugTool::VldCallback(
    const perception_nn_msgs::msg::LaneLines::SharedPtr msg) {
  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  if (!use_vld_) {
    vld_marker_pub_->publish(marker_array);
    return;
  }

  for (const auto& laneline : msg->lanelines) {
    ADEBUG << "laneline id: " << laneline.id;

    std::vector<deepway::pnc::Vec2d> points;
    for (const auto& point : laneline.line3d[0].points) {
      double x_rotated = point.x * cos(theta_1_) - point.y * sin(theta_1_);
      double y_rotated = point.x * sin(theta_1_) + point.y * cos(theta_1_);
      points.emplace_back(x_rotated, y_rotated);
    }
    
    int new_id = 0;
    if (marker_array.markers.empty()) {
      new_id = 0;
    } else {
      new_id = marker_array.markers.back().id + 1;
    }

    // 实线: 1、3、5、7，虚线: 2、4、6、8，路沿: 9
    ADEBUG << "line3d type: " << laneline.line3d[0].type.laneline_type;
    if (laneline.line3d[0].type.laneline_type == 1 ||
        laneline.line3d[0].type.laneline_type == 3 ||
        laneline.line3d[0].type.laneline_type == 5 ||
        laneline.line3d[0].type.laneline_type == 7) {
      // sigle dash line
      SingleDashLine sdl(3, 3);
      sdl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        sdl.set_frame_id("local");
      }
      // sdl.set_lifetime_in_seconds(0.2);
      sdl.set_scale(0.15, 0.15, 0.15);
      sdl.set_points(points);
      sdl.set_rgba(0.0, 0.361, 1.0, 1.0);
      sdl.set_ns("other_lane");
      const auto& markers = sdl.GetMarkers(new_id);
      for (const auto& marker : markers) {
        marker_array.markers.push_back(marker);
      }
    } else if (laneline.line3d[0].type.laneline_type == 2 ||
               laneline.line3d[0].type.laneline_type == 4 ||
               laneline.line3d[0].type.laneline_type == 6 ||
               laneline.line3d[0].type.laneline_type == 8) {
      // single solid line
      SingleSolidLine ssl;
      ssl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        ssl.set_frame_id("local");
      }
      // ssl.set_lifetime_in_seconds(0.2);
      ssl.set_scale(0.15, 0.15, 0.15);
      ssl.set_points(points);
      ssl.set_rgba(0.0, 0.361, 1.0, 1.0);
      ssl.set_ns("other_lane");
      marker_array.markers.push_back(ssl.GetMarker(new_id));          
    } else {
      // gurb line
      SingleSolidLine ssl;
      ssl.set_frame_id("vehicle");
      if (FLAGS_use_utm_coordinate) {
        ssl.set_frame_id("local");
      }
      // ssl.set_lifetime_in_seconds(0.2);
      ssl.set_scale(0.15, 0.15, 0.15);
      ssl.set_points(points);
      ssl.set_rgba(1, 0.624, 0, 1.0);
      ssl.set_ns("other_lane");
      marker_array.markers.push_back(ssl.GetMarker(new_id));   
    }
  }

  vld_marker_pub_->publish(marker_array);
}

void DebugTool::ShowLaneID(
    const double& s_step, const std::string& lane_id,
    const std::string& lane_order,
    const std::vector<deepway::pnc::Vec2d>& center_pts,
    visualization_msgs::msg::MarkerArray* const marker_array) {
  if (center_pts.empty()) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    marker.header.frame_id = "local";
  }
  marker.ns = "lane_id";

  marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.z = 1.5;
  marker.color.r = 0.0;
  marker.color.g = 1.0;
  marker.color.b = 1.0;
  marker.color.a = 0.6;

  double s = 0;
  double last_s = 0;

  for (int i = 0; i < center_pts.size(); ++i) {
    deepway::pnc::Vec2d pt = center_pts[i];
    if (i == 0) {
      s = 0;
      last_s = 0;
    } else {
      s += std::hypot(pt.x() - center_pts[i - 1].x(),
                      pt.y() - center_pts[i - 1].y());
    }

    if (i == 0 || i == center_pts.size() - 1 || s - last_s > 100.0) {
      if (marker_array->markers.empty()) {
        marker.id = 0;
      } else {
        marker.id = marker_array->markers.back().id + 1;
      }

      marker.pose.position.x = pt.x();
      marker.pose.position.y = pt.y();
      marker.pose.position.z = 0.0;
      marker.text = lane_id + "(" + lane_order + ")";
      marker_array->markers.push_back(marker);
      if (i == 0) {
        last_s = s + s_step;
      } else {
        last_s = s;
      }
    }
  }
}

void DebugTool::VehicleBodyCallback(
    const chassis_msgs::msg::VehicleBodyInfo::SharedPtr msg) {
  if (!vehicle_body_) {
    vehicle_body_ = std::make_unique<chassis_msgs::msg::VehicleBodyInfo>(*msg);
  } else {
    *vehicle_body_ = *msg;
  }
}

void DebugTool::ChassisInfoCallback(
    const chassis_msgs::msg::ChassisInfo::SharedPtr msg) {
  if (!chassis_info_) {
    chassis_info_ = std::make_unique<chassis_msgs::msg::ChassisInfo>(*msg);
  } else {
    *chassis_info_ = *msg;
  }
}

void DebugTool::SensorparamCallback(
    const calibration_msgs::msg::TransForms::SharedPtr msg) {
  if (!sensorparam_) {
    sensorparam_ = std::make_unique<calibration_msgs::msg::TransForms>(*msg);
  } else {
    *sensorparam_ = *msg;
  }
}

void DebugTool::ReferenceLinesCallback(
      const planning_msgs::msg::ReferenceLines::SharedPtr msg) {
  last_reference_lines_timestamp_ = msg->common_header.timestamp_sec;

  visualization_msgs::msg::MarkerArray debug_marker;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  for (auto iter = msg->reference_lines.begin(); iter != msg->reference_lines.end(); iter++) {
    if (planning_traj_->scenario_type !=
            planning_msgs::msg::Planning::VEHICLE_FOLLOW &&
        iter->type == planning_msgs::msg::ReferenceLine::SOCIAL_VEHICLE) {
      continue;
    }

    visualization_msgs::msg::Marker ref_marker;
    ref_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      ref_marker.header.frame_id = "local";
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.ns = "refline";
    if (debug_marker.markers.empty()) {
      ref_marker.id = 0;
    } else {
      ref_marker.id = debug_marker.markers.back().id + 1;
    }
    ref_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    ref_marker.action = visualization_msgs::msg::Marker::ADD;
    ref_marker.scale.x = 0.1;
    ref_marker.scale.y = 0.1;
    ref_marker.scale.z = 0.1;
    ref_marker.color.r = 0.5;
    ref_marker.color.g = 1.0;
    ref_marker.color.b = 0.0;
    ref_marker.color.a = 0.3f;
    if (iter->type == planning_msgs::msg::ReferenceLine::LEAD_VEHICLE) {
      ref_marker.scale.x = 0.2f;
      ref_marker.scale.y = 0.2f;
      ref_marker.scale.z = 0.2f;
      ref_marker.color.r = 0.5f;
      ref_marker.color.g = 1.0f;
      ref_marker.color.b = 0.0f;
      ref_marker.color.a = 1.0f;
    } else if (iter->type ==
               planning_msgs::msg::ReferenceLine::SOCIAL_VEHICLE) {
      ref_marker.scale.x = 0.12f;
      ref_marker.scale.y = 0.12f;
      ref_marker.scale.z = 0.12f;
      ref_marker.color.r = 1.0f;
      ref_marker.color.g = 1.0f;
      ref_marker.color.b = 0.0f;
      ref_marker.color.a = 0.8f;
    }

    const auto& ref_points = iter->reference_points;
    for (int i = 0; i < ref_points.size(); i++) {
      geometry_msgs::msg::Point point;
      point.x = ref_points[i].x- x_1_;
      point.y = ref_points[i].y - y_1_;
      ref_marker.points.emplace_back(std::move(point));
    }
    debug_marker.markers.push_back(ref_marker);
    CalculateOverlapPoints(*iter, &debug_marker);

    if (iter->type != planning_msgs::msg::ReferenceLine::LEAD_VEHICLE ||
        iter->turn_signal == common_msgs::msg::VehicleSignal::TURN_NONE || 
        (std::fabs(iter->turn_point.x) < 1e-10 && 
         std::fabs(iter->turn_point.y) < 1e-10)) {
      continue;
    }

    visualization_msgs::msg::Marker turn_marker;
    turn_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      turn_marker.header.frame_id = "local";
    }
    // turn_marker.header.stamp = this->get_clock()->now();
    turn_marker.ns = "refline";
    if (debug_marker.markers.empty()) {
      turn_marker.id = 0;
    } else {
      turn_marker.id = debug_marker.markers.back().id + 1;
    }

    turn_marker.type = visualization_msgs::msg::Marker::SPHERE;
    turn_marker.action = visualization_msgs::msg::Marker::ADD;
    turn_marker.pose.position.x = iter->turn_point.x - x_1_;
    turn_marker.pose.position.y = iter->turn_point.y - y_1_;

    turn_marker.pose.position.z = 0.0;
    turn_marker.pose.orientation.x = 0.0;
    turn_marker.pose.orientation.y = 0.0;
    turn_marker.pose.orientation.z = 0.0;
    turn_marker.pose.orientation.w = 1.0;

    turn_marker.scale.x = 2.0f;
    turn_marker.scale.y = 2.0f;
    turn_marker.scale.z = 0.0;
    turn_marker.color.r = 1.0f;
    turn_marker.color.g = 0.65f;
    turn_marker.color.b = 0.0f;
    turn_marker.color.a = 1.0f;

    debug_marker.markers.push_back(turn_marker);

    visualization_msgs::msg::Marker arrow_marker;
    arrow_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      arrow_marker.header.frame_id = "local";
    }
    // arrow_marker.header.stamp = this->get_clock()->now();
    arrow_marker.ns = "refline";
    if (debug_marker.markers.empty()) {
      arrow_marker.id = 0;
    } else {
      arrow_marker.id = debug_marker.markers.back().id + 1;
    }
    arrow_marker.type = visualization_msgs::msg::Marker::ARROW;
    arrow_marker.action = visualization_msgs::msg::Marker::ADD;
    arrow_marker.pose.position.x = iter->turn_point.x - x_1_;
    arrow_marker.pose.position.y = iter->turn_point.y - y_1_;
    arrow_marker.pose.position.z = 0.0;

    tf2::Quaternion q;
    if (iter->turn_signal == common_msgs::msg::VehicleSignal::TURN_LEFT) {
      q.setRPY(0, 0, iter->turn_theta + M_PI_2);
    } else {
      q.setRPY(0, 0, iter->turn_theta - M_PI_2);
    }
    
    arrow_marker.pose.orientation.x = q.x();
    arrow_marker.pose.orientation.y = q.y();
    arrow_marker.pose.orientation.z = q.z();
    arrow_marker.pose.orientation.w = q.w();

    arrow_marker.scale.x = 5.0f;
    arrow_marker.scale.y = 0.5f;
    arrow_marker.scale.z = 0.0001f;
    arrow_marker.color.r = 1.0f;
    arrow_marker.color.g = 0.65f;
    arrow_marker.color.b = 0.0f;
    arrow_marker.color.a = 1.0f;
    debug_marker.markers.push_back(arrow_marker);
  }

  pub_debug_marker_->publish(debug_marker);
}

void DebugTool::OriginReferenceLinesCallback(
      const planning_msgs::msg::ReferenceLines::SharedPtr msg) {
  visualization_msgs::msg::MarkerArray debug_marker;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  for (auto iter = msg->reference_lines.begin(); iter != msg->reference_lines.end(); iter++) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      ref_marker.header.frame_id = "local";
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.ns = "refline";
    if (debug_marker.markers.empty()) {
      ref_marker.id = 0;
    } else {
      ref_marker.id = debug_marker.markers.back().id + 1;
    }
    ref_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    ref_marker.action = visualization_msgs::msg::Marker::ADD;
    ref_marker.scale.x = 0.1;
    ref_marker.scale.y = 0.1;
    ref_marker.scale.z = 0.1;
    ref_marker.color.r = 0.5;
    ref_marker.color.g = 1.0;
    ref_marker.color.b = 0.0;
    ref_marker.color.a = 0.3f;
    if (iter->type == planning_msgs::msg::ReferenceLine::LEAD_VEHICLE) {
      ref_marker.scale.x = 0.2f;
      ref_marker.scale.y = 0.2f;
      ref_marker.scale.z = 0.2f;
      ref_marker.color.r = 0.5f;
      ref_marker.color.g = 1.0f;
      ref_marker.color.b = 0.0f;
      ref_marker.color.a = 1.0f;
    }

    const auto& ref_points = iter->reference_points;
    for (int i = 0; i + 5 < ref_points.size(); i += 10) {
      // 每隔10个点画一条线（5个空隙 + 5个画线）
      geometry_msgs::msg::Point p_start, p_end;
      p_start.x = ref_points[i].x - x_1_;
      p_start.y = ref_points[i].y - y_1_;
      p_end.x = ref_points[i + 5].x - x_1_;
      p_end.y = ref_points[i + 5].y - y_1_;

      ref_marker.points.emplace_back(p_start);
      ref_marker.points.emplace_back(p_end);
    }
    debug_marker.markers.push_back(ref_marker);
  }

  pub_origin_debug_marker_->publish(debug_marker);
}

void DebugTool::CalculateOverlapPoints(
    const planning_msgs::msg::ReferenceLine& reference_line,
    visualization_msgs::msg::MarkerArray* const marker_array) {
  if (!marker_array) {
    return;
  }
 
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    marker.header.frame_id = "local";
  }
  //marker.header.stamp = this->get_clock()->now();
  marker.ns = "refline";
  if (marker_array->markers.empty()) {
    marker.id = 0;
  } else {
    marker.id = marker_array->markers.back().id + 1;
  }
  marker.type = visualization_msgs::msg::Marker::POINTS;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 0.1;
  marker.color.r = 0.5f;
  marker.color.g = 1.0;
  marker.color.b = 0.0;
  marker.color.a = 0.8f;
  
  for (const auto point : reference_line.overlape_points) {
    geometry_msgs::msg::Point pt;
    pt.x = point.x - x_1_;
    pt.y = point.y - y_1_;
    marker.points.emplace_back(std::move(pt));
  }
  marker_array->markers.push_back(marker);
}

// prls
void DebugTool::CalculateOverlapPoints(
    const perception_em_msgs::msg::PredictionReferenceLine& reference_line,
    visualization_msgs::msg::MarkerArray* const marker_array) {
  if (!marker_array) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    marker.header.frame_id = "local";
  }
  //marker.header.stamp = this->get_clock()->now();
  marker.ns = "refline";
  if (marker_array->markers.empty()) {
    marker.id = 0;
  } else {
    marker.id = marker_array->markers.back().id + 1;
  }
  marker.type = visualization_msgs::msg::Marker::POINTS;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 0.1;
  marker.color.r = 1.0;
  marker.color.g = 1.0;
  marker.color.b = 0.0;
  marker.color.a = 0.8f;

  for (const auto point : reference_line.overlap_points) {
    geometry_msgs::msg::Point pt;
    pt.x = point.x - x_1_;
    pt.y = point.y - y_1_;
    marker.points.emplace_back(std::move(pt));
  }
  marker_array->markers.push_back(marker);
}

void DebugTool::PRLsCallback(
      const perception_em_msgs::msg::PredictionReferenceLines::SharedPtr msg) {
  visualization_msgs::msg::MarkerArray debug_marker;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  for (auto iter = msg->prls.begin();
       iter != msg->prls.end(); iter++) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      ref_marker.header.frame_id = "local";
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.ns = "refline";
    if (debug_marker.markers.empty()) {
      ref_marker.id = 0;
    } else {
      ref_marker.id = debug_marker.markers.back().id + 1;
    }
    ref_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    ref_marker.action = visualization_msgs::msg::Marker::ADD;
    ref_marker.scale.x = 0.1;
    ref_marker.scale.y = 0.1;
    ref_marker.scale.z = 0.1;
    ref_marker.color.r = 1.0;
    ref_marker.color.g = 1.0;
    ref_marker.color.b = 0.0;
    ref_marker.color.a = 0.3f;
    ADEBUG << "PRL type: " << iter->type;
    if (iter->type ==
        perception_em_msgs::msg::PredictionReferenceLine::LEAD_VEHICLE) {
      ref_marker.scale.x = 0.3f;
      ref_marker.scale.y = 0.3f;
      ref_marker.scale.z = 0.3f;
      ref_marker.color.r = 1.0f;
      ref_marker.color.g = 1.0f;
      ref_marker.color.b = 0.0f;
      ref_marker.color.a = 1.0f;
    }

    const auto& ref_points = iter->reference_points;
    for (int i = 0; i < ref_points.size(); i++) {
      geometry_msgs::msg::Point point;
      point.x = ref_points[i].x- x_1_;
      point.y = ref_points[i].y - y_1_;
      ref_marker.points.emplace_back(std::move(point));
    }
    debug_marker.markers.push_back(ref_marker);
    CalculateOverlapPoints(*iter, &debug_marker);

    // if (iter->type !=
    //         perception_em_msgs::msg::PredictionReferenceLine::LEAD_VEHICLE ||
    //     iter->turn_signal == common_msgs::msg::VehicleSignal::TURN_NONE ||
    //     (std::fabs(iter->turn_point.x) < 1e-10 &&
    //      std::fabs(iter->turn_point.y) < 1e-10)) {
    //   continue;
    // }

    // visualization_msgs::msg::Marker turn_marker;
    // turn_marker.header.frame_id = "vehicle";
    // if (FLAGS_use_utm_coordinate) {
    //   turn_marker.header.frame_id = "local";
    // }
    // // turn_marker.header.stamp = this->get_clock()->now();
    // turn_marker.ns = "refline";
    // if (debug_marker.markers.empty()) {
    //   turn_marker.id = 0;
    // } else {
    //   turn_marker.id = debug_marker.markers.back().id + 1;
    // }

    // turn_marker.type = visualization_msgs::msg::Marker::SPHERE;
    // turn_marker.action = visualization_msgs::msg::Marker::ADD;
    // turn_marker.pose.position.x = iter->turn_point.x - x_1_;
    // turn_marker.pose.position.y = iter->turn_point.y - y_1_;

    // turn_marker.pose.position.z = 0.0;
    // turn_marker.pose.orientation.x = 0.0;
    // turn_marker.pose.orientation.y = 0.0;
    // turn_marker.pose.orientation.z = 0.0;
    // turn_marker.pose.orientation.w = 1.0;

    // turn_marker.scale.x = 2.0f;
    // turn_marker.scale.y = 2.0f;
    // turn_marker.scale.z = 0.0;
    // turn_marker.color.r = 1.0f;
    // turn_marker.color.g = 0.65f;
    // turn_marker.color.b = 0.0f;
    // turn_marker.color.a = 1.0f;

    // debug_marker.markers.push_back(turn_marker);

    // visualization_msgs::msg::Marker arrow_marker;
    // arrow_marker.header.frame_id = "vehicle";
    // if (FLAGS_use_utm_coordinate) {
    //   arrow_marker.header.frame_id = "local";
    // }
    // // arrow_marker.header.stamp = this->get_clock()->now();
    // arrow_marker.ns = "refline";
    // if (debug_marker.markers.empty()) {
    //   arrow_marker.id = 0;
    // } else {
    //   arrow_marker.id = debug_marker.markers.back().id + 1;
    // }
    // arrow_marker.type = visualization_msgs::msg::Marker::ARROW;
    // arrow_marker.action = visualization_msgs::msg::Marker::ADD;
    // arrow_marker.pose.position.x = iter->turn_point.x - x_1_;
    // arrow_marker.pose.position.y = iter->turn_point.y - y_1_;
    // arrow_marker.pose.position.z = 0.0;

    // tf2::Quaternion q;
    // if (iter->turn_signal == common_msgs::msg::VehicleSignal::TURN_LEFT) {
    //   q.setRPY(0, 0, iter->turn_theta + M_PI_2);
    // } else {
    //   q.setRPY(0, 0, iter->turn_theta - M_PI_2);
    // }

    // arrow_marker.pose.orientation.x = q.x();
    // arrow_marker.pose.orientation.y = q.y();
    // arrow_marker.pose.orientation.z = q.z();
    // arrow_marker.pose.orientation.w = q.w();

    // arrow_marker.scale.x = 5.0f;
    // arrow_marker.scale.y = 0.5f;
    // arrow_marker.scale.z = 0.0001f;
    // arrow_marker.color.r = 1.0f;
    // arrow_marker.color.g = 0.65f;
    // arrow_marker.color.b = 0.0f;
    // arrow_marker.color.a = 1.0f;
    // debug_marker.markers.push_back(arrow_marker);
  }

  ADEBUG << "PRLs to rviz!";
  pub_prediction_debug_marker_->publish(debug_marker);
}
// prls

void DebugTool::PredictionObstaclesCallback(
    const perception_em_msgs::msg::PredictionObstacles::SharedPtr msg) {
  last_prediction_timestamp_ = msg->common_header.timestamp_sec;

  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  prediction_error_code_ = msg->error_code;

  // traj
  for (auto const& pre_obstacle : msg->prediction_obstacle) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      marker.header.frame_id = "local";
    }
    marker.ns = "object_trajectory";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.7;
    marker.scale.y = 0.7;
    marker.scale.z = 0.7;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 0.6;

    for (const auto& pred_traj : pre_obstacle.prediction_trajectory) {
      marker.points.clear();
      for (const auto& traj_point : pred_traj.trajectory) {
        geometry_msgs::msg::Point point;
        point.x = traj_point.path_point.x - x_1_;
        point.y = traj_point.path_point.y - y_1_;
        marker.points.emplace_back(std::move(point));
      }

      if (marker.points.size() >= 2) {
        double dis =
            std::hypot(marker.points.front().x - marker.points.back().x,
                       marker.points.front().y - marker.points.back().y);
        if (dis < 0.5) {
          marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        } else {
          marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        }
      }

      marker_array.markers.push_back(marker);
    }
  }

  //  model
  for (auto const& pre_obstacle : msg->prediction_obstacle) {
    const auto& obstacle = pre_obstacle.perception_obstacle;
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      marker.header.frame_id = "local";
    }
    marker.ns = "object_model";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    // marker.id = obstacle.id;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = obstacle.position.x - x_1_;
    marker.pose.position.y = obstacle.position.y - y_1_;
    marker.pose.position.z = 0.0;
    tf2::Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obstacle.theta);
    marker.pose.orientation.x = temp_qua.x();
    marker.pose.orientation.y = temp_qua.y();
    marker.pose.orientation.z = temp_qua.z();
    marker.pose.orientation.w = temp_qua.w();
    marker.scale.x = obstacle.length;  // obstacle.length;
    marker.scale.y = obstacle.width;   // obstacle.width;
    marker.scale.z = 0.5;
    marker.color.a = 0.7;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
    marker_array.markers.push_back(std::move(marker));
  }

  // info
  for (auto const& pre_obstacle : msg->prediction_obstacle) {
    const auto& obstacle = pre_obstacle.perception_obstacle;
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      marker.header.frame_id = "local";
    }
    marker.ns = "object_info";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    // marker.id = obstacle.id;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.z = 0.5;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;
    marker.pose.position.x = obstacle.position.x - x_1_;
    marker.pose.position.y = obstacle.position.y - y_1_;
    marker.pose.position.z = 0.0;

    auto sign = [](double x) { return (x > 0.0) - (x < 0.0); };
    const double obstacle_speed =
        std::hypot(obstacle.velocity.x, obstacle.velocity.y) *
        sign(obstacle.velocity.x);

    std::stringstream ss;
    ss << std::fixed;
    ss << "id:" << obstacle.id << "\n"
       << "type:" << ToObsTypeString(obstacle.type)
       << " st_type:" << ToObsSubTypeString(obstacle.sub_type) << "\n"
       << "x:" << std::fixed << std::setprecision(3) << obstacle.position.x
       << " y:" << std::fixed << std::setprecision(3) << obstacle.position.y
       << "\n"
       << "heading:" << std::fixed << std::setprecision(3) << obstacle.theta
       << " v:" << std::fixed << std::setprecision(3) << obstacle_speed << "\n"
       << "length:" << std::fixed << std::setprecision(3) << obstacle.length
       << " width:" << std::fixed << std::setprecision(3) << obstacle.width
       << "\n";
    if (!pre_obstacle.prediction_trajectory.empty()) {
      ss << "maneuver_type:"
         << ToPredictionManeuverTypeString(
                pre_obstacle.prediction_trajectory[0].maneuver_type)
         << "\n"
         << "maneuver_pr:" << std::fixed << std::setprecision(3)
         << pre_obstacle.prediction_trajectory[0].probability << "\n";
    }

    marker.text = ss.str();

    marker_array.markers.push_back(std::move(marker));
  }

  // publish marker_array
  pred_traj_marker_pub_->publish(marker_array);
}

void DebugTool::PredictionLeadVehicleCallback(
    const perception_em_msgs::msg::PredictionLeadVehicles::SharedPtr msg_ptr) {
  last_lead_vehicle_tiemstamp_ = msg_ptr->common_header.timestamp_sec;
  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  if (!pre_lead_vehicle_) {
    pre_lead_vehicle_ =
        std::make_unique<perception_em_msgs::msg::PredictionLeadVehicles>(
            *msg_ptr);
  } else {
    *pre_lead_vehicle_ = *msg_ptr;
  }

  if (!psm_state_) {
    lead_vehicle_marker_pub_->publish(marker_array);
    return;
  }

  int lead_vehicle_id = 99990;
  lead_vehicle_id = int(99990) + psm_state_->self_state.vehicle_pos - 1;
  
  perception_em_msgs::msg::PredictionLeadVehicle msg;
  find_lead_vehicle_ = false;
  for (const auto& lead_vehicle : msg_ptr->prediction_lead_vehicle) {
    if (lead_vehicle_id == lead_vehicle.id) {
      msg = lead_vehicle;
      find_lead_vehicle_ = true;
    }
  }
  if (!find_lead_vehicle_) {
    lead_vehicle_marker_pub_->publish(marker_array);
    return;
  }

  if (!lead_vehicle_) {
    lead_vehicle_ = std::make_unique<perception_em_msgs::msg::PredictionLeadVehicle>(msg);
  } else {
    *lead_vehicle_ = msg;
  }

  double x = msg.global_localize_state.x;
  double y = msg.global_localize_state.y;
  double theta = msg.global_localize_state.theta;
  if (!FLAGS_use_utm_coordinate) {
    x = msg.prediction_obstacle.perception_obstacle.position.x;
    y = msg.prediction_obstacle.perception_obstacle.position.y;
    theta = msg.prediction_obstacle.perception_obstacle.theta;
  }


  // display tractor model
  visualization_msgs::msg::Marker tractor_marker;
  // tractor_marker.header.frame_id = "local";
  tractor_marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    tractor_marker.header.frame_id = "local";
  }
  // tractor_marker.header.stamp = this->get_clock()->now();
  tractor_marker.ns = "lead_vehicle";
  if (marker_array.markers.empty()) {
    tractor_marker.id = 0;
  } else {
    tractor_marker.id = marker_array.markers.back().id + 1;
  }
  tractor_marker.type = 1;
  tractor_marker.action = 0;
  // tractor_marker.scale.x = tractor_length_;
  // tractor_marker.scale.y = tractor_width_;
  // tractor_marker.scale.z = tractor_height_;
  tractor_marker.scale.x = msg.prediction_obstacle.perception_obstacle.length;
  tractor_marker.scale.y = msg.prediction_obstacle.perception_obstacle.width;
  tractor_marker.scale.z = msg.prediction_obstacle.perception_obstacle.height;
  // Orange
  tractor_marker.color.b = 0;
  tractor_marker.color.g = 0.65;
  tractor_marker.color.r = 1.0;
  tractor_marker.color.a = 0.4;

  double shift_dis = (tractor_length_) / 2.0 - tractor_rear_to_back_;
  double tractor_box_center_x = x;
  double tractor_box_center_y = y;
  if (FLAGS_use_utm_coordinate) {
    tractor_box_center_x = x + shift_dis * std::cos(theta);
    tractor_box_center_y = y + shift_dis * std::sin(theta);
  }
  tractor_marker.pose.position.x = tractor_box_center_x - x_1_;
  tractor_marker.pose.position.y = tractor_box_center_y - y_1_;
  tractor_marker.pose.position.z = 0.0;
  tf2::Quaternion temp_qua;

  temp_qua.setRPY(0.0, 0.0, theta);
  if (FLAGS_use_utm_coordinate) {
    temp_qua.setRPY(0.0, 0.0, theta);
  }
  tractor_marker.pose.orientation.x = temp_qua.x();
  tractor_marker.pose.orientation.y = temp_qua.y();
  tractor_marker.pose.orientation.z = temp_qua.z();
  tractor_marker.pose.orientation.w = temp_qua.w();
  marker_array.markers.push_back(tractor_marker);

  // display trailer model
  // if (msg.pred_v2v_hmi_veh_conf.towing != 2) {
  //   visualization_msgs::msg::Marker trailer_marker;
  //   trailer_marker.header.frame_id = "vehicle";
  //   if (FLAGS_use_utm_coordinate) {
  //     trailer_marker.header.frame_id = "local";
  //   }
  //   trailer_marker.ns = "trailer";
  //   if (marker_array.markers.empty()) {
  //     trailer_marker.id = 0;
  //   } else {
  //     trailer_marker.id = marker_array.markers.back().id + 1;
  //   }
  //   trailer_marker.type = 1;
  //   trailer_marker.action = 0;
  //   trailer_marker.scale.x = trailer_length_;
  //   trailer_marker.scale.y = trailer_width_;
  //   trailer_marker.scale.z = 0.5;
  //   trailer_marker.color.b = 1.0;
  //   trailer_marker.color.g = 1.0;
  //   trailer_marker.color.r = 0.0;
  //   trailer_marker.color.a = 0.3;

  //   // hinge point
  //   double trailer_angle = theta;
  //   // double hinge_x = 0.0 - tractor_rear_axle_to_hitch_;
  //   // double hinge_y = 0.0;

  //   double hinge_x = x - tractor_rear_axle_to_hitch_ * std::cos(theta);
  //   double hinge_y = y - tractor_rear_axle_to_hitch_ * std::sin(theta);
  //   // trailer point
  //   double trailer_x = hinge_x - trailer_wheel_base_ * std::cos(trailer_angle);
  //   double trailer_y = hinge_y - trailer_wheel_base_ * std::sin(trailer_angle);

  //   shift_dis = (trailer_length_) / 2.0 - trailer_rear_to_back_;
  //   double trailer_box_center_x =
  //       trailer_x + shift_dis * std::cos(trailer_angle);
  //   double trailer_box_center_y =
  //       trailer_y + shift_dis * std::sin(trailer_angle);
  //   trailer_marker.pose.position.x = trailer_box_center_x - x_1_;
  //   trailer_marker.pose.position.y = trailer_box_center_y - y_1_;
  //   trailer_marker.pose.position.z = 0.0;
  //   temp_qua.setRPY(0.0, 0.0, trailer_angle);
  //   trailer_marker.pose.orientation.x = temp_qua.x();
  //   trailer_marker.pose.orientation.y = temp_qua.y();
  //   trailer_marker.pose.orientation.z = temp_qua.z();
  //   trailer_marker.pose.orientation.w = temp_qua.w();
  //   marker_array.markers.push_back(trailer_marker);
  // }

  // prediction traj
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    marker.header.frame_id = "local";
  }
  marker.ns = "lead_vehicle_trajectory";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 0.7;
  marker.scale.y = 0.7;
  marker.scale.z = 0.7;
  marker.color.r = 1.0;
  marker.color.g = 1.0;
  marker.color.b = 1.0;
  marker.color.a = 0.6;

  marker.points.clear();
  for (const auto& traj : msg.prediction_obstacle.prediction_trajectory) {
    for (const auto& traj_point : traj.trajectory) {
      geometry_msgs::msg::Point point;
      point.x = traj_point.path_point.x - x_1_;
      point.y = traj_point.path_point.y - y_1_;
      marker.points.emplace_back(std::move(point));
    }
  }

  if (marker.points.size() >= 2) {
    double dis =
        std::hypot(marker.points.front().x - marker.points.back().x,
                   marker.points.front().y - marker.points.back().y);
    if (dis < 0.5) {
      marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    } else {
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    }
  }

  marker_array.markers.push_back(marker);

  lead_vehicle_marker_pub_->publish(marker_array);
}

void DebugTool::EmObstaclesCallback(
    const perception_em_msgs::msg::EmObstacles::SharedPtr msg) {
  last_em_obstalces_timestamp_ = msg->common_header.timestamp_sec;

  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  // model
  for (auto const& obstacle : msg->em_obstacle) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      marker.header.frame_id = "local";
    }
    marker.ns = "object_model";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    // marker.id = obstacle.id;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = obstacle.position.x - x_1_;
    marker.pose.position.y = obstacle.position.y - y_1_;
    marker.pose.position.z = obstacle.position.z;
    tf2::Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obstacle.theta);
    marker.pose.orientation.x = temp_qua.x();
    marker.pose.orientation.y = temp_qua.y();
    marker.pose.orientation.z = temp_qua.z();
    marker.pose.orientation.w = temp_qua.w();
    marker.scale.x = obstacle.length;  // obstacle.length;
    marker.scale.y = obstacle.width;   // obstacle.width;
    marker.scale.z = obstacle.height;
    marker.color.a = 0.2;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker_array.markers.push_back(std::move(marker));
  }

  // info
  for (auto const& obstacle : msg->em_obstacle) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      marker.header.frame_id = "local";
    }
    marker.ns = "object_info";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    // marker.id = obstacle.id;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.z = 0.6;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 0.2;
    marker.pose.position.x = obstacle.position.x - x_1_;
    marker.pose.position.y = obstacle.position.y - y_1_;
    marker.pose.position.z = 0.0;

    std::stringstream ss;
    ss << std::fixed;
    // if (msg->common_header.version == 99999) {
    //   ss << "t:" << obstacle.tracking_time << " ";
    // }
    ss << "id:" << obstacle.id << "\n";
    //  << "type:" << ToObsTypeString(obstacle.type)
    //  << " st_type:" << ToObsSubTypeString(obstacle.sub_type) << "\n"
    //  << "x:" << obstacle.position.x << " y:" << obstacle.position.y << "\n"
    //  << "heading:" << obstacle.theta
    //  << " v:" << std::hypot(obstacle.velocity.x, obstacle.velocity.y) <<
    //  "\n";
    marker.text = ss.str();

    marker_array.markers.push_back(std::move(marker));
  }

  em_object_marker_pub_->publish(marker_array);
}

void DebugTool::PlanningTrajCallback(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  if (!planning_traj_) {
    planning_traj_ = std::make_unique<planning_msgs::msg::Planning>(*msg);
  } else {
    *planning_traj_ = *msg;
  }
  // publish planning traj debug info
  PublishPlanningDebugInfo();
  // publish planning
  PublishPlanningOverlayText();

  // 
  PublishTrackMarker();

  UpdateDynamicModelWithPerfectControl();
}

void DebugTool::UpdateDynamicModelWithPerfectControl() {
  if (!planning_traj_) {
    return;
  }

  double current_time = this->get_clock()->now().seconds();
  const auto& traj_points = planning_traj_->trajectory_point;
  int size = traj_points.size();
  if (size == 0) {
    prev_point_index_ = next_point_index_;
  } else if (size == 1) {
    const auto& point = traj_points.front();
    x_1_plannning_loop_ = point.path_point.x;
    y_1_plannning_loop_ = point.path_point.y;
    theta_1_plannning_loop_ = point.path_point.theta;
    prev_point_index_ = next_point_index_;
  } else {
    for (int i = 0; i < size; i++) {
      next_point_index_ = i;
      if (traj_points[i].relative_time +
              planning_traj_->common_header.timestamp_sec >
          current_time) {
        break;
      }
    }

    prev_point_index_ = std::max(0, next_point_index_ - 1);
    prev_point_ = traj_points[prev_point_index_];
    next_point_ = traj_points[next_point_index_];

    if (next_point_index_ == prev_point_index_) {
      x_1_plannning_loop_ = next_point_.path_point.x;
      y_1_plannning_loop_ = next_point_.path_point.y;
      theta_1_plannning_loop_ = next_point_.path_point.theta;
    } else if (current_time >= next_point_.relative_time + planning_traj_->common_header.timestamp_sec) {
      x_1_plannning_loop_ = next_point_.path_point.x;
      y_1_plannning_loop_ = next_point_.path_point.y;
      theta_1_plannning_loop_ = next_point_.path_point.theta;
    } else {
      double ratio = (current_time -
                      planning_traj_->common_header.timestamp_sec) /
                     (next_point_.relative_time - prev_point_.relative_time);
      x_1_plannning_loop_ =
          pnc::lerp(prev_point_.path_point.x, next_point_.path_point.x, ratio);
      y_1_plannning_loop_ =
          pnc::lerp(prev_point_.path_point.y, next_point_.path_point.y, ratio);
      theta_1_plannning_loop_ = pnc::AngleSlerp(prev_point_.path_point.theta,
                                 next_point_.path_point.theta, ratio);
    }
  }
  
  if (control_mode_ == "PERFECT" || control_mode_ == "p") {

    visualization_msgs::msg::MarkerArray marker_array;
    // display tractor model
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_marker);

    visualization_msgs::msg::Marker tractor_marker;
    // tractor_marker.header.frame_id = "local";
    tractor_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      tractor_marker.header.frame_id = "local";
    }
    // tractor_marker.header.stamp = this->get_clock()->now();
    tractor_marker.ns = "tractor";
    if (marker_array.markers.empty()) {
      tractor_marker.id = 0;
    } else {
      tractor_marker.id = marker_array.markers.back().id + 1;
    }
    tractor_marker.type = 1;
    tractor_marker.action = 0;
    tractor_marker.scale.x = tractor_length_;
    tractor_marker.scale.y = tractor_width_;
    tractor_marker.scale.z = tractor_height_;
    tractor_marker.color.b = 1;
    tractor_marker.color.g = 1;
    tractor_marker.color.r = 1;
    tractor_marker.color.a = 0.5;

    double shift_dis = (tractor_length_) / 2.0 - tractor_rear_to_back_;

    tractor_marker.pose.position.x = x_1_plannning_loop_ + shift_dis * std::cos(theta_1_plannning_loop_);
    tractor_marker.pose.position.y = y_1_plannning_loop_ + shift_dis * std::sin(theta_1_plannning_loop_);
    tractor_marker.pose.position.z = 0.0;
    tf2::Quaternion temp_qua;

    temp_qua.setRPY(0.0, 0.0, 0.0);
    temp_qua.setRPY(0.0, 0.0, theta_1_plannning_loop_);
    tractor_marker.pose.orientation.x = temp_qua.x();
    tractor_marker.pose.orientation.y = temp_qua.y();
    tractor_marker.pose.orientation.z = temp_qua.z();
    tractor_marker.pose.orientation.w = temp_qua.w();
    marker_array.markers.push_back(tractor_marker);

    ego_planning_loop_marker_pub_->publish(marker_array);
  }

}

void DebugTool::OriginPlanningTrajCallback(
    const planning_msgs::msg::Planning::SharedPtr msg) {
  visualization_msgs::msg::MarkerArray debug_marker;

  //(1)clear marker
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  //(2)traj marker
  visualization_msgs::msg::Marker traj_marker;
  traj_marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    traj_marker.header.frame_id = "local";
  }
  traj_marker.ns = "traj";
  if (debug_marker.markers.empty()) {
    traj_marker.id = 0;
  } else {
    traj_marker.id = debug_marker.markers.back().id + 1;
  }
  traj_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  traj_marker.action = visualization_msgs::msg::Marker::ADD;
  traj_marker.scale.x = 1.0;
  traj_marker.scale.y = 1.0;
  traj_marker.color.r = 1.0;
  traj_marker.color.g = 0.0;
  traj_marker.color.b = 0.0;
  traj_marker.color.a = 1.0;
  for (int i = 0; i < msg->trajectory_point.size(); i++) {
    geometry_msgs::msg::Point point;
    point.x = msg->trajectory_point[i].path_point.x - x_1_;
    point.y = msg->trajectory_point[i].path_point.y - y_1_;
    traj_marker.points.emplace_back(std::move(point));
    std_msgs::msg::ColorRGBA color;
    static const double max_v_threshold = 28.0;
    static const double min_v_threshold = 0.0;
    double val = std::max(std::min(msg->trajectory_point[i].v, max_v_threshold),
                          min_v_threshold);
    double rate =
        1.0 - (val - min_v_threshold) / (max_v_threshold - min_v_threshold);
    deepway::pnc::ColorBar::Instance()->GetRGBRate(rate, &(color.r), &(color.g),
                                                   &(color.b));
    color.a = 0.5;
    traj_marker.colors.push_back(std::move(color));
  }
  debug_marker.markers.push_back(traj_marker);

  origin_planning_debug_marker_pub_->publish(debug_marker);
}

void DebugTool::PsmStateCallback(
    const platoon_control_msgs::msg::PlatoonState::SharedPtr msg) {
  if (!psm_state_) {
    psm_state_ = std::make_unique<platoon_control_msgs::msg::PlatoonState>(*msg);
  } else {
    *psm_state_ = *msg;
  }
}

void DebugTool::LeadVehLocCallback(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  if (!v2v_lead_veh_loc_) {
    v2v_lead_veh_loc_ = std::make_unique<localization_msgs::msg::LocalizeOutput>(*msg);
  } else {
    *v2v_lead_veh_loc_ = *msg;
  }
}

void DebugTool::GenerateChart() {
  plt::backend("TkAgg");
  while (true) {
    if (!open_debug) {
      if (figure_has_opened) {
        plt::close();
        figure_has_opened = false;
      }
      // std::this_thread::yield();
      usleep(1000);
      continue;
    }

    if (!planning_traj_) {
      // std::this_thread::yield();
      usleep(1000);
      continue;
    }

    const auto planning_traj = *planning_traj_;
    const auto& charts = planning_traj.debug.charts;
    int size = charts.size();
    if (size == 0) {
      usleep(1000);
      continue;
    } else {
      if (size <= 4) {
        row_num = size;
        col_num = 1;
      } else if (size == 5 || size == 6) {
        row_num = 3;
        col_num = 2;
      } else if (size == 7 || size == 8) {
        row_num = 4;
        col_num = 2;
      } else if (size == 9) {
        row_num = 3;
        col_num = 3;
      } else {
        row_num = 4;
        if ((size % 4) != 0) {
          col_num = int(size / 4) + 1;
        } else {
          col_num = int(size / 4);
        }
      }
    }

    if (!figure_has_opened) {
      plt::figure_size("Planning Debug Charts", 400 * col_num, 400 * row_num);
      plt::ioff();
      figure_has_opened = true;
    }
    plt::clf();
    plt::figtext(
        0, 0,
        pnc::Time::NowInDateWithSec(planning_traj.common_header.timestamp_sec));
    for (int i = 0; i < size; i++) {
      plt::subplot(row_num, col_num, i + 1);
      // plt::subplots_adjust({{"hspace", 0.4}});
      plt::title(charts[i].title);
      plt::xlim(charts[i].options.x.min, charts[i].options.x.max);
      plt::ylim(charts[i].options.y.min, charts[i].options.y.max);
      if (charts[i].title == "x-y") {
        plt::axis("equal");
      }
      // plt::axis("square");
      plt::xlabel(charts[i].options.x.label_string);
      plt::ylabel(charts[i].options.y.label_string);
      // lines
      for (const auto& line : charts[i].lines) {
        std::vector<double> xx, yy;
        for (const auto& point : line.point) {
          xx.push_back(point.x);
          yy.push_back(point.y);
        }
        auto color = ToColorKeyWord(line.color.r, line.color.g, line.color.b);
        auto line_type = ToLineTypeKeyWord(line.line_type);
        plt::plot(xx, yy,
                  {{"color", color},
                   {"linestyle", line_type},
                   {"label", line.label}});
        if (!line.hide_label_in_legend) {
          plt::legend();
        }
      }
      // polygons
      for (const auto& polygon : charts[i].polygons) {
        std::vector<double> xx, yy;
        for (const auto& point : polygon.point) {
          xx.push_back(point.x);
          yy.push_back(point.y);
        }
        if (!xx.empty()) {
          xx.push_back(xx.front());
          yy.push_back(yy.front());
        }
        auto color =
            ToColorKeyWord(polygon.color.r, polygon.color.g, polygon.color.b);
        plt::plot(xx, yy, {{"color", color}, {"label", polygon.label}});
        if (!polygon.hide_label_in_legend) {
          plt::legend();
        }
      }
    }

    plt::tight_layout();
    // plt::draw();
    plt::pause(0.000011);
  }
}

void DebugTool::PublishClock() {
  while (true) {
    auto t = this->get_clock()->now();
    double sec = double(msg_.clock.sec) + double(msg_.clock.nanosec) / 1.0e9 +
                 (t - real_time_).seconds() * sim_rate_;
    msg_.clock.sec = sec;
    msg_.clock.nanosec = 1.0e9 * (sec - msg_.clock.sec);
    clock_pub_->publish(msg_);
    real_time_ = t;
    usleep(1000);
  }
}

std::string DebugTool::ToColorKeyWord(const float r, const float g,
                                      const float b) {
  if (r < 1e-3 && g < 1e-3 && b < 1e-3) {
    return "black";
  }
  if (r > 1e-3) {
    return "red";
  }
  if (g > 1e-3) {
    return "green";
  }
  if (b > 1e-3) {
    return "blue";
  }
  return "black";
}

std::string DebugTool::ToLineTypeKeyWord(const uint val) {
  if (val == 0) {
    return "solid";
  }
  if (val == 1) {
    return "dashed";
  }
  if (val == 2) {
    return "dotted";
  }
  return "solid";
}

void DebugTool::MarkerTimerCallback() {
  visualization_msgs::msg::MarkerArray marker_array;
  // display tractor model
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  visualization_msgs::msg::Marker tractor_marker;
  // tractor_marker.header.frame_id = "local";
  tractor_marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    tractor_marker.header.frame_id = "local";
  }
  // tractor_marker.header.stamp = this->get_clock()->now();
  tractor_marker.ns = "tractor";
  if (marker_array.markers.empty()) {
    tractor_marker.id = 0;
  } else {
    tractor_marker.id = marker_array.markers.back().id + 1;
  }
  tractor_marker.type = 1;
  tractor_marker.action = 0;
  tractor_marker.scale.x = tractor_length_;
  tractor_marker.scale.y = tractor_width_;
  tractor_marker.scale.z = tractor_height_;
  tractor_marker.color.b = 0.0;
  tractor_marker.color.g = 0.0;
  tractor_marker.color.r = 1.0;
  tractor_marker.color.a = 0.5;

  double shift_dis = (tractor_length_) / 2.0 - tractor_rear_to_back_;
  double tractor_box_center_x = shift_dis;
  double tractor_box_center_y = 0.0;
  if (FLAGS_use_utm_coordinate) {
    tractor_box_center_x = x_1_ + shift_dis * std::cos(theta_1_);
    tractor_box_center_y = y_1_ + shift_dis * std::sin(theta_1_);
  }
  tractor_marker.pose.position.x = tractor_box_center_x - x_1_;
  tractor_marker.pose.position.y = tractor_box_center_y - y_1_;
  tractor_marker.pose.position.z = 0.0;
  tf2::Quaternion temp_qua;

  temp_qua.setRPY(0.0, 0.0, 0.0);
  if (FLAGS_use_utm_coordinate) {
    temp_qua.setRPY(0.0, 0.0, theta_1_);
  }
  tractor_marker.pose.orientation.x = temp_qua.x();
  tractor_marker.pose.orientation.y = temp_qua.y();
  tractor_marker.pose.orientation.z = temp_qua.z();
  tractor_marker.pose.orientation.w = temp_qua.w();
  marker_array.markers.push_back(tractor_marker);

  // display trailer model
  if (is_trailer_ && pnc::Time::NowInSeconds() - trailer_rec_time_ < 1.0) {
    visualization_msgs::msg::Marker trailer_marker;
    trailer_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      trailer_marker.header.frame_id = "local";
    }
    // trailer_marker.header.stamp = this->get_clock()->now();
    trailer_marker.ns = "trailer";
    if (marker_array.markers.empty()) {
      trailer_marker.id = 0;
    } else {
      trailer_marker.id = marker_array.markers.back().id + 1;
    }
    trailer_marker.type = 1;
    trailer_marker.action = 0;
    trailer_marker.scale.x = trailer_length_;
    trailer_marker.scale.y = trailer_width_;
    trailer_marker.scale.z = trailer_height_;
    trailer_marker.color.b = 1.0;
    trailer_marker.color.g = 1.0;
    trailer_marker.color.r = 1.0;
    trailer_marker.color.a = 0.4;

    // hinge point
    double trailer_angle = trailer_angle_ + theta_1_;

    double hinge_x = 0.0 - tractor_rear_axle_to_hitch_;
    double hinge_y = 0.0;
    if (FLAGS_use_utm_coordinate) {
      hinge_x = x_1_ - tractor_rear_axle_to_hitch_ * std::cos(theta_1_);
      hinge_y = y_1_ - tractor_rear_axle_to_hitch_ * std::sin(theta_1_);
    }
    // trailer point
    double trailer_x = hinge_x - trailer_wheel_base_ * std::cos(trailer_angle);
    double trailer_y = hinge_y - trailer_wheel_base_ * std::sin(trailer_angle);

    shift_dis = (trailer_length_) / 2.0 - trailer_rear_to_back_;
    double trailer_box_center_x =
        trailer_x + shift_dis * std::cos(trailer_angle);
    double trailer_box_center_y =
        trailer_y + shift_dis * std::sin(trailer_angle);
    trailer_marker.pose.position.x = trailer_box_center_x - x_1_;
    trailer_marker.pose.position.y = trailer_box_center_y - y_1_;
    trailer_marker.pose.position.z = 0.0;
    temp_qua.setRPY(0.0, 0.0, trailer_angle);
    trailer_marker.pose.orientation.x = temp_qua.x();
    trailer_marker.pose.orientation.y = temp_qua.y();
    trailer_marker.pose.orientation.z = temp_qua.z();
    trailer_marker.pose.orientation.w = temp_qua.w();
    marker_array.markers.push_back(trailer_marker);
  }

  // marker_array.markers.push_back(hinge_marker);
  ego_marker_pub_->publish(marker_array);
  // publish overlay text
  PublishChassisOverlayText();
  // publish routing info
  PublishRouting();

  if (!use_rviz_sh_) {
    ClearTimeOutTopicShow();
  }
  
}

void DebugTool::PublishPlanningDebugInfo() {
  if (!planning_traj_) {
    return;
  }
  last_planning_timestamp_ = planning_traj_->common_header.timestamp_sec;
  visualization_msgs::msg::MarkerArray debug_marker;

  //(1)clear marker
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  //(2.2)path marker — discrete points with cyan-to-magenta gradient
  visualization_msgs::msg::Marker path_marker;
  path_marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    path_marker.header.frame_id = "local";
  }
  path_marker.ns = "path";
  if (debug_marker.markers.empty()) {
    path_marker.id = 0;
  } else {
    path_marker.id = debug_marker.markers.back().id + 1;
  }
  path_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  path_marker.action = visualization_msgs::msg::Marker::ADD;
  path_marker.scale.x = 0.35;
  path_marker.scale.y = 0.35;
  path_marker.scale.z = 0.35;
  path_marker.color.a = 1.0;
  {
    const int total = planning_traj_->path_point.size();
    const int step = std::max(1, total / 120);  // keep ~120 points max
    for (int i = 0; i < total; i += step) {
      geometry_msgs::msg::Point point;
      point.x = planning_traj_->path_point[i].x - x_1_;
      point.y = planning_traj_->path_point[i].y - y_1_;
      path_marker.points.emplace_back(std::move(point));
      // cyan (#00FFFF) → magenta (#FF00FF) gradient
      std_msgs::msg::ColorRGBA color;
      double ratio = static_cast<double>(i) / std::max(1, total - 1);
      color.r = ratio;          // 0 → 1
      color.g = 1.0 - ratio;    // 1 → 0
      color.b = 1.0;            // always 1
      color.a = 0.85;
      path_marker.colors.push_back(std::move(color));
    }
  }
  debug_marker.markers.push_back(path_marker);

  //(2)traj marker
  visualization_msgs::msg::Marker traj_marker;
  traj_marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    traj_marker.header.frame_id = "local";
  }
  traj_marker.ns = "traj";
  if (debug_marker.markers.empty()) {
    traj_marker.id = 0;
  } else {
    traj_marker.id = debug_marker.markers.back().id + 1;
  }
  traj_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  traj_marker.action = visualization_msgs::msg::Marker::ADD;
  traj_marker.scale.x = 1.5;
  traj_marker.scale.y = 1.5;
  traj_marker.color.r = 1.0;
  traj_marker.color.g = 0.0;
  traj_marker.color.b = 0.0;
  traj_marker.color.a = 1.0;
  for (int i = 0; i < planning_traj_->trajectory_point.size(); i++) {
    geometry_msgs::msg::Point point;
    point.x = planning_traj_->trajectory_point[i].path_point.x - x_1_;
    point.y = planning_traj_->trajectory_point[i].path_point.y - y_1_;
    traj_marker.points.emplace_back(std::move(point));
    std_msgs::msg::ColorRGBA color;
    static const double max_v_threshold = 28.0;
    static const double min_v_threshold = 0.0;
    double val = std::max(
        std::min(planning_traj_->trajectory_point[i].v, max_v_threshold),
        min_v_threshold);
    double rate =
        1.0 - (val - min_v_threshold) / (max_v_threshold - min_v_threshold);
    deepway::pnc::ColorBar::Instance()->GetRGBRate(rate, &(color.r), &(color.g),
                                                   &(color.b));
    color.a = 0.5;
    traj_marker.colors.push_back(std::move(color));
  }
  debug_marker.markers.push_back(traj_marker);

  //(3)parking space polygon marker
  if (planning_traj_->parking_space.id >= 0) {
    visualization_msgs::msg::Marker parking_marker;
    parking_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      parking_marker.header.frame_id = "local";
    }
    parking_marker.ns = "parking_space";
    if (debug_marker.markers.empty()) {
      parking_marker.id = 0;
    } else {
      parking_marker.id = debug_marker.markers.back().id + 1;
    }
    parking_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    parking_marker.action = visualization_msgs::msg::Marker::ADD;
    parking_marker.scale.x = 0.3;
    parking_marker.scale.y = 0.3;
    parking_marker.scale.z = 0.3;
    parking_marker.color.b = 0.3;
    parking_marker.color.g = 1.0;
    parking_marker.color.r = 0.3;
    parking_marker.color.a = 0.5;

    for (int i = 0; i < planning_traj_->parking_space.polygon.size(); i++) {
      geometry_msgs::msg::Point point;
      point.x = planning_traj_->parking_space.polygon[i].x - x_1_;
      point.y = planning_traj_->parking_space.polygon[i].y - y_1_;
      parking_marker.points.emplace_back(std::move(point));
    }
    if (!parking_marker.points.empty()) {
      parking_marker.points.emplace_back(parking_marker.points.front());
    }

    debug_marker.markers.push_back(parking_marker);
  }

  //(4)virtual wall
  for (const auto& obs_decision : planning_traj_->obstalce_decision) {
    // virtual wall
    visualization_msgs::msg::Marker wall_marker;
    wall_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      wall_marker.header.frame_id = "local";
    }
    wall_marker.ns = "virtual_wall";
    if (debug_marker.markers.empty()) {
      wall_marker.id = 0;
    } else {
      wall_marker.id = debug_marker.markers.back().id + 1;
    }
    wall_marker.type = visualization_msgs::msg::Marker::CUBE;
    wall_marker.action = visualization_msgs::msg::Marker::ADD;
    wall_marker.pose.position.x = obs_decision.fence_point.x - x_1_;
    wall_marker.pose.position.y = obs_decision.fence_point.y - y_1_;
    wall_marker.pose.position.z = obs_decision.fence_point.z;
    tf2::Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obs_decision.fence_heading);
    wall_marker.pose.orientation.x = temp_qua.x();
    wall_marker.pose.orientation.y = temp_qua.y();
    wall_marker.pose.orientation.z = temp_qua.z();
    wall_marker.pose.orientation.w = temp_qua.w();
    wall_marker.scale.x = 0.2;
    wall_marker.scale.y = 6;
    wall_marker.scale.z = 4;
    wall_marker.color.a = 0.4;
    if (obs_decision.decision_type == 0) {
      // IGNORE
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 1.0;
    } else if (obs_decision.decision_type == 1) {
      // STOP
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 2) {
      // FOLLOW
      wall_marker.color.r = 0.0;
      wall_marker.color.g = 1.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 3) {
      // YIELD
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 4) {
      // OVERTAKE
      wall_marker.color.r = 1.0;
      wall_marker.color.g = 1.0;
      wall_marker.color.b = 0.0;
    } else if (obs_decision.decision_type == 5) {
      // NUDGE
      wall_marker.color.r = 0.0;
      wall_marker.color.g = 1.0;
      wall_marker.color.b = 1.0;
    } else {
      wall_marker.color.r = 0.0;
      wall_marker.color.g = 0.0;
      wall_marker.color.b = 1.0;
    }
    debug_marker.markers.push_back(wall_marker);

    // info
    visualization_msgs::msg::Marker info_text;
    info_text.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      info_text.header.frame_id = "local";
    }
    info_text.ns = "virtual_wall_info";
    if (debug_marker.markers.empty()) {
      info_text.id = 0;
    } else {
      info_text.id = debug_marker.markers.back().id + 1;
    }
    info_text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    info_text.action = visualization_msgs::msg::Marker::ADD;
    info_text.scale.x = 0.1;
    info_text.scale.y = 1;
    info_text.scale.z = 1;
    info_text.color.r = 1.0;
    info_text.color.g = 1.0;
    info_text.color.b = 1.0;
    info_text.color.a = 0.4;
    info_text.pose.position.x = obs_decision.fence_point.x - x_1_;
    info_text.pose.position.y = obs_decision.fence_point.y - 1.8 - y_1_;
    info_text.pose.position.z = obs_decision.fence_point.z;
    std::string decision_info = "";
    if (obs_decision.decision_type == 0) {
      decision_info = "IGNORE";
    } else if (obs_decision.decision_type == 1) {
      decision_info = "STOP";
    } else if (obs_decision.decision_type == 2) {
      decision_info = "FOLLOW";
    } else if (obs_decision.decision_type == 3) {
      decision_info = "YIELD";
    } else if (obs_decision.decision_type == 4) {
      decision_info = "OVERTAKE";
    } else if (obs_decision.decision_type == 5) {
      decision_info = "NUDGE";
    } else {
      decision_info = "UNKNOWN";
    }
    info_text.text = decision_info;
    debug_marker.markers.push_back(info_text);

    visualization_msgs::msg::Marker info_text_1;
    info_text_1.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      info_text_1.header.frame_id = "local";
    }
    info_text_1.ns = "virtual_wall_info";
    if (debug_marker.markers.empty()) {
      info_text_1.id = 0;
    } else {
      info_text_1.id = debug_marker.markers.back().id + 1;
    }
    info_text_1.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    info_text_1.action = visualization_msgs::msg::Marker::ADD;
    info_text_1.scale.x = 0.1;
    info_text_1.scale.y = 0.2;
    info_text_1.scale.z = 0.2;
    info_text_1.color.r = 1.0;
    info_text_1.color.g = 1.0;
    info_text_1.color.b = 1.0;
    info_text_1.color.a = 0.4;
    info_text_1.pose.position.x = obs_decision.fence_point.x - x_1_;
    info_text_1.pose.position.y = obs_decision.fence_point.y - 2.4 - y_1_;
    info_text_1.pose.position.z = obs_decision.fence_point.z;
    std::stringstream ss;
    ss << std::fixed;
    ss << decision_info << "_x:" << obs_decision.fence_point.x << "\n"
       << decision_info << "_y:" << obs_decision.fence_point.y << "\n"
       << "id:" << obs_decision.id << "\n";
    info_text_1.text = ss.str();
    debug_marker.markers.push_back(info_text_1);
  }

  planning_debug_marker_pub_->publish(debug_marker);
}

void DebugTool::PublishPlanningOverlayText() {
  if (!planning_traj_) {
    return;
  }
  // planning overlay
  bool is_platoon = planning_traj_->pattern_type == planning_msgs::msg::Planning::PLATOONING;
  std::string platoon_mode = "";
  if (planning_traj_->platooning_mode == planning_msgs::msg::Planning::FOLLOW_MODE) {
    platoon_mode = "FOLLOW_MODE";
  } else if (planning_traj_->platooning_mode == planning_msgs::msg::Planning::AUTONOMY_MODE) {
    platoon_mode = "AUTONOMY_MODE";
  } else if (planning_traj_->platooning_mode == planning_msgs::msg::Planning::EMERGENCY_MODE) {
    platoon_mode = "EMERGENCY_MODE";
  } else if (planning_traj_->platooning_mode == planning_msgs::msg::Planning::TAIL_JOINING) {
    platoon_mode = "TAIL_JOINING";
  } else if (planning_traj_->platooning_mode == planning_msgs::msg::Planning::MID_JOINING) {
    platoon_mode = "MID_JOINING";
  } else if (planning_traj_->platooning_mode == planning_msgs::msg::Planning::EXTERNAL_JOINING) {
    platoon_mode = "EXTERNAL_JOINING";
  } else if (planning_traj_->platooning_mode == planning_msgs::msg::Planning::TAIL_DEPARTURE) {
    platoon_mode = "TAIL_DEPARTURE";
  } else if (planning_traj_->platooning_mode == planning_msgs::msg::Planning::MID_DEPARTURE) {
    platoon_mode = "MID_DEPARTURE";
  }

  std::string ipts_func_mode = "";
  if (planning_traj_->ipts_function_mode == planning_msgs::msg::Planning::IPTS_NULL_MODE) {
    ipts_func_mode = "NULL";
  } else if (planning_traj_->ipts_function_mode == planning_msgs::msg::Planning::IPTS_LANE_CRUISE_MODE) {
    ipts_func_mode = "LANE_CRUISE";
  } else if (planning_traj_->ipts_function_mode == planning_msgs::msg::Planning::IPTS_PLATOON_FOLLOW_MODE) {
    ipts_func_mode = "PLATOON_FOLLOW";
  } else if (planning_traj_->ipts_function_mode == planning_msgs::msg::Planning::IPTS_VEHICLE_FOLLOW_MODE) {
    ipts_func_mode = "VEHICLE_FOLLOW";
  } else if (planning_traj_->ipts_function_mode == planning_msgs::msg::Planning::IPTS_MRC_MODE) {
    ipts_func_mode = "MRC";
  } 

  rviz_2d_overlay_msgs::msg::OverlayText planning_ov_msg;
  std::stringstream planning_ss;
  planning_ss << "IPTS_function_mode: " << ipts_func_mode << "\n";
  planning_ss << "Planning: " 
              << (is_platoon ? "Platoon - " : "Autonomy ") 
              << (is_platoon ? platoon_mode : "")
              << "\n";
  planning_ss << "timestamp: "
              << pnc::Time::NowInDateWithSec(planning_traj_->common_header.timestamp_sec)
              << " (pub delay: "
              << std::fixed << std::setprecision(0)
              << ((pnc::Time::NowInSeconds() - planning_traj_->common_header.timestamp_sec) * 1000)
              << "ms)"
              << "\n";
  if (is_platoon) {
    planning_ss
      << std::fixed << std::setprecision(1)
      << "THW: "
      << planning_traj_->join_platoon_status.time_headway << "s , "
      << "speed diff: "
      << planning_traj_->join_platoon_status.speed_difference << "kph , "
      << "inter dist: "
      << planning_traj_->join_platoon_status.front_bumper_distance << "m \n"
      << (planning_traj_->join_platoon_status.is_in_same_lane ? "In Same Lane" : "Not In Same Lane")
      << " , "
      << (planning_traj_->join_platoon_status.has_blocking_obstacles ? "Blocked" : "Not Blocked")
      << "\n";
  }

  if (planning_traj_) {
    planning_ss << "scenario_type: ";
    if (planning_traj_->scenario_type ==
        planning_msgs::msg::Planning::LANE_FOLLOW) {
      planning_ss << "LANE_FOLLOW";
    } else if (planning_traj_->scenario_type ==
               planning_msgs::msg::Planning::RAMP) {
      planning_ss << "RAMP";
    } else if (planning_traj_->scenario_type ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER) {
      planning_ss << "EMERGENCY_PULL_OVER";
    } else if (planning_traj_->scenario_type ==
               planning_msgs::msg::Planning::EMERGENCY_STOP) {
      planning_ss << "EMERGENCY_STOP";
    } else if (planning_traj_->scenario_type ==
               planning_msgs::msg::Planning::PLATOON) {
      planning_ss << "PLATOON";
    } else if (planning_traj_->scenario_type ==
               planning_msgs::msg::Planning::VEHICLE_FOLLOW) {
      planning_ss << "VEHICLE_FOLLOW";
    } else if (planning_traj_->scenario_type ==
               planning_msgs::msg::Planning::PLATOON_TOLL_GATE) {
      planning_ss << "PLATOON_TOLL_GATE";
    }
    planning_ss << "\n";

    planning_ss << "stage_type: ";
    if (planning_traj_->stage_type == planning_msgs::msg::Planning::NO_STAGE) {
      planning_ss << "NO_STAGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::LANE_FOLLOW_DEFAULT_STAGE) {
      planning_ss << "LANE_FOLLOW_DEFAULT_STAGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::RAMP_DEFAULT_STAGE) {
      planning_ss << "RAMP_DEFAULT_STAGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_LANE_CHANGE) {
      planning_ss << "EMERGENCY_PULL_OVER_LANE_CHANGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_SLOW_DOWN) {
      planning_ss << "EMERGENCY_PULL_OVER_SLOW_DOWN";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_APPROACH) {
      planning_ss << "EMERGENCY_PULL_OVER_APPROACH";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::EMERGENCY_PULL_OVER_STANDBY) {
      planning_ss << "EMERGENCY_PULL_OVER_STANDBY";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::EMERGENCY_STOP_RECENTER) {
      planning_ss << "EMERGENCY_STOP_RECENTER";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::EMERGENCY_STOP_APPROACH) {
      planning_ss << "EMERGENCY_STOP_APPROACH";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::EMERGENCY_STOP_STANDBY) {
      planning_ss << "EMERGENCY_STOP_STANDBY";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::PLATOON_FOLLOW_STAGE) {
      planning_ss << "PLATOON_FOLLOW_STAGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::PLATOON_AUTONOMOUS_FOLLOW_STAGE) {
      planning_ss << "PLATOON_AUTONOMOUS_FOLLOW_STAGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::VEHICLE_FOLLOW_STAGE) {
      planning_ss << "VEHICLE_FOLLOW_STAGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::TOLL_GATE_STOP_STAGE) {
      planning_ss << "TOLL_GATE_STOP_STAGE";
    } else if (planning_traj_->stage_type ==
               planning_msgs::msg::Planning::TOLL_GATE_CREEP_STAGE) {
      planning_ss << "TOLL_GATE_CREEP_STAGE";
    }
    planning_ss << "\n";

    planning_ss << "trajectory_type: ";
    if (planning_traj_->trajectory_type ==
        planning_msgs::msg::Planning::NORMAL) {
      planning_ss << "NORMAL";
    } else if (planning_traj_->trajectory_type ==
               planning_msgs::msg::Planning::PATH_FALLBACK) {
      planning_ss << "PATH_FALLBACK";
    } else if (planning_traj_->trajectory_type ==
               planning_msgs::msg::Planning::SPEED_FALLBACK) {
      planning_ss << "SPEED_FALLBACK";
    } else if (planning_traj_->trajectory_type ==
               planning_msgs::msg::Planning::TRAJECTORY_FALLBACK) {
      planning_ss << "TRAJECTORY_FALLBACK";
    }
    planning_ss << "\n";

    planning_ss << "target_lane_id: " << planning_traj_->target_lane_id
                << ",   "
                << "ego lane_id: " << planning_traj_->lane_id << "\n"
                << "is_replan: "
                << (planning_traj_->is_replan ? "true" : "false") << ",    "
                << planning_traj_->replan_reason << "\n";
    // << "total_path_length: " << planning_traj_->total_path_length
    // << "\n"
    // << "total_path_time: " << planning_traj_->total_path_time;
    // planning_ss << "\n";
    planning_ss << "lat_shift id: " << planning_traj_->lateral_shift_obstacle.id
                << " dir: "
                << (planning_traj_->lateral_shift_obstacle.direction == 0
                        ? "NONE"
                        : (planning_traj_->lateral_shift_obstacle.direction == 1
                               ? "LEFT"
                               : "RIGHT"))
                << "  dis: " << std::fixed << std::setprecision(2)
                << planning_traj_->lateral_shift_obstacle.distance;
    planning_ss << "\n";

    planning_ss << "lane_change status: ";
    if (planning_traj_->lane_change_status.status ==
        planning_msgs::msg::LaneChangeStatus::LANE_FOLLOW) {
      planning_ss << "LANE_FOLLOW";
    } else if (planning_traj_->lane_change_status.status ==
               planning_msgs::msg::LaneChangeStatus::LANE_CHANGE_PREPARE) {
      planning_ss << "LANE_CHANGE_PREPARE";
    } else if (planning_traj_->lane_change_status.status ==
               planning_msgs::msg::LaneChangeStatus::LANE_CHANGE) {
      planning_ss << "LANE_CHANGE";
    }
    planning_ss << " path_id: " << planning_traj_->lane_change_status.path_id;
    planning_ss << "\n";

    planning_ss << "lane_borrow_status: ";
    if (planning_traj_->lane_borrow_status.side_pass_direction ==
        planning_msgs::msg::LaneBorrowStatus::NONE) {
      planning_ss << "NONE";
    } else if (planning_traj_->lane_borrow_status.side_pass_direction ==
               planning_msgs::msg::LaneBorrowStatus::LEFT_BORROW) {
      planning_ss << "LEFT";
    } else if (planning_traj_->lane_borrow_status.side_pass_direction ==
               planning_msgs::msg::LaneBorrowStatus::RIGHT_BORROW) {
      planning_ss << "RIGHT";
    }
    planning_ss << ", Nudge Obtacle: ";
    planning_ss << planning_traj_->lane_borrow_status.front_static_obstacle_id;
    planning_ss << "\n";

    planning_ss << "turn_signal: ";
    if (planning_traj_->turn_signal ==
        common_msgs::msg::VehicleSignal::TURN_NONE) {
      planning_ss << "TURN_NONE";
    } else if (planning_traj_->turn_signal ==
               common_msgs::msg::VehicleSignal::TURN_LEFT) {
      planning_ss << "TURN_LEFT";
    } else if (planning_traj_->turn_signal ==
               common_msgs::msg::VehicleSignal::TURN_RIGHT) {
      planning_ss << "TURN_RIGHT";
    }
    planning_ss << ",    ";
    planning_ss << "emergency_light: ";
    if (planning_traj_->emergency_light == true) {
      planning_ss << "TRUE";
    } else {
      planning_ss << "FALSE";
    }
    planning_ss << "\n";
    planning_ss << "epb_request: ";
    if (planning_traj_->epb_request == 1) {
      planning_ss << "TRUE";
    } else if (planning_traj_->epb_request == 2) {
      planning_ss << "FALSE";
    } else {
      planning_ss << "INVALID";
    }
    planning_ss << "\n";
    planning_ss << std::setprecision(2)
                << "target_speed: " << planning_traj_->target_speed << " ("
                << std::fixed << std::setprecision(0) << planning_traj_->target_speed * 3.6
                << "km/h)"
                << " limit_speed: " << max_speed_limit_ << " km/h";
    planning_ss << "\n";

    double thw = 2.8;
    double safe_distance = 10.0;
    double vechile_speed = 0.0;
    if (localization_) {
      vechile_speed =
          localization_->local_localize_result.velocity_in_vehicle.x;
    }
    if (!planning_traj_->obstalce_decision.empty()) {
      const auto& obs_decision = planning_traj_->obstalce_decision[0];
      double distance = 0.0;
      planning_ss << "target_obs_id: " << obs_decision.id << ", ";
      if (obs_decision.decision_type == 0) {
        // IGNORE
        distance =
            obs_decision.fence_point.x + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: ignore";
      } else if (obs_decision.decision_type == 1) {
        // STOP
        distance = obs_decision.fence_point.x + safe_distance;
        planning_ss << "x: " << distance << ", "
                    << "type: stop";
      } else if (obs_decision.decision_type == 2) {
        // FOLLOW
        distance =
            obs_decision.fence_point.x + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: follow";
      } else if (obs_decision.decision_type == 3) {
        // YIELD
        distance =
            obs_decision.fence_point.x + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: yield";
      } else if (obs_decision.decision_type == 4) {
        // OVERTAKE
        distance =
            obs_decision.fence_point.x - (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: overtake";
      } else if (obs_decision.decision_type == 5) {
        // NUDGE
        distance =
            obs_decision.fence_point.x + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: nudge";
      } else {
        distance =
            obs_decision.fence_point.x + (vechile_speed * thw + safe_distance);
        planning_ss << "x: " << distance << ", "
                    << "type: ignore";
      }
    } else {
      planning_ss << "target_obstacle id: "
                  << "None"
                  << ", "
                  << "x: "
                  << "None"
                  << ", ";
      planning_ss << "type: None";
    }
    planning_ss << "\n";

    planning_ss << "Version: " << planning_traj_->common_header.version;
    planning_ss << "\n";

    planning_ss << "error_code: "
                << deepway::planning::Alarm::Instance()->ErrorTypeString(
                       static_cast<uint64_t>(planning_traj_->error_code));
    planning_ss << "\n";
  }

  planning_ov_msg.text = planning_ss.str();
  planning_ov_msg.fg_color.a = 1.0;
  planning_ov_msg.fg_color.r = 0.96f;
  planning_ov_msg.fg_color.g = 0.22f;
  planning_ov_msg.fg_color.b = 0.06f;
  planning_ov_msg.width = 200;
  planning_ov_msg.height = 40;
  planning_ov_msg.text_size = 13;
  planning_overlay_pub_->publish(planning_ov_msg);
}

void DebugTool::PublishChassisOverlayText() {
  // chassis overlay
  rviz_2d_overlay_msgs::msg::OverlayText chassis_ov_msg;
  std::stringstream chassis_ss;
  chassis_ss << "Localization:" << "\n";
  // chassis_ss << std::fixed;
  // chassis_ss << "control_mode: " << control_mode_ << "\n"
  //            << "use_trailer: " << (is_trailer_ ? "True" : "False") << "\n";
  // if (is_trailer_) {
  //   chassis_ss << "trailer_angle: " << trailer_angle_ << "\n";
  // }
  // chassis_ss << "publish_clock: " << (publish_clock_ ? "True" : "False")
  //            << "\n";
  if (localization_) {
    chassis_ss
        << "timestamp: "
        << pnc::Time::NowInDateWithSec(localization_->common_header.timestamp_sec)
        << "\n"
        << " (pub delay: " 
        << std::fixed << std::setprecision(0)
        << ((pnc::Time::NowInSeconds() - localization_->common_header.timestamp_sec) * 1000)
        << "ms)"
        << "\n"
        << "lane_id: "
        << localization_->global_localize_result.lane_level.lane_id << "\n"
        << std::fixed << std::setprecision(6)
        << "lon: "
        << localization_->global_localize_result.global_level.longitude << ", "
        << "lat: "
        << localization_->global_localize_result.global_level.latitude << "\n"
        << std::fixed << std::setprecision(2)
        << "local ( " 
        << localization_->local_localize_result.position.x  << ", "
        << localization_->local_localize_result.position.y << ", "
        << localization_->local_localize_result.euler_ypr.x << " )" << "\n"
        << "UTM ( " 
        << localization_->global_localize_result.global_level.mercator_x << ", "
        << localization_->global_localize_result.global_level.mercator_y << ", "
        << (localization_->global_localize_result.global_level.yaw + M_PI_2) << " )"  << "\n"
        << "global state: "
        << int(localization_->global_localize_state) << "\n"
        << "prediction error_code: " << (int)prediction_error_code_ << "\n"
        << std::fixed << std::setprecision(2)
        << "v: " << localization_->local_localize_result.velocity_in_vehicle.x
        << " m/s ("
        << std::fixed << std::setprecision(0)
        << localization_->local_localize_result.velocity_in_vehicle.x * 3.6
        << " km/h)";
  }
  if (chassis_info_) {
    chassis_ss 
        << std::fixed << std::setprecision(2)
        << ", a: " << chassis_info_->acceleration << " m/s2 \n";
  }

  if (vehicle_body_) {
    chassis_ss << "trailer status: "
               << (vehicle_body_->is_trailer_jointed ? "jointed" : "no jointed") << "\n";
    chassis_ss << "HNP status: " << int(vehicle_body_->hnp_work_status) << "\n";
    
    std::string ipts_func_mode_req = "";
    if (vehicle_body_->leader_vehicle_mode_req == 0) {
      ipts_func_mode_req = "0-NULL";
    } else if (vehicle_body_->leader_vehicle_mode_req == 1) {
      ipts_func_mode_req = "1-LANE_CRUISE";
    } else if (vehicle_body_->leader_vehicle_mode_req == 2) {
      ipts_func_mode_req = "2-TRAJECTORY_FOLLOW";
    }
    chassis_ss << "IptsFuncModeReq: " << ipts_func_mode_req << "\n";
  }
  
  chassis_ss << "\n";
  // show platoon info
  if (psm_state_) {
    std::string psm_state;
    if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::OFF) {
      psm_state = "OFF";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::REJECT) {
      psm_state = "REJECT";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::READY) {
      psm_state = "READY";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::LEADER_JOIN_INVITATION) {
      psm_state = "LEADER_JOIN_INVITATION";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::LEADER_JOIN_COMMAND) {
      psm_state = "LEADER_JOIN_COMMAND";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::LEADER_JOIN_COMPLETE) {
      psm_state = "LEADER_JOIN_COMPLETE";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::LEADER_PLATOONING) {
      psm_state = "LEADER_PLATOONING";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::LEADER_JOIN_FAILURE) {
      psm_state = "LEADER_JOIN_FAILURE";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_MANOEUVRE) {
      psm_state = "LEADER_LEAVE_MANOEUVRE";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_OPERATION) {
      psm_state = "LEADER_LEAVE_OPERATION";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::LEADER_LEAVE_FAILURE) {
      psm_state = "LEADER_LEAVE_FAILURE";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_OPERATION) {
      psm_state = "FOLLOW_JOIN_OPERATION";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_MANOEUVRE) {
      psm_state = "FOLLOW_JOIN_MANOEUVRE";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_PLATOONING) {
      psm_state = "FOLLOW_PLATOONING";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_JOIN_FAILURE) {
      psm_state = "FOLLOW_JOIN_FAILURE";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_MANOEUVRE) {
      psm_state = "FOLLOW_LEAVE_MANOEUVRE";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_OPERATION) {
      psm_state = "FOLLOW_LEAVE_OPERATION";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::FOLLOW_LEAVE_FAILURE) {
      psm_state = "FOLLOW_LEAVE_FAILURE";
    } else if (psm_state_->self_state.psm_state == platoon_control_msgs::msg::PsmState::FAILURE) {
      psm_state = "FAILURE";
    }
    chassis_ss << "PSM State: " << psm_state << "\n";
    chassis_ss << "Vehicle ID: " << psm_state_->self_state.vehicle_id << "\n";
    chassis_ss << "Target speed: " << std::fixed << std::setprecision(0)
               << psm_state_->target_speed << "km/h, THW: " << std::fixed
               << std::setprecision(1) << psm_state_->target_time_headway
               << "s\n";

    chassis_ss << "PSM timestamp: " << pnc::Time::NowInDateWithSec(psm_state_->common_header.timestamp_sec) << "\n";
  }

  chassis_ss << "\n";
  if (lead_vehicle_) {
    double speed = std::hypot(lead_vehicle_->prediction_obstacle.perception_obstacle.velocity.x, 
                              lead_vehicle_->prediction_obstacle.perception_obstacle.velocity.y);
    double acceleration = lead_vehicle_->prediction_obstacle.perception_obstacle.v2v_chassis_acceleration;
    // if (v2v_lead_veh_loc_) {
    //   acceleration = v2v_lead_veh_loc_->local_localize_result.linear_acceleration_in_vehicle.x;
    // }
    std::string maneuver;
    double x, y, theta;
    int i = 0;
    for (const auto& traj : lead_vehicle_->prediction_obstacle.prediction_trajectory) {
      if (traj.maneuver_type == perception_em_msgs::msg::PredictionTrajectory::UNKNOWN) {
        maneuver = "UNKNOWN";
      } else if (traj.maneuver_type == perception_em_msgs::msg::PredictionTrajectory::STATIONARY) {
        maneuver = "STATIONARY";
      } else if (traj.maneuver_type == perception_em_msgs::msg::PredictionTrajectory::MOVING) {
        maneuver = "MOVING";
      } else if (traj.maneuver_type == perception_em_msgs::msg::PredictionTrajectory::LEFT_CHANGE) {
        maneuver = "LEFT_CHANGE";
      } else if (traj.maneuver_type == perception_em_msgs::msg::PredictionTrajectory::STRAIGHT) {
        maneuver = "STRAIGHT";
      } else if (traj.maneuver_type == perception_em_msgs::msg::PredictionTrajectory::RIGHT_CHANGE) {
        maneuver = "RIGHT_CHANGE";
      } 

      for (const auto& pt : traj.trajectory) {
        if (i == 0) {
          x = pt.path_point.x;
          y = pt.path_point.y;
          theta = pt.path_point.theta;
        }
        i++;
      }
    }

    std::string trun_signal = "None";
    if (lead_vehicle_->veh_body_info.light_info.left_turnlight_status &&
        lead_vehicle_->veh_body_info.light_info.right_turnlight_status) {
      trun_signal = "Both";
    } else if (lead_vehicle_->veh_body_info.light_info.left_turnlight_status) {
      trun_signal = "Left";
    } else if (lead_vehicle_->veh_body_info.light_info.right_turnlight_status) {
      trun_signal = "Right";
    }

    std::string leader_trailer_status = "";
    if (lead_vehicle_->pred_v2v_hmi_veh_conf.towing == 0) {
      leader_trailer_status = "invalid";
    } else if (lead_vehicle_->pred_v2v_hmi_veh_conf.towing == 1) {
      leader_trailer_status = "joined";
    } else if (lead_vehicle_->pred_v2v_hmi_veh_conf.towing == 2) {
      leader_trailer_status = "not joined";
    }

    chassis_ss 
      << "Lead Vehicle Info (Predicition)" 
      << "\n"
      << "timestamp: " << pnc::Time::NowInDateWithSec(pre_lead_vehicle_->common_header.timestamp_sec) 
      << "\n"
      << std::fixed << std::setprecision(2)
      << "UTM ( " 
      << x << ", "
      << y << ", "
      << theta << " )"  
      << "\n"
      << "v: " << speed << " m/s ("
      << std::fixed << std::setprecision(0)
      << speed * 3.6
      << " km/h), a: " 
      << std::fixed << std::setprecision(2)
      << acceleration << " m/s2"
      << "\n"
      << "motor_torque_actual: " 
      << lead_vehicle_->chassis_info.motor_torque_actual << " Nm" << "\n"
      << "message source: " << int(lead_vehicle_->prediction_obstacle.perception_obstacle.message_source)
      << "\n"
      << "TurnSignal: " << trun_signal << ", Trailer: " << leader_trailer_status
      << "\n"
      << "Maneuver: " << maneuver
      << "\n";
    if (v2v_lead_veh_loc_) {
      chassis_ss << "global state: " + std::to_string(int(v2v_lead_veh_loc_->global_localize_state)) + "\n";
    }
  } else if (v2v_lead_veh_loc_) {
    double speed = v2v_lead_veh_loc_->local_localize_result.velocity_in_vehicle.x;
    double acceleration = v2v_lead_veh_loc_->local_localize_result.linear_acceleration_in_vehicle.x;

    chassis_ss 
      << "Lead Vehicle Info (V2V-Localize)" 
      << "\n"
      << "timestamp: " << pnc::Time::NowInDateWithSec(v2v_lead_veh_loc_->common_header.timestamp_sec) 
      << "\n"
      << std::fixed << std::setprecision(2)
      << "UTM ( " 
      << v2v_lead_veh_loc_->global_localize_result.global_level.mercator_x << ", "
      << v2v_lead_veh_loc_->global_localize_result.global_level.mercator_y << ", "
      << (v2v_lead_veh_loc_->global_localize_result.global_level.yaw + M_PI_2) << " )"  << "\n" 
      << "\n"
      << "v: " << speed << " m/s ("
      << std::fixed << std::setprecision(0)
      << speed * 3.6
      << " km/h), a: " 
      << std::fixed << std::setprecision(2)
      << acceleration << " m/s2"
      << "\n";
  }

  chassis_ss
    << "\n"
    << "Deviation Statistics:" << "\n"
    << "All Time:" << "\n"
    << "....Max Pose: "
    << std::fixed << std::setprecision(2)
    << all_statistics_.position_error
    << "m, (Left: "
    << all_statistics_.left_position_error
    << ", Right: " 
    << all_statistics_.right_position_error
    << "), Mean Pose: "
    << all_statistics_.mean_position_error
    << "m" 
    << "\n"
    << "....Max Speed: "
    << all_statistics_.speed_error
    << "m/s, Mean Speed: "
    << all_statistics_.mean_speed_error
    << "m/s"
    << "\n"

    << "Current Time:" << "\n"
    << "....Pose: "
    << std::fixed << std::setprecision(2)
    << current_statistics_.position_error
    << "m," 
    << " Speed: "
    << current_statistics_.speed_error
    << "m/s";

  chassis_ss 
    << "\n"
    << "\n"
    << "Sensorparam: "
    << HandleSensorParamsTopic();

  chassis_ss << "\n" << "\n" << "Emlane source: " << em_lane_source_ << ", quality: " << em_lane_quality_;

  chassis_ss << "\n" << "\n" << "Traffic_light: ";
  if (!use_rviz_sh_ && pnc::Time::NowInSeconds() - last_traffic_lights_timestamp_ < 0.5) {
    for (auto& light : traffic_lights_map_) {
      std::string color = "UNKNOWN";
      if (light.second == Color::RED) {
        color = "RED";
      } else if (light.second == Color::GREEN) {
        color = "GREEN";
      } else if (light.second == Color::YELLOW) {
        color = "YELLOW";
      }
      chassis_ss << "\n" << "Color: " << color << ", lane_ids: " << light.first;
    }
  } else {
    chassis_ss << "\n" << "Color: " << "Loss";
  }

  chassis_ov_msg.text = chassis_ss.str();
  chassis_ov_msg.fg_color.a = 1.0;
  chassis_ov_msg.fg_color.r = 0.96f;
  chassis_ov_msg.fg_color.g = 0.22f;
  chassis_ov_msg.fg_color.b = 0.06f;
  chassis_ov_msg.width = 200;
  chassis_ov_msg.height = 40;
  chassis_ov_msg.text_size = 13;
  chassis_overlay_pub_->publish(chassis_ov_msg);
}

std::string DebugTool::HandleSensorParamsTopic() {
  if (!sensorparam_) {
    return "Lost!";
  } else {
    double delay = pnc::Time::NowInSeconds() - sensorparam_->header.timestamp_sec;
    std::string res = sensorparam_->car_id + ", DelayTime: " + std::to_string(delay) + "s.";
    return res;
  }
}

void DebugTool::RoutingCallback(const routing_msgs::msg::RoutingInfo msg) {
  std::get<0>(routing_info_) = msg.mercator_x;
  std::get<1>(routing_info_) = msg.mercator_y;
  std::get<2>(routing_info_) = msg.direction;
}

void DebugTool::PublishRouting() {
  if (!localization_) return;
  visualization_msgs::msg::Marker text_marker;
  text_marker.header.frame_id = "vehicle";
  if (FLAGS_use_utm_coordinate) {
    text_marker.header.frame_id = "local";
  }
  text_marker.action = visualization_msgs::msg::Marker::ADD;
  auto x_offset = std::get<0>(routing_info_) -
                  localization_->global_localize_result.global_level.mercator_x;
  auto y_offset = std::get<1>(routing_info_) -
                  localization_->global_localize_result.global_level.mercator_y;
  auto cos =
      std::cos(localization_->global_localize_result.global_level.yaw + M_PI_2);
  auto sin =
      std::sin(localization_->global_localize_result.global_level.yaw + M_PI_2);
  text_marker.pose.position.x = x_offset * cos + y_offset * sin - x_1_;
  text_marker.pose.position.y = y_offset * cos - x_offset * sin - y_1_;
  text_marker.pose.orientation.w = 1.0;
  text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text_marker.scale.z = 3.0;
  text_marker.color.b = 0.0;
  text_marker.color.g = 140.0 / 255.0;
  text_marker.color.r = 1.0;
  text_marker.color.a = 1.0;

  std::ostringstream str;
  switch (std::get<2>(routing_info_)) {
    case 1:
      str << "L";
      break;
    case 2:
      str << "R";
      break;
    default:
      str << "S";
      break;
  }
  text_marker.text = str.str();

  routing_marker_pub_->publish(text_marker);
}

void DebugTool::HandlePoseHistory() {
  is_lead_vailed_ = true;
  is_ego_vailed_ = true;
  if (lead_vehicle_ == nullptr || !find_lead_vehicle_) {
    is_lead_vailed_ = false;
    lv_pose_his_.clear();
    return;
  }

  if (localization_ == nullptr) {
    is_ego_vailed_ = false;
    return;
  }
  
  if (lead_vehicle_->prediction_obstacle.prediction_trajectory.empty() ||
      lead_vehicle_->prediction_obstacle.prediction_trajectory.front().trajectory.empty()) {
    return;
  }

  PoseInfo lv_pose(lead_vehicle_->prediction_obstacle.prediction_trajectory.front().trajectory.front().path_point.x, 
                   lead_vehicle_->prediction_obstacle.prediction_trajectory.front().trajectory.front().path_point.y, 
                   lead_vehicle_->prediction_obstacle.prediction_trajectory.front().trajectory.front().path_point.theta, 0.0);
  PoseInfo ego_pose(x_1_, y_1_, theta_1_, 0.0);

  ego_local_loc_x_ = localization_->local_localize_result.position.x;
  ego_local_loc_y_ = localization_->local_localize_result.position.y;
  ego_local_loc_theta_ = localization_->local_localize_result.euler_ypr.x;

  pnc::LocalizationPose prediciton_localize;
  prediciton_localize.set_x(pre_lead_vehicle_->local_localize_state.x);
  prediciton_localize.set_y(pre_lead_vehicle_->local_localize_state.y);
  prediciton_localize.set_theta(pre_lead_vehicle_->local_localize_state.theta);

  if (!FLAGS_use_utm_coordinate) {
    ego_pose.x = ego_local_loc_x_;
    ego_pose.y = ego_local_loc_y_;
    ego_pose.theta = ego_local_loc_theta_;

    pnc::TransformVehicleToLocalCoord(
        prediciton_localize.x(), prediciton_localize.y(),
        prediciton_localize.theta(), &lv_pose.x, &lv_pose.y, &lv_pose.theta);

    constexpr double shift_dis = 2.535;
    if ((lead_vehicle_->prediction_obstacle.perception_obstacle
                 .message_source == 2 ||
         (lead_vehicle_->prediction_obstacle.perception_obstacle
                  .message_source == 1 &&
          lead_vehicle_->prediction_obstacle.perception_obstacle.id == 0)) &&
        lead_vehicle_->pred_v2v_hmi_veh_conf.towing != 2) {
      lv_pose.x = lv_pose.x + shift_dis * cos(lv_pose.theta);
      lv_pose.y = lv_pose.y + shift_dis * sin(lv_pose.theta);
    }
  }

  is_lead_vailed_ = is_lead_vailed_ && (std::fabs(lv_pose.x) > 1e-10 ||
                                        std::fabs(lv_pose.y) > 1e-10);
  is_ego_vailed_ = is_ego_vailed_ && (std::fabs(ego_pose.x) > 1e-10 ||
                                      std::fabs(ego_pose.y) > 1e-10);
  
  if (is_ego_vailed_) {
    if (ego_pose_his_.empty()) {
      ego_pose.s = 0.0;
    } else {
      ego_pose.s = ego_pose_his_.back().s + std::hypot(ego_pose.x - ego_pose_his_.back().x,
                                                       ego_pose.y - ego_pose_his_.back().y);
    }

    if (ego_pose_his_.empty() || ego_pose.s - ego_pose_his_.back().s > 0.5 - 1e-10) {
      ego_pose_his_.push_back(ego_pose);
    }

    if (!ego_pose_his_.empty() && ego_pose_his_.back().s > 50.0 + 1e-10) {
      double delete_s = ego_pose_his_.back().s - 50.0;
      auto iter = ego_pose_his_.begin();
      while (iter != ego_pose_his_.end() && 
             iter->s < delete_s - 1e-10) {
        ++iter;
      }
      ego_pose_his_.erase(ego_pose_his_.begin(), iter);

      if (!ego_pose_his_.empty()) {
        double start_s = ego_pose_his_.front().s;
        for (auto& pt : ego_pose_his_) {
          pt.s -= start_s;
        }
      }
    }
  }

  if (is_lead_vailed_) {
    if (lv_pose_his_.empty()) {
      lv_pose.s = 0.0;
    } else {
      lv_pose.s = lv_pose_his_.back().s + 
                      std::hypot(lv_pose.x - lv_pose_his_.back().x,
                                 lv_pose.y - lv_pose_his_.back().y);
    }
    if (lv_pose_his_.empty() ||
        lv_pose.s - lv_pose_his_.back().s > 0.5 - 1e-10) {
      lv_pose_his_.push_back(lv_pose);
    }
  }

  if (lv_pose_his_.empty() || !is_ego_vailed_) {
    return;
  }

  int nearest_index = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  int num = static_cast<int>(lv_pose_his_.size());
  for (int i = 0; i < num; ++i) {
    double dis = std::hypot(lv_pose_his_[i].x - ego_pose.x,
                            lv_pose_his_[i].y - ego_pose.y);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      nearest_index = i;
    }
  }

  if (lv_pose_his_[nearest_index].s > 50.0 + 1e-10) {
    double delete_s = lv_pose_his_[nearest_index].s - 50.0;
    auto iter = lv_pose_his_.begin();
    while (iter != lv_pose_his_.end() && 
           iter->s < delete_s - 1e-10) {
      ++iter;
    }
    lv_pose_his_.erase(lv_pose_his_.begin(), iter);
    if (!lv_pose_his_.empty()) {
      double start_s = lv_pose_his_.front().s;
      for (auto& pt : lv_pose_his_) {
        pt.s -= start_s;
      }
    }
  }
}

void DebugTool::HandleSpeedHistory() {
  double time_now = this->get_clock()->now().seconds();
  if (lead_vehicle_) {
    SpeedInfo lv_speed(pre_lead_vehicle_->common_header.timestamp_sec, 
                       lead_vehicle_->prediction_obstacle.perception_obstacle.velocity.x,
                       lead_vehicle_->prediction_obstacle.perception_obstacle.acceleration.x);
    lv_speed_his_.push_back(lv_speed);
  }

  if (localization_) {
    SpeedInfo ego_speed(time_now, v_1_, a_1_);
    ego_speed_his_.push_back(ego_speed);
  }
  
  if (!lv_speed_his_.empty()) {
    auto iter = lv_speed_his_.begin();
    while (iter != lv_speed_his_.end() && 
           (iter->timestamp - time_now < -8.0)) {
      ++iter;
    }
    lv_speed_his_.erase(lv_speed_his_.begin(), iter);
  }

  if (!ego_speed_his_.empty()) {
    auto iter = ego_speed_his_.begin();
    while (iter != ego_speed_his_.end() && 
           (iter->timestamp - time_now < -8.0)) {
      ++iter;
    }
    ego_speed_his_.erase(ego_speed_his_.begin(), iter);
  }
  
}

void DebugTool::DataStatistics() {
  if (lead_vehicle_ == nullptr || localization_ == nullptr) {
    return;
  }
  // speed error
  current_statistics_.speed_error = v_1_ - lead_vehicle_->prediction_obstacle.perception_obstacle.velocity.x;
  all_statistics_.speed_error = 
      std::fabs(all_statistics_.speed_error) > std::fabs(current_statistics_.speed_error) 
          ? all_statistics_.speed_error : current_statistics_.speed_error;
  all_statistics_.mean_speed_error = 
      (all_statistics_.mean_speed_error * static_cast<double>(speed_sequence_num_) + 
          std::fabs(current_statistics_.speed_error))
              / static_cast<double>(++speed_sequence_num_);

  // position error
  if (!is_ego_vailed_ || lv_pose_his_.empty()) {
    return;
  }

  double ego_x = x_1_;
  double ego_y = y_1_;
  if (!FLAGS_use_utm_coordinate) {
    ego_x = ego_local_loc_x_;
    ego_y = ego_local_loc_y_;
  }

  PoseInfo match_pt = FindMatchPoint();
  double dx = ego_x - match_pt.x;
  double dy = ego_y - match_pt.y;
  double position_error = std::hypot(dx, dy);
  double s = match_pt.s + position_error * std::cos(theta_1_ - match_pt.theta);
  double cross = dy * std::cos(match_pt.theta) - dx * std::sin(match_pt.theta);
  position_error = (cross > 0.0 ? 1.0 : -1.0) * position_error;

  if (s < lv_pose_his_.front().s - 0.5 ||
      s > lv_pose_his_.back().s + 0.5) {
    return;
  }

  if (position_error > 0.0) {
    current_statistics_.left_position_error = position_error;
    current_statistics_.right_position_error = 0.0;
    all_statistics_.left_position_error = 
        std::fabs(all_statistics_.left_position_error) > std::fabs(position_error)
            ? all_statistics_.left_position_error : position_error;
  } else {
    current_statistics_.left_position_error = 0.0;
    current_statistics_.right_position_error = position_error;
    all_statistics_.right_position_error = 
        std::fabs(all_statistics_.right_position_error) > std::fabs(position_error)
            ? all_statistics_.right_position_error : position_error;
  }
  current_statistics_.position_error = position_error;
  all_statistics_.position_error = 
      std::fabs(all_statistics_.position_error) > std::fabs(position_error)
          ? all_statistics_.position_error : position_error;
  all_statistics_.mean_position_error = 
      (all_statistics_.mean_position_error * static_cast<double>(position_sequence_num_) + 
          std::fabs(position_error))
              / static_cast<double>(++position_sequence_num_);
}

DebugTool::PoseInfo DebugTool::FindMatchPoint() {
  std::size_t index_min = 0;
  double nearest_dis = std::numeric_limits<double>::max();
  std::size_t num = lv_pose_his_.size();
  double ego_x = x_1_;
  double ego_y = y_1_;
  if (!FLAGS_use_utm_coordinate) {
    ego_x = ego_local_loc_x_;
    ego_y = ego_local_loc_y_;
  }
  for (std::size_t i = 0; i < num; ++i) {
    double dis = std::hypot(lv_pose_his_[i].x - ego_x,
                            lv_pose_his_[i].y - ego_y);
    if (dis < nearest_dis) {
      nearest_dis = dis;
      index_min = i;
    }
  }

  std::size_t index_start = (index_min == 0) ? index_min : index_min - 1;
  std::size_t index_end = (index_min + 1 == num) ? index_min : index_min + 1;

  if (index_start == index_end) {
    return lv_pose_his_[index_start];
  }

  double v0x = ego_x- lv_pose_his_[index_start].x;
  double v0y = ego_y - lv_pose_his_[index_start].y;

  double v1x = lv_pose_his_[index_end].x - lv_pose_his_[index_start].x;
  double v1y = lv_pose_his_[index_end].y - lv_pose_his_[index_start].y;

  double v1_norm = std::sqrt(v1x * v1x + v1y * v1y);
  double dot = v0x * v1x + v0y * v1y;

  double delta_s = dot / v1_norm;
  double r = delta_s / (lv_pose_his_[index_end].s - lv_pose_his_[index_start].s);

  PoseInfo point;
  point.x = (1 - r) * lv_pose_his_[index_start].x + r * lv_pose_his_[index_end].x;
  point.y = (1 - r) * lv_pose_his_[index_start].y + r * lv_pose_his_[index_end].y;
  point.theta = (1 - r) * lv_pose_his_[index_start].theta + r * lv_pose_his_[index_end].theta;
  point.s = (1 - r) * lv_pose_his_[index_start].s + r * lv_pose_his_[index_end].s;
  return point;
}

void DebugTool::PublishTrackMarker() {
  HandlePoseHistory();
  HandleSpeedHistory();
  DataStatistics();

  visualization_msgs::msg::MarkerArray debug_marker;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  if (!lv_pose_his_.empty()) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      ref_marker.header.frame_id = "local";
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.ns = "lead_vehiche_path";
    if (debug_marker.markers.empty()) {
      ref_marker.id = 0;
    } else {
      ref_marker.id = debug_marker.markers.back().id + 1;
    }
    ref_marker.type = visualization_msgs::msg::Marker::POINTS;
    ref_marker.action = visualization_msgs::msg::Marker::ADD;
    ref_marker.scale.x = 0.3;
    ref_marker.scale.y = 0.3;
    ref_marker.scale.z = 0.1;
    ref_marker.color.r = 1.0;
    ref_marker.color.g = 0.0;
    ref_marker.color.b = 0.0;
    ref_marker.color.a = 1.0f;

    if (FLAGS_use_utm_coordinate) {
      for (int i = 0; i < lv_pose_his_.size(); i++) {
        geometry_msgs::msg::Point point;
        point.x = lv_pose_his_[i].x- x_1_;
        point.y = lv_pose_his_[i].y - y_1_;
        ref_marker.points.emplace_back(std::move(point));
      }
    } else {
      for (int i = 0; i < lv_pose_his_.size(); i++) {
        geometry_msgs::msg::Point point;
        point.x = lv_pose_his_[i].x;
        point.y = lv_pose_his_[i].y;
        pnc::TransformLocalToVehicleCoord(
            ego_local_loc_x_, ego_local_loc_y_, ego_local_loc_theta_,
            &point.x, &point.y);
        ref_marker.points.emplace_back(std::move(point));
      }
    }
    
    debug_marker.markers.push_back(ref_marker);
  }

  if (!ego_pose_his_.empty()) {
    visualization_msgs::msg::Marker ref_marker;
    ref_marker.header.frame_id = "vehicle";
    if (FLAGS_use_utm_coordinate) {
      ref_marker.header.frame_id = "local";
    }
    // ref_marker.header.stamp = this->get_clock()->now();
    ref_marker.ns = "ego_vehiche_path";
    if (debug_marker.markers.empty()) {
      ref_marker.id = 0;
    } else {
      ref_marker.id = debug_marker.markers.back().id + 1;
    }
    ref_marker.type = visualization_msgs::msg::Marker::POINTS;
    ref_marker.action = visualization_msgs::msg::Marker::ADD;
    ref_marker.scale.x = 0.3;
    ref_marker.scale.y = 0.3;
    ref_marker.scale.z = 0.1;
    ref_marker.color.r = 1.0;
    ref_marker.color.g = 1.0;
    ref_marker.color.b = 1.0;
    ref_marker.color.a = 1.0f;
    
    if (FLAGS_use_utm_coordinate) {
      for (int i = 0; i < ego_pose_his_.size(); i++) {
        geometry_msgs::msg::Point point;
        point.x = ego_pose_his_[i].x- x_1_;
        point.y = ego_pose_his_[i].y - y_1_;
        ref_marker.points.emplace_back(std::move(point));
      }
    } else {
      for (int i = 0; i < ego_pose_his_.size(); i++) {
        geometry_msgs::msg::Point point;
        point.x = ego_pose_his_[i].x;
        point.y = ego_pose_his_[i].y;
        pnc::TransformLocalToVehicleCoord(
            ego_local_loc_x_, ego_local_loc_y_, ego_local_loc_theta_,
            &point.x, &point.y);
        ref_marker.points.emplace_back(std::move(point));
      }
    }
    
    debug_marker.markers.push_back(ref_marker);
  }

  pub_track_marker_->publish(debug_marker);
}

void DebugTool::ControlInfoCallback(
    const control_msgs::msg::Control::SharedPtr msg) {
  if (!control_command_) {
    control_command_ = std::make_unique<control_msgs::msg::Control>(*msg);
  } else {
    *control_command_ = *msg;
  }
  last_control_timestamp_ = msg->common_header.timestamp_sec;
  PublishControlOverlayText();
}

void DebugTool::PublishControlOverlayText() {
  rviz_2d_overlay_msgs::msg::OverlayText control_overlay_msg;
  std::stringstream control_ss;
  control_ss << std::fixed;
  if (control_command_) {
     auto roundAndFormat = [](double num) {
        double rounded = std::round(num * 100) / 100;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << rounded;
        return oss.str();
    };
    auto boolToString = [](bool b) {
        return b ? "true" : "false";
    };
    control_ss << "control timestamp: " << pnc::Time::NowInDateWithSec(last_control_timestamp_) 
               << " (pub delay: " 
               << std::fixed << std::setprecision(0)
               << ((pnc::Time::NowInSeconds() - last_control_timestamp_) * 1000) 
               << "ms)"
               << "\n";
    control_ss << "wheel_torque: " << roundAndFormat(control_command_->wheel_torque) << " N·m \n";
    control_ss << "accelerate: " << roundAndFormat(control_command_->acceleration) << " m/s2 \n";
    control_ss << "decelerate: " << roundAndFormat(control_command_->decelerate) << " m/s2 \n";
    control_ss << "yawrate: " << roundAndFormat(yawrate_*57.3) << " ° \n";
    control_ss << "emergency brake: " << boolToString(control_command_->emergency_brake_flag) << " \n";
    control_ss << "steering: " << roundAndFormat(control_command_->steering) << " ° \n";
    control_ss << "steering offset: "
               << roundAndFormat(control_command_->debug.lateral_debug.steering_offset) << " ° \n";
    control_ss << "estimated mass: " << roundAndFormat(control_command_->vehicle_mass) << " kg \n";

    control_ss << "sl lon err: "
               << roundAndFormat(control_command_->debug.mpc_sl_debug.mpc_s_error) << " m \n";
    control_ss << "lateral err: "
               << roundAndFormat(control_command_->debug.mpc_sl_debug.mpc_l_error) << " m \n";
    control_ss << "speed err: "
               << roundAndFormat(control_command_->debug.mpc_sl_debug.speed_error) << " m/s \n";
    control_ss << "heading err: "
               << roundAndFormat(control_command_->debug.mpc_sl_debug.heading_error*57.3) << " ° \n";
    control_ss
        << "matched kappa: "
        << std::to_string(control_command_->debug.mpc_sl_debug.matched_point.path_point.kappa)
        << "\n";
    control_ss << "matched acc: "
               << roundAndFormat(control_command_->debug.mpc_sl_debug.matched_point.a) << " m/s2 \n";
    control_ss << "solver status: " << std::fixed << std::setprecision(0)
               << control_command_->debug.mpc_sl_debug.solve_status << "\n";
    control_ss << "sequence number: "
               << control_command_->common_header.sequence_num << "\n";
    // control_ss << "record_time: "
    //            << control_command_->debug.relative_record_time << "\n";

    control_ss << "Version: " << control_command_->common_header.version
               << "\n";
  }
  control_overlay_msg.text = control_ss.str();
  control_overlay_msg.fg_color.a = 1.0;
  control_overlay_msg.fg_color.r = 0.96f;
  control_overlay_msg.fg_color.g = 0.22f;
  control_overlay_msg.fg_color.b = 0.06f;
  control_overlay_msg.width = 200;
  control_overlay_msg.height = 20;
  control_overlay_msg.text_size = 12;
  control_overlay_pub_->publish(control_overlay_msg);
}

void DebugTool::ControlDebugInfoCallback(
    const control_msgs::msg::ControlDebug::SharedPtr msg) {
  
  trajectory_time_used_by_control_ = msg->common_header.timestamp_sec;

  visualization_msgs::msg::MarkerArray debug_marker;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  debug_marker.markers.push_back(clear_marker);

  if (localization_) {
    if (std::fabs(msg->position_match_point.x) > 1e-6 && 
        std::fabs(msg->position_match_point.y) > 1e-6) {
      visualization_msgs::msg::Marker matched_point_marker;
      matched_point_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        matched_point_marker.header.frame_id = "local";
      }
      matched_point_marker.ns = "matched_position_point_marker";
      matched_point_marker.type = visualization_msgs::msg::Marker::POINTS;
      matched_point_marker.action = visualization_msgs::msg::Marker::ADD;
      if (debug_marker.markers.empty()) {
        matched_point_marker.id = 0;
      } else {
        matched_point_marker.id = debug_marker.markers.size();
      }

      matched_point_marker.scale.x = 0.2;
      matched_point_marker.scale.y = 0.2;
      matched_point_marker.scale.z = 0.2;

      matched_point_marker.color.r = 0.0f;
      matched_point_marker.color.g = 1.0f;
      matched_point_marker.color.b = 0.0f;
      matched_point_marker.color.a = 1.0;

      geometry_msgs::msg::Point matched_position_point;
      matched_position_point.x = msg->position_match_point.x - x_1_;
      matched_position_point.y = msg->position_match_point.y - y_1_;

      matched_point_marker.points.push_back(matched_position_point);
      debug_marker.markers.push_back(matched_point_marker);
    }

    if (std::fabs(msg->time_match_point.x) > 1e-6 && 
        std::fabs(msg->time_match_point.y) > 1e-6) {
      visualization_msgs::msg::Marker matched_marker;

      matched_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        matched_marker.header.frame_id = "local";
      }
      matched_marker.ns = "matched_point_marker";
      matched_marker.type = visualization_msgs::msg::Marker::POINTS;
      matched_marker.action = visualization_msgs::msg::Marker::ADD;

      if (debug_marker.markers.empty()) {
        matched_marker.id = 0;
      } else {
        matched_marker.id = debug_marker.markers.size();
      }

      matched_marker.scale.x = 0.2;
      matched_marker.scale.y = 0.2;
      matched_marker.scale.z = 0.2;

      matched_marker.color.r = 0.0f;
      matched_marker.color.g = 1.0f;
      matched_marker.color.b = 1.0f;
      matched_marker.color.a = 1.0;

      geometry_msgs::msg::Point matched_point;
      matched_point.x = msg->position_match_point.x - x_1_;
      matched_point.y = msg->position_match_point.y - y_1_;

      matched_marker.points.push_back(matched_point);
      debug_marker.markers.push_back(matched_marker);
    }

    if (!msg->planning_trajectory.empty()) {
      visualization_msgs::msg::Marker planning_marker;
      planning_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        planning_marker.header.frame_id = "local";
      }
      planning_marker.ns = "planning_trajectory";
      planning_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      planning_marker.action = visualization_msgs::msg::Marker::ADD;

      if (debug_marker.markers.empty()) {
        planning_marker.id = 0;
      } else {
        planning_marker.id = debug_marker.markers.size();
      }

      planning_marker.scale.x = 0.1;
      planning_marker.scale.y = 0.1;
      planning_marker.scale.z = 0.1;

      planning_marker.color.r = 0.0f;
      planning_marker.color.g = 1.0f;
      planning_marker.color.b = 0.0f;
      planning_marker.color.a = 1.0;

      for (const auto& point : msg->planning_trajectory) {
        geometry_msgs::msg::Point pt;
        pt.x = point.x - x_1_;
        pt.y = point.y - y_1_;
        planning_marker.points.push_back(std::move(pt));
      }
      debug_marker.markers.push_back(planning_marker);
    }

    if (!msg->resample_trajectory.empty()) {
      visualization_msgs::msg::Marker resample_marker;
      resample_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        resample_marker.header.frame_id = "local";
      }
      resample_marker.ns = "resample_trajectory";
      resample_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      resample_marker.action = visualization_msgs::msg::Marker::ADD;

      if (debug_marker.markers.empty()) {
        resample_marker.id = 0;
      } else {
        resample_marker.id = debug_marker.markers.size();
      }

      resample_marker.scale.x = 0.1;
      resample_marker.scale.y = 0.1;
      resample_marker.scale.z = 0.1;

      resample_marker.color.r = 1.0f;
      resample_marker.color.g = 0.0f;
      resample_marker.color.b = 0.0f;
      resample_marker.color.a = 1.0;

      resample_marker.pose.orientation.x = 0.0;
      resample_marker.pose.orientation.y = 0.0;
      resample_marker.pose.orientation.z = 0.0;
      resample_marker.pose.orientation.w = 1.0;

      for (const auto& point : msg->resample_trajectory) {
        geometry_msgs::msg::Point pt;
        pt.x = point.x - x_1_;
        pt.y = point.y - y_1_;
        resample_marker.points.push_back(std::move(pt));
      }
      debug_marker.markers.push_back(resample_marker);
    }

    if (!msg->predicted_trajectory.empty()) {
      visualization_msgs::msg::Marker predicted_marker;
      predicted_marker.header.frame_id = "vehicle";
      if (FLAGS_use_utm_coordinate) {
        predicted_marker.header.frame_id = "local";
      }
      predicted_marker.ns = "predicted_trajectory";
      predicted_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      predicted_marker.action = visualization_msgs::msg::Marker::ADD;

      if (debug_marker.markers.empty()) {
        predicted_marker.id = 0;
      } else {
        predicted_marker.id = debug_marker.markers.size();
      }

      predicted_marker.scale.x = 0.1;
      predicted_marker.scale.y = 0.1;
      predicted_marker.scale.z = 0.1;

      predicted_marker.color.r = 0.0f;
      predicted_marker.color.g = 0.0f;
      predicted_marker.color.b = 1.0f;
      predicted_marker.color.a = 1.0;

      predicted_marker.pose.orientation.x = 0.0;
      predicted_marker.pose.orientation.y = 0.0;
      predicted_marker.pose.orientation.z = 0.0;
      predicted_marker.pose.orientation.w = 1.0;

      for (const auto& point : msg->predicted_trajectory) {
        geometry_msgs::msg::Point pt;
        pt.x = point.x - x_1_;
        pt.y = point.y - y_1_;
        predicted_marker.points.push_back(std::move(pt));
      }
      debug_marker.markers.push_back(predicted_marker);
    }
  }
  control_debug_marker_pub_->publish(std::move(debug_marker));
}


void DebugTool::SafetyControlInfoCallback(const safety_msgs::msg::SafetyOutput::SharedPtr msg)
{
  if (!safety_command_) {
    safety_command_ = std::make_unique<safety_msgs::msg::SafetyOutput>(*msg);
  } else {
    *safety_command_ = *msg;
  }
 
  AINFO << "SafetyControlInfoCallback. ";
  PublishSafetyControlOverlayText();
  
    
}

void DebugTool::SafetyMonitorInfoCallback(const safety_msgs::msg::SafetyOutput::SharedPtr msg)
{
  if (!safety_monitor_) {
    safety_monitor_ = std::make_unique<safety_msgs::msg::SafetyOutput>(*msg);
  } else {
    *safety_monitor_ = *msg;
  }

  AINFO << "SafetyMonitorInfoCallback. ";
  PublishSafetyMonitorOverlayText();

}

void DebugTool::PublishSafetyControlOverlayText() {
  rviz_2d_overlay_msgs::msg::OverlayText safety_overlay_msg;
  std::stringstream safety_ss;
  safety_ss << std::fixed;
  if (safety_command_) {
     auto roundAndFormat = [](double num) {
        double rounded = std::round(num * 100) / 100;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << rounded;
        return oss.str();
    };
    auto boolToString = [](bool b) {
        return b ? "true" : "false";
    };

    safety_ss << "risk_type: " << roundAndFormat(safety_command_->risk_type) << " \n";
    safety_ss << "risk_level: " << roundAndFormat(safety_command_->risk_level) << " \n";
    safety_ss << "emergency_brake_required: " << roundAndFormat(safety_command_->emergency_brake_required) << " \n";
    safety_ss << "decelerate: " << roundAndFormat(safety_command_->decelerate) << " m/s2 \n";
    safety_ss << "sequence number: "
               << safety_command_->header.seq << "\n";
    safety_ss << "error_code: " << roundAndFormat(safety_command_->error_code) << " \n";
    safety_ss << "obs id: " << roundAndFormat(safety_command_->reserved_5) << " \n";
    safety_ss << "obs distance: " << roundAndFormat(safety_command_->reserved_1) << " \n";
    safety_ss << "d_min: " << roundAndFormat(safety_command_->reserved_3) << " \n";


    // safety_ss << "Version: " << safety_command_->common_header.version
    //            << "\n";
  }

  safety_overlay_msg.text = safety_ss.str();
  safety_overlay_msg.fg_color.a = 1.0;
  safety_overlay_msg.fg_color.r = 0.96f;
  safety_overlay_msg.fg_color.g = 0.22f;
  safety_overlay_msg.fg_color.b = 0.06f;
  safety_overlay_msg.width = 200;
  safety_overlay_msg.height = 20;
  safety_overlay_msg.text_size = 12;

  // safety_overlay_msg.horizontal_alignment = safety_overlay_msg.RIGHT;   // 左对齐
  // safety_overlay_msg.vertical_alignment = safety_overlay_msg.TOP;       // 顶部对齐
  // safety_overlay_msg.horizontal_distance = 10;                          // 距离左边框10像素
  // safety_overlay_msg.vertical_distance = 50;                            // 距离上边框10像素


  safety_control_overlay_pub_->publish(safety_overlay_msg);

}


void DebugTool::PublishSafetyMonitorOverlayText() {
  rviz_2d_overlay_msgs::msg::OverlayText safety_overlay_msg;
  std::stringstream safety_ss;
  safety_ss << std::fixed;
  if (safety_monitor_) {
     auto roundAndFormat = [](double num) {
        double rounded = std::round(num * 100) / 100;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << rounded;
        return oss.str();
    };
    auto boolToString = [](bool b) {
        return b ? "true" : "false";
    };

    safety_ss << "risk_type: " << roundAndFormat(safety_monitor_->risk_type) << " \n";
    safety_ss << "risk_level: " << roundAndFormat(safety_monitor_->risk_level) << " \n";
    safety_ss << "sequence number: " << safety_monitor_->header.seq << "\n";
    safety_ss << "error_code: " << roundAndFormat(safety_monitor_->error_code) << " \n";

    // safety_ss << "emergency_brake_required: " << roundAndFormat(safety_monitor_->emergency_brake_required) << " \n";
    // safety_ss << "decelerate: " << roundAndFormat(safety_monitor_->decelerate) << " m/s2 \n";
    // safety_ss << "Version: " << safety_monitor_->common_header.version
    //            << "\n";
  }

  safety_overlay_msg.text = safety_ss.str();
  safety_overlay_msg.fg_color.a = 1.0;
  safety_overlay_msg.fg_color.r = 0.96f;
  safety_overlay_msg.fg_color.g = 0.22f;
  safety_overlay_msg.fg_color.b = 0.06f;
  safety_overlay_msg.width = 200;
  safety_overlay_msg.height = 20;
  safety_overlay_msg.text_size = 12;

  // safety_overlay_msg.horizontal_alignment = safety_overlay_msg.RIGHT;
  // safety_overlay_msg.vertical_alignment = safety_overlay_msg.BOTTOM; 
  // safety_overlay_msg.horizontal_distance = 10;
  // safety_overlay_msg.vertical_distance = 50;              


  safety_monitor_overlay_pub_->publish(safety_overlay_msg);

}




}  // namespace planning
}  // namespace simulator
}  // namespace deepway

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(deepway::simulator::planning::DebugTool)