
/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include "simulator/hdmap_server_simulator/src/hdmap_server.h"

#include "common/file/file.h"
#include "tf2/utils.h"

namespace deepway {
namespace simulator {

void HDMapServerNode::InitParam() {
  // load yaml param
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  std::string gflag_config_file_path;
  this->get_parameter("gflag_config_file_path", gflag_config_file_path);
  // init gflag param
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path);
}

void HDMapServerNode::LocalizationCallback(
    const localization_msgs::msg::LocalizeOutput::SharedPtr msg) {
  loc_data_ = *msg;
}

void HDMapServerNode::PublishHDMapMarker() {
  if (!hdmap_interface_) {
    return;
  }
  const auto &hdmap = hdmap_interface_->GetHDMap();
  // hdmap display
  visualization_msgs::msg::MarkerArray marker_array;
  // left_lane_boundary
  for (const auto &it : hdmap->hdmap_lanes) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.ns = "left_boundary";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.scale.z = 0.1;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    for (const auto &vec_point : it.left_boundary) {
      geometry_msgs::msg::Point point;
      point.x = vec_point.x();
      point.y = vec_point.y();
      marker.points.emplace_back(std::move(point));
    }
    marker_array.markers.push_back(marker);
  }

  // right_lane_boundary
  for (const auto &it : hdmap->hdmap_lanes) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.ns = "right_boundary";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.scale.z = 0.1;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    for (const auto &vec_point : it.right_boundary) {
      geometry_msgs::msg::Point point;
      point.x = vec_point.x();
      point.y = vec_point.y();
      marker.points.emplace_back(std::move(point));
    }
    marker_array.markers.push_back(marker);
  }

  // lane_center
  // for (const auto &it : hdmap->hdmap_lanes) {
  //   visualization_msgs::msg::Marker marker;
  //   marker.header.frame_id = "map";
  //   marker.ns = "center_line";
  //   if (marker_array.markers.empty()) {
  //     marker.id = 0;
  //   } else {
  //     marker.id = marker_array.markers.back().id + 1;
  //   }
  //   marker.type = visualization_msgs::msg::Marker::POINTS;
  //   marker.action = visualization_msgs::msg::Marker::ADD;
  //   marker.scale.x = 0.1;
  //   marker.scale.y = 0.1;
  //   marker.color.r = 0.0;
  //   marker.color.g = 1.0;
  //   marker.color.b = 0.0;
  //   marker.color.a = 0.3;
  //   for (const auto &vec_point : it.center_line) {
  //     geometry_msgs::msg::Point point;
  //     point.x = vec_point.x();
  //     point.y = vec_point.y();
  //     marker.points.emplace_back(std::move(point));
  //   }
  //   marker_array.markers.push_back(marker);
  // }

  std::shared_ptr<pnc::Vec2d> last_point = nullptr;
  int arrow_num = 0;
  for (const auto &it : hdmap->hdmap_lanes) {
    for (const auto &vec_point : it.center_line) {
      arrow_num++;
      if (arrow_num % 800 != 0) {
        if (!last_point) {
          last_point = std::make_shared<pnc::Vec2d>(vec_point);
        } else {
          *last_point = vec_point;
        }
        continue;
      }

      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "map";
      marker.ns = "lane_dir";
      if (marker_array.markers.empty()) {
        marker.id = 0;
      } else {
        marker.id = marker_array.markers.back().id + 1;
      }
      marker.type = visualization_msgs::msg::Marker::ARROW;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.scale.x = 6;
      marker.scale.y = 2;
      marker.scale.z = 0.01;
      marker.color.r = 0.0;
      marker.color.g = 1.0;
      marker.color.b = 0.0;
      marker.color.a = 0.2;

      marker.pose.position.x = vec_point.x();
      marker.pose.position.y = vec_point.y();

      if (!last_point) {
        last_point = std::make_shared<pnc::Vec2d>(vec_point);
      } else {
        double theta = (vec_point - *last_point).Angle();
        tf2::Quaternion temp_qua;
        temp_qua.setRPY(0.0, 0.0, theta);
        marker.pose.orientation.x = temp_qua.x();
        marker.pose.orientation.y = temp_qua.y();
        marker.pose.orientation.z = temp_qua.z();
        marker.pose.orientation.w = temp_qua.w();
        *last_point = vec_point;
      }

      marker_array.markers.push_back(marker);
    }
  }

  // lane_id
  for (const auto &it : hdmap->hdmap_lanes) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.ns = "id";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.z = 0.6;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;
    marker.pose.position.x = it.center_line.front().x();
    marker.pose.position.y = it.center_line.front().y();
    marker.pose.position.z = 0.0;
    // std::stringstream ss;
    // ss << "id:" << std::to_string(obj->id)
    //    << " type:" << Name(obj->object_class) << "\n"
    //    << "t:" << std::to_string(obj->remaining_time)
    //    << " v:" << std::to_string(obj->v);
    // marker.text = ss.str();
    marker.text = std::to_string(it.id);
    marker_array.markers.push_back(marker);
  }

  hdmap_marker_pub_->publish(marker_array);
}

void HDMapServerNode::EMLaneTimerCallback() {
  perception_msgs::msg::EmLanes em_lane_msg;
  // TODO: Generate em lane msg

  
  em_lane_pub_->publish(em_lane_msg);
}

}  // namespace simulator
}  // namespace deepway