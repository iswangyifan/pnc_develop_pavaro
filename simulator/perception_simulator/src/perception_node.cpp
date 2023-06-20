/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "perception_node.h"

#include "common/file/file.h"
#include "common/gflags/global_gflags.h"
#include "common/math/line_segments.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_ros/transform_broadcaster.h"

namespace deepway {
namespace simulator {

void PerceptionNode::InitParam() {
  // load yaml param
  this->declare_parameter<std::string>("gflag_config_file_path", "");
  std::string gflag_config_file_path;
  this->get_parameter("gflag_config_file_path", gflag_config_file_path);

  // init gflag param
  pnc::File::GetGflagConfig(gflag_config_file_path);
}

void PerceptionNode::PublishHDMapMarker() {
  if (!hdmap_server_) {
    return;
  }
  const auto &hdmap = hdmap_server_->GetHDMap();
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
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 0.5;
    for (const auto &vec_point : it.left_boundary) {
      geometry_msgs::msg::Point point;
      point.x = vec_point.x();
      point.y = vec_point.y();
      marker.points.emplace_back(std::move(point));
    }
    marker_array.markers.push_back(marker);
  }

  // left_lane_boundary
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
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 0.6;
    for (const auto &vec_point : it.right_boundary) {
      geometry_msgs::msg::Point point;
      point.x = vec_point.x();
      point.y = vec_point.y();
      marker.points.emplace_back(std::move(point));
    }
    marker_array.markers.push_back(marker);
  }

  // lane_center
  for (const auto &it : hdmap->hdmap_lanes) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.ns = "center_line";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    marker.type = visualization_msgs::msg::Marker::POINTS;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
    marker.color.a = 0.3;
    for (const auto &vec_point : it.center_line) {
      geometry_msgs::msg::Point point;
      point.x = vec_point.x();
      point.y = vec_point.y();
      marker.points.emplace_back(std::move(point));
    }
    marker_array.markers.push_back(marker);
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

void PerceptionNode::ObjectTimerCallback() {
  // update object
  UpdateObject();

  // publish object
  PublishObject();

  // publish object marker
  PublishObjectMarker();

  // publish debug tool topic
  PublishDebugToolTestTopic();
}

void PerceptionNode::UpdateObject() {
  old_obj_size_ = running_objects_.size();
  running_objects_.clear();
  if (!start_simulation_flag_) {
    return;
  }
  // TODO
  // update object according to time
  auto now_time = this->get_clock()->now();
  auto time_duration = now_time - start_sim_time_;

  for (const auto &obj : objects_) {
    // update remaining time
    if (time_duration.seconds() < obj.second->start_time ||
        time_duration.seconds() >
            obj.second->start_time + obj.second->life_time) {
      continue;
    }
    obj.second->remaining_time = obj.second->start_time +
                                 obj.second->life_time -
                                 time_duration.seconds();
    // update x_ y_ heading
    if (obj.second->object_path_class == ObjectPathClass::LINE) {
      obj.second->x += obj.second->v * std::cos(obj.second->heading) *
                       (now_time - sim_time_).seconds();
      obj.second->y += obj.second->v * std::sin(obj.second->heading) *
                       (now_time - sim_time_).seconds();
      // traj
      obj.second->trajectory.clear();
      for (double t = 0.0; t <= obj.second->traj_time;
           t += obj.second->traj_time_resolution) {
        obj.second->trajectory.emplace_back(
            obj.second->x + obj.second->v * std::cos(obj.second->heading) * t,
            obj.second->y + obj.second->v * std::sin(obj.second->heading) * t,
            obj.second->heading, obj.second->v, t);
      }
    } else if (obj.second->object_path_class == ObjectPathClass::LANE) {
      // TODO
      // cal current lane
      // update lane id if first update
      if (obj.second->nearest_lane_id < 0) {
        obj.second->nearest_lane_id = hdmap_server_->GetNearestLaneId(
            obj.second->x, obj.second->y, obj.second->heading,
            obj.second->nearest_lane_id);
      }

      auto points = hdmap_server_->GetHDMap()
                        ->hdmap_lanes_map[obj.second->nearest_lane_id]
                        .center_line;
      if (!hdmap_server_->GetSuccessorIds(obj.second->nearest_lane_id)
               .empty()) {
        auto succ_id =
            hdmap_server_->GetSuccessorIds(obj.second->nearest_lane_id).front();
        for (const auto &point :
             hdmap_server_->GetHDMap()->hdmap_lanes_map[succ_id].center_line) {
          points.push_back(point);
        }
      }

      // cal projection s on lane_center
      pnc::LineSegments line_segs(points);

      double s, l;
      int index;
      line_segs.GetProjection({obj.second->x, obj.second->y}, &s, &l);
      double next_s = s + obj.second->v * (now_time - sim_time_).seconds();
      double next_x, next_y;
      line_segs.GetXY(next_s, &next_x, &next_y);
      obj.second->heading = (pnc::Vec2d(next_x, next_y) -
                             pnc::Vec2d(obj.second->x, obj.second->y))
                                .Angle();
      obj.second->x = next_x;
      obj.second->y = next_y;

      // traj
      obj.second->trajectory.clear();
      for (double t = 0.0; t <= obj.second->traj_time;
           t += obj.second->traj_time_resolution) {
        double step_s = next_s + obj.second->v * t;

        line_segs.GetXY(step_s, &next_x, &next_y, &index);

        double step_heading = 0.0;
        if (index < points.size() - 1) {
          step_heading = (points[index + 1] - points[index]).Angle();
        } else {
          step_heading = (points[index] - points[index - 1]).Angle();
        }
        obj.second->trajectory.emplace_back(next_x, next_y, step_heading,
                                            obj.second->v, t);
      }

    } else {
      // TODO
    }

    // obj lane id
    if (hdmap_server_) {
      auto id = hdmap_server_->GetNearestLaneId(obj.second->x, obj.second->y,
                                                obj.second->heading,
                                                obj.second->nearest_lane_id);
      obj.second->nearest_lane_id = id;
    }

    running_objects_.push_back(obj.second);
  }

  // update sim_time
  sim_time_ = now_time;
}

void PerceptionNode::PublishObject() {
  // TODO
}

void PerceptionNode::PublishObjectMarker() {
  visualization_msgs::msg::MarkerArray marker_array;

  if (!start_simulation_flag_ ||
      (old_obj_size_ != (int)(running_objects_.size()))) {
    // clear old marker
    visualization_msgs::msg::Marker delete_marker;
    delete_marker.action = 3;
    marker_array.markers.push_back(delete_marker);
    object_marker_pub_->publish(marker_array);
    if (!start_simulation_flag_) {
      return;
    }
  }
  marker_array.markers.clear();

  // model
  for (const auto &obj : running_objects_) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.ns = "object_model";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    marker.type = 1;
    marker.action = 0;
    marker.scale.x = obj->length;
    marker.scale.y = obj->width;
    marker.scale.z = obj->height;
    marker.color.b = 1.0;
    marker.color.g = 1.0;
    marker.color.r = 1.0;
    marker.color.a = 0.7;
    marker.pose.position.x = obj->x;
    marker.pose.position.y = obj->y;
    marker.pose.position.z = 0.0;
    tf2::Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obj->heading);
    marker.pose.orientation.x = temp_qua.x();
    marker.pose.orientation.y = temp_qua.y();
    marker.pose.orientation.z = temp_qua.z();
    marker.pose.orientation.w = temp_qua.w();
    marker_array.markers.push_back(std::move(marker));
  }

  // info
  for (const auto &obj : running_objects_) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.ns = "object_info";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }

    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.z = 0.6;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;
    marker.pose.position.x = obj->x;
    marker.pose.position.y = obj->y;
    marker.pose.position.z = 0.0;
    std::stringstream ss;
    ss << "id:" << std::to_string(obj->id)
       << " type:" << Name(obj->object_class) << "\n"
       << "t:" << std::to_string(obj->remaining_time)
       << " v:" << std::to_string(obj->v) << "\n"
       << "lane_id:" << std::to_string(obj->nearest_lane_id);
    marker.text = ss.str();
    marker_array.markers.push_back(std::move(marker));
  }

  // trajectory
  for (const auto &obj : running_objects_) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.ns = "object_trajectory";
    if (marker_array.markers.empty()) {
      marker.id = 0;
    } else {
      marker.id = marker_array.markers.back().id + 1;
    }
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.3;
    marker.scale.y = 0.3;
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;
    marker.color.a = 0.6;
    for (const auto &traj_point : obj->trajectory) {
      geometry_msgs::msg::Point point;
      point.x = traj_point.x;
      point.y = traj_point.y;
      marker.points.emplace_back(std::move(point));
    }
    marker_array.markers.push_back(std::move(marker));
  }
  object_marker_pub_->publish(marker_array);
}

void PerceptionNode::ObjectCommandCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  AINFO << "Receive rviz cmd: " << msg->header.frame_id;
  int id = int(msg->pose.covariance[0]);
  if (msg->header.frame_id == "delete_object") {
    if (objects_.find(id) != objects_.end()) {
      objects_.erase(id);
    }
  } else if (msg->header.frame_id == "start_simulation") {
    start_simulation_flag_ = true;
    start_sim_time_ = this->get_clock()->now();
    sim_time_ = start_sim_time_;
    for (const auto &obj : objects_) {
      obj.second->Reset();
    }
  } else if (msg->header.frame_id == "stop_simulation") {
    start_simulation_flag_ = false;
    for (const auto &obj : objects_) {
      obj.second->Reset();
    }
  } else if (msg->header.frame_id == "add_object") {
    objects_[id] = std::make_shared<Object>(*msg);
  } else {
    // TODO
  }
}

void PerceptionNode::PublishDebugToolTestTopic() {
  if (running_objects_.empty()) {
    return;
  }
  auto obj = running_objects_.front();
  if (!obj) {
    return;
  }

  nav_msgs::msg::Path path;
  for (const auto &it : obj->trajectory) {
    geometry_msgs::msg::PoseStamped psd;
    psd.pose.position.x = it.x;
    psd.pose.position.y = it.y;
    psd.pose.orientation.x = it.t;
    psd.pose.orientation.y = it.theta;
    path.poses.push_back(std::move(psd));
  }
  debug_tool_test_pub_->publish(path);
}

}  // namespace simulator
}  // namespace deepway