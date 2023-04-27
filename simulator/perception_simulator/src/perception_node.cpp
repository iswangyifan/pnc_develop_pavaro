/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "perception_node.h"

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_ros/transform_broadcaster.h"

namespace deepway {
namespace simulator {

void PerceptionNode::ObjectTimerCallback() {
  // update object
  UpdateObject();

  // publish object
  PublishObject();

  // publish object marker
  PublishObjectMarker();
}

void PerceptionNode::UpdateObject() {
  running_objects_.clear();
  if (!start_simulation_flag_) return;
  // TODO
  // update object according to time
  auto temp_time = this->get_clock()->now();
  auto time = temp_time - start_sim_time_;

  for (const auto &obj : objects_) {
    // update remaining time
    if (time.seconds() < obj.second->start_time_ ||
        time.seconds() > obj.second->start_time_ + obj.second->life_time_)
      continue;
    obj.second->remaining_time_ =
        obj.second->start_time_ + obj.second->life_time_ - time.seconds();
    // update x_ y_ heading
    if (obj.second->object_path_class_ == ObjectPathClass::LINE) {
      obj.second->x_ += obj.second->v_ * std::cos(obj.second->heading_) *
                        (temp_time - sim_time_).seconds();
      obj.second->y_ += obj.second->v_ * std::sin(obj.second->heading_) *
                        (temp_time - sim_time_).seconds();
      // traj
      obj.second->trajectory_.clear();
      for (double t = 0.0; t <= obj.second->traj_time_;
           t += obj.second->traj_time_resolution_) {
        obj.second->trajectory_.emplace_back(
            obj.second->x_ +
                obj.second->v_ * std::cos(obj.second->heading_) * t,
            obj.second->y_ +
                obj.second->v_ * std::sin(obj.second->heading_) * t,
            obj.second->heading_, obj.second->v_);
      }
    } else if (obj.second->object_path_class_ == ObjectPathClass::LANE) {
      // TODO
    } else {
      // TODO
    }
    running_objects_.push_back(obj.second);
  }

  // update sim_time
  sim_time_ = temp_time;
}

void PerceptionNode::PublishObject() {
  // TODO
}

void PerceptionNode::PublishObjectMarker() {
  visualization_msgs::msg::MarkerArray marker_array;

  if (!start_simulation_flag_) {
    // clear old marker
    visualization_msgs::msg::Marker delete_marker;
    delete_marker.action = 3;
    marker_array.markers.push_back(delete_marker);
    object_marker_pub_->publish(marker_array);
    return;
  }

  // model
  for (const auto &obj : running_objects_) {
    // ignore remaining_time <0
    // if (obj->remaining_time_ <= 0.0) continue;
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
    marker.scale.x = obj->length_;
    marker.scale.y = obj->width_;
    marker.scale.z = obj->height_;
    marker.color.b = 1.0;
    marker.color.g = 1.0;
    marker.color.r = 1.0;
    marker.color.a = 0.7;
    marker.pose.position.x = obj->x_;
    marker.pose.position.y = obj->y_;
    marker.pose.position.z = 0.0;
    tf2::Quaternion temp_qua;
    temp_qua.setRPY(0.0, 0.0, obj->heading_);
    marker.pose.orientation.x = temp_qua.x();
    marker.pose.orientation.y = temp_qua.y();
    marker.pose.orientation.z = temp_qua.z();
    marker.pose.orientation.w = temp_qua.w();
    marker_array.markers.push_back(std::move(marker));
  }

  // info
  for (const auto &obj : running_objects_) {
    // ignore remaining_time <0
    // if (obj->remaining_time_ <= 0.0) continue;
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
    marker.pose.position.x = obj->x_;
    marker.pose.position.y = obj->y_;
    marker.pose.position.z = 0.0;
    std::stringstream ss;
    ss << "id:" << std::to_string(obj->id_)
       << " type:" << Name(obj->object_class_) << "\n"
       << "t:" << std::to_string(obj->remaining_time_)
       << " v:" << std::to_string(obj->v_);
    marker.text = ss.str();
    marker_array.markers.push_back(std::move(marker));
  }

  // trajectory
  for (const auto &obj : running_objects_) {
    // ignore remaining_time > life_time object
    // if (obj->remaining_time_ <= 0.0) continue;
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
    for (const auto &traj_point : obj->trajectory_) {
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

}  // namespace simulator
}  // namespace deepway