/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/#

#ifndef LINE_MARKER_H_
#define LINE_MARKER_H_

#include <vector>

#include "common/math/line_segments.h"
#include "common/math/vec2d.h"
#include "visualization_msgs/msg/marker_array.hpp"
// class MarkerLine {
//  public:
//  MarkerLine() =
//  protected:
//   std::vector<visualization_msgs::msg::Marker> markers_;
// }

class SingleSolidLine {
 public:
  SingleSolidLine() {
    marker_.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker_.action = visualization_msgs::msg::Marker::ADD;
  }
  ~SingleSolidLine() = default;
  visualization_msgs::msg::Marker GetMarker(const int& id) {
    marker_.id = id;
    return marker_;
  }
  void set_frame_id(const std::string& str) { marker_.header.frame_id = str; }
  void set_lifetime_in_seconds(double sec) {
    marker_.lifetime = rclcpp::Duration::from_seconds(sec);
  }
  void set_scale(double x, double y, double z) {
    marker_.scale.x = x;
    marker_.scale.y = y;
    marker_.scale.z = z;
  }
  void set_ns(const std::string& str) { marker_.ns = str; }
  void set_rgba(double r, double g, double b, double a) {
    marker_.color.r = r;
    marker_.color.g = g;
    marker_.color.b = b;
    marker_.color.a = a;
  }
  void set_points(const std::vector<deepway::pnc::Vec2d>& points) {
    for (const auto& p : points) {
      geometry_msgs::msg::Point point;
      point.x = p.x();
      point.y = p.y();
      marker_.points.push_back(point);
    }
  }
  void clear_points() { marker_.points.clear(); }

 private:
  visualization_msgs::msg::Marker marker_;
};

class DoubleSolidLine {
 public:
  DoubleSolidLine() {
    marker_1_.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker_1_.action = visualization_msgs::msg::Marker::ADD;
    marker_2_.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker_2_.action = visualization_msgs::msg::Marker::ADD;
  }
  DoubleSolidLine(double val) {
    width_ = val;
    marker_1_.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker_1_.action = visualization_msgs::msg::Marker::ADD;
    marker_2_.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker_2_.action = visualization_msgs::msg::Marker::ADD;
  }
  ~DoubleSolidLine() = default;

  std::vector<visualization_msgs::msg::Marker> GetMarkers(const int& id) {
    marker_1_.id = id;
    marker_2_.id = id + 1;
    return {marker_1_, marker_2_};
  }

  void set_frame_id(const std::string& str) {
    marker_1_.header.frame_id = str;
    marker_2_.header.frame_id = str;
  }
  void set_lifetime_in_seconds(double sec) {
    marker_1_.lifetime = rclcpp::Duration::from_seconds(sec);
    marker_2_.lifetime = rclcpp::Duration::from_seconds(sec);
  }
  void set_scale(double x, double y, double z) {
    marker_1_.scale.x = x;
    marker_1_.scale.y = y;
    marker_1_.scale.z = z;
    marker_2_.scale.x = x;
    marker_2_.scale.y = y;
    marker_2_.scale.z = z;
  }
  void set_ns(const std::string& str) {
    marker_1_.ns = str;
    marker_2_.ns = str;
  }
  void set_rgba(double r, double g, double b, double a) {
    marker_1_.color.r = r;
    marker_1_.color.g = g;
    marker_1_.color.b = b;
    marker_1_.color.a = a;
    marker_2_.color.r = r;
    marker_2_.color.g = g;
    marker_2_.color.b = b;
    marker_2_.color.a = a;
  }
  void set_width(double val) { width_ = val; }
  void set_points(const std::vector<deepway::pnc::Vec2d>& points) {
    // cal theta
    for (int i = 0; i < points.size() - 1; i++) {
      double theta = std::atan2(points[i + 1].y() - points[i].y(),
                                points[i + 1].x() - points[i].x());
      // marker_1_
      geometry_msgs::msg::Point point;
      double theta_1 = theta + M_PI_2;
      point.x = points[i].x() + width_ / 2.0 * std::cos(theta_1);
      point.y = points[i].y() + width_ / 2.0 * std::sin(theta_1);
      marker_1_.points.push_back(point);

      // marker_2_
      double theta_2 = theta - M_PI_2;
      point.x = points[i].x() + width_ / 2.0 * std::cos(theta_2);
      point.y = points[i].y() + width_ / 2.0 * std::sin(theta_2);
      marker_2_.points.push_back(point);
    }
    if (points.size() > 1) {
      double theta =
          std::atan2(points.back().y() - points[points.size() - 2].y(),
                     points.back().x() - points[points.size() - 2].x());

      // marker_1_
      geometry_msgs::msg::Point point;
      double theta_1 = theta + M_PI_2;
      point.x = points.back().x() + width_ / 2.0 * std::cos(theta_1);
      point.y = points.back().y() + width_ / 2.0 * std::sin(theta_1);
      marker_1_.points.push_back(point);

      // marker_2_
      double theta_2 = theta - M_PI_2;
      point.x = points.back().x() + width_ / 2.0 * std::cos(theta_2);
      point.y = points.back().y() + width_ / 2.0 * std::sin(theta_2);
      marker_2_.points.push_back(point);
    }
  }
  void clear_points() {
    marker_1_.points.clear();
    marker_2_.points.clear();
  }

 private:
  double width_ = 0.2;
  visualization_msgs::msg::Marker marker_1_, marker_2_;
};

class SingleDashLine {
 public:
  SingleDashLine() = default;
  ~SingleDashLine() = default;
  SingleDashLine(double empty_s, double line_s) {
    s_step_empty_ = empty_s, s_step_line_ = line_s;
  }
  SingleDashLine(double step_s) {
    s_step_empty_ = step_s, s_step_line_ = step_s;
  }
  void set_s_step_empty(double val) { s_step_empty_ = val; }
  void set_s_step_line(double val) { s_step_line_ = val; }
  void clear_markers() {
    markers_.clear();
    points_.clear();
  }
  void set_points(const std::vector<deepway::pnc::Vec2d>& points) {
    points_ = points;
  }
  void set_frame_id(std::string str) { frame_id_ = str; }
  void set_ns(std::string str) { ns_ = str; }
  void set_scale(double x, double y, double z) {
    scale_x_ = x;
    scale_y_ = y;
    scale_z_ = z;
  }
  void set_rgba(double r, double g, double b, double a) {
    color_r_ = r;
    color_g_ = g;
    color_b_ = b;
    color_a_ = a;
  }
  void set_lifetime_in_seconds(double sec) { lifetime_ = sec; }
  std::vector<visualization_msgs::msg::Marker> GetMarkers(int id) {
    if (points_.empty()) {
      return markers_;
    }
    int start_id = id;
    // resample
    std::vector<deepway::pnc::Vec2d> new_points;
    deepway::pnc::LineSegments line_segments(points_);
    double line_s = line_segments.Length();
    double s = 0.0;
    bool flag = true;
    while (s < line_s) {
      double x, y;
      int i;
      line_segments.GetXY(s, &x, &y, &i);
      new_points.emplace_back(x, y);
      if (flag) {
        s += s_step_line_;
        flag = false;
      } else {
        s += s_step_empty_;
        flag = true;
      }
    }
    // markers
    if (new_points.empty()) {
      return markers_;
    }

    for (int i = 0; i < new_points.size() - 1; i += 2) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = frame_id_;
      marker.ns = ns_;
      marker.id = start_id++;
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.scale.x = scale_x_;
      marker.scale.y = scale_y_;
      marker.scale.z = scale_z_;
      marker.color.r = color_r_;
      marker.color.g = color_g_;
      marker.color.b = color_b_;
      marker.color.a = color_a_;

      geometry_msgs::msg::Point p1, p2;
      p1.x = new_points[i].x();
      p1.y = new_points[i].y();
      marker.points.push_back(p1);
      p2.x = new_points[i + 1].x();
      p2.y = new_points[i + 1].y();
      marker.points.push_back(p2);

      if (lifetime_ > 0.0) {
        marker.lifetime = rclcpp::Duration::from_seconds(lifetime_);
      }

      markers_.push_back(std::move(marker));
    }

    return markers_;
  }

 private:
  double s_step_empty_ = 2.5;
  double s_step_line_ = 1.5;
  std::vector<visualization_msgs::msg::Marker> markers_;
  std::vector<deepway::pnc::Vec2d> points_;

  double lifetime_ = -1.0;
  std::string frame_id_, ns_;
  double scale_x_, scale_y_, scale_z_;
  double color_r_, color_g_, color_b_, color_a_;
};

// DoubleDashLine(){
//   public :

//       private :
// };

#endif