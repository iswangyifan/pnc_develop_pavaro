/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/#

#ifndef LINE_MARKER_H_
#define LINE_MARKER_H_

#include <vector>

#include "common/math/line_segments.h"
#include "common/math/vec2d.h"
#include "visualization_msgs/proto/MarkerArray.pb.h"
// class MarkerLine {
//  public:
//  MarkerLine() =
//  protected:
//   std::vector<visualization_msgs::msg::Marker> markers_;
// }

static builtin_interfaces::msg::Duration from_seconds(double seconds) {
  builtin_interfaces::msg::Duration duration;
  duration.set_nanosec(static_cast<int64_t>(((seconds) * (1000LL * 1000LL * 1000LL))));
  return duration;
}

class SingleSolidLine {
 public:
  SingleSolidLine() {
    marker_.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    marker_.set_action(visualization_msgs::msg::Marker::ADD);
  }
  ~SingleSolidLine() = default;
  visualization_msgs::msg::Marker GetMarker(const int& id) {
    marker_.set_id(id);
    return marker_;
  }
  void set_frame_id(const std::string& str) { marker_.mutable_header()->set_frame_id(str); }
  void set_lifetime_in_seconds(double sec) {
    marker_.mutable_lifetime()->CopyFrom(from_seconds(sec));
  }
  void set_scale(double x, double y, double z) {
    marker_.mutable_scale()->set_x(x);
    marker_.mutable_scale()->set_y(y);
    marker_.mutable_scale()->set_z(z);
  }
  void set_ns(const std::string& str) { marker_.set_ns(str); }
  void set_rgba(double r, double g, double b, double a) {
    marker_.mutable_color()->set_r(r);
    marker_.mutable_color()->set_g(g);
    marker_.mutable_color()->set_b(b);
    marker_.mutable_color()->set_a(a);
  }
  void set_points(const std::vector<deepway::pnc::Vec2d>& points) {
    for (const auto& p : points) {
      geometry_msgs::msg::Point* point = marker_.add_points();
      point->set_x(p.x());
      point->set_y(p.y());
      //marker_.points.push_back(point);
    }
  }
  void clear_points() { marker_.clear_points(); }

 private:
  visualization_msgs::msg::Marker marker_;
};

class DoubleSolidLine {
 public:
  DoubleSolidLine() {
    marker_1_.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    marker_1_.set_action(visualization_msgs::msg::Marker::ADD);
    marker_2_.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    marker_2_.set_action(visualization_msgs::msg::Marker::ADD);
  }
  DoubleSolidLine(double val) {
    width_ = val;
    marker_1_.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    marker_1_.set_action(visualization_msgs::msg::Marker::ADD);
    marker_2_.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
    marker_2_.set_action(visualization_msgs::msg::Marker::ADD);
  }
  ~DoubleSolidLine() = default;

  std::vector<visualization_msgs::msg::Marker> GetMarkers(const int& id) {
    marker_1_.set_id(id);
    marker_2_.set_id(id + 1);
    return {marker_1_, marker_2_};
  }

  void set_frame_id(const std::string& str) {
    marker_1_.mutable_header()->set_frame_id(str);
    marker_2_.mutable_header()->set_frame_id(str);
  }
  void set_lifetime_in_seconds(double sec) {
    marker_1_.mutable_lifetime()->CopyFrom(from_seconds(sec));
    marker_2_.mutable_lifetime()->CopyFrom(from_seconds(sec));
  }
  void set_scale(double x, double y, double z) {
    marker_1_.mutable_scale()->set_x(x);
    marker_1_.mutable_scale()->set_y(y);
    marker_1_.mutable_scale()->set_z(z);
    marker_2_.mutable_scale()->set_x(x);
    marker_2_.mutable_scale()->set_y(y);
    marker_2_.mutable_scale()->set_z(z);
  }
  void set_ns(const std::string& str) {
    marker_1_.set_ns(str);
    marker_2_.set_ns(str);
  }
  void set_rgba(double r, double g, double b, double a) {
    marker_1_.mutable_color()->set_r(r);
    marker_1_.mutable_color()->set_g(g);
    marker_1_.mutable_color()->set_b(b);
    marker_1_.mutable_color()->set_a(a);
    marker_2_.mutable_color()->set_r(r);
    marker_2_.mutable_color()->set_g(g);
    marker_2_.mutable_color()->set_b(b);
    marker_2_.mutable_color()->set_a(a);
  }
  void set_width(double val) { width_ = val; }
  void set_points(const std::vector<deepway::pnc::Vec2d>& points) {
    // cal theta
    for (int i = 0; i < points.size() - 1; i++) {
      double theta = std::atan2(points[i + 1].y() - points[i].y(),
                                points[i + 1].x() - points[i].x());
      // marker_1_
      geometry_msgs::msg::Point* point = marker_1_.add_points();
      double theta_1 = theta + M_PI_2;
      point->set_x(points[i].x() + width_ / 2.0 * std::cos(theta_1));
      point->set_y(points[i].y() + width_ / 2.0 * std::sin(theta_1));
      //marker_1_.points.push_back(point);

      // marker_2_
      geometry_msgs::msg::Point* point2 = marker_2_.add_points();
      double theta_2 = theta - M_PI_2;
      point2->set_x(points[i].x() + width_ / 2.0 * std::cos(theta_2));
      point2->set_y(points[i].y() + width_ / 2.0 * std::sin(theta_2));
      //marker_2_.points.push_back(point);
    }
    if (points.size() > 1) {
      double theta =
          std::atan2(points.back().y() - points[points.size() - 2].y(),
                     points.back().x() - points[points.size() - 2].x());

      // marker_1_
      geometry_msgs::msg::Point* point = marker_1_.add_points();
      double theta_1 = theta + M_PI_2;
      point->set_x(points.back().x() + width_ / 2.0 * std::cos(theta_1));
      point->set_y(points.back().y() + width_ / 2.0 * std::sin(theta_1));
      //marker_1_.points.push_back(point);

      // marker_2_
      geometry_msgs::msg::Point* point2 = marker_2_.add_points();
      double theta_2 = theta - M_PI_2;
      point2->set_x(points.back().x() + width_ / 2.0 * std::cos(theta_2));
      point2->set_y(points.back().y() + width_ / 2.0 * std::sin(theta_2));
      //marker_2_.points.push_back(point);
    }
  }
  void clear_points() {
    marker_1_.clear_points();
    marker_2_.clear_points();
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
      marker.mutable_header()->set_frame_id(frame_id_);
      marker.set_ns(ns_);
      marker.set_id(start_id++);
      marker.set_type(visualization_msgs::msg::Marker::LINE_STRIP);
      marker.set_action(visualization_msgs::msg::Marker::ADD);
      marker.mutable_scale()->set_x(scale_x_);
      marker.mutable_scale()->set_y(scale_y_);
      marker.mutable_scale()->set_z(scale_z_);
      marker.mutable_color()->set_r(color_r_);
      marker.mutable_color()->set_g(color_g_);
      marker.mutable_color()->set_b(color_b_);
      marker.mutable_color()->set_a(color_a_);

      geometry_msgs::msg::Point* p1 = marker.add_points();
      p1->set_x(new_points[i].x());
      p1->set_y(new_points[i].y());
      //marker.points.push_back(p1);
      geometry_msgs::msg::Point* p2 = marker.add_points();
      p2->set_x(new_points[i + 1].x());
      p2->set_y(new_points[i + 1].y());
      //marker.points.push_back(p2);

      if (lifetime_ > 0.0) {
        marker.mutable_lifetime()->CopyFrom(from_seconds(lifetime_));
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