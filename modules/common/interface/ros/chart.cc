/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/interface/ros/conversion.h"

namespace deepway {
namespace pnc {

void DebugConversion(
    const Debug& proto,
    chart_msgs::msg::Debug* const msg) {
  msg->clear_charts();
  for (const auto& chart : proto.charts()) {
    chart_msgs::msg::Chart* chart_msg = msg->add_charts();
    ChartConversion(chart, chart_msg);
    //msg->charts.push_back(chart_msg);
  }

  msg->clear_double_variables();
  for (const auto& value : proto.name_value1()) {
    chart_msgs::msg::DoubleVariablePari* value_msg = msg->add_double_variables();
    value_msg->set_name(value.first);
    value_msg->set_value(value.second);
    //msg->double_variables.push_back(value_msg);
  }

  msg->clear_string_variables();
  for (const auto& value : proto.name_value2()) {
    chart_msgs::msg::StringVariablePari* value_msg = msg->add_string_variables();
    value_msg->set_name(value.first);
    value_msg->set_value(value.second);
    //msg->string_variables.push_back(value_msg);
  }

  if (proto.has_msg()) {
    msg->set_msg(proto.msg());
  }
}

void ChartConversion(
    const Chart& proto,
    chart_msgs::msg::Chart* const msg) {
  if (proto.has_title()) {
    msg->set_title(proto.title());
  }
  if (proto.has_options()) {
    OptionsConversion(proto.options(), (msg->mutable_options()));
  }

  msg->clear_lines();
  for (const auto& line : proto.line()) {
    chart_msgs::msg::Line* line_msg = msg->add_lines();
    LineConversion(line, line_msg);
    //msg->lines.push_back(line_msg);
  }

  msg->clear_polygons();
  for (const auto& polygon : proto.polygon()) {
    chart_msgs::msg::Polygon* polygon_msg = msg->add_polygons();
    PolygonConversion(polygon, polygon_msg);
    //msg->polygons.push_back(polygon_msg);
  }
}

void LineConversion(
    const Line& proto,
    chart_msgs::msg::Line* const msg) {
  if (proto.has_label()) {
    msg->set_label(proto.label());
  }

  if (proto.has_hide_label_in_legend()) {
    msg->set_hide_label_in_legend(proto.hide_label_in_legend());
  }

  msg->clear_point();
  common_msgs::msg::Point2D* point;
  for (const auto& pt : proto.point()) {
    point = msg->add_point();
    Point2DConversion(pt, point);
    //msg->point.push_back(point);
  }
  
  auto itr = proto.properties().find("color");
  if (itr == proto.properties().end()) {
    msg->mutable_color()->set_r(0.0);
    msg->mutable_color()->set_g(0.0);
    msg->mutable_color()->set_b(0.0);
    msg->mutable_color()->set_a(0.0);
  } else {
    RGBAConverison(itr->second, (msg->mutable_color()));
  }

  itr = proto.properties().find("linestyle");
  if (itr == proto.properties().end()) {
    msg->set_line_type(chart_msgs::msg::Line::SOLID);
  } else {
    //LineStyleConversion(itr->second, (msg->mutable_line_type()));
    msg->set_line_type(LineStyleConversion(itr->second));
  }
}

void PolygonConversion(
    const Polygon& proto, 
    chart_msgs::msg::Polygon* const msg) {
  if (proto.has_label()) {
    msg->set_label(proto.label());
  }

  if (proto.has_hide_label_in_legend()) {
    msg->set_hide_label_in_legend(proto.hide_label_in_legend());
  }

  msg->clear_point();
  common_msgs::msg::Point2D* point;
  for (const auto& pt : proto.point()) {
    point = msg->add_point();
    Point2DConversion(pt, point);
    //msg->point.push_back(point);
  }

  auto itr = proto.properties().find("color");
  if (itr == proto.properties().end()) {
    msg->mutable_color()->set_r(0.0);
    msg->mutable_color()->set_g(0.0);
    msg->mutable_color()->set_b(0.0);
    msg->mutable_color()->set_a(0.0);
  } else {
    RGBAConverison(itr->second, (msg->mutable_color()));
  }
}

void OptionsConversion(
    const Options& proto,
    chart_msgs::msg::Options* const msg) {
  if (proto.has_legend_display()) {
    msg->set_legend_display(proto.legend_display());
  }
  if (proto.has_x()) {
    AxisConversion(proto.x(), (msg->mutable_x()));
  }
  if (proto.has_y()) {
    AxisConversion(proto.y(), (msg->mutable_y()));
  }
  if (proto.has_aspect_ratio()) {
    msg->set_aspect_ratio(proto.aspect_ratio());
  }
  if (proto.has_sync_xy_window_size()) {
    msg->set_sync_xy_window_size(proto.sync_xy_window_size());
  }
}

void AxisConversion(
    const Axis& proto,
    chart_msgs::msg::Axis* const msg) {
  if (proto.has_min()) {
    msg->set_min(proto.min());
  }
  if (proto.has_max()) {
    msg->set_max(proto.max());
  }
  if (proto.has_label_string()) {
    msg->set_label_string(proto.label_string());
  }
  if (proto.has_window_size()) {
    msg->set_window_size(proto.window_size());
  }
  if (proto.has_step_size()) {
    msg->set_step_size(proto.step_size());
  }
  if (proto.has_mid_value()) {
    msg->set_mid_value(proto.mid_value());
  }
}

void RGBAConverison(
    const std::string& color,
    chart_msgs::msg::ColorRGBA* const msg) {
  msg->set_r(0.0);
  msg->set_g(0.0);
  msg->set_b(0.0);
  msg->set_a(1.0);

  if (color == "r") {
    msg->set_r(1.0);
  } else if (color == "g") {
    msg->set_g(1.0);
  } else if (color == "b") {
    msg->set_b(1.0);
  } else {
    // default;
  }
}

void LineStyleConversion(
    const std::string& style,
    uint8_t* msg) {
  *msg = chart_msgs::msg::Line::SOLID;
  if (style == "solid") {
    *msg = chart_msgs::msg::Line::SOLID;
  } else if (style == "dashed") {
    *msg = chart_msgs::msg::Line::DASHED;
  } else if (style == "dotted") {
    *msg = chart_msgs::msg::Line::DOTTED;
  }
}

uint8_t LineStyleConversion(
  const std::string& style) {
if (style == "solid") {
  return chart_msgs::msg::Line::SOLID;
} else if (style == "dashed") {
  return chart_msgs::msg::Line::DASHED;
} else if (style == "dotted") {
  return chart_msgs::msg::Line::DOTTED;
} else {
  return chart_msgs::msg::Line::SOLID;
}
}

} // namespace pnc
} // namespace deepway