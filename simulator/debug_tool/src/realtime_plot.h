/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SIMULATOR_DEBUG_TOOL_REALTIME_PLOT_H_
#define SIMULATOR_DEBUG_TOOL_REALTIME_PLOT_H_

#include <algorithm>
#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "common/math/box2d.h"
#include "common/math/vec2d.h"
#include "matplotlibcpp.h"

namespace deepway {
namespace simulator {

class RealtimePlot {
 public:
  RealtimePlot(const bool& isequal = true, std::string tittle = "");

  ~RealtimePlot(){};

  void UpdateLine(const std::string& name, const std::vector<double>& x,
                  const std::vector<double>& y, const bool& is_legend = false,
                  const std::string& format = "");
  void UpdateLine(const std::string& name, const std::vector<pnc::Vec2d>& line,
                  const std::string& format);
  void UpdateBox(const std::string& name, const std::vector<double>& points_x,
                 const std::vector<double>& points_y,
                 const std::string& format);
  void UpdateBox(const std::string& name, const pnc::Box2d& box,
                 const std::string& format);
  void UpdateBox(const std::string& name, const std::vector<pnc::Box2d>& boxs,
                 const std::string& format);

  void PlotLine(const std::string& name, const std::vector<double>& x,
                const std::vector<double>& y, const std::string& format,
                const bool& is_clf = false, const bool& is_legend = true);
  void PlotLine(const std::string& name, const std::vector<pnc::Vec2d>& line,
                const std::string& format, const bool& is_clf = false,
                const bool& is_legend = true);
  void PlotText(const std::string& name, const double& x, const double& y,
                const std::string& content);
  void PlotBox(const std::string& name, const std::vector<double>& points_x,
               const std::vector<double>& points_y, const std::string& format,
               const bool& is_legend = true);
  void PlotBox(const std::string& name, const pnc::Box2d& box,
               const std::string& format, const bool& is_legend = true);
  void PlotBox(const std::string& name, const std::vector<pnc::Box2d>& boxs,
               const std::string& format, const bool& is_legend = true);
  void PlotPoint(const double& x, const double& y, const std::string& name,
                 const std::string& format = "ro");
  void PlotPoint(const double& y, const std::string& name,
                 const std::string& format = "ro",
                 const double& timestamp = -1);
  void SubPlot(const long& nrows, const long& ncols, const long& plot_number,
               const double& x_left = 0, const double& x_right = 0,
               const double& y_bottom = 0, const double& y_top = 0);
  void SubPlot(long nrows, long ncols, long rowid, long colid, long rowspan = 1,
               long colspan = 1);
  void Bar(const std::vector<double>& y);

  bool Refresh(const unsigned int& n = 1);

  void Show();

  void Clear();

  void ResetXYlim();

  void SetXYlim();

  void SetXYlim(double x_min, double x_max, double y_min, double y_max);

  void SetAxis(const std::string& str);

  void SetTitle(const std::string& str);

  void SetXLabel(const std::string& str);

  void SetYLabel(const std::string& str);

  void Cla();

  void Clf();

  void NewFigure(int row_resolution, int col_resolution, bool isequal = true,
                 std::string tittle = "");

  void Close();

 private:
  void LinetoVector(const std::vector<pnc::Vec2d>& line, std::vector<double>& x,
                    std::vector<double>& y);
  void AutoAdjustSize(const std::vector<double>& x,
                      const std::vector<double>& y);

 private:
  std::map<std::string, std::shared_ptr<matplotlibcpp::Plot>>
      dynamic_plot_datamap_;
  std::map<std::string, std::vector<std::vector<double>>> dynamic_plot_line_;
  std::map<std::string, bool> solid_plot_datamap_;
  std::map<std::string, std::vector<double>>
      solid_plot_point_;  // vector< double >一维数据时:[横轴time,时间戳]
                          // 二维数据时:[上一周期x,上一周期y]
  unsigned int timecycle_ = 0;
  bool isdatastop_ = false;
  bool isequal_ = false;
  std::array<double, 4> xylim;
};
}  // namespace simulator
}  // namespace deepway

#endif  // SIMULATOR_DEBUG_TOOL_REALTIME_PLOT_H_