/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <vector>
#include <string>
#include <limits>

#include "planning/common/speed/st_point.h"
#include "common/math/polygon2d.h"

#ifndef PLANNING_COMMON_SPEED_ST_BOUNDARY_H_
#define PLANNING_COMMON_SPEED_ST_BOUNDARY_H_

namespace deepway {
namespace planning {

class STBoundary : public pnc::Polygon2d {
 public:
  STBoundary() = default;
  ~STBoundary() = default;

  explicit STBoundary(
      const std::vector<std::pair<STPoint, STPoint>>& point_pairs,
      bool is_accurate_boundary = false);

  explicit STBoundary(const std::vector<pnc::Point2D>& points) = delete;

  static STBoundary CreateInstance(
      const std::vector<STPoint>& lowr_points,
      const std::vector<STPoint>& upper_points);

  bool IsEmpty() const;

  bool GetUnblockSRange(const double t, double& lower, double& upper);
  bool GetBoundarySRange(const double t, double& lower, double& upper);
  bool GetBoundarySlopes(const double t, double& ds_lower, double& ds_upper);

  enum BoundaryType {
    UNKNOWN,
    STOP,
    FOLLOW,
    YEILD,
    OVERTAKE,
    KEEP_CLEAR,
  };

  static std::string TypeName(const BoundaryType& type);
  BoundaryType boundary_type() const;
  static std::string id();

  void set_id(const std::string& id);
  void set_boundary_type(const BoundaryType& type);

  double min_s() const;
  double min_t() const;
  double max_s() const;
  double max_t() const;

  std::vector<STPoint> upper_points() const { return upper_points_; }
  std::vector<STPoint> lower_points() const { return lower_points_; }

  bool IsPointInBoundary(const STPoint& st_point) const;
  STBoundary ExpandByS(const double s) const;
  STBoundary ExpandByT(const double t) const;

  void set_upper_left_point(const STPoint& st_point);
  void set_upper_right_point(const STPoint& st_point);
  void set_bottom_left_point(const STPoint& st_point);
  void set_bottom_right_point(const STPoint& st_point);

  void SetCharacteristicLength(const double characteristic_length);

 private:
  bool IsVaild(const std::vector<std::pair<STPoint, STPoint>>& point_pairs) const;
  void RemoveRedundantPoints(
      std::vector<std::pair<STPoint, STPoint>>* point_pairs);
  bool GetIndexRange(const std::vector<STPoint>& points, const double t,
                     size_t* left, size_t* right) const;

 private:
  BoundaryType boundary_type_ = BoundaryType::UNKNOWN;

  std::vector<STPoint> upper_points_;
  std::vector<STPoint> lower_points_;

  std::string id_;
  double characteristic_length_ = 0.0;
  double min_s_ = std::numeric_limits<double>::max();
  double max_s_ = std::numeric_limits<double>::lowest();
  double min_t_ = std::numeric_limits<double>::max();
  double max_t_ = std::numeric_limits<double>::lowest();

  STPoint bottom_left_point_;
  STPoint bottom_right_point_;
  STPoint upper_left_point_;
  STPoint upper_right_point_;
};

} // namespace planning
} // namespace deepway

#endif // PLANNING_COMMON_SPEED_ST_BOUNDARY_H_