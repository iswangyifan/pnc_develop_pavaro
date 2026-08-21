/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_MATH_LOOKUP_TABLE_1D_H_
#define COMMON_MATH_LOOKUP_TABLE_1D_H_

#include <cstddef>
#include <utility>
#include <vector>

namespace deepway {
namespace pnc {

class LookupTable1D {
 public:
  using Point = std::pair<double, double>;
  using Points = std::vector<Point>;

  enum class ExtrapolationMode {
    kClamp = 0,
    kLinear = 1,
    kInvalid = 2,
  };

  LookupTable1D() = default;
  LookupTable1D(const Points& points,
                ExtrapolationMode mode = ExtrapolationMode::kClamp);
  LookupTable1D(Points&& points,
                ExtrapolationMode mode = ExtrapolationMode::kClamp);

  bool Init(const Points& points,
            ExtrapolationMode mode = ExtrapolationMode::kClamp);

  double Lookup(double x) const;
  bool Lookup(double x, double* y) const;

  bool Empty() const;
  std::size_t Size() const;

 private:
  bool IsInitialized() const;
  static bool IsFinite(double value);
  double InterpolateAtSegment(std::size_t segment_index, double x) const;

  Points points_;
  ExtrapolationMode mode_ = ExtrapolationMode::kClamp;
};

}  // namespace pnc
}  // namespace deepway

#endif  // COMMON_MATH_LOOKUP_TABLE_1D_H_
