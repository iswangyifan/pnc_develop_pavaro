/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef SAFETY_COMMON_LOOKUP_TABLE_1D_H_
#define SAFETY_COMMON_LOOKUP_TABLE_1D_H_

#include <cstddef>
#include <utility>
#include <vector>

namespace deepway {
namespace safety {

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

  std::vector<double> LookupBatch(const std::vector<double>& xs) const;

  bool Slope(double x, double* slope) const;

  bool Empty() const;
  std::size_t Size() const;
  double MinX() const;
  double MaxX() const;

  bool IsMonotonicX() const;

 private:
  bool IsInitialized() const;

  static bool IsFinite(double value);

  std::size_t FindSegmentIndexForSlope(double x) const;

  double InterpolateAtSegment(std::size_t segment_index, double x) const;

  Points points_;
  ExtrapolationMode mode_ = ExtrapolationMode::kClamp;
};

}  // namespace safety
}  // namespace deepway

#endif  // SAFETY_COMMON_LOOKUP_TABLE_1D_H_
