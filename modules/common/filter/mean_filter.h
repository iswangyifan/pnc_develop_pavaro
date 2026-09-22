/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef COMMON_FILTER_MEAN_FILTER_H_
#define COMMON_FILTER_MEAN_FILTER_H_

#include <cstdint>
#include <deque>
#include <utility>
#include <vector>
#include <limits>

#include "common/logger/logger.h"

namespace deepway {
namespace pnc {

/**
 * @class MeanFilter
 * @brief The MeanFilter class is used to smoothen a series of noisy numbers,
 * such as sensor data or the output of a function that we wish to be smoother.
 *
 * This is achieved by keeping track of the last k measurements
 * (where k is the window size), and returning the average of all but the
 * minimum and maximum measurements, which are likely to be outliers.
 */
class MeanFilter {
 public:
  /**
   * @brief Initializes a MeanFilter with a given window size.
   * @param window_size The window size of the MeanFilter.
   * Older measurements are discarded.
   */
  explicit MeanFilter(const std::uint_fast8_t window_size);
  /**
   * @brief Default constructor; defers initialization.
   */
  MeanFilter() = default;
  /**
   * @brief Default destructor.
   */
  ~MeanFilter() = default;
  /**
   * @brief Processes a new measurement in amortized constant time.
   * @param measurement The measurement to be processed by the filter.
   */
  double Update(const double measurement);
  /**
   * @brief Returns the current filtered value based on the existing
   * window without adding a new measurement.  Returns 0.0 if not
   * initialized or the window is empty.
   */
  double GetFilteredValue() const;
  
  void Clear();

  size_t window_size() { return static_cast<size_t>(window_size_); };
  
  size_t values_size() { return static_cast<size_t>(values_.size()); };

 private:
  void RemoveEarliest();

  void Insert(const double value);

  double GetMin() const;
  double GetMax() const;

  bool ShouldPopOldestCandidate(const std::uint_fast8_t old_time) const;

 private:
  std::uint_fast8_t window_size_ = 0;
  double sum_ = 0.0;
  std::uint_fast8_t time_ = 0;
  // front = earliest
  std::deque<double> values_;
  // front = min
  std::deque<std::pair<std::uint_fast8_t, double>> min_candidates_;
  // front = max
  std::deque<std::pair<std::uint_fast8_t, double>> max_candidates_;
  bool initialized_ = false;
};

}  // namespace pnc
}  // namespace deepway

#endif // COMMON_FILTER_MEAN_FILTER_H_
