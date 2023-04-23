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
  explicit MeanFilter(const std::uint_fast8_t window_size) 
      :  window_size_(window_size) {
    CHECK_GT(window_size_, 0);
    CHECK_LE(window_size_, std::numeric_limits<std::uint_fast8_t>::max() / 2);
    initialized_ = true;
  }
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
  double Update(const double measurement) {
    ACHECK(initialized_);
    CHECK_LE(values_.size(), window_size_);
    CHECK_LE(min_candidates_.size(), window_size_);
    CHECK_LE(max_candidates_.size(), window_size_);
    ++time_;
    time_ %= static_cast<std::uint_fast8_t>(2 * window_size_);
    if (values_.size() == window_size_) {
      RemoveEarliest();
    }
    Insert(measurement);
    if (values_.size() > 2) {
      return (sum_ - GetMin() - GetMax()) /
          static_cast<double>(values_.size() - 2);
    } else {
      return sum_ / static_cast<double>(values_.size());
    }
  }

  void Clear() {
    sum_ = 0.0;
    values_.clear();
    min_candidates_.clear();
    max_candidates_.clear();
  }

 private:
  void RemoveEarliest() {
    CHECK_EQ(values_.size(), window_size_);
    double removed = values_.front();
    values_.pop_front();
    sum_ -= removed;
    if (ShouldPopOldestCandidate(min_candidates_.front().first)) {
      min_candidates_.pop_front();
    }
    if (ShouldPopOldestCandidate(max_candidates_.front().first)) {
      max_candidates_.pop_front();
    }
  }

  void Insert(const double value) {
    values_.push_back(value);
    sum_ += value;
    while (min_candidates_.size() > 0 && min_candidates_.back().second > value) {
      min_candidates_.pop_back();
    }
    min_candidates_.push_back(std::make_pair(time_, value));
    while (max_candidates_.size() > 0 && max_candidates_.back().second < value) {
      max_candidates_.pop_back();
    }
    max_candidates_.push_back(std::make_pair(time_, value));
  }

  double GetMin() const {
    if (min_candidates_.empty()) {
      return std::numeric_limits<double>::infinity();
    } else {
      return min_candidates_.front().second;
    }
  }

  double GetMax() const {
    if (max_candidates_.empty()) {
      return -std::numeric_limits<double>::infinity();
    } else {
      return max_candidates_.front().second;
    }
  }

  bool ShouldPopOldestCandidate(const std::uint_fast8_t old_time) const {
    if (old_time < window_size_) {
      CHECK_LE(time_, old_time + window_size_);
      return old_time + window_size_ == time_;
    } else if (time_ < window_size_) {
      CHECK_GE(old_time, time_ + window_size_);
      return old_time == time_ + window_size_;
    } else {
      return false;
    }
  }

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
