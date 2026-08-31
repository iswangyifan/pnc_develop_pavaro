/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_ALARM_ALARM_REPORER_H_
#define PLANNING_COMMON_ALARM_ALARM_REPORER_H_

#include <cmath>
#include <string>
#include <vector>
#include <unordered_set>

#include "common/design_pattern/singleton.h"
#include "common/logger.h"
#include "common/alarm/error_code.h"

#include "guard_alarm_reporter/alarm_reporter.h"

namespace deepway {
namespace planning {


class AlarmReporter {
 public:
  void Report(const ErrorType& error_code) {
    if (reported_error_codes_.count(error_code)) {
      return;
    } else {
      reported_error_codes_.insert(error_code);
      
      auto itr = ErrorTypeMap.find(error_code);
      if (itr == ErrorTypeMap.end()) {
        return;
      }
      uint32_t report_code = itr->second;

      auto& reporter = dpw::guard::reporter::AlarmReporter::get_instance();

      auto itr2 = AlarmReportMessageMap.find(report_code);
      if (itr2 == AlarmReportMessageMap.end()) {
        return;
      }
      auto& report_msg = itr2->second;
      reporter.report("PLANNING", report_msg.first, report_msg.second, false);
    }
  }

  void ReportResolved(
      const std::unordered_set<ErrorType>& error_codes) {
    for (auto it = reported_error_codes_.begin(); it != reported_error_codes_.end(); ) {
      auto itt = error_codes.find(*it);
      if (itt == error_codes.end()) {
        auto itr = ErrorTypeMap.find(*it);
        if (itr == ErrorTypeMap.end()) {
          AWARN << "Skip resolving unmapped planning alarm error type: "
                << static_cast<uint64_t>(*it);
          it = reported_error_codes_.erase(it);
          continue;
        }
        uint32_t report_code = itr->second;

        auto& reporter = dpw::guard::reporter::AlarmReporter::get_instance();

        auto itr2 = AlarmReportMessageMap.find(report_code);
        if (itr2 == AlarmReportMessageMap.end()) {
          AWARN << "Skip resolving planning alarm without message, report code: "
                << report_code;
          it = reported_error_codes_.erase(it);
          continue;
        }
        auto& report_msg = itr2->second;
        reporter.report("PLANNING", report_msg.first, report_msg.second + " resolved", true);
        it = reported_error_codes_.erase(it);
      } else {
        ++it;
      }
    }
  }

 private:
  std::unordered_set<ErrorType> reported_error_codes_;

 private:
  AlarmReporter() {}
  DECLARE_SINGLETON(AlarmReporter)
};

} // namespace planning
} // namespace deepway


#endif // PLANNING_COMMON_ALARM_ALARM_REPORER_H_
