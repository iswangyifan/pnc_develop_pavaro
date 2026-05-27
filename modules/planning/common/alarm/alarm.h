/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_ALARM_ALARM_H_
#define PLANNING_COMMON_ALARM_ALARM_H_

#include <cmath>
#include <string>
#include <vector>
#include <unordered_set>

#include "common/design_pattern/singleton.h"
#include "common/logger.h"
#include "common/alarm/error_code.h"
#include "common/alarm/alarm_reporter.h"

namespace deepway {
namespace planning {

class Alarm {
 public:

  void clear() {
    error_code_ = ErrorType::kOK;
    error_codes_.clear();
  }

  ErrorType error_code() const {
    return error_code_;
  }

  std::unordered_set<ErrorType> error_codes() const {
    return error_codes_;
  }

  void AddErrorType(const ErrorType& error_type) {
    error_code_ = static_cast<ErrorType>(static_cast<uint64_t>(error_code_) | 
                                         static_cast<uint64_t>(error_type));
    if (error_type == ErrorType::kOK) {
      return;
    }

    error_codes_.insert(error_type);
    AlarmReporter::Instance()->Report(error_type);
  }

  void AddTaskError(const std::string& task_name) {
    ErrorType error_type = TaskErrorType(task_name);
    AddErrorType(error_type);
  }

  std::string GetErrorString() {
    return ErrorTypeString(static_cast<uint64_t>(error_code_));
  }

  ErrorType TaskErrorType(const std::string& task_name) {
    ErrorType error_type = ErrorType::kOK;
    if (task_name == "LATERAL_SHIFT_DECIDER") {
      error_type = ErrorType::kLateralShiftDeciderFailed;
    } else if (task_name == "LANE_BORROW_DECIDER") {
      error_type = ErrorType::kLaneBorrowDeciderFailed;
    } else if (task_name == "PATH_BOUND_DECIDER") {
      error_type = ErrorType::kPathBoundDeciderFailed;
    } else if (task_name == "PATH_OPTIMIZER") {
      error_type = ErrorType::kPathOptimizerFailed;
    } else if (task_name == "PATH_DECIDER") {
      error_type = ErrorType::kPathDeciderFailed;
    } else if (task_name == "ST_GRAPH_DECIDER") {
      error_type = ErrorType::kSTGraphDeciderFailed;
    } else if (task_name == "SPEED_DECIDER") {
      error_type = ErrorType::kSpeedDeciderFailed;
    } else if (task_name == "SPEED_OPTIMIZER") {
      error_type = ErrorType::kSpeedOptimizerFailed;
    } else if (task_name == "MULTI_CANDI_TRAJ_OPTIMIZER") {
      error_type = ErrorType::kMultiCandiTrajOptimizerFailed;
    } else {}
    return error_type;
  }

  std::string ErrorTypeString(const uint64_t error_code) {
    std::string error_string = "";
    if (error_code == 0) {
      error_string.append("No Error");
      return error_string;
    }

    constexpr uint64_t just_num = 1UL;

    if (error_code >> 0 & just_num == 1) {
      error_string.append("LocalizationLost ");
    }

    if (error_code >> 1 & just_num == 1) {
      error_string.append("LocalizationDelay ");
    }

    if (error_code >> 2 & just_num == 1) {
      error_string.append("BrakeInfoLost ");
    }

    if (error_code >> 3 & just_num == 1) {
      error_string.append("BrakeInfoDelay ");
    }

    if (error_code >> 4 & just_num == 1) {
      error_string.append("GearInfoLost ");
    }

    if (error_code >> 5 & just_num == 1) {
      error_string.append("GearInfoDelay ");
    }

    if (error_code >> 6 & just_num == 1) {
      error_string.append("SteerInfoLost ");
    }

    if (error_code >> 7 & just_num == 1) {
      error_string.append("SteerInfoDelay ");
    }

    if (error_code >> 8 & just_num == 1) {
      error_string.append("kThrottleInfoLost ");
    }

    if (error_code >> 9 & just_num == 1) {
      error_string.append("ThrottleInfoDelay ");
    }

    if (error_code >> 10 & just_num == 1) {
      error_string.append("VehicleSpeedInfoLost ");
    }

    if (error_code >> 11 & just_num == 1) {
      error_string.append("VehicleSpeedInfoDelay ");
    }

    if (error_code >> 12 & just_num == 1) {
      error_string.append("VehicleBodyInfoLost ");
    }

    if (error_code >> 13 & just_num == 1) {
      error_string.append("VehicleBodyInfoDelay ");
    }

    if (error_code >> 14 & just_num == 1) {
      error_string.append("EmLanesLost ");
    }

    if (error_code >> 15 & just_num == 1) {
      error_string.append("EmLanesDelay ");
    }

    if (error_code >> 16 & just_num == 1) {
      error_string.append("PredictionLost ");
    }

    if (error_code >> 17 & just_num == 1) {
      error_string.append("PredictionDelay ");
    }

    if (error_code >> 18 & just_num == 1) {
      error_string.append("TrailerDetectionLost ");
    }

    if (error_code >> 19 & just_num == 1) {
      error_string.append("TrailerDetectionDelay ");
    }

    if (error_code >> 20 & just_num == 1) {
      error_string.append("RoutingLost ");
    }

    if (error_code >> 21 & just_num == 1) {
      error_string.append("RoutingDelay ");
    }

    if (error_code >> 22 & just_num == 1) {
      error_string.append("LateralShiftDeciderFailed ");
    }

    if (error_code >> 23 & just_num == 1) {
      error_string.append("LaneBorrowDeciderFailed ");
    }

    if (error_code >> 24 & just_num == 1) {
      error_string.append("PathBoundDeciderFailed ");
    }

    if (error_code >> 25 & just_num == 1) {
      error_string.append("PathOptimizerFailed ");
    }

    if (error_code >> 26 & just_num == 1) {
      error_string.append("PathDeciderFailed ");
    }

    if (error_code >> 27 & just_num == 1) {
      error_string.append("STGraphDeciderFailed ");
    }

    if (error_code >> 28 & just_num == 1) {
      error_string.append("SpeedDeciderFailed ");
    }

    if (error_code >> 29 & just_num == 1) {
      error_string.append("SpeedOptimizerFailed ");
    }

    if (error_code >> 30 & just_num == 1) {
      error_string.append("ReferenceLineEmpty ");
    }

    if (error_code >> 31 & just_num == 1) {
      error_string.append("HasReferenceLineFailed ");
    }

    if (error_code >> 32 & just_num == 1) {
      error_string.append("ChassisInfoLost ");
    }

    if (error_code >> 33 & just_num == 1) {
      error_string.append("ChassisInfoDelay ");
    }

    if (error_code >> 34 & just_num == 1) {
      error_string.append("LeadVehiclesError ");
    }

    if (error_code >> 35 & just_num == 1) {
      error_string.append("kLocalizationNotReady ");
    }

    if (error_code >> 36 & just_num == 1) {
      error_string.append("LocalizationGpsLost ");
    }

    if (error_code >> 37 & just_num == 1) {
      error_string.append("LocalizationInitializing ");
    }

    if (error_code >> 38 & just_num == 1) {
      error_string.append("LeadVehicleFromEMError ");
    }

    if (error_code >> 39 & just_num == 1) {
      error_string.append("LeadVehicleInPlnningError ");
    }

    if (error_code >> 40 & just_num == 1) {
      error_string.append("RegularPathOptimizerFailed ");
    }

    if (error_code >> 41 & just_num == 1) {
      error_string.append("OccLost ");
    }

    if (error_code >> 42 & just_num == 1) {
      error_string.append("OccDelay ");
    }

    return error_string;
  }

 private:
  ErrorType error_code_ = ErrorType::kOK;

 private:
  std::unordered_set<ErrorType> error_codes_;

 private:
  Alarm() {}
  DECLARE_SINGLETON(Alarm)
};

} // namespace planning
} // namespace deepway


#endif // PLANNING_COMMON_ALARM_ALARM_H_