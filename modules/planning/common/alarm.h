/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_ALARM_H_
#define PLANNING_COMMON_ALARM_H_

#include <cmath>
#include <string>

#include "common/design_pattern/singleton.h"
#include "common/logger/logger.h"

namespace deepway {
namespace planning {

enum class ErrorType : uint64_t {
  kOK = 0UL,

  // Localization
  kLocalizationLost = 1UL << 0,
  kLocalizationDelay = 1UL << 1,

  // Chassis
  kBrakeInfoLost = 1UL << 2,
  kBrakeInfoDelay = 1UL << 3,

  kGearInfoLost = 1UL << 4,
  kGearInfoDelay = 1UL << 5,

  kSteerInfoLost = 1UL << 6,
  kSteerInfoDelay = 1UL << 7,

  kThrottleInfoLost = 1UL << 8,
  kThrottleInfoDelay = 1UL << 9,

  kVehicleSpeedInfoLost = 1UL << 10,
  kVehicleSpeedInfoDelay = 1UL << 11,

  kVehicleBodyInfoLost = 1UL << 12,
  kVehicleBodyInfoDelay = 1UL << 13,

  // em lanes
  kEmLanesLost = 1UL << 14,
  kEmLanesDelay = 1UL << 15,

  // prediction
  kPredictionLost = 1UL << 16,
  kPredictionDelay = 1UL << 17,

  // perception
  kTrailerDetectionLost = 1UL << 18,
  kTrailerDetectionDelay = 1UL << 19,

  // routing
  kRoutingLost = 1UL << 20,
  kRoutingDelay = 1UL << 21,

  // planning, task
  kLateralShiftDeciderFailed = 1UL << 22,
  kLaneBorrowDeciderFailed = 1UL << 23,
  kPathBoundDeciderFailed = 1UL << 24,
  kPathOptimizerFailed = 1UL << 25,
  kPathDeciderFailed = 1UL << 26,
  kSTGraphDeciderFailed = 1UL << 27,
  kSpeedDeciderFailed = 1UL << 28,
  kSpeedOptimizerFailed = 1UL << 29,

  // ReferenceLine
  kReferenceLineEmpty = 1UL << 30,
  kHasReferenceLineFailed = 1UL << 31,

  // Chassis
  KChassisInfoLost = 1UL << 32,
  KChassisInfoDelay = 1UL << 33,

  // LeadVehicle
  kLeadVehiclesError = 1UL << 34,

  // Localization
  kLocalizationNotReady = 1UL << 35,
  kLocalizationGpsLost = 1UL << 36,
  kLocalizationInitializing = 1UL << 37,
  
  // LeadVehicle
  kLeadVehicleFromEMError = 1UL << 38,
  kLeadVehicleInPlnningError = 1UL << 39,

};

class Alarm {
 public:

  void clear() {
    error_code_ = ErrorType::kOK;
  }

  ErrorType error_code() const {
    return error_code_;
  }

  void AddErrorType(const ErrorType& error_type) {
    error_code_ = static_cast<ErrorType>(static_cast<uint64_t>(error_code_) | 
                                         static_cast<uint64_t>(error_type));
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
      error_string.append("ThrottleInfoDelay ");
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
      error_string.append("kLeadVehiclesError ");
    }

    if (error_code >> 35 & just_num == 1) {
      error_string.append("kLocalizationNotReady ");
    }

    if (error_code >> 36 & just_num == 1) {
      error_string.append("kLocalizationGpsLost ");
    }

    if (error_code >> 37 & just_num == 1) {
      error_string.append("kLocalizationInitializing ");
    }

    if (error_code >> 38 & just_num == 1) {
      error_string.append("kLeadVehicleFromEMError ");
    }

    if (error_code >> 39 & just_num == 1) {
      error_string.append("kLeadVehicleInPlnningError ");
    }

    return error_string;
  }

 private:
  ErrorType error_code_ = ErrorType::kOK;

 private:
  Alarm() {}
  DECLARE_SINGLETON(Alarm)
};

} // namespace planning
} // namespace deepway


#endif // PLANNING_COMMON_ALARM_H_