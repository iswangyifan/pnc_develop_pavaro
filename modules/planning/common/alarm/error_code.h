/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef PLANNING_COMMON_ALARM_ERROR_CODE_H_
#define PLANNING_COMMON_ALARM_ERROR_CODE_H_

#include <unordered_map>
#include <string>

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

  kRegularPathOptimizerFailed = 1UL << 40,

  // Occ
  kOccLost = 1UL << 41,
  kOccDelay = 1UL << 42,

  // planning, task
  kMultiCandiTrajOptimizerFailed = 1UL << 43,
};

static const std::unordered_map<ErrorType, uint32_t> 
ErrorTypeMap = { 
  // {ErrorType::kLocalizationLost, 0x00008001}, 
  // {ErrorType::kLocalizationDelay, 0x00008002}, 
  // {ErrorType::kBrakeInfoLost, 0x00008003}, 
  // {ErrorType::kBrakeInfoDelay, 0x00008004}, 
  // {ErrorType::kGearInfoLost, 0x00008005}, 
  // {ErrorType::kGearInfoDelay, 0x00008006}, 
  // {ErrorType::kSteerInfoLost, 0x00008007}, 
  // {ErrorType::kSteerInfoDelay, 0x00008008}, 
  // {ErrorType::kThrottleInfoLost, 0x00008009}, 
  // {ErrorType::kThrottleInfoDelay, 0x0000800A}, 
  // {ErrorType::kVehicleSpeedInfoLost, 0x0000800B}, 
  // {ErrorType::kVehicleSpeedInfoDelay, 0x0000800C}, 
  // {ErrorType::kVehicleBodyInfoLost, 0x0000800D}, 
  // {ErrorType::kVehicleBodyInfoDelay, 0x0000800E}, 
  // {ErrorType::kEmLanesLost, 0x0000800F}, 
  // {ErrorType::kEmLanesDelay, 0x00008010}, 
  // {ErrorType::kPredictionLost, 0x00008011}, 
  // {ErrorType::kPredictionDelay, 0x00008012}, 
  // {ErrorType::kTrailerDetectionLost, 0x00008013}, 
  // {ErrorType::kTrailerDetectionDelay, 0x00008014}, 
  // {ErrorType::kRoutingLost, 0x00008015}, 
  // {ErrorType::kRoutingDelay, 0x00008016}, 

  {ErrorType::kLateralShiftDeciderFailed, 0x00008017}, 
  {ErrorType::kLaneBorrowDeciderFailed, 0x00008018}, 
  {ErrorType::kPathBoundDeciderFailed, 0x00008019}, 
  {ErrorType::kPathOptimizerFailed, 0x0000801A}, 
  {ErrorType::kPathDeciderFailed, 0x0000801B}, 
  {ErrorType::kSTGraphDeciderFailed, 0x0000801C}, 
  {ErrorType::kSpeedDeciderFailed, 0x0000801D}, 
  {ErrorType::kSpeedOptimizerFailed, 0x0000801E}, 
  // {ErrorType::kReferenceLineEmpty, 0x0000801F}, 
  // {ErrorType::kHasReferenceLineFailed, 0x00008020}, 

  // {ErrorType::KChassisInfoLost, 0x00008021}, 
  // {ErrorType::KChassisInfoDelay, 0x00008022}, 
  // {ErrorType::kLeadVehiclesError, 0x00008023}, 
  // {ErrorType::kLocalizationNotReady, 0x00008024}, 
  // {ErrorType::kLocalizationGpsLost, 0x00008025}, 
  // {ErrorType::kLocalizationInitializing, 0x00008026}, 

  {ErrorType::kLeadVehicleFromEMError, 0x00008027}, 
  {ErrorType::kLeadVehicleInPlnningError, 0x00008028}, 
};

static const std::unordered_map<uint32_t, std::pair<std::string, std::string>> 
AlarmReportMessageMap = { 
  {0x00008001, {"/PNC/PLANNING/INPUT/LocalizationLost", "/PNC/PLANNING/INPUT/LocalizationLost"}}, 
  {0x00008002, {"/PNC/PLANNING/INPUT/LocalizationDelay", "/PNC/PLANNING/INPUT/LocalizationDelay"}}, 
  {0x00008003, {"/PNC/PLANNING/INPUT/BrakeInfoLost", "/PNC/PLANNING/INPUT/BrakeInfoLost"}}, 
  {0x00008004, {"/PNC/PLANNING/INPUT/BrakeInfoDelay", "/PNC/PLANNING/INPUT/BrakeInfoDelay"}}, 
  {0x00008005, {"/PNC/PLANNING/INPUT/GearInfoLost", "/PNC/PLANNING/INPUT/GearInfoLost"}}, 
  {0x00008006, {"/PNC/PLANNING/INPUT/GearInfoDelay", "/PNC/PLANNING/INPUT/GearInfoDelay"}}, 
  {0x00008007, {"/PNC/PLANNING/INPUT/SteerInfoLost", "/PNC/PLANNING/INPUT/SteerInfoLost"}}, 
  {0x00008008, {"/PNC/PLANNING/INPUT/SteerInfoDelay", "/PNC/PLANNING/INPUT/SteerInfoDelay"}}, 
  {0x00008009, {"/PNC/PLANNING/INPUT/ThrottleInfoLost", "/PNC/PLANNING/INPUT/ThrottleInfoLost"}}, 
  {0x0000800A, {"/PNC/PLANNING/INPUT/ThrottleInfoDelay", "/PNC/PLANNING/INPUT/ThrottleInfoDelay"}}, 
  {0x0000800B, {"/PNC/PLANNING/INPUT/VehicleSpeedInfoLost", "/PNC/PLANNING/INPUT/VehicleSpeedInfoLost"}}, 
  {0x0000800C, {"/PNC/PLANNING/INPUT/VehicleSpeedInfoDelay", "/PNC/PLANNING/INPUT/VehicleSpeedInfoDelay"}}, 
  {0x0000800D, {"/PNC/PLANNING/INPUT/VehicleBodyInfoLost", "/PNC/PLANNING/INPUT/VehicleBodyInfoLost"}}, 
  {0x0000800E, {"/PNC/PLANNING/INPUT/VehicleBodyInfoDelay", "/PNC/PLANNING/INPUT/VehicleBodyInfoDelay"}}, 
  {0x0000800F, {"/PNC/PLANNING/INPUT/EmLanesLost", "/PNC/PLANNING/INPUT/EmLanesLost"}}, 
  {0x00008010, {"/PNC/PLANNING/INPUT/EmLanesDelay", "/PNC/PLANNING/INPUT/EmLanesDelay"}}, 
  {0x00008011, {"/PNC/PLANNING/INPUT/PredictionLost", "/PNC/PLANNING/INPUT/PredictionLost"}}, 
  {0x00008012, {"/PNC/PLANNING/INPUT/PredictionDelay", "/PNC/PLANNING/INPUT/PredictionDelay"}}, 
  {0x00008013, {"/PNC/PLANNING/INPUT/TrailerDetectionLost", "/PNC/PLANNING/INPUT/TrailerDetectionLost"}}, 
  {0x00008014, {"/PNC/PLANNING/INPUT/TrailerDetectionDelay", "/PNC/PLANNING/INPUT/TrailerDetectionDelay"}}, 
  {0x00008015, {"/PNC/PLANNING/INPUT/RoutingLost", "/PNC/PLANNING/INPUT/RoutingLost"}}, 
  {0x00008016, {"/PNC/PLANNING/INPUT/RoutingDelay", "/PNC/PLANNING/INPUT/RoutingDelay"}}, 

  {0x00008017, {"/PNC/PLANNING/PROCESS/LateralShiftDeciderFailed", "/PNC/PLANNING/PROCESS/LateralShiftDeciderFailed"}}, 
  {0x00008018, {"/PNC/PLANNING/PROCESS/LaneBorrowDeciderFailed", "/PNC/PLANNING/PROCESS/LaneBorrowDeciderFailed"}}, 
  {0x00008019, {"/PNC/PLANNING/PROCESS/PathBoundDeciderFailed", "/PNC/PLANNING/PROCESS/PathBoundDeciderFailed"}}, 
  {0x0000801A, {"/PNC/PLANNING/PROCESS/PathOptimizerFailed", "/PNC/PLANNING/PROCESS/PathOptimizerFailed"}}, 
  {0x0000801B, {"/PNC/PLANNING/PROCESS/PathDeciderFailed", "/PNC/PLANNING/PROCESS/PathDeciderFailed"}}, 
  {0x0000801C, {"/PNC/PLANNING/PROCESS/STGraphDeciderFailed", "/PNC/PLANNING/PROCESS/STGraphDeciderFailed"}}, 
  {0x0000801D, {"/PNC/PLANNING/PROCESS/SpeedDeciderFailed", "/PNC/PLANNING/PROCESS/SpeedDeciderFailed"}}, 
  {0x0000801E, {"/PNC/PLANNING/PROCESS/SpeedOptimizerFailed", "/PNC/PLANNING/PROCESS/SpeedOptimizerFailed"}}, 
  {0x0000801F, {"/PNC/PLANNING/PROCESS/ReferenceLineEmpty", "/PNC/PLANNING/PROCESS/ReferenceLineEmpty"}}, 
  {0x00008020, {"/PNC/PLANNING/PROCESS/HasReferenceLineFailed", "/PNC/PLANNING/PROCESS/HasReferenceLineFailed"}}, 

  {0x00008021, {"/PNC/PLANNING/INPUT/ChassisInfoLost", "/PNC/PLANNING/INPUT/ChassisInfoLost"}}, 
  {0x00008022, {"/PNC/PLANNING/INPUT/ChassisInfoDelay", "/PNC/PLANNING/INPUT/ChassisInfoDelay"}}, 
  {0x00008023, {"/PNC/PLANNING/INPUT/LeadVehiclesError", "/PNC/PLANNING/INPUT/LeadVehiclesError"}}, 
  {0x00008024, {"/PNC/PLANNING/INPUT/LocalizationNotReady", "/PNC/PLANNING/INPUT/LocalizationNotReady"}}, 
  {0x00008025, {"/PNC/PLANNING/INPUT/LocalizationGpsLost", "/PNC/PLANNING/INPUT/LocalizationGpsLost"}}, 
  {0x00008026, {"/PNC/PLANNING/INPUT/LocalizationInitializing", "/PNC/PLANNING/INPUT/LocalizationInitializing"}},

  {0x00008027, {"/PNC/PLANNING/PROCESS/LeadVehicleFromEMError", "/PNC/PLANNING/PROCESS/LeadVehicleFromEMError"}}, 
  {0x00008028, {"/PNC/PLANNING/PROCESS/LeadVehicleInPlnningError", "/PNC/PLANNING/PROCESS/LeadVehicleInPlnningError"}}, 

  {0x00008029, {"/PNC/PLANNING/INPUT/OccLost", "/PNC/PLANNING/INPUT/OccLost"}}, 
  {0x00008030, {"/PNC/PLANNING/INPUT/OccDelay", "/PNC/PLANNING/INPUT/OccDelay"}}, 

  {0x00008031, {"/PNC/PLANNING/PROCESS/MultiCandiTrajOptimizerFailed", "/PNC/PLANNING/PROCESS/MultiCandiTrajOptimizerFailed"}}, 
};

} // namespace planning
} // namespace deepway


#endif // PLANNING_COMMON_ALARM_ERROR_CODE_H_