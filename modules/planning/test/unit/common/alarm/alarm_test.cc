#include "common/alarm/alarm.h"

#include <string>
#include <utility>
#include <vector>

#include "common/alarm/alarm_reporter.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

class AlarmTest : public ::testing::Test {
 protected:
  void SetUp() override { Alarm::Instance()->clear(); }
  void TearDown() override {
    Alarm::Instance()->clear();
    AlarmReporter::Instance()->ReportResolved({});
  }

  static uint64_t Bits() {
    return static_cast<uint64_t>(Alarm::Instance()->error_code());
  }
};

TEST_F(AlarmTest, Clear_ResetsCodeAndSet) {
  Alarm::Instance()->AddErrorType(ErrorType::kEmLanesLost);
  ASSERT_NE(Bits(), 0u);
  Alarm::Instance()->clear();
  EXPECT_EQ(Alarm::Instance()->error_code(), ErrorType::kOK);
  EXPECT_TRUE(Alarm::Instance()->error_codes().empty());
  EXPECT_EQ(Alarm::Instance()->GetErrorString(), "No Error");
}

TEST_F(AlarmTest, AddErrorType_OrsBitsAndTracksEachType) {
  Alarm::Instance()->AddErrorType(ErrorType::kLocalizationLost);
  Alarm::Instance()->AddErrorType(ErrorType::kPredictionDelay);
  Alarm::Instance()->AddErrorType(ErrorType::kLocalizationLost);
  EXPECT_EQ(Bits(), (1ULL << 0) | (1ULL << 17));
  EXPECT_EQ(Alarm::Instance()->error_codes().size(), 2u);
}

TEST_F(AlarmTest, AddErrorType_OkIsNotRecorded) {
  Alarm::Instance()->AddErrorType(ErrorType::kOK);
  EXPECT_EQ(Bits(), 0u);
  EXPECT_TRUE(Alarm::Instance()->error_codes().empty());
}

TEST_F(AlarmTest, TaskErrorType_MapsEveryKnownTaskAndIgnoresUnknown) {
  const std::vector<std::pair<std::string, ErrorType>> cases = {
      {"LATERAL_SHIFT_DECIDER", ErrorType::kLateralShiftDeciderFailed},
      {"LANE_BORROW_DECIDER", ErrorType::kLaneBorrowDeciderFailed},
      {"PATH_BOUND_DECIDER", ErrorType::kPathBoundDeciderFailed},
      {"PATH_OPTIMIZER", ErrorType::kPathOptimizerFailed},
      {"PATH_DECIDER", ErrorType::kPathDeciderFailed},
      {"ST_GRAPH_DECIDER", ErrorType::kSTGraphDeciderFailed},
      {"SPEED_DECIDER", ErrorType::kSpeedDeciderFailed},
      {"SPEED_OPTIMIZER", ErrorType::kSpeedOptimizerFailed},
      {"MULTI_CANDI_TRAJ_OPTIMIZER", ErrorType::kMultiCandiTrajOptimizerFailed},
  };
  for (const auto& item : cases) {
    EXPECT_EQ(Alarm::Instance()->TaskErrorType(item.first), item.second) << item.first;
  }
  EXPECT_EQ(Alarm::Instance()->TaskErrorType("NO_SUCH_TASK"), ErrorType::kOK);
}

TEST_F(AlarmTest, AddTaskError_SetsTheTaskBit) {
  Alarm::Instance()->AddTaskError("SPEED_DECIDER");
  EXPECT_EQ(Bits(), 1ULL << 28);
  Alarm::Instance()->AddTaskError("NO_SUCH_TASK");
  EXPECT_EQ(Bits(), 1ULL << 28);
}

// Every ErrorType bit up to the occ ones has a readable name.
TEST_F(AlarmTest, ErrorTypeString_NamesEachBit) {
  const std::vector<std::pair<int, std::string>> names = {
      {0, "LocalizationLost"}, {1, "LocalizationDelay"}, {2, "BrakeInfoLost"},
      {3, "BrakeInfoDelay"}, {4, "GearInfoLost"}, {5, "GearInfoDelay"},
      {6, "SteerInfoLost"}, {7, "SteerInfoDelay"}, {8, "ThrottleInfoLost"},
      {9, "ThrottleInfoDelay"}, {10, "VehicleSpeedInfoLost"},
      {11, "VehicleSpeedInfoDelay"}, {12, "VehicleBodyInfoLost"},
      {13, "VehicleBodyInfoDelay"}, {14, "EmLanesLost"}, {15, "EmLanesDelay"},
      {16, "PredictionLost"}, {17, "PredictionDelay"},
      {18, "TrailerDetectionLost"}, {19, "TrailerDetectionDelay"},
      {20, "RoutingLost"}, {21, "RoutingDelay"},
      {22, "LateralShiftDeciderFailed"}, {23, "LaneBorrowDeciderFailed"},
      {24, "PathBoundDeciderFailed"}, {25, "PathOptimizerFailed"},
      {26, "PathDeciderFailed"}, {27, "STGraphDeciderFailed"},
      {28, "SpeedDeciderFailed"}, {29, "SpeedOptimizerFailed"},
      {30, "ReferenceLineEmpty"}, {31, "HasReferenceLineFailed"},
      {32, "ChassisInfoLost"}, {33, "ChassisInfoDelay"},
      {34, "LeadVehiclesError"}, {35, "LocalizationNotReady"},
      {36, "LocalizationGpsLost"}, {37, "LocalizationInitializing"},
      {38, "LeadVehicleFromEMError"}, {39, "LeadVehicleInPlnningError"},
      {40, "RegularPathOptimizerFailed"}, {41, "OccLost"}, {42, "OccDelay"}};
  for (const auto& item : names) {
    const std::string text =
        Alarm::Instance()->ErrorTypeString(1ULL << item.first);
    EXPECT_NE(text.find(item.second), std::string::npos)
        << "bit " << item.first << " -> '" << text << "'";
  }
}

TEST_F(AlarmTest, ErrorTypeString_JoinsMultipleBits) {
  const std::string text =
      Alarm::Instance()->ErrorTypeString((1ULL << 0) | (1ULL << 14));
  EXPECT_NE(text.find("LocalizationLost"), std::string::npos);
  EXPECT_NE(text.find("EmLanesLost"), std::string::npos);
}

// Suspected bug: bit 43 (kMultiCandiTrajOptimizerFailed) has no name in
// ErrorTypeString, so the alarm text is empty for an MCTO failure.
TEST_F(AlarmTest, DISABLED_ErrorTypeString_NamesMultiCandiTrajOptimizerFailure) {
  Alarm::Instance()->AddTaskError("MULTI_CANDI_TRAJ_OPTIMIZER");
  EXPECT_NE(Alarm::Instance()->GetErrorString().find("MultiCandiTrajOptimizer"),
            std::string::npos);
}

TEST_F(AlarmTest, ErrorTypeMap_EveryMappedCodeHasReportMessage) {
  for (const auto& item : ErrorTypeMap) {
    EXPECT_TRUE(AlarmReportMessageMap.count(item.second) > 0)
        << "report code " << item.second;
  }
}

// Suspected gap: these error types have report messages (0x8029, 0x8030,
// 0x8031) but no ErrorTypeMap entry, so AlarmReporter::Report drops them.
TEST_F(AlarmTest, DISABLED_ErrorTypeMap_CoversOccAndMctoErrors) {
  EXPECT_TRUE(ErrorTypeMap.count(ErrorType::kOccLost) > 0);
  EXPECT_TRUE(ErrorTypeMap.count(ErrorType::kOccDelay) > 0);
  EXPECT_TRUE(ErrorTypeMap.count(ErrorType::kMultiCandiTrajOptimizerFailed) > 0);
}

// Report/ReportResolved only talk to the guard reporter; they must tolerate
// repeated and unmapped codes without throwing.
TEST_F(AlarmTest, Reporter_ReportThenResolve_IsIdempotent) {
  auto* reporter = AlarmReporter::Instance();
  reporter->Report(ErrorType::kLocalizationLost);
  reporter->Report(ErrorType::kLocalizationLost);
  reporter->Report(ErrorType::kOccLost);  // unmapped
  reporter->Report(ErrorType::kRegularPathOptimizerFailed);  // unmapped
  reporter->ReportResolved({ErrorType::kLocalizationLost});
  reporter->ReportResolved({});
  reporter->ReportResolved({});
  SUCCEED();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
