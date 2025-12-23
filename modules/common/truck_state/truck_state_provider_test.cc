/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "common/truck_state/truck_state_provider.h"

#include "gtest/gtest.h"
#include "chassis.pb.h"
#include "planning_config.pb.h"
#include "common/file/file.h"
#include "common/logger/logger.h"
#include "common/math/math_utils.h"

namespace deepway {
namespace pnc {

class TruckStateProviderTest : public ::testing::Test {
 public:
  virtual void SetUp() {
    LoadPlaningConfig();
    LoadInput();
  }

  void LoadPlaningConfig() {
    std::string planning_config_file = "/deepway/src/pnc/configs/planning/planning.pb.txt";
    std::string gflag_config_file_path = "/deepway/src/pnc/configs/planning/planning.conf";
    File::GetGflagConfig(gflag_config_file_path);
    File::GetProtoConfig(planning_config_file, &config_);
    TruckStateProvider::Init(config_.truck_state_config());
  }

  void LoadInput() {
    std::string chassis_file = "/deepway/src/pnc/test_data/chassis.pb.txt";
    std::string chassis_info_file = "/deepway/src/pnc/test_data/chassis_info.pb.txt";
    std::string localization_file = "/deepway/src/pnc/test_data/localization.pb.txt";
    std::string trailer_detection_file = "/deepway/src/pnc/test_data/trailer_detection.pb.txt";
    File::GetProtoConfig(chassis_file, &chassis_);
    File::GetProtoConfig(chassis_info_file, &chassis_info_);
    File::GetProtoConfig(localization_file, &localization_);
    File::GetProtoConfig(trailer_detection_file, &trailer_detection_);
  }

 protected:
  planning::PlanningConfig config_;

  Chassis chassis_;
  ChassisInfo chassis_info_;
  Localization localization_;
  TrailerDetection trailer_detection_;
};

TEST_F(TruckStateProviderTest, Update) {
  bool status = TruckStateProvider::Update(localization_, chassis_info_, trailer_detection_);
  TruckState truck_state = TruckStateProvider::GetTruckState();

  EXPECT_NEAR(TruckStateProvider::tractor_x(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::tractor_y(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::tractor_heading(), 1.57, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::roll(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::pitch(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::yaw(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::kappa(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::speed(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::acceleration(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::front_wheel_angle(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::mass(), 1400.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::timestamp(), 1173545122.22, kMathEpsilon);

  EXPECT_TRUE(TruckStateProvider::is_trailer_jointed());
  EXPECT_TRUE(TruckStateProvider::trailer_state_valid());
  double x = -9.3 * std::cos(1.57);
  EXPECT_NEAR(TruckStateProvider::trailer_x(), x, kMathEpsilon);
  double y = -9.3 * std::sin(1.57);
  EXPECT_NEAR(TruckStateProvider::trailer_y(), y, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::trailer_heading(), 1.57, kMathEpsilon);
}

TEST_F(TruckStateProviderTest, Update2) {
  auto linear_velocity = localization_.mutable_linear_velocity();
  linear_velocity->set_y(5.0);
  bool status = TruckStateProvider::Update(localization_, chassis_info_, trailer_detection_);
  TruckState truck_state = TruckStateProvider::GetTruckState();

  EXPECT_NEAR(TruckStateProvider::tractor_x(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::tractor_y(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::tractor_heading(), 1.57, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::roll(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::pitch(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::yaw(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::kappa(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::speed(), 5.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::acceleration(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::front_wheel_angle(), 0.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::mass(), 1400.0, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::timestamp(), 1173545122.22, kMathEpsilon);

  EXPECT_TRUE(TruckStateProvider::is_trailer_jointed());
  EXPECT_TRUE(TruckStateProvider::trailer_state_valid());
  double x = -9.3 * std::cos(1.57);
  EXPECT_NEAR(TruckStateProvider::trailer_x(), x, kMathEpsilon);
  double y = -9.3 * std::sin(1.57);
  EXPECT_NEAR(TruckStateProvider::trailer_y(), y, kMathEpsilon);
  EXPECT_NEAR(TruckStateProvider::trailer_heading(), 1.57, kMathEpsilon);
}

} // namespace pnc
} // namespace deepway