/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "planning/common/reference_line_info/reference_line_info.h"

#include <cmath>
#include <string>

#include "gtest/gtest.h"
#include "chassis.pb.h"
#include "prediction_obstacle.pb.h"
#include "pad.pb.h"
#include "planning_config.pb.h"
#include "common/file/file.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "common/logger/logger.h"
#include "planning/common/frame/frame.h"
#include "planning/common/local_view.h"


namespace deepway {
namespace planning {

class ReferenceLineInfoTest : public ::testing::Test {
 public:
  virtual void SetUp() {
    LoadPlaningConfig();
    LoadInput();
    bool status = pnc::TruckStateProvider::Update(
        *(local_view_.localization), *(local_view_.chassis), 0.0, true);
    pnc::TruckState truck_state = pnc::TruckStateProvider::GetTruckState();
    pnc_map::ReferenceLine reference_line = GenerateReferenceLine();
    pnc::TrajectoryPoint planning_start_point = PlanningStartPoint();
    reference_line_info_ = ReferenceLineInfo(truck_state, 
        planning_start_point, reference_line);
    GenerateObstacles();
  }



  pnc_map::ReferenceLine GenerateReferenceLine() {
    pnc_map::ReferenceLine ref_line;
    std::vector<pnc::PathPoint> points;
    double x = 0.0;

    for (int i = 0; i < 200; ++i) {
      pnc::PathPoint pt;
      pt.set_x(x);
      pt.set_y(i / 2.0);
      pt.set_z(0.0);
      pt.set_theta(M_PI_2);
      pt.set_kappa(0.0);
      pt.set_dkappa(0.0);
      pt.set_ddkappa(0.0);
      pt.set_s(i / 2.0);
      pt.set_theta_sub(M_PI_2);
      points.push_back(pt);
    }

    ref_line.set_path_points(points);
    ref_line.set_lane_width(3.75 / 2.0);
    ref_line.set_min_speed_limit(0.0);
    ref_line.set_max_speed_limit(120.0 / 3.6);
    ref_line.set_left_lane_marking_type(pnc::LaneMarkingType::SINGLE_WHITE_DASHED_LINE);
    ref_line.set_right_lane_marking_type(pnc::LaneMarkingType::SINGLE_WHITE_DASHED_LINE);
    ref_line.set_accommodation_lane_type(pnc::AccommodationLaneType::NONE_ACCOMMODATION_LANE_TYPE);
    ref_line.set_is_emergency_lane(false);
    ref_line.set_is_death_lane(false);
    ref_line.set_is_recommended_lane(false);
    return ref_line;
  }
  
  pnc::TrajectoryPoint PlanningStartPoint() {
    pnc::TrajectoryPoint tp;
    auto path_point = tp.mutable_path_point();
    path_point->set_x(0.0);
    path_point->set_y(30.0);
    path_point->set_z(0.0);
    path_point->set_theta(M_PI_2);
    path_point->set_kappa(0.0);
    path_point->set_dkappa(0.0);
    path_point->set_ddkappa(0.0);
    path_point->set_s(0.0);
    path_point->set_theta_sub(M_PI_2);

    tp.set_v(0.0);
    tp.set_a(0.0);
    tp.set_da(0.0);
    tp.set_relative_time(0.0);
    return tp;
  }
  void GenerateObstacles() {

    auto prediction_obstacles = *(local_view_.prediction_obstacles);
    
    auto list_obstacles = Obstacle::CreateObstacles(prediction_obstacles);
    AERROR << "CreateObstacles";
    for(const auto& obstacle : list_obstacles) {
      const Obstacle* ptr_obs = obstacle.get();
      
      obstacles_.emplace_back(ptr_obs);
    }
      
    return;
  }

  void LoadPlaningConfig() {
    std::string planning_config_file = "/deepway/src/pnc/configs/planning/planning.pb.txt";
    std::string gflag_config_file_path = "/deepway/src/pnc/configs/planning/planning.conf";
    pnc::File::GetGflagConfig(gflag_config_file_path);
    pnc::File::GetProtoConfig(planning_config_file, &config_);
    pnc::TruckStateProvider::Init(config_.truck_state_config());
    return;
  }

  void LoadInput() {
    std::string prediction_file = "/deepway/src/pnc/test_data/prediction_obstacles.pb.txt";
    std::string chassis_file = "/deepway/src/pnc/test_data/chassis.pb.txt";
    std::string localization_file = "/deepway/src/pnc/test_data/localization.pb.txt";
    std::string pad_file = "/deepway/src/pnc/test_data/pad_message.pb.txt";
    pnc::File::GetProtoConfig(prediction_file, &prediction_obstaces_);
    pnc::File::GetProtoConfig(chassis_file, &chassis_);
    pnc::File::GetProtoConfig(localization_file, &localization_);
    pnc::File::GetProtoConfig(pad_file, &pad_message_);

    local_view_.prediction_obstacles = std::make_shared<pnc::PredictionObstacles>(prediction_obstaces_);
    local_view_.chassis = std::make_shared<pnc::Chassis>(chassis_);
    local_view_.localization = std::make_shared<pnc::Localization>(localization_);
    local_view_.pad_msg = std::make_shared<pnc::PadMessage>(pad_message_);
    // test
    // AINFO << "mass = " << chassis_.mass();
    // AINFO << "obstacle num is " << prediction_obstaces_.prediction_obstacle_size();
    return;
  }

  const std::vector<const Obstacle*>& obstacles() const{
    return obstacles_;
  }
  
 protected:
  ReferenceLineInfo reference_line_info_;
  planning::PlanningConfig config_;

  pnc::PredictionObstacles prediction_obstaces_;
  pnc::Chassis chassis_;
  pnc::Localization localization_;
  pnc::PadMessage pad_message_;

  planning::Frame frame_;
  planning::LocalView local_view_;
  std::vector<const Obstacle*> obstacles_;
};

// TEST_F(ReferenceLineInfoTest, Init) {
//   // AINFO << obstacles_.size();
//   // bool ret = reference_line_info_.Init(obstacles_);
//   // EXPECT_TRUE(ret);
// }

TEST_F(ReferenceLineInfoTest, AddObstacles) {
  std::vector<const Obstacle*> all_obs;
  all_obs = obstacles();
  AERROR << "obstacles_ siez = " << all_obs.size();
  if (!all_obs.empty()) {

    for (const auto* obstacle : all_obs) {
      AERROR << "11111";

      AERROR << "obstacle id " << obstacle->is_static();
    }
    
    // bool ret = reference_line_info_.AddObstacles(all_obs);
    // EXPECT_TRUE(ret);
  }

}

TEST_F(ReferenceLineInfoTest, IsIrrelevantObstacle) {

}
TEST_F(ReferenceLineInfoTest, CombinePathAndSpeedProfile) {

}


} // namespace planning
} // namespace deepway

