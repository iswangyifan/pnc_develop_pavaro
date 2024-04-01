/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "pnc_map/topology_cognition/road_topology_helper.h"

#include "gtest/gtest.h"

#include "common/logger/logger.h"

namespace deepway {
namespace planning {

class RoadTopologyHelperTest : public ::testing::Test {

 public:
  virtual void SetUp() {
    RoadTopologyHelper::Instance()->clear();

    RoadTopologyHelper::Instance()->insert(
      "lane_1", 120, 30, 60,
      "lane_2", 100, 60, 100);

    RoadTopologyHelper::Instance()->insert(
      "lane_1", 120, 80, 110,
      "lane_3", 100, 0, 40);

    print();
  }

  void print() {
    auto road_topology = RoadTopologyHelper::Instance()->road_topology();
    int num = road_topology.size();
    AINFO << "contxt size of RoadTopology is " << num;
    for (auto it = road_topology.begin(); it != road_topology.end(); ++it) {
      AINFO << "key: " << it->first;
      auto value = it->second;
      if (value.empty()) {
        AINFO << "value empty, ERROR!";
      } else {
        AINFO << "value: ";
        for (const auto& info : value) {
          AINFO << "{ id: " << info.id 
                << ", start_s: " << info.start_s 
                << ", end_s: " << info.end_s
                << ", type: " << static_cast<int>(info.type);
        }
      }
      AINFO << "-----------------";
    }
  }

};

TEST_F(RoadTopologyHelperTest, insert) {
  print();
  RoadTopologyHelper::Instance()->insert(
      "lane_2", 100, 60, 100,
      "lane_1", 120, 30, 60);

  print();

  int num = RoadTopologyHelper::Instance()->road_topology().size();
  EXPECT_EQ(num, 3);
}

TEST_F(RoadTopologyHelperTest, IsOverlap) {
  bool is_overlap_1 = RoadTopologyHelper::Instance()->IsOverlap("lane_1", "lane_2");
  bool is_overlap_2 = RoadTopologyHelper::Instance()->IsOverlap("lane_2", "lane_1");
  bool is_overlap_3 = RoadTopologyHelper::Instance()->IsOverlap("lane_1", "lane_3");
  EXPECT_EQ(is_overlap_1, true);
  EXPECT_EQ(is_overlap_2, true);
  EXPECT_EQ(is_overlap_3, true);

  bool is_overlap_4 = RoadTopologyHelper::Instance()->IsOverlap("lane_2", "lane_3");
  bool is_overlap_5 = RoadTopologyHelper::Instance()->IsOverlap("lane_1", "lane_4");
  bool is_overlap_6 = RoadTopologyHelper::Instance()->IsOverlap("lane_6", "lane_7");
  EXPECT_EQ(is_overlap_4, false);
  EXPECT_EQ(is_overlap_5, false);
  EXPECT_EQ(is_overlap_6, false);
}


TEST_F(RoadTopologyHelperTest, HasOverlap) {
  bool has_overlap_1 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 30.0);
  bool has_overlap_2 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 40.0);
  bool has_overlap_3 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 60.0);

  bool has_overlap_4 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 80.0);
  bool has_overlap_5 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 90.0);
  bool has_overlap_6 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 110.0);

  EXPECT_EQ(has_overlap_1, true);
  EXPECT_EQ(has_overlap_2, true);
  EXPECT_EQ(has_overlap_3, true);
  EXPECT_EQ(has_overlap_4, true);
  EXPECT_EQ(has_overlap_5, true);
  EXPECT_EQ(has_overlap_6, true);

  bool has_overlap_7 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 10);
  bool has_overlap_8 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 70);
  bool has_overlap_9 = RoadTopologyHelper::Instance()->HasOverlap("lane_1", 115);
  EXPECT_EQ(has_overlap_7, false);
  EXPECT_EQ(has_overlap_8, false);
  EXPECT_EQ(has_overlap_9, false);

  bool has_overlap_10 = RoadTopologyHelper::Instance()->HasOverlap("lane_2", 10);
  bool has_overlap_11 = RoadTopologyHelper::Instance()->HasOverlap("lane_2", 70);
  bool has_overlap_12 = RoadTopologyHelper::Instance()->HasOverlap("lane_2", 115);
  EXPECT_EQ(has_overlap_10, false);
  EXPECT_EQ(has_overlap_11, true);
  EXPECT_EQ(has_overlap_12, false);
  
  bool has_overlap_13 = RoadTopologyHelper::Instance()->HasOverlap("lane_6", 10);
  EXPECT_EQ(has_overlap_13, false);
}

TEST_F(RoadTopologyHelperTest, GetOverlapLaneIds) {
  std::vector<std::string> ids_1 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_1");
  EXPECT_EQ(ids_1.size(), 2);
  for (const auto& id : ids_1) {
    AINFO << id;
  }

  AINFO << "---------------";

  std::vector<std::string> ids_2 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_3");
  EXPECT_EQ(ids_2.size(), 1);
  for (const auto& id : ids_2) {
    AINFO << id;
  }

  std::vector<std::string> ids_3 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_6");
  EXPECT_EQ(ids_3.size(), 0);
}

TEST_F(RoadTopologyHelperTest, GetOverlapLaneIds2) {

  std::vector<std::string> ids_1 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_1", 20);
  EXPECT_EQ(ids_1.size(), 0);

  std::vector<std::string> ids_2 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_1", 50);
  EXPECT_EQ(ids_2.size(), 1);
  EXPECT_EQ(ids_2.front(), "lane_2");

  std::vector<std::string> ids_3 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_1", 70);
  EXPECT_EQ(ids_3.size(), 0);


  std::vector<std::string> ids_4 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_1", 90);
  EXPECT_EQ(ids_4.size(), 1);
  EXPECT_EQ(ids_4.front(), "lane_3");

  std::vector<std::string> ids_5 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_1", 115);
  EXPECT_EQ(ids_5.size(), 0);
  
  std::vector<std::string> ids_6 = RoadTopologyHelper::Instance()->GetOverlapLaneIds("lane_8", 116);
  EXPECT_EQ(ids_5.size(), 0);
}

TEST_F(RoadTopologyHelperTest, OverlapType) {
  int type_1 = static_cast<int>(RoadTopologyHelper::Instance()->OverlapType("lane_1", "lane_2"));
  EXPECT_EQ(type_1, 3);

  int type_2 = static_cast<int>(RoadTopologyHelper::Instance()->OverlapType("lane_2", "lane_1"));
  EXPECT_EQ(type_2, 2);

  int type_3 = static_cast<int>(RoadTopologyHelper::Instance()->OverlapType("lane_1", "lane_3"));
  EXPECT_EQ(type_3, 3);

  int type_4 = static_cast<int>(RoadTopologyHelper::Instance()->OverlapType("lane_3", "lane_1"));
  EXPECT_EQ(type_4, 1);

  int type_5 = static_cast<int>(RoadTopologyHelper::Instance()->OverlapType("lane_3", "lane_2"));
  EXPECT_EQ(type_5, 0);

  int type_6 = static_cast<int>(RoadTopologyHelper::Instance()->OverlapType("lane_22", "lane_2"));
  EXPECT_EQ(type_6, 0);

  int type_7 = static_cast<int>(RoadTopologyHelper::Instance()->OverlapType("lane_1", "lane_21"));
  EXPECT_EQ(type_7, 0);
}

TEST_F(RoadTopologyHelperTest, DistanceIntoOverlap) {
  double backward, forward;

  RoadTopologyHelper::Instance()->DistanceIntoOverlap("lane_1", 20, &backward, &forward);
  EXPECT_GT(backward, 1e5);
  EXPECT_NEAR(forward, 10, 1e-2);

  RoadTopologyHelper::Instance()->DistanceIntoOverlap("lane_1", 40, &backward, &forward);
  EXPECT_NEAR(backward, 0, 1e-2);
  EXPECT_NEAR(forward, 0, 1e-2);

  RoadTopologyHelper::Instance()->DistanceIntoOverlap("lane_1", 70, &backward, &forward);
  EXPECT_NEAR(backward, 10, 1e-2);
  EXPECT_NEAR(forward, 10, 1e-2);

  RoadTopologyHelper::Instance()->DistanceIntoOverlap("lane_1", 90, &backward, &forward);
  EXPECT_NEAR(backward, 0, 1e-2);
  EXPECT_NEAR(forward, 0, 1e-2);

  RoadTopologyHelper::Instance()->DistanceIntoOverlap("lane_1", 115, &backward, &forward);
  EXPECT_NEAR(backward, 5, 1e-2);
  EXPECT_GT(forward, 1e5);

  RoadTopologyHelper::Instance()->DistanceIntoOverlap("lane_3", 115, &backward, &forward);
  EXPECT_NEAR(backward, 75, 1e-2);
  EXPECT_GT(forward, 1e5);

  RoadTopologyHelper::Instance()->DistanceIntoOverlap("lane_31", 115, &backward, &forward);
  EXPECT_GT(backward, 1e5);
  EXPECT_GT(forward, 1e5);
}

TEST_F(RoadTopologyHelperTest, DistanceOutOverlap) {
  double backward, forward;

  RoadTopologyHelper::Instance()->DistanceOutOverlap("lane_1", 20, &backward, &forward);
  EXPECT_NEAR(backward, 0, 1e-2);
  EXPECT_NEAR(forward, 0, 1e-2);

  RoadTopologyHelper::Instance()->DistanceOutOverlap("lane_1", 40, &backward, &forward);
  EXPECT_NEAR(backward, 10, 1e-2);
  EXPECT_NEAR(forward, 20, 1e-2);

  RoadTopologyHelper::Instance()->DistanceOutOverlap("lane_1", 70, &backward, &forward);
  EXPECT_NEAR(backward, 0, 1e-2);
  EXPECT_NEAR(forward, 0, 1e-2);

  RoadTopologyHelper::Instance()->DistanceOutOverlap("lane_1", 90, &backward, &forward);
  EXPECT_NEAR(backward, 10, 1e-2);
  EXPECT_NEAR(forward, 20, 1e-2);

  RoadTopologyHelper::Instance()->DistanceOutOverlap("lane_1", 115, &backward, &forward);
  EXPECT_NEAR(backward, 0, 1e-2);
  EXPECT_NEAR(forward, 0, 1e-2);
  
  RoadTopologyHelper::Instance()->DistanceOutOverlap("lane_3", 115, &backward, &forward);
  EXPECT_NEAR(backward, 0, 1e-2);
  EXPECT_NEAR(forward, 0, 1e-2);
}


}  // namespace planning
}  // namespace deepway