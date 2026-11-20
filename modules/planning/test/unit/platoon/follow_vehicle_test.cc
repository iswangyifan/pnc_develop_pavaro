#include "platoon/follow_vehicle.h"

#include "follow_vehicle.pb.h"
#include "gtest/gtest.h"

namespace deepway {
namespace planning {
namespace test {

TEST(FollowVehicleTest, EmptyProto_ReturnsNoVehicles) {
  pnc::FollowVehicle message;
  const auto vehicles = FollowVehicle::CreateFollowVehicle(message);
  EXPECT_TRUE(vehicles.empty());
  FollowVehicle held;
  EXPECT_TRUE(held.id().empty());
}

TEST(FollowVehicleTest, ProtoWithTrajectory_IsStillEmpty) {
  // CreateFollowVehicle discards the message and returns an empty list.
  pnc::FollowVehicle message;
  message.mutable_header()->set_timestamp_sec(1.0);
  message.add_adc_trajectory();
  const auto vehicles = FollowVehicle::CreateFollowVehicle(message);
  EXPECT_TRUE(vehicles.empty());

  IndexedFollowVehicles index;
  FollowVehicle stored;
  index.Add("follower", stored);
  ASSERT_NE(index.Find("follower"), nullptr);
  EXPECT_TRUE(index.Find("follower")->id().empty());
  EXPECT_EQ(index.Find("missing"), nullptr);
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
