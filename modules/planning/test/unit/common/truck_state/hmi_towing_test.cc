#include <cstdint>

#include "common/truck_state/truck_state_provider.h"
#include "gtest/gtest.h"
#include "support/a_truck_state_helper.h"

namespace deepway {
namespace planning {
namespace test {

// Trailer state follows the ego HMI towing setting, chassis only when unknown.
class HmiTowingTest : public ::testing::Test {
 protected:
  void TearDown() override { pnc::TruckStateProvider::SetHmiTowing(0); }

  static bool Jointed(const bool chassis_jointed, const uint32_t towing) {
    pnc::TruckStateProvider::SetHmiTowing(towing);
    ATruckStateHelper::Ego ego;
    ego.trailer_jointed = chassis_jointed;
    EXPECT_TRUE(ATruckStateHelper::Apply(ego));
    return pnc::TruckStateProvider::is_trailer_jointed();
  }
};

// Solo tractor whose chassis still reports a trailer (L4-46255)
TEST_F(HmiTowingTest, NotTowingOverridesChassis) {
  EXPECT_FALSE(Jointed(true, 2));
  EXPECT_FALSE(pnc::TruckStateProvider::trailer_state_valid());
}

TEST_F(HmiTowingTest, TowingOverridesChassis) {
  EXPECT_TRUE(Jointed(false, 1));
  EXPECT_TRUE(pnc::TruckStateProvider::trailer_state_valid());
}

TEST_F(HmiTowingTest, UnknownFallsBackToChassis) {
  EXPECT_TRUE(Jointed(true, 0));
  EXPECT_FALSE(Jointed(false, 0));
  EXPECT_TRUE(Jointed(true, 7));
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
