#ifndef PLANNING_TEST_UNIT_PATH_OPTIMIZER_PATH_OPTIMIZER_TRAILER_FIXTURE_H_
#define PLANNING_TEST_UNIT_PATH_OPTIMIZER_PATH_OPTIMIZER_TRAILER_FIXTURE_H_

#include <cstdint>

#include "common/planning_gflags/planning_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/private_access.h"
#include "unit/path_optimizer/path_optimizer_fixture.h"

namespace deepway {
namespace planning {
namespace test {

PLANNING_TEST_BIND_PRIVATE(TruckHmiTowingTag, pnc::TruckStateProvider,
                           hmi_towing_, uint32_t*);

// The replay warm-up runs Planning::Run, which copies the replay's
// vehicle_config().towing() into hmi_towing_. That value overrides the chassis
// is_trailer_jointed flag inside TruckStateProvider::ConstructFromChassis, so
// the HMI override must be re-applied after the fixture's SetUp.
class PathOptTrailerFixture : public PathOptFixture {
 protected:
  void SetUp() override {
    PathOptFixture::SetUp();
    saved_hmi_towing_ = *PrivateGet(TruckHmiTowingTag{});
    saved_ignore_trailer_ = FLAGS_path_plan_ignore_trailer;
    pnc::TruckStateProvider::SetHmiTowing(1);
    FLAGS_path_plan_ignore_trailer = false;
    auto* chassis = scene_.local_view()->chassis_info.get();
    auto* trailer = scene_.local_view()->trailer_detection.get();
    ASSERT_NE(chassis, nullptr);
    ASSERT_NE(trailer, nullptr);
    chassis->mutable_vehicle_body_info()->set_is_trailer_jointed(true);
    trailer->set_valid(true);
    trailer->set_theta(0.0);
    // The replay warm-up left truck_state_ on the replay towing value; refresh
    // it so direct-call tests see the jointed state without rebuilding a frame.
    auto* localization = scene_.local_view()->localization.get();
    ASSERT_NE(localization, nullptr);
    ASSERT_TRUE(pnc::TruckStateProvider::Update(*localization, *chassis,
                                                *trailer));
    ASSERT_TRUE(pnc::TruckStateProvider::is_trailer_jointed());
  }

  void TearDown() override {
    pnc::TruckStateProvider::SetHmiTowing(saved_hmi_towing_);
    FLAGS_path_plan_ignore_trailer = saved_ignore_trailer_;
  }

  // HMI changes only take effect on the next TruckStateProvider::Update.
  void RefreshTruckState() {
    auto* localization = scene_.local_view()->localization.get();
    auto* chassis = scene_.local_view()->chassis_info.get();
    auto* trailer = scene_.local_view()->trailer_detection.get();
    ASSERT_NE(localization, nullptr);
    ASSERT_NE(chassis, nullptr);
    ASSERT_NE(trailer, nullptr);
    ASSERT_TRUE(
        pnc::TruckStateProvider::Update(*localization, *chassis, *trailer));
  }

  // A silent false gate yields zero trailer coverage while the test still
  // looks green, so assert both conditions before every Process().
  void AssertTrailerGateOpen() const {
    ASSERT_TRUE(pnc::TruckStateProvider::is_trailer_jointed());
    ASSERT_FALSE(FLAGS_path_plan_ignore_trailer);
  }

  uint32_t saved_hmi_towing_ = 0;
  bool saved_ignore_trailer_ = true;
};

}  // namespace test
}  // namespace planning
}  // namespace deepway

#endif  // PLANNING_TEST_UNIT_PATH_OPTIMIZER_PATH_OPTIMIZER_TRAILER_FIXTURE_H_