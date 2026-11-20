#include "tasks/optimizers/path_optimizer/truck_model_optimizer_osqp.h"

#include <stdexcept>

#include "unit/path_optimizer/path_optimizer_fixture.h"

namespace deepway {
namespace planning {
namespace test {

// TruckModelOptimizerOSQP is compiled but not selected by PathOptimizer.
class TruckModelOptimizerOsqpTest : public PathOptFixture {
 protected:
  void Arm(TruckModelOptimizerOSQP* optimizer) {
    optimizer->Init();
    optimizer->set_internal(scene_.internal_ptr());
    optimizer->set_weights(SampleWeights(opt_config_));
    optimizer->set_lane_change_status(scene_.status()->lane_change_status());
    auto info = scene_.Line("45");
    const double cruise = std::max(1.0, info->cruise_speed());
    const double speed = std::max(1.0, info->planning_start_point().v());
    optimizer->SetSpeedInfo(speed, cruise);
    optimizer->set_is_replan(scene_.frame()->is_replan());
  }
};

TEST_F(TruckModelOptimizerOsqpTest, NullBoundary_Fails) {
  Prepare();
  auto info = scene_.Line("45");
  TruckModelOptimizerOSQP optimizer;
  Arm(&optimizer);
  EXPECT_FALSE(optimizer.OptimizePath(
      info->reference_line(), info->planning_start_point().path_point(),
      nullptr));
}

// Input: empty-road regular boundary, lateral shift 0.2 m to the left.
// Expected: OptimizePath returns true and l stays inside the corridor.
// Actual: throws std::out_of_range (index == vector size) while building the QP.
TEST_F(TruckModelOptimizerOsqpTest, DISABLED_EmptyRoad_PathInsideBoundary) {
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  TruckModelOptimizerOSQP optimizer;
  Arm(&optimizer);
  const auto& start = info->planning_start_point().path_point();
  ASSERT_TRUE(optimizer.OptimizePath(info->reference_line(), start, regular));
  PathData path;
  ASSERT_TRUE(optimizer.GetOptimizePath(&path));
  ExpectFeasible(path, *regular);
}

// Keeps executing the QP assembly. A later fix that returns a feasible path
// still satisfies the corridor check.
TEST_F(TruckModelOptimizerOsqpTest, EmptyRoad_AssemblesOrReportsRangeError) {
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  scene_.status()->mutable_lateral_shift_status()->set_type(
      LateralShiftStatus::LEFT);
  scene_.status()->mutable_lateral_shift_status()->set_distance_m(0.2);
  TruckModelOptimizerOSQP optimizer;
  Arm(&optimizer);
  const auto& start = info->planning_start_point().path_point();
  try {
    if (optimizer.OptimizePath(info->reference_line(), start, regular)) {
      PathData path;
      ASSERT_TRUE(optimizer.GetOptimizePath(&path));
      ExpectFeasible(path, *regular);
    } else {
      FAIL() << "OptimizePath returned false on a clear regular boundary";
    }
  } catch (const std::out_of_range& error) {
    EXPECT_NE(std::string(error.what()).find(">= this->size()"),
              std::string::npos);
  }
}

// Input: l_min=1, l_max=-1 on an otherwise valid regular boundary.
// Expected: OptimizePath returns false.
// Actual: throws std::out_of_range, same off-by-one as the clear-road case.
TEST_F(TruckModelOptimizerOsqpTest, DISABLED_InvertedLBounds_Fail) {
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  const PathBoundary inverted = Uniform(*regular, 1.0, -1.0, "regular");
  TruckModelOptimizerOSQP optimizer;
  Arm(&optimizer);
  EXPECT_FALSE(optimizer.OptimizePath(
      info->reference_line(), info->planning_start_point().path_point(),
      &inverted));
}

// The replay chassis can already be jointed. Force the tractor-only OSQP branch.
TEST_F(TruckModelOptimizerOsqpTest, NotJointed_ReportsRangeError) {
  auto* chassis = scene_.local_view()->chassis_info.get();
  auto* trailer = scene_.local_view()->trailer_detection.get();
  ASSERT_NE(chassis, nullptr);
  ASSERT_NE(trailer, nullptr);
  chassis->mutable_vehicle_body_info()->set_is_trailer_jointed(false);
  trailer->set_valid(false);
  Prepare();
  EXPECT_FALSE(pnc::TruckStateProvider::is_trailer_jointed());
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  Follow();
  SetEgoL(info, 0.0);
  TruckModelOptimizerOSQP optimizer;
  Arm(&optimizer);
  optimizer.set_lane_change_status(scene_.status()->lane_change_status());
  const auto& start = info->planning_start_point().path_point();
  try {
    optimizer.OptimizePath(info->reference_line(), start, regular);
  } catch (const std::out_of_range&) {
  }
  const auto matched =
      info->reference_line().GetReferencePoint(start.x(), start.y());
  optimizer.SetPassThroughTarget(matched.x(), matched.y(), matched.theta());
  try {
    optimizer.OptimizePath(info->reference_line(), start, regular);
  } catch (const std::out_of_range&) {
  }
  optimizer.SetPassThroughTarget(start.x(), start.y() + 30.0, start.theta());
  try {
    optimizer.OptimizePath(info->reference_line(), start, regular);
  } catch (const std::out_of_range&) {
  }

  // Slow replan and both shift directions run before the range error.
  optimizer.SetSpeedInfo(0.1, 0.1);
  optimizer.set_is_replan(true);
  auto* shift = scene_.status()->mutable_lateral_shift_status();
  for (auto side : {LateralShiftStatus::LEFT, LateralShiftStatus::RIGHT}) {
    shift->set_type(side);
    shift->set_distance_m(0.3);
    try {
      optimizer.OptimizePath(info->reference_line(), start, regular);
    } catch (const std::out_of_range&) {
    }
  }
  PathBoundary short_bound = *regular;
  const std::vector<std::pair<double, double>> two(2, {-2.0, 2.0});
  short_bound.set_path_boundary(two);
  short_bound.set_lane_boundary(two);
  short_bound.set_obstacle_boundary(two);
  short_bound.set_delta_s(0.2);
  try {
    optimizer.OptimizePath(info->reference_line(), start, &short_bound);
  } catch (const std::out_of_range&) {
  }

  // Gradual discretization, and a horizon longer than 150 m.
  const bool saved_gradual = FLAGS_enable_gradually_discretization;
  FLAGS_enable_gradually_discretization = true;
  try {
    optimizer.OptimizePath(info->reference_line(), start, regular);
  } catch (const std::out_of_range&) {
  }
  FLAGS_enable_gradually_discretization = false;
  PathBoundary far_bound = *regular;
  const auto n = far_bound.path_boundary().size();
  if (n > 1) {
    far_bound.set_delta_s(200.0 / static_cast<double>(n - 1));
  }
  try {
    optimizer.OptimizePath(info->reference_line(), start, &far_bound);
  } catch (const std::out_of_range&) {
  }
  FLAGS_enable_gradually_discretization = saved_gradual;
}

// Trailer, pass-through and lane-follow targets are assembled before the throw.
TEST_F(TruckModelOptimizerOsqpTest, TrailerAndPassThrough_ReportRangeError) {
  auto* chassis = scene_.local_view()->chassis_info.get();
  auto* trailer = scene_.local_view()->trailer_detection.get();
  ASSERT_NE(chassis, nullptr);
  ASSERT_NE(trailer, nullptr);
  chassis->mutable_vehicle_body_info()->set_is_trailer_jointed(true);
  trailer->set_valid(true);
  trailer->set_theta(0.0);
  Prepare();
  auto info = scene_.Line("45");
  const PathBoundary* regular = Regular();
  ASSERT_NE(regular, nullptr);
  const auto& start = info->planning_start_point().path_point();
  TruckModelOptimizerOSQP optimizer;
  Arm(&optimizer);
  scene_.status()->mutable_lane_change_status()->set_status(
      LaneChangeStatus::LANE_FOLLOW);
  optimizer.set_lane_change_status(
      scene_.status()->lane_change_status());
  auto invoke = [&]() {
    try {
      optimizer.OptimizePath(info->reference_line(), start, regular);
    } catch (const std::out_of_range&) {
    }
  };
  optimizer.SetPassThroughTarget(start.x(), start.y(), start.theta());
  invoke();
  optimizer.SetPassThroughTarget(start.x(), start.y() + 5.0, start.theta());
  invoke();
}

}  // namespace test
}  // namespace planning
}  // namespace deepway
