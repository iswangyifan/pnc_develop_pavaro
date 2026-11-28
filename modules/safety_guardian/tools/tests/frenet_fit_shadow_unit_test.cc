/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <limits>

#include "common/geometry/collision_rear_filter.h"
#include "tasks/builders/processing/frenet_fit_shadow.h"
#include "gtest/gtest.h"

using namespace deepway::safety_guardian;
namespace {
int failures = 0;
void Check(bool ok, const char* message) {
  if (!ok) { ++failures; std::cerr << message << '\n'; }
}
FrenetFitReference Line(double y = 0.0, bool lead = false) {
  FrenetFitReference r;
  r.id = lead ? "lead" : "lane";
  r.type = lead ? "REFERENCE_LINE_LEAD_VEHICLE" : "REFERENCE_LINE_LANE";
  r.timestamp_sec = 10.0;
  for (int x = -30; x <= 100; ++x) {
    FrenetFitPoint p; p.x = x; p.y = y; r.points.push_back(p);
  }
  return r;
}
std::vector<FrenetFitPoint> History(double lat_rate = 0.0) {
  std::vector<FrenetFitPoint> points;
  for (int i = -10; i <= 0; ++i) {
    FrenetFitPoint p;
    p.t = i * 0.1; p.x = 20 + 10 * p.t; p.y = 3.75 + lat_rate * p.t;
    points.push_back(p);
  }
  return points;
}
FrenetFitDebug Fit(FrenetFitShadow& shadow,
                   const std::vector<FrenetFitPoint>& history, double y = 3.75,
                   double x = 20, unsigned id = 1, double front = 46.5,
                   double speed = 10.0) {
  return shadow.Calculate(id, x, y, 0, 6, 2.5, history, 12.4, front,
                          3.75, 5.0, 4, 0.3, 0.5, 0.5, 10.0, speed);
}
void StraightAndFallback() {
  FrenetFitShadow shadow;
  EgoState ego;
  shadow.SelectReference({Line(0, true), Line()}, ego, 10, 1, 3.75);
  const auto result = Fit(shadow, History());
  Check(result.valid && result.reference_type == "REFERENCE_LINE_LANE", "lane priority");
  Check(std::abs(result.s_dot - 10) < 1e-6 && std::abs(result.l_dot) < 1e-6,
        "straight rates");
  Check(std::abs(result.prediction.back().x - 70) < 1e-6, "absolute arc velocity");
  Check(!Fit(shadow, History(), 12).in_roi, "outside adjacent lanes");
  Check(!Fit(shadow, History(), 3.75, 80).in_roi, "outside forward ROI");
  Check(!Fit(shadow, History(), 3.75, 49, 7).in_roi, "center outside forward ROI");
  Check(Fit(shadow, History(), 5.625, 20, 8).in_roi, "one and half lane width boundary included");
  Check(!Fit(shadow, History(), 5.635, 20, 9).in_roi, "center beyond one and half lane width excluded");
  Check(Fit(shadow, History(), 5.875, 20, 8).in_roi, "existing target retains exit hysteresis");
  Check(!Fit(shadow, {}).valid, "no history");
  auto gap = History(); gap.erase(gap.begin() + 2, gap.begin() + 9);
  Check(!Fit(shadow, gap).valid, "history time gap");
  auto ahead = History();
  for (auto& p : ahead) p.t += 0.127;
  Check(Fit(shadow, ahead).valid, "measurement ahead of frame within gap");
  for (auto& p : ahead) p.t += 0.5;
  Check(Fit(shadow, ahead).reason == "stale_history",
        "measurement too far ahead of frame");
  auto delayed = History();
  for (auto& p : delayed) p.t -= 0.52;
  const auto fit_delayed = [&](const std::vector<FrenetFitPoint>& samples) {
    return shadow.Calculate(10, 20, 3.75, 0, 6, 2.5, samples,
        12.4, 46.5, 3.75, 5.0, 4, 0.3, 0.5, 0.5, 10.0, 10.0,
        false, -1.0, -1.0, 0.0, 1.0);
  };
  Check(fit_delayed(delayed).valid,
        "observation age and inter-sample gap have independent limits");
  auto interrupted = delayed;
  interrupted.erase(interrupted.begin() + 2, interrupted.begin() + 9);
  Check(fit_delayed(interrupted).reason == "history_gap_or_projection_jump",
        "allowing delayed observations still rejects true sampling gaps");
  for (auto& p : delayed) p.t -= 0.5;
  Check(fit_delayed(delayed).reason == "stale_history",
        "expired observation is rejected by the separate age limit");
  auto jitter = History(); jitter[5].y += 8;
  const auto lateral_jitter = Fit(shadow, jitter);
  Check(lateral_jitter.valid && lateral_jitter.l_residual_m > 0.5,
        "lateral residual remains diagnostic without rejecting fit");
  jitter = History(); jitter[5].x += 5;
  const auto longitudinal_jitter = Fit(shadow, jitter);
  Check(longitudinal_jitter.valid && longitudinal_jitter.s_residual_m > 0.5,
        "longitudinal residual remains diagnostic without rejecting fit");
  shadow.SelectReference({}, ego, 10.1, 1, 3.75);
  Check(Fit(shadow, History()).mode == "XY", "missing reference fallback");
  auto stale = Line(); stale.timestamp_sec = 1;
  shadow.SelectReference({stale}, ego, 10, 1, 3.75);
  Check(!Fit(shadow, History()).valid, "stale reference");
}
void ReferenceChanges() {
  FrenetFitShadow shadow;
  EgoState ego;
  shadow.SelectReference({Line()}, ego, 10, 1, 3.75);
  shadow.SelectReference({Line(0.6)}, ego, 10.1, 1, 3.75);
  Check(std::abs(Fit(shadow, History()).l_dot) < 1e-6,
        "reprojection avoids fictitious lateral rate");
  Check(std::abs(Fit(shadow, History(-0.7)).l_dot + 0.7) < 1e-6,
        "real merging retained");
  shadow.Reset();
  shadow.SelectReference({Line(0, true)}, ego, 10, 1, 3.75);
  shadow.SelectReference({Line(0, true), Line()}, ego, 10.1, 1, 3.75);
  Check(Fit(shadow, History()).reference_id == "lead", "upgrade hysteresis");
  shadow.SelectReference({Line(0, true), Line()}, ego, 10.7, 1, 3.75);
  Check(Fit(shadow, History()).reference_id == "lane", "stable lane upgrade");
  shadow.Reset();
  shadow.SelectReference({Line(0, true)}, ego, 10, 1, 3.75);
  shadow.SelectReference({Line(1.2, true)}, ego, 10.1, 1, 3.75);
  const auto changed_lead = Fit(shadow, History());
  Check(changed_lead.valid && std::abs(changed_lead.l_dot) < 1e-8,
        "changed lead line uses current-frame history reprojection");
}
void Curves() {
  for (double sign : {-1.0, 1.0}) {
    FrenetFitReference r = Line(); r.points.clear();
    const double radius = 50;
    auto point = [&](double s, double l) {
      const double a = s / radius;
      FrenetFitPoint p;
      p.x = radius * std::sin(a) - sign * l * std::sin(a);
      p.y = sign * radius * (1 - std::cos(a)) + l * std::cos(a);
      return p;
    };
    for (double s = -25; s <= 80; s += 0.5) r.points.push_back(point(s, 0));
    std::vector<FrenetFitPoint> history;
    for (int i = -10; i <= 0; ++i) {
      auto p = point(20 + i, 3.75); p.t = i * 0.1; history.push_back(p);
    }
    EgoState ego;
    FrenetFitShadow shadow;
    shadow.SelectReference({r}, ego, 10, 1, 3.75);
    auto result = Fit(shadow, history, history.back().y, history.back().x);
    Check(result.valid, "curve fit valid");
    // Compare cached/local projection with an independent exhaustive scan.
    for (const auto& p : result.history) {
      double arc = 0.0;
      double best_distance = std::numeric_limits<double>::infinity();
      double expected_s = 0.0, expected_l = 0.0;
      for (std::size_t i = 1; i < r.points.size(); ++i) {
        const auto& a = r.points[i - 1];
        const auto& b = r.points[i];
        const double dx = b.x - a.x, dy = b.y - a.y;
        const double next_arc = arc + std::hypot(dx, dy);
        const double length = next_arc - arc;
        const double tx = dx / length, ty = dy / length;
        const double along = (p.x - a.x) * tx + (p.y - a.y) * ty;
        const double u = std::max(0.0, std::min(length, along));
        const double ex = p.x - a.x - u * tx;
        const double ey = p.y - a.y - u * ty;
        const double distance = ex * ex + ey * ey;
        if (distance < best_distance) {
          best_distance = distance;
          expected_s = arc + u;
          expected_l = -ex * ty + ey * tx;
        }
        arc = next_arc;
      }
      Check(std::abs(p.s - expected_s) < 1e-8 &&
            std::abs(p.l - expected_l) < 1e-8,
            "local/block projection matches exhaustive curve projection");
    }
    Check(std::abs(result.l_dot) < 0.01, "curve parallel lateral rate");
    const auto expected = point(20 + 50 / (1 - sign * 3.75 / radius), 3.75);
    Check(std::hypot(result.prediction.back().x - expected.x,
                     result.prediction.back().y - expected.y) < 0.3,
          "prediction follows curved road");
  }
  auto short_line = Line(); short_line.points.resize(56);
  FrenetFitShadow shadow; EgoState ego;
  shadow.SelectReference({short_line}, ego, 10, 1, 3.75);
  const auto result = Fit(shadow, History());
  Check(result.valid && result.truncated && result.prediction.back().x <= 25,
        "truncate at reference end");
}
void RiskPriorityRetainsFitChecks() {
  FrenetFitShadow shadow;
  shadow.SelectReference({Line()}, EgoState{}, 10, 1, 3.75);
  auto history = History();
  for (auto& p : history) p.y = 8.0;
  auto calculate = [&](const std::vector<FrenetFitPoint>& points) {
    return shadow.Calculate(89087, 20, 8, 0, 6, 2.5, points, 12.4, 46.5,
                            3.75, 5.0, 4, 0.3, 0.5, 0.5, 10.0, 10.0, true);
  };
  const auto promoted = calculate(history);
  Check(promoted.valid && !promoted.in_roi && promoted.reason == "risk_triggered",
        "risk priority bypasses ROI without reporting the target inside ROI");
  auto jitter = history;
  jitter[5].y += 8.0;
  const auto noisy = calculate(jitter);
  Check(noisy.valid && noisy.l_residual_m > 0.5,
        "risk priority also treats residual as diagnostic only");
  auto stale = history;
  for (auto& p : stale) p.t -= 2.0;
  Check(!calculate(stale).valid, "risk priority still rejects stale history");
  Check(!calculate({history.back()}).valid,
        "risk priority still requires enough history samples");
  auto cropped = Line();
  cropped.crop_rear_m = 10.0;
  cropped.crop_front_m = 10.0;
  shadow.SelectReference({cropped}, EgoState{}, 10, 1, 3.75);
  for (auto& p : history) p.x += 50.0;
  const auto expanded = shadow.Calculate(89087, 70, 8, 0, 6, 2.5, history,
      12.4, 20, 3.75, 1.0, 4, 0.3, 0.5, 0.5, 10.0, 10.0, true);
  Check(expanded.valid && !expanded.truncated && !expanded.in_roi,
        "risk priority can restore cropped reference coverage for its target");
  shadow.SelectReference({}, EgoState{}, 10, 1, 3.75);
  Check(!calculate(history).valid,
        "risk priority cannot substitute for a reliable reference");
}
void HeadingGate() {
  FrenetFitShadow shadow;
  EgoState ego;
  shadow.SelectReference({Line()}, ego, 10, 1, 3.75);
  auto fit = [&](unsigned id, double heading_deg, double y = 3.75,
                 bool bypass = false, double max_deg = 10.0) {
    return shadow.Calculate(id, 20, y, heading_deg * M_PI / 180.0, 6, 2.5,
                            History(), 12.4, 46.5, 3.75, 5.0, 4, 0.3, 0.5, 0.5,
                            10.0, 10.0, bypass, max_deg * M_PI / 180.0);
  };
  Check(fit(1, 6).mode == "FRENET", "aligned target keeps Frenet");
  const auto merging = fit(2, 14.6);
  Check(merging.mode == "XY" && merging.reason == "heading_misaligned" &&
        std::abs(merging.heading_diff_deg - 14.6) < 1e-6,
        "merging angle falls back to XY");
  Check(fit(2, 9).reason == "heading_misaligned",
        "misaligned target holds XY inside the 2 deg hysteresis");
  Check(fit(2, 7.9).mode == "FRENET", "realigned target returns to Frenet");
  Check(fit(2, 9).mode == "FRENET",
        "aligned target leaves Frenet only above the limit");
  Check(fit(3, 176).mode == "FRENET",
        "reverse travel along the reference keeps Frenet");
  Check(fit(4, 0, 12, true).reason == "risk_triggered",
        "aligned risk-triggered fit still bypasses ROI");
  Check(fit(5, 14.6, 12, true).reason == "heading_misaligned",
        "risk-triggered fit does not bypass the heading gate");
  Check(fit(6, 14.6, 3.75, false, -1).mode == "FRENET",
        "negative limit disables the heading gate");
  Check(std::isnan(Fit(shadow, History(), 3.75, 200).heading_diff_deg),
        "unprojected center has no heading difference");
  // Resume threshold with hold time: 40 deg in, 15 deg held for 2 s out.
  auto held = [&](unsigned id, double heading_deg, double y, double now) {
    return shadow.Calculate(id, 20, y, heading_deg * M_PI / 180.0, 6, 2.5,
                            History(), 12.4, 46.5, 3.75, 5.0, 4, 0.3, 0.5, 0.5,
                            now, 10.0, false, 40.0 * M_PI / 180.0,
                            15.0 * M_PI / 180.0, 2.0);
  };
  Check(held(7, 30, 3.75, 10.0).mode == "FRENET",
        "below the entry limit keeps Frenet");
  Check(held(8, 42, 12, 10.0).reason == "outside_roi",
        "steep target outside the ROI");
  Check(held(8, 20, 3.75, 10.1).reason == "heading_misaligned",
        "latched outside the ROI, held above the resume threshold");
  Check(held(8, 14, 3.75, 10.2).reason == "heading_misaligned",
        "below the resume threshold starts the hold");
  Check(held(8, 16, 3.75, 11.0).reason == "heading_misaligned" &&
            held(8, 14, 3.75, 11.1).reason == "heading_misaligned",
        "rising above the resume threshold restarts the hold");
  Check(held(8, 10, 3.75, 13.0).reason == "heading_misaligned",
        "hold not yet elapsed since the restart");
  Check(held(8, 10, 3.75, 13.1).mode == "FRENET",
        "returns to Frenet after the hold");
  Check(held(8, 30, 3.75, 13.2).mode == "FRENET",
        "after resuming only the entry limit applies");
}
}  // namespace
static int RunLegacyMain() {
  RiskPriorityRetainsFitChecks();
  HeadingGate();
  StraightAndFallback(); ReferenceChanges(); Curves();
  {
    auto full = Line();
    full.points.clear();
    for (int x = -500; x <= 500; ++x) {
      FrenetFitPoint p; p.x = x;
      full.points.push_back(p);
    }
    auto clipped = full;
    clipped.crop_rear_m = 20.0;
    clipped.crop_front_m = 80.0;
    EgoState ego;
    FrenetFitShadow baseline, cropped;
    baseline.SelectReference({full}, ego, 10, 1, 3.75);
    cropped.SelectReference({clipped}, ego, 10, 1, 3.75);
    const auto a = Fit(baseline, History());
    const auto b = Fit(cropped, History());
    Check(a.valid && b.valid && std::abs(a.roi_front_s - b.roi_front_s) < 1e-8 &&
          std::abs(a.history.front().s - b.history.front().s) < 1e-8 &&
          std::abs(a.prediction.back().x - b.prediction.back().x) < 1e-8,
          "clipping preserves original arc origin and prediction");
    clipped.crop_rear_m = clipped.crop_front_m = 0.0;
    cropped.Reset();
    cropped.SelectReference({clipped}, ego, 10, 1, 3.75);
    auto history = History();
    for (auto& p : history) p.x = 5.0 + 10.0 * p.t;
    const auto expanded = Fit(cropped, history, 3.75, 5);
    Check(expanded.valid && !expanded.truncated &&
          std::abs(expanded.prediction.back().x - 55.0) < 1e-8,
          "artificial crop boundary restores full line for prediction");
    cropped.Reset();
    cropped.SelectReference({clipped}, ego, 10, 1, 3.75);
    for (auto& p : history) p.x = 5.0 + 50.0 * p.t;
    const auto history_expanded = Fit(cropped, history, 3.75, 5);
    Check(history_expanded.valid && std::abs(history_expanded.s_dot - 50.0) < 1e-8,
          "history outside clipped line restores full reference");
  }
  {
    FrenetFitShadow shadow;
    EgoState ego;
    shadow.SelectReference({Line()}, ego, 10.0, 1.0, 3.75);
    auto history = History();
    for (auto& p : history) p.x = 60.0 + 50.0 * p.t;
    const auto result = shadow.Calculate(99, 60, 3.75, 0, 6, 2.5,
        history, 20, 80, 3.75, 0.4, 4, 0.3, 0.5, 0.5, 10.0, 10.0);
    Check(result.valid && std::abs(result.s_dot - 50.0) < 1e-8,
          "history outside initial hint window finds global nearest point");
  }
  if (failures == 0) std::cout << "Frenet shadow tests passed\n";
  return failures == 0 ? 0 : 1;
}

TEST(frenet_fit_shadow_unit_test, RunAll) {
  failures = 0;
  EXPECT_EQ(RunLegacyMain(), 0);
}


namespace {
FrenetFitDebug FitWithDecay(const std::vector<FrenetFitPoint>& history,
                           const FrenetLateralDecayOptions& options,
                           FrenetFitReference reference = Line(),
                           double ego_rear_x = -12.0,
                           double ego_front_x = 30.0,
                           double heading = 0.0) {
  FrenetFitShadow shadow;
  shadow.SelectReference({reference}, EgoState{}, 10.0, 1.0, 3.75);
  return shadow.Calculate(1, history.back().x, history.back().y, heading,
      2.0, 0.7, history, 20.0, 80.0, 3.75, 5.0, 4, 0.3, 0.5, 0.5,
      10.0, 10.0, false, -1.0, -1.0, 0.0, -1.0, options,
      ego_rear_x, ego_front_x);
}

TEST(FrenetLateralDecayTest, DisabledPreservesLegacyAndMirrorsSides) {
  FrenetLateralDecayOptions options;
  for (double direction : {-1.0, 1.0}) {
    const auto history = History(direction * 0.4);
    const auto legacy = FitWithDecay(history, options);
    options.enabled = true;
    const auto decay = FitWithDecay(history, options);
    ASSERT_TRUE(legacy.valid);
    ASSERT_TRUE(decay.valid);
    ASSERT_TRUE(decay.lateral_decay_applied);
    EXPECT_DOUBLE_EQ(decay.lateral_decay_weight, 1.0);
    EXPECT_DOUBLE_EQ(decay.prediction.front().x, history.back().x);
    EXPECT_DOUBLE_EQ(decay.prediction.front().y, history.back().y);
    EXPECT_LT(std::abs(decay.prediction.back().y - history.back().y),
              std::abs(legacy.prediction.back().y - history.back().y));
    for (std::size_t i = 1; i < decay.prediction.size(); ++i) {
      const auto& a = decay.prediction[i - 1];
      const auto& b = decay.prediction[i];
      EXPECT_NEAR(std::hypot(b.x - a.x, b.y - a.y),
                  10.0 * (b.t - a.t), 0.01);
      if (b.t <= 1.0) {
        EXPECT_NEAR(b.y, legacy.prediction[i].y, 0.002);
      }
    }
    options.enabled = false;
    const auto disabled = FitWithDecay(history, options);
    ASSERT_EQ(disabled.prediction.size(), legacy.prediction.size());
    for (std::size_t i = 0; i < legacy.prediction.size(); ++i) {
      EXPECT_DOUBLE_EQ(disabled.prediction[i].x, legacy.prediction[i].x);
      EXPECT_DOUBLE_EQ(disabled.prediction[i].y, legacy.prediction[i].y);
    }
  }
}

TEST(FrenetLateralDecayTest, EligibilityDependsOnlyOnMotionAngle) {
  FrenetLateralDecayOptions options;
  options.enabled = true;
  EXPECT_TRUE(FitWithDecay(History(1.0), options).lateral_decay_applied);
  auto reverse = History(0.4);
  for (auto& p : reverse) p.x = 20.0 - 10.0 * p.t;
  EXPECT_FALSE(FitWithDecay(reverse, options).lateral_decay_applied);
  auto crossing = History(0.4);
  for (auto& p : crossing) p.x = 20.0 + p.t;
  EXPECT_FALSE(FitWithDecay(crossing, options).lateral_decay_applied);
  for (double sign : {-1.0, 1.0}) {
    auto growing = History();
    for (auto& p : growing) {
      p.y += sign * (0.6 * p.t + 0.2 * p.t * p.t);
    }
    const auto fit = FitWithDecay(growing, options);
    ASSERT_TRUE(fit.valid);
    EXPECT_TRUE(fit.lateral_decay_applied);
    EXPECT_EQ(fit.lateral_decay_reason, "angle_gate");
  }
}

TEST(FrenetLateralDecayTest, SmoothWeightsAndInvalidOptions) {
  FrenetLateralDecayOptions options;
  options.enabled = true;
  const auto full = FitWithDecay(History(10.0 * std::tan(4.0 * M_PI / 180.0)), options);
  const auto partial = FitWithDecay(History(10.0 * std::tan(7.5 * M_PI / 180.0)), options);
  const auto zero = FitWithDecay(History(10.0 * std::tan(11.0 * M_PI / 180.0)), options);
  EXPECT_NEAR(full.lateral_decay_weight, 1.0, 1e-12);
  EXPECT_GT(partial.lateral_decay_weight, 0.0);
  EXPECT_LT(partial.lateral_decay_weight, 1.0);
  EXPECT_NEAR(zero.lateral_decay_weight, 0.0, 1e-12);
  options.tau_sec = 0.0;
  EXPECT_FALSE(ValidateFrenetLateralDecayOptions(options));
  EXPECT_FALSE(FitWithDecay(History(0.4), options).lateral_decay_applied);
  options.tau_sec = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(ValidateFrenetLateralDecayOptions(options));
}

TEST(FrenetLateralDecayTest, HistoryCountDoesNotSwitchDecay) {
  FrenetLateralDecayOptions options;
  options.enabled = true;
  const auto complete = History(0.4);
  const auto baseline = FitWithDecay(complete, options);
  ASSERT_TRUE(baseline.valid);
  for (std::size_t count : {4U, 8U, 9U, 10U}) {
    const std::vector<FrenetFitPoint> history(complete.end() - count,
                                             complete.end());
    const auto fit = FitWithDecay(history, options);
    ASSERT_TRUE(fit.valid);
    EXPECT_TRUE(fit.lateral_decay_applied);
    EXPECT_NEAR(fit.lateral_decay_weight, baseline.lateral_decay_weight, 1e-12);
    ASSERT_EQ(fit.prediction.size(), baseline.prediction.size());
    for (std::size_t i = 0; i < fit.prediction.size(); ++i) {
      EXPECT_NEAR(fit.prediction[i].x, baseline.prediction[i].x, 1e-8);
      EXPECT_NEAR(fit.prediction[i].y, baseline.prediction[i].y, 1e-8);
    }
  }
}

TEST(FrenetLateralDecayTest, PreservesNativeSpeedOnCurves) {
  FrenetLateralDecayOptions options;
  options.enabled = true;
  for (double sign : {-1.0, 1.0}) {
    FrenetFitReference line = Line();
    line.points.clear();
    auto point = [sign](double s, double l) {
      const double a = s / 100.0;
      FrenetFitPoint p;
      p.x = (100.0 - sign * l) * std::sin(a);
      p.y = sign * 100.0 * (1.0 - std::cos(a)) + l * std::cos(a);
      return p;
    };
    for (double s = -30.0; s <= 95.0; s += 0.25) {
      line.points.push_back(point(s, 0.0));
    }
    std::vector<FrenetFitPoint> history;
    for (int i = -10; i <= 0; ++i) {
      const double t = i * 0.1;
      auto p = point(20.0 + 10.0 * t, 3.75 + 0.4 * t);
      p.t = t;
      history.push_back(p);
    }
    const auto fit = FitWithDecay(history, options, line);
    ASSERT_TRUE(fit.valid);
    ASSERT_TRUE(fit.lateral_decay_applied);
    for (std::size_t i = 1; i < fit.prediction.size(); ++i) {
      const auto& a = fit.prediction[i - 1];
      const auto& b = fit.prediction[i];
      EXPECT_NEAR(std::hypot(b.x - a.x, b.y - a.y),
                  10.0 * (b.t - a.t), 0.015);
    }
  }
}
}  // namespace

// L4-47189, frame 498: geometry in current ego frame; no bag dependency.
TEST(FrenetLateralDecayTest, Recorded498AheadOfEgoDoesNotDecay) {
  FrenetFitReference reference = Line();
  reference.points.clear();
  const double xy[][2] = {
      {-23.555155, 0.695795},
      {-23.058537, 0.637736},
      {-22.561891, 0.579922},
      {-22.065211, 0.522394},
      {-21.568495, 0.465181},
      {-21.071739, 0.408320},
      {-20.574938, 0.351851},
      {-20.078088, 0.295815},
      {-19.581184, 0.240260},
      {-19.084221, 0.185234},
      {-18.587194, 0.130791},
      {-18.090097, 0.076985},
      {-17.592926, 0.023873},
      {-17.095676, -0.028488},
      {-16.598340, -0.080040},
      {-16.100916, -0.130727},
      {-15.603400, -0.180496},
      {-15.105787, -0.229295},
      {-14.608075, -0.277076},
      {-14.110262, -0.323793},
      {-13.612347, -0.369406},
      {-13.114329, -0.413876},
      {-12.616207, -0.457170},
      {-12.117982, -0.499256},
      {-11.619653, -0.540109},
      {-11.121224, -0.579703},
      {-10.622694, -0.618019},
      {-10.124067, -0.655039},
      {-9.625344, -0.690748},
      {-9.126527, -0.725134},
      {-8.627621, -0.758188},
      {-8.128628, -0.789901},
      {-7.629551, -0.820267},
      {-7.130394, -0.849283},
      {-6.631160, -0.876947},
      {-6.131853, -0.903260},
      {-5.632477, -0.928223},
      {-5.133035, -0.951840},
      {-4.633532, -0.974118},
      {-4.133971, -0.995064},
      {-3.634356, -1.014688},
      {-3.134692, -1.033000},
      {-2.634981, -1.050011},
      {-2.135229, -1.065736},
      {-1.635438, -1.080189},
      {-1.135612, -1.093385},
      {-0.635755, -1.105340},
      {-0.135871, -1.116071},
      {0.364039, -1.125596},
      {0.863969, -1.133932},
      {1.363917, -1.141097},
      {1.863881, -1.147112},
      {2.363857, -1.151995},
      {2.863843, -1.155765},
      {3.363836, -1.158441},
      {3.863833, -1.160043},
      {4.363833, -1.160591},
      {4.863832, -1.160102},
      {5.363830, -1.158598},
      {5.863824, -1.156095},
      {6.363811, -1.152614},
      {6.863792, -1.148173},
      {7.363763, -1.142790},
      {7.863723, -1.136483},
      {8.363671, -1.129270},
      {8.863605, -1.121169},
      {9.363524, -1.112198},
      {9.863428, -1.102374},
      {10.363314, -1.091713},
      {10.863182, -1.080233},
      {11.363031, -1.067952},
      {11.862860, -1.054884},
      {12.362669, -1.041048},
      {12.862456, -1.026459},
      {13.362221, -1.011134},
      {13.861963, -0.995089},
      {14.361683, -0.978339},
      {14.861379, -0.960901},
      {15.361050, -0.942789},
      {15.860698, -0.924020},
      {16.360321, -0.904607},
      {16.859919, -0.884568},
      {17.359492, -0.863915},
      {17.859041, -0.842665},
      {18.358564, -0.820831},
      {18.858062, -0.798429},
      {19.357534, -0.775472},
      {19.856982, -0.751975},
      {20.356404, -0.727953},
      {20.855802, -0.703418},
      {21.355175, -0.678387},
      {21.854524, -0.652872},
      {22.353848, -0.626888},
      {22.853148, -0.600448},
      {23.352425, -0.573568},
      {23.851679, -0.546259},
      {24.350910, -0.518538},
      {24.850118, -0.490416},
      {25.349305, -0.461910},
      {25.848470, -0.433031},
      {26.347615, -0.403794},
      {26.846739, -0.374213},
      {27.345844, -0.344301},
      {27.844929, -0.314073},
      {28.343996, -0.283543},
      {28.843045, -0.252723},
      {29.342077, -0.221628},
      {29.841093, -0.190272},
      {30.340093, -0.158668},
      {30.839079, -0.126830},
      {31.338050, -0.094772},
      {31.837008, -0.062508},
      {32.335953, -0.030052},
      {32.834887, 0.002583},
      {33.333810, 0.035383},
      {33.832723, 0.068333},
      {34.331627, 0.101421},
      {34.830523, 0.134631},
      {35.329412, 0.167949},
      {35.828294, 0.201363},
      {36.327171, 0.234856},
      {36.826044, 0.268415},
      {37.324913, 0.302025},
      {37.823779, 0.335672},
      {38.322644, 0.369341},
      {38.821509, 0.403018},
      {39.320374, 0.436688},
      {39.819240, 0.470336},
      {40.318109, 0.503948},
      {40.816982, 0.537508},
      {41.315859, 0.571002},
      {41.814741, 0.604414},
      {42.313630, 0.637730},
      {42.812526, 0.670935},
      {43.311431, 0.704014},
      {43.810345, 0.736951},
      {44.309269, 0.769731},
      {44.808205, 0.802339},
      {45.307152, 0.834760},
      {45.806113, 0.866976},
      {46.305089, 0.898974},
      {46.804079, 0.930736},
      {47.303085, 0.962247},
      {47.802108, 0.993491},
      {48.301148, 1.024451},
      {48.800207, 1.055112},
      {49.299286, 1.085456},
      {49.798384, 1.115467},
      {50.297503, 1.145129},
      {50.796644, 1.174425},
      {51.295808, 1.203338},
      {51.794994, 1.231852},
      {52.294204, 1.259950},
      {52.793438, 1.287616},
      {53.292697, 1.314832},
      {53.791980, 1.341584},
      {54.291290, 1.367855},
      {54.790625, 1.393632},
      {55.289986, 1.418899},
      {55.789373, 1.443643},
      {56.288787, 1.467851},
      {56.788227, 1.491511},
      {57.287693, 1.514610},
      {57.787185, 1.537137},
      {58.286703, 1.559082},
      {58.786247, 1.580434},
      {59.285816, 1.601183},
      {59.785411, 1.621320},
      {60.285030, 1.640836},
      {60.784673, 1.659723},
      {61.284340, 1.677971},
      {61.784030, 1.695573},
      {62.283742, 1.712522},
      {62.783477, 1.728812},
      {63.283233, 1.744436},
      {63.783009, 1.759393},
      {64.282805, 1.773683},
      {64.782619, 1.787306},
      {65.282451, 1.800267},
      {65.782299, 1.812574},
      {66.282163, 1.824237},
      {66.782041, 1.835268},
      {67.281933, 1.845683},
      {67.781837, 1.855498},
      {68.281751, 1.864735},
      {68.781676, 1.873414},
      {69.281609, 1.881561},
      {69.781551, 1.889201},
      {70.281500, 1.896362},
      {70.781455, 1.903073},
      {71.281415, 1.909364},
      {71.781380, 1.915268},
      {72.281349, 1.920816},
      {72.781322, 1.926043},
      {73.281298, 1.930982},
      {73.781276, 1.935669},
      {74.281256, 1.940139},
      {74.781237, 1.944428},
      {75.281220, 1.948572},
  };
  for (const auto& xy_point : xy) {
    FrenetFitPoint p;
    p.x = xy_point[0];
    p.y = xy_point[1];
    reference.points.push_back(p);
  }
  std::vector<FrenetFitPoint> history;
  const double samples[][3] = {
      {3.610715, -3.293734, -1.110909},
      {4.150264, -3.274158, -1.009909},
      {4.695109, -3.264904, -0.909909},
      {5.107540, -3.226254, -0.810909},
      {5.474742, -3.166803, -0.710909},
      {5.927227, -3.117496, -0.609909},
      {6.358083, -3.065341, -0.509909},
      {6.845158, -3.020396, -0.410909},
      {7.235008, -2.972545, -0.310909},
      {7.656204, -2.947666, -0.209909},
  };
  for (const auto& sample : samples) {
    FrenetFitPoint p;
    p.x = sample[0]; p.y = sample[1]; p.t = sample[2];
    history.push_back(p);
  }
  const auto calculate = [&](bool enabled) {
    FrenetFitShadow fitter;
    fitter.SelectReference({reference}, EgoState{}, 10.0, 1.0, 4.0);
    FrenetLateralDecayOptions options;
    options.enabled = enabled;
    return fitter.Calculate(10909, 8.601464, -2.897975, 0.051551,
        1.912051, 0.721232, history, 40.0, 80.0, 4.0, 5.5,
        4, 0.6, 0.5, 0.5, 10.0, 4.509397, false, -1.0, -1.0,
        0.0, -1.0, options, -6.55, 6.5422);
  };
  const auto baseline = calculate(false);
  const auto decay = calculate(true);
  ASSERT_TRUE(baseline.valid);
  ASSERT_TRUE(decay.valid);
  EXPECT_FALSE(decay.lateral_decay_applied);
  EXPECT_EQ(decay.lateral_decay_reason, "outside_longitudinal_overlap");
  EXPECT_DOUBLE_EQ(decay.lateral_decay_weight, 0.0);
  ASSERT_EQ(decay.prediction.size(), baseline.prediction.size());
  ASSERT_GT(baseline.prediction.size(), 12U);
  EXPECT_NEAR(baseline.prediction[12].y, -1.570063, 0.01);
  for (std::size_t i = 0; i < baseline.prediction.size(); ++i) {
    EXPECT_DOUBLE_EQ(decay.prediction[i].x, baseline.prediction[i].x);
    EXPECT_DOUBLE_EQ(decay.prediction[i].y, baseline.prediction[i].y);
  }
}

TEST(FrenetLateralDecayTest, FrontBumperMustLieInsideCurrentEgoBody) {
  FrenetLateralDecayOptions options;
  options.enabled = true;
  const double rear_x = -8.0;
  const double front_x = 6.5;
  for (double sign : {-1.0, 1.0}) {
    for (const auto sample : {std::pair<double, bool>{rear_x - 0.001, false},
                              {rear_x, true}, {0.0, true}, {front_x, true},
                              {front_x + 0.001, false}, {8.0, false}}) {
      auto history = History(sign * 0.4);
      // 2 m target at zero heading: bumper = center x + 1 m.
      for (auto& p : history) p.x += sample.first - 1.0 - 20.0;
      const auto fit = FitWithDecay(history, options, Line(), rear_x, front_x);
      ASSERT_TRUE(fit.valid);
      EXPECT_EQ(fit.lateral_decay_applied, sample.second);
      if (!sample.second) {
        EXPECT_EQ(fit.lateral_decay_reason, "outside_longitudinal_overlap");
        auto disabled = options;
        disabled.enabled = false;
        const auto baseline = FitWithDecay(history, disabled, Line(), rear_x,
                                            front_x);
        ASSERT_EQ(fit.prediction.size(), baseline.prediction.size());
        for (std::size_t i = 0; i < fit.prediction.size(); ++i) {
          EXPECT_DOUBLE_EQ(fit.prediction[i].x, baseline.prediction[i].x);
          EXPECT_DOUBLE_EQ(fit.prediction[i].y, baseline.prediction[i].y);
        }
      }
    }
  }
  // Center overlaps the ego body, but its front bumper has already passed it.
  auto ahead = History(0.4);
  for (auto& p : ahead) p.x -= 14.0;  // center 6, front bumper 7 > 6.5.
  EXPECT_FALSE(FitWithDecay(ahead, options, Line(), rear_x, front_x)
                   .lateral_decay_applied);
  // Project both front-bumper endpoints using heading and width.
  auto angled = History(0.4);
  const double heading = 0.3;
  const double extent = std::cos(heading) + 0.35 * std::sin(heading);
  for (auto& p : angled) p.x += front_x - extent + 0.001 - 20.0;
  EXPECT_FALSE(FitWithDecay(angled, options, Line(), rear_x, front_x, heading)
                   .lateral_decay_applied);
}

TEST(FrenetLateralDecayTest, UsesActiveTrailerRearAndRejectsMissingBounds) {
  FrenetLateralDecayOptions options;
  options.enabled = true;
  TrailerCollisionConfig trailer;
  trailer.enabled = true;
  trailer.tractor_rear_axle_to_hitch_m = 0.3;
  trailer.hitch_to_trailer_axle_m = 5.0;
  trailer.trailer_rear_offset_m = 1.0;
  auto history = History(0.4);
  for (auto& p : history) p.x -= 25.0;  // bumper -4 lies beside trailer only.
  const auto rear = [&](bool jointed) {
    return collision_rear_filter::ActiveRearLongitudinalX(jointed, trailer, 1.5);
  };
  EXPECT_TRUE(FitWithDecay(history, options, Line(), rear(true), 6.5)
                  .lateral_decay_applied);
  EXPECT_FALSE(FitWithDecay(history, options, Line(), rear(false), 6.5)
                   .lateral_decay_applied);
  trailer.enabled = false;
  EXPECT_FALSE(FitWithDecay(history, options, Line(), rear(true), 6.5)
                   .lateral_decay_applied);
  for (const auto bounds : {
           std::pair<double, double>{std::numeric_limits<double>::quiet_NaN(), 6.5},
           {-8.0, std::numeric_limits<double>::quiet_NaN()}, {7.0, 6.5}}) {
    const auto fit = FitWithDecay(history, options, Line(), bounds.first,
                                   bounds.second);
    ASSERT_TRUE(fit.valid);
    EXPECT_FALSE(fit.lateral_decay_applied);
    EXPECT_EQ(fit.lateral_decay_reason, "invalid_longitudinal_bounds");
  }
}
