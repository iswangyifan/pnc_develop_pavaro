/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#include <cmath>
#include <iostream>
#include <limits>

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

