/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cstddef>
#include <string>

#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {
namespace config_loader_test_hooks {
bool ParseDoubleForTest(const std::string&, double*);
bool ParseSizeForTest(const std::string&, std::size_t*);
bool ParseBoolForTest(const std::string&, bool*);
bool ParseControlPermissionForTest(const std::string&, int*);
bool ParseRiskSeverityForTest(const std::string&, int*);
bool ParseObstacleDirectionForTest(const std::string&, int*);
bool ParseVirtualSceneTriggerForTest(const std::string&, int*);
}  // namespace config_loader_test_hooks

namespace {

TEST(ConfigParserHooksTest, ParseDouble) {
  using namespace config_loader_test_hooks;
  double value = 0.0;
  EXPECT_TRUE(ParseDoubleForTest("1.5", &value));
  EXPECT_DOUBLE_EQ(value, 1.5);
  EXPECT_TRUE(ParseDoubleForTest("1e3", &value));
  EXPECT_TRUE(ParseDoubleForTest("-2", &value));
  EXPECT_TRUE(ParseDoubleForTest("nan", &value));
  EXPECT_FALSE(ParseDoubleForTest("abc", &value));
  EXPECT_FALSE(ParseDoubleForTest("1x", &value));
  EXPECT_FALSE(ParseDoubleForTest("", &value));
  EXPECT_FALSE(ParseDoubleForTest("1.5", nullptr));
}

TEST(ConfigParserHooksTest, ParseSize) {
  using namespace config_loader_test_hooks;
  std::size_t value = 0;
  EXPECT_TRUE(ParseSizeForTest("0", &value));
  EXPECT_TRUE(ParseSizeForTest("42", &value));
  EXPECT_EQ(value, 42U);
  EXPECT_FALSE(ParseSizeForTest("-1", &value));
  EXPECT_FALSE(ParseSizeForTest("1.5", &value));
  EXPECT_FALSE(ParseSizeForTest("", &value));
  EXPECT_FALSE(ParseSizeForTest("x", &value));
  EXPECT_FALSE(ParseSizeForTest("1", nullptr));
}

TEST(ConfigParserHooksTest, ParseBool) {
  using namespace config_loader_test_hooks;
  bool value = false;
  for (const char* text : {"true", "TRUE", "1", "yes", "on"}) {
    EXPECT_TRUE(ParseBoolForTest(text, &value)) << text;
    EXPECT_TRUE(value) << text;
  }
  for (const char* text : {"false", "FALSE", "0", "no", "off"}) {
    EXPECT_TRUE(ParseBoolForTest(text, &value)) << text;
    EXPECT_FALSE(value) << text;
  }
  EXPECT_FALSE(ParseBoolForTest("maybe", &value));
  EXPECT_FALSE(ParseBoolForTest("", &value));
  EXPECT_FALSE(ParseBoolForTest("true", nullptr));
}

TEST(ConfigParserHooksTest, ParseEnums) {
  using namespace config_loader_test_hooks;
  int value = -1;
  for (const char* text :
       {"MONITOR_ONLY", "ALERT_ONLY", "LONGITUDINAL_BRAKE",
        "LONGITUDINAL_LATERAL", "monitor_only"}) {
    EXPECT_TRUE(ParseControlPermissionForTest(text, &value)) << text;
  }
  EXPECT_FALSE(ParseControlPermissionForTest("bad", &value));
  EXPECT_FALSE(ParseControlPermissionForTest("ALERT_ONLY", nullptr));

  for (const char* text : {"NONE", "WARNING", "IMMINENT", "CRITICAL",
                           "warning"}) {
    EXPECT_TRUE(ParseRiskSeverityForTest(text, &value)) << text;
  }
  EXPECT_FALSE(ParseRiskSeverityForTest("bad", &value));
  EXPECT_FALSE(ParseRiskSeverityForTest("NONE", nullptr));

  for (const char* text : {"KALMAN", "NATIVE", "FITTED", "kalman"}) {
    EXPECT_TRUE(ParseObstacleDirectionForTest(text, &value)) << text;
  }
  (void)ParseObstacleDirectionForTest("bad", &value);
  EXPECT_FALSE(ParseObstacleDirectionForTest("KALMAN", nullptr));

  for (const char* text : {"HAZARD_RISING", "ON_TIME", "hazard_rising"}) {
    EXPECT_TRUE(ParseVirtualSceneTriggerForTest(text, &value)) << text;
  }
  (void)ParseVirtualSceneTriggerForTest("bad", &value);
  EXPECT_FALSE(ParseVirtualSceneTriggerForTest("ON_TIME", nullptr));
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway