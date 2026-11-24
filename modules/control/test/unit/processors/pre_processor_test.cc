/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "processors/pre_processor.h"

#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class PreProcessorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
  }

  std::shared_ptr<DependencyInjector> injector_;
};

TEST_F(PreProcessorTest, InitWithInjector) {
  PreProcessor proc;
  PreProcessorConfig config;
  EXPECT_TRUE(proc.Init(config, injector_));
}

TEST_F(PreProcessorTest, InitWithoutInjector) {
  PreProcessor proc;
  PreProcessorConfig config;
  EXPECT_TRUE(proc.Init(config));
}

// Proc requires full environment (TruckStateProvider::Init, sim clock, etc.)
// and is tested via integration tests. Here we only verify the API contract.
TEST_F(PreProcessorTest, ProcSignatureAcceptsLocalViewPointer) {
  PreProcessor proc;
  PreProcessorConfig config;
  proc.Init(config, injector_);
  // Verify the method signature compiles and links correctly.
  // Full Proc testing requires TruckStateProvider::Init() and sim clock
  // setup that is done in integration tests via Control::Proc.
  using ProcFn = void (PreProcessor::*)(LocalView*, ControlCommand* const);
  ProcFn fn = &PreProcessor::Proc;
  EXPECT_NE(fn, nullptr);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
