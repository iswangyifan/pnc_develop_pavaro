/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#ifndef CONTROL_TEST_SUPPORT_CONTROL_REPLAY_RECORD_H_
#define CONTROL_TEST_SUPPORT_CONTROL_REPLAY_RECORD_H_

#include <cstdint>
#include <string>
#include <vector>

namespace deepway {
namespace control {
namespace test {

class ControlReplayRecord {
 public:
  struct Message {
    std::string topic;
    uint64_t t_ns = 0;
    std::string payload;
  };

  bool Load(const std::string& path);
  uint64_t start_ns() const { return start_ns_; }
  uint64_t end_ns() const { return end_ns_; }
  const std::vector<Message>& messages() const { return messages_; }

 private:
  uint64_t start_ns_ = 0;
  uint64_t end_ns_ = 0;
  std::vector<Message> messages_;
};

}  // namespace test
}  // namespace control
}  // namespace deepway

#endif  // CONTROL_TEST_SUPPORT_CONTROL_REPLAY_RECORD_H_
